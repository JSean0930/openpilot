import random
import types

import numpy as np

from dragonpilot.selfdrive.controls.lib.acm import coast_accel
from dragonpilot.selfdrive.controls.lib.stop_and_go import (StopAndGo, model_features, traj_even_accel, CRUISE, COAST, STOP,
                                                            STOPPED, LAUNCH, STOP_MARGIN, JERK_UP, KPH, A_EVEN_MIN)

DT = 0.05
T_IDXS = np.array([10.0 * (i / 32) ** 2 for i in range(33)])


def lead(d=0.0, v=0.0, status=True):
  return types.SimpleNamespace(status=status, dRel=d, vLead=v, aLeadK=0.0)


NO_LEAD = lead(status=False)


def cruise_traj(v):
  vt = np.full(len(T_IDXS), v)
  return model_features(T_IDXS, vt, np.cumsum(np.diff(T_IDXS, prepend=0) * vt))


def stop_traj(v, d):
  """模型規劃在 d 公尺外等減速停下。"""
  if d <= 0.05:
    vt = np.zeros(len(T_IDXS))
  else:
    a = v ** 2 / (2 * d)
    vt = np.maximum(v - a * T_IDXS, 0.0)
  x = np.concatenate([[0.0], np.cumsum(np.diff(T_IDXS) * (vt[1:] + vt[:-1]) / 2)])
  return model_features(T_IDXS, vt, x)


def go_traj():
  vt = np.minimum(1.5 * T_IDXS, 10.0)
  x = np.concatenate([[0.0], np.cumsum(np.diff(T_IDXS) * (vt[1:] + vt[:-1]) / 2)])
  return model_features(T_IDXS, vt, x)


def stay_traj():
  return model_features(T_IDXS, np.zeros(len(T_IDXS)), np.zeros(len(T_IDXS)))


def step(sg, v, feats, a_mpc=0.3, e2e=0.0, e2e_stop=False, lead_=NO_LEAD, ss_mpc=False, a_ego=0.0):
  return sg.update(v, a_mpc, ss_mpc, e2e, e2e_stop, feats, lead_, a_ego)


def test_never_more_throttle_than_mpc():
  rng = random.Random(1)
  sg = StopAndGo(DT)
  v = 10.0
  for _ in range(20000):
    a_mpc = rng.uniform(-3.0, 1.5)
    kind = rng.random()
    feats = cruise_traj(v) if kind < 0.4 else (stop_traj(v, rng.uniform(1, 80)) if kind < 0.8 else go_traj())
    l = lead(rng.uniform(2, 100), rng.uniform(0, 20), rng.random() > 0.5)
    out, _, _ = sg.update(v, a_mpc, False, rng.uniform(-3, 1), rng.random() > 0.8, feats, l)
    assert out <= a_mpc + 1e-9
    v = max(0.0, v + rng.uniform(-1, 1))


def test_passthrough_while_cruising():
  sg = StopAndGo(DT)
  for a in [0.5, -0.2, 0.8, -0.6, 0.1]:
    out, ss, used = step(sg, 14.0, cruise_traj(14.0), a_mpc=a, e2e=-0.8)
    assert out == a and not ss and not used
    assert sg.state == CRUISE


def test_highway_never_touched():
  sg = StopAndGo(DT)
  v = 90 * KPH
  for _ in range(100):
    out, _, used = step(sg, v, stop_traj(v, 60.0), a_mpc=0.3, e2e=-2.0)
    assert out == 0.3 and not used
  assert sg.state == CRUISE


def test_short_stop_blip_ignored():
  sg = StopAndGo(DT)
  v = 14.0
  for i in range(200):
    blip = 50 <= i < 57  # 0.35 s
    out, _, _ = step(sg, v, stop_traj(v, 40.0) if blip else cruise_traj(v), a_mpc=0.2, e2e=-0.5 if blip else 0.0)
    assert out == 0.2
  assert sg.state == CRUISE


def test_coast_only_lifts_off():
  sg = StopAndGo(DT)
  v = 12.0
  vt = np.maximum(v - 1.0 * T_IDXS, 0.3 * v - 0.5)   # 明顯減速但不會停
  x = np.cumsum(np.diff(T_IDXS, prepend=0) * vt)
  feats = model_features(T_IDXS, vt, x)
  outs = [step(sg, v, feats, a_mpc=0.4)[0] for _ in range(60)]
  assert sg.state == COAST
  assert abs(outs[-1] - coast_accel(v)) < 1e-6
  assert min(outs) >= coast_accel(v) - 1e-9


def test_closed_loop_red_light_stops_about_one_meter_short():
  # 模型計畫約 1 m/s² 停下；車輛 0.3 s 延遲 + 0.35 s 一階落後
  for v0, d0 in [(14.0, 98.0), (11.0, 60.0), (8.0, 32.0), (5.0, 20.0)]:
    sg = StopAndGo(DT)
    x, v, a = 0.0, v0, 0.0
    hist = [0.0] * 6
    a_min = 0.0
    for _ in range(int(40 / DT)):
      feats = stop_traj(v, max(d0 - x, 0.0)) if v > 0.05 else stay_traj()
      cmd, ss, _ = step(sg, v, feats, a_mpc=0.3, a_ego=a)
      hist.append(cmd)
      a += (hist.pop(0) - a) * DT / 0.35
      if ss and v < 0.5:
        a = min(a, -0.5)
      v = max(0.0, v + a * DT)
      x += v * DT
      if v > 0.5:
        a_min = min(a_min, a)
    assert sg.state == STOPPED
    short = d0 - x
    assert 0.5 < short < 1.5, (v0, d0, short)
    assert a_min > -2.0, (v0, d0, a_min)


def test_stop_profile_is_gentle_and_linear():
  sg = StopAndGo(DT)
  v, d = 14.0, 70.0
  outs = []
  x = 0.0
  for _ in range(40):
    outs.append(step(sg, v, stop_traj(v, d - x), a_mpc=0.3)[0])
    x += v * DT
  assert sg.state == STOP
  expect = -v ** 2 / (2 * (d - x - STOP_MARGIN))
  assert outs[-1] >= expect - 0.15
  assert np.max(np.abs(np.diff(outs))) <= 2.0 * DT + 1e-9


def test_standstill_holds_until_model_says_go():
  sg = StopAndGo(DT)
  for _ in range(40):
    out, ss, _ = step(sg, 0.0, stay_traj(), a_mpc=0.8)
    assert ss and out <= 0.0
  assert sg.holding
  outs = []
  for i in range(10):
    out, ss, _ = step(sg, 0.0, go_traj(), a_mpc=0.8)
    outs.append((out, ss))
  assert sg.state == LAUNCH
  assert outs[0][1] and not outs[-1][1]


def test_go_needs_model_not_saying_stop():
  sg = StopAndGo(DT)
  for _ in range(40):
    step(sg, 0.0, stay_traj())
  for _ in range(40):
    _, ss, _ = step(sg, 0.0, go_traj(), e2e_stop=True)
    assert ss
  assert sg.holding


def test_no_move_then_stop_after_launch():
  sg = StopAndGo(DT)
  for _ in range(40):
    step(sg, 0.0, stay_traj())
  for _ in range(10):
    step(sg, 0.0, go_traj(), a_mpc=0.8)
  assert sg.state == LAUNCH
  v = 3.0
  for _ in range(14):   # 0.7 s 的停止訊號：一般情況會停，起步後不會
    out, _, _ = step(sg, v, stop_traj(v, 15.0), a_mpc=0.8)
  assert sg.state == LAUNCH
  for _ in range(10):
    step(sg, v, stop_traj(v, 12.0), a_mpc=0.8)
  assert sg.state == STOP


def test_lead_owned_stop_left_to_mpc():
  sg = StopAndGo(DT)
  v = 12.0
  for _ in range(60):
    out, _, _ = step(sg, v, stop_traj(v, 30.0), a_mpc=-0.6, lead_=lead(25.0, 0.0))
    assert out == -0.6
  assert sg.state == CRUISE


def test_stopped_behind_lead_not_held():
  sg = StopAndGo(DT)
  for _ in range(40):
    out, ss, _ = step(sg, 0.0, stay_traj(), a_mpc=0.4, lead_=lead(6.0, 0.0), ss_mpc=False)
    assert out == 0.4 and not ss
  assert sg.state == CRUISE


def test_limited_band_needs_longer_signal_and_no_coast():
  sg = StopAndGo(DT)
  v = 70 * KPH
  for _ in range(15):   # 0.75 s
    step(sg, v, stop_traj(v, 80.0), a_mpc=0.2)
  assert sg.state == CRUISE
  for _ in range(10):
    step(sg, v, stop_traj(v, 75.0), a_mpc=0.2)
  assert sg.state == STOP


def test_urgent_e2e_braking_passes_immediately():
  sg = StopAndGo(DT)
  v = 12.0
  step(sg, v, cruise_traj(v), a_mpc=0.5)
  out, _, used = step(sg, v, stop_traj(v, 20.0), a_mpc=0.5, e2e=-2.0)
  assert sg.state == STOP
  assert out < 0.5 - 4.0 * DT


def test_release_ramps_back_to_mpc():
  sg = StopAndGo(DT)
  v = 12.0
  for i in range(40):
    step(sg, v, stop_traj(v, 40.0 - i * v * DT), a_mpc=0.3)
  assert sg.state == STOP
  low = sg.a_last
  outs = [step(sg, v, cruise_traj(v), a_mpc=0.3)[0] for _ in range(80)]
  assert sg.state == CRUISE
  assert np.max(np.diff(outs)) <= JERK_UP * DT + 1e-9
  assert outs[0] < 0.3 and outs[-1] == 0.3 and low < 0


class _CapnpLikeList:
  """模擬 capnp list：只能用整數索引，不能切片。"""
  def __init__(self, data):
    self._d = list(data)

  def __len__(self):
    return len(self._d)

  def __getitem__(self, i):
    if not isinstance(i, int):
      raise TypeError("an integer is required")
    return self._d[i]

  def __iter__(self):
    return iter(self._d)


def test_model_features_accepts_capnp_lists():
  vt = np.maximum(10.0 - 1.0 * T_IDXS, 0.0)
  x = np.concatenate([[0.0], np.cumsum(np.diff(T_IDXS) * (vt[1:] + vt[:-1]) / 2)])
  ref = model_features(T_IDXS, vt, x)
  got = model_features(T_IDXS, _CapnpLikeList(vt), _CapnpLikeList(x))
  assert got == ref and got[2] is not None


def test_creeping_up_to_stopped_lead_left_to_mpc():
  # 00000069 09:27：慢慢跟上停著的前車（11 m），模型停在前車後約 5 m → 不該當成紅燈
  sg = StopAndGo(DT)
  v = 12.5 / 3.6
  for _ in range(40):
    out, _, _ = step(sg, v, stop_traj(v, 6.0), a_mpc=-0.5, lead_=lead(11.3, 0.0))
    assert out == -0.5
  assert sg.state == CRUISE


def _coast_feats(v):
  vt = np.maximum(v - 1.0 * T_IDXS, 0.3 * v - 0.5)   # 明顯減速但不會停
  x = np.cumsum(np.diff(T_IDXS, prepend=0) * vt)
  return model_features(T_IDXS, vt, x)


def test_coast_brakes_with_even_decel_from_trajectory():
  # 試車 1130 23:09/23:16：模型持續要求減速 → 用軌跡平均減速度一路等減速，不照 e2e 越近越重
  sg = StopAndGo(DT)
  v = 12.0
  feats = _coast_feats(v)
  vmin, _, _, x_vmin = feats
  a_even = traj_even_accel(v, vmin, x_vmin)
  assert -1.2 < a_even < -0.8
  outs = [step(sg, v, feats, a_mpc=0.3, e2e=-0.6)[0] for _ in range(100)]
  assert sg.state == COAST
  assert abs(outs[-1] - a_even) < 0.01
  assert np.max(np.abs(np.diff(outs))) <= 2.0 * DT + 1e-9
  # e2e 一下輕一下重：等減速維持不變
  outs = [step(sg, v, feats, a_mpc=0.3, e2e=(-0.2 if i % 20 < 10 else -0.95))[0] for i in range(80)]
  assert max(outs) - min(outs) < 0.01


def test_even_decel_is_capped():
  sg = StopAndGo(DT)
  v = 14.0
  vt = np.maximum(v - 3.0 * T_IDXS, 0.25 * v)      # 很急的減速但不會停
  x = np.cumsum(np.diff(T_IDXS, prepend=0) * vt)
  feats = model_features(T_IDXS, vt, x)
  outs = [step(sg, v, feats, a_mpc=0.3, e2e=-1.5)[0] for _ in range(100)]
  assert sg.state == COAST
  assert min(outs) >= A_EVEN_MIN - 1e-9
  assert abs(outs[-1] - A_EVEN_MIN) < 0.01


def test_urgent_uses_e2e_only_when_much_heavier_than_even():
  sg = StopAndGo(DT)
  v = 12.0
  feats = _coast_feats(v)
  a_even = traj_even_accel(v, feats[0], feats[3])
  outs = [step(sg, v, feats, a_mpc=0.3, e2e=-1.2)[0] for _ in range(60)]
  assert sg.state == COAST
  assert abs(outs[-1] - a_even) < 0.01             # e2e 只比等減速重一點 → 仍等減速
  outs = [step(sg, v, feats, a_mpc=0.3, e2e=-2.5)[0] for _ in range(60)]
  assert abs(outs[-1] - (-2.5)) < 1e-6             # 真的來不及 → 採用 e2e


def test_coast_allowed_60_to_80_kph_after_1s():
  # 23:07：74 km/h 模型要減速 4 s 卻沒反應
  v = 74 * KPH
  vt = np.maximum(v - 1.5 * T_IDXS, 0.2 * v)
  x = np.cumsum(np.diff(T_IDXS, prepend=0) * vt)
  feats = model_features(T_IDXS, vt, x)
  sg = StopAndGo(DT)
  for _ in range(int(0.9 / DT)):
    step(sg, v, feats, a_mpc=0.0)
  assert sg.state == CRUISE
  for _ in range(4):
    step(sg, v, feats, a_mpc=0.0)
  assert sg.state == COAST
  sg = StopAndGo(DT)
  for _ in range(40):
    step(sg, 85 * KPH, feats, a_mpc=0.0)
  assert sg.state == CRUISE                         # 80 km/h 以上不介入


def test_far_stop_point_not_braking_harder_than_model():
  # 23:04：56 km/h，模型停止點估 60 m（實際約 80 m），e2e 只要 -1.45 → 不該 -2.3
  sg = StopAndGo(DT)
  v = 56 * KPH
  outs = []
  while sg.state != STOP:
    step(sg, v, stop_traj(v, 60.0), a_mpc=0.5, e2e=-1.45)
    sg.odo = 0.0                       # 測試用：停止點固定在 60 m
  sg.x_stop_world = None
  outs.append(step(sg, v, stop_traj(v, 60.0), a_mpc=0.5, e2e=-1.45)[0])
  # 不比 e2e 重超過 0.2，但最輕也要能停在 1.3 倍距離內（≈ -1.9，原本 -2.4）
  a_far = -(v ** 2) / (2 * 1.3 * (60.0 - STOP_MARGIN - v * 0.5))
  a_raw = -((v - 0) ** 2) / (2 * (60.0 - STOP_MARGIN - v * 0.5))   # 沒有上限時的曲線 ≈ -2.4
  assert abs(outs[0] - min(-1.45 - 0.2, a_far)) < 0.05
  assert outs[0] > a_raw + 0.5
  # 接近後（< 40 m）照停止點曲線
  sg2 = StopAndGo(DT)
  v = 30 * KPH
  for _ in range(40):
    out = step(sg2, v, stop_traj(v, 20.0), a_mpc=0.5, e2e=-0.5)[0]
  assert out < -1.0


def test_coast_brake_needs_sustained_e2e():
  sg = StopAndGo(DT)
  v = 12.0
  feats = _coast_feats(v)
  for _ in range(20):
    step(sg, v, feats, a_mpc=0.3, e2e=0.0)
  assert sg.state == COAST
  outs = []
  for i in range(30):
    e = -0.7 if i < 8 else 0.0      # 0.4 s 的 e2e 減速 → 不煞
    outs.append(step(sg, v, feats, a_mpc=0.3, e2e=e)[0])
  assert min(outs) >= coast_accel(v) - 1e-9


def test_low_speed_coast_keeps_gentle_e2e_follow():
  # 35 km/h 以下（多半是轉彎減速）：照舊跟 e2e，最多 -0.8
  sg = StopAndGo(DT)
  v = 8.0
  feats = _coast_feats(v)
  outs = [step(sg, v, feats, a_mpc=0.3, e2e=-0.95)[0] for _ in range(80)]
  assert sg.state == COAST
  assert abs(outs[-1] - (-0.8)) < 1e-6


def test_even_decel_not_much_heavier_than_e2e():
  sg = StopAndGo(DT)
  v = 14.0
  vt = np.maximum(v - 3.0 * T_IDXS, 0.25 * v)
  x = np.cumsum(np.diff(T_IDXS, prepend=0) * vt)
  feats = model_features(T_IDXS, vt, x)
  outs = [step(sg, v, feats, a_mpc=0.3, e2e=-0.6)[0] for _ in range(100)]
  assert sg.state == COAST
  assert abs(outs[-1] - (-0.6 - 0.5)) < 0.01
