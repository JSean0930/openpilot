#!/usr/bin/env python3
"""開環重播：用同一份 1.0 rlog 的輸入，分別跑原版與移植版橫向控制器，比較輸出扭力。
需在含移植 commit 的 1.0 原始碼根目錄執行（原版控制器從 --stock-torque 檔載入）。
python lat_replay.py --stock-torque stock_latcontrol_torque.py <rlog...>"""
import argparse, re, glob, importlib.util, math, os, sys
from types import SimpleNamespace as NS
import numpy as np
from openpilot.tools.lib.logreader import LogReader
from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, MAX_LATERAL_JERK, get_max_lateral_jerk
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque as New
LAT_SMOOTH_SECONDS = 0.0  # 同 1.0 modeld.py（避免載入 tinygrad）

LC = ('laneChangeStarting', 'laneChangeFinishing')


def _seg_key(p):
  m = re.search(r'(.*)--(\d+)/[^/]*$', p)
  return (m.group(1), int(m.group(2))) if m else (p, 0)


def expand(ps):
  out = []
  for p in ps:
    out += sorted(glob.glob(os.path.join(p, '**', 'rlog*'), recursive=True), key=_seg_key) if os.path.isdir(p) else sorted(glob.glob(p), key=_seg_key)
  return [x for x in out if not os.path.basename(x).startswith('._')]


def main():
  ap = argparse.ArgumentParser(); ap.add_argument('--stock-torque', required=True); ap.add_argument('logs', nargs='+'); a = ap.parse_args()
  spec = importlib.util.spec_from_file_location('stock_lt', a.stock_torque); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
  files = expand(a.logs)
  CP = None
  for f in files:
    for msg in LogReader(f):
      if msg.which() == 'carParams':
        CP = msg.carParams; break
    if CP is not None: break
  if CP is None: sys.exit('rlog 裡找不到 carParams')
  print('車型', CP.carFingerprint, '控制', CP.steerControlType, CP.lateralTuning.which())
  CI = interfaces[CP.carFingerprint](CP); VM = VehicleModel(CP)
  ctl = {'stock': m.LatControlTorque(CP, CI, DT_CTRL), 'port': New(CP, CI, DT_CTRL)}
  dcurv = {'stock': 0., 'port': 0.}
  st = dict(cs=None, cc=None, md=None, vp=None, ld=None, tp=None)
  rec = []
  for f in files:
    for msg in LogReader(f):
      w = msg.which()
      if w == 'carState': st['cs'] = msg.carState
      elif w == 'carControl': st['cc'] = msg.carControl
      elif w == 'modelV2': st['md'] = msg.modelV2
      elif w == 'vehicleParameters': st['vp'] = msg.vehicleParameters
      elif w == 'lateralDelay': st['ld'] = msg.lateralDelay
      elif w == 'lateralTorqueParameters': st['tp'] = msg.lateralTorqueParameters
      elif w == 'controlsState' and None not in (st['cs'], st['cc'], st['md'], st['vp']):
        cs, cc, md, vp = st['cs'], st['cc'], st['md'], st['vp']
        VM.update_params(max(vp.stiffnessFactor, 0.1), max(vp.steerRatio, 0.1))
        lp = NS(angleOffsetDeg=vp.angleOffsetDeg, roll=vp.roll)
        cur = -VM.calc_curvature(math.radians(cs.steeringAngleDeg - vp.angleOffsetDeg), cs.vEgo, vp.roll)
        tp = st['tp']
        lat_delay = (st['ld'].lateralDelay if st['ld'] is not None else CP.steerActuatorDelay) + LAT_SMOOTH_SECONDS
        lc = str(md.meta.laneChangeState) in LC
        out = {}
        for k, c in ctl.items():
          if tp is not None and tp.useParams:
            c.update_torque_parameters(tp.latAccelFactorFiltered, tp.latAccelOffsetFiltered, tp.frictionCoefficientFiltered)
          if not cc.latActive: c.reset()
          new = md.action.desiredCurvature if cc.latActive else cur
          jl = MAX_LATERAL_JERK if k == 'stock' else get_max_lateral_jerk(cs.vEgo, lc)
          dcurv[k], lim = clip_curvature(cs.vEgo, dcurv[k], new, vp.roll, max_lateral_jerk=jl) if k == 'port' else clip_curvature(cs.vEgo, dcurv[k], new, vp.roll)
          tq, _, lg = c.update(cc.latActive, cs, VM, lp, False, dcurv[k], lim, lat_delay)
          out[k] = (tq, dcurv[k] * cs.vEgo ** 2)
        rec.append((msg.logMonoTime * 1e-9, cs.vEgo * 3.6, cc.latActive, cs.steeringPressed, cs.steeringTorque, lc,
                    cc.actuators.torque, out['stock'][0], out['port'][0], out['stock'][1], out['port'][1]))
  R = np.array(rec, dtype=float)
  t, kph, act, pr, dtq, lc, logged, s, p, sa, pa = R.T
  ok = act > 0
  print(f'橫向作動 {ok.sum() * 0.01 / 60:.1f} 分鐘；樣本 {len(R)}')
  print(f'重播還原度：原版重播 vs 記錄扭力 |差| 平均 {np.mean(np.abs(s[ok] - logged[ok])):.4f}，相關係數 {np.corrcoef(s[ok], logged[ok])[0, 1]:.3f}')
  def row(name, mask):
    if mask.sum() < 100: print(f'{name:<22} 樣本不足（{mask.sum()}）'); return
    dS, dP = np.abs(np.diff(s[mask])).sum(), np.abs(np.diff(p[mask])).sum()
    fl = lambda x: np.sum(np.sign(x[1:]) * np.sign(x[:-1]) < 0) / (mask.sum() * 0.01 / 60)
    print(f'{name:<22} 秒數 {mask.sum() * 0.01:6.0f}  |扭力| 原 {np.mean(np.abs(s[mask])):.3f} 移 {np.mean(np.abs(p[mask])):.3f}  '
          f'扭力總變動 {100 * (dP - dS) / max(dS, 1e-9):+5.0f}%  換向/分 原 {fl(s[mask]):5.1f} 移 {fl(p[mask]):5.1f}  '
          f'差 P95 {np.percentile(np.abs(p[mask] - s[mask]), 95):.3f}')
  base = ok & (pr == 0) & (lc == 0)
  row('直線 >58 km/h', base & (kph > 58) & (np.abs(sa) < 0.3))
  for lo, hi in [(0, 30), (30, 50), (50, 70), (70, 80), (80, 200)]:
    row(f'彎道 {lo}-{hi} km/h', base & (kph >= lo) & (kph < hi) & (np.abs(sa) > 0.5))
  row('變道中', ok & (lc > 0))
  opp = ok & (pr > 0) & (dtq * -s < 0)
  row('手扶反向', opp)
  # 低速出力提前量：移植版扭力相對原版的時間超前
  low = base & (kph < 30)
  if low.sum() > 500:
    x, y = s[low] - s[low].mean(), p[low] - p[low].mean()
    best = max(range(0, 30), key=lambda k: np.dot(y[:len(y) - k], x[k:]))
    print(f'低速 <30 km/h：移植版扭力比原版提早約 {best * 10} ms')
  # 變道：期望橫向加速度的 jerk
  if (ok & (lc > 0)).sum() > 50:
    for name, arr in (('原', sa), ('移', pa)):
      j = np.abs(np.diff(arr) / np.maximum(np.diff(t), 1e-3))[(ok & (lc > 0))[1:]]
      print(f'變道期望 jerk {name}：P95 {np.percentile(j, 95):.2f}  最大 {j.max():.2f} m/s³')
  hw = ok & (kph > 80)
  if hw.sum() > 100:
    for name, arr in (('原', sa), ('移', pa)):
      j = np.abs(np.diff(arr) / np.maximum(np.diff(t), 1e-3))[hw[1:]]
      print(f'>80 km/h 期望 jerk {name}：P99 {np.percentile(j, 99):.2f}  最大 {j.max():.2f} m/s³')
    d = np.abs(pa - sa)[hw & (lc == 0)]
    print(f'>80 km/h 非變道 期望橫向加速度差：P95 {np.percentile(d, 95):.3f}  P99 {np.percentile(d, 99):.3f}  最大 {d.max():.3f} m/s²；差>0.05 的時間 {100 * np.mean(d > 0.05):.1f}%')


if __name__ == '__main__':
  main()
