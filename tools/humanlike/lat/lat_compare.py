#!/usr/bin/env python3
"""橫向前後比較：python lat_compare.py --before <rlog...> --after <rlog...>
在 openpilot 1.0 原始碼根目錄執行（需要 openpilot.tools.lib.logreader）。
rlog 可給檔案、資料夾（遞迴找 rlog*）或萬用字元。只統計 latActive、Toyota torque 控制。"""
import argparse, re, glob, os, sys
import numpy as np

try:
  from openpilot.tools.lib.logreader import LogReader
except ImportError:
  from tools.lib.logreader import LogReader  # 0.11.x

BANDS = [(0, 30), (30, 50), (50, 70), (70, 80), (80, 200)]
LC_ACTIVE = ('laneChangeStarting', 'laneChangeFinishing')


def _seg_key(p):
  m = re.search(r'(.*)--(\d+)/[^/]*$', p)
  return (m.group(1), int(m.group(2))) if m else (p, 0)


def expand(paths):
  out = []
  for p in paths:
    if os.path.isdir(p):
      out += sorted(glob.glob(os.path.join(p, '**', 'rlog*'), recursive=True), key=_seg_key)
    else:
      out += sorted(glob.glob(p), key=_seg_key) or [p]
  return [x for x in out if not os.path.basename(x).startswith('._')]


def load(files):
  rows = []
  for f in expand(files):
    st = dict(v=0., pressed=False, dtq=0., fault=False, lat=False, lc='off', tq=0.)
    try:
      for m in LogReader(f):
        w = m.which()
        if w == 'carState':
          cs = m.carState
          st.update(v=cs.vEgo, pressed=cs.steeringPressed, dtq=cs.steeringTorque, fault=cs.steerFaultTemporary)
        elif w == 'carControl':
          st.update(lat=m.carControl.latActive, tq=m.carControl.actuators.torque)
        elif w == 'modelV2':
          st['lc'] = str(m.modelV2.meta.laneChangeState)
        elif w == 'controlsState':
          lcs = m.controlsState.lateralControlState
          if lcs.which() != 'torqueState':
            continue
          t = lcs.torqueState
          rows.append((m.logMonoTime * 1e-9, st['v'] * 3.6, st['lat'], st['pressed'], st['dtq'], st['fault'], st['lc'] in LC_ACTIVE,
                       st['tq'], t.desiredLateralAccel, t.actualLateralAccel, t.desiredLateralJerk, t.saturated))
    except Exception as e:  # noqa: BLE001
      print(f'略過 {f}: {e}', file=sys.stderr)
  if not rows:
    return None
  a = np.array(rows, dtype=object)
  return {k: np.array(a[:, i], dtype=float) for i, k in enumerate(
    ['t', 'kph', 'lat', 'pressed', 'dtq', 'fault', 'lc', 'tq', 'des', 'act', 'djerk', 'sat'])}


def lag_s(des, act, dt=0.01, max_s=1.0):
  if len(des) < 300 or np.std(des) < 1e-3:
    return float('nan')
  d, a = des - des.mean(), act - act.mean()
  best, bi = -1e9, 0
  for k in range(int(max_s / dt)):
    c = np.dot(d[:len(d) - k], a[k:]) / (len(d) - k)
    if c > best:
      best, bi = c, k
  return bi * dt


def metrics(D):
  dt = np.diff(D['t'], prepend=D['t'][0])
  ok = (D['lat'] > 0) & (dt > 0) & (dt < 0.05)
  r = {}
  r['橫向作動時間 min'] = ok.sum() * 0.01 / 60
  err = D['des'] - D['act']
  tq_rate = np.abs(np.diff(D['tq'], prepend=D['tq'][0])) / np.maximum(dt, 1e-3)
  base = ok & (D['pressed'] == 0) & (D['lc'] == 0)
  # 1) 直線晃動（7fc193a / b07682d 高速）
  s = base & (D['kph'] > 58) & (np.abs(D['des']) < 0.3) & (np.abs(D['djerk']) < 0.3)
  r['直線 誤差 RMS m/s²'] = float(np.sqrt(np.mean(err[s] ** 2))) if s.any() else np.nan
  r['直線 實際橫向加速度 RMS m/s²'] = float(np.sqrt(np.mean(D['act'][s] ** 2))) if s.any() else np.nan
  r['直線 扭力變化率 P95 /s'] = float(np.percentile(tq_rate[s], 95)) if s.any() else np.nan
  sign = np.sign(D['tq'][s]); sign = sign[sign != 0]
  r['直線 扭力換向 次/分'] = float(np.sum(sign[1:] != sign[:-1]) / max(s.sum() * 0.01 / 60, 1e-6)) if s.any() else np.nan
  # 2) 彎道追隨與延遲（b07682d 低速預判）
  for lo, hi in BANDS:
    b = base & (D['kph'] >= lo) & (D['kph'] < hi)
    c = b & (np.abs(D['des']) > 0.5)
    r[f'{lo}-{hi} 彎道 |誤差| 平均'] = float(np.mean(np.abs(err[c]))) if c.sum() > 50 else np.nan
    r[f'{lo}-{hi} 追隨延遲 s'] = lag_s(D['des'][b], D['act'][b])
  # 3) 高速 jerk（b07682d）與變道（5d4e14b）
  act_jerk = np.abs(np.gradient(D['act'], D['t'])) if len(D['t']) > 2 else np.zeros_like(D['act'])
  act_jerk = np.convolve(act_jerk, np.ones(20) / 20, mode='same')
  h = base & (D['kph'] > 80)
  r['>80 實際橫向 jerk P99 m/s³'] = float(np.percentile(act_jerk[h], 99)) if h.any() else np.nan
  l = ok & (D['lc'] > 0)
  r['變道 實際橫向 jerk P95 m/s³'] = float(np.percentile(act_jerk[l], 95)) if l.any() else np.nan
  r['變道 實際橫向 jerk 最大 m/s³'] = float(np.max(act_jerk[l])) if l.any() else np.nan
  r['變道 秒數'] = float(l.sum() * 0.01)
  # 4) 手扶退讓（7fc193a）
  p = ok & (D['pressed'] > 0)
  opp = p & (D['dtq'] * D['tq'] < 0)
  r['手扶 時間比例 %'] = float(100 * p.sum() / max(ok.sum(), 1))
  r['手扶反向 平均駕駛扭力'] = float(np.mean(np.abs(D['dtq'][opp]))) if opp.any() else np.nan
  r['手扶反向 平均 OP 扭力'] = float(np.mean(np.abs(D['tq'][opp]))) if opp.any() else np.nan
  # 5) 安全面
  r['飽和 %'] = float(100 * np.sum(D['sat'][ok] > 0) / max(ok.sum(), 1))
  f = D['fault'] > 0
  r['steerFaultTemporary 次數'] = int(np.sum(f[1:] & ~f[:-1]))
  return r


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('--before', nargs='+', required=True)
  ap.add_argument('--after', nargs='+', required=True)
  args = ap.parse_args()
  B, A = load(args.before), load(args.after)
  if B is None or A is None:
    sys.exit('找不到 torqueState 資料（車要是 torque 控制、rlog 要有 controlsState）')
  mb, ma = metrics(B), metrics(A)
  print(f'{"指標":<28}{"移植前":>12}{"移植後":>12}{"變化":>10}')
  for k in mb:
    b, a = mb[k], ma[k]
    ch = '' if not (np.isfinite(b) and np.isfinite(a)) or b == 0 else f'{100 * (a - b) / abs(b):+.0f}%'
    print(f'{k:<28}{b:>12.3f}{a:>12.3f}{ch:>10}')


if __name__ == '__main__':
  main()
