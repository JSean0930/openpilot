import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import KalmanParams, Track

KP = KalmanParams(DT_MDL)


def run(v_lead, v_ego):
  t = Track(0, float(v_lead[0]), KP)
  a = []
  for v in v_lead:
    t.update(10.0, 0.0, float(v - v_ego), float(v), v_ego)
    a.append(t.aLeadK)
  return np.array(a)


def lead_braking(v0=5.0, decel=-2.0, t_brake=3.0, n=120):
  t = np.arange(n) * DT_MDL
  return np.maximum(v0 + decel * np.clip(t - t_brake, 0, None), 0.0)


def first_below(a, th, start):
  idx = np.nonzero(a[start:] < th)[0]
  return (idx[0] + start) if len(idx) else None


def test_high_speed_unchanged():
  # above 15 m/s the adaptive gain is off: identical to the stock KF (v_ego defaults to 100)
  v = 30.0 + np.sin(np.arange(200) * 0.1)
  stock = Track(0, float(v[0]), KP)
  hl = Track(0, float(v[0]), KP)
  for x in v:
    stock.update(10.0, 0.0, 0.0, float(x))
    hl.update(10.0, 0.0, 0.0, float(x), 30.0)
    assert hl.aLeadK == stock.aLeadK


def test_low_speed_detects_braking_sooner():
  v = lead_braking()
  start = int(3.0 / DT_MDL)
  fast = first_below(run(v, 5.0), -0.8, start)
  slow = first_below(run(v, 30.0), -0.8, start)  # v_ego 30: stock gain
  assert fast is not None and slow is not None
  assert fast < slow


def test_stopped_lead_accel_cleared():
  # lead brakes to a stop at t=5.5 s; afterwards the stock KF keeps a decaying (then rebounding) accel
  v = lead_braking(n=200)
  stop = int(5.6 / DT_MDL)
  hl = run(v, 0.0)
  stock = run(v, 30.0)  # v_ego 30: stock KF
  assert np.all(hl[stop:] == 0.0)
  assert np.max(np.abs(stock[stop:stop + 20])) > 0.3
