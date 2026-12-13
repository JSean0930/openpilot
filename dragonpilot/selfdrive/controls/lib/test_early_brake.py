from types import SimpleNamespace

import numpy as np

from dragonpilot.selfdrive.controls.lib.early_brake import brake_jerk_factor, early_brake


def lead(d, a, status=True, radar=True):
  return SimpleNamespace(status=status, dRel=d, vLead=3.0, aLeadK=a, radar=radar)


def test_never_increases_accel_or_jerk_factor():
  rng = np.random.default_rng(0)
  for _ in range(5000):
    v, a, l = rng.uniform(0, 35), rng.uniform(-3.5, 2), lead(rng.uniform(1, 80), rng.uniform(-5, 3))
    jf = rng.choice([0.1, 0.5, 0.75, 1.0])
    assert early_brake(a, v, l) <= a
    assert brake_jerk_factor(jf, v, l) <= jf


def test_bounded_and_mpc_hard_brake_kept():
  assert early_brake(0.5, 5.0, lead(6.0, -5.0)) == -1.0
  assert early_brake(-2.5, 5.0, lead(6.0, -5.0)) == -2.5


def test_no_effect_at_speed_far_or_without_lead():
  for l, v in ((lead(20.0, -2.0), 14.0), (lead(30.0, -2.0), 5.0), (lead(5.0, -2.0, False), 5.0), (lead(5.0, -2.0, radar=False), 5.0), (None, 5.0),
               (lead(6.0, 0.5), 5.0), (lead(3.0, -2.0), 0.2)):
    assert early_brake(0.4, v, l) == 0.4
  assert brake_jerk_factor(0.75, 14.0, lead(20.0, -2.0)) == 0.75
  assert brake_jerk_factor(0.75, 5.0, lead(10.0, 0.0)) == 0.75
  assert abs(brake_jerk_factor(0.75, 5.0, lead(10.0, -1.0)) - 0.15) < 1e-9


def test_continuous_in_lead_accel():
  out = [early_brake(1.0, 5.0, lead(6.0, a)) for a in np.arange(0.0, -2.0, -0.01)]
  assert np.abs(np.diff(out)).max() < 0.05
