from types import SimpleNamespace

import numpy as np

from dragonpilot.selfdrive.controls.lib.lead_predict import MODEL_T, RADAR_TO_CAMERA, blend_lead_speed

T = np.array([10.0 * (i / 12) ** 2 for i in range(13)])


def lead(d=30.0, v=10.0, a=0.0, radar=True):
  return SimpleNamespace(status=True, dRel=d, vLead=v, aLeadK=a, radar=radar)


def model(d=30.0, v=10.0, dv=0.0, prob=0.95):
  return SimpleNamespace(x=list(d + RADAR_TO_CAMERA + v * MODEL_T), v=list(v + dv * MODEL_T / 10.0), prob=prob)


def traj(v, a):
  return np.clip(v + a * T, 0.0, None)


def test_starts_at_radar_speed_and_never_negative():
  for a in (-3.0, 0.0, 2.0):
    out = blend_lead_speed(traj(5.0, a), 8.0, lead(v=5.0, a=a), model(v=6.0, dv=-20.0), T)
    assert abs(out[0] - 5.0) < 1e-9 and out.min() >= 0.0


def test_overshoot_reduced_when_model_says_slower():
  v = traj(5.0, 1.0)
  out = blend_lead_speed(v, 5.0, lead(v=5.0, a=1.0), model(v=5.0, dv=1.0), T)
  assert np.all(out[1:] < v[1:])


def test_never_more_optimistic_while_lead_brakes():
  rng = np.random.default_rng(0)
  for _ in range(2000):
    v, a = rng.uniform(1, 18), rng.uniform(-4.0, -0.5)
    base = traj(v, a)
    out = blend_lead_speed(base, rng.uniform(0, 35), lead(v=v, a=a), model(v=v, dv=rng.uniform(-20, 20)), T)
    assert np.all(out <= base + 1e-9)


def test_no_effect_when_not_matching():
  v = traj(10.0, 0.5)
  for l, m, ego in ((lead(), model(v=15.0, dv=-5), 10.0), (lead(), model(d=45.0, dv=-5), 10.0), (lead(), model(dv=-5, prob=0.4), 10.0),
                    (lead(radar=False), model(dv=-5), 10.0), (lead(), model(dv=-5), 25.0), (lead(), None, 10.0),
                    (lead(), SimpleNamespace(x=[], v=[], prob=0.9), 10.0), (lead(), model(dv=float('nan')), 10.0)):
    assert np.array_equal(blend_lead_speed(v, ego, l, m, T), v)
