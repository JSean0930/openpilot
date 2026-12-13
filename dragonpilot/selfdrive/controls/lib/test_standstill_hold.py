from types import SimpleNamespace

import numpy as np

from dragonpilot.selfdrive.controls.lib.standstill_hold import StandstillHold


def lead(d, v, status=True):
  return SimpleNamespace(status=status, dRel=d, vLead=v, aLeadK=0.0)


def stopped(n=20, d=2.3):
  h = StandstillHold()
  for _ in range(n):
    h.update(0.0, lead(d, 0.0), 0.0, True)
  assert h.holding
  return h


def test_radar_noise_does_not_release():
  h = stopped()
  rng = np.random.default_rng(0)
  for _ in range(2000):
    a, stop = h.update(0.0, lead(2.3 + rng.uniform(-0.08, 0.08), rng.uniform(-0.42, 0.42)), 0.3, False)
    assert stop and a <= 0.0


def test_real_departure_releases_quickly():
  h = stopped()
  d = 2.3
  for k in range(1, 40):
    v = 1.5 * k * 0.05
    d += v * 0.05
    a, stop = h.update(0.0, lead(d, v), 0.5, False)
    if not stop:
      break
  assert a == 0.5 and k * 0.05 <= 0.6


def test_slow_creep_away_releases():
  h = stopped()
  d = 2.3
  for _ in range(400):
    d += 0.1 * 0.05
    _, stop = h.update(0.0, lead(d, 0.1), 0.2, False)
    if not stop:
      break
  assert not stop and d < 3.4


def test_lead_dropout():
  h = stopped()
  for _ in range(8):
    assert h.update(0.0, lead(0.0, 0.0, False), 0.5, False) == (0.0, True)
  assert h.update(0.0, lead(2.3, 0.0), 0.5, False)[1]
  for _ in range(12):
    out = h.update(0.0, lead(0.0, 0.0, False), 0.5, False)
  assert out == (0.5, False)


def test_passthrough_while_moving_or_far():
  h = StandstillHold()
  for _ in range(50):
    assert h.update(3.0, lead(5.0, 3.0), 0.7, False) == (0.7, False)
  for _ in range(50):
    assert h.update(0.0, lead(9.0, 0.0), 0.4, False) == (0.4, False)
  for _ in range(50):
    h.update(0.0, lead(9.0, 0.0), 0.0, True)
  assert not h.holding


def test_never_weakens_braking():
  h = stopped()
  assert h.update(0.0, lead(2.3, 0.0), -1.0, True) == (-1.0, True)


def test_rearm_after_lead_stops_again():
  h = stopped()
  for _ in range(3):
    h.update(0.0, lead(2.6, 0.9), 0.3, False)
  assert not h.holding
  for _ in range(30):
    h.update(0.0, lead(2.9, 0.0), 0.0, True)
  assert h.holding


def test_closer_object_does_not_release():
  h = stopped(d=4.5)
  for _ in range(100):
    assert h.update(0.0, lead(1.5, 0.0), 0.3, False) == (0.0, True)


def test_pre_release_lightens_brake_but_keeps_holding():
  h = stopped()
  for _ in range(3):
    a, stop = h.update(0.0, lead(2.3, 0.3), 0.0, True)
  assert h.holding and (a, stop) == (0.0, True)
  assert h.pre_release(a, stop) == (-0.7, False)
  a_slope, _ = h.pre_release(a, stop, pitch=0.05)
  assert -1.25 < a_slope < -1.15
  assert h.pre_release(a, stop, pitch=0.2) == (0.0, True)  # 陡坡不預鬆
  for _ in range(25):
    a, stop = h.update(0.0, lead(2.3, 0.0), 0.0, True)
  assert h.pre_release(a, stop) == (0.0, True)             # 前車沒走 → 恢復停等
