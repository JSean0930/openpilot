from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.early_brake import brake_jerk_factor, early_brake


def lead(d, v=0.0, a=0.0, present=True, radar=True):
  return NS(present=present, radar=radar, dRel=d, vLead=v, aLeadK=a)


def test_early_brake_follows_decelerating_lead():
  assert early_brake(0.0, 5.0, lead(6.0, v=4.0, a=-1.0)) < -0.3
  assert early_brake(0.4, 5.0, lead(20.0, v=4.0, a=-0.6)) == 0.          # lift off within LIFT_D, gap loose
  assert early_brake(0.4, 20.0, lead(10.0, v=19.0, a=-0.6)) == 0.4       # above 50 km/h: untouched
  assert early_brake(0.4, 5.0, lead(10.0, v=4.0, a=0.0)) == 0.4          # lead not braking
  assert early_brake(-2.0, 5.0, lead(6.0, v=4.0, a=-1.0)) == -2.0        # never above the plan, keeps hard braking
  assert early_brake(0.4, 5.0, lead(10.0, v=4.0, a=-1.0, radar=False)) == 0.4


def test_brake_jerk_factor():
  assert abs(brake_jerk_factor(0.75, 5.0, lead(10.0, a=-1.0)) - 0.15) < 1e-9
  assert brake_jerk_factor(0.75, 5.0, lead(10.0, a=0.0)) == 0.75
  assert brake_jerk_factor(0.75, 20.0, lead(10.0, a=-1.0)) == 0.75
  assert brake_jerk_factor(0.75, 5.0, None) == 0.75
