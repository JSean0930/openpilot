from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.longitudinal_planner import early_stop
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE


def lead(d, v=0.0, present=True, radar=True):
  return NS(present=present, radar=radar, dRel=d, vLead=v)


def test_creeping_into_stopped_lead_stops():
  assert early_stop(0.3, lead(STOP_DISTANCE - 0.5), -0.2)


def test_not_when_far_moving_or_going():
  assert not early_stop(0.3, lead(STOP_DISTANCE + 1.0), -0.2)   # still room
  assert not early_stop(0.3, lead(STOP_DISTANCE - 0.5, v=1.0), -0.2)  # lead moving
  assert not early_stop(1.5, lead(STOP_DISTANCE - 0.5), -0.2)   # too fast, MPC brakes
  assert not early_stop(0.3, lead(STOP_DISTANCE - 0.5), 0.5)    # plan wants to go
  assert not early_stop(0.3, lead(STOP_DISTANCE - 0.5, radar=False), -0.2)
