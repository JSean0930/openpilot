from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.longitudinal_planner import soft_stop
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE


def lead(d, v=0.0, a=0.0, present=True, radar=True):
  return NS(present=present, radar=radar, dRel=d, vLead=v, aLeadK=a)


def test_soft_stop_eases_with_room():
  out = soft_stop(-1.0, 1.5, lead(STOP_DISTANCE + 3.0))
  assert -1.0 < out < 0.


def test_soft_stop_never_brakes_more_or_when_tight():
  assert soft_stop(-0.1, 1.5, lead(STOP_DISTANCE + 3.0)) == -0.1        # only eases
  assert soft_stop(-1.5, 2.0, lead(STOP_DISTANCE + 0.6)) == -1.5        # no room, keep the plan
  assert soft_stop(-1.0, 1.5, lead(STOP_DISTANCE + 3.0, v=1.0)) == -1.0  # lead moving
  assert soft_stop(-1.0, 4.0, lead(STOP_DISTANCE + 3.0)) == -1.0        # too fast
  assert soft_stop(-1.0, 1.5, lead(STOP_DISTANCE + 3.0, radar=False)) == -1.0
  assert soft_stop(0.3, 1.5, lead(STOP_DISTANCE + 3.0)) == 0.3
