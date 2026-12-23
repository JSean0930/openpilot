from types import SimpleNamespace

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState, STOP_HOLD_DELAY


def make_cp():
  return SimpleNamespace(stopAccel=-2.0, longitudinalTuning=SimpleNamespace(kiBP=[2., 5.], kiV=[0.5, 0.25]))


def cs(v, standstill=False):
  return SimpleNamespace(vEgo=v, aEgo=0., brakePressed=False, standstill=standstill,
                         cruiseState=SimpleNamespace(standstill=False))


def run(lc, v, n, standstill=False, should_stop=True):
  out = 0.
  for _ in range(n):
    out = lc.update(True, cs(v, standstill), -0.3, should_stop, (-3.5, 2.0))
  return out


class TestStopFinish:
  def test_rolling_ramps_to_light_floor(self):
    lc = LongControl(make_cp())
    lc.last_output_accel = -0.25
    out = run(lc, 0.25, 200)
    assert lc.long_control_state == LongCtrlState.stopping
    assert abs(out - -0.5) < 1e-6

  def test_faster_roll_brakes_firmer(self):
    lc = LongControl(make_cp())
    lc.last_output_accel = -0.25
    assert abs(run(lc, 0.8, 200) - -1.0) < 1e-6

  def test_harder_brake_is_kept(self):
    lc = LongControl(make_cp())
    lc.last_output_accel = -1.5
    assert abs(run(lc, 0.2, 50) - -1.5) < 1e-6

  def test_hold_after_standstill(self):
    lc = LongControl(make_cp())
    lc.last_output_accel = -0.25
    run(lc, 0.2, 100)
    assert abs(run(lc, 0., int(STOP_HOLD_DELAY / DT_CTRL) - 2, standstill=True) - -0.5) < 1e-6
    assert abs(run(lc, 0., 100, standstill=True) - -2.0) < 1e-6

  def test_standstill_timer_resets_on_go(self):
    lc = LongControl(make_cp())
    lc.last_output_accel = -0.25
    run(lc, 0., 100, standstill=True)
    run(lc, 1.0, 10, should_stop=False)
    assert lc.standstill_t == 0.
