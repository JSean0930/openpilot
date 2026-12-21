from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW_humanlike


def test_time_gap_floor():
  # the real time gap T + STOP_DISTANCE / v never goes below the user's 1.0 s at 30-100 km/h
  for p in (log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.standard, log.LongitudinalPersonality.aggressive):
    for kph in range(30, 101, 5):
      v = kph / 3.6
      assert get_T_FOLLOW_humanlike(p, v) + STOP_DISTANCE / v >= 1.0 - 1e-6
  v = 50 / 3.6
  assert abs(get_T_FOLLOW_humanlike(log.LongitudinalPersonality.standard, v) + STOP_DISTANCE / v - 1.05) < 1e-3
