from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.longitudinal_planner import highway_accel_cap


class TestHighwayCap:
  def test_capped_above_85(self):
    assert highway_accel_cap(0.7, 90 * CV.KPH_TO_MS) == 0.3
    assert highway_accel_cap(0.1, 90 * CV.KPH_TO_MS) == 0.1

  def test_braking_untouched(self):
    assert highway_accel_cap(-1.5, 100 * CV.KPH_TO_MS) == -1.5

  def test_low_speed_untouched(self):
    assert highway_accel_cap(1.5, 60 * CV.KPH_TO_MS) == 1.5

  def test_fade_is_continuous(self):
    prev = None
    for kph10 in range(700, 900):
      cap = highway_accel_cap(5.0, kph10 / 10 * CV.KPH_TO_MS)
      if prev is not None:
        assert abs(cap - prev) < 0.05
      prev = cap
