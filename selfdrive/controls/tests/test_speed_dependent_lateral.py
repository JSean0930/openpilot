import numpy as np

from openpilot.selfdrive.controls.lib.drive_helpers import (get_max_lateral_jerk, MAX_LATERAL_JERK, HIGHWAY_MAX_LATERAL_JERK,
                                                            LANE_CHANGE_MAX_LATERAL_JERK)
from openpilot.selfdrive.controls.lib.latcontrol_torque import (jerk_gain, jerk_ff_lead, small_error_p_scale, JERK_GAIN,
                                                                JERK_GAIN_LOW_SPEED, JERK_FF_LEAD_LOW_SPEED_S, SMALL_ERROR_P_SCALE,
                                                                SMALL_ERROR_BP)

KPH = 1 / 3.6


def test_low_speed_anticipation_fades_to_stock():
  assert jerk_gain(10 * KPH) == JERK_GAIN_LOW_SPEED
  assert jerk_ff_lead(10 * KPH) == JERK_FF_LEAD_LOW_SPEED_S
  for v in [50, 80, 120]:
    assert jerk_gain(v * KPH) == JERK_GAIN
    assert jerk_ff_lead(v * KPH) == 0.0
  g = [jerk_gain(v * KPH) for v in range(0, 70)]
  assert all(a >= b for a, b in zip(g, g[1:]))


def test_highway_jerk_limit():
  assert get_max_lateral_jerk(50 * KPH) == MAX_LATERAL_JERK
  assert get_max_lateral_jerk(100 * KPH) == HIGHWAY_MAX_LATERAL_JERK
  assert get_max_lateral_jerk(50 * KPH, lane_changing=True) == LANE_CHANGE_MAX_LATERAL_JERK
  assert get_max_lateral_jerk(100 * KPH, lane_changing=True) == HIGHWAY_MAX_LATERAL_JERK
  j = [get_max_lateral_jerk(v * KPH) for v in range(0, 140)]
  assert all(a >= b for a, b in zip(j, j[1:]))


def test_small_error_scale_stock_below_70_and_monotonic():
  for e in np.linspace(0, 0.4, 41):
    assert abs(small_error_p_scale(60 * KPH, e) - np.interp(e, SMALL_ERROR_BP, SMALL_ERROR_P_SCALE)) < 1e-12
  for v in [60, 75, 100]:
    s = [small_error_p_scale(v * KPH, e) * e for e in np.linspace(0, 0.5, 501)]
    assert all(b >= a - 1e-12 for a, b in zip(s, s[1:]))   # e * scale(e) monotonic -> no limit cycle
  assert small_error_p_scale(100 * KPH, 0.0) < small_error_p_scale(60 * KPH, 0.0)
  assert small_error_p_scale(100 * KPH, 0.3) == 1.0
