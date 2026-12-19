"""
humanlike: early brake below 40 km/h, ported from B 9db3b71 (dragonpilot early_brake.py) to the 1.0 planner.

In stop-and-go the lead starts slowing ~1 s before it stops, but the MPC turns slowly (accel-change cost) and the
1.0 planner kept accelerating toward it (12/19 93: +0.4 m/s^2 while the lead was at -0.4..-0.6), so it braked late
and hard (car -2.3 m/s^2 at 5-7 km/h) and stopped close. A driver lifts off and starts braking with the lead.

Below 40 km/h (fades out to 50 km/h), with a decelerating radar lead:
1. lower the MPC jerk factor (0.15 at a lead decel of -0.8) so its braking comes out sooner
2. follow the lead's deceleration: target <= 0.6 * (aLead + 0.1), at most -1.0, weighted by how tight the gap is
   (no effect beyond 2x the gap 0.8 s * v + 3.5 m). Only ever lowers the target; hard braking stays with the MPC.
3. (1.0 addition) lift off: no gas toward a braking radar lead within LIFT_D (full at -0.5, from -0.2 m/s^2),
   whatever the gap. On 12/19 the gap was 10 m (2x the B gap, so 2. did nothing) and the car kept +0.3..+0.5.
B closed-loop sim (104 lead decelerations): lead decel to ego decel median 1.15 -> 0.90 s.
"""
import numpy as np

V_BP = [40.0 / 3.6, 50.0 / 3.6]   # m/s, fade out
MAX_D = 40.0                      # m

JERK_FACTOR = 0.15
JERK_A_LEAD_BP = [-0.8, -0.2]     # m/s^2

FOLLOW_GAIN = 0.6
FOLLOW_DEADZONE = 0.1             # m/s^2
FOLLOW_A_LEAD_BP = [-0.5, -0.1]   # m/s^2, ramp in so the target never jumps
FOLLOW_MIN = -1.0                 # m/s^2
MIN_V_EGO = 0.5                   # m/s, the stop logic takes over below this
GAP_T, GAP_D0 = 0.8, 3.5
GAP_RATIO_BP = [1.2, 2.0]
LIFT_D = 25.0                     # m
LIFT_A_LEAD_BP = [-0.5, -0.2]     # m/s^2


def _usable(lead):
  # vision-only leads have noisy accel and were never validated
  return lead is not None and lead.present and lead.radar


def _speed_weight(v_ego):
  return float(np.interp(v_ego, V_BP, [1.0, 0.0]))


def brake_jerk_factor(jerk_factor, v_ego, lead):
  """Lower the jerk factor while the lead decelerates; never above the original."""
  if not _usable(lead) or lead.dRel > MAX_D:
    return jerk_factor
  w = _speed_weight(v_ego) * float(np.interp(lead.aLeadK, JERK_A_LEAD_BP, [1.0, 0.0]))
  return jerk_factor + w * (min(JERK_FACTOR, jerk_factor) - jerk_factor)


def early_brake(a_target, v_ego, lead):
  """Follow a decelerating lead early; never above the original a_target."""
  if not _usable(lead) or v_ego < MIN_V_EGO or lead.aLeadK > -FOLLOW_DEADZONE:
    return a_target
  if a_target > 0. and lead.dRel < LIFT_D:
    w_lift = _speed_weight(v_ego) * float(np.interp(lead.aLeadK, LIFT_A_LEAD_BP, [1.0, 0.0]))
    a_target *= 1. - w_lift
  gap_ratio = lead.dRel / (GAP_T * v_ego + GAP_D0)
  w = (_speed_weight(v_ego) * float(np.interp(gap_ratio, GAP_RATIO_BP, [1.0, 0.0])) *
       float(np.interp(lead.aLeadK, FOLLOW_A_LEAD_BP, [1.0, 0.0])))
  follow = max(FOLLOW_GAIN * (lead.aLeadK + FOLLOW_DEADZONE), FOLLOW_MIN)
  return min(a_target, a_target + w * (follow - a_target))
