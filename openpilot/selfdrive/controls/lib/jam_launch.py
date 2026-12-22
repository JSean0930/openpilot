"""
humanlike: gentle pull-away in stop-and-go (12/22).

12/22 jam (17:42-17:52, 18:00-18:10): the heavy stops (-2.3..-2.6 m/s^2) all started the same way: after a pull-away
the planner kept +1.0..+1.5 (the MPC closing a gap that was above the desired gap) until the car was faster than the
lead, then the lead braked at -2..-3 and OP had no room left. 7 of 26 pull-aways stopped again within 5 s after only
1.4-5.7 m. In a jam a driver matches the lead's speed instead of closing the gap.

Below JAM_V (fading out to JAM_V_MAX), behind a radar lead within JAM_MAX_D, a positive target is capped at
  K_V * (vLead - vEgo) + K_A * max(aLead, 0) + K_D * (dRel - desired gap),   within [0, A_MAX]
so the car pulls away with the lead, eases off as it reaches the lead's speed and only closes a gap slowly. Braking is
never added, and the first launch (launch_follow.py, incl. its firm opening) is left alone. The lead accel goes
through a 5-sample median and a 0.3 s low-pass (the radar switches track ids on the same car 120-200 times a minute
and aLeadK jumps with it), and the cap falls at most CAP_JERK.
"""
from collections import deque

import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter

JAM_V = 7.0          # m/s (25 km/h)
JAM_V_MAX = 9.0      # m/s, no cap above this
JAM_MAX_D = 30.0     # m
K_V = 0.5
K_A = 0.5
K_D = 0.04           # m/s^2 per m of gap above the desired gap
A_MAX = 1.5          # m/s^2
MEDIAN_N = 5
FILTER_TAU = 0.3     # s
CAP_JERK = 2.0       # m/s^3, how fast the cap may fall


class JamLaunch:
  def __init__(self, dt=0.05):
    self.dt = dt
    self.buf = deque(maxlen=MEDIAN_N)
    self.a_lead = FirstOrderFilter(0.0, FILTER_TAU, dt)
    self.cap = A_MAX

  def reset(self):
    self.buf.clear()
    self.a_lead.x = 0.0
    self.cap = A_MAX

  def update(self, a_target, v_ego, lead, t_follow, stop_distance, launching=False):
    if launching or lead is None or not (lead.present and lead.radar) or lead.dRel > JAM_MAX_D or v_ego > JAM_V_MAX:
      self.buf.clear()
      self.a_lead.x = 0.0
      cap_target = A_MAX
    else:
      self.buf.append(lead.aLeadK)
      self.a_lead.update(float(np.median(self.buf)))
      desired = t_follow * v_ego + stop_distance
      cap = K_V * (lead.vLead - v_ego) + K_A * max(self.a_lead.x, 0.) + K_D * (lead.dRel - desired)
      cap = float(np.clip(cap, 0., A_MAX))
      w = float(np.interp(v_ego, [JAM_V, JAM_V_MAX], [1., 0.]))
      cap_target = cap + (1. - w) * (A_MAX - cap)
    self.cap = cap_target if cap_target >= self.cap else max(cap_target, self.cap - CAP_JERK * self.dt)
    return min(a_target, self.cap) if a_target > 0. else a_target
