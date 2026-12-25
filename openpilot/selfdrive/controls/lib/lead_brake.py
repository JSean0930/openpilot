"""
humanlike: brake early when the lead brakes hard (12/25).

12/22 and 12/24 jams: when the lead braked suddenly at -2..-3 m/s^2 the radar and the model both saw it ~0.4-1.1 s in,
but the final plan only reached -0.5 after 1.1-1.4 s and the car after 1.6-2.0 s, so the stop ended at -1.6..-3.7.
A driver lifts and brakes lightly as soon as the brake lights come on.

When the radar lead and the model lead agree that the lead is braking harder than A_TRIGGER (same object: the model
lead's distance matches the radar's), cap the target at K_A * (the milder of the two decels), within [A_CAP_MAX,
A_CAP_MIN], less when the gap is well above the desired gap. The radar aLeadK jumps when the radar switches track ids
on the same car (120-200 times a minute), which made the reverted early_brake (0fd9f37) jumpy: here it goes through a
3-sample median and must agree with the model, which tracks the car on camera. Only ever adds braking: the cap comes
in from the current target at ONSET_JERK and, once the condition clears, rises at RELEASE_JERK. Replay 12/19-12/24
(62 min engaged): plan jumps >0.3 unchanged (0.2-1.0/min), 2-4 extra brakes >0.1 per drive where the lead slowed
less than 1 m/s; closed-loop sim of 12 hard-brake events: peak -0.05..-0.16 milder, closest gap +0.1..+1.0 m.
"""
from collections import deque

import numpy as np

MIN_V_EGO = 2.0       # m/s
MIN_V_LEAD = 1.0      # m/s, a stopped / stopping lead is left to the MPC and soft stop
MAX_D = 35.0          # m
A_TRIGGER = -0.85     # m/s^2, both radar and model lead decel below this
MODEL_MIN_PROB = 0.5
MATCH_D = 3.0         # m, or MATCH_FRAC * dRel
MATCH_FRAC = 0.3
K_A = 0.7
A_CAP_MIN = -0.3      # m/s^2, mildest cap
A_CAP_MAX = -1.4      # m/s^2, firmest cap (the MPC does the rest)
GAP_BP = [0., 10.]    # m above the desired gap
GAP_W = [1., 0.3]
MEDIAN_N = 3
ONSET_JERK = 4.0      # m/s^3, the cap comes in from the current target, not as a step
RELEASE_JERK = 1.5    # m/s^3
CAP_OFF = 1.0         # m/s^2, cap above this is off


class LeadBrake:
  def __init__(self, dt=0.05):
    self.dt = dt
    self.buf = deque(maxlen=MEDIAN_N)
    self.cap = CAP_OFF
    self.active = False

  def reset(self):
    self.buf.clear()
    self.cap = CAP_OFF
    self.active = False

  def _target(self, v_ego, lead, model_lead, t_follow, stop_distance):
    if lead is None or not (lead.present and lead.radar) or v_ego < MIN_V_EGO or lead.vLead < MIN_V_LEAD or lead.dRel > MAX_D:
      self.buf.clear()
      return None
    self.buf.append(lead.aLeadK)
    if len(self.buf) < MEDIAN_N or model_lead is None or model_lead.prob < MODEL_MIN_PROB:
      return None
    a_radar = float(np.median(self.buf))
    a_model = float(model_lead.a[0])
    if a_radar > A_TRIGGER or a_model > A_TRIGGER:
      return None
    if abs(float(model_lead.x[0]) - lead.dRel) > max(MATCH_D, MATCH_FRAC * lead.dRel):
      return None
    desired = t_follow * v_ego + stop_distance
    w = float(np.interp(lead.dRel - desired, GAP_BP, GAP_W))
    return float(np.clip(K_A * max(a_radar, a_model) * w, A_CAP_MAX, A_CAP_MIN))

  def update(self, a_target, v_ego, lead, model_lead, t_follow, stop_distance):
    target = self._target(v_ego, lead, model_lead, t_follow, stop_distance)
    self.active = target is not None
    if target is not None and target <= min(self.cap, a_target):
      self.cap = max(target, min(self.cap, a_target) - ONSET_JERK * self.dt)
    else:
      self.cap = min(self.cap + RELEASE_JERK * self.dt, CAP_OFF if target is None else max(target, self.cap))
    if self.cap >= CAP_OFF:
      return a_target
    return min(a_target, self.cap)
