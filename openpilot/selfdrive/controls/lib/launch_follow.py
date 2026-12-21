"""
humanlike: launch follow, ported from B c336732 (dragonpilot launch_follow.py) to the 1.0 planner.

1.0 logs (12/17, 4 starts behind a radar lead, lead starts moving at t=0):
  planner lets go  0.5 ~ 2.5 s   (the model keeps shouldStop with a ~0 accel while the lead pulls away)
  request then     rises ~0.3 m/s^2 per 0.25 s from ~0.2 (the min of a slow model and the MPC)
  car moves        1.6 ~ 4.1 s
When the user drives, the launch strength follows the lead: creeping lead 0.56, slow start 0.84, normal 1.42 m/s^2
(B rlogs). So the strength has no floor and comes from the lead, with jerk limits both ways.

Trigger (all of them):
- ego stopped behind a radar-confirmed lead, the lead is really leaving (> 0.35 m/s, gap grew > 0.1 m since stopping)
- the MPC agrees to go (MPC candidate not stopping, or its accel > 0.02)
- the model is not holding: its own plan moves > MODEL_GO_X in 3 s. A red light or a hazard keeps the model's plan
  at ~0 (stopped-lead P90 0.06 m in the 12/17 logs), so this only overrides the model's hesitation, not a real stop.
Strength = K_A * lead accel + K_V * (lead speed - ego speed), within [0, A_MAX], jerk-limited, and never below the
planner's own output. Hand back at once if the lead is lost, too close, brakes hard, or the model holds; gradually
when ego catches the lead's speed, the lead brakes softly, ego > 11 km/h, or after 4 s.
"""
import numpy as np

TRIGGER_V_LEAD = 0.25     # m/s (12/21: 0.35 -> 0.25, the user moves ~0.6 s sooner after the lead than OP did)
TRIGGER_D_GROW = 0.05     # m, gap grown since stopping
# humanlike (12/21): the car takes ~1.0 s to move with a 1.3 m/s^2 request and ~1.2 s with 0.8, so open with a
# firm first request while the lead is clearly leaving, like a driver going from brake to gas.
KICK_A = 0.9              # m/s^2
KICK_T = 0.8              # s
KICK_D_GROW = 0.2         # m, gap grown since stopping
MPC_AGREE_ACCEL = 0.02    # m/s^2
MODEL_GO_X = 0.5          # m the model's plan must move in MODEL_GO_T
MODEL_GO_T = 3.0          # s
STOPPED_V_EGO = 0.1       # m/s
STOPPED_V_LEAD = 0.15     # m/s, lead below this counts as stopped and updates the stop gap
MIN_GAP = 1.5             # m
SOFT_A_LEAD = -0.5        # m/s^2, lead brakes softly: hand back gradually
ABORT_A_LEAD = -1.0       # m/s^2, lead brakes hard: hand back at once
EXIT_V_EGO = 3.0          # m/s
MAX_TIME = 4.0            # s

K_A = 0.7
K_V = 0.5
A_MAX = 1.3
JERK_UP = 3.0             # m/s^3
JERK_DOWN = 1.5           # m/s^3


def model_plan_distance(model, t=MODEL_GO_T) -> float:
  pos = model.position
  if len(pos.t) == 0 or len(pos.x) != len(pos.t):
    return 0.0
  return float(np.interp(t, pos.t, pos.x))


def radar_lead(lead) -> bool:
  return bool(lead is not None and lead.present and lead.radar)


class LaunchFollow:
  def __init__(self, dt=0.05):
    self.dt = dt
    self.reset()

  def reset(self):
    self.active = False
    self.releasing = False
    self.d_stop = None
    self.t_active = 0.0
    self.a_cmd = 0.0

  @staticmethod
  def _abort(lead, model_hold):
    return not radar_lead(lead) or model_hold or lead.dRel < MIN_GAP or lead.aLeadK < ABORT_A_LEAD

  def _release(self, v_ego, lead):
    return (lead.vLead <= v_ego + 0.1 or lead.aLeadK < SOFT_A_LEAD or
            v_ego > EXIT_V_EGO or self.t_active > MAX_TIME)

  def _step(self, target):
    self.a_cmd = float(np.clip(target, self.a_cmd - JERK_DOWN * self.dt, self.a_cmd + JERK_UP * self.dt))

  def update(self, v_ego, lead, a_target, should_stop, mpc_go, model_hold):
    """Returns (a_target, should_stop). The accel is never below the planner's own a_target."""
    if not self.active and not self.releasing:
      if v_ego < STOPPED_V_EGO and radar_lead(lead):
        if lead.vLead < STOPPED_V_LEAD:
          # lead stopped: remember the gap (filtered against radar jitter)
          self.d_stop = lead.dRel if self.d_stop is None else 0.8 * self.d_stop + 0.2 * lead.dRel
        elif self.d_stop is not None:
          leaving = (lead.vLead > TRIGGER_V_LEAD and lead.dRel > self.d_stop + TRIGGER_D_GROW and
                     lead.aLeadK > SOFT_A_LEAD and lead.dRel > MIN_GAP)
          if leaving and mpc_go and not model_hold:
            self.active = True
            self.t_active = 0.0
            self.a_cmd = max(a_target, 0.0)
      else:
        self.d_stop = None
      if not self.active:
        return a_target, should_stop

    if self._abort(lead, model_hold):
      self.reset()
      return a_target, should_stop

    if self.active:
      self.t_active += self.dt
      if self._release(v_ego, lead):
        self.active = False
        self.releasing = True
      else:
        a_raw = K_A * max(lead.aLeadK, 0.0) + K_V * max(lead.vLead - v_ego, 0.0)
        if self.t_active < KICK_T and self.d_stop is not None and lead.dRel > self.d_stop + KICK_D_GROW:
          a_raw = max(a_raw, KICK_A)
        self._step(float(np.clip(a_raw, 0.0, A_MAX)))
        return max(a_target, self.a_cmd), False

    # hand back gradually; if the planner wants to stop, longcontrol's stopping logic takes over
    self._step(a_target)
    if should_stop or self.a_cmd <= a_target:
      self.reset()
      return a_target, should_stop
    return max(a_target, self.a_cmd), should_stop
