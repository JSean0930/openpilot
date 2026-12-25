#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.jam_launch import JamLaunch
from openpilot.selfdrive.controls.lib.lead_brake import LeadBrake
from openpilot.selfdrive.controls.lib.launch_follow import LaunchFollow, MODEL_GO_X, model_plan_distance
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


# humanlike: creeping into the stop. should_stop() needs v_ego < 0.3 m/s, but the gas car creeps at ~0.3 m/s with a
# small negative request, so on 12/19 it rolled on at 0.3 m/s for ~1 s inside the stop distance (2.9 -> 2.4 m) before
# stopping. Stop as soon as we are slow, close to a stopped radar lead and the plan is not asking to go.
EARLY_STOP_V_EGO = 0.8     # m/s
EARLY_STOP_MARGIN = 0.3    # m beyond STOP_DISTANCE
EARLY_STOP_V_LEAD = 0.3    # m/s


def early_stop(v_ego, lead, a_target) -> bool:
  return bool(v_ego < EARLY_STOP_V_EGO and a_target < 0.1 and lead.present and lead.radar and
              lead.vLead < EARLY_STOP_V_LEAD and lead.dRel < STOP_DISTANCE + EARLY_STOP_MARGIN)


# humanlike: soft stop. Behind a stopped radar lead a driver picks the stop point and brakes evenly, easing off as the
# car stops. The 1.0 plan kept -0.9..-1.0 into the stop (12/19: a -1.3..-1.4 m/s^2 jolt at standstill). Below
# SOFT_STOP_V, if there is room, cap the braking at what reaches STOP_DISTANCE + SOFT_STOP_BUFFER at a constant decel
# (x margin, with the actuator delay taken off the room), never below SOFT_STOP_MIN. Only ever eases, and not when the
# room is short. Closed-loop sim of 13 logged stops: closest 3.5 m (as before), the 12/19 2.4/2.8/3.0 m stops end at
# 4.8/4.9/5.9 m.
SOFT_STOP_V = 2.5          # m/s
SOFT_STOP_V_LEAD = 0.3     # m/s
SOFT_STOP_DELAY = 0.4      # s, actuator delay
SOFT_STOP_MARGIN = 1.3
SOFT_STOP_BUFFER = 0.5     # m, aim a little past STOP_DISTANCE: the car still rolls after the plan says stop
SOFT_STOP_MIN = 0.3        # m/s^2
SOFT_STOP_MAX_NEED = 1.0   # m/s^2, tighter than this and the plan keeps its braking
SOFT_STOP_MIN_ROOM = 0.3   # m


def soft_stop(a_target, v_ego, lead):
  if not (lead.present and lead.radar) or v_ego > SOFT_STOP_V or lead.vLead > SOFT_STOP_V_LEAD or a_target >= 0.:
    return a_target
  room = lead.dRel - STOP_DISTANCE - SOFT_STOP_BUFFER - v_ego * SOFT_STOP_DELAY
  if room < SOFT_STOP_MIN_ROOM:
    return a_target
  need = v_ego ** 2 / (2. * room)
  if need > SOFT_STOP_MAX_NEED:
    return a_target
  return max(a_target, -max(SOFT_STOP_MARGIN * need, SOFT_STOP_MIN))


# humanlike: radar follow (12/21). In 1.0 the output is min(MPC, cruise, model), and the model keeps its own ~1.4-1.5 s
# gap: on 12/21 it was chosen in 27-40% of steady following at 30-70 km/h, so a shorter MPC gap (long_mpc.py) alone
# would still hold the car back. Behind a moving radar lead that is not braking or closing fast, while the model only
# asks for mild braking (> FOLLOW_E2E_MIN) and is below the MPC, raise it towards the MPC by at most
# FOLLOW_E2E_RAISE. Stronger model braking (cut-ins, things the radar has not picked up) and curves are left alone.
FOLLOW_MIN_V = 4.0          # m/s
FOLLOW_MIN_V_LEAD = 3.0     # m/s, a stopping lead is left to the MPC, early brake and soft stop
FOLLOW_MAX_D = 60.0         # m
FOLLOW_A_LEAD_BP = [-0.6, -0.3]   # m/s^2, lead decel: full effect above -0.3, none below -0.6
FOLLOW_V_REL_BP = [-1.5, -0.5]    # m/s, closing speed: full effect above -0.5, none below -1.5
FOLLOW_E2E_MIN = -0.5       # m/s^2
FOLLOW_E2E_RAISE = 0.5      # m/s^2


def radar_follow_e2e(a_e2e, a_mpc, v_ego, lead, curve_offset):
  if curve_offset < 0. or a_e2e >= a_mpc or a_e2e < FOLLOW_E2E_MIN:
    return a_e2e
  if not (lead.present and lead.radar) or v_ego < FOLLOW_MIN_V or lead.vLead < FOLLOW_MIN_V_LEAD or lead.dRel > FOLLOW_MAX_D:
    return a_e2e
  w = float(np.interp(lead.aLeadK, FOLLOW_A_LEAD_BP, [0., 1.]) * np.interp(lead.vRel, FOLLOW_V_REL_BP, [0., 1.]))
  return a_e2e + w * min(a_mpc - a_e2e, FOLLOW_E2E_RAISE)


# humanlike: gentle highway accel (12/25). Above 85 km/h the driver wants very smooth speed-ups, also when closing on a
# lead or resuming the set speed after the lead leaves: the model plus AccelBoost (standard adds +0.15 and 10%) asked
# for up to +0.7, the car closed in fast, then braked, and round again. Cap the positive target at 0.3 (12/25: 0.2 felt
# too slow on paper, ~21 s for 85 -> 100 km/h; 0.3 takes ~14 s) above
# 85 km/h, fading in from 75 km/h so the cap never steps. Braking is untouched.
HIGHWAY_CAP_V_BP = [75. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS, 85. * CV.KPH_TO_MS]
HIGHWAY_CAP_A = [2.0, 0.6, 0.3]   # m/s^2


def highway_accel_cap(a_target, v_ego):
  return min(a_target, float(np.interp(v_ego, HIGHWAY_CAP_V_BP, HIGHWAY_CAP_A))) if a_target > 0. else a_target


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self.launch_follow = LaunchFollow(dt)
    self.jam_launch = JamLaunch(dt)
    self.lead_brake = LeadBrake(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      self.launch_follow.reset()
      self.jam_launch.reset()
      self.lead_brake.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    output_a_target_e2e = radar_follow_e2e(output_a_target_e2e, output_a_target_mpc, v_ego, sm['radarState'].leadOne, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_should_stop = self.output_should_stop or early_stop(v_ego, sm['radarState'].leadOne, output_a_target)

    # humanlike: launch follow, give a real launch once the radar lead pulls away (see launch_follow.py)
    if not reset_state:
      mpc_go = (not output_should_stop_mpc) or output_a_target_mpc > 0.02
      model_hold = output_should_stop_e2e and model_plan_distance(sm['modelV2']) < MODEL_GO_X
      output_a_target, self.output_should_stop = self.launch_follow.update(
        v_ego, sm['radarState'].leadOne, output_a_target, self.output_should_stop, mpc_go, model_hold)
      # humanlike: in stop-and-go pull away with the lead instead of closing the gap (jam_launch.py)
      output_a_target = self.jam_launch.update(output_a_target, v_ego, sm['radarState'].leadOne, self.mpc.t_follow or 1.0, STOP_DISTANCE,
                                               launching=self.launch_follow.active)
      # humanlike: stop softly behind a stopped radar lead
      output_a_target = soft_stop(output_a_target, v_ego, sm['radarState'].leadOne)
      # humanlike: brake early when radar and model agree the lead brakes hard (lead_brake.py)
      leads_v3 = sm['modelV2'].leadsV3
      output_a_target = self.lead_brake.update(output_a_target, v_ego, sm['radarState'].leadOne, leads_v3[0] if len(leads_v3) else None,
                                               self.mpc.t_follow or 1.0, STOP_DISTANCE)
      # humanlike: smooth speed-ups above 85 km/h
      output_a_target = highway_accel_cap(output_a_target, v_ego)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)
