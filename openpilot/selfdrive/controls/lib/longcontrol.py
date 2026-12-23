import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState

# humanlike: stop finish (12/23). Stock ramps the brake at 1 m/s^3 towards stopAccel from the moment should_stop is
# set until the car is held, so the brake is still building as the wheels stop: on 12/21-12/22 the request went
# -0.25 -> -0.9 in the last 0.7 s and the device IMU saw -0.75 then a +0.38 rebound (a 1.1 m/s^2 nod, 26 stops),
# against -0.53 / +0.16 (0.7) when the driver stopped by hand. Across those stops the nod follows the request at the
# stop (corr 0.85). While still rolling, ramp only to a light STOP_ROLL_ACCEL (firmer when faster), then, once standing
# still for STOP_HOLD_DELAY (Toyota wheel speeds read 0 below ~0.2 m/s), go to stopAccel quickly: a firmer brake no
# longer pitches a car that is standing still, and the hold is back at stock strength within ~0.75 s.
STOP_ROLL_V_BP = [0.3, 0.8]        # m/s
STOP_ROLL_ACCEL = [-0.5, -1.0]     # m/s^2
STOP_ROLL_JERK = 1.0               # m/s^3, stock ramp
STOP_HOLD_DELAY = 0.25             # s
STOP_HOLD_JERK = 3.0               # m/s^3
STOP_STANDSTILL_V = 0.05           # m/s


def long_control_state_trans(active, long_control_state, should_stop, brake_pressed, cruise_standstill):
  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.standstill_t = 0.0

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(active, self.long_control_state, should_stop,
                                                       CS.brakePressed, CS.cruiseState.standstill)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      standing = CS.standstill or CS.vEgo < STOP_STANDSTILL_V
      self.standstill_t = self.standstill_t + DT_CTRL if standing else 0.0
      if self.standstill_t >= STOP_HOLD_DELAY:
        floor, jerk = self.CP.stopAccel, STOP_HOLD_JERK
      else:
        floor, jerk = float(np.interp(CS.vEgo, STOP_ROLL_V_BP, STOP_ROLL_ACCEL)), STOP_ROLL_JERK
      if output_accel > floor:
        output_accel = max(min(output_accel, 0.0) - jerk * DT_CTRL, floor)
      self.reset()

    else:  # LongCtrlState.pid
      self.standstill_t = 0.0
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
