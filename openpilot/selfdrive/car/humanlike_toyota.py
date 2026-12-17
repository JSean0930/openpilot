"""
humanlike: Toyota TSS2 (gas) longitudinal fixes from 0.11.1-humanlike-B, applied on top of the commaai opendbc
CarController without forking the opendbc submodule.

The Toyota CarController keeps its own PID (self.long_pid) and accel rate limit (self.prev_accel). This module
swaps that PID for a subclass and wraps CarController.update, so the opendbc code itself stays untouched.
Each fix has its own switch so it can be checked against logs separately.
"""
import numpy as np

from opendbc.car import DT_CTRL, rate_limit, structs
from opendbc.car.common.pid import PIDController
from opendbc.car.toyota.carcontroller import ACCEL_WINDDOWN_LIMIT, ACCEL_WINDUP_LIMIT
from opendbc.car.toyota.values import ToyotaFlags

# 5-20 km/h: the PCM delivers 1.20-1.33x the requested positive accel (B rlogs 6f-76, actual 0.4 s later / request:
# 5-10 1.33, 10-15 1.23, 15-20 1.20, 20-30 1.08, 30+ ~1.0), so a launch request overshot the lead's speed and was
# followed by a hard brake in stop-and-go traffic. Scale only the positive feedforward; the PID error still uses the
# original target. Below ~4 km/h the PCM lags instead (0.83x), so the launch itself is left untouched. (B 820e0c9)
POS_ACCEL_COMP = True
POS_ACCEL_COMP_BP = [4. / 3.6, 7. / 3.6, 12.5 / 3.6, 17.5 / 3.6, 25. / 3.6, 30. / 3.6]
POS_ACCEL_COMP_V = [1.0, 0.77, 0.82, 0.84, 0.93, 1.0]

# While physically stopped the brakes hold the car, so aEgo cannot follow a negative (brake unwinding) or a
# not-yet-effective positive request: any integral built there is pure windup (negative while unwinding the brakes =
# start hesitation, positive during PCM lag = lurch once moving). Also drop the integral left from the stop approach
# so it cannot delay the next start. (B c84eb3d)
STANDSTILL_INTEGRAL_RESET = True

# While physically stopped, releasing the standstill brake hold (negative part of the request only) produces no
# vehicle jerk, so unwind it faster: -2.0 (stopAccel) -> 0 takes ~0.2 s instead of ~0.5 s. The positive (gas) side
# keeps the normal jerk limit. (B dcfe49b)
STANDSTILL_FAST_RELEASE = True
ACCEL_STANDSTILL_UNWIND_LIMIT = 10.0 * DT_CTRL * 3  # m/s^2 / frame


LongCtrlState = structs.CarControl.Actuators.LongControlState


def is_humanlike_toyota(CP) -> bool:
  return bool(CP.brand == "toyota" and CP.openpilotLongitudinalControl and
              CP.flags & ToyotaFlags.TSS2 and not CP.flags & ToyotaFlags.HYBRID)


def pos_accel_comp(v_ego: float) -> float:
  return float(np.interp(v_ego, POS_ACCEL_COMP_BP, POS_ACCEL_COMP_V))


class HumanlikeLongPID(PIDController):
  """The Toyota CarController's own PID (same gains and limits), plus the humanlike handling.
  `standstill` is set by the update wrapper every frame."""
  standstill = False

  @classmethod
  def adopt(cls, pid: PIDController) -> "HumanlikeLongPID":
    pid.__class__ = cls
    return pid

  def update(self, error, error_rate=0.0, speed=0.0, override=False, feedforward=0., freeze_integrator=False):
    if STANDSTILL_INTEGRAL_RESET and self.standstill:
      self.i = 0.0
      freeze_integrator = True
    if POS_ACCEL_COMP and feedforward > 0.:
      feedforward *= pos_accel_comp(speed)
    return super().update(error, error_rate=error_rate, speed=speed, override=override, feedforward=feedforward,
                          freeze_integrator=freeze_integrator)


def standstill_release_prev_accel(prev_accel: float, requested_accel: float) -> float:
  """prev_accel to hand the stock rate limit so it lands on the fast standstill brake release.

  The stock code does pcm = rate_limit(req, prev, WINDDOWN, WINDUP). B's version took
  max(that, min(rate_limit(req, prev, WINDDOWN, ACCEL_STANDSTILL_UNWIND_LIMIT), 0)). Returning target - WINDUP makes
  the stock upper bound equal that target, and the target is never above req, so the stock line produces it exactly."""
  normal = rate_limit(requested_accel, prev_accel, ACCEL_WINDDOWN_LIMIT, ACCEL_WINDUP_LIMIT)
  fast = min(rate_limit(requested_accel, prev_accel, ACCEL_WINDDOWN_LIMIT, ACCEL_STANDSTILL_UNWIND_LIMIT), 0.)
  target = max(normal, fast)
  return target - ACCEL_WINDUP_LIMIT


def install(CI) -> bool:
  """Hook the humanlike fixes into a Toyota CarInterface. Returns True when installed."""
  CC = CI.CC
  if CC is None or not is_humanlike_toyota(CI.CP) or not hasattr(CC, "long_pid"):
    return False

  CC.long_pid = HumanlikeLongPID.adopt(CC.long_pid)
  orig_update = CC.update

  def update(CC_msg, CS, now_nanos):
    standstill = bool(CS.out.standstill)
    CC.long_pid.standstill = standstill

    if STANDSTILL_FAST_RELEASE and CC.frame % 3 == 0 and CC_msg.longActive and standstill:
      requested_accel = CC_msg.actuators.accel
      stopping = CC_msg.actuators.longControlState == LongCtrlState.stopping
      if not stopping and CC.prev_accel < 0. and requested_accel > CC.prev_accel:
        CC.prev_accel = standstill_release_prev_accel(CC.prev_accel, requested_accel)

    return orig_update(CC_msg, CS, now_nanos)

  CC.update = update
  return True
