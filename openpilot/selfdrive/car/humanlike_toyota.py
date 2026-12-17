"""
humanlike: Toyota TSS2 (gas) longitudinal fixes from 0.11.1-humanlike-B, applied on top of the commaai opendbc
CarController without forking the opendbc submodule.

The Toyota CarController keeps its own PID (self.long_pid) and accel rate limit (self.prev_accel). This module
swaps that PID for a subclass and wraps CarController.update, so the opendbc code itself stays untouched.
Each fix has its own switch so it can be checked against logs separately.
"""
import numpy as np

from opendbc.car.common.pid import PIDController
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


def install(CI) -> bool:
  """Hook the humanlike fixes into a Toyota CarInterface. Returns True when installed."""
  CC = CI.CC
  if CC is None or not is_humanlike_toyota(CI.CP) or not hasattr(CC, "long_pid"):
    return False

  CC.long_pid = HumanlikeLongPID.adopt(CC.long_pid)
  orig_update = CC.update

  def update(CC_msg, CS, now_nanos):
    CC.long_pid.standstill = bool(CS.out.standstill)
    return orig_update(CC_msg, CS, now_nanos)

  CC.update = update
  return True
