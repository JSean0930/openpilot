"""dp - ALKA (Always-on Lane Keeping Assist): lateral control without engaging, switched by the ACC main switch.

The panda allows it only with the same flag and conditions (panda_tici/dp_safety), so both sides must agree:
Toyota with torque steering (LKA), no SecOC, and PCM_CRUISE_2 present (not UNSUPPORTED_DSU).
"""
from opendbc.car.structs import car
from opendbc.car.toyota.values import ToyotaFlags

ALT_EXP_ALKA = 1024  # same bit as panda_tici/dp_safety ALT_EXP_ALKA

GearShifter = car.CarState.GearShifter
ALKA_GEARS = (GearShifter.drive, GearShifter.sport, GearShifter.low, GearShifter.brake, GearShifter.eco, GearShifter.manumatic)


def alka_supported(CP) -> bool:
  return (CP.brand == "toyota" and CP.steerControlType == car.CarParams.SteerControlType.torque and
          not (CP.flags & ToyotaFlags.SECOC) and not (CP.flags & ToyotaFlags.UNSUPPORTED_DSU))


def alka_enabled(CP) -> bool:
  return bool(CP.alternativeExperience & ALT_EXP_ALKA)


def alka_active(CS, calibrated: bool) -> bool:
  """ALKA steers while the ACC main switch is on, in a forward gear, calibrated, seatbelt on and doors closed.
  Standstill and steering faults are handled by the caller like for engaged lateral."""
  return (CS.cruiseState.available and CS.gearShifter in ALKA_GEARS and calibrated and
          not CS.seatbeltUnlatched and not CS.doorOpen)
