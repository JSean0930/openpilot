from types import SimpleNamespace

from opendbc.car.structs import car
from opendbc.car.toyota.values import ToyotaFlags
from openpilot.selfdrive.controls.lib.alka import ALT_EXP_ALKA, alka_supported, alka_enabled, alka_active

GS = car.CarState.GearShifter
TORQUE, ANGLE = car.CarParams.SteerControlType.torque, car.CarParams.SteerControlType.angle


def cp(brand="toyota", steer=TORQUE, flags=0, alt=0):
  return SimpleNamespace(brand=brand, steerControlType=steer, flags=flags, alternativeExperience=alt)


def cs(main=True, gear=GS.drive, belt_off=False, door=False):
  return SimpleNamespace(cruiseState=SimpleNamespace(available=main), gearShifter=gear, seatbeltUnlatched=belt_off, doorOpen=door)


def test_supported():
  assert alka_supported(cp())
  assert not alka_supported(cp(brand="honda"))
  assert not alka_supported(cp(steer=ANGLE))
  assert not alka_supported(cp(flags=ToyotaFlags.SECOC))
  assert not alka_supported(cp(flags=ToyotaFlags.UNSUPPORTED_DSU))


def test_enabled_flag():
  assert ALT_EXP_ALKA == 1024
  assert alka_enabled(cp(alt=ALT_EXP_ALKA | 16))
  assert not alka_enabled(cp(alt=16))


def test_active_conditions():
  assert alka_active(cs(), True)
  assert not alka_active(cs(), False)
  assert not alka_active(cs(main=False), True)
  assert not alka_active(cs(belt_off=True), True)
  assert not alka_active(cs(door=True), True)
  for gear in (GS.park, GS.reverse, GS.neutral, GS.unknown):
    assert not alka_active(cs(gear=gear), True)
