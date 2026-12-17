from opendbc.car import structs
from opendbc.car.toyota.carcontroller import ACCEL_WINDUP_LIMIT
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, ToyotaFlags
from openpilot.selfdrive.car import humanlike_toyota as hl

LongCtrlState = structs.CarControl.Actuators.LongControlState


def make_ci(fingerprint=CAR.TOYOTA_COROLLA_TSS2, hybrid=False):
  CP = CarInterface.get_non_essential_params(fingerprint)
  if hybrid:
    CP.flags |= ToyotaFlags.HYBRID.value
  CI = CarInterface(CP)
  CI.CS.gvc = 0.0
  CI.CS.pcm_follow_distance = 3
  CI.CS.acc_type = 1
  return CI


def step(CI, frame, accel, v_ego=0.0, standstill=True, state=LongCtrlState.pid):
  out = structs.CarState.new_message()
  out.vEgo = v_ego
  out.standstill = standstill
  out.cruiseState.enabled = True
  CI.CS.out = out.as_reader()
  CC = structs.CarControl.new_message()
  CC.enabled = True
  CC.longActive = True
  CC.actuators.accel = accel
  CC.actuators.longControlState = state
  CI.CC.frame = frame
  return CI.apply(CC.as_reader(), frame * 10_000_000)[0].accel


def test_only_gas_tss2():
  assert hl.install(make_ci())
  assert not hl.install(make_ci(hybrid=True))
  assert not hl.install(make_ci(CAR.TOYOTA_COROLLA))  # TSS-P


def test_pos_accel_comp():
  assert hl.pos_accel_comp(0.0) == 1.0
  assert hl.pos_accel_comp(10 / 3.6) < 0.85
  assert hl.pos_accel_comp(40 / 3.6) == 1.0


def test_standstill_integral_reset():
  CI = make_ci()
  hl.install(CI)
  CI.CC.long_pid.i = 0.5
  step(CI, 0, 1.0, standstill=True)
  assert CI.CC.long_pid.i == 0.0
  step(CI, 3, 1.0, v_ego=2.0, standstill=False)
  assert CI.CC.long_pid.i != 0.0


def test_fast_standstill_brake_release():
  stock, fast = make_ci(), make_ci()
  hl.install(fast)
  for CI in (stock, fast):
    CI.CC.prev_accel = -2.0
  # stock: -2.0 -> 0 takes 17 steps of 0.12; humanlike gets to 0 in 7 steps of 0.3, then keeps the normal gas jerk limit
  for n in range(1, 10):
    a_stock = step(stock, 3 * n, 1.0)
    a_fast = step(fast, 3 * n, 1.0)
  assert stock.CC.prev_accel < -0.9
  assert 0.0 < fast.CC.prev_accel <= 2 * ACCEL_WINDUP_LIMIT + 1e-6
  assert a_fast > a_stock


def test_release_target_matches_b():
  for prev, req in [(-2.0, 1.0), (-0.05, 1.0), (-2.0, -1.0), (-0.5, -0.45)]:
    target = hl.standstill_release_prev_accel(prev, req) + ACCEL_WINDUP_LIMIT
    assert target <= req + 1e-9
    assert target >= min(prev + ACCEL_WINDUP_LIMIT, req) - 1e-9
