#!/usr/bin/env python3
"""dp - ALKA safety tests. Run them on opendbc with the panda_tici overrides laid over it:
  python3 panda_tici/dp_safety/run_tests.py
"""
import unittest

from opendbc.safety.tests import test_toyota

ALT_EXP_ALKA = 1024


class TestToyotaAlkaBase:
  def setUp(self):
    super().setUp()
    # like pandad: alternative experience, then safety mode. init_tests() clears the alternative experience
    self.safety.set_alternative_experience(ALT_EXP_ALKA)
    self._reset_safety_hooks()
    self.safety.init_tests()
    self.safety.set_alternative_experience(ALT_EXP_ALKA)

  def _main_msg(self, on: bool):
    return self.packer.make_can_msg_safety("PCM_CRUISE_2", 0, {"MAIN_ON": int(on)})

  def _set_moving(self, moving: bool):
    self.assertTrue(self._rx(self._speed_msg(10 if moving else 0)))
    self.assertEqual(moving, self.safety.get_vehicle_moving())


class TestToyotaAlkaTorque(TestToyotaAlkaBase, test_toyota.TestToyotaSafetyTorque):
  # the whole stock torque suite also runs with ALT_EXP_ALKA set (main switch off by default)

  def _steer_allowed(self) -> bool:
    self.safety.set_desired_torque_last(0)
    self.safety.set_rt_torque_last(0)
    self.safety.set_torque_meas(0, 0)
    return self._tx(self._torque_cmd_msg(10, steer_req=1))

  def test_alka_allows_lateral_without_controls(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._rx(self._main_msg(True)))
    self._set_moving(True)
    self.assertTrue(self._steer_allowed())

  def test_alka_needs_main_switch(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._rx(self._main_msg(False)))
    self._set_moving(True)
    self.assertFalse(self._steer_allowed())

  def test_alka_needs_moving(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._rx(self._main_msg(True)))
    self._set_moving(False)
    self.assertFalse(self._steer_allowed())

  def test_alka_never_allows_accel(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._rx(self._main_msg(True)))
    self._set_moving(True)
    self.assertFalse(self._tx(self._accel_msg(1.0)))
    self.assertTrue(self._tx(self._accel_msg(0.0)))

  def test_alka_reset_on_safety_mode_change(self):
    self.assertTrue(self._rx(self._main_msg(True)))
    self._reset_safety_hooks()
    self.safety.set_controls_allowed(False)
    self._set_moving(True)
    self.assertFalse(self._steer_allowed())

  def test_alka_main_switch_is_rx_checked(self):
    # PCM_CRUISE_2 is part of the RX checks with ALKA, so its checksum is verified
    msg = self._main_msg(True)
    msg[0].data[7] ^= 0xFF
    self.assertFalse(self._rx(msg))


class TestToyotaNoAlkaTorque(test_toyota.TestToyotaSafetyTorque):
  # without ALT_EXP_ALKA the main switch never allows lateral
  def test_main_switch_does_not_allow_lateral(self):
    self.safety.set_controls_allowed(False)
    self._rx(self.packer.make_can_msg_safety("PCM_CRUISE_2", 0, {"MAIN_ON": 1}))
    self.assertTrue(self._rx(self._speed_msg(10)))
    self.safety.set_desired_torque_last(0)
    self.safety.set_rt_torque_last(0)
    self.safety.set_torque_meas(0, 0)
    self.assertFalse(self._tx(self._torque_cmd_msg(10, steer_req=1)))


class TestToyotaAlkaAngle(TestToyotaAlkaBase, test_toyota.TestToyotaSafetyAngle):
  # LTA (angle) cars are not covered by ALKA
  def test_alka_off_for_lta(self):
    self.safety.set_controls_allowed(False)
    self._rx(self._main_msg(True))
    self._set_moving(True)
    self.assertFalse(self._tx(self._lta_msg(1, 1, 0)))


if __name__ == "__main__":
  unittest.main()
