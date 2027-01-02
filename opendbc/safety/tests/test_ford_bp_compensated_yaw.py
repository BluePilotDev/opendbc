#!/usr/bin/env python3
"""BluePilot (bp-full): with BluePilot's own lateral (startup bit 5) and bit 12 (COMPENSATED_YAW, set at car start when the
car sends 0x077, BluePilotDev/bluepilot-lateral#102), this mode measures the curvature on the brake module's compensated
yaw rate (0x077) and requires it, as with firmware control; 0x091's per-vehicle zero offset then no longer moves the band.
Bit 12 alone, or with the pinion source, changes nothing. On every configuration of the mode: CAN FD, CAN, CAN with the
module's status on 0x417."""
import math
import unittest

from opendbc.car.ford.values import FordSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.ford.bluepilot.interfaces_ext import FORD_SAFETY_BP_STATUS_417
from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP

LATERAL, BIT, FIRMWARE = int(FordSafetyFlagsSP.BP_LATERAL), int(FordSafetyFlagsSP.COMPENSATED_YAW), int(FordSafetyFlagsSP.BP_FIRMWARE)
PINION = int(FordSafetyFlagsSP.STEER_ANGLE_CURVATURE) | (8 << FordSafetyFlagsSP.PINION_GEOMETRY_SHIFT)  # the F-150's row
PARAMS = {"CAN FD": int(FordSafetyFlags.CANFD), "CAN": 0, "CAN 0x417": FORD_SAFETY_BP_STATUS_417}
# (startup bits, measured on 0x077)
BITS = ((LATERAL | BIT, True), (LATERAL, False), (BIT, False), (LATERAL | PINION | BIT, False), (FIRMWARE, True))


class TestFordBPCompensatedYaw(unittest.TestCase):
  def setUp(self):
    self.packer = CANPackerSafety("ford_lincoln_base_pt")
    self.safety = libsafety_py.libsafety

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

  def _start(self, param: int, param_sp: int):
    self.safety.set_current_safety_param_sp(param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.ford, param)
    self.safety.init_tests()

  def _rx(self, name: str, values: dict):
    return self.safety.safety_rx_hook(self.packer.make_can_msg_safety(name, 0, values))

  def _car(self, speed: float, yaw_091: float, yaw_077: float):
    """six samples of the speeds and both yaw rates (rad/s)"""
    for _ in range(6):
      self._rx("BrakeSysFeatures", {"Veh_V_ActlBrk": speed * 3.6, "VehVActlBrk_D_Qf": 3})
      self._rx("EngVehicleSpThrottle2", {"Veh_V_ActlEng": speed * 3.6, "VehVActlEng_D_Qf": 3})
      self._rx("Yaw_Data_FD1", {"VehYaw_W_Actl": yaw_091, "VehYawWActl_D_Qf": 3})
      self._rx("BrakeSnData_3", {"VehYawComp_W_Actl": math.degrees(yaw_077)})

  def test_measured_on_0x077_with_classic_and_the_bit(self):
    """0x091 reads 0.002 1/m and 0x077 -0.002 at 20 m/s: the measurement is 0x077's only where the bits say"""
    for name, param in PARAMS.items():
      for param_sp, on_077 in BITS:
        with self.subTest(config=name, param_sp=param_sp):
          self._start(param, param_sp)
          self._car(20., 0.002 * 20., -0.002 * 20.)
          expected = -100 if on_077 else (0 if param_sp & PINION else 100)  # the pinion source: no pinion frame, still 0
          self.assertAlmostEqual(self.safety.get_curvature_meas_min(), expected, delta=1)
          self.assertAlmostEqual(self.safety.get_curvature_meas_max(), expected, delta=1)

  def test_0x077_is_a_receive_check_with_classic_and_the_bit(self):
    """0x077 stops for 1.5 s while every other receive check is current: controls end only where it is measured on"""
    for name, param in PARAMS.items():
      for param_sp, on_077 in BITS:
        with self.subTest(config=name, param_sp=param_sp):
          self._start(param, param_sp)
          self.safety.set_timer(0)
          self._rx("BrakeSnData_3", {"VehYawComp_W_Actl": 0.})
          self.safety.set_timer(int(1.5e6))
          self.safety.set_unseen_rx_checks_valid()
          self.safety.set_controls_allowed(True)
          self.safety.safety_tick()
          self.assertEqual(not on_077, self.safety.get_controls_allowed())

  def test_the_offset_on_0x091_no_longer_moves_classics_band(self):
    """At 11 m/s, where the band is the check that binds: 0x091 reads the truck's curvature plus a zero offset of
    0.0275 rad/s (0.0025 1/m), 0x077 the truck's own. With the bit a command on the truck's curvature is allowed and one
    on 0x091's is refused; without it, the other way round, as before"""
    speed, curvature, offset = 11., 0.003, 0.0025
    for param_sp in (LATERAL | BIT, LATERAL):
      for command in (curvature, curvature + offset):
        with self.subTest(param_sp=param_sp, command=command):
          self._start(int(FordSafetyFlags.CANFD), param_sp)
          self._car(speed, (curvature + offset) * speed, curvature * speed)
          self.safety.set_controls_allowed(True)
          self.safety.set_desired_curvature_last(round(command * 50000))
          msg = self.packer.make_can_msg_safety("LateralMotionControl2", 0, {
            "LatCtl_D2_Rq": 1, "LatCtlCurv_No_Actl": command, "LatCtlCrv_NoRate2_Actl": 0, "LatCtlPath_An_Actl": 0,
            "LatCtlPathOffst_L_Actl": 0})
          allowed = (command == curvature) == bool(param_sp & BIT)
          self.assertEqual(allowed, self.safety.safety_tx_hook(msg))


if __name__ == "__main__":
  unittest.main()
