#!/usr/bin/env python3
"""BluePilot: the Ford mode's 16-byte configuration, parameter 6 (CAN FD and TRON, as car init sets it when a matched
16-byte platform's camera sends LateralMotionControl2 at 16 bytes). Built from the base DBC with each
frame's bytes 8-15 zero, as the 2024-26 F-150's and the 2025-26 Explorer's modules carry them (their CAN-interface
records, read from the firmware; on both logged 2024+ F-150s every one of these lengths): the panda sees the 16-byte bus,
so its checks allow controls, and lets openpilot's 16-byte steering frame through."""
import unittest

from opendbc.can import CANPacker
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP

PARAM_CANFD_TRON = 6
SIXTEEN = ("BrakeSysFeatures", "EngVehicleSpThrottle2", "EngBrakeData", "EngVehicleSpThrottle", "DesiredTorqBrk",
           "BrakeSnData_3", "Lane_Assist_Data3_FD1")
EIGHT = ("Yaw_Data_FD1", "Steering_Data_FD1")


class TestFordSixteenByteMode(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("ford_lincoln_base_pt")
    self.safety = libsafety_py.libsafety
    self._start(0)

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

  def _start(self, param_sp: int):
    self.safety.set_current_safety_param_sp(param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.ford, PARAM_CANFD_TRON)
    self.safety.init_tests()

  def _msg(self, name: str, length: int, values: dict | None = None):
    addr, dat, bus = self.packer.make_can_msg(name, 0, values or {})
    return libsafety_py.make_CANPacket(addr, bus, bytes(dat[:8]).ljust(length, b"\x00"))

  def _receive_bus(self, skip: str = "", lane_status_length: int = 16):
    for name in SIXTEEN:
      if name == skip:
        continue
      values = {"Veh_V_ActlBrk": 72., "VehVActlBrk_D_Qf": 3} if name == "BrakeSysFeatures" else \
               {"Veh_V_ActlEng": 72., "VehVActlEng_D_Qf": 3} if name == "EngVehicleSpThrottle2" else {}
      length = lane_status_length if name == "Lane_Assist_Data3_FD1" else 16
      self.safety.safety_rx_hook(self._msg(name, length, values))
    for name in EIGHT:
      self.safety.safety_rx_hook(self._msg(name, 8, {"VehYawWActl_D_Qf": 3} if name == "Yaw_Data_FD1" else {}))

  def test_the_16_byte_receive_checks_are_valid(self):
    self._receive_bus()
    self.assertTrue(self.safety.safety_config_valid())

  def test_the_lane_centering_status_is_required_at_8_or_16_bytes(self):
    # the steering module SZ1C-14D003-AC sends 0x3CC at 8 bytes and the rest of the 16-byte bus at 16; without the status,
    # or at any other length, the checks stay invalid
    for length, valid in ((16, True), (8, True), (12, False)):
      with self.subTest(length=length):
        self._start(0)
        self._receive_bus(skip="Lane_Assist_Data3_FD1")
        self.assertFalse(self.safety.safety_config_valid())
        self._receive_bus(lane_status_length=length)
        self.assertEqual(valid, self.safety.safety_config_valid())

  def test_an_8_byte_lane_centering_status_still_times_out(self):
    self._receive_bus(lane_status_length=8)
    self.safety.safety_tick()
    self.assertTrue(self.safety.safety_config_valid())
    self.safety.set_timer(2_000_000)
    self._receive_bus(skip="Lane_Assist_Data3_FD1")
    self.safety.safety_tick()
    self.assertFalse(self.safety.safety_config_valid())

  def test_0x077_is_a_receive_check_only_with_firmware_control(self):
    # BluePilot: the brake module's compensated yaw rate (BrakeSnData_3, 0x077) is required, at 16 bytes, only with
    # firmware control selected at car start (startup bit 6); without it (stock, or BluePilot's own lateral) the bus is
    # valid without it, as on every other Ford
    for param_sp, required in ((0, False), (int(FordSafetyFlagsSP.BP_LATERAL), False), (int(FordSafetyFlagsSP.BP_FIRMWARE), True)):
      with self.subTest(param_sp=param_sp):
        self._start(param_sp)
        self._receive_bus(skip="BrakeSnData_3")
        self.assertEqual(not required, self.safety.safety_config_valid())
        self._receive_bus()
        self.assertTrue(self.safety.safety_config_valid())

  def test_a_16_byte_steering_frame_with_a_zero_tail_is_let_through(self):
    self._receive_bus()
    self.safety.set_controls_allowed(True)
    inactive = {"LatCtl_D2_Rq": 0, "LatCtlPathOffst_L_Actl": 0, "LatCtlPath_An_Actl": 0, "LatCtlCurv_No_Actl": 0,
                "LatCtlCrv_NoRate2_Actl": 0}
    self.assertTrue(self.safety.safety_tx_hook(self._msg("LateralMotionControl2", 16, inactive)))
    self.assertTrue(self.safety.safety_tx_hook(self._msg("Lane_Assist_Data1", 16)))


if __name__ == "__main__":
  unittest.main()
