"""BluePilot (bp-full): classic measures on the brake module's compensated yaw rate (0x077) where the car sends it
(BluePilotDev/bluepilot-lateral#102). Car start sets startup bit 12 when the fingerprint holds 0x077 on the main bus; with
it, BluePilot's own lateral reads 0x077 in the car state as firmware control does. Without it nothing changes."""
import math
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC
from opendbc.car.structs import CarParamsSP
from opendbc.sunnypilot.car.ford.bluepilot.interfaces_ext import apply_ford_ext_params_sp
from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP
from opendbc.sunnypilot.car.interfaces import setup_interfaces

BIT = FordSafetyFlagsSP.COMPENSATED_YAW
CARS = (CAR.FORD_F_150_MK14, CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_F_150_MK14_5)
TRON = CAR.FORD_F_150_MK14_5  # a 16-byte platform: its 0x077 is 16 bytes, as the panda's 16-byte receive list has it


def fingerprint(bus: int | None, length: int = 8, **others: int):
  """An empty fingerprint with 0x077 on this bus at this length (None: nowhere); others: bus number (b4=...) -> one
  frame of other traffic there."""
  fp = gen_empty_fingerprint()
  if bus is not None:
    fp[bus][0x77] = length
  for name in others:
    fp[int(name[1:])][0x415] = others[name]
  return fp


def bit_set(car, fp) -> bool:
  """Whether car start's _get_params_sp step sets the bit for this fingerprint."""
  CP = CarInterface.get_non_essential_params(car)
  CP_SP = CarParamsSP()
  apply_ford_ext_params_sp(CP_SP, CP, fp)
  return bool(CP_SP.safetyParam & BIT)


def car_start(car, fp, params=None):
  """CarParams and CarParamsSP as car start leaves them: the firmware query found no steering module row, so BluePilot's
  own lateral steers (bit 5)."""
  CP = CarInterface.get_params(car, fp, [], False, False, False)
  CP_SP = CarInterface.get_params_sp(CP, car, fp, [], False, False, False)
  setup_interfaces(CarInterface, CP, CP_SP, [params or {}])
  return CP, CP_SP


class TestDetection(unittest.TestCase):
  def test_the_bit_is_set_when_the_fingerprint_has_0x077_on_the_main_bus(self):
    for car in CARS:
      length = 16 if car == TRON else 8
      for bus, expected in ((0, True), (None, False), (2, False)):
        with self.subTest(car=str(car), bus=bus):
          _, CP_SP = car_start(car, fingerprint(bus, length))
          self.assertTrue(CP_SP.safetyParam & FordSafetyFlagsSP.BP_LATERAL)
          self.assertEqual(bool(CP_SP.safetyParam & BIT), expected)

  def test_only_at_the_length_the_pandas_receive_check_takes(self):
    """8 bytes, or 16 on a 16-byte (TRON) platform: a 0x077 the panda's receive check would refuse sets no bit"""
    for car, length, expected in ((CAR.FORD_F_150_MK14, 8, True), (CAR.FORD_F_150_MK14, 16, False), (CAR.FORD_F_150_MK14, 6, False),
                                  (TRON, 16, True), (TRON, 8, False)):
      with self.subTest(car=str(car), length=length):
        self.assertEqual(bit_set(car, fingerprint(0, length)), expected)

  def test_a_fingerprint_without_the_main_bus_sets_no_bit(self):
    self.assertFalse(bit_set(CAR.FORD_F_150_MK14, {2: {0x77: 8}}))

  def test_an_external_panda_reads_its_own_main_bus(self):
    """Behind an external panda the car's main bus is 4: 0x077 there sets the bit; 0x077 on bus 0 only does not"""
    self.assertTrue(bit_set(CAR.FORD_F_150_MK14, fingerprint(4)))
    self.assertFalse(bit_set(CAR.FORD_F_150_MK14, fingerprint(0, b4=8)))


class TestCarState(unittest.TestCase):
  def _states(self, car, param_sp):
    CP = CarInterface.get_non_essential_params(car)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, car)
    CP_SP.safetyParam = param_sp
    return CarState.get_can_parsers(CP, CP_SP)[Bus.pt].message_states

  def test_0x077_is_required_with_the_bit_and_classic(self):
    """With the bit, classic requires 0x077 as firmware control does; without it (or with the pinion source) the car state
    does not parse it, as before"""
    lateral = int(FordSafetyFlagsSP.BP_LATERAL)
    pinion = int(FordSafetyFlagsSP.STEER_ANGLE_CURVATURE) | (8 << FordSafetyFlagsSP.PINION_GEOMETRY_SHIFT)
    for car in CARS:
      for param_sp, required in ((lateral | BIT, True), (lateral, False), (BIT, False), (lateral | pinion | BIT, False)):
        with self.subTest(car=str(car), param_sp=param_sp):
          states = self._states(car, param_sp)
          self.assertEqual(required, 0x77 in states)
          if required:
            self.assertFalse(states[0x77].ignore_alive)

  def test_with_the_bit_classic_reads_the_compensated_yaw_rate(self):
    """yaw_rate_meas follows 0x077 (rad/s) and holds over the power-up pattern (raw 0xFFE); without the bit it stays 0"""
    for param_sp, read in ((int(FordSafetyFlagsSP.BP_LATERAL) | BIT, True), (int(FordSafetyFlagsSP.BP_LATERAL), False)):
      with self.subTest(param_sp=param_sp):
        CP = CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14)
        CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FORD_F_150_MK14)
        CP_SP.safetyParam = param_sp
        CI = CarInterface(CP, CP_SP)
        CS = CI.CS
        assert isinstance(CS, CarState)
        packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
        t = 0
        for deg_s in (10.0, 0xFFE * 0.03663 - 75):
          addr, dat, bus = packer.make_can_msg("BrakeSnData_3", 0, {"VehYawComp_W_Actl": deg_s})
          t += 10_000_000
          CI.update([(t, [CanData(addr, dat, bus)])])
          self.assertAlmostEqual(CS.yaw_rate_meas, math.radians(10.0) if read else 0.0, delta=math.radians(0.03663))


if __name__ == "__main__":
  unittest.main()
