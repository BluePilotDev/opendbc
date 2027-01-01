#!/usr/bin/env python3
# BluePilot: the 1-Pedal Drive toggle request (APIM_Data_FD1), allowed only with FordSafetyFlagsBP.ONE_PEDAL_AUTO
# on the CAN FD openpilot-longitudinal TX sets.
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.ford.values import FordSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.ford.bluepilot.values_bp import FordSafetyFlagsBP

PRESS = bytes.fromhex("0000a000001efde4")
CLEAR = bytes.fromhex("0000a000001efce4")
LONG = FordSafetyFlags.CANFD.value | FordSafetyFlags.LONG_CONTROL.value


class TestFordOnePedalSafety(unittest.TestCase):
  def _init(self, param=LONG, sp=FordSafetyFlagsBP.ONE_PEDAL_AUTO):
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.ford, param)
    self.safety.init_tests()

  def _tx(self, dat):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x32B, 0, dat))

  def test_allowed_with_the_flag_engaged_or_not(self):
    self._init()
    for controls_allowed in (False, True):  # it is turned back off after disengaging
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(PRESS))
      self.assertTrue(self._tx(CLEAR))

  def test_refused_without_the_flag_or_openpilot_longitudinal(self):
    for param, sp in ((LONG, 0), (FordSafetyFlags.CANFD.value, FordSafetyFlagsBP.ONE_PEDAL_AUTO)):
      self._init(param, sp)
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._tx(PRESS))

  def test_only_the_request_bit_may_change(self):
    self._init()
    for dat in ("0100a000001efde4", "0001a000001efde4", "0000a000001e00e4", "0000a000001efee4"):
      self.assertFalse(self._tx(bytes.fromhex(dat)), dat)


if __name__ == "__main__":
  unittest.main()
