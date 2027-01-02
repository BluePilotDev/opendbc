#!/usr/bin/env python3
# BluePilot (bp-full): openpilot's Set+/Set- presses (ICBM, sunnypilot/car/ford/bluepilot/icbm.py) only while
# controls are allowed, like resume: on a Ford with ACC on but not engaged, Set engages ACC at the current
# speed. Tested on the two stock-ACC configurations, where ICBM runs.
import unittest
from typing import TYPE_CHECKING

import opendbc.safety.tests.test_ford as ford
import opendbc.safety.tests.test_ford_bp_stock_long as bp_stock_long

SET_BUTTONS = ("CcAslButtnSetIncPress", "CcAslButtnSetDecPress")

if TYPE_CHECKING:
  _Base = ford.TestFordSafetyBase
else:
  _Base = object


class SetButtonsMixin(_Base):
  def test_set_buttons_need_controls_allowed(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      for button in SET_BUTTONS:
        for bus in (0, 2):
          with self.subTest(allowed=allowed, button=button, bus=bus):
            self.assertEqual(allowed, self._tx(self.packer.make_can_msg_safety("Steering_Data_FD1", bus, {button: 1})))

  def test_a_cancel_carrying_a_set_button_needs_controls_allowed(self):
    # why openpilot's own cancel/resume/TJA frames don't replay a Set+/Set- the driver holds
    # (drop_held_set_buttons in sunnypilot/car/ford/bluepilot/icbm.py): the cancel would be rejected with it
    self._rx(self._pcm_status_msg(True))  # cruise engaged: a cancel alone is allowed
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      for button in SET_BUTTONS:
        for bus in (0, 2):
          with self.subTest(allowed=allowed, button=button, bus=bus):
            cancel = {"CcAslButtnCnclPress": 1, button: 1}
            self.assertEqual(allowed, self._tx(self.packer.make_can_msg_safety("Steering_Data_FD1", bus, cancel)))
            self.assertTrue(self._tx(self._acc_button_msg(ford.Buttons.CANCEL, bus)))


class TestFordCANFDStockSetButtons(SetButtonsMixin, ford.TestFordCANFDStockSafety):
  pass


class TestFordCANStockSetButtons(SetButtonsMixin, bp_stock_long.TestFordCANStockSafety):
  pass


if __name__ == "__main__":
  unittest.main()
