"""BluePilot (bp-full): the alpha toggle decides openpilot longitudinal vs stock ACC on every Ford,
and a CAN FD Ford gets Steer_Assist_Data as its radar. The 16-byte Fords (FordFlags.TRON) are the exception to both:
Ford's own ACC with no toggle, and no radar entry."""
import unittest

from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC, FordFlags, FordSafetyFlags, RADAR
from opendbc.sunnypilot.car.ford.bluepilot.interfaces_ext import FORD_SAFETY_BP_STOCK_LONG


# the 16-byte platforms: the two with FW fingerprints, and those chosen in the vehicle list only
TRON_PLATFORMS = {CAR.FORD_F_150_MK14_5, CAR.FORD_EXPLORER_MK6_5, CAR.FORD_BRONCO_SPORT_MK1_5, CAR.FORD_EXPEDITION_MK5_5,
                  CAR.FORD_F_SUPER_DUTY_MK5, CAR.FORD_MAVERICK_MK1_5, CAR.FORD_MUSTANG_MK7, CAR.FORD_MUSTANG_MACH_E_MK1_5,
                  CAR.FORD_TRANSIT_MK4_5}


class TestFordLongMode(unittest.TestCase):
  def test_every_platform(self):
    for car in CAR:
      for alpha_long in (False, True):
        with self.subTest(car=car, alpha_long=alpha_long):
          CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], alpha_long, False, False)
          param = CP.safetyConfigs[-1].safetyParam
          canfd = bool(CP.flags & FordFlags.CANFD)
          tron = bool(CP.flags & FordFlags.TRON)
          self.assertEqual(tron, car in TRON_PLATFORMS)

          self.assertEqual(CP.alphaLongitudinalAvailable, not tron)
          self.assertEqual(CP.openpilotLongitudinalControl, alpha_long and not tron)
          self.assertEqual(bool(param & FordSafetyFlags.LONG_CONTROL), alpha_long and not tron)
          # the stock-ACC bit only ever restricts a CAN Ford with the toggle off
          self.assertEqual(bool(param & FORD_SAFETY_BP_STOCK_LONG), not canfd and not alpha_long)

          self.assertEqual(CP.radarUnavailable, tron)
          if canfd and not tron:
            self.assertEqual(DBC[car][Bus.radar], RADAR.STEER_ASSIST_DATA)


if __name__ == '__main__':
  unittest.main()
