"""BluePilot (bp-full): Ford ICBM and PCM set-speed stepping (sunnypilot/car/ford/bluepilot/icbm.py)."""
import inspect
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR
from opendbc.sunnypilot.car.ford.bluepilot.icbm import (
  DRIVER_BUTTONS, DRIVER_HOLD_OFF, ICBM_STEP, SET_SPEED_STEP_CARS, IcbmExt, SetSpeedStepExt,
)

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState
DBC = "ford_lincoln_base_pt"
CAN = NS(main=0, camera=2)


def stock_buttons(**values):
  """Steering_Data_FD1 as the car state hands it over: every signal, all 0 unless given."""
  stock = dict(CANParser(DBC, [("Steering_Data_FD1", 10)], 0).vl["Steering_Data_FD1"])
  stock.update(values)
  return stock


def cc_sp(button):
  return NS(intelligentCruiseButtonManagement=NS(sendButton=button))


def decode(msg):
  address, dat, bus = msg
  parser = CANParser(DBC, [("Steering_Data_FD1", 10)], bus)
  parser.update([(0, [(address, dat, bus)])])
  return parser.vl["Steering_Data_FD1"]


TRON_PLATFORMS = {CAR.FORD_F_150_MK14_5, CAR.FORD_EXPLORER_MK6_5, CAR.FORD_BRONCO_SPORT_MK1_5, CAR.FORD_EXPEDITION_MK5_5,
                  CAR.FORD_F_SUPER_DUTY_MK5, CAR.FORD_MAVERICK_MK1_5, CAR.FORD_MUSTANG_MK7, CAR.FORD_MUSTANG_MACH_E_MK1_5,
                  CAR.FORD_TRANSIT_MK4_5}


class TestIcbmExt(unittest.TestCase):
  def setUp(self):
    self.icbm = IcbmExt()
    self.packer = CANPacker(DBC)

  def sends(self, button, frame, stock=None):
    return self.icbm.update(cc_sp(button), NS(buttons_stock_values=stock or stock_buttons()), self.packer, CAN, frame)

  def test_increase_and_decrease_on_both_buses(self):
    msgs = self.sends(SendButtonState.increase, 0)
    self.assertEqual(sorted(bus for _, _, bus in msgs), [CAN.main, CAN.camera])
    for m in msgs:
      self.assertEqual((decode(m)["CcAslButtnSetIncPress"], decode(m)["CcAslButtnSetDecPress"]), (1, 0))
    icbm_dec = IcbmExt()
    for m in icbm_dec.update(cc_sp(SendButtonState.decrease), NS(buttons_stock_values=stock_buttons()), self.packer, CAN, 0):
      self.assertEqual((decode(m)["CcAslButtnSetIncPress"], decode(m)["CcAslButtnSetDecPress"]), (0, 1))

  def test_no_request_sends_nothing(self):
    self.assertEqual(self.sends(SendButtonState.none, 100), [])

  def test_two_frame_burst_and_230ms_coprime_step(self):
    sent = [f for f in range(50) if self.sends(SendButtonState.increase, f)]
    self.assertEqual(sent, [0, 1, ICBM_STEP, ICBM_STEP + 1, 2 * ICBM_STEP, 2 * ICBM_STEP + 1])

  def test_suppresses_during_all_15_driver_buttons_and_400ms_cooldown(self):
    self.assertEqual(len(DRIVER_BUTTONS), 15)
    for sig in DRIVER_BUTTONS:
      with self.subTest(sig=sig):
        icbm = IcbmExt()
        cs_down = NS(buttons_stock_values=stock_buttons(**{sig: 1}))
        cs_up = NS(buttons_stock_values=stock_buttons())
        self.assertEqual(icbm.update(cc_sp(SendButtonState.increase), cs_down, self.packer, CAN, 10), [])
        for f in range(11, 10 + DRIVER_HOLD_OFF + 1):
          self.assertEqual(icbm.update(cc_sp(SendButtonState.increase), cs_up, self.packer, CAN, f), [])
        # First frame after cooldown fires 2-frame burst
        self.assertTrue(icbm.update(cc_sp(SendButtonState.increase), cs_up, self.packer, CAN, 10 + DRIVER_HOLD_OFF + 1))
        self.assertTrue(icbm.update(cc_sp(SendButtonState.increase), cs_up, self.packer, CAN, 10 + DRIVER_HOLD_OFF + 2))
        self.assertEqual(icbm.update(cc_sp(SendButtonState.increase), cs_up, self.packer, CAN, 10 + DRIVER_HOLD_OFF + 3), [])

  def test_stock_values_pass_through_unchanged(self):
    stock = stock_buttons(TurnLghtSwtch_D_Stat=1, CcAslButtnSetDecPress=0)
    before = dict(stock)
    msgs = self.sends(SendButtonState.increase, 0, stock)
    self.assertEqual(decode(msgs[0])["TurnLghtSwtch_D_Stat"], 1)
    self.assertEqual(stock, before)


class TestSetSpeedStepExt(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC)

  def _make_stepper(self, car=CAR.FORD_F_150_MK14, op_long=True):
    return SetSpeedStepExt(NS(openpilotLongitudinalControl=op_long, carFingerprint=car))

  def _cc(self, set_speed_ms, enabled=True, cancel=False, resume=False):
    return NS(enabled=enabled, cruiseControl=NS(cancel=cancel, resume=resume), hudControl=NS(setSpeed=set_speed_ms))

  def _cs(self, pcm_speed_ms, metric=False, cruise_enabled=True, stock=None):
    return NS(
      cruise_speed_metric=metric,
      buttons_stock_values=stock or stock_buttons(),
      out=NS(cruiseState=NS(enabled=cruise_enabled, speed=pcm_speed_ms)),
    )

  def test_steps_up_and_down_with_two_frame_burst_on_230ms_cadence(self):
    stepper = self._make_stepper(CAR.FORD_F_150_MK14)
    cc = self._cc(65 * CV.MPH_TO_MS)
    cs = self._cs(60 * CV.MPH_TO_MS)
    sent = [f for f in range(50) if stepper.update(cc, cs, self.packer, CAN, f)]
    self.assertEqual(sent, [0, 1, ICBM_STEP, ICBM_STEP + 1, 2 * ICBM_STEP, 2 * ICBM_STEP + 1])
    msgs = stepper.update(self._cc(55 * CV.MPH_TO_MS), cs, self.packer, CAN, 3 * ICBM_STEP)
    self.assertEqual(decode(msgs[0])["CcAslButtnSetDecPress"], 1)
    msgs2 = stepper.update(self._cc(55 * CV.MPH_TO_MS), cs, self.packer, CAN, 3 * ICBM_STEP + 1)
    self.assertEqual(decode(msgs2[0])["CcAslButtnSetDecPress"], 1)
    # Matching target sends nothing
    self.assertEqual(stepper.update(self._cc(60 * CV.MPH_TO_MS), cs, self.packer, CAN, 4 * ICBM_STEP), [])

  def test_platform_min_set_speed_floor(self):
    # Continental VLE platforms clamp minimum set speed at 20 mph / 33 km/h; F-150 at 15 mph / 25 km/h
    explorer = self._make_stepper(CAR.FORD_EXPLORER_MK6)
    self.assertEqual(explorer.update(self._cc(15 * CV.MPH_TO_MS), self._cs(20 * CV.MPH_TO_MS), self.packer, CAN, 0), [])
    self.assertEqual(explorer.update(self._cc(28 * CV.KPH_TO_MS), self._cs(33 * CV.KPH_TO_MS, metric=True), self.packer, CAN, ICBM_STEP), [])
    f150 = self._make_stepper(CAR.FORD_F_150_MK14)
    msgs = f150.update(self._cc(15 * CV.MPH_TO_MS), self._cs(20 * CV.MPH_TO_MS), self.packer, CAN, 0)
    self.assertEqual(decode(msgs[0])["CcAslButtnSetDecPress"], 1)

  def test_driver_button_cancels_active_burst_and_holds_off(self):
    stepper = self._make_stepper(CAR.FORD_EXPLORER_MK6)
    cc = self._cc(65 * CV.MPH_TO_MS)
    # Start burst on frame 0; driver presses button on frame 1 -> cancels 2nd burst frame & holds off 40 frames
    self.assertTrue(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS), self.packer, CAN, 0))
    self.assertEqual(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS, stock=stock_buttons(CcAslButtnSetIncPress=1)), self.packer, CAN, 1), [])
    self.assertEqual(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS), self.packer, CAN, ICBM_STEP), [])
    self.assertTrue(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS), self.packer, CAN, 2 * ICBM_STEP))

  def test_disabled_for_stock_acc_or_non_supported_car(self):
    cc = self._cc(65 * CV.MPH_TO_MS)
    cs = self._cs(60 * CV.MPH_TO_MS)
    self.assertEqual(self._make_stepper(CAR.FORD_F_150_MK14, op_long=False).update(cc, cs, self.packer, CAN, 0), [])
    self.assertEqual(self._make_stepper(CAR.FORD_FOCUS_MK4, op_long=True).update(cc, cs, self.packer, CAN, 0), [])


class TestFordIcbmAvailable(unittest.TestCase):
  def test_every_ford_is_icbm_available(self):
    for car in CAR:
      with self.subTest(car=car):
        CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
        CP_SP = CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), [], False, False, False)
        self.assertEqual(CP_SP.intelligentCruiseButtonManagementAvailable, car not in TRON_PLATFORMS)
        self.assertTrue(CP_SP.pcmCruiseSpeed)

  def test_pcm_cruise_speed_false_on_supported_op_long_platforms(self):
    for car in CAR:
      if car in TRON_PLATFORMS:
        continue
      with self.subTest(car=car):
        CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], True, False, False)
        CP_SP = CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), [], True, False, False)
        self.assertEqual(CP_SP.pcmCruiseSpeed, car not in SET_SPEED_STEP_CARS)

  def test_one_get_params_sp(self):
    import opendbc.car.ford.interface as ford_interface
    self.assertEqual(inspect.getsource(ford_interface).count("def _get_params_sp("), 1)


if __name__ == '__main__':
  unittest.main()
