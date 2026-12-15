"""BluePilot (bp-full): Ford ICBM and PCM set-speed stepping (sunnypilot/car/ford/bluepilot/icbm.py)."""
import inspect
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANDefine, CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford import fordcan
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR
from opendbc.sunnypilot.car.ford.bluepilot.icbm import (
  DRIVER_BUTTON_SIGNALS, DRIVER_HOLD_OFF, ICBM_STEP, SET_SPEED_STEP_CARS, IcbmExt, SetSpeedStepExt,
  drop_held_set_buttons, press_allowed,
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


def engaged(stock=None, **changed):
  """CarControl and the car state with cruise engaged on both sides and nothing else going on, then `changed`."""
  state = {"enabled": True, "pcm": True, "cancel": False, "resume": False, "override": False, "gas": False, "brake": False, **changed}
  CC = NS(enabled=state["enabled"], cruiseControl=NS(cancel=state["cancel"], resume=state["resume"], override=state["override"]))
  CS = NS(buttons_stock_values=stock or stock_buttons(),
          out=NS(cruiseState=NS(enabled=state["pcm"]), gasPressed=state["gas"], brakePressed=state["brake"]))
  return CC, CS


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

  def sends(self, button, frame, stock=None, **changed):
    CC, CS = engaged(stock, **changed)
    return self.icbm.update(CC, cc_sp(button), CS, self.packer, CAN, frame)

  def test_increase_and_decrease_on_both_buses(self):
    msgs = self.sends(SendButtonState.increase, 0)
    self.assertEqual(sorted(bus for _, _, bus in msgs), [CAN.main, CAN.camera])
    for m in msgs:
      self.assertEqual((decode(m)["CcAslButtnSetIncPress"], decode(m)["CcAslButtnSetDecPress"]), (1, 0))
    icbm_dec = IcbmExt()
    CC, CS = engaged()
    for m in icbm_dec.update(CC, cc_sp(SendButtonState.decrease), CS, self.packer, CAN, 0):
      self.assertEqual((decode(m)["CcAslButtnSetIncPress"], decode(m)["CcAslButtnSetDecPress"]), (0, 1))

  def test_no_request_sends_nothing(self):
    self.assertEqual(self.sends(SendButtonState.none, 100), [])

  def test_two_frame_burst_and_230ms_coprime_step(self):
    sent = [f for f in range(50) if self.sends(SendButtonState.increase, f)]
    self.assertEqual(sent, [0, 1, ICBM_STEP, ICBM_STEP + 1, 2 * ICBM_STEP, 2 * ICBM_STEP + 1])

  def test_sent_only_while_engaged_on_both_sides_with_nothing_else_going_on(self):
    self.assertTrue(press_allowed(*engaged()))
    for changed in ({"enabled": False}, {"pcm": False}, {"cancel": True}, {"resume": True}, {"override": True}, {"gas": True}, {"brake": True}):
      with self.subTest(changed=changed):
        self.icbm = IcbmExt()
        self.assertFalse(press_allowed(*engaged(**changed)))
        self.assertEqual(self.sends(SendButtonState.increase, 0, **changed), [])
    self.icbm = IcbmExt()
    self.assertEqual(len(self.sends(SendButtonState.increase, 0)), 2)

  def test_suppresses_during_all_22_driver_buttons_and_400ms_cooldown(self):
    self.assertEqual(len(DRIVER_BUTTON_SIGNALS), 22)
    for sig in DRIVER_BUTTON_SIGNALS:
      with self.subTest(sig=sig):
        icbm = IcbmExt()
        cc_down, cs_down = engaged(stock_buttons(**{sig: 1}))
        cc_up, cs_up = engaged()
        self.assertEqual(icbm.update(cc_down, cc_sp(SendButtonState.increase), cs_down, self.packer, CAN, 10), [])
        for f in range(11, 10 + DRIVER_HOLD_OFF + 1):
          self.assertEqual(icbm.update(cc_up, cc_sp(SendButtonState.increase), cs_up, self.packer, CAN, f), [])
        # First frame after cooldown fires 2-frame burst
        self.assertTrue(icbm.update(cc_up, cc_sp(SendButtonState.increase), cs_up, self.packer, CAN, 10 + DRIVER_HOLD_OFF + 1))
        self.assertTrue(icbm.update(cc_up, cc_sp(SendButtonState.increase), cs_up, self.packer, CAN, 10 + DRIVER_HOLD_OFF + 2))
        self.assertEqual(icbm.update(cc_up, cc_sp(SendButtonState.increase), cs_up, self.packer, CAN, 10 + DRIVER_HOLD_OFF + 3), [])
    for other in ({"TurnLghtSwtch_D_Stat": 1}, {"TjaButtnOnOffPress": 1}, {"CcAslButtnDeny_B_Actl": 1}):  # not a cruise press
      self.icbm = IcbmExt()
      self.assertEqual(len(self.sends(SendButtonState.increase, 0, stock_buttons(**other))), 2)

  def test_the_drivers_buttons_are_every_button_on_the_message_but_the_lane_ones(self):
    # by what the DBC says a 1 means, not by the signal's name
    pressed = {signal for signal, values in CANDefine(DBC).dv["Steering_Data_FD1"].items() if "PRESSED" in str(values.get(1)).upper()}
    lane_buttons = {"TjaButtnOnOffPress", "LaSwtchPos_D_Stat"}  # lane centering and lane keeping: not cruise inputs
    self.assertEqual(set(DRIVER_BUTTON_SIGNALS), pressed - lane_buttons)
    self.assertTrue(lane_buttons <= pressed)
    self.assertEqual(len(DRIVER_BUTTON_SIGNALS), len(set(DRIVER_BUTTON_SIGNALS)))
    self.assertTrue(set(DRIVER_BUTTON_SIGNALS) <= set(stock_buttons()))

  def test_stock_values_pass_through_unchanged(self):
    stock = stock_buttons(TurnLghtSwtch_D_Stat=1, CcAslButtnSetDecPress=0)
    before = dict(stock)
    msgs = self.sends(SendButtonState.increase, 0, stock)
    self.assertEqual(decode(msgs[0])["TurnLghtSwtch_D_Stat"], 1)
    self.assertEqual(stock, before)


class TestDropHeldSetButtons(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC)

  def test_cancel_resume_tja_frames_lose_a_held_set_button_and_nothing_else(self):
    for held in ({}, {"CcAslButtnSetIncPress": 1}, {"CcAslButtnSetDecPress": 1}, {"CcAslButtnSetIncPress": 1, "CcAslButtnSetDecPress": 1}):
      for kwargs, pressed in (({"cancel": True}, "CcAslButtnCnclPress"), ({"resume": True}, "CcAsllButtnResPress"),
                              ({"tja_toggle": True}, "TjaButtnOnOffPress")):
        with self.subTest(held=held, pressed=pressed):
          stock = stock_buttons(TurnLghtSwtch_D_Stat=1, **held)
          clean = decode(fordcan.create_button_msg(self.packer, 0, {**stock, "CcAslButtnSetIncPress": 0, "CcAslButtnSetDecPress": 0}, **kwargs))
          out = decode(drop_held_set_buttons([fordcan.create_button_msg(self.packer, 0, stock, **kwargs)])[0])
          self.assertEqual(out, clean)
          self.assertEqual((out[pressed], out["CcAslButtnSetIncPress"], out["CcAslButtnSetDecPress"], out["TurnLghtSwtch_D_Stat"]), (1, 0, 0, 1))

  def test_other_messages_are_untouched(self):
    other = [CanData(0x186, b"\xff" * 8, 0), CanData(0x3CA, b"\xff" * 8, 0)]
    self.assertEqual(drop_held_set_buttons(other), other)


class TestCarControllerButtons(unittest.TestCase):
  """The real car controller, fed CAN: when ICBM's presses go out and what openpilot's own button frames carry."""

  def _make_ci(self):
    car = CAR.FORD_F_150_MK14
    CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), [], False, False, False)
    return CarInterface(CP, CP_SP)

  def setUp(self):
    self.packer = CANPacker(DBC)

  def button_frames(self, pcm_engaged, button=SendButtonState.none, held=(), gas=False, brake=False, **cc):
    """Steering_Data_FD1 as openpilot sends it over 12 controller frames, decoded."""
    CI = self._make_ci()
    can = [self.packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": 5 if pcm_engaged else 0, "BpedDrvAppl_D_Actl": 2 if brake else 0}),
           self.packer.make_can_msg("EngVehicleSpThrottle", 0, {"ApedPos_Pc_ActlArb": 20 if gas else 0}),
           self.packer.make_can_msg("Steering_Data_FD1", 0, dict.fromkeys(held, 1))]
    CC_SP = structs.CarControlSP()
    CC_SP.intelligentCruiseButtonManagement.sendButton = button
    CC = structs.CarControl(**cc).as_reader()
    out = []
    nanos = 10_000_000
    CI.update([(nanos, can)])  # the parser shows a message from its second sample on
    for _ in range(12):
      nanos += 10_000_000
      CS = CI.update([(nanos, can)])[0]
      self.assertEqual((CS.cruiseState.enabled, CS.gasPressed, CS.brakePressed), (pcm_engaged, gas, brake))
      _, sends = CI.apply(CC, CC_SP, nanos)
      out += [{**decode(m), "bus": m[2]} for m in sends if m[0] == 0x083]
    return out

  def test_icbm_presses_only_while_engaged_on_both_sides_with_no_cancel_resume_or_override(self):
    for enabled in (True, False):
      for pcm_engaged in (True, False):
        for cruise in ({}, {"cancel": True}, {"resume": True}, {"override": True}):
          with self.subTest(enabled=enabled, pcm_engaged=pcm_engaged, cruise=cruise):
            frames = self.button_frames(pcm_engaged, SendButtonState.increase, enabled=enabled, cruiseControl=cruise)
            pressed = any(f["CcAslButtnSetIncPress"] for f in frames)
            self.assertEqual(pressed, enabled and pcm_engaged and not cruise)

  def test_a_press_is_sent_on_both_buses_as_two_frame_burst(self):
    frames = self.button_frames(True, SendButtonState.decrease, enabled=True)
    self.assertEqual(sorted((f["bus"], f["CcAslButtnSetIncPress"], f["CcAslButtnSetDecPress"]) for f in frames),
                     [(0, 0, 1), (0, 0, 1), (2, 0, 1), (2, 0, 1)])

  def test_no_press_while_the_driver_presses_a_cruise_button(self):
    for held in DRIVER_BUTTON_SIGNALS:
      for button in (SendButtonState.increase, SendButtonState.decrease):
        with self.subTest(held=held, button=button):
          self.assertEqual(self.button_frames(True, button, held=(held,), enabled=True), [])

  def test_no_press_with_a_pedal_down_before_the_host_has_seen_it(self):
    for pedal in ({"gas": True}, {"brake": True}):
      with self.subTest(pedal=pedal):
        self.assertEqual(self.button_frames(True, SendButtonState.increase, enabled=True, **pedal), [])
    self.assertTrue(self.button_frames(True, SendButtonState.increase, enabled=True))

  def test_cancel_and_resume_do_not_replay_a_set_button_the_driver_holds(self):
    for held in ("CcAslButtnSetIncPress", "CcAslButtnSetDecPress"):
      for cruise, sent in (({"cancel": True}, "CcAslButtnCnclPress"), ({"resume": True}, "CcAsllButtnResPress")):
        with self.subTest(held=held, sent=sent):
          frames = self.button_frames(True, held=(held,), enabled=False, cruiseControl=cruise)
          self.assertTrue(frames)
          for f in frames:
            self.assertEqual((f[sent], f["CcAslButtnSetIncPress"], f["CcAslButtnSetDecPress"]), (1, 0, 0))


class TestSetSpeedStepExt(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC)

  def _make_stepper(self, car=CAR.FORD_F_150_MK14, op_long=True):
    return SetSpeedStepExt(NS(openpilotLongitudinalControl=op_long, carFingerprint=car))

  def _cc(self, set_speed_ms, enabled=True, cancel=False, resume=False, override=False):
    return NS(enabled=enabled, cruiseControl=NS(cancel=cancel, resume=resume, override=override), hudControl=NS(setSpeed=set_speed_ms))

  def _cs(self, pcm_speed_ms, metric=False, cruise_enabled=True, stock=None, gas=False, brake=False):
    return NS(
      cruise_speed_metric=metric,
      buttons_stock_values=stock or stock_buttons(),
      out=NS(cruiseState=NS(enabled=cruise_enabled, speed=pcm_speed_ms), gasPressed=gas, brakePressed=brake),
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

  def test_second_frame_requires_a_current_request_in_the_same_direction(self):
    for first, target, current in ((65, 0, 60), (65, 60, 60), (65, 55, 60), (55, 65, 60), (65, 65, 0), (65, 65, 66)):
      with self.subTest(first=first, target=target, current=current):
        stepper = self._make_stepper()
        cc, cs = self._cc(first * CV.MPH_TO_MS), self._cs(60 * CV.MPH_TO_MS)
        self.assertEqual(len(stepper.update(cc, cs, self.packer, CAN, 0)), 2)
        cc, cs = self._cc(target * CV.MPH_TO_MS), self._cs(current * CV.MPH_TO_MS)
        self.assertEqual(stepper.update(cc, cs, self.packer, CAN, 1), [])
        # A canceled burst can only restart on the normal schedule.
        cc, cs = self._cc(55 * CV.MPH_TO_MS), self._cs(60 * CV.MPH_TO_MS)
        self.assertEqual(stepper.update(cc, cs, self.packer, CAN, 2), [])
        msgs = stepper.update(cc, cs, self.packer, CAN, ICBM_STEP)
        self.assertEqual([decode(m)["CcAslButtnSetDecPress"] for m in msgs], [1, 1])

  def test_platform_min_set_speed_floor(self):
    # Continental VLE platforms clamp minimum set speed at 20 mph / 33 km/h; F-150 at 15 mph / 25 km/h
    explorer = self._make_stepper(CAR.FORD_EXPLORER_MK6)
    self.assertEqual(explorer.update(self._cc(15 * CV.MPH_TO_MS), self._cs(20 * CV.MPH_TO_MS), self.packer, CAN, 0), [])
    self.assertEqual(explorer.update(self._cc(28 * CV.KPH_TO_MS), self._cs(33 * CV.KPH_TO_MS, metric=True), self.packer, CAN, ICBM_STEP), [])
    f150 = self._make_stepper(CAR.FORD_F_150_MK14)
    msgs = f150.update(self._cc(15 * CV.MPH_TO_MS), self._cs(20 * CV.MPH_TO_MS), self.packer, CAN, 0)
    self.assertEqual(decode(msgs[0])["CcAslButtnSetDecPress"], 1)

  def test_driver_button_or_pedal_cancels_active_burst_and_holds_off(self):
    stepper = self._make_stepper(CAR.FORD_EXPLORER_MK6)
    cc = self._cc(65 * CV.MPH_TO_MS)
    # Start burst on frame 0; driver presses button on frame 1 -> cancels 2nd burst frame & holds off 40 frames
    self.assertTrue(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS), self.packer, CAN, 0))
    self.assertEqual(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS, stock=stock_buttons(CcAslButtnSetIncPress=1)), self.packer, CAN, 1), [])
    self.assertEqual(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS), self.packer, CAN, ICBM_STEP), [])
    self.assertTrue(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS), self.packer, CAN, 2 * ICBM_STEP))
    # Gas/brake pedal or override also blocks SetSpeedStepExt
    self.assertEqual(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS, gas=True), self.packer, CAN, 3 * ICBM_STEP), [])
    self.assertEqual(stepper.update(cc, self._cs(60 * CV.MPH_TO_MS, brake=True), self.packer, CAN, 3 * ICBM_STEP), [])
    self.assertEqual(stepper.update(self._cc(65 * CV.MPH_TO_MS, override=True), self._cs(60 * CV.MPH_TO_MS), self.packer, CAN, 3 * ICBM_STEP), [])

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
