"""BluePilot (bp-full): Ford ICBM (sunnypilot/car/ford/bluepilot/icbm.py)."""
import inspect
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANDefine, CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR
from opendbc.car.ford import fordcan
from opendbc.sunnypilot.car.ford.bluepilot.icbm import (
  DRIVER_BUTTON_SIGNALS, DRIVER_HOLD_OFF, ICBM_STEP, SET_SPEED_STEP_CARS, IcbmExt, drop_held_set_buttons,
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


# the 16-byte platforms: the two with FW fingerprints, and those chosen in the vehicle list only
TRON_PLATFORMS = {CAR.FORD_F_150_MK14_5, CAR.FORD_EXPLORER_MK6_5, CAR.FORD_BRONCO_SPORT_MK1_5, CAR.FORD_EXPEDITION_MK5_5,
                  CAR.FORD_F_SUPER_DUTY_MK5, CAR.FORD_MAVERICK_MK1_5, CAR.FORD_MUSTANG_MK7, CAR.FORD_MUSTANG_MACH_E_MK1_5,
                  CAR.FORD_TRANSIT_MK4_5}


class TestIcbmExt(unittest.TestCase):
  def setUp(self):
    self.icbm = IcbmExt(structs.CarParams())
    self.packer = CANPacker(DBC)

  def sends(self, button, frame, stock=None, **changed):
    CC, CS = engaged(stock, **changed)
    return self.icbm.update(CC, cc_sp(button), CS, self.packer, CAN, frame)

  def test_increase_presses_set_plus_on_both_buses(self):
    msgs = self.sends(SendButtonState.increase, 6)
    self.assertEqual(sorted(bus for _, _, bus in msgs), [CAN.main, CAN.camera])
    for m in msgs:
      self.assertEqual((decode(m)["CcAslButtnSetIncPress"], decode(m)["CcAslButtnSetDecPress"]), (1, 0))

  def test_decrease_presses_set_minus(self):
    for m in self.sends(SendButtonState.decrease, 6):
      self.assertEqual((decode(m)["CcAslButtnSetIncPress"], decode(m)["CcAslButtnSetDecPress"]), (0, 1))

  def test_no_request_sends_nothing(self):
    self.assertEqual(self.sends(SendButtonState.none, 100), [])

  def test_two_frame_burst_and_230ms_coprime_step(self):
    sent = [f for f in range(50) if self.sends(SendButtonState.increase, f)]
    self.assertEqual(sent, [0, 1, ICBM_STEP, ICBM_STEP + 1, 2 * ICBM_STEP, 2 * ICBM_STEP + 1])

  def test_stock_second_frame_follows_the_host_state_between_pulses(self):
    state = structs.IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState
    for current, buses in ((state.increasing, 2), (state.holding, 0), (state.decreasing, 0), (state.inactive, 0)):
      with self.subTest(current=current):
        self.icbm = IcbmExt(structs.CarParams())
        self.assertEqual(len(self.sends(SendButtonState.increase, 0)), 2)
        cc, cs = engaged()
        sp = structs.CarControlSP()
        sp.intelligentCruiseButtonManagement.state = current
        self.assertEqual(len(self.icbm.update(cc, sp, cs, self.packer, CAN, 1)), buses)

  def test_stock_values_pass_through_unchanged(self):
    stock = stock_buttons(TurnLghtSwtch_D_Stat=1, CcAslButtnSetDecPress=0)
    before = dict(stock)
    msgs = self.sends(SendButtonState.increase, 6, stock)
    self.assertEqual(decode(msgs[0])["TurnLghtSwtch_D_Stat"], 1)
    self.assertEqual(stock, before)  # the car state's dict is not written to

  def test_sent_only_while_engaged_on_both_sides_with_nothing_else_going_on(self):
    for changed in ({"enabled": False}, {"pcm": False}, {"cancel": True}, {"resume": True}, {"override": True}, {"gas": True}, {"brake": True}):
      with self.subTest(changed=changed):
        self.assertEqual(self.sends(SendButtonState.increase, 6, **changed), [])
    self.assertEqual(len(self.sends(SendButtonState.increase, 6)), 2)

  def test_nothing_is_sent_while_the_driver_presses_a_cruise_button(self):
    # the request is a frame or more old: a button the driver has down now means it is stale
    for signal in DRIVER_BUTTON_SIGNALS:
      for button in (SendButtonState.increase, SendButtonState.decrease):
        with self.subTest(signal=signal, button=button):
          self.assertEqual(self.sends(button, 6, stock_buttons(**{signal: 1})), [])
    for other in ({"TurnLghtSwtch_D_Stat": 1}, {"TjaButtnOnOffPress": 1}, {"CcAslButtnDeny_B_Actl": 1}):  # not a cruise press
      self.icbm = IcbmExt(structs.CarParams())
      self.assertEqual(len(self.sends(SendButtonState.increase, 6, stock_buttons(**other))), 2)

  def test_driver_press_cancels_the_second_frame_and_delays_the_next_press(self):
    self.assertTrue(self.sends(SendButtonState.increase, 0))
    self.assertFalse(self.sends(SendButtonState.increase, 1, stock_buttons(CcAslButtnSetDecPress=1)))
    self.assertFalse(self.sends(SendButtonState.increase, DRIVER_HOLD_OFF + 1))
    self.assertTrue(self.sends(SendButtonState.increase, DRIVER_HOLD_OFF + 2))

  def test_the_drivers_buttons_are_every_button_on_the_message_but_the_lane_ones(self):
    # by what the DBC says a 1 means, not by the signal's name
    pressed = {signal for signal, values in CANDefine(DBC).dv["Steering_Data_FD1"].items() if "PRESSED" in str(values.get(1)).upper()}
    lane_buttons = {"TjaButtnOnOffPress", "LaSwtchPos_D_Stat"}  # lane centering and lane keeping: not cruise inputs
    self.assertEqual(set(DRIVER_BUTTON_SIGNALS), pressed - lane_buttons)
    self.assertTrue(lane_buttons <= pressed)
    self.assertEqual(len(DRIVER_BUTTON_SIGNALS), len(set(DRIVER_BUTTON_SIGNALS)))
    self.assertTrue(set(DRIVER_BUTTON_SIGNALS) <= set(stock_buttons()))  # each one is in the frame the car state copies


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

  def setUp(self):
    car = CAR.FORD_F_150_MK14
    CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), [], False, False, False)
    self.CI = CarInterface(CP, CP_SP)
    self.packer = CANPacker(DBC)
    self.nanos = 0

  def button_frames(self, pcm_engaged, button=SendButtonState.none, held=(), gas=False, brake=False, **cc):
    """Steering_Data_FD1 as openpilot sends it over 12 controller frames, decoded."""
    can = [self.packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": 5 if pcm_engaged else 0, "BpedDrvAppl_D_Actl": 2 if brake else 0}),
           self.packer.make_can_msg("EngVehicleSpThrottle", 0, {"ApedPos_Pc_ActlArb": 20 if gas else 0}),
           self.packer.make_can_msg("Steering_Data_FD1", 0, dict.fromkeys(held, 1))]
    CC_SP = structs.CarControlSP()
    CC_SP.intelligentCruiseButtonManagement.sendButton = button
    CC = structs.CarControl(**cc).as_reader()
    out = []
    self.nanos += 10_000_000
    self.CI.update([(self.nanos, can)])  # the parser shows a message from its second sample on
    for _ in range(12):
      self.nanos += 10_000_000
      CS = self.CI.update([(self.nanos, can)])[0]
      self.assertEqual((CS.cruiseState.enabled, CS.gasPressed, CS.brakePressed), (pcm_engaged, gas, brake))
      _, sends = self.CI.apply(CC, CC_SP, self.nanos)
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

  def test_a_press_is_sent_on_both_buses(self):
    frames = self.button_frames(True, SendButtonState.decrease, enabled=True)
    self.assertEqual(sorted((f["bus"], f["CcAslButtnSetIncPress"], f["CcAslButtnSetDecPress"]) for f in frames),
                     [(0, 0, 1), (0, 0, 1), (2, 0, 1), (2, 0, 1)])

  def test_no_press_while_the_driver_presses_a_cruise_button(self):
    for held in DRIVER_BUTTON_SIGNALS:
      for button in (SendButtonState.increase, SendButtonState.decrease):
        with self.subTest(held=held, button=button):
          self.assertEqual(self.button_frames(True, button, held=(held,), enabled=True), [])

  def test_no_press_with_a_pedal_down_before_the_host_has_seen_it(self):
    # CarControl is a cycle older than the car state: still enabled with no override while the pedal is already down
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


class TestSetSpeedStepping(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC)
    self.stepper = IcbmExt(structs.CarParams(openpilotLongitudinalControl=True, carFingerprint=CAR.FORD_F_150_MK14))

  def sends(self, frame, target, current=60, metric=False, **changed):
    unit = CV.KPH_TO_MS if metric else CV.MPH_TO_MS
    cc, cs = engaged(**changed)
    cc.hudControl = NS(setSpeed=target * unit)
    cs.cruise_speed_metric = metric
    cs.out.cruiseState.speed = current * unit
    return self.stepper.update(cc, cc_sp(SendButtonState.none), cs, self.packer, CAN, frame)

  def test_both_frames_follow_the_current_target_and_display(self):
    for first, target, current in ((65, 0, 60), (65, 60, 60), (65, 55, 60), (55, 65, 60), (65, 65, 0), (65, 65, 66)):
      with self.subTest(first=first, target=target, current=current):
        self.stepper = IcbmExt(structs.CarParams(openpilotLongitudinalControl=True, carFingerprint=CAR.FORD_F_150_MK14))
        self.assertEqual(len(self.sends(0, first)), 2)
        self.assertFalse(self.sends(1, target, current))
        self.assertFalse(self.sends(2, 55))
        for frame in (ICBM_STEP, ICBM_STEP + 1):
          self.assertEqual([decode(m)["CcAslButtnSetDecPress"] for m in self.sends(frame, 55)], [1, 1])

  def test_display_minimum(self):
    self.assertEqual(decode(self.sends(0, 15, 20)[0])["CcAslButtnSetDecPress"], 1)
    self.assertFalse(self.sends(1, 15, 20, gas=True))
    self.stepper = IcbmExt(structs.CarParams(openpilotLongitudinalControl=True, carFingerprint=CAR.FORD_EXPLORER_MK6))
    self.assertFalse(self.sends(0, 15, 20))
    self.assertFalse(self.sends(ICBM_STEP, 28, 33, metric=True))

  def test_unsupported_car_does_not_step(self):
    self.stepper = IcbmExt(structs.CarParams(openpilotLongitudinalControl=True, carFingerprint=CAR.FORD_FOCUS_MK4))
    self.assertFalse(self.sends(0, 65))


class TestFordIcbmAvailable(unittest.TestCase):
  def test_every_ford_is_icbm_available(self):
    # every Ford but the 16-byte platforms (FordFlags.TRON), where the set-speed presses have not been tried
    for car in CAR:
      with self.subTest(car=car):
        CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
        CP_SP = CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), [], False, False, False)
        self.assertEqual(CP_SP.intelligentCruiseButtonManagementAvailable, car not in TRON_PLATFORMS)
        self.assertTrue(CP_SP.pcmCruiseSpeed)
        CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], True, False, False)
        CP_SP = CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), [], True, False, False)
        self.assertEqual(CP_SP.pcmCruiseSpeed, car not in SET_SPEED_STEP_CARS)

  def test_one_get_params_sp(self):
    # a clean upstream merge that adds its own Ford _get_params_sp would silently replace one of the two
    import opendbc.car.ford.interface as ford_interface
    self.assertEqual(inspect.getsource(ford_interface).count("def _get_params_sp("), 1)


if __name__ == '__main__':
  unittest.main()
