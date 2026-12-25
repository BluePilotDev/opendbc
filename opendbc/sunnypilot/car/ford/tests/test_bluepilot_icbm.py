"""BluePilot (bp-full): Ford ICBM (sunnypilot/car/ford/bluepilot/icbm.py)."""
import inspect
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANDefine, CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, CarControllerParams, FordFlags
from opendbc.car.ford import fordcan
from opendbc.sunnypilot.car.ford.bluepilot.icbm import DRIVER_BUTTON_SIGNALS, IcbmExt, drop_held_set_buttons, press_allowed
from opendbc.sunnypilot.car.ford.bluepilot.mads_main_off import MadsMainOffExt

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
    self.icbm = IcbmExt()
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

  def test_rate_is_bp7s(self):
    # BP7: sent once (frame - last press) * DT_CTRL > 0.05, so every 6th frame (about 17 Hz)
    sent = [f for f in range(31) if self.sends(SendButtonState.increase, f)]
    self.assertEqual(sent, [6, 12, 18, 24, 30])

  def test_stock_values_pass_through_unchanged(self):
    stock = stock_buttons(TurnLghtSwtch_D_Stat=1, CcAslButtnSetDecPress=0)
    before = dict(stock)
    msgs = self.sends(SendButtonState.increase, 6, stock)
    self.assertEqual(decode(msgs[0])["TurnLghtSwtch_D_Stat"], 1)
    self.assertEqual(stock, before)  # the car state's dict is not written to

  def test_sent_only_while_engaged_on_both_sides_with_nothing_else_going_on(self):
    self.assertTrue(press_allowed(*engaged()))
    for changed in ({"enabled": False}, {"pcm": False}, {"cancel": True}, {"resume": True}, {"override": True}, {"gas": True}, {"brake": True}):
      with self.subTest(changed=changed):
        self.assertFalse(press_allowed(*engaged(**changed)))
        self.assertEqual(self.sends(SendButtonState.increase, 6, **changed), [])
    self.assertEqual(len(self.sends(SendButtonState.increase, 6)), 2)

  def test_nothing_is_sent_while_the_driver_presses_a_cruise_button(self):
    # the request is a frame or more old: a button the driver has down now means it is stale
    for signal in DRIVER_BUTTON_SIGNALS:
      for button in (SendButtonState.increase, SendButtonState.decrease):
        with self.subTest(signal=signal, button=button):
          self.assertEqual(self.sends(button, 6, stock_buttons(**{signal: 1})), [])
    for other in ({"TurnLghtSwtch_D_Stat": 1}, {"TjaButtnOnOffPress": 1}, {"CcAslButtnDeny_B_Actl": 1}):  # not a cruise press
      self.icbm = IcbmExt()
      self.assertEqual(len(self.sends(SendButtonState.increase, 6, stock_buttons(**other))), 2)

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

  def test_the_tron_off_press_carries_no_held_set_button_and_everything_else(self):
    # the Off press that ends MADS on a TRON Ford (mads_main_off.py) copies the driver's buttons too, and clears the
    # two Set signals in the frame it builds
    for held in ({}, {"CcAslButtnSetIncPress": 1}, {"CcAslButtnSetDecPress": 1}, {"CcAslButtnSetIncPress": 1, "CcAslButtnSetDecPress": 1}):
      with self.subTest(held=held):
        ext = MadsMainOffExt(NS(flags=FordFlags.TRON))
        CC, CC_SP = NS(enabled=False), NS(mads=NS(enabled=True))
        CS = NS(buttons_stock_values=stock_buttons(TurnLghtSwtch_D_Stat=1, **held))
        self.assertEqual(ext.update_controller(CC, CC_SP, CS, self.packer, CAN, 0), [])  # MADS only, not armed yet
        for main, cc_stat in ((1, 3), (0, 4)):  # main pressed in standby, let go, and the truck engaged its ACC
          ext.update_carstate(structs.CarState(), NS(vl={"Steering_Data_FD1": {"CcButtnOnOffPress": main}, "EngBrakeData": {"CcStat_D_Actl": cc_stat}}))
        sent = ext.update_controller(CC, CC_SP, CS, self.packer, CAN, 0)
        self.assertEqual(sorted(m[2] for m in sent), [CAN.main, CAN.camera])
        for m in sent:
          out = decode(m)
          self.assertEqual((out["CcButtnOffPress"], out["CcAslButtnSetIncPress"], out["CcAslButtnSetDecPress"], out["TurnLghtSwtch_D_Stat"]), (1, 0, 0, 1))
          self.assertEqual(drop_held_set_buttons([m]), [m])  # nothing left for the controller's filter to clear

  def test_other_messages_are_untouched(self):
    other = [CanData(0x186, b"\xff" * 8, 0), CanData(0x3CA, b"\xff" * 8, 0)]
    self.assertEqual(drop_held_set_buttons(other), other)


class TestCarControllerButtons(unittest.TestCase):
  """The real car controller, fed CAN: when ICBM's presses go out and what openpilot's own button frames carry."""

  def setUp(self):
    self.start(CAR.FORD_F_150_MK14)

  def start(self, car):
    CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), [], False, False, False)
    self.CI = CarInterface(CP, CP_SP)
    self.packer = CANPacker(DBC)
    self.nanos = 0

  def button_frames(self, pcm_engaged, button=SendButtonState.none, held=(), gas=False, brake=False, frames=12, cc_stat=None,
                    pcm_shown=None, tja_stat=0, mads=False, **cc):
    """Steering_Data_FD1 as openpilot sends it over `frames` controller frames, decoded.

    cc_stat: the truck's cruise status when it is not just engaged (5) or off (0); pcm_shown: what the car state shows
    of it when that differs (the TRON main-off hides an engage); tja_stat: the camera's Tja_D_Stat."""
    cc_stat = (5 if pcm_engaged else 0) if cc_stat is None else cc_stat
    can = [self.packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": cc_stat, "BpedDrvAppl_D_Actl": 2 if brake else 0}),
           self.packer.make_can_msg("EngVehicleSpThrottle", 0, {"ApedPos_Pc_ActlArb": 20 if gas else 0}),
           self.packer.make_can_msg("Steering_Data_FD1", 0, dict.fromkeys(held, 1)),
           self.packer.make_can_msg("ACCDATA_3", 2, {"Tja_D_Stat": tja_stat})]
    CC_SP = structs.CarControlSP()
    CC_SP.intelligentCruiseButtonManagement.sendButton = button
    CC_SP.mads.enabled = mads
    CC = structs.CarControl(**cc).as_reader()
    out = []
    self.nanos += 10_000_000
    self.CI.update([(self.nanos, can)])  # the parser shows a message from its second sample on
    for _ in range(frames):
      self.nanos += 10_000_000
      CS = self.CI.update([(self.nanos, can)])[0]
      self.assertEqual((CS.cruiseState.enabled, CS.gasPressed, CS.brakePressed), (pcm_engaged if pcm_shown is None else pcm_shown, gas, brake))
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
    self.assertEqual(sorted((f["bus"], f["CcAslButtnSetIncPress"], f["CcAslButtnSetDecPress"]) for f in frames), [(0, 0, 1), (2, 0, 1)])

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

  def test_the_tja_press_does_not_replay_a_set_button_the_driver_holds(self):
    # the press that turns the camera's own lane centering off (Tja_D_Stat not 0), sent on the camera bus only
    for held in ("CcAslButtnSetIncPress", "CcAslButtnSetDecPress"):
      for cc in ({"enabled": True}, {"latActive": True}):  # engaged, and steering only (no controls allowed at the panda)
        with self.subTest(held=held, cc=cc):
          self.start(CAR.FORD_F_150_MK14)
          self.assertEqual(self.button_frames(True, held=(held,), tja_stat=0, **cc), [])  # lane centering off: no press
          frames = self.button_frames(True, held=(held,), tja_stat=2, frames=CarControllerParams.TJA_PRESS_STEP, **cc)
          self.assertEqual(len(frames), CarControllerParams.TJA_PRESS_FRAMES)
          for f in frames:
            self.assertEqual((f["bus"], f["TjaButtnOnOffPress"], f["CcAslButtnSetIncPress"], f["CcAslButtnSetDecPress"]), (CAN.camera, 1, 0, 0))

  def test_the_tron_main_off_press_does_not_replay_a_set_button_the_driver_holds(self):
    # MADS on, openpilot not engaged: main pressed in standby, let go, and the truck engaged its ACC. The Off press
    # that follows (mads_main_off.py) goes out with controls not allowed, where the panda rejects a frame with Set+/Set-
    for held in ((), ("CcAslButtnSetIncPress",), ("CcAslButtnSetDecPress",), ("CcAslButtnSetIncPress", "CcAslButtnSetDecPress")):
      with self.subTest(held=held):
        self.start(CAR.FORD_F_150_MK14_5)
        idle = {"enabled": False, "mads": True}
        self.assertEqual(self.button_frames(False, cc_stat=3, **idle), [])                             # standby
        self.assertEqual(self.button_frames(False, cc_stat=3, held=("CcButtnOnOffPress",), **idle), [])  # main pressed
        frames = self.button_frames(True, pcm_shown=False, held=held, **idle)                          # let go; the truck engaged, hidden
        self.assertEqual(sorted({f["bus"] for f in frames}), [CAN.main, CAN.camera])
        for f in frames:
          self.assertEqual((f["CcButtnOffPress"], f["CcAslButtnSetIncPress"], f["CcAslButtnSetDecPress"]), (1, 0, 0))


class TestFordIcbmAvailable(unittest.TestCase):
  def test_every_ford_is_icbm_available(self):
    # every Ford but the 16-byte platforms (FordFlags.TRON), where the set-speed presses have not been tried
    for car in CAR:
      with self.subTest(car=car):
        CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
        CP_SP = CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), [], False, False, False)
        self.assertEqual(CP_SP.intelligentCruiseButtonManagementAvailable, car not in TRON_PLATFORMS)

  def test_one_get_params_sp(self):
    # a clean upstream merge that adds its own Ford _get_params_sp would silently replace one of the two
    import opendbc.car.ford.interface as ford_interface
    self.assertEqual(inspect.getsource(ford_interface).count("def _get_params_sp("), 1)


if __name__ == '__main__':
  unittest.main()
