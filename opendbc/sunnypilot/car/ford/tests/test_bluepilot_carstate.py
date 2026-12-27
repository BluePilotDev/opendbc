"""BluePilot (bp-full): Ford car state extras (sunnypilot/car/ford/bluepilot/carstate_ext.py)."""
import random
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC
from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import (CarStateExt, FORD_FLAG_BP_HEV_BATTERY_DATA,
                                                                FORD_FLAG_BP_HEV_CLUSTER_DATA)

ButtonType = structs.CarState.ButtonEvent.Type


def _cs(cruise_enabled: bool) -> structs.CarState:
  ret = structs.CarState()
  ret.cruiseState.enabled = cruise_enabled
  return ret


def _cp(dec_press=0, inc_press=0, cncl_res_press=0, on_off_press=0):
  return NS(vl={"Steering_Data_FD1": {"CcAslButtnSetDecPress": dec_press, "CcAslButtnSetIncPress": inc_press,
                                       "CcAslButtnCnclResPress": cncl_res_press, "CcButtnOnOffPress": on_off_press}})


class TestComboButtonEvents(unittest.TestCase):
  """BluePilotDev/bluepilot#193: holding a combo cruise button produced a press/release storm."""
  def setUp(self):
    self.ext = CarStateExt(structs.CarParams())

  def _update(self, ret, **presses):
    self.ext.update_buttons(ret, _cp(**presses))
    return [(e.type, e.pressed) for e in self.ext.button_events]

  def test_sustained_hold_emits_exactly_one_press_and_one_release(self):
    ret = _cs(cruise_enabled=False)
    self.assertEqual(self._update(ret, dec_press=1), [(ButtonType.setCruise, True)])
    for _ in range(50):
      self.assertEqual(self._update(ret, dec_press=1), [], "spurious event while held (#193)")
    ret = _cs(cruise_enabled=True)  # cruise engages partway through the hold
    for _ in range(20):
      self.assertEqual(self._update(ret, dec_press=1), [], "spurious event after cruise engaged mid-hold (#193)")
    self.assertEqual(self._update(ret, dec_press=0), [(ButtonType.setCruise, False)])

  def test_inc_and_dec_do_not_cross_contaminate_setcruise(self):
    ret = _cs(cruise_enabled=False)
    self.assertEqual(self._update(ret, dec_press=1), [(ButtonType.setCruise, True)])
    for _ in range(10):
      self.assertEqual(self._update(ret, dec_press=1), [])

  def test_tap_while_engaged_emits_decel_not_setcruise(self):
    ret = _cs(cruise_enabled=True)
    self.assertEqual(self._update(ret, dec_press=1), [(ButtonType.decelCruise, True)])
    self.assertEqual(self._update(ret, dec_press=0), [(ButtonType.decelCruise, False)])

  def test_cancel_resume_combo_unaffected(self):
    ret = _cs(cruise_enabled=True)
    self.assertEqual(self._update(ret, cncl_res_press=1), [(ButtonType.cancel, True)])
    for _ in range(10):
      self.assertEqual(self._update(ret, cncl_res_press=1), [])
    self.assertEqual(self._update(ret, cncl_res_press=0), [(ButtonType.cancel, False)])

  def test_main_cruise_turning_cruise_on_sets_speed(self):
    self.assertEqual(self._update(_cs(False), on_off_press=1), [(ButtonType.mainCruise, True)])
    self.assertEqual(self._update(_cs(True), on_off_press=0),  # cruise comes on the next frame
                     [(ButtonType.mainCruise, False), (ButtonType.setCruise, True), (ButtonType.setCruise, False)])


def _car_params(car, extra_addrs=()) -> structs.CarParams:
  """CarParams as the interface decides them; extra_addrs: main-bus fingerprint addresses
  (0x5A Gear_Shift_by_Wire_FD1 makes an automatic, its absence a manual)."""
  fingerprint = gen_empty_fingerprint()
  fingerprint[0].update({a: 8 for a in extra_addrs})
  return CarInterface.get_params(car, fingerprint, [], False, False, False)


def _car_state(car, extra_addrs=()):
  CP = _car_params(car, extra_addrs)
  return CP, CarState(CP, structs.CarParamsSP())


class TestCarStateExt(unittest.TestCase):
  def test_hev_flags_from_fingerprint(self):
    CP, _ = _car_state(CAR.FORD_ESCAPE_MK4, (0x365, 0x07A, 0x24B, 0x24C))
    self.assertTrue(CP.flags & FORD_FLAG_BP_HEV_CLUSTER_DATA and CP.flags & FORD_FLAG_BP_HEV_BATTERY_DATA)
    CP, _ = _car_state(CAR.FORD_ESCAPE_MK4, (0x07A, 0x24B))  # one battery message missing
    self.assertFalse(CP.flags & (FORD_FLAG_BP_HEV_CLUSTER_DATA | FORD_FLAG_BP_HEV_BATTERY_DATA))

  def test_values_from_can(self):
    for car in (CAR.FORD_F_150_MK14, CAR.FORD_ESCAPE_MK4, CAR.FORD_MUSTANG_MACH_E_MK1):
      with self.subTest(car=car):
        CP, CS = _car_state(car, (0x365, 0x07A, 0x24B, 0x24C))
        parsers = CS.get_can_parsers(CP, structs.CarParamsSP())
        packer = CANPacker(DBC[car][Bus.pt])
        pt, cam = parsers[Bus.pt].bus, parsers[Bus.cam].bus
        msgs = [
          packer.make_can_msg("Traffic_RecognitnData", cam, {"TsrVLim1MsgTxt_D_Rq": 55, "TsrVlUnitMsgTxt_D_Rq": 2}),
          packer.make_can_msg("Cluster_HEV_Data2", pt, {"PwrFlowTxt_D_Dsply": 5, "EngOnMsg1_D_Dsply": 1, "EffWhlLvl2_Pc_Dsply": 40}),
          packer.make_can_msg("Battery_Traction_1_FD1", pt, {"BattTrac_U_Actl": 350, "BattTrac_I_Actl": -20}),
          packer.make_can_msg("Battery_Traction_3_FD1", pt, {"BattTracClnt_Te_Actl": 24.0}),
          packer.make_can_msg("Battery_Traction_4_FD1", pt, {"BattTracSoc2_Pc_Actl": 61, "BattTrac_Te_Actl": 31.5}),
          packer.make_can_msg("MtrTracData_1_FD1", pt, {"MtrTrac2_I_Actl": 30}),
          packer.make_can_msg("BCM_Lamp_Stat_FD1", pt, {"StopLghtOn_B_Stat": 1}),
        ]
        for p in parsers.values():
          p.update([(0, msgs)])
        _, ret_sp = CS.update(parsers)
        self.assertAlmostEqual(ret_sp.speedLimit, 55 * CV.MPH_TO_MS, places=3)
        bp = CS.bp.car_state_bp
        self.assertEqual((bp["hybridDrive"]["powerFlowMode"], bp["hybridDrive"]["engineOnReason"]), ("Electric Drive", "Acceleration"))
        self.assertEqual((bp["hybridBattery"]["voltActual"], bp["hybridBattery"]["socActual"]), (350, 61))
        self.assertEqual(bp["hybridBattery"]["ampsActual"], -30 if car == CAR.FORD_MUSTANG_MACH_E_MK1 else -20)
        self.assertTrue(bp["brakeLightStatus"]["brakeLightsOn"])
        self.assertEqual((bp["hybridBattery"]["thermalDataAvailable"], bp["hybridBattery"]["packTempC"], bp["hybridBattery"]["coolantTempC"]),
                         (True, 31.5, 24.0))

  def test_pack_sensor_fault_and_unknown_codes_read_as_unavailable(self):
    for raw in (1022, 1023):  # BattTrac_Te_Actl "Unknown" and "Fault"
      with self.subTest(raw=raw):
        CP, CS = _car_state(CAR.FORD_ESCAPE_MK4, (0x365, 0x07A, 0x24B, 0x24C))
        parsers = CS.get_can_parsers(CP, structs.CarParamsSP())
        packer = CANPacker(DBC[CAR.FORD_ESCAPE_MK4][Bus.pt])
        pt = parsers[Bus.pt].bus
        msgs = [packer.make_can_msg("Battery_Traction_4_FD1", pt, {"BattTrac_Te_Actl": raw * 0.5 - 50})]
        for p in parsers.values():
          p.update([(0, msgs)])
        CS.update(parsers)
        self.assertFalse(CS.bp.car_state_bp["hybridBattery"]["thermalDataAvailable"])

  def test_optional_messages_never_required(self):
    # a car without the hybrid, lamp or sign recognition messages keeps CAN validity, CAN and CAN FD alike
    for car in (CAR.FORD_ESCAPE_MK4, CAR.FORD_F_150_MK14):
      with self.subTest(car=car):
        CP, CS = _car_state(car, (0x365, 0x07A, 0x24B, 0x24C))
        pt, cam = CS.get_can_parsers(CP, structs.CarParamsSP()).values()
        for p in (pt, cam):
          required = {s.name for s in p.message_states.values() if not s.ignore_alive}
          self.assertFalse(required & {"Cluster_HEV_Data2", "Battery_Traction_1_FD1", "BCM_Lamp_Stat_FD1", "Traffic_RecognitnData",
                                       "ParkAid_Aud_Warn_Stat", "ParkAid_Aud_Warn_Stat2"})

  def test_canfd_reads_required_at_bp7_frequencies(self):
    # registered up front as BP7 does: required, with BP7's timeouts from the first frame
    CP, CS = _car_state(CAR.FORD_F_150_MK14, (0x5A,))  # an automatic
    pt, cam = CS.get_can_parsers(CP, structs.CarParamsSP()).values()
    # PowertrainData_10: no longer read for the gear, still required as in BP7
    for p, expected in ((pt, {"Gear_Shift_by_Wire_FD1": 10, "PowertrainData_10": 10}),
                        (cam, {"IPMA_Data2": 1})):
      states = {s.name: s for s in p.message_states.values()}
      for name, freq in expected.items():
        with self.subTest(name=name):
          self.assertEqual((states[name].frequency, states[name].ignore_alive), (freq, False))

  def test_ipma_data_required_at_1hz_on_every_ford(self):
    # BluePilotDev/bluepilot#287: registered up front so the parser never learns its rate from a burst
    for car in (CAR.FORD_ESCAPE_MK4, CAR.FORD_F_150_MK14):  # CAN and CAN FD
      with self.subTest(car=car):
        CP, CS = _car_state(car)
        _, cam = CS.get_can_parsers(CP, structs.CarParamsSP()).values()
        states = {s.name: (s.frequency, s.ignore_alive) for s in cam.message_states.values()}
        self.assertEqual(states.get("IPMA_Data"), (1, False))

  def test_canfd_manual_gets_no_gear_messages(self):
    # the gear registration is for automatics only: a manual reads neither message
    CP, CS = _car_state(CAR.FORD_F_150_MK14)  # no shift-by-wire ECU, no 0x5A: a manual
    self.assertEqual(CP.transmissionType, structs.CarParams.TransmissionType.manual)
    pt, _ = CS.get_can_parsers(CP, structs.CarParamsSP()).values()
    registered = {s.name for s in pt.message_states.values()}
    self.assertFalse(registered & {"Gear_Shift_by_Wire_FD1", "PowertrainData_10"})


class SignCamera:
  """Test helper: sign frames through the real packer and parser into the car state's settled limit."""
  def __init__(self):
    car = CAR.FORD_EXPEDITION_MK4
    self.ext = CarStateExt(structs.CarParams())
    self.packer = CANPacker(DBC[car][Bus.pt])
    self.cp_cam = CANParser(DBC[car][Bus.pt], [("Traffic_RecognitnData", float('nan'))], 2)
    self.t = 0

  MPH = 2

  def update(self, frames, gap_s=1.0) -> int:
    """These (value, status) or (value, status, unit) frames, this far apart, all in ONE update of the parser and
    the car state. The unit is mph unless given. Returns the limit in mph after it."""
    packets = []
    for value, status, *unit in frames:
      self.t += int(gap_s * 1e9)
      packets.append((self.t, [self.packer.make_can_msg("Traffic_RecognitnData", 2, {
        "TsrVLim1MsgTxt_D_Rq": value, "TsrVlUnitMsgTxt_D_Rq": unit[0] if unit else self.MPH, "TsrVl1StatMsgTxt_D_Rq": status})]))
    self.cp_cam.update(packets)
    return round(self.ext.settled_speed_limit(self.cp_cam) * CV.MS_TO_MPH)


class TestSettledSpeedLimit(unittest.TestCase):
  """The camera marks a newly read limit "changed" for 5.0 s before it marks it reliable. A value it replaces within
  those seconds must not become the limit: a 5 mph sign read at 47 mph, replaced 2.5 s later, had the truck slowing."""
  NO_STATUS, CHANGED, RELIABLE, OUTDATED = 0, 1, 2, 3
  NO_LIMIT = 255
  NO_UNITS = (0, 3)                                # TsrVlUnitMsgTxt_D_Rq: Null and NoDataExists

  def setUp(self):
    self.camera = SignCamera()
    self.ext, self.cp_cam = self.camera.ext, self.camera.cp_cam

  def _camera(self, mph, status, frames=1, gap_s=1.0):
    """The camera sends this value and status in this many frames, one a second as it does, each in its own update.
    Returns the limit in mph read after each frame."""
    return [self.camera.update([(mph, status)], gap_s) for _ in range(frames)]

  def test_no_frame_yet_is_no_limit(self):
    self.assertEqual(self.ext.settled_speed_limit(self.cp_cam), 0)

  def test_a_new_limit_waits_until_the_camera_marks_it_reliable(self):
    self.assertEqual(set(self._camera(45, self.RELIABLE, 10)), {45})
    self.assertEqual(set(self._camera(25, self.CHANGED, 5)), {45})
    self.assertEqual(set(self._camera(25, self.RELIABLE, 10)), {25})

  def test_a_value_replaced_before_it_is_reliable_is_never_the_limit(self):
    self._camera(45, self.RELIABLE, 10)
    seen = self._camera(5, self.CHANGED, 2) + self._camera(5, self.CHANGED, gap_s=0.5) + self._camera(45, self.CHANGED, 5)
    self.assertEqual(set(seen + self._camera(45, self.RELIABLE, 10)), {45})

  def test_a_value_the_camera_marks_outdated_before_reliable_is_never_the_limit(self):
    self._camera(45, self.RELIABLE, 10)
    seen = self._camera(5, self.CHANGED, 2) + self._camera(5, self.OUTDATED, 10)
    self.assertEqual(set(seen), {45})
    self.assertEqual(set(self._camera(self.NO_LIMIT, self.OUTDATED, 2)), {0})

  def test_a_value_marked_changed_and_outdated_in_turn_is_never_the_limit(self):
    for other in (self.OUTDATED, self.NO_STATUS):
      with self.subTest(other=other):
        self._camera(45, self.RELIABLE, 10)
        seen = []
        for _ in range(30):                        # a minute: no two changed frames in a row
          seen += self._camera(5, self.CHANGED) + self._camera(5, other)
        self.assertEqual(set(seen), {45})

  def test_a_value_held_back_then_replaced_does_not_come_back_as_the_limit_without_a_mark(self):
    for other in (self.OUTDATED, self.NO_STATUS):
      with self.subTest(other=other):
        self._camera(45, self.RELIABLE, 3)
        seen = self._camera(5, self.CHANGED) + self._camera(30, self.CHANGED) + self._camera(5, other, 3)
        self.assertEqual(set(seen), {45})

  def test_a_value_first_seen_outdated_is_not_a_new_limit_once_the_camera_marks_its_values(self):
    for other in (self.OUTDATED, self.NO_STATUS):
      with self.subTest(other=other):
        self._camera(45, self.RELIABLE, 3)
        self.assertEqual(set(self._camera(30, other, 5)), {45})
        self.assertEqual(self._camera(30, self.RELIABLE), [30])

  def test_the_wait_of_a_value_starts_again_after_a_frame_that_marks_it_outdated(self):
    self._camera(45, self.RELIABLE, 10)
    self._camera(30, self.CHANGED, 6)
    self.assertEqual(self._camera(30, self.OUTDATED), [45])
    self.assertEqual(set(self._camera(30, self.CHANGED, 7)), {45})   # its first frame and 6 s more, counted anew
    self.assertEqual(self._camera(30, self.CHANGED), [30])

  def test_a_value_marked_outdated_then_reliable_is_used(self):
    self._camera(45, self.RELIABLE, 10)
    self._camera(30, self.CHANGED, 2)
    self.assertEqual(self._camera(30, self.OUTDATED), [45])
    self.assertEqual(self._camera(30, self.RELIABLE), [30])

  def test_the_first_limit_after_none(self):
    self.assertEqual(set(self._camera(self.NO_LIMIT, self.OUTDATED, 10)), {0})
    self.assertEqual(set(self._camera(40, self.CHANGED, 5)), {0})
    self.assertEqual(set(self._camera(40, self.RELIABLE, 2)), {40})

  def test_a_limit_that_ends_is_dropped_at_once_whatever_the_status(self):
    for status in (self.NO_STATUS, self.CHANGED, self.RELIABLE, self.OUTDATED):
      for no_limit in (0, self.NO_LIMIT):
        with self.subTest(status=status, no_limit=no_limit):
          self._camera(40, self.RELIABLE, 3)
          self.assertEqual(self._camera(no_limit, status), [0])

  def test_no_limit_also_ends_the_wait_of_a_value_not_yet_reliable(self):
    self._camera(45, self.RELIABLE, 3)
    self._camera(30, self.CHANGED, 4)
    self.assertEqual(self._camera(self.NO_LIMIT, self.OUTDATED), [0])
    # 30 comes back: its wait starts again
    self.assertEqual(set(self._camera(30, self.CHANGED, 6)), {0})

  def test_a_new_value_already_marked_reliable_is_used_at_once(self):
    self._camera(40, self.RELIABLE, 10)
    self.assertEqual(self._camera(55, self.RELIABLE), [55])

  def test_an_outdated_limit_that_was_reliable_stays(self):
    self._camera(40, self.RELIABLE, 10)
    self.assertEqual(set(self._camera(40, self.OUTDATED, 3)), {40})

  def test_a_value_marked_changed_for_too_long_is_used(self):
    self._camera(45, self.RELIABLE, 10)
    self.assertEqual(set(self._camera(30, self.CHANGED, 7)), {45})   # its first frame and 6 s more
    self.assertEqual(self._camera(30, self.CHANGED), [30])

  def test_each_replacement_starts_its_own_wait(self):
    self._camera(45, self.RELIABLE, 10)
    self.assertEqual(set(self._camera(20, self.CHANGED, 4)), {45})
    self.assertEqual(set(self._camera(30, self.CHANGED, 7)), {45})   # 11 s marked changed in all, 6 s of them as 30
    self.assertEqual(self._camera(30, self.CHANGED), [30])

  def test_a_gap_in_the_cameras_frames_does_not_count_as_waiting(self):
    self._camera(45, self.RELIABLE, 10)
    self.assertEqual(self._camera(5, self.CHANGED), [45])
    self.assertEqual(self._camera(5, self.CHANGED, gap_s=7), [45])   # nothing from the camera for 7 s
    self.assertEqual(set(self._camera(5, self.CHANGED, 6)), {45})
    self.assertEqual(self._camera(45, self.RELIABLE), [45])

  def test_a_camera_that_marks_nothing_is_read_as_before(self):
    # no status at all, or only outdated: every value at once
    for status in (self.NO_STATUS, self.OUTDATED):
      with self.subTest(status=status):
        camera = SignCamera()
        self.assertEqual(camera.update([(55, status)]), 55)
        self.assertEqual(camera.update([(35, status)]), 35)
        self.assertEqual(camera.update([(self.NO_LIMIT, status)]), 0)
        self.assertEqual(camera.update([(35, self.NO_STATUS)]), 35)

  def test_frames_that_arrive_in_one_update_are_each_read(self):
    # a value marked changed and then outdated, both handed over at once
    self._camera(45, self.RELIABLE, 3)
    self.assertEqual(self.camera.update([(5, self.CHANGED), (5, self.OUTDATED)]), 45)
    # a no-limit frame is not hidden by the frame after it
    self._camera(5, self.CHANGED, 6)
    self.assertEqual(self.camera.update([(self.NO_LIMIT, self.OUTDATED), (5, self.CHANGED)]), 0)
    # a reliable frame is not hidden either
    self.assertEqual(self.camera.update([(30, self.RELIABLE), (30, self.OUTDATED)]), 30)

  def _frame_times_kept(self) -> int:
    kept = self.cp_cam.message_states[self.cp_cam.dbc.name_to_msg["Traffic_RecognitnData"].address].timestamps.maxlen
    assert kept is not None
    return kept

  def test_more_frames_in_one_update_than_the_parser_keeps_times_for(self):
    kept = self._frame_times_kept()
    # the first frame is the one that marks a value: it is read although its time is gone
    self.assertEqual(self.camera.update([(45, self.RELIABLE)] + [(5, self.OUTDATED)] * kept, gap_s=0.05), 45)
    self.assertEqual(self._camera(10, self.NO_STATUS), [45])
    # and so is a first frame that says there is no limit
    self.assertEqual(self.camera.update([(self.NO_LIMIT, self.OUTDATED)] + [(5, self.OUTDATED)] * kept, gap_s=0.05), 0)

  def test_a_frame_whose_time_the_parser_no_longer_has_does_not_count_toward_the_wait(self):
    kept = self._frame_times_kept()
    self._camera(45, self.RELIABLE)
    self._camera(5, self.CHANGED, 6)               # 5 s marked changed
    self.camera.t -= int(0.5e9)                    # the next frame comes 0.5 s later: 5.5 s, not yet 6
    self.assertEqual(self.camera.update([(5, self.CHANGED)] + [(45, self.OUTDATED)] * kept), 45)
    self.assertEqual(self._camera(45, self.OUTDATED), [45])

  def test_a_value_with_no_unit_is_held_back_like_any_other(self):
    for unit in self.NO_UNITS:
      for status in (self.OUTDATED, self.NO_STATUS, self.CHANGED):
        with self.subTest(unit=unit, status=status):
          self._camera(45, self.RELIABLE, 3)
          self.assertEqual({self.camera.update([(30, status, unit)]) for _ in range(5)}, {45})

  def test_a_value_with_no_unit_is_no_limit_once_the_camera_stands_behind_it(self):
    for unit in self.NO_UNITS:
      with self.subTest(unit=unit):
        self._camera(45, self.RELIABLE, 3)
        self.assertEqual(self.camera.update([(30, self.RELIABLE, unit)]), 0)
        self._camera(45, self.RELIABLE, 3)
        self.assertEqual({self.camera.update([(30, self.CHANGED, unit)]) for _ in range(7)}, {45})
        self.assertEqual(self.camera.update([(30, self.CHANGED, unit)]), 0)   # marked changed for more than 6 s

  def test_a_value_with_no_unit_from_a_camera_that_marks_nothing_is_no_limit_as_before(self):
    for unit in self.NO_UNITS:
      with self.subTest(unit=unit):
        camera = SignCamera()
        self.assertEqual(camera.update([(45, self.NO_STATUS)]), 45)
        self.assertEqual(camera.update([(30, self.NO_STATUS, unit)]), 0)

  def test_an_update_without_a_sign_frame_changes_nothing(self):
    self._camera(45, self.RELIABLE, 3)
    self._camera(30, self.CHANGED, 3)
    for _ in range(1000):                          # card runs 100 times for each sign frame
      self.assertEqual(self.camera.update([]), 45)
    self.assertEqual(set(self._camera(30, self.CHANGED, 4)), {45})   # 7 frames marked changed: 6 s, not more
    self.assertEqual(self._camera(30, self.CHANGED), [30])


  def test_unreadable_values_that_differ_are_not_one_run(self):
    # two values with no unit both read as no limit; taking turns, neither is shown for more than a frame, so
    # together they must not clear a limit the camera stood behind
    self.assertEqual(self.camera.update([(45, self.RELIABLE)]), 45)
    for unit in self.NO_UNITS:
      self.assertEqual({self.camera.update([(25 if i % 2 else 40, self.CHANGED, unit)]) for i in range(20)}, {45})
    # the same value with no unit, 8 frames in a row, still does
    self.assertEqual([self.camera.update([(25, self.CHANGED, 0)]) for _ in range(8)], [45] * 7 + [0])


class TestSettledSpeedLimitAnySequence(unittest.TestCase):
  """Every order of values, units and statuses, not only the ones thought of: once the camera has marked a value, a
  value becomes the limit only in a frame that marks it reliable, or that marks it changed for the 8th second in a
  row. A value with no unit counts as 0, no limit."""
  CHANGED, RELIABLE = 1, 2
  NO_LIMIT = 255
  VALUES = (5, 30, 45, NO_LIMIT, 0)
  UNITS = (SignCamera.MPH,) * 5 + (0, 3)
  FALLBACK_FRAMES = 8                              # frames one second apart: the 8th is more than 6 s after the first

  def _sequence(self, rng, n=300):
    frames = [(45, self.RELIABLE, SignCamera.MPH)]
    while len(frames) < n:
      frame = (rng.choice(self.VALUES), rng.choice((0, 1, 1, 1, 2, 3, 3)), rng.choice(self.UNITS))
      frames += [frame] * rng.choice((1, 1, 2, 3, 9))
    return frames[:n]

  def _mph(self, frame):
    value, _, unit = frame
    return value if unit == SignCamera.MPH and value != self.NO_LIMIT else 0

  def test_a_value_becomes_the_limit_only_when_the_camera_stands_behind_it(self):
    rng = random.Random(359)
    for case in range(60):
      camera, frames = SignCamera(), self._sequence(rng)
      before = 0
      for i, frame in enumerate(frames):
        value, status, _ = frame
        limit = camera.update([frame])
        where = f"case {case} frame {i}: {frames[max(0, i - 9):i + 1]} gave {limit} after {before}"
        if value in (0, self.NO_LIMIT):
          self.assertEqual(limit, 0, where)
        elif status == self.RELIABLE:
          self.assertEqual(limit, self._mph(frame), where)
        elif limit != before:
          run = frames[max(0, i - self.FALLBACK_FRAMES + 1):i + 1]
          self.assertEqual([(self._mph(f), f[1]) for f in run], [(limit, self.CHANGED)] * self.FALLBACK_FRAMES, where)
          self.assertEqual(len({(f[0], f[2]) for f in run}), 1, where)   # one value as sent, not several unreadable ones
        before = limit

  def test_how_the_frames_are_grouped_into_updates_does_not_change_the_limit(self):
    rng = random.Random(72)
    for case in range(60):
      frames = self._sequence(rng)
      one_by_one, grouped = SignCamera(), SignCamera()
      i = 0
      while i < len(frames):
        group = frames[i:i + rng.choice((1, 1, 2, 3, 5))]
        for frame in group:
          expected = one_by_one.update([frame])
        self.assertEqual(grouped.update(group), expected, f"case {case} frames {i} to {i + len(group) - 1}: {group}")
        i += len(group)


class PackedFrameHarness:
  """Test helper: the real Ford CarInterface (car state plus the base interface's cluster speed handling), fed
  packed frames."""
  def __init__(self, car, fingerprint_addrs=(0x5A,)):  # 0x5A Gear_Shift_by_Wire_FD1: an automatic
    self.CP = _car_params(car, fingerprint_addrs)
    self.CI = CarInterface(self.CP, structs.CarParamsSP())
    self.packer = CANPacker(DBC[car][Bus.pt])
    self.pt, self.cam = self.CI.can_parsers[Bus.pt].bus, self.CI.can_parsers[Bus.cam].bus
    self.t = 0

  def update(self, pt=None, cam=None) -> structs.CarState:
    """pt/cam: {message: {signal: value}}"""
    msgs = [self.packer.make_can_msg(m, self.pt, v) for m, v in (pt or {}).items()]
    msgs += [self.packer.make_can_msg(m, self.cam, v) for m, v in (cam or {}).items()]
    self.t += 10_000_000
    ret, _ = self.CI.update([(self.t, msgs)])
    return ret


class TestCanFdSetSpeedUnit(unittest.TestCase):
  """BP7: a CAN FD Ford's set speed unit is the camera's speed limit unit (IPMA_Data2)."""
  def _set_speed(self, unit, displayed):
    ford = PackedFrameHarness(CAR.FORD_F_150_MK14)
    for _ in range(2):  # the parser learns a message read for the first time on the next frame
      ret = ford.update(pt={"EngBrakeData": {"Veh_V_DsplyCcSet": displayed}}, cam={"IPMA_Data2": {"IsaVLimUnit_D_Rq": unit}})
    return ret.cruiseState.speed

  def test_metric(self):
    self.assertAlmostEqual(self._set_speed(unit=1, displayed=100), 27.7778, places=3)  # 100 km/h

  def test_imperial(self):
    self.assertAlmostEqual(self._set_speed(unit=2, displayed=62), 27.7165, places=3)  # 62 mph

  def test_no_unit_reads_mph(self):
    self.assertAlmostEqual(self._set_speed(unit=0, displayed=62), 27.7165, places=3)


class TestCanSetSpeedUnit(unittest.TestCase):
  """A CAN Ford keeps upstream's unit, INSTRUMENT_PANEL.METRIC_UNITS, whatever IPMA_Data2 says."""
  def _set_speed(self, metric_units, ipma_unit):
    ford = PackedFrameHarness(CAR.FORD_ESCAPE_MK4)
    for _ in range(2):
      ret = ford.update(pt={"EngBrakeData": {"Veh_V_DsplyCcSet": 100}, "INSTRUMENT_PANEL": {"METRIC_UNITS": metric_units}},
                        cam={"IPMA_Data2": {"IsaVLimUnit_D_Rq": ipma_unit}})
    return ret.cruiseState.speed

  def test_metric_panel(self):
    self.assertAlmostEqual(self._set_speed(metric_units=1, ipma_unit=2), 27.7778, places=3)  # 100 km/h

  def test_imperial_panel(self):
    self.assertAlmostEqual(self._set_speed(metric_units=0, ipma_unit=1), 44.704, places=3)  # 100 mph


class TestIpmaDataBurst(unittest.TestCase):
  """BluePilotDev/bluepilot#287: the camera sends IPMA_Data at 1 Hz but can burst it at 11-21 Hz. A parser left to
  learn its rate from a startup burst times it out under 1 s, and CAN validity drops every second after."""
  def test_startup_burst_then_1hz_stays_valid(self):
    for car in (CAR.FORD_ESCAPE_MK4, CAR.FORD_F_150_MK14):  # CAN and CAN FD
      with self.subTest(car=car):
        ford = PackedFrameHarness(car)
        burst = {i * 8 for i in range(16)}  # every 80 ms for 1.2 s (12.5 Hz), in 10 ms frames
        steady = {120 + i * 100 for i in range(1, 6)}  # then 1 Hz for 5 s
        cam = ford.CI.can_parsers[Bus.cam]
        for frame in range(max(steady) + 1):
          ford.update(cam={"IPMA_Data": {}} if frame in burst | steady else None)
          state = next(s for s in cam.message_states.values() if s.name == "IPMA_Data")
          if state.timestamps:
            self.assertTrue(state.valid(ford.t, False), f"IPMA_Data timed out at {frame * 10} ms")


class TestCanFdGear(unittest.TestCase):
  """BP7: a CAN FD Ford's gear is the shifter's request (Gear_Shift_by_Wire_FD1), not PowertrainData_10."""
  def test_gear_from_shift_by_wire(self):
    GearShifter = structs.CarState.GearShifter
    ford = PackedFrameHarness(CAR.FORD_F_150_MK14)
    for raw, gear in ((0, GearShifter.park), (1, GearShifter.reverse), (2, GearShifter.neutral), (3, GearShifter.drive),
                      (5, GearShifter.low), (4, GearShifter.unknown), (15, GearShifter.unknown)):
      with self.subTest(raw=raw):
        for _ in range(2):
          # PowertrainData_10 says park throughout: it must not be the source
          ret = ford.update(pt={"Gear_Shift_by_Wire_FD1": {"TrnRng_D_RqGsm": raw}, "PowertrainData_10": {"TrnRng_D_Rq": 0}})
        self.assertEqual(ret.gearShifter, gear)


def _kph(v):
  return v * CV.KPH_TO_MS


class TestClusterSpeed(unittest.TestCase):
  """BP7: every Ford's dash speed (here the measured speed) reads 0 below 1.5 km/h and moves only by more than
  0.5 km/h. Speed steps over 2 m/s reset the speed filter to the wheel speed exactly; smaller ones settle with
  some overshoot."""
  def _steady(self, ford, kph, frames=100, **extra):
    for _ in range(frames):
      ret = ford.update(pt={"BrakeSysFeatures": {"Veh_V_ActlBrk": kph}, **extra})
    return ret

  CARS = (CAR.FORD_ESCAPE_MK4, CAR.FORD_F_150_MK14)  # CAN and CAN FD

  def test_zero_below_1_5_kph(self):
    for car in self.CARS:
      with self.subTest(car=car):
        ford = PackedFrameHarness(car)
        self._steady(ford, 20)
        self.assertEqual(self._steady(ford, 1.49).vEgoCluster, 0.0)
        self._steady(ford, 20)
        self.assertAlmostEqual(self._steady(ford, 1.51).vEgoCluster, _kph(2.01), places=3)  # falling: 0.5 km/h above

  def test_hysteresis(self):
    for car in self.CARS:
      with self.subTest(car=car):
        ford = PackedFrameHarness(car)
        self.assertAlmostEqual(self._steady(ford, 20).vEgoCluster, _kph(19.5), places=3)  # rising: 0.5 km/h below
        self.assertAlmostEqual(self._steady(ford, 19.7, frames=1000).vEgoCluster, _kph(19.5), places=3)  # inside the gap: held
        self.assertAlmostEqual(self._steady(ford, 10).vEgoCluster, _kph(10.5), places=3)  # falling: 0.5 km/h above

  def test_canfd_applies_cluster_calibration_to_abs_speed(self):
    ford = PackedFrameHarness(CAR.FORD_F_150_MK14)
    calibration = {"DISPLAY_SPEED_SCALING": 103, "DISPLAY_SPEED_OFFSET": 1}
    ret = self._steady(ford, 100, Cluster_Info_3_FD1=calibration)
    self.assertAlmostEqual(ret.vEgo, _kph(100), places=3)
    self.assertAlmostEqual(ret.vEgoCluster, _kph(103.5), places=3)  # includes 0.5 km/h hysteresis
    self.assertEqual(self._steady(ford, 1, Cluster_Info_3_FD1=calibration).vEgoCluster, 0.0)

  def test_canfd_without_calibration_uses_measured_speed(self):
    ford = PackedFrameHarness(CAR.FORD_F_150_MK14)
    ret = self._steady(ford, 100)
    self.assertAlmostEqual(ret.vEgoCluster, _kph(99.5), places=3)
    messages = ford.CI.can_parsers[Bus.pt].message_states.values()
    self.assertTrue(any(m.name == "Cluster_Info_3_FD1" and m.ignore_alive for m in messages))
    self.assertFalse(any(m.name == "EngVehicleSpThrottle2" for m in messages))


if __name__ == '__main__':
  unittest.main()


class TestParkAid(unittest.TestCase):
  FRONT = {"PrkAidSnsFlCrnr_D_Stat": 14, "PrkAidSnsFlCntr_D_Stat": 9, "PrkAidSnsFrCntr_D_Stat": 2,
           "PrkAidSnsFrCrnr_D_Stat": 15, "FpaChime_D_Rq": 3, "RpaChime_D_Rq": 2}
  REAR = {"PrkAidSnsRlCrnr_D_Stat": 15, "PrkAidSnsRlCntr_D_Stat": 12, "PrkAidSnsRrCntr_D_Stat": 7,
          "PrkAidSnsRrCrnr_D_Stat": 4, "PrkAidFront_D_Stat": 1, "PrkAidRear_D_Stat": 1}

  def setUp(self):
    car = CAR.FORD_F_150_MK14
    CP, self.state = _car_state(car, (0x5A,))
    self.parsers = self.state.get_can_parsers(CP, structs.CarParamsSP())
    packer = CANPacker(DBC[car][Bus.pt])
    camera = self.parsers[Bus.cam].bus
    self.front = packer.make_can_msg("ParkAid_Aud_Warn_Stat", camera, self.FRONT)
    self.rear = packer.make_can_msg("ParkAid_Aud_Warn_Stat2", camera, self.REAR)
    self.now = 0

  def update(self, *frames):
    self.now += 10_000_000
    for parser in self.parsers.values():
      parser.update([(self.now, list(frames))])
    self.state.update(self.parsers)
    return self.state.bp.car_state_bp["parkAid"]

  def test_zones_are_numbered_from_left_to_right(self):
    aid = self.update(self.front, self.rear)
    self.assertTrue(aid["dataAvailable"])
    self.assertEqual(aid["frontZones"], [14, 9, 2, 15])
    self.assertEqual(aid["rearZones"], [15, 12, 7, 4])
    self.assertEqual((aid["frontStatus"], aid["rearStatus"], aid["frontChime"], aid["rearChime"]), (1, 1, 3, 2))

  def test_data_remains_unavailable_until_both_messages_arrive(self):
    aid = self.update()
    self.assertFalse(aid["dataAvailable"])
    self.assertEqual((aid["frontZones"], aid["rearZones"]), ([0] * 4, [0] * 4))
    self.assertFalse(self.update(self.front)["dataAvailable"])
    self.assertTrue(self.update(self.rear)["dataAvailable"])

  def test_a_timed_out_message_clears_its_zones_until_it_returns(self):
    self.assertTrue(self.update(self.front, self.rear)["dataAvailable"])
    for _ in range(99):
      aid = self.update(self.front)
    self.assertTrue(aid["dataAvailable"])
    aid = self.update(self.front)
    self.assertFalse(aid["dataAvailable"])
    self.assertEqual((aid["rearZones"], aid["rearStatus"]), ([0] * 4, 0))
    self.assertTrue(self.update(self.rear)["dataAvailable"])


class TestIllumination(unittest.TestCase):
  """BodyInfo_3_FD1's interior lighting level, which the comma's screen follows at night."""
  def _state(self, car, requested=True):
    CP, state = _car_state(car, (0x5A,))
    state.bp.publish_illumination = requested
    parsers = state.get_can_parsers(CP, structs.CarParamsSP())
    return state, parsers, CANPacker(DBC[car][Bus.pt])

  def _update(self, state, parsers, frames, now):
    for parser in parsers.values():
      parser.update([(now, frames)])
    state.update(parsers)
    return state.bp.car_state_bp["illumination"]

  def test_left_out_until_the_host_asks(self):
    state, parsers, packer = self._state(CAR.FORD_F_150_MK14, requested=False)
    frame = packer.make_can_msg("BodyInfo_3_FD1", parsers[Bus.pt].bus, {"Dimming_Lvl": 4, "Day_Night_Status": 2, "Litval": 0})
    for now in (10_000_000, 20_000_000):
      for parser in parsers.values():
        parser.update([(now, [frame])])
      state.update(parsers)
    self.assertNotIn("illumination", state.bp.car_state_bp)

  def test_unavailable_before_the_message_arrives(self):
    state, parsers, _ = self._state(CAR.FORD_F_150_MK14)
    lit = self._update(state, parsers, [], 10_000_000)
    self.assertEqual(lit, dict(dataAvailable=False, dimmingLevel=0, dayNight=0, ambientLight=0))

  def test_night_and_day_levels(self):
    for car in (CAR.FORD_ESCAPE_MK4, CAR.FORD_F_150_MK14):  # CAN and CAN FD
      for level, day_night, litval in ((4, 2, 0), (18, 1, 5)):  # Night_4 / Day_6, as logged on a 2025 F-150
        with self.subTest(car=car, level=level):
          state, parsers, packer = self._state(car)
          frame = packer.make_can_msg("BodyInfo_3_FD1", parsers[Bus.pt].bus,
                                      {"Dimming_Lvl": level, "Day_Night_Status": day_night, "Litval": litval})
          for now in (10_000_000, 20_000_000):  # the parser learns a signal read for the first time on the next frame
            lit = self._update(state, parsers, [frame], now)
          self.assertEqual(lit, dict(dataAvailable=True, dimmingLevel=level, dayNight=day_night, ambientLight=litval))


class TestEspActive(unittest.TestCase):
  """ABS or stability-control braking on DesiredTorqBrk (0x213) sets espActive, as the steering module drops lane
  centering on either: on a CAN car, a CAN FD truck and a 16-byte (TRON) truck, with frames packed from its own DBC."""
  CARS = (CAR.FORD_EXPLORER_MK6, CAR.FORD_F_150_MK14, CAR.FORD_F_150_MK14_5)

  def _esp_active(self, car, abs_actv, stab_actv):
    CP, CS = _car_state(car)
    parsers = CS.get_can_parsers(CP, structs.CarParamsSP())
    packer = CANPacker(DBC[car][Bus.pt])
    frame = packer.make_can_msg("DesiredTorqBrk", parsers[Bus.pt].bus, {"AbsActv_B_Actl": abs_actv, "StabCtlBrkActv_B_Actl": stab_actv})
    CS.update(parsers)  # the parsers register the messages the car state reads on its first update
    parsers[Bus.pt].update([(20_000_000, [frame])])
    ret, _ = CS.update(parsers)
    return frame, ret.espActive

  def test_either_flag_sets_esp_active(self):
    for car in self.CARS:
      for abs_actv, stab_actv in ((0, 0), (1, 0), (0, 1), (1, 1)):
        with self.subTest(car=str(car), abs_actv=abs_actv, stab_actv=stab_actv):
          _, esp_active = self._esp_active(car, abs_actv, stab_actv)
          self.assertEqual(esp_active, bool(abs_actv or stab_actv))

  def test_flags_sit_where_the_firmware_reads_them(self):
    # AbsActv_B_Actl at byte 5 bit 5 and StabCtlBrkActv_B_Actl at byte 2 bit 7; the TRON frame is 16 bytes, signals in 0-7
    for car in self.CARS:
      with self.subTest(car=str(car)):
        (_, dat_abs, _), _ = self._esp_active(car, 1, 0)
        (_, dat_stab, _), _ = self._esp_active(car, 0, 1)
        self.assertEqual(len(dat_abs), 16 if car == CAR.FORD_F_150_MK14_5 else 8)
        self.assertEqual(dat_abs[5], 0x20)
        self.assertEqual(dat_stab[2], 0x80)


class TestHotBrakeFault(unittest.TestCase):
  """The brake module withdraws ACC braking at hot discs (DesiredTorqBrk AccBrkDis_B_Actl) without telling the PCM: under
  openpilot longitudinal with cruise on, that is an ACC fault. Its earlier warning (AccBrkWarm_B_Actl) is not."""
  CARS = (CAR.FORD_F_150_MK14, CAR.FORD_EXPLORER_MK6, CAR.FORD_MAVERICK_MK1)

  def _faulted(self, car, alpha_long: bool, cc_stat: int, brk_dis: int, brk_warm: int = 0) -> bool:
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x5A] = 8  # Gear_Shift_by_Wire_FD1: an automatic
    CP = CarInterface.get_params(car, fingerprint, [], alpha_long, False, False)
    CI = CarInterface(CP, structs.CarParamsSP())
    packer = CANPacker(DBC[car][Bus.pt])
    pt = CI.can_parsers[Bus.pt].bus
    ret = None
    for t in range(1, 4):  # the parser learns a message read for the first time on the next frame
      msgs = [packer.make_can_msg("EngBrakeData", pt, {"CcStat_D_Actl": cc_stat}),
              packer.make_can_msg("DesiredTorqBrk", pt, {"AccBrkDis_B_Actl": brk_dis, "AccBrkWarm_B_Actl": brk_warm})]
      ret, _ = CI.update([(t * 10_000_000, msgs)])
    return ret.accFaulted

  def test_withdrawal_is_a_fault_with_openpilot_long_and_cruise_on(self):
    for car in self.CARS:
      with self.subTest(car=str(car)):
        self.assertTrue(self._faulted(car, True, 5, 1))
        self.assertFalse(self._faulted(car, True, 5, 0))

  def test_cruise_off_or_stock_acc_unchanged(self):
    for car in self.CARS:
      with self.subTest(car=str(car)):
        self.assertFalse(self._faulted(car, True, 3, 1))  # cruise available, not engaged: the start-up "not enabled"
        self.assertFalse(self._faulted(car, False, 5, 1))  # the car's own ACC: the camera handles it

  def test_warning_is_not_a_fault(self):
    for car in self.CARS:
      with self.subTest(car=str(car)):
        self.assertFalse(self._faulted(car, True, 5, 0, brk_warm=1))
