"""The steering wheel shakes for openpilot's alerts (sunnypilot/car/ford/bluepilot/wheel_alert_ext.py)."""
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot import wheel_alert_ext as wa
from opendbc.sunnypilot.car.ford.bluepilot.wheel_alert_ext import WheelAlertExt

VisualAlert = structs.CarControl.HUDControl.VisualAlert
AudibleAlert = structs.CarControl.HUDControl.AudibleAlert
DBC = "ford_lincoln_base_pt"
CAN = NS(main=0, camera=2)
LKA = 0x3CA
CP = NS(flags=0)
REST = wa.BASELINE_INTENSITY  # byte 0 between bursts while the setting is on: idle, with the baseline intensity
ON = [NS(key="send_wheel_vibration_alerts", value=b"1"), NS(key="IsLdwEnabled", value=b"1")]


def hud(**kw):
  base = dict(leftLaneDepart=False, rightLaneDepart=False, leftLaneVisible=False, rightLaneVisible=False,
              leadVisible=False, leadDistanceBars=3, visualAlert=VisualAlert.none, audibleAlert=AudibleAlert.none)
  return NS(**{**base, **kw})


TAKE_CONTROL = dict(visualAlert=VisualAlert.steerRequired, audibleAlert=AudibleAlert.promptRepeat)
CRITICAL = dict(visualAlert=VisualAlert.steerRequired, audibleAlert=AudibleAlert.warningSoft)


def decode(msg, name="Lane_Assist_Data1"):
  address, dat, bus = msg
  parser = CANParser(DBC, [(name, 10)], bus)
  parser.update([(0, [(address, dat, bus)])])
  return parser.vl[name]


def lka_frame(**values):
  return CanData(*CANPacker(DBC).make_can_msg("Lane_Assist_Data1", CAN.main, values))


class TestWanted(unittest.TestCase):
  def test_nothing(self):
    self.assertEqual(wa.wanted(hud()), (wa.NONE, wa.LDW_IDLE))

  def test_take_control(self):
    self.assertEqual(wa.wanted(hud(**TAKE_CONTROL))[0], wa.TAKE_CONTROL)
    self.assertEqual(wa.wanted(hud(visualAlert=VisualAlert.steerRequired))[0], wa.TAKE_CONTROL)

  def test_critical_needs_the_take_control_visual_and_a_warning_sound(self):
    self.assertEqual(wa.wanted(hud(**CRITICAL))[0], wa.CRITICAL)
    self.assertEqual(wa.wanted(hud(visualAlert=VisualAlert.steerRequired, audibleAlert=AudibleAlert.warningImmediate))[0], wa.CRITICAL)
    # a forward collision warning has the sound but is not a take-control alert
    self.assertEqual(wa.wanted(hud(visualAlert=VisualAlert.fcw, audibleAlert=AudibleAlert.warningSoft))[0], wa.NONE)

  def test_lane_departure_names_the_side(self):
    self.assertEqual(wa.wanted(hud(leftLaneDepart=True)), (wa.DEPARTURE, wa.LDW_WARNING_LEFT))
    self.assertEqual(wa.wanted(hud(rightLaneDepart=True)), (wa.DEPARTURE, wa.LDW_WARNING_RIGHT))

  def test_other_visual_alerts_do_nothing(self):
    for v in (VisualAlert.fcw, VisualAlert.brakePressed, VisualAlert.wrongGear, VisualAlert.seatbeltUnbuckled, VisualAlert.speedTooHigh):
      self.assertEqual(wa.wanted(hud(visualAlert=v))[0], wa.NONE)


class TestFrame(unittest.TestCase):
  def test_sets_only_the_warning_fields(self):
    msg = wa.set_ldw_request(lka_frame(), wa.LDW_WARNING_RIGHT, wa.INTENSITY_HIGH)
    vl = decode(msg)
    self.assertEqual((vl["LdwActvStats_D_Req"], vl["LdwActvIntns_D_Req"]), (4, 3))
    for sig in ("LkaActvStats_D2_Req", "LaRefAng_No_Req", "LaCurvature_No_Calc", "LaRampType_B_Req", "LkaDrvOvrrd_D_Rq"):
      self.assertEqual(vl[sig], decode(lka_frame())[sig], sig)

  def test_never_writes_the_lane_keeping_aid_action(self):
    for status in range(8):
      for intensity in range(4):
        self.assertEqual(wa.set_ldw_request(lka_frame(), status, intensity)[1][0] >> 5, 0)

  def test_keeps_bluepilot_laterals_bits(self):
    address, dat, bus = lka_frame()
    dat = bytearray(dat)
    dat[4] |= 0x01
    dat[5], dat[6] = 0x12, 0x34  # angle mode engaged + shadow curvature
    out = wa.set_ldw_request(CanData(address, bytes(dat), bus), wa.LDW_WARNING_LEFT, wa.INTENSITY_MEDIUM)
    self.assertEqual(out[1][1:], bytes(dat)[1:])
    self.assertEqual(out[1][0], (wa.LDW_WARNING_LEFT << 2) | wa.INTENSITY_MEDIUM)


class TestWheelAlertExt(unittest.TestCase):
  def run_frames(self, ext, n, params=ON, lat_active=False, holds_frame=True, **hud_kw):
    """byte 0 of the Lane_Assist_Data1 frame on each of n frames (one frame sent per call)."""
    out = []
    for _ in range(n):
      sends = ext.update(NS(hudControl=hud(**hud_kw), latActive=lat_active), NS(params=params), [lka_frame()], holds_frame)
      out.append(sends[0][1][0])
    return out

  def test_off_unless_published(self):
    ext = WheelAlertExt(CP)
    self.assertEqual(set(self.run_frames(ext, 300, params=[], **CRITICAL)), {0})
    self.assertEqual(set(self.run_frames(ext, 300, params=[NS(key="send_wheel_vibration_alerts", value=b"0")], **CRITICAL)), {0})

  def test_never_on_tron(self):
    ext = WheelAlertExt(NS(flags=int(FordFlags.TRON | FordFlags.CANFD)))
    self.assertEqual(set(self.run_frames(ext, 300, **CRITICAL)), {0})

  def test_no_alert_no_vibration(self):
    self.assertEqual(set(self.run_frames(WheelAlertExt(CP), 500)), {REST})

  def test_a_departure_shake_stops_when_the_departure_warning_is_switched_off(self):
    ext = WheelAlertExt(CP)
    self.assertNotEqual(self.run_frames(ext, 1, rightLaneDepart=True), [REST])
    self.assertEqual(set(self.run_frames(ext, 100, params=ON[:1], rightLaneDepart=True)), {REST})
    # a take-control shake does not depend on that setting
    ext = WheelAlertExt(CP)
    self.run_frames(ext, 1, **TAKE_CONTROL)
    self.assertNotEqual(self.run_frames(ext, 50, params=ON[:1], **TAKE_CONTROL)[0], REST)
    # and an ordinary short departure still gets its whole burst
    ext = WheelAlertExt(CP)
    self.run_frames(ext, 1, rightLaneDepart=True)
    self.assertTrue(REST not in self.run_frames(ext, 99))

  def test_baseline_is_idle_with_an_intensity(self):
    vl = decode(WheelAlertExt(CP).update(NS(hudControl=hud(), latActive=False), NS(params=ON), [lka_frame()], True)[0])
    self.assertEqual((vl["LdwActvStats_D_Req"], vl["LdwActvIntns_D_Req"], vl["LkaActvStats_D2_Req"]), (0, 3, 0))

  def test_take_control_is_one_second_on_three_off(self):
    b = self.run_frames(WheelAlertExt(CP), 900, **TAKE_CONTROL)
    on = (wa.LDW_WARNING_LEFT << 2) | wa.INTENSITY_MEDIUM
    self.assertEqual(set(b), {REST, on})
    self.assertEqual([i for i in range(1, 900) if b[i] != b[i - 1]], [100, 401, 501, 802])
    self.assertEqual(b[0], on)

  def test_critical_is_two_seconds_on_one_off_at_high(self):
    ext = WheelAlertExt(CP)
    b = self.run_frames(ext, 700, **CRITICAL)
    on = (wa.LDW_WARNING_LEFT << 2) | wa.INTENSITY_HIGH
    self.assertEqual([i for i in range(1, 700) if b[i] != b[i - 1]], [200, 301, 501, 602])
    self.assertEqual(b[0], on)

  def test_a_short_alert_still_gets_its_full_burst_then_stops(self):
    ext = WheelAlertExt(CP)
    b = self.run_frames(ext, 20, **TAKE_CONTROL) + self.run_frames(ext, 600)
    self.assertEqual(sum(x != REST for x in b), 100)
    self.assertEqual(set(b[100:]), {REST})

  def test_critical_interrupts_a_take_control_rest(self):
    ext = WheelAlertExt(CP)
    self.run_frames(ext, 150, **TAKE_CONTROL)  # burst over, resting
    self.assertFalse(ext.vibrating)
    b = self.run_frames(ext, 250, **CRITICAL)
    self.assertEqual(set(b[:200]), {(wa.LDW_WARNING_LEFT << 2) | wa.INTENSITY_HIGH})  # its whole burst
    self.assertEqual(set(b[200:]), {REST})

  def test_the_next_alert_does_not_wait_for_the_last_ones_rest(self):
    for ended_in in ("burst", "rest"):
      with self.subTest(ended_in=ended_in):
        ext = WheelAlertExt(CP)
        self.run_frames(ext, 30 if ended_in == "burst" else 120, **TAKE_CONTROL)
        self.run_frames(ext, 160 - (30 if ended_in == "burst" else 120))
        b = self.run_frames(ext, 50, **TAKE_CONTROL)
        self.assertGreaterEqual(sum(x != REST for x in b), 30)

  def test_an_alert_that_flickers_still_rests(self):
    ext, b = WheelAlertExt(CP), []
    for _ in range(60):
      b += self.run_frames(ext, 5, **TAKE_CONTROL) + self.run_frames(ext, 5)
    self.assertLess(sum(x != REST for x in b), 0.7 * len(b))

  def test_lane_departure_does_not_interrupt_a_rest(self):
    ext = WheelAlertExt(CP)
    self.run_frames(ext, 150, **TAKE_CONTROL)
    self.assertEqual(set(self.run_frames(ext, 50, rightLaneDepart=True)), {REST})

  def test_lane_departure_vibrates_on_its_side(self):
    b = self.run_frames(WheelAlertExt(CP), 10, rightLaneDepart=True)
    self.assertEqual(b[0], (wa.LDW_WARNING_RIGHT << 2) | wa.INTENSITY_MEDIUM)

  def test_lane_departure_needs_its_own_setting(self):
    self.assertEqual(set(self.run_frames(WheelAlertExt(CP), 50, params=ON[:1], rightLaneDepart=True)), {REST})

  def test_a_departure_ends_when_openpilot_steers(self):
    ext = WheelAlertExt(CP)
    self.assertNotIn(REST, self.run_frames(ext, 10, rightLaneDepart=True))
    self.assertEqual(set(self.run_frames(ext, 50, lat_active=True, rightLaneDepart=True)), {REST})

  def test_nothing_is_kept_for_later_without_the_frame(self):
    """An alert while the camera's frame passes must not shake the wheel after it, when openpilot starts steering."""
    for kw in (TAKE_CONTROL, CRITICAL, dict(rightLaneDepart=True)):
      ext = WheelAlertExt(CP)
      self.assertEqual(set(self.run_frames(ext, 10, holds_frame=False, **kw)), {0})
      self.assertEqual(set(self.run_frames(ext, 50, lat_active=True)), {REST})

  def test_other_frames_pass_through(self):
    ext = WheelAlertExt(CP)
    other = CanData(0x3D8, bytes(8), 0)
    sends = ext.update(NS(hudControl=hud(**CRITICAL), latActive=True), NS(params=ON), [other, lka_frame()], True)
    self.assertEqual(sends[0], other)
    self.assertNotIn(sends[1][1][0], (0, REST))

  def test_switching_off_stops_at_once(self):
    ext = WheelAlertExt(CP)
    self.run_frames(ext, 10, **CRITICAL)
    self.assertEqual(self.run_frames(ext, 3, params=[], **CRITICAL), [0, 0, 0])


class TestCarController(unittest.TestCase):
  """The real Ford car controller: the request goes out on Lane_Assist_Data1 and nowhere else."""
  def frames(self, params, lat_active=False, lc_state=0, count=120, **hud_kw):
    """Lane_Assist_Data1 by control frame, None where openpilot sends none (the panda then passes the camera's)."""
    CP = CarInterface.get_non_essential_params(CAR.FORD_EXPEDITION_MK4)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FORD_EXPEDITION_MK4)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    setattr(CI.CS, "pscm_lc_state", lc_state)  # noqa: B010 (the Ford CarState has it, the base class does not)
    CC = structs.CarControl.new_message()
    CC.latActive = lat_active
    for k, v in hud_kw.items():
      setattr(CC.hudControl, k, v)
    CC_SP = structs.CarControlSP()
    CC_SP.params = [structs.CarControlSP.Param(key=p.key, value=p.value) for p in params]
    out = []
    for _ in range(count):
      _, sends = CI.apply(CC.as_reader(), CC_SP, 0)
      lka = [m for m in sends if m[0] == LKA]
      self.assertLessEqual(len(lka), 1)
      out.append(lka[0] if lka else None)
    return out

  def test_take_control_alert_vibrates_while_steering(self):
    sent = self.frames(ON, lat_active=True, visualAlert=VisualAlert.steerRequired)
    lka = [m for m in sent if m]
    self.assertEqual(len(lka), 40)  # 33 Hz
    self.assertTrue(all(m[2] == CAN.main for m in lka))
    self.assertEqual({m[1][0] >> 5 for m in lka}, {0})
    self.assertEqual({m[1][0] for m in sent[:100] if m}, {(wa.LDW_WARNING_LEFT << 2) | wa.INTENSITY_MEDIUM})
    self.assertEqual({m[1][0] for m in sent[102:] if m}, {REST})

  def test_every_alert_leaves_the_camera_frame_alone_when_not_steering(self):
    """The module is out of lane centering, so the camera's frame, with Ford's own lane keeping in it, is through. One frame
    from openpilot would shut it out for the panda's hold (ford.h ford_fwd_hook)."""
    for kw in (dict(visualAlert=VisualAlert.steerRequired), CRITICAL, dict(leftLaneDepart=True)):
      with self.subTest(**kw):
        self.assertEqual([m for m in self.frames(ON, **kw) if m], [])

  def test_a_burst_goes_on_while_the_module_ramps_out(self):
    """openpilot's frame is still the one sent then (lka_ext.py)."""
    sent = [m for m in self.frames(ON, lc_state=3, count=30, **CRITICAL) if m]
    self.assertEqual({m[1][0] for m in sent}, {(wa.LDW_WARNING_LEFT << 2) | wa.INTENSITY_HIGH})

  def test_setting_off_changes_nothing(self):
    self.assertEqual([m for m in self.frames([], visualAlert=VisualAlert.steerRequired) if m], [])
    steering = [m for m in self.frames([], lat_active=True, visualAlert=VisualAlert.steerRequired) if m]
    self.assertEqual(len(steering), 40)
    self.assertEqual({(m[1][0] >> 2) & 0x7 for m in steering}, {wa.LDW_IDLE})


if __name__ == '__main__':
  unittest.main()
