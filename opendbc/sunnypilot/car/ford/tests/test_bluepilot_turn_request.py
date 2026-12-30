"""BluePilot (bp-full): the turn request in Lane_Assist_Data1 (sunnypilot/car/ford/bluepilot/turn_request.py)."""
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.fordcan import CanBus, create_lka_msg
from opendbc.car.ford.values import CAR, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot import turn_request as tr
from opendbc.sunnypilot.car.ford.tests.test_bluepilot_tron import Drive, MSG_Lane_Assist_Data1, STEPS_BEFORE, \
  STRATEGY, DATA_FILE, fw_answers

TRON_DBC = "ford_lincoln_base_pt_tron_generated"


def cc(left=False, right=False, lat=True):
  return NS(leftBlinker=left, rightBlinker=right, latActive=lat)


def cc_sp(hold=True):
  return NS(params=[] if hold is None else [NS(key="BPLaneChangeBlinkerHold", value=b"1" if hold else b"0")])


def field(dat: bytes) -> int:
  return (dat[tr.TURN_REQUEST_BYTE] >> tr.TURN_REQUEST_SHIFT) & 0x3


class TestTurnRequest(unittest.TestCase):
  TRON = NS(flags=FordFlags.CANFD | FordFlags.TRON, carFingerprint=CAR.FORD_F_150_MK14_5)
  LIGHTNING = NS(flags=FordFlags.CANFD, carFingerprint=CAR.FORD_F_150_LIGHTNING_MK1)

  def test_follows_the_lane_change_blinker(self):
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True), cc_sp()), tr.TURN_LEFT)
    self.assertEqual(tr.turn_request(self.TRON, cc(right=True), cc_sp()), tr.TURN_RIGHT)
    self.assertEqual(tr.turn_request(self.TRON, cc(), cc_sp()), tr.TURN_NONE)
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True, right=True), cc_sp()), tr.TURN_NONE)

  def test_only_while_openpilot_steers(self):
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True, lat=False), cc_sp()), tr.TURN_NONE)

  def test_tron_and_the_lightning_only(self):
    # the Lightning (8-byte frame): its camera's own turn request was logged (turn_request.py)
    self.assertEqual(tr.turn_request(self.LIGHTNING, cc(left=True), cc_sp()), tr.TURN_LEFT)
    self.assertEqual(tr.turn_request(self.LIGHTNING, cc(right=True), cc_sp()), tr.TURN_RIGHT)
    self.assertEqual(tr.turn_request(self.LIGHTNING, cc(left=True, lat=False), cc_sp()), tr.TURN_NONE)
    self.assertEqual(tr.turn_request(self.LIGHTNING, cc(left=True), cc_sp(hold=False)), tr.TURN_NONE)
    self.assertTrue(tr.turn_request_supported(self.TRON) and tr.turn_request_supported(self.LIGHTNING))
    # every other platform, CAN FD or not: not decoded there, so nothing is sent
    others = [car for car in CAR if car not in tr.TURN_REQUEST_CARS and not car.config.flags & FordFlags.TRON]
    self.assertIn(CAR.FORD_F_150_MK14, others)
    self.assertIn(CAR.FORD_MUSTANG_MACH_E_MK1, others)
    for car in others:
      CP = NS(flags=car.config.flags, carFingerprint=car)
      self.assertFalse(tr.turn_request_supported(CP), car)
      self.assertEqual(tr.turn_request(CP, cc(left=True), cc_sp()), tr.TURN_NONE, car)

  def test_setting(self):
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True), cc_sp(hold=True)), tr.TURN_LEFT)
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True), cc_sp(hold=False)), tr.TURN_NONE)
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True), cc_sp(hold=None)), tr.TURN_NONE)  # off when the host doesn't publish it

  def test_frame_has_the_field_at_bits_36_35_and_nothing_else_changes(self):
    base = create_lka_msg(CANPacker(TRON_DBC), CanBus(fingerprint={0: {}}))  # main bus 0
    self.assertEqual(len(base[1]), 16)
    self.assertEqual(tr.with_turn_request(base, tr.TURN_NONE), base)
    for request in (tr.TURN_LEFT, tr.TURN_RIGHT):
      msg = tr.with_turn_request(base, request)
      self.assertEqual((msg[0], msg[2], len(msg[1])), (base[0], base[2], 16))
      self.assertEqual(field(msg[1]), request)
      # DBC bits 36 and 35 are byte 4's bits 4 and 3; nothing else changes
      self.assertEqual(int.from_bytes(msg[1], "big") ^ int.from_bytes(base[1], "big"),
                       request << (8 * (15 - tr.TURN_REQUEST_BYTE) + tr.TURN_REQUEST_SHIFT))
      self.assertEqual(msg[1][0] >> 5, 0)  # LkaActvStats_D2_Req, the bits the panda checks, stays 0

  def test_8_byte_frame_keeps_the_angle_mode_bit(self):
    # the Lightning's 8-byte frame: byte 4 bit 0 is BluePilot's angle-mode flag (bluepilot_lateral can/LANE_ASSIST_DATA1.md)
    base = create_lka_msg(CANPacker("ford_lincoln_base_pt"), CanBus(fingerprint={0: {}}))
    self.assertEqual(len(base[1]), 8)
    dat = bytearray(base[1])
    dat[tr.TURN_REQUEST_BYTE] |= 0x01
    with_flag = CanData(base[0], bytes(dat), base[2])
    for request in (tr.TURN_LEFT, tr.TURN_RIGHT):
      msg = tr.with_turn_request(with_flag, request)
      self.assertEqual(len(msg[1]), 8)
      self.assertEqual(field(msg[1]), request)
      self.assertEqual(msg[1][tr.TURN_REQUEST_BYTE] & 0x01, 0x01)
      self.assertEqual(int.from_bytes(msg[1], "big") ^ int.from_bytes(with_flag[1], "big"),
                       request << (8 * (7 - tr.TURN_REQUEST_BYTE) + tr.TURN_REQUEST_SHIFT))


class TestTheTruckSendsIt(unittest.TestCase):
  """The truck's own interface and car controller, every frame through the compiled panda safety."""

  def _lka(self, **blinkers):
    drive = Drive(fw_answers(STRATEGY, DATA_FILE))
    try:
      for _ in range(STEPS_BEFORE):
        drive.step(False)
      drive.sent.clear()
      for _ in range(100):
        drive.step(True, **blinkers)
      return [(dat, ok) for addr, dat, bus, ok in drive.sent if addr == MSG_Lane_Assist_Data1]
    finally:
      drive.close()

  def test_left_and_right_go_out_and_the_panda_accepts_them(self):
    for blinkers, request in (({"left_blinker": True}, tr.TURN_LEFT), ({"right_blinker": True}, tr.TURN_RIGHT)):
      frames = self._lka(**blinkers)
      self.assertGreater(len(frames), 30, blinkers)  # 33 Hz
      self.assertTrue(all(field(dat) == request and ok for dat, ok in frames), blinkers)

  def test_no_lane_change_no_request(self):
    frames = self._lka()
    self.assertTrue(frames)
    self.assertTrue(all(field(dat) == tr.TURN_NONE and ok for dat, ok in frames))


class TestTheLightningSendsIt(unittest.TestCase):
  """The Lightning's own interface and car controller (8-byte camera frames, no steering module answer: comma's
  controller), every frame through the compiled panda safety in its CAN FD mode."""

  def _lka(self, **blinkers):
    drive = Drive(fw_answers(None, None), car=CAR.FORD_F_150_LIGHTNING_MK1, camera_msg_len=8)
    try:
      self.assertFalse(drive.CP.dashcamOnly)
      self.assertFalse(drive.CP.flags & FordFlags.TRON)
      for _ in range(STEPS_BEFORE):
        drive.step(False)
      drive.sent.clear()
      for _ in range(100):
        drive.step(True, **blinkers)
      return [(dat, ok) for addr, dat, bus, ok in drive.sent if addr == MSG_Lane_Assist_Data1]
    finally:
      drive.close()

  def test_left_and_right_go_out_and_the_panda_accepts_them(self):
    for blinkers, request in (({"left_blinker": True}, tr.TURN_LEFT), ({"right_blinker": True}, tr.TURN_RIGHT)):
      frames = self._lka(**blinkers)
      self.assertGreater(len(frames), 30, blinkers)  # 33 Hz
      self.assertTrue(all(len(dat) == 8 and field(dat) == request and ok for dat, ok in frames), blinkers)

  def test_no_lane_change_no_request(self):
    frames = self._lka()
    self.assertTrue(frames)
    self.assertTrue(all(field(dat) == tr.TURN_NONE and ok for dat, ok in frames))


if __name__ == "__main__":
  unittest.main()
