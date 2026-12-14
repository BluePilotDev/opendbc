"""BluePilot (bp-full): the turn request in Lane_Assist_Data1 (sunnypilot/car/ford/bluepilot/turn_request.py)."""
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker
from opendbc.car.ford.fordcan import CanBus, create_lka_msg
from opendbc.car.ford.values import FordFlags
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
  TRON = NS(flags=FordFlags.CANFD | FordFlags.TRON)

  def test_follows_the_lane_change_blinker(self):
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True), cc_sp()), tr.TURN_LEFT)
    self.assertEqual(tr.turn_request(self.TRON, cc(right=True), cc_sp()), tr.TURN_RIGHT)
    self.assertEqual(tr.turn_request(self.TRON, cc(), cc_sp()), tr.TURN_NONE)
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True, right=True), cc_sp()), tr.TURN_NONE)

  def test_only_while_openpilot_steers(self):
    self.assertEqual(tr.turn_request(self.TRON, cc(left=True, lat=False), cc_sp()), tr.TURN_NONE)

  def test_only_on_tron(self):
    for flags in (FordFlags.CANFD, FordFlags(0)):
      self.assertEqual(tr.turn_request(NS(flags=flags), cc(left=True), cc_sp()), tr.TURN_NONE, flags)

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


if __name__ == "__main__":
  unittest.main()
