#!/usr/bin/env python3
# BluePilot (bp-full): the trailer-light relay (modes/ford.h ford_trlr_tx_443). With BluePilot's safety-param bit, while the
# turn stalk is held in a forward gear, openpilot may send the camera side the car's own TrailerInfo_FD1 (0x443) with the
# trailer-light bit set and its own APIM_Request_Signals_1_FD1 (0x227) with a trailer length of at most 0.9 m; the car's own
# frames are held from the camera side meanwhile. Without the bit nothing changes.
import unittest
from typing import TYPE_CHECKING
from unittest import mock

import opendbc.safety.tests.common as common
import opendbc.safety.tests.test_ford as ford
from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP
from opendbc.car.ford.values import FordSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import make_msg
from opendbc.safety.tests.libsafety import libsafety_py

FORD_SAFETY_BP_TRAILER_LIGHT = 0x2000

MSG_TrailerInfo_FD1 = 0x443
MSG_APIM_Request_1 = 0x227

# logged on a 2024 F-150 Lightning: no light plugged in, no trailer length (Btt_L_Actl2 126)
INFO = bytes.fromhex("00 00 10 ff fc 00 00 00")
LEN = bytes.fromhex("00 00 fc 00 80 00 fc 40")
LEN_09 = bytes.fromhex("00 00 fc 00 80 00 12 40")  # a SYNC trailer profile's 0.9 m

LEFT, RIGHT, NEUTRAL = 1, 2, 0
PARK, REVERSE, NEUTRAL_GEAR, DRIVE, SPORT, LOW = 0, 1, 2, 3, 4, 5


def lit(info: bytes) -> bytes:
  return bytes([info[0] | 0x80]) + info[1:]


def with_length(frame: bytes, length: int) -> bytes:
  return frame[:6] + bytes([(length << 1) | (frame[6] & 1)]) + frame[7:]


if TYPE_CHECKING:
  _Base = ford.TestFordSafetyBase
else:
  _Base = object


class TrailerLightTests(_Base):
  """The relay's rules, mixed into a configuration with the bit"""

  def setUp(self):
    super().setUp()
    self.now = 1_000_000
    self._set_time(self.now)

  def _set_time(self, us: int):
    self.now = us
    self.safety.set_timer(us)

  def _advance(self, us: int):
    self._set_time(self.now + us)

  def _stalk(self, side: int):
    return self._rx(self.packer.make_can_msg_safety("Steering_Data_FD1", 0, {"TurnLghtSwtch_D_Stat": side}))

  def _gear(self, gear: int):
    return self._rx(self.packer.make_can_msg_safety("Gear_Shift_by_Wire_FD1", 0, {"TrnRng_D_RqGsm": gear}))

  def _car(self, info: bytes = INFO, length: bytes = LEN):
    self.assertTrue(self._rx(make_msg(0, MSG_TrailerInfo_FD1, dat=info)))
    self.assertTrue(self._rx(make_msg(0, MSG_APIM_Request_1, dat=length)))

  def _send_info(self, dat: bytes) -> bool:
    return self._tx(make_msg(2, MSG_TrailerInfo_FD1, dat=dat))

  def _send_len(self, dat: bytes) -> bool:
    return self._tx(make_msg(2, MSG_APIM_Request_1, dat=dat))

  def _ready(self, side: int = LEFT, gear: int = DRIVE):
    self._car()
    self._gear(gear)
    self._stalk(side)

  def _ignore_frequency_check_msgs(self):
    # both come at 1 Hz and on change, like 0x417: comma's minimum rate is not asked of them
    return [make_msg(0, MSG_TrailerInfo_FD1, dat=INFO), make_msg(0, MSG_APIM_Request_1, dat=LEN)]

  def test_rx_reads_only_signal_bits(self):
    # The relay keeps the car's whole 0x443 and 0x227 on purpose: a copy openpilot sends must equal them byte for byte,
    # the bits outside the DBC's signals included. Those two stores are the only state taken from outside the signals,
    # and only ever compared against a copy: the generic check runs with just them masked (test_relay_stores_whole_frame
    # checks what they hold)
    ffi = libsafety_py.ffi
    stores = [(ffi.offsetof("SafetyState", name), 8) for name in ("ford_trlr_info", "ford_trlr_len")]
    real_state_buffer = common.state_buffer

    def masked_state_buffer(name):
      buf = bytearray(real_state_buffer(name)[:])
      for offset, size in stores:
        buf[offset:offset + size] = bytes(size)
      return bytes(buf)

    with mock.patch.object(common, "state_buffer", masked_state_buffer):
      super().test_rx_reads_only_signal_bits()

  def test_relay_stores_whole_frame(self):
    for frame in (INFO, bytes(range(1, 9)), b"\xff" * 8):
      self._rx(make_msg(0, MSG_TrailerInfo_FD1, dat=frame))
      self._rx(make_msg(0, MSG_APIM_Request_1, dat=frame[::-1]))
      for copy in (self.safety.safety_a, self.safety.safety_b):
        self.assertEqual(frame, bytes(copy.state.ford_trlr_info))
        self.assertEqual(frame[::-1], bytes(copy.state.ford_trlr_len))

  def _info_held(self) -> bool:
    return self.safety.safety_fwd_hook(0, MSG_TrailerInfo_FD1) == -1

  def _len_held(self) -> bool:
    return self.safety.safety_fwd_hook(0, MSG_APIM_Request_1) == -1

  def test_trailer_light_rx_checks(self):
    cfg = self.safety.safety_a.setup.current_safety_config
    addrs = {cfg.rx_checks[i].msg[0].addr for i in range(cfg.rx_checks_len)}
    self.assertTrue({MSG_TrailerInfo_FD1, MSG_APIM_Request_1, 0x5A} <= addrs)

  def test_trailer_light_rx_checks_each_lateral_check(self):
    # beside the stock check, BluePilot's own lateral with its pinion source (0x07E), and firmware control (0x077)
    pinion = FordSafetyFlagsSP.BP_LATERAL | FordSafetyFlagsSP.STEER_ANGLE_CURVATURE | (1 << FordSafetyFlagsSP.PINION_GEOMETRY_SHIFT)
    for param_sp, extra in ((0, None), (int(FordSafetyFlagsSP.BP_LATERAL), None), (int(pinion), 0x7E),
                            (int(FordSafetyFlagsSP.BP_FIRMWARE), 0x77)):
      with self.subTest(param_sp=param_sp):
        self.safety.set_current_safety_param_sp(param_sp)
        self.safety.set_safety_hooks(CarParams.SafetyModel.ford, self.SAFETY_PARAM & ~FORD_SAFETY_BP_TRAILER_LIGHT)
        without = self.safety.get_rx_checks_len()
        self.safety.set_safety_hooks(CarParams.SafetyModel.ford, self.SAFETY_PARAM)
        cfg = self.safety.safety_a.setup.current_safety_config
        self.assertEqual(without + 3, cfg.rx_checks_len)  # the same list and exactly the relay's three
        addrs = [cfg.rx_checks[i].msg[0].addr for i in range(cfg.rx_checks_len)]
        self.assertEqual(addrs[-3:], [MSG_TrailerInfo_FD1, MSG_APIM_Request_1, 0x5A])
        if extra is not None:
          self.assertEqual(1, addrs.count(extra))  # the variant's own check, once

  def test_other_byte0_fields_pass(self):
    # the car's other trailer fields in byte 0 (stop lamp out, battery charge) are kept as they are, lit or not
    info = bytes([0x05]) + INFO[1:]
    self._car(info=info)
    self._gear(DRIVE)
    self._stalk(NEUTRAL)
    self.assertTrue(self._send_info(info))
    self.assertFalse(self._info_held())
    self._stalk(LEFT)
    self.assertTrue(self._send_info(lit(info)))
    self.assertTrue(self._info_held())

  def test_bytes_past_length_ignored(self):
    # the packet's buffer past its 8 bytes is never read
    self._ready()
    for addr, dat in ((MSG_TrailerInfo_FD1, lit(INFO)), (MSG_APIM_Request_1, with_length(LEN, 0))):
      self.assertTrue(self._tx(libsafety_py.make_CANPacket(addr, 2, dat, 0xFF)))

  def test_lit_copy_each_side_and_forward_gear(self):
    for side in (LEFT, RIGHT):
      for gear in (DRIVE, SPORT, LOW):
        with self.subTest(side=side, gear=gear):
          self._reset_safety_hooks()
          self._set_time(1_000_000)
          self._ready(side, gear)
          self.assertTrue(self._send_info(lit(INFO)))
          self.assertTrue(self._info_held())

  def test_no_lit_copy_without_signal(self):
    self._ready(NEUTRAL)
    self.assertFalse(self._send_info(lit(INFO)))
    self.assertFalse(self._send_len(with_length(LEN, 0)))
    self.assertFalse(self._info_held())

  def test_no_lit_copy_outside_forward_gears(self):
    for gear in (PARK, REVERSE, NEUTRAL_GEAR, 6, 14, 15):
      with self.subTest(gear=gear):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self._ready(LEFT, gear)
        self.assertFalse(self._send_info(lit(INFO)))
        self.assertFalse(self._send_len(with_length(LEN, 0)))

  def test_no_lit_copy_before_gear_seen(self):
    self._car()
    self._stalk(LEFT)
    self.assertFalse(self._send_info(lit(INFO)))

  def test_stale_inputs(self):
    # the stalk and the gear must each be under 300 ms old
    self._ready()
    self._advance(300_001)
    self._car()
    self._gear(DRIVE)
    self.assertFalse(self._send_info(lit(INFO)))  # stalk stale
    self._stalk(LEFT)
    self._advance(300_001)
    self._car()
    self._stalk(LEFT)
    self.assertFalse(self._send_info(lit(INFO)))  # gear stale
    self._gear(DRIVE)
    self.assertTrue(self._send_info(lit(INFO)))

  def test_source_must_be_fresh(self):
    self._ready()
    self._advance(1_500_001)
    self._gear(DRIVE)
    self._stalk(LEFT)
    self.assertFalse(self._send_info(lit(INFO)))
    self.assertFalse(self._send_info(INFO))
    self.assertFalse(self._send_len(with_length(LEN, 0)))
    self.assertFalse(self._send_len(LEN))
    self._car()
    self.assertTrue(self._send_info(lit(INFO)))

  def test_never_before_a_source(self):
    self._gear(DRIVE)
    self._stalk(LEFT)
    self.assertFalse(self._send_info(lit(INFO)))
    self.assertFalse(self._send_info(INFO))
    self.assertFalse(self._send_len(with_length(LEN, 0)))

  def test_exact_copy_only(self):
    self._ready()
    for byte in range(8):
      for bit in range(8):
        if byte == 0 and bit == 7:
          continue
        changed = bytearray(lit(INFO))
        changed[byte] ^= 1 << bit
        with self.subTest(byte=byte, bit=bit):
          self.assertFalse(self._send_info(bytes(changed)))

  def test_length_copy_only(self):
    self._ready()
    for byte in range(8):
      for bit in range(8):
        if byte == 6 and bit >= 1:
          continue
        changed = bytearray(with_length(LEN, 0))
        changed[byte] ^= 1 << bit
        with self.subTest(byte=byte, bit=bit):
          self.assertFalse(self._send_len(bytes(changed)))

  def test_length_range(self):
    for length in range(128):
      with self.subTest(length=length):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self._ready()
        allowed = length <= 9 or length == 126  # 0-0.9 m, or the car's own no-length
        self.assertEqual(allowed, self._send_len(with_length(LEN, length)))

  def test_real_light_plugged_in(self):
    # the car says a light is plugged in: the relay never changes or holds anything
    self._car(info=lit(INFO))
    self._gear(DRIVE)
    self._stalk(LEFT)
    self.assertFalse(self._send_info(lit(INFO)))
    self.assertFalse(self._send_info(INFO))
    self.assertFalse(self._info_held())

  def test_car_length_kept(self):
    # a SYNC trailer profile's own length passes through: no changed or unchanged copy
    self._car(length=LEN_09)
    self._gear(DRIVE)
    self._stalk(LEFT)
    self.assertFalse(self._send_len(with_length(LEN_09, 0)))
    self.assertFalse(self._send_len(LEN_09))
    self.assertTrue(self._send_info(lit(INFO)))  # the light still may
    self.assertFalse(self._len_held())

  def test_unchanged_copy_always_allowed_when_fresh(self):
    self._car()
    self.assertTrue(self._send_info(INFO))
    self.assertTrue(self._send_len(LEN))

  def test_hold_and_release_on_stalk(self):
    self._ready()
    self.assertFalse(self._info_held())
    self.assertFalse(self._len_held())
    self.assertTrue(self._send_len(with_length(LEN, 0)))
    self.assertTrue(self._len_held())
    self.assertFalse(self._info_held())
    self.assertTrue(self._send_info(lit(INFO)))
    self.assertTrue(self._info_held())
    self._stalk(NEUTRAL)
    self.assertFalse(self._info_held())
    self.assertFalse(self._len_held())
    self.assertTrue(self._send_info(INFO))
    self.assertTrue(self._send_len(LEN))

  def test_unchanged_copy_ends_hold(self):
    self._ready()
    self.assertTrue(self._send_info(lit(INFO)))
    self.assertTrue(self._send_info(INFO))
    self.assertFalse(self._info_held())

  def test_hold_expires_without_copies(self):
    self._ready()
    self.assertTrue(self._send_info(lit(INFO)))
    self.assertTrue(self._send_len(with_length(LEN, 0)))
    self._advance(1_199_000)
    self._stalk(LEFT)
    self.assertTrue(self._info_held())
    self.assertTrue(self._len_held())
    self._advance(1_000)
    self._stalk(LEFT)
    self.assertFalse(self._info_held())
    self.assertFalse(self._len_held())

  def test_hold_ends_when_stalk_goes_stale(self):
    self._ready()
    self.assertTrue(self._send_info(lit(INFO)))
    self._advance(300_001)
    self._car()
    self.assertFalse(self._info_held())

  def test_copies_spaced(self):
    self._ready()
    self.assertTrue(self._send_info(lit(INFO)))
    self.assertTrue(self._send_len(with_length(LEN, 0)))
    self._advance(99_999)
    self._stalk(LEFT)
    self.assertFalse(self._send_info(lit(INFO)))
    self.assertFalse(self._send_len(with_length(LEN, 0)))
    self._advance(1)
    self._stalk(LEFT)
    self.assertTrue(self._send_info(lit(INFO)))
    self.assertTrue(self._send_len(with_length(LEN, 0)))

  def test_one_minute_per_signal(self):
    self._ready()
    start = self.now
    while self.now + 500_000 - start < 60_000_000:
      self._advance(500_000)
      self._car()
      self._gear(DRIVE)
      self._stalk(LEFT)
      self.assertTrue(self._send_info(lit(INFO)), self.now - start)
    self._set_time(start + 60_000_000)
    self._car()
    self._gear(DRIVE)
    self._stalk(LEFT)
    self.assertFalse(self._send_info(lit(INFO)))
    self.assertFalse(self._send_len(with_length(LEN, 0)))
    # a new signal starts a new minute
    self._stalk(NEUTRAL)
    self._advance(100_000)
    self._gear(DRIVE)
    self._stalk(RIGHT)
    self.assertTrue(self._send_info(lit(INFO)))

  def test_side_change_keeps_signal(self):
    self._ready(LEFT)
    self.assertTrue(self._send_info(lit(INFO)))
    self._stalk(RIGHT)
    self.assertTrue(self._info_held())

  def test_other_traffic_unaffected(self):
    self._ready()
    self.assertTrue(self._send_info(lit(INFO)))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x415))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x443))


class TestFordCANFDTrailerLightSafety(TrailerLightTests, ford.TestFordCANFDStockSafety):
  SAFETY_PARAM = FordSafetyFlags.CANFD | FORD_SAFETY_BP_TRAILER_LIGHT
  TX_MSGS = ford.TestFordCANFDStockSafety.TX_MSGS + [[MSG_APIM_Request_1, 2], [MSG_TrailerInfo_FD1, 2]]


class TestFordCANFDLongitudinalTrailerLightSafety(TrailerLightTests, ford.TestFordCANFDLongitudinalSafety):
  SAFETY_PARAM = FordSafetyFlags.LONG_CONTROL | FordSafetyFlags.CANFD | FORD_SAFETY_BP_TRAILER_LIGHT
  TX_MSGS = ford.TestFordCANFDLongitudinalSafety.TX_MSGS + [[MSG_APIM_Request_1, 2], [MSG_TrailerInfo_FD1, 2]]


class TestFordCANFDWithoutTrailerLightBit(ford.TestFordCANFDStockSafety):
  def test_no_relay_without_bit(self):
    self.safety.set_timer(1_000_000)
    rx_checks = self.safety.get_rx_checks_len()
    for msg in (make_msg(0, MSG_TrailerInfo_FD1, dat=INFO), make_msg(0, MSG_APIM_Request_1, dat=LEN)):
      self._rx(msg)
    self._rx(self.packer.make_can_msg_safety("Gear_Shift_by_Wire_FD1", 0, {"TrnRng_D_RqGsm": DRIVE}))
    self._rx(self.packer.make_can_msg_safety("Steering_Data_FD1", 0, {"TurnLghtSwtch_D_Stat": LEFT}))
    for dat in (INFO, lit(INFO)):
      self.assertFalse(self._tx(make_msg(2, MSG_TrailerInfo_FD1, dat=dat)))
    for dat in (LEN, with_length(LEN, 0)):
      self.assertFalse(self._tx(make_msg(2, MSG_APIM_Request_1, dat=dat)))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, MSG_TrailerInfo_FD1))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, MSG_APIM_Request_1))
    self.assertEqual(rx_checks, self.safety.get_rx_checks_len())


class TestFordTrailerLightBitIgnored(unittest.TestCase):
  """The bit does nothing on the 16-byte Fords (TRON) or on CAN Fords: no relay RX checks, nothing allowed"""

  def test_bit_ignored(self):
    from opendbc.safety.tests.libsafety import libsafety_py
    safety = libsafety_py.libsafety
    for base in (FordSafetyFlags.CANFD | FordSafetyFlags.TRON, 0):
      with self.subTest(base=base):
        safety.set_safety_hooks(CarParams.SafetyModel.ford, base)
        without = safety.get_rx_checks_len()
        safety.set_safety_hooks(CarParams.SafetyModel.ford, base | FORD_SAFETY_BP_TRAILER_LIGHT)
        safety.init_tests()
        self.assertEqual(without, safety.get_rx_checks_len())
        self.assertFalse(safety.safety_a.setup.ford_trailer_light)
        self.assertFalse(safety.safety_b.setup.ford_trailer_light)


if __name__ == "__main__":
  unittest.main()
