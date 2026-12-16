"""BluePilot (bp-full): the trailer-light relay, sunnypilot/car/ford/bluepilot/trailer_light.py.

The closed-loop tests run the car code against the panda's own safety (libsafety, safety/modes/ford.h): every frame the
car code sends must be one the panda allows, and every frame the panda holds from the camera side must be replaced."""
import unittest
from types import SimpleNamespace as NS

from opendbc.car import structs
from opendbc.car.ford.values import CAR, FordFlags, FordSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.ford.bluepilot.trailer_light import (APIM_REQUEST_1, FORD_SAFETY_BP_TRAILER_LIGHT, LEN_MAX, MAX_SIGNAL_FRAMES,
                                                                 TRAILER_INFO, TrailerLight, TrailerLightFrames,
                                                                 apply_trailer_light_safety_param, with_length, with_light)

GearShifter = structs.CarState.GearShifter
CAN = NS(main=0, camera=2)
# the car's own frames, no light plugged in (Lightning, 2025 logs): 0x443 in drive, 0x227 with no trailer length
INFO = bytes.fromhex("000010fffc000000")
LEN = bytes.fromhex("0000fc008000fc40")
CANFD = int(FordFlags.CANFD)
STEERING_DATA = 0x083
GEAR_SHIFT = 0x05A
GEAR_CODES = {GearShifter.park: 0, GearShifter.reverse: 1, GearShifter.neutral: 2, GearShifter.drive: 3}


def make_CP(bit=True, car=CAR.FORD_F_150_LIGHTNING_MK1):
  CP = CarParams(brand="ford", carFingerprint=car, flags=CANFD, safetyConfigs=[CarParams.SafetyConfig()])
  if bit:
    CP.safetyConfigs[-1].safetyParam |= FORD_SAFETY_BP_TRAILER_LIGHT
  return CP


def params(on=True, length=None):
  out = [NS(key="BPTrailerLightSideView", value=b"1" if on else b"0")]
  if length is not None:
    out.append(NS(key="BPTrailerLightLength", value=str(length).encode()))
  return NS(params=out)


class Car:
  """The car code's side: raw frames in, the controller's sends out."""

  def __init__(self, CP):
    self.frames = TrailerLightFrames(CP, CAN.main)
    self.relay = TrailerLight(CP)
    self.frame = 0
    self.left = self.right = False
    self.gear = GearShifter.drive

  def CS(self):
    return NS(bp=NS(trailer_light=self.frames),
              out=NS(leftBlinker=self.left, rightBlinker=self.right, gearShifter=self.gear))

  def observe(self, nanos, frames):
    self.frames.observe([(nanos, frames)])

  def step(self, CC_SP):
    sends = self.relay.update(CC_SP, self.CS(), CAN, self.frame)
    self.frame += 1
    return sends


class TestHelpers(unittest.TestCase):
  def test_light_and_length(self):
    self.assertEqual(with_light(INFO)[0], 0x80)
    self.assertEqual(with_light(INFO)[1:], INFO[1:])
    for length in range(LEN_MAX + 1):
      out = with_length(LEN, length)
      self.assertEqual(out[6] >> 1, length)
      self.assertEqual(out[6] & 1, LEN[6] & 1)
      self.assertEqual(out[:6] + out[7:], LEN[:6] + LEN[7:])
    self.assertEqual(with_length(bytes(6) + b"\x01\x00", 0)[6], 1)  # the low bit is kept


class TestStartupBit(unittest.TestCase):
  def bit(self, params_dict, flags=CANFD, brand="ford", car=CAR.FORD_F_150_LIGHTNING_MK1):
    CP = CarParams(brand=brand, carFingerprint=car, flags=flags, safetyConfigs=[CarParams.SafetyConfig()])
    apply_trailer_light_safety_param(CP, params_dict)
    return bool(CP.safetyConfigs[-1].safetyParam & FORD_SAFETY_BP_TRAILER_LIGHT)

  def test_on(self):
    for on in (True, 1, b"1", "1"):
      self.assertTrue(self.bit({"BPTrailerLightSideView": on}))

  def test_off(self):
    for on in (None, False, 0, b"0", "0", b""):
      self.assertFalse(self.bit({} if on is None else {"BPTrailerLightSideView": on}))

  def test_only_the_lightning(self):
    on = {"BPTrailerLightSideView": True}
    self.assertFalse(self.bit(on, car=CAR.FORD_F_150_MK14))
    self.assertFalse(self.bit(on, car=CAR.FORD_MUSTANG_MACH_E_MK1))
    self.assertFalse(self.bit(on, flags=0))
    self.assertFalse(self.bit(on, flags=CANFD | int(FordFlags.TRON)))
    self.assertFalse(self.bit(on, brand="toyota"))


class TestRelay(unittest.TestCase):
  def setUp(self):
    self.car = Car(make_CP())
    self.nanos = 1_000_000_000
    self.car.observe(self.nanos, [(TRAILER_INFO, INFO, 0), (APIM_REQUEST_1, LEN, 0)])

  def run_frames(self, n, CC_SP=None):
    out = []
    for _ in range(n):
      out.append(self.car.step(params() if CC_SP is None else CC_SP))
    return out

  def test_nothing_without_signal(self):
    self.assertEqual(sum(self.run_frames(50), []), [])

  def test_length_then_light(self):
    self.car.left = True
    sends = self.run_frames(20, params(length=3))
    self.assertEqual(sends[0], [(APIM_REQUEST_1, with_length(LEN, 3), 2)])
    first_light = next(i for i, s in enumerate(sends) if any(a == TRAILER_INFO for a, _, _ in s))
    self.assertEqual(first_light, 10)
    self.assertEqual(sends[first_light], [(TRAILER_INFO, with_light(INFO), 2)])

  def test_default_length_zero(self):
    self.car.right = True
    self.assertEqual(self.run_frames(1)[0][0][1][6] >> 1, 0)

  def test_length_clamped(self):
    for asked, sent in ((-3, 0), (12, LEN_MAX), (126, LEN_MAX), ("x", 0)):
      self.setUp()
      self.car.left = True
      self.assertEqual(self.run_frames(1, params(length=asked))[0][0][1][6] >> 1, sent, asked)

  def test_release_restores_light_first(self):
    self.car.left = True
    self.run_frames(20)
    self.car.left = False
    self.assertEqual(self.run_frames(1)[0], [(TRAILER_INFO, INFO, 2), (APIM_REQUEST_1, LEN, 2)])
    self.assertEqual(sum(self.run_frames(30), []), [])

  def test_setting_off_or_gear(self):
    self.car.left = True
    self.assertEqual(sum(self.run_frames(20, params(on=False)), []), [])
    for gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral):
      self.car.gear = gear
      self.assertEqual(sum(self.run_frames(20), []), [])

  def test_hazards_send_nothing(self):
    self.car.left = self.car.right = True
    self.assertEqual(sum(self.run_frames(20), []), [])

  def test_real_light_or_length_left_alone(self):
    self.car.observe(self.nanos + 1, [(TRAILER_INFO, with_light(INFO), 0), (APIM_REQUEST_1, with_length(LEN, 9), 0)])
    self.car.left = True
    self.assertEqual(sum(self.run_frames(30), []), [])
    # a length of the car's own (a trailer profile) with no light: the light only, the length kept
    self.car.observe(self.nanos + 2, [(TRAILER_INFO, INFO, 0)])
    self.assertEqual({a for a, _, _ in sum(self.run_frames(5), [])}, {TRAILER_INFO})

  def test_stale_source_stops(self):
    self.car.left = True
    self.run_frames(20)
    self.car.frames.now_nanos = self.nanos + 1_500_000_000
    self.assertEqual(sum(self.run_frames(20), []), [])

  def test_stops_after_a_minute(self):
    self.car.left = True
    for i in range(MAX_SIGNAL_FRAMES + 200):
      if i % 100 == 0:
        self.nanos += 1_000_000_000
        self.car.observe(self.nanos, [(TRAILER_INFO, INFO, 0), (APIM_REQUEST_1, LEN, 0)])
      sends = self.car.step(params())
      if i == MAX_SIGNAL_FRAMES:  # the car's own frames go back
        self.assertEqual(sends, [(TRAILER_INFO, INFO, 2), (APIM_REQUEST_1, LEN, 2)])
      elif i > MAX_SIGNAL_FRAMES:
        self.assertEqual(sends, [])

  def test_off_without_bit(self):
    car = Car(make_CP(bit=False))
    car.observe(1, [(TRAILER_INFO, INFO, 0), (APIM_REQUEST_1, LEN, 0)])
    car.left = True
    self.assertEqual(sum((car.step(params()) for _ in range(30)), []), [])

  def test_other_buses_ignored(self):
    car = Car(make_CP())
    car.observe(1, [(TRAILER_INFO, INFO, 2), (APIM_REQUEST_1, LEN, 130), (TRAILER_INFO, INFO[:7], 0)])
    car.left = True
    self.assertEqual(sum((car.step(params()) for _ in range(30)), []), [])


class TestClosedLoopWithPanda(unittest.TestCase):
  """The car code and the panda at 100 Hz: the car's frames reach both, every send goes through the panda's tx hook and
  what the camera side sees is followed, so a car-code change the panda would refuse fails here."""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.ford, int(FordSafetyFlags.CANFD) | FORD_SAFETY_BP_TRAILER_LIGHT)
    self.assertTrue(self.safety.safety_a.setup.ford_trailer_light)
    self.safety.init_tests()
    self.car = Car(make_CP())
    self.us = 1_000_000
    self.camera = {}  # what the camera side last got: address -> bytes

  def car_frame(self, addr, dat):
    self.assertTrue(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, 0, dat)))
    if self.safety.safety_fwd_hook(0, addr) != -1:
      self.camera[addr] = dat
    self.car.observe(self.us * 1000, [(addr, dat, 0)])

  def tick(self, CC_SP=None):
    self.safety.set_timer(self.us)
    if self.car.frame % 100 == 0:
      self.car_frame(TRAILER_INFO, INFO)
      self.car_frame(APIM_REQUEST_1, LEN)
    if self.car.frame % 10 == 0:
      self.car_frame(GEAR_SHIFT, bytes(6) + bytes([GEAR_CODES[self.car.gear]]) + bytes(1))
    stalk = 1 if self.car.left else 2 if self.car.right else 0
    self.car_frame(STEERING_DATA, bytes([stalk << 4]) + bytes(7))
    for addr, dat, bus in self.car.step(params(length=0) if CC_SP is None else CC_SP):
      self.assertEqual(bus, 2)
      self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), f"{self.car.frame} {addr:#x} {dat.hex()}")
      self.camera[addr] = dat
    self.us += 10_000

  def lit(self):
    return bool(self.camera.get(TRAILER_INFO, b"\x00")[0] & 0x80)

  def test_drive_with_signals(self):
    lit = []
    for i in range(3000):
      self.car.left = 200 <= i < 900     # 7 s
      self.car.right = 1500 <= i < 1530  # a tap
      self.tick()
      lit.append(self.lit())
    # shown within ~150 ms of the stalk and steadily while held, gone at once when it returns
    self.assertTrue(all(lit[215:900]))
    self.assertFalse(any(lit[:200]))
    self.assertFalse(any(lit[900:1500]))
    self.assertTrue(all(lit[1515:1530]))
    self.assertFalse(any(lit[1530:]))
    self.assertEqual(self.camera[APIM_REQUEST_1], LEN)

  def test_length_while_lit(self):
    self.car.left = True
    for _ in range(300):
      self.tick()
      if self.lit():
        self.assertEqual(self.camera[APIM_REQUEST_1][6] >> 1, 0)

  def test_gear_change_mid_signal(self):
    self.car.left = True
    for i in range(600):
      self.car.gear = GearShifter.reverse if 300 <= i < 400 else GearShifter.drive
      self.tick()
      if 320 <= i < 400:
        self.assertFalse(self.lit())


if __name__ == "__main__":
  unittest.main()
