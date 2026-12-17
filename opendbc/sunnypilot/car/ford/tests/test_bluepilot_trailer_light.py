"""BluePilot (bp-full): the trailer-light relay, sunnypilot/car/ford/bluepilot/trailer_light.py.

The closed-loop tests run the car code against the panda's own safety (libsafety, safety/modes/ford.h), with every frame
the car code sends reaching the panda a random 0-30 ms late: the panda must allow every one (no copy is ever refused),
and what the camera side sees must follow the session."""
import random
import unittest
from types import SimpleNamespace as NS

from opendbc.car import structs
from opendbc.car.ford.values import CAR, FordFlags, FordSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.ford.bluepilot.trailer_light import (APIM_REQUEST_1, FORD_SAFETY_BP_TRAILER_LIGHT, MIN_GAP_FRAMES,
                                                                 TRAILER_INFO, TRAILER_LENGTH, TRAILER_LIGHT_CARS, TrailerLight,
                                                                 TrailerLightFrames,
                                                                 apply_trailer_light_safety_param, with_length, with_light)

GearShifter = structs.CarState.GearShifter
CAN = NS(main=0, camera=2)
# the car's own frames, no light plugged in (logged on an F-150 Lightning): 0x443 in drive, 0x227 with no trailer length
INFO = bytes.fromhex("000010fffc000000")
INFO_PARK = bytes.fromhex("000000fffc000000")  # byte 2 follows the gear
LEN = bytes.fromhex("0000fc008000fc40")
CANFD = int(FordFlags.CANFD)
STEERING_DATA = 0x083
GEAR_SHIFT = 0x05A
DESIRED_TORQ_BRK = 0x213
GEAR_CODES = {GearShifter.park: 0, GearShifter.reverse: 1, GearShifter.neutral: 2, GearShifter.drive: 3,
              GearShifter.sport: 4, GearShifter.low: 5}
RESTORE = [(TRAILER_INFO, INFO, 2), (APIM_REQUEST_1, LEN, 2)]


def make_CP(bit=True, car=CAR.FORD_F_150_LIGHTNING_MK1):
  CP = CarParams(brand="ford", carFingerprint=car, flags=CANFD, safetyConfigs=[CarParams.SafetyConfig()])
  if bit:
    CP.safetyConfigs[-1].safetyParam |= FORD_SAFETY_BP_TRAILER_LIGHT
  return CP


def params(on=True):
  return NS(params=[NS(key="BPTrailerLightSideView", value=b"1" if on else b"0")])


class Car:
  """The car code's side: raw frames in, the controller's sends out."""

  def __init__(self, CP):
    self.frames = TrailerLightFrames(CP, CAN.main)
    self.relay = TrailerLight(CP)
    self.frame = 0
    self.left = self.right = False
    self.gear = GearShifter.drive
    self.standstill = False

  def CS(self):
    return NS(bp=NS(trailer_light=self.frames),
              out=NS(leftBlinker=self.left, rightBlinker=self.right, gearShifter=self.gear, standstill=self.standstill))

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
    out = with_length(LEN)
    self.assertEqual(out[6] >> 1, TRAILER_LENGTH)
    self.assertEqual(TRAILER_LENGTH, 9)  # 0.9 m: shorter turns blind-spot monitoring off (route 0000006a)
    self.assertEqual(out[6] & 1, LEN[6] & 1)
    self.assertEqual(out[:6] + out[7:], LEN[:6] + LEN[7:])
    self.assertEqual(with_length(bytes(6) + b"\x01\x00")[6], 0x13)  # the low bit is kept


class TestStartupBit(unittest.TestCase):
  def bit(self, params_dict, flags=CANFD, brand="ford", car=CAR.FORD_F_150_LIGHTNING_MK1,
          transmission=CarParams.TransmissionType.automatic):
    CP = CarParams(brand=brand, carFingerprint=car, flags=flags, transmissionType=transmission,
                   safetyConfigs=[CarParams.SafetyConfig()])
    apply_trailer_light_safety_param(CP, params_dict)
    return bool(CP.safetyConfigs[-1].safetyParam & FORD_SAFETY_BP_TRAILER_LIGHT)

  def test_on(self):
    for on in (True, 1, b"1", "1"):
      self.assertTrue(self.bit({"BPTrailerLightSideView": on}))

  def test_off(self):
    for on in (None, False, 0, b"0", "0", b""):
      self.assertFalse(self.bit({} if on is None else {"BPTrailerLightSideView": on}))

  def test_only_fords_that_send_the_frames(self):
    # with the bit, the panda RX-checks 0x443, 0x227 and 0x5A: a Ford without one couldn't engage (no 0x443 from the
    # Mustang Mach-E or the 2023+ Escape in comma's public drive data)
    on = {"BPTrailerLightSideView": True}
    for car in CAR:
      with self.subTest(car=car):
        flags = int(car.config.flags)
        expected = car in TRAILER_LIGHT_CARS and bool(flags & FordFlags.CANFD) and not flags & FordFlags.TRON
        self.assertEqual(self.bit(on, flags=flags, car=car), expected)
    for car in (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1, CAR.FORD_RANGER_MK2):
      self.assertTrue(self.bit(on, flags=int(car.config.flags), car=car))
    for car in (CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_ESCAPE_MK4_5):
      self.assertFalse(self.bit(on, flags=int(car.config.flags), car=car))

  def test_not_a_manual(self):
    # a manual sends no Gear_Shift_by_Wire_FD1 (0x5A), which the panda RX-checks with the bit
    on = {"BPTrailerLightSideView": True}
    self.assertFalse(self.bit(on, car=CAR.FORD_RANGER_MK2, flags=int(CAR.FORD_RANGER_MK2.config.flags),
                              transmission=CarParams.TransmissionType.manual))

  def test_not_other_layouts(self):
    on = {"BPTrailerLightSideView": True}
    self.assertFalse(self.bit(on, flags=0, car=CAR.FORD_EXPLORER_MK6))
    self.assertFalse(self.bit(on, flags=CANFD | int(FordFlags.TRON)))
    self.assertFalse(self.bit(on, brand="toyota"))


class TestRelay(unittest.TestCase):
  def setUp(self):
    self.car = Car(make_CP())
    self.nanos = 1_000_000_000
    self.info = INFO  # the car's own 0x443 that run_frames feeds
    self.feed()

  def feed(self, info=None, length=LEN):
    info = self.info if info is None else info
    self.nanos += 1_000_000_000
    self.car.observe(self.nanos, [(TRAILER_INFO, info, 0), (APIM_REQUEST_1, length, 0)])

  def run_frames(self, n, CC_SP=None, feed=True):
    out = []
    for _ in range(n):
      if feed and self.car.frame % 100 == 0:
        self.feed()
      out.append(self.car.step(params() if CC_SP is None else CC_SP))
    return out

  @staticmethod
  def lit_sent(sends):
    return any(a == TRAILER_INFO and d[0] & 0x80 for s in sends for a, d, _ in s)

  def test_nothing_without_signal(self):
    self.assertEqual(sum(self.run_frames(50), []), [])

  def test_length_then_light(self):
    self.car.left = True
    sends = self.run_frames(20)
    self.assertEqual(sends[0], [(APIM_REQUEST_1, with_length(LEN), 2)])
    first_light = next(i for i, s in enumerate(sends) if any(a == TRAILER_INFO for a, _, _ in s))
    self.assertEqual(first_light, 10)
    self.assertEqual(sends[first_light], [(TRAILER_INFO, with_light(INFO), 2)])

  def test_light_stays_after_signal_while_moving(self):
    self.car.left = True
    self.run_frames(20)
    self.car.left = False
    sends = self.run_frames(1000)  # 10 s on with no signal
    self.assertTrue(all(a != TRAILER_INFO or d[0] & 0x80 for s in sends for a, d, _ in s))  # never the car's own
    self.assertGreaterEqual(sum(1 for s in sends for a, _, _ in s if a == TRAILER_INFO), 10)

  def test_light_goes_when_stopped(self):
    self.car.left = True
    self.run_frames(20)
    self.car.left = False
    self.run_frames(100)
    self.car.standstill = True
    self.assertEqual(self.run_frames(1, feed=False)[0], RESTORE)
    self.assertEqual(sum(self.run_frames(100), []), [])

  def test_held_stalk_at_a_stop_keeps_light(self):
    self.car.standstill = True
    self.car.left = True
    self.assertTrue(self.lit_sent(self.run_frames(20)))
    self.car.left = False
    self.assertEqual(self.run_frames(1, feed=False)[0], RESTORE)

  def test_light_goes_in_park_or_reverse(self):
    for gear in (GearShifter.park, GearShifter.reverse):
      with self.subTest(gear=gear):
        self.setUp()
        self.car.left = True
        self.run_frames(20)
        self.car.gear = gear  # even with the stalk still held
        self.assertEqual(self.run_frames(1, feed=False)[0], RESTORE)
        self.assertEqual(sum(self.run_frames(50), []), [])

  def test_neutral_while_moving_keeps_light(self):
    self.car.left = True
    self.run_frames(20)
    self.car.left = False
    self.car.gear = GearShifter.neutral
    self.assertTrue(self.lit_sent(self.run_frames(200)))

  def test_starts_only_in_forward_gears(self):
    for gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral):
      with self.subTest(gear=gear):
        self.setUp()
        self.car.gear = gear
        self.car.left = True
        self.assertEqual(sum(self.run_frames(30), []), [])

  def test_setting_off(self):
    self.car.left = True
    self.assertEqual(sum(self.run_frames(20, params(on=False)), []), [])

  def test_setting_turned_off_mid_session_restores(self):
    self.car.left = True
    self.run_frames(20)
    self.assertEqual(self.run_frames(1, params(on=False), feed=False)[0], RESTORE)

  def test_hazards_start_nothing(self):
    self.car.left = self.car.right = True
    self.assertEqual(sum(self.run_frames(20), []), [])

  def test_copies_spaced(self):
    self.car.left = True
    last: dict[int, int] = {}
    for i, s in enumerate(self.run_frames(500)):
      for a, _, _ in s:
        if a in last:
          self.assertGreaterEqual(i - last[a], MIN_GAP_FRAMES)
        last[a] = i

  def test_real_light_or_length_left_alone(self):
    self.feed(with_light(INFO), with_length(LEN))
    self.car.left = True
    self.assertEqual(sum(self.run_frames(30, feed=False), []), [])
    # a length of the car's own (a trailer profile) with no light: the light only, the length kept
    self.feed(INFO, with_length(LEN))
    self.assertEqual({a for a, _, _ in sum(self.run_frames(30, feed=False), [])}, {TRAILER_INFO})

  def test_real_light_mid_session_keeps_length(self):
    self.car.left = True
    self.assertTrue(self.lit_sent(self.run_frames(20)))
    self.info = with_light(INFO)  # a real light plugged in while the copies go out
    sends = sum(self.run_frames(300), [])
    self.assertNotIn(TRAILER_INFO, {a for a, _, _ in sends})  # the real light's own frames, not copies
    self.assertGreaterEqual(sends.count((APIM_REQUEST_1, with_length(LEN), 2)), 3)  # the 0.9 m length stays
    self.assertEqual({a for a, _, _ in sends}, {APIM_REQUEST_1})
    self.car.left = False
    self.car.standstill = True
    self.assertEqual(self.run_frames(1, feed=False)[0], [(APIM_REQUEST_1, LEN, 2)])  # the car's own length at the stop
    self.assertEqual(sum(self.run_frames(100), []), [])

  def test_real_light_unplugged_mid_session_copies_resume(self):
    self.car.left = True
    self.run_frames(20)
    self.info = with_light(INFO)
    self.run_frames(200)
    self.info = INFO  # the flaky plug drops out: the copied light is back at once
    sends = self.run_frames(120)
    first = next(i for i, s in enumerate(sends) if (TRAILER_INFO, with_light(INFO), 2) in s)
    self.assertLessEqual(first, 100)

  def test_real_light_before_session_still_left_alone(self):
    self.info = with_light(INFO)
    self.car.left = True
    self.assertEqual(sum(self.run_frames(300), []), [])

  def test_stale_source_stops(self):
    self.car.left = True
    self.run_frames(20, feed=False)
    self.car.frames.now_nanos = self.nanos + 1_500_000_000
    self.assertEqual(sum(self.run_frames(20, feed=False), []), [])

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


class Panda:
  """The panda's safety at 100 Hz, with the car's frames and the car code's sends, each send a random delay late. The
  truck's state (left, right, gear, standstill) reaches both only in its frames, at their rates: the car code reads
  them from the same frames as the panda, after it."""

  def __init__(self, test, seed, max_delay_us=30_000):
    self.test = test
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.ford, int(FordSafetyFlags.CANFD) | FORD_SAFETY_BP_TRAILER_LIGHT)
    self.safety.init_tests()
    test.assertTrue(self.safety.safety_a.setup.ford_trailer_light)
    self.car = Car(make_CP())
    self.rng = random.Random(seed)
    self.max_delay_us = max_delay_us
    self.us = 1_000_000
    self.pending: list[tuple[int, int, bytes]] = []  # (arrival us, addr, dat)
    self.camera: dict[int, bytes] = {}  # what the camera side last got
    self.refused: list[tuple[int, int, str]] = []
    self.info = INFO
    self.left = self.right = self.standstill = False
    self.gear = GearShifter.drive
    self.source_paused = False  # the truck's 0x443 and 0x227 stop coming

  def car_frame(self, addr, dat):
    self.safety.set_timer(self.us)
    self.test.assertTrue(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, 0, dat)))
    if self.safety.safety_fwd_hook(0, addr) != -1:
      self.camera[addr] = dat
    self.car.observe(self.us * 1000, [(addr, dat, 0)])

  def deliver(self, until_us):
    self.pending.sort()
    while self.pending and self.pending[0][0] <= until_us:
      t, addr, dat = self.pending.pop(0)
      self.safety.set_timer(t)
      if self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, 2, dat)):
        self.camera[addr] = dat
      else:
        self.refused.append((t, addr, dat.hex()))

  def tick(self):
    car = self.car
    if car.frame % 100 == 0 and not self.source_paused:
      self.car_frame(TRAILER_INFO, self.info)
      self.car_frame(APIM_REQUEST_1, LEN)
    if car.frame % 10 == 0:  # Gear_Shift_by_Wire_FD1, 10 Hz
      self.car_frame(GEAR_SHIFT, bytes(6) + bytes([GEAR_CODES[self.gear]]) + bytes(1))
      car.gear = self.gear
    if car.frame % 2 == 0:  # DesiredTorqBrk, 50 Hz
      self.car_frame(DESIRED_TORQ_BRK, bytes(3) + bytes([(1 if self.standstill else 0) << 3]) + bytes(4))
      car.standstill = self.standstill
    # Steering_Data_FD1 (the stalk); hazards are another switch, so the stalk stays in neutral
    stalk = 0 if self.left == self.right else 1 if self.left else 2
    self.car_frame(STEERING_DATA, bytes([stalk << 4]) + bytes(7))
    car.left, car.right = self.left, self.right
    for addr, dat, bus in car.step(params()):
      self.test.assertEqual(bus, 2)
      self.pending.append((self.us + self.rng.randrange(self.max_delay_us + 1), addr, dat))
    self.deliver(self.us + 9_999)
    self.us += 10_000

  def lit(self):
    return bool(self.camera.get(TRAILER_INFO, b"\x00")[0] & 0x80)


class TestClosedLoopWithPanda(unittest.TestCase):
  def test_drive_with_signals(self):
    p = Panda(self, 0)
    lit = []
    for i in range(4000):
      p.left = 200 <= i < 400
      p.right = 1500 <= i < 1530      # a tap
      p.standstill = 2500 <= i < 3000  # a stop, then on with no signal
      p.tick()
      lit.append(p.lit())
    self.assertEqual(p.refused, [])
    self.assertFalse(any(lit[:200]))
    self.assertTrue(all(lit[215:2500]))    # on from the signal until the stop, signals or not
    self.assertFalse(any(lit[2510:]))      # off once stopped, and not back without a signal
    self.assertEqual(p.camera[APIM_REQUEST_1], LEN)

  def test_real_light_plugged_in_while_moving(self):
    # the comma's light and length, then a real light: the camera side keeps a light and the 0.9 m length until the stop
    p = Panda(self, 2)
    for i in range(2000):
      p.left = 100 <= i < 200
      if i == 500:
        p.info = with_light(INFO)
      p.standstill = i >= 1500
      p.tick()
      if 115 <= i < 1500:
        self.assertTrue(p.lit(), i)
        self.assertEqual(p.camera[APIM_REQUEST_1], with_length(LEN), i)
      if i >= 1510:
        self.assertEqual(p.camera[APIM_REQUEST_1], LEN, i)
        self.assertEqual(p.camera[TRAILER_INFO], with_light(INFO), i)  # the real light's own
    self.assertEqual(p.refused, [])

  def test_park_and_reverse_end_it(self):
    for gear in (GearShifter.park, GearShifter.reverse):
      with self.subTest(gear=gear):
        p = Panda(self, 1)
        p.left = True
        for i in range(600):
          if i == 300:
            p.standstill = True
            p.gear = gear
          p.tick()
          if 220 <= i < 300:
            self.assertTrue(p.lit())
          if i >= 310:
            self.assertFalse(p.lit())
        self.assertEqual(p.refused, [])

  def test_no_refusals_random_drives(self):
    # many drives of random signals, stops, gear changes, the car's own frame changing, and delays of up to 30 ms:
    # not one copy refused
    moving_gears = (GearShifter.drive, GearShifter.drive, GearShifter.sport, GearShifter.low, GearShifter.neutral)
    lit_ticks = 0
    for seed in range(60):
      with self.subTest(seed=seed):
        p = Panda(self, seed)
        rng = random.Random(1000 + seed)
        state_until = 0
        for i in range(3000):
          if i >= state_until:
            state_until = i + rng.randrange(1, 300)
            choice = rng.random()
            p.left = choice < 0.2
            p.right = 0.2 <= choice < 0.35
            p.standstill = rng.random() < 0.3
            parked = p.standstill and rng.random() < 0.3
            p.gear = rng.choice((GearShifter.park, GearShifter.reverse)) if parked else rng.choice(moving_gears)
            p.info = rng.choice((INFO, INFO, INFO, INFO_PARK, with_light(INFO)))  # a real light, plugged or not
            p.source_paused = rng.random() < 0.1
          p.tick()
          lit_ticks += p.lit()
        p.deliver(p.us + 100_000)
        self.assertEqual(p.refused, [], seed)
    self.assertGreater(lit_ticks, 30_000)  # the drives do light it (about half the time), so a pass means something


class TestBlindSpotGuard(unittest.TestCase):
  """tonesto7 on ford-op/opendbc#133: openpilot reads a lane as clear from the detection alone, which reads clear while
  the truck has blind-spot monitoring off. With the bit set, a side that isn't On reads as occupied, so openpilot holds
  lane changes toward it, and carStateBP says so for the driver's alert."""
  OFF, ON = 1, 2  # SodLeft_D_Stat / SodRight_D_Stat: Trailer_Tow_Off, On

  def harness(self, bit=True, car=CAR.FORD_F_150_LIGHTNING_MK1, publish=True):
    from opendbc.car import Bus
    from opendbc.can import CANPacker
    from opendbc.car.ford.carstate import CarState
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import DBC
    from opendbc.sunnypilot.car.ford.tests.test_bluepilot_carstate import _car_params
    CP = _car_params(car, (0x5A, 0x3A6, 0x3A7))  # an automatic with blind-spot monitoring
    apply_trailer_light_safety_param(CP, {"BPTrailerLightSideView": bit})  # at car init, before the interface (get_car)
    CI = CarInterface(CP, structs.CarParamsSP())
    CS = CI.CS
    assert isinstance(CS, CarState)
    CS.bp.publish_blind_spot_off = publish
    packer = CANPacker(DBC[car][Bus.pt])
    cam = CI.can_parsers[Bus.cam].bus
    state = {"t": 0}

    def update(left=None, right=None):
      """left/right: (status, detection), or None to send nothing for that side."""
      msgs = []
      for side, name, prefix in ((left, "Side_Detect_L_Stat", "Left"), (right, "Side_Detect_R_Stat", "Right")):
        if side is not None:
          msgs.append(packer.make_can_msg(name, cam, {f"Sod{prefix}_D_Stat": side[0], f"SodDetct{prefix}_D_Stat": side[1]}))
      ret = None
      for _ in range(2):  # the parser learns a message read for the first time on the next frame
        state["t"] += 10_000_000
        ret, _ = CI.update([(state["t"], msgs)])
      return ret, CS.bp.car_state_bp
    return update

  def test_monitoring_off_reads_occupied(self):
    update = self.harness()
    ret, bp = update(left=(self.OFF, 0), right=(self.ON, 0))
    self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (True, False))
    self.assertTrue(bp["blindSpotMonitoringOff"])
    ret, bp = update(left=(self.ON, 0), right=(self.OFF, 0))
    self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (False, True))
    self.assertTrue(bp["blindSpotMonitoringOff"])

  def test_every_status_but_on(self):
    for status in (0, 1, 3, 4, 5, 6, 7):  # Off, Trailer_Tow_Off, Disabled, Invalid, NotUsed
      with self.subTest(status=status):
        ret, bp = self.harness()(left=(status, 0), right=(status, 0))
        self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (True, True))
        self.assertTrue(bp["blindSpotMonitoringOff"])

  def test_monitoring_on_reads_detection(self):
    update = self.harness()
    ret, bp = update(left=(self.ON, 0), right=(self.ON, 0))
    self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (False, False))
    self.assertFalse(bp["blindSpotMonitoringOff"])
    ret, _ = update(left=(self.ON, 1), right=(self.ON, 0))  # Alert_On: a vehicle in the left blind spot
    self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (True, False))

  def test_nothing_before_the_first_frame(self):
    ret, bp = self.harness()()
    self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (False, False))
    self.assertFalse(bp["blindSpotMonitoringOff"])

  def test_without_the_bit_unchanged(self):
    ret, bp = self.harness(bit=False)(left=(self.OFF, 0), right=(self.OFF, 0))
    self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (False, False))  # upstream: detection only
    self.assertNotIn("blindSpotMonitoringOff", bp)

  def test_held_back_until_the_host_asks(self):
    # a host whose cereal lacks the field can't publish it; the lane still reads occupied
    ret, bp = self.harness(publish=False)(left=(self.OFF, 0), right=(self.ON, 0))
    self.assertTrue(ret.leftBlindspot)
    self.assertNotIn("blindSpotMonitoringOff", bp)

  def test_every_ford_it_is_offered_on(self):
    for car in TRAILER_LIGHT_CARS:
      with self.subTest(car=car):
        ret, bp = self.harness(car=car)(left=(self.OFF, 0), right=(self.ON, 0))
        self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (True, False))
        self.assertTrue(bp["blindSpotMonitoringOff"])


if __name__ == "__main__":
  unittest.main()
