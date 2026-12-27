"""BluePilot (bp-full): Ford highway following (sunnypilot/car/ford/bluepilot/longitudinal_ext.py)."""
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC, CarControllerParams
from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import FOLLOWING_ACCEL_ROC, LongitudinalExt

MPH = 0.44704


def cc_sp(lead=None, **params):
  lead_ns = NS(**{"status": lead is not None, "dRel": 0.0, "vRel": 0.0, "vLead": 0.0, "aLeadK": 0.0, **(lead or {})})
  return NS(leadOne=lead_ns, params=[NS(key=k, value=v) for k, v in params.items()])


def cs(mph, gas=False, brake=False):
  return NS(out=NS(vEgo=mph * MPH, gasPressed=gas, brakePressed=brake))


def active(demand):
  """CarControl with openpilot longitudinal active and the planner's demand."""
  return NS(longActive=True, actuators=NS(accel=demand))


ONSET = 0.07  # the car controller's brake onset limit per ACC frame (3.5 m/s^3 at 50 Hz), against the last sent


class TestLongitudinalExt(unittest.TestCase):
  def setUp(self):
    self.ext = LongitudinalExt()

  def run_at(self, mph, op_accel, op_gas, lead=None, pitch=0.0, frames=1, **params):
    for _ in range(frames):
      out = self.ext.update(active(op_accel), cc_sp(lead, **params), cs(mph), op_accel, op_gas, pitch)
    return out

  def drive(self, mph, demand, frames, lead=None, last=0.0):
    """As the car controller calls it: the planner's demand, rate limited against the accel sent last frame."""
    out = None
    for _ in range(frames):
      out = self.ext.update(active(demand), cc_sp(lead), cs(mph), max(demand, last - ONSET), CarControllerParams.INACTIVE_GAS, 0.0)
      last = out[0]
    return out

  def test_below_50_mph_is_upstream_accel(self):
    accel, gas, brake, precharge = self.run_at(40, -1.0, CarControllerParams.INACTIVE_GAS)
    self.assertEqual(accel, -1.0)
    self.assertTrue(brake and precharge)

  def test_speed_deadband(self):
    self.run_at(51, 0.5, 0.5)
    self.assertTrue(self.ext.bp_speed_allow)
    self.run_at(47, 0.5, 0.5)
    self.assertTrue(self.ext.bp_speed_allow)  # stays on until below 45
    self.run_at(44, 0.5, 0.5)
    self.assertFalse(self.ext.bp_speed_allow)

  def test_gaining_close_cuts_gas(self):
    lead = dict(dRel=30.0, vRel=-2.0, vLead=28.0)  # 1.2 s at 55 mph, closing
    accel, gas, _, _ = self.run_at(55, 0.3, 0.3, lead)
    self.assertEqual(gas, 0.0)

  def test_gaining_gas_cut_ends_at_1_5_s(self):
    # 55 mph = 24.5872 m/s: 35.65 m is 1.45 s, 36.8808 m exactly 1.5 s, 38.11 m 1.55 s
    self.assertEqual(36.8808 / cs(55).out.vEgo, 1.5)  # else the exact-boundary case goes soft
    for d_rel, expected_gas in ((35.65, 0.0), (36.8808, 0.3), (38.11, 0.3)):
      with self.subTest(d_rel=d_rel):
        self.ext = LongitudinalExt()
        _, gas, _, _ = self.run_at(55, 0.3, 0.3, dict(dRel=d_rel, vRel=-2.0, vLead=28.0))
        self.assertEqual(gas, expected_gas)

  def test_gaining_starts_below_minus_0_1(self):
    # 1.2 s gap: gaining cuts gas to 0, pacing caps it at 0.2
    for v_rel, expected_gas in ((-0.15, 0.0), (-0.1, 0.2)):
      with self.subTest(v_rel=v_rel):
        self.ext = LongitudinalExt()
        _, gas, _, _ = self.run_at(55, 0.3, 0.3, dict(dRel=30.0, vRel=v_rel, vLead=28.0))
        self.assertAlmostEqual(gas, expected_gas)

  def test_pacing_ends_at_plus_0_1(self):
    # 1.2 s gap: pacing caps gas at 0.2, a trailing lead lets it through
    for v_rel, expected_gas in ((0.1, 0.2), (0.15, 0.3)):
      with self.subTest(v_rel=v_rel):
        self.ext = LongitudinalExt()
        _, gas, _, _ = self.run_at(55, 0.3, 0.3, dict(dRel=30.0, vRel=v_rel, vLead=28.0))
        self.assertAlmostEqual(gas, expected_gas)

  def test_pacing_caps_gas(self):
    lead = dict(dRel=50.0, vRel=0.0, vLead=25.0)
    _, gas, _, _ = self.run_at(55, 1.0, 1.0, lead)
    self.assertAlmostEqual(gas, 0.2)

  def test_pacing_downhill_gas_not_below_zero(self):
    # a 5 % downhill (-0.5 m/s^2 from the slope) takes the pacing cap 0.2 + slope below the floor of 0
    lead = dict(dRel=50.0, vRel=0.0, vLead=25.0)
    _, gas, brake, _ = self.run_at(55, 0.3, 0.3, lead, pitch=-0.5)
    self.assertFalse(brake)
    self.assertEqual(gas, 0.0)

  def test_pacing_uphill_cap_rises(self):
    lead = dict(dRel=50.0, vRel=0.0, vLead=25.0)
    _, gas, _, _ = self.run_at(55, 1.0, 1.0, lead, pitch=0.5)
    self.assertAlmostEqual(gas, 0.7)

  def test_slow_lead_is_upstream(self):
    lead = dict(dRel=50.0, vRel=0.0, vLead=15.0)  # lead under 40 mph
    _, gas, _, _ = self.run_at(55, 1.0, 1.0, lead)
    self.assertEqual(gas, 1.0)

  def test_braking_ramps_in(self):
    lead = dict(dRel=60.0, vRel=-1.0, vLead=24.0)  # far, slow closing: rate limit applies
    accel, _, _, _ = self.run_at(55, -1.0, CarControllerParams.INACTIVE_GAS, lead)
    self.assertAlmostEqual(accel, -0.002)

  def test_braking_ramp_starts_at_zero(self):
    # a wound-up positive request doesn't delay the start of braking
    lead = dict(dRel=60.0, vRel=-1.0, vLead=24.0)
    self.run_at(55, 1.4, 1.4, lead)
    accel, _, _, _ = self.run_at(55, -1.0, CarControllerParams.INACTIVE_GAS, lead)
    self.assertAlmostEqual(accel, -0.002)

  def test_fast_closing_skips_ramp(self):
    # 55 mph, 30 m behind a lead 3 m/s slower: matching its speed by the 0.8 s gap takes about -0.5 m/s^2
    lead = dict(dRel=30.0, vRel=-3.0, vLead=21.6)
    accel, _, brake, _ = self.run_at(55, -1.0, CarControllerParams.INACTIVE_GAS, lead)
    self.assertEqual(accel, -1.0)
    self.assertTrue(brake)

  def test_braking_lead_skips_ramp(self):
    # pacing a lead that brakes at -0.6 m/s^2: coasting can't keep up
    lead = dict(dRel=35.0, vRel=0.0, vLead=24.6, aLeadK=-0.6)
    accel, _, _, _ = self.run_at(55, -0.8, CarControllerParams.INACTIVE_GAS, lead)
    self.assertEqual(accel, -0.8)

  def test_slow_closing_keeps_ramp(self):
    # a lead 1 m/s slower, 35 m ahead: coasting is enough, the ramp stays
    lead = dict(dRel=35.0, vRel=-1.0, vLead=23.6, aLeadK=-0.1)
    accel, _, _, _ = self.run_at(55, -0.5, CarControllerParams.INACTIVE_GAS, lead)
    self.assertAlmostEqual(accel, -0.002)

  def test_no_lead_coasts_a_gentle_slowdown(self):
    # BP7 behavior: with no lead a slowdown within the coasting band is coasted, not braked
    for op_accel in (-0.1, -0.3, -0.5):
      with self.subTest(op_accel=op_accel):
        self.ext = LongitudinalExt()
        accel, _, brake, _ = self.run_at(55, op_accel, CarControllerParams.INACTIVE_GAS, frames=3)
        self.assertEqual(accel, 0.0)
        self.assertFalse(brake)

  def test_no_lead_brakes_past_the_coasting_band(self):
    # a red light, a curve or a lower limit with no lead above 50 mph, from steady cruising: the planner's braking goes
    # through as the car controller rate limits it, up to the full request. BP7 held it at 0 (#16 follow-up)
    for demand in (-0.6, -2.0, CarControllerParams.ACCEL_MIN):
      with self.subTest(demand=demand):
        self.ext = LongitudinalExt()
        accel, _, brake, precharge = self.drive(55, demand, 100)
        self.assertAlmostEqual(accel, demand)
        self.assertTrue(brake and precharge)

  def test_no_lead_braking_starts_at_the_car_controllers_onset(self):
    out = [self.drive(55, -2.0, 1, last=a)[0] for a in (0.0, -0.07, -0.14)]
    for got, want in zip(out, (-0.07, -0.14, -0.21), strict=True):
      self.assertAlmostEqual(got, want)

  def test_a_lead_lost_mid_brake_keeps_braking(self):
    close = dict(dRel=10.0, vRel=-5.0, vLead=45.0)   # time to collision 2 s: no onset ramp
    accel, _, _, _ = self.drive(55, -2.0, 100, close)
    self.assertAlmostEqual(accel, -2.0)
    accel, _, brake, _ = self.drive(55, -2.0, 10, None, last=accel)
    self.assertAlmostEqual(accel, -2.0)
    self.assertTrue(brake)

  def test_a_far_lead_appearing_mid_brake_keeps_the_brake(self):
    # a lead with more than 8 s to collision brings the slow onset back; a brake already applied is kept, not started over
    far = dict(dRel=60.0, vRel=-1.0, vLead=23.6)
    accel, _, _, _ = self.drive(55, -2.0, 100)
    self.assertAlmostEqual(accel, -2.0)
    for _ in range(20):
      accel, _, brake, _ = self.drive(55, -2.0, 1, far, last=accel)
      self.assertAlmostEqual(accel, -2.0)
      self.assertTrue(brake)

  def test_a_far_lead_appearing_as_braking_starts_goes_on_at_the_slow_onset(self):
    far = dict(dRel=60.0, vRel=-1.0, vLead=23.6)
    accel, _, _, _ = self.drive(55, -2.0, 1)
    self.assertAlmostEqual(accel, -ONSET)
    for _ in range(20):
      before = accel
      accel, _, _, _ = self.drive(55, -2.0, 1, far, last=accel)
      self.assertAlmostEqual(accel, before - FOLLOWING_ACCEL_ROC)

  def test_no_lead_gentle_slowdown_stays_coasting_through_the_car_controller(self):
    accel, _, brake, _ = self.drive(55, -0.4, 100)
    self.assertEqual(accel, 0.0)
    self.assertFalse(brake)

  def test_no_lead_braking_eases_off_with_the_planner_not_at_the_band(self):
    # review round 2: a demand wavering at the band edge, once braking, keeps braking and follows the planner; the
    # brakes release only when its request is back above the brake release
    accel, _, brake, _ = self.drive(55, -0.501, 60)
    self.assertTrue(brake)
    for demand in (-0.499, -0.502, -0.498, -0.3):
      accel, _, _, precharge = self.drive(55, demand, 1, last=accel)
      self.assertAlmostEqual(accel, demand)
      self.assertTrue(precharge)
    accel, _, brake, _ = self.drive(55, -0.04, 5, last=accel)
    self.assertEqual(accel, 0.0)
    self.assertFalse(brake)

  def test_no_lead_braking_bits_hold_while_easing_off(self):
    # review round 3: easing off through -0.14 and -0.12 the bits stay on until the request is back above -0.06
    accel, _, brake, _ = self.drive(55, -1.0, 60)
    self.assertTrue(brake)
    for demand in (-0.141, -0.139, -0.141, -0.119, -0.121, -0.07):
      accel, _, brake, precharge = self.drive(55, demand, 1, last=accel)
      self.assertTrue(brake and precharge, demand)
    accel, _, brake, precharge = self.drive(55, -0.05, 1, last=accel)
    self.assertFalse(brake or precharge)

  def test_the_bypass_ends_no_lead_braking(self):
    # review round 3: braking history does not carry across the bypass into an unrelated gentle slowdown
    self.drive(55, -1.0, 60)
    for _ in range(5):
      self.ext.update(active(-0.3), cc_sp(None, disable_BP_long_UI=b"1"), cs(55), -0.3, CarControllerParams.INACTIVE_GAS, 0.0)
    accel, _, brake, _ = self.drive(55, -0.3, 5, last=-0.3)
    self.assertEqual(accel, 0.0)
    self.assertFalse(brake)

  def test_an_inactive_frame_never_arms_no_lead_braking(self):
    # review round 4: a firm demand on a frame with longitudinal inactive, then an engage into a gentle slowdown: coast
    self.ext.update(NS(longActive=False, actuators=NS(accel=-1.0)), cc_sp(None), cs(55), -1.0, CarControllerParams.INACTIVE_GAS, 0.0)
    accel, _, brake, precharge = self.drive(55, -0.3, 5, last=0.0)
    self.assertEqual(accel, 0.0)
    self.assertFalse(brake or precharge)

  def test_no_lead_braking_from_acceleration_never_asks_above_zero(self):
    # review (Gemini): braking starts while the car controller's last request was positive (crossing 50 mph while
    # accelerating, lifting off the gas); the brake request stays at or under 0, and a distant lead then ramps from 0
    accel, _, brake, _ = self.drive(55, -1.0, 1, last=1.5)
    self.assertEqual(accel, 0.0)
    self.assertFalse(brake)
    far = dict(dRel=80.0, vRel=-2.0, vLead=22.0)
    accel, _, _, _ = self.drive(55, -1.0, 3, far, last=accel)
    self.assertAlmostEqual(accel, -0.006)

  def test_no_lead_braking_bits_start_cleared(self):
    # review (Gemini): a brake latch left set by earlier braking behind a lead does not carry into no-lead braking
    close = dict(dRel=15.0, vRel=-3.0, vLead=20.0)
    self.drive(55, -0.5, 20, close)
    accel, _, brake, _ = self.drive(55, -0.3, 250)
    self.assertFalse(brake)
    accel, _, brake, precharge = self.drive(55, -0.51, 1, last=accel)
    accel, _, brake, precharge = self.drive(55, -0.07, 1, last=accel)
    self.assertFalse(brake or precharge)

  def test_the_bypass_clears_the_no_lead_brake_bits(self):
    # review round 6 (Codex): bits latched during no-lead braking do not survive the bypass
    accel, _, brake, _ = self.drive(55, -1.0, 60)
    self.assertTrue(brake)
    self.ext.update(active(-1.0), cc_sp(None, disable_BP_long_UI=b"1"), cs(55), -1.0, CarControllerParams.INACTIVE_GAS, 0.0)
    accel, _, brake, precharge = self.drive(55, -0.6, 1, last=-0.05)
    self.assertFalse(brake or precharge)

  def test_a_lead_still_ramps_braking_in(self):
    lead = dict(dRel=60.0, vRel=-1.0, vLead=24.0)
    accel, _, _, _ = self.run_at(55, -1.0, CarControllerParams.INACTIVE_GAS, lead, frames=3)
    self.assertAlmostEqual(accel, -0.006)

  def test_disabled_is_upstream_accel(self):
    lead = dict(dRel=30.0, vRel=-2.0, vLead=28.0)
    accel, gas, _, _ = self.run_at(55, 0.3, 0.3, lead, disable_BP_long_UI=b"1")
    self.assertEqual((accel, gas), (0.3, 0.3))

  def test_downhill_compensation_off(self):
    # -0.1 accel on a downhill: with compensation the pitch pushes it into braking; without, it doesn't
    _, _, brake, _ = self.run_at(40, -0.1, CarControllerParams.INACTIVE_GAS, pitch=-0.5)
    self.assertTrue(brake)
    self.ext = LongitudinalExt()
    _, _, brake, _ = self.run_at(40, -0.1, CarControllerParams.INACTIVE_GAS, pitch=-0.5, disable_downhill_comp_UI=b"1")
    self.assertFalse(brake)

  def test_no_gas_while_braking(self):
    _, gas, brake, _ = self.run_at(40, -1.0, 0.4)
    self.assertTrue(brake)
    self.assertEqual(gas, CarControllerParams.INACTIVE_GAS)


class TestCameraAebTorqueCut(unittest.TestCase):
  """Under openpilot longitudinal the camera's ACCDATA never reaches the car: the camera's AEB engine-torque cut
  (CmbbEngTqMn_B_Rq) is copied into openpilot's ACCDATA, as the camera's AEB brake request (ACCDATA_2) reaches the ABS."""
  CARS = (CAR.FORD_F_150_MK14, CAR.FORD_EXPLORER_MK6, CAR.FORD_MAVERICK_MK1)

  def _sent_bits(self, car, camera_bits):
    """openpilot's CmbbEngTqMn_B_Rq in each ACCDATA it sends while the camera sends each of camera_bits for 0.1 s."""
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x5A] = 8  # Gear_Shift_by_Wire_FD1: an automatic
    CP = CarInterface.get_params(car, fingerprint, [], True, False, False)
    self.assertTrue(CP.openpilotLongitudinalControl)
    CI = CarInterface(CP, structs.CarParamsSP())
    packer = CANPacker(DBC[car][Bus.pt])
    can = CanBus(CP)
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    sent, frame = [], 0
    for bit in camera_bits:
      for _ in range(10):
        frame += 1
        t = frame * 10_000_000
        msgs = [] if bit is None else [packer.make_can_msg("ACCDATA", can.camera, {"CmbbEngTqMn_B_Rq": bit})]
        CI.update([(t, msgs)])
        _, sends = CI.apply(CC, structs.CarControlSP(), t)
        for addr, dat, bus in sends:
          if addr == 0x186 and bus == can.main:
            parser = CANParser(DBC[car][Bus.pt], [("ACCDATA", float('nan'))], can.main)
            parser.update([(t, [(addr, dat, bus)])])
            sent.append((bit, parser.vl["ACCDATA"]["CmbbEngTqMn_B_Rq"]))
    return sent

  def test_stale_cut_expires_and_recovers(self):
    # Ten missing 50 Hz messages. The last fresh request was at 0.20 s.
    sent = self._sent_bits(CAR.FORD_F_150_MK14, (0, 1, None, None, None, 1))
    self.assertEqual([out for _, out in sent[10:]], [1] * 10 + [0] * 5 + [1] * 5)

  def test_passed_on(self):
    for car in self.CARS:
      with self.subTest(car=str(car)):
        # the first 0.1 s registers the camera's message; after it, each ACCDATA carries the camera's bit
        sent = self._sent_bits(car, (0, 0, 1, 1, 0))[5:]  # 5 ACCDATA a 0.1 s
        self.assertTrue(any(bit for bit, _ in sent))
        for bit, out in sent:
          self.assertEqual(out, bit)


if __name__ == '__main__':
  unittest.main()
