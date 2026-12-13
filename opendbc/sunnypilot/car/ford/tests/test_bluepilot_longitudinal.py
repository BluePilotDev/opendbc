"""BluePilot (bp-full): Ford highway following (sunnypilot/car/ford/bluepilot/longitudinal_ext.py)."""
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC, CarControllerParams
from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import LongitudinalExt

MPH = 0.44704


def cc_sp(lead=None, **params):
  lead_ns = NS(**{"status": lead is not None, "dRel": 0.0, "vRel": 0.0, "vLead": 0.0, **(lead or {})})
  return NS(leadOne=lead_ns, params=[NS(key=k, value=v) for k, v in params.items()])


def cs(mph, gas=False, brake=False):
  return NS(out=NS(vEgo=mph * MPH, gasPressed=gas, brakePressed=brake))


ACTIVE = NS(longActive=True)


class TestLongitudinalExt(unittest.TestCase):
  def setUp(self):
    self.ext = LongitudinalExt()

  def run_at(self, mph, op_accel, op_gas, lead=None, pitch=0.0, frames=1, **params):
    for _ in range(frames):
      out = self.ext.update(ACTIVE, cc_sp(lead, **params), cs(mph), op_accel, op_gas, pitch)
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

  def test_distant_lead_and_no_lead_braking_pass_through(self):
    # distant slow-closing lead above 50 mph: braking passes through without 0.10 m/s^3 clamping
    lead = dict(dRel=60.0, vRel=-1.0, vLead=24.0)
    accel, gas, brake, precharge = self.run_at(55, -1.0, CarControllerParams.INACTIVE_GAS, lead)
    self.assertAlmostEqual(accel, -1.0)
    self.assertTrue(brake and precharge)
    self.assertEqual(gas, CarControllerParams.INACTIVE_GAS)

    # no lead above 50 mph and in the 45-50 mph hysteresis band: VTSC/MTSC/SLA/downhill/e2e braking passes through
    for mph, req in ((55, -1.0), (47, -0.8)):
      accel, gas, brake, precharge = self.run_at(mph, req, CarControllerParams.INACTIVE_GAS, frames=3)
      self.assertEqual(accel, req)
      self.assertTrue(brake and precharge)
      self.assertEqual(gas, CarControllerParams.INACTIVE_GAS)

    # downhill compensation also works above 50 mph with no lead
    self.ext = LongitudinalExt()
    _, _, brake, _ = self.run_at(55, -0.1, CarControllerParams.INACTIVE_GAS, pitch=-0.5)
    self.assertTrue(brake)

  def test_bp_long_brake_hysteresis(self):
    lead = dict(dRel=50.0, vRel=-0.5, vLead=24.0)
    _, _, brake, precharge = self.run_at(55, -0.2, CarControllerParams.INACTIVE_GAS, lead)
    self.assertTrue(brake and precharge)
    _, _, brake, precharge = self.run_at(55, -0.1, CarControllerParams.INACTIVE_GAS, lead)
    self.assertTrue(brake and precharge)
    _, _, brake, precharge = self.run_at(55, -0.05, CarControllerParams.INACTIVE_GAS, lead)
    self.assertFalse(brake or precharge)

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
        CI.update([(t, [packer.make_can_msg("ACCDATA", can.camera, {"CmbbEngTqMn_B_Rq": bit})])])
        _, sends = CI.apply(CC, structs.CarControlSP(), t)
        for addr, dat, bus in sends:
          if addr == 0x186 and bus == can.main:
            parser = CANParser(DBC[car][Bus.pt], [("ACCDATA", float('nan'))], can.main)
            parser.update([(t, [(addr, dat, bus)])])
            sent.append((bit, parser.vl["ACCDATA"]["CmbbEngTqMn_B_Rq"]))
    return sent

  def test_passed_on(self):
    for car in self.CARS:
      with self.subTest(car=str(car)):
        # the first 0.1 s registers the camera's message; after it, each ACCDATA carries the camera's bit
        sent = self._sent_bits(car, (0, 0, 1, 1, 0))[5:]  # 5 ACCDATA a 0.1 s
        self.assertTrue(any(bit for bit, _ in sent))
        for bit, out in sent:
          self.assertEqual(out, bit)

  def test_camera_dropout_clears_after_200ms(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x5A] = 8
    CP = CarInterface.get_params(CAR.FORD_F_150_MK14, fingerprint, [], True, False, False)
    CI = CarInterface(CP, structs.CarParamsSP())
    assert isinstance(CI.CS, CarState)
    packer = CANPacker(DBC[CAR.FORD_F_150_MK14][Bus.pt])
    can = CanBus(CP)
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    t = 0
    for _ in range(4):
      t += 10_000_000
      CI.update([(t, [packer.make_can_msg("ACCDATA", can.camera, {"CmbbEngTqMn_B_Rq": 1})])])
    self.assertTrue(CI.CS.stock_aeb_torque_cut)
    # 19 frames (190 ms) without 0x186 stays active; 20th frame (200 ms) clears it
    for _ in range(19):
      t += 10_000_000
      CI.update([(t, [])])
      self.assertTrue(CI.CS.stock_aeb_torque_cut)
    t += 10_000_000
    CI.update([(t, [])])
    self.assertFalse(CI.CS.stock_aeb_torque_cut)
    # recovers immediately on fresh 0x186
    t += 10_000_000
    CI.update([(t, [packer.make_can_msg("ACCDATA", can.camera, {"CmbbEngTqMn_B_Rq": 1})])])
    self.assertTrue(CI.CS.stock_aeb_torque_cut)
    _, sends = CI.apply(CC, structs.CarControlSP(), t)
    self.assertTrue(any(addr == 0x186 for addr, _, _ in sends))


class TestCarControllerLongFixes(unittest.TestCase):
  """Falling brake onset starts from at most 0 m/s^2 and new_actuators.accel reports propulsion gas."""

  def _setup(self, car=CAR.FORD_EXPLORER_MK6):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x5A] = 8
    CP = CarInterface.get_params(car, fingerprint, [], True, False, False)
    CI = CarInterface(CP, structs.CarParamsSP())
    packer = CANPacker(DBC[car][Bus.pt])
    can = CanBus(CP)
    CI.update([(0, [])])
    return CI, packer, can

  def _step(self, CI, packer, can, req_accel, v_ego=20.0, t=0):
    frames = [packer.make_can_msg("BrakeSysFeatures", can.main, {"Veh_V_ActlBrk": v_ego * 3.6})]
    CC = structs.CarControl(enabled=True, longActive=True, actuators={"accel": req_accel}).as_reader()
    for i in range(2):
      CI.update([(t + i * 10_000_000, frames)])
      act, sends = CI.apply(CC, structs.CarControlSP(), t + i * 10_000_000)
    return act, sends

  def test_falling_brake_starts_from_zero_and_actuators_report_propulsion(self):
    CI, packer, can = self._setup()
    t = 20_000_000
    for _ in range(5):
      act, _ = self._step(CI, packer, can, 1.5, t=t)
      t += 20_000_000
    self.assertAlmostEqual(CI.CC.accel, 1.5, places=3)
    self.assertAlmostEqual(act.accel, 1.5, places=3)

    # first braking frame from +1.5 m/s^2 drops immediately to -0.07 m/s^2 (not +1.43)
    act1, _ = self._step(CI, packer, can, -3.0, t=t)
    self.assertAlmostEqual(CI.CC.accel, -0.07, delta=0.01)
    self.assertAlmostEqual(act1.accel, -0.07, delta=0.01)

    # coasting at -0.1 m/s^2 (not braking, gas active >= MIN_GAS): actuators.accel reports gas
    t += 20_000_000
    act_coast, _ = self._step(CI, packer, can, -0.1, t=t)
    self.assertAlmostEqual(act_coast.accel, -0.1, delta=0.01)


if __name__ == '__main__':
  unittest.main()
