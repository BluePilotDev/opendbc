"""Opt-in Ford ACC, from the host settings and received CAN to the outgoing ACCDATA."""
import math
import unittest

import numpy as np

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC, CarControllerParams
from opendbc.car.interfaces import V_CRUISE_MAX
from opendbc.sunnypilot.car.ford.bluepilot.firmware_long import normalize_hud_set_speed_kph
from opendbc.sunnypilot.car.interfaces import setup_interfaces

ENABLED = {"ford_firmware_long": "1"}
BYPASS = {**ENABLED, "disable_BP_long_UI": "1"}


def _interface(car, params):
  fp = gen_empty_fingerprint()
  fp[0][0x5A] = 8
  CP = CarInterface.get_params(car, fp, [], True, False, False)
  CP_SP = CarInterface.get_params_sp(CP, car, fp, [], True, False, False)
  setup_interfaces(CarInterface, CP, CP_SP, [params])
  return CarInterface(CP, CP_SP)


def _send(ci, params, accel=0.8, speed=20., lead=False, active=True):
  cc = structs.CarControl(enabled=active, longActive=active,
                          actuators=structs.CarControl.Actuators(accel=accel, speed=15., longControlState="pid"),
                          hudControl=structs.CarControl.HUDControl(setSpeed=speed, leadVisible=lead))
  cc_sp = structs.CarControlSP(params=[structs.CarControlSP.Param(key=k, value=v.encode()) for k, v in params.items()])
  bus = CanBus(ci.CP).main
  parser = CANParser(DBC[ci.CP.carFingerprint][Bus.pt], [("ACCDATA", float('nan'))], bus)
  # One ACCDATA message per pair of controller updates.
  msgs = []
  for _ in range(2):
    t = (ci.CC.frame + 1) * 10_000_000
    actuators, sends = ci.apply(cc.as_reader(), cc_sp, t)
    msgs.extend(msg for msg in sends if msg[0] == 0x186 and msg[2] == bus)
  assert len(msgs) == 1
  parser.update([(t, msgs)])
  return parser.vl["ACCDATA"], actuators.accel


class TestFleetParams(unittest.TestCase):
  def test_brake_torque_expires_when_other_traffic_continues(self):
    car = CAR.FORD_EXPLORER_MK6
    ci = _interface(car, ENABLED)
    packer = CANPacker(DBC[car][Bus.pt])
    speed = packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": 20})
    torque = packer.make_can_msg("BrakeSnData_4", 0, {"BrkTot_Tq_Actl": 400})
    for ms, messages, expected in ((10, [torque], 400), (30, [speed], 400), (220, [speed], None), (230, [torque], 400)):
      ci.update([(ms * 1_000_000, messages)])
      self.assertEqual(ci.CS.acc_feedback["brake_torque"], expected)

  def test_default_and_bypass_preserve_original_tuning_limits_and_commands(self):
    for car in (CAR.FORD_EXPLORER_MK6, CAR.FORD_F_150_MK14, CAR.FORD_MUSTANG_MACH_E_MK1):
      for startup in ({}, {"ford_firmware_long": "0"}, BYPASS, ENABLED):
        if startup == ENABLED and car != CAR.FORD_MUSTANG_MACH_E_MK1:
          continue
        with self.subTest(car=car, startup=startup):
          ci = _interface(car, startup)
          self.assertTrue(ci.CP.openpilotLongitudinalControl)
          self.assertEqual(list(ci.CP.longitudinalTuning.kiBP), [0.])
          self.assertEqual(list(ci.CP.longitudinalTuning.kiV), [0.5])
          self.assertAlmostEqual(ci.CP.longitudinalActuatorDelay, 0.15)
          for speed, expected in ((20., CarControllerParams.ACCEL_MAX), (29., 0.875), (30., 0.2)):
            lower, upper = ci.get_pid_accel_limits(ci.CP, ci.CP_SP, speed, 30.)
            self.assertEqual(lower, CarControllerParams.ACCEL_MIN)
            self.assertAlmostEqual(upper, expected)
          ci.update([(10_000_000, [])])
          for live in ({}, BYPASS, ENABLED):
            acc, reported = _send(ci, live, lead=True)
            self.assertEqual(acc["AccAutoResum_D_Rq"], 0)
            self.assertAlmostEqual(acc["AccPrpl_A_Pred"], -5., places=2)
            self.assertAlmostEqual(acc["AccVeh_V_Trg"], V_CRUISE_MAX, places=0)
            self.assertAlmostEqual(reported, acc["AccBrkTot_A_Rq"], delta=0.01)

  def test_target_follows_the_current_engagement(self):
    for car in (CAR.FORD_EXPLORER_MK6, CAR.FORD_F_150_MK14):
      with self.subTest(car=car):
        ci = _interface(car, ENABLED)
        ci.update([(10_000_000, [])])
        self.assertEqual(_send(ci, ENABLED, speed=30.)[0]["AccVeh_V_Trg"], 108.)
        self.assertEqual(_send(ci, ENABLED, speed=30., lead=True, accel=0.)[0]["AccVeh_V_Trg"], 107.5)
        target = _send(ci, ENABLED, speed=30., lead=True)[0]["AccVeh_V_Trg"]
        self.assertEqual(target, 108. if car == CAR.FORD_EXPLORER_MK6 else 107.)
        _send(ci, ENABLED, speed=30., active=False)
        self.assertEqual(_send(ci, ENABLED, speed=15.)[0]["AccVeh_V_Trg"], 54.)

  def test_enabled_commands_and_coast_release(self):
    for car in (CAR.FORD_EXPLORER_MK6, CAR.FORD_ESCAPE_MK4, CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MAVERICK_MK1,
                CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1):
      with self.subTest(car=car):
        ci = _interface(car, ENABLED)
        self.assertEqual(list(ci.CP.longitudinalTuning.kiV), [0., 0., 0.5])
        self.assertEqual([round(x, 2) for x in ci.CP.longitudinalTuning.kiBP], [0., 0.3, 1.])
        self.assertAlmostEqual(ci.CP.longitudinalActuatorDelay, 0.2 if car == CAR.FORD_F_150_LIGHTNING_MK1 else 0.3)
        can = CanBus(ci.CP)
        packer = CANPacker(DBC[car][Bus.pt])
        for frame in range(25):
          ci.update([((frame + 1) * 20_000_000, [
            packer.make_can_msg("BrakeSysFeatures", can.main, {"Veh_V_ActlBrk": 90}),
            packer.make_can_msg("EngBrakeData", can.main, {"CcStat_D_Actl": 4, "PrplTqMnSat_B_Actl": 1}),
            packer.make_can_msg("DesiredTorqBrk", can.main, {"VehLongOvrGnd_A_Est": 0., "AccBrkTotTqMn_B_Actl": 1}),
            packer.make_can_msg("BrakeSnData_4", can.main, {"BrkTot_Tq_Actl": 0}),
            packer.make_can_msg("ACCDATA", can.camera, {"CmbbEngTqMn_B_Rq": int(frame >= 8)}),
          ])])
          acc, _ = _send(ci, ENABLED, accel=-2.5)
          self.assertTrue(CarControllerParams.ACCEL_MIN - 0.01 <= acc["AccBrkTot_A_Rq"] <= CarControllerParams.ACCEL_MAX + 0.01)
          self.assertEqual(acc["CmbbEngTqMn_B_Rq"], frame >= 8)
        self.assertTrue(acc["AccBrkDecel_B_Rq"])
        coast, _ = _send(ci, {**ENABLED, "coast_downhills_active": "1"}, accel=0.)
        self.assertFalse(coast["AccBrkDecel_B_Rq"])
        for live in (BYPASS, {}):
          acc, _ = _send(ci, live)
          self.assertEqual(acc["AccVeh_V_Trg"], V_CRUISE_MAX)
          self.assertEqual(acc["AccPrpl_A_Pred"], CarControllerParams.INACTIVE_GAS)

  def test_normalize_hud_set_speed_rejects_unset_and_invalid_values(self):
    unset_f32 = float(np.float32(255.0 * CV.KPH_TO_MS))
    for bad in (None, 0.0, -5.0, math.nan, math.inf, -math.inf, 255.0 * CV.KPH_TO_MS, unset_f32):
      self.assertIsNone(normalize_hud_set_speed_kph(bad))
    for target in (75.5, 254.0):
      normalized = normalize_hud_set_speed_kph(target * CV.KPH_TO_MS)
      assert normalized is not None
      self.assertAlmostEqual(normalized, target, places=3)

  def test_target_ignores_unset_255_and_protects_pcm_override(self):
    unset_ms = float(np.float32(255.0 * CV.KPH_TO_MS))
    for car in (CAR.FORD_EXPLORER_MK6, CAR.FORD_F_150_MK14):
      with self.subTest(car=car):
        ci = _interface(car, ENABLED)
        can = CanBus(ci.CP)
        packer = CANPacker(DBC[car][Bus.pt])
        for i in range(2):
          ci.update([((i + 1) * 20_000_000, [
            packer.make_can_msg("BrakeSysFeatures", can.main, {"Veh_V_ActlBrk": 73.83, "VehVActlBrk_No_Cnt": i}),
          ])])

        # Disengaged with V_CRUISE_UNSET (255 km/h): wire target tracks bounded v_ego (~74.0), never 255.0
        dis, _ = _send(ci, ENABLED, speed=unset_ms, active=False)
        self.assertAlmostEqual(dis["AccVeh_V_Trg"], 74.0, places=3)

        # First active frame still carrying V_CRUISE_UNSET seeds from bounded v_ego, never 255.0
        first, _ = _send(ci, ENABLED, speed=unset_ms, active=True)
        self.assertAlmostEqual(first["AccVeh_V_Trg"], 74.0, places=3)

        # Valid 75.64 km/h setpoint arrives: slews smoothly at <= 0.5 km/h per frame without any 255 km/h sweep
        seq = [_send(ci, ENABLED, speed=75.6392 * CV.KPH_TO_MS, active=True)[0]["AccVeh_V_Trg"] for _ in range(5)]
        self.assertEqual(seq[0], 74.5)
        self.assertEqual(seq[-1], 75.5)

        # Mid-engagement transient unset/NaN setpoint never jumps upward; still honors a lower following plan
        held, _ = _send(ci, ENABLED, speed=unset_ms, active=True)
        self.assertEqual(held["AccVeh_V_Trg"], 75.5)
        follow, _ = _send(ci, ENABLED, speed=math.nan, lead=True, accel=0.0, active=True)
        self.assertEqual(follow["AccVeh_V_Trg"], 75.0)

        # Overspeed ego clamps fallback to V_CRUISE_MAX when first active frame is unset
        ci2 = _interface(car, ENABLED)
        for i in range(2):
          ci2.update([((i + 1) * 20_000_000, [
            packer.make_can_msg("BrakeSysFeatures", can.main, {"Veh_V_ActlBrk": 165.0, "VehVActlBrk_No_Cnt": i}),
          ])])
        clamped, _ = _send(ci2, ENABLED, speed=unset_ms, active=True)
        self.assertAlmostEqual(clamped["AccVeh_V_Trg"], float(V_CRUISE_MAX), places=3)

    # PCM cruise override (longActive=False while cruise_active=True) and uncertain CAN stay rate-limited
    ci = _interface(CAR.FORD_EXPLORER_MK6, ENABLED)
    ci.update([(20_000_000, [])])
    ci.CS.out.canValid = True
    ci.CS.acc_feedback["cruise_active"] = True
    self.assertEqual(_send(ci, ENABLED, speed=100.0 * CV.KPH_TO_MS, active=True)[0]["AccVeh_V_Trg"], 100.0)
    # Gas override: longActive=False, PCM cruise still active -> slews +0.5, NOT jumping straight to 110.0
    self.assertEqual(_send(ci, ENABLED, speed=110.0 * CV.KPH_TO_MS, active=False)[0]["AccVeh_V_Trg"], 100.5)
    # Temporary CAN-invalid glitch after engagement -> stays rate-limited
    ci.CS.out.canValid = False
    self.assertEqual(_send(ci, ENABLED, speed=120.0 * CV.KPH_TO_MS, active=False)[0]["AccVeh_V_Trg"], 101.0)
    # Confirmed disengaged -> resets cleanly to new setpoint
    ci.CS.out.canValid = True
    ci.CS.acc_feedback["cruise_active"] = False
    self.assertEqual(_send(ci, ENABLED, speed=120.0 * CV.KPH_TO_MS, active=False)[0]["AccVeh_V_Trg"], 120.0)
