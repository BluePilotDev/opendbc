"""BluePilot's opt-in Ford ACC sender. The host must select it at startup and while driving."""
import math
import numpy as np

from opendbc.car import rate_limit, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.values import CAR
from opendbc.sunnypilot.car.ford.bluepilot.acc_continental import AccCommandExplorer
from opendbc.sunnypilot.car.ford.bluepilot.acc_veoneer import AccCommandVeoneer, AutoResumeExt
from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import BPX_LONG_PARAMS, coasting
from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool

# Only an interface with matching start-up tuning can select the new sender.
FORD_FLAG_BP_FIRMWARE_LONG = 64  # CarParams.flags
FORD_VEONEER_LONG_CARS = (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1)
FORD_CONTINENTAL_VLE_CARS = (CAR.FORD_EXPLORER_MK6, CAR.FORD_ESCAPE_MK4, CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MAVERICK_MK1)

ACC_TARGET_SPEED_MAX = 255.5  # km/h: top of AccVeh_V_Trg (9 bits of 0.5 km/h)
ACC_TARGET_SPEED_FALLBACK_MAX = 145.0  # km/h: matches opendbc.car.interfaces.V_CRUISE_MAX
ACC_TARGET_SPEED_UNSET_KPH = 255.0  # km/h: openpilot V_CRUISE_UNSET sentinel carried in hudControl.setSpeed
ACC_TARGET_SPEED_UNSET_TOL = 0.01  # km/h: absorbs float32 round-trip (70.833336 m/s * 3.6 = 255.00001)
ACC_TARGET_SPEED_STEP = 0.5  # km/h per 50 Hz ACCDATA frame (one wire step)


def normalize_hud_set_speed_kph(set_speed_ms: float | None) -> float | None:
  """Convert hudControl.setSpeed (m/s) to a finite valid km/h target, or None if unset/invalid (<=0, NaN, inf, ~255)."""
  if set_speed_ms is None or not math.isfinite(set_speed_ms):
    return None
  kph = float(set_speed_ms) * CV.MS_TO_KPH
  if kph <= 0.0 or abs(kph - ACC_TARGET_SPEED_UNSET_KPH) < ACC_TARGET_SPEED_UNSET_TOL:
    return None
  return float(np.clip(kph, 0.0, ACC_TARGET_SPEED_MAX))


def apply_ford_firmware_long_params(CP: structs.CarParams, params: dict) -> None:
  if CP.brand != "ford" or not CP.openpilotLongitudinalControl:
    return
  if CP.carFingerprint not in FORD_CONTINENTAL_VLE_CARS + FORD_VEONEER_LONG_CARS:
    return
  if params.get("ford_firmware_long") not in (True, "1", b"1") or params.get("disable_BP_long_UI") in (True, "1", b"1"):
    return

  CP.flags |= FORD_FLAG_BP_FIRMWARE_LONG
  # Keep Ki at zero until the wheels move to avoid winding up the integrator at rest.
  CP.longitudinalTuning.kiBP = [0., 0.3, 1.0]
  CP.longitudinalTuning.kiV = [0., 0., 0.5]
  CP.longitudinalActuatorDelay = 0.20 if CP.carFingerprint == CAR.FORD_F_150_LIGHTNING_MK1 else 0.30


def firmware_long_enabled(CP, CC_SP) -> bool:
  return (bool(CP.flags & FORD_FLAG_BP_FIRMWARE_LONG) and published_bool(CC_SP, "ford_firmware_long", BPX_LONG_PARAMS) and
          not published_bool(CC_SP, "disable_BP_long_UI", BPX_LONG_PARAMS))


def read_acc_feedback(cp, ret) -> dict:
  ts_07d = cp.ts_nanos["BrakeSnData_4"]["BrkTot_Tq_Actl"]
  raw_brk_tq = cp.vl["BrakeSnData_4"]["BrkTot_Tq_Actl"]
  # Optional 50 Hz message. After ten missed frames use the same fallback as a car without torque feedback.
  fresh = ts_07d != 0 and cp.last_nonempty_nanos - ts_07d < 200_000_000
  brake_torque = float(raw_brk_tq) if fresh and raw_brk_tq < 32760 else None
  brake = cp.vl["DesiredTorqBrk"]
  return {
    "accel": brake["VehLongOvrGnd_A_Est"],
    "propulsion_at_min": cp.vl["EngBrakeData"]["PrplTqMnSat_B_Actl"] == 1,
    "brake_at_min": brake["AccBrkTotTqMn_B_Actl"] == 1,
    "brake_active": brake["AccBrkActv_B_Actl"] == 1,
    "stop_active": brake["AccStopActv_B_ActlBrk"] == 1,
    "brake_torque": brake_torque,
    "cruise_active": ret.cruiseState.enabled,
    "override": cp.vl["EngBrakeData"]["CcOvrrdActv_B_Actl"] == 1,
    "gas_pressed": ret.gasPressed,
    "brake_pressed": ret.brakePressed,
    "stopped": brake["VehStop_D_Stat"] == 1,
  }


class FirmwareLongitudinal:
  def __init__(self, CP):
    self.command = AccCommandExplorer() if CP.carFingerprint in FORD_CONTINENTAL_VLE_CARS else AccCommandVeoneer()
    self.resume = AutoResumeExt(CP)
    self.explorer = CP.carFingerprint == CAR.FORD_EXPLORER_MK6
    self.last_target: float | None = None
    self._was_engaged = False
    self._saw_can_valid = False

  def target_speed(self, CC, CS, braking: bool) -> float:
    set_kph = normalize_hud_set_speed_kph(CC.hudControl.setSpeed)
    v_ego = CS.out.vEgo
    ego_kph = float(np.clip(float(v_ego) * CV.MS_TO_KPH, 0.0, ACC_TARGET_SPEED_FALLBACK_MAX)) if math.isfinite(v_ego) else None
    plan_speed = CC.actuators.speed
    plan_kph = (float(np.clip(float(plan_speed) * CV.MS_TO_KPH, 0.0, ACC_TARGET_SPEED_MAX))
                if (math.isfinite(plan_speed) and plan_speed >= 0.0) else None)

    if CS.out.canValid:
      self._saw_can_valid = True
    pcm_engaged = bool(CS.acc_feedback["cruise_active"]) if CS.out.canValid else (None if self._saw_can_valid else False)
    protected = bool(CC.longActive or pcm_engaged is True or (pcm_engaged is None and self._was_engaged))

    if not protected:
      self._was_engaged = False
      self.last_target = None
      if set_kph is not None:
        return set_kph
      return ego_kph if ego_kph is not None else 0.0

    self._was_engaged = True
    if self.last_target is None and set_kph is None and ego_kph is not None:
      self.last_target = ego_kph

    # The Explorer keeps the set speed while accelerating behind a lead.
    following = CC.hudControl.leadVisible and (plan_kph is not None) and not (
      CC.longActive and self.explorer and not braking and CC.actuators.accel > 0.1)
    if set_kph is not None:
      target = min(set_kph, plan_kph) if following else set_kph
    else:
      # Invalid/unset active setpoint: never drift upward toward 255 km/h; still honor a lower valid following plan.
      base = self.last_target if self.last_target is not None else 0.0
      target = min(base, plan_kph) if following else base
    target = float(np.clip(target, 0.0, ACC_TARGET_SPEED_MAX))
    if self.last_target is not None:
      # One signal step (0.5 km/h) per ACCDATA frame while engagement or PCM cruise override stays active.
      target = rate_limit(target, self.last_target, -ACC_TARGET_SPEED_STEP, ACC_TARGET_SPEED_STEP)
    self.last_target = target
    return target

  def update(self, CC, CC_SP, CS, stopping: bool, accel_due_to_pitch: float):
    resume, stopping = self.resume.update_acc(CC, CS, stopping)
    args = (CC.longActive, CC.actuators.accel, CS.out.vEgo, stopping, CS.out.cruiseState.standstill, CS.acc_feedback)
    if isinstance(self.command, AccCommandExplorer):
      gas, accel, brake, stop, precharge = self.command.update(*args, accel_due_to_pitch, is_coasting=coasting(CC_SP))
    else:
      gas, accel, brake, stop = self.command.update(*args, is_coasting=coasting(CC_SP))
      precharge = brake
    return accel, gas, brake, precharge, stop, resume, self.target_speed(CC, CS, brake)
