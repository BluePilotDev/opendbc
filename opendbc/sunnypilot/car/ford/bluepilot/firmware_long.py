"""BluePilot's opt-in Ford ACC sender. The host must select it at startup and while driving."""
import numpy as np

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.values import CAR, CarControllerParams
from opendbc.sunnypilot.car.ford.bluepilot.acc_continental import AccCommandExplorer
from opendbc.sunnypilot.car.ford.bluepilot.acc_veoneer import AccCommandVeoneer, AutoResumeExt
from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import BPX_LONG_PARAMS, coasting
from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool

# Only an interface with matching start-up tuning can select the new sender.
FORD_FLAG_BP_FIRMWARE_LONG = 64  # CarParams.flags
FORD_VEONEER_LONG_CARS = (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1)
FORD_CONTINENTAL_VLE_CARS = (CAR.FORD_EXPLORER_MK6, CAR.FORD_ESCAPE_MK4, CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MAVERICK_MK1)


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
  return {
    "accel": cp.vl["DesiredTorqBrk"]["VehLongOvrGnd_A_Est"],
    "propulsion_at_min": cp.vl["EngBrakeData"]["PrplTqMnSat_B_Actl"] == 1,
    "brake_at_min": cp.vl["DesiredTorqBrk"]["AccBrkTotTqMn_B_Actl"] == 1,
    "brake_active": cp.vl["DesiredTorqBrk"]["AccBrkActv_B_Actl"] == 1,
    "stop_active": cp.vl["DesiredTorqBrk"]["AccStopActv_B_ActlBrk"] == 1,
    "brake_torque": brake_torque,
    "cruise_active": ret.cruiseState.enabled,
    "override": cp.vl["EngBrakeData"]["CcOvrrdActv_B_Actl"] == 1,
    "gas_pressed": ret.gasPressed,
    "brake_pressed": ret.brakePressed,
    "stopped": cp.vl["DesiredTorqBrk"]["VehStop_D_Stat"] == 1,
  }


class FirmwareLongitudinal:
  def __init__(self, CP):
    command = AccCommandExplorer if CP.carFingerprint in FORD_CONTINENTAL_VLE_CARS else AccCommandVeoneer
    self.command = command(CarControllerParams.ACCEL_MIN)
    self.resume = AutoResumeExt(CP)
    self.explorer = CP.carFingerprint == CAR.FORD_EXPLORER_MK6
    self.last_target: float | None = None

  def target_speed(self, CC, braking: bool) -> float:
    # The Explorer keeps the set speed while accelerating behind a lead.
    speed = CC.hudControl.setSpeed
    if CC.hudControl.leadVisible and not (self.explorer and not braking and CC.actuators.accel > 0.1):
      speed = min(speed, CC.actuators.speed)
    target = float(np.clip(speed * CV.MS_TO_KPH, 0., 255.5))
    if CC.longActive and self.last_target is not None:
      # One signal step (0.5 km/h) per ACCDATA frame within an engagement.
      target = float(np.clip(target, self.last_target - 0.5, self.last_target + 0.5))
    self.last_target = target if CC.longActive else None
    return target

  def update(self, CC, CC_SP, CS, stopping: bool, accel_due_to_pitch: float):
    resume, stopping = self.resume.update_acc(CC, CS, stopping)
    args = (CC.longActive, CC.actuators.accel, CS.out.vEgo, stopping, CS.out.cruiseState.standstill, CS.acc_feedback)
    if isinstance(self.command, AccCommandExplorer):
      gas, accel, brake, stop, precharge = self.command.update(*args, accel_due_to_pitch, is_coasting=coasting(CC_SP))
    else:
      gas, accel, brake, stop = self.command.update(*args, is_coasting=coasting(CC_SP))
      precharge = brake
    return accel, gas, brake, precharge, stop, resume, self.target_speed(CC, brake)
