"""F-150 brake and propulsion requests, including standstill resume."""
import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.ford.values import CAR, CarControllerParams

ACCEL_MEAS_MAX_VALID = 15.0  # m/s², excludes the unavailable and fault values

# Speed-indexed coasting threshold (m/s -> m/s^2): mild deceleration gentler than this stays on engine braking/coast.
COAST_BP, COAST_V = [1.0, 2.2, 4.2, 9.7, 27.8, 38.9, 52.8], [0.0, 0.0, 0.0, -0.05, -0.10, -0.15, -0.30]
# Minimum time (s) in propulsion by speed (m/s) before PCM PrplTqMnSat_B_Actl (0x165) alone may latch braking.
PROPULSION_MIN_TIME_BP, PROPULSION_MIN_TIME_V = [0.0, 5.0, 15.0], [0.0, 0.0, 0.7]
# Integrated deceleration shortfall threshold (m/s) by speed (m/s) that latches braking when coasting is not enough.
SHORTFALL_BP, SHORTFALL_V = [0.0, 2.0], [5.0, 0.15]
SHORTFALL_OFFSET = 0.05  # m/s^2 deadband subtracted before integrating accel shortfall so noise does not latch braking
SHORTFALL_HOLD_TIME, SHORTFALL_HOLD_ACCEL = 0.2, 0.1  # s / m/s^2: clear shortfall briefly after positive accel requests
BRAKE_RELEASE_MARGIN = 0.2  # m/s^2 hysteresis: setpoint must exceed measured accel by this before releasing braking
BRAKE_ABOVE_MEASURED, BRAKE_ABOVE_MEASURED_TIME = 0.7, 0.8  # m/s^2 / s: fallback release if brake cmd sits above measured
# Speed-dependent lower brake clamp (m/s -> m/s^2): soft near rest, ACCEL_MIN (-3.5 m/s^2) above 1.9 m/s.
BRAKE_MIN_BP, BRAKE_MIN_V = [0.0, 1.9], [-0.1, CarControllerParams.ACCEL_MIN]
# Speed-dependent upward brake release rate limit (m/s -> m/s^3) to avoid abrupt brake drop-off.
BRAKE_RISE_BP, BRAKE_RISE_V = [0.5, 1.0, 10.0, 25.0, 40.0, 55.0], [0.5, 3.5, 3.0, 2.7, 2.4, 2.3]
LAUNCH_END_SPEED = 2.0  # m/s: leave standstill launch state once rolling past this speed

AUTO_RESUME_OFF = 0      # ACCDATA (0x186) AccAutoResum_D_Rq: idle
AUTO_RESUME_PENDING = 1  # ACCDATA (0x186) AccAutoResum_D_Rq: armed while stopped, waiting for resume trigger
AUTO_RESUME_ACTIVE = 2   # ACCDATA (0x186) AccAutoResum_D_Rq: actively releasing standstill hold
AUTO_RESUME_MIN_PENDING_TIME = 0.10  # s minimum Pending dwell before 1 -> 2 transition
AUTO_RESUME_FALLBACK_FRAMES = round(0.30 / DT_CTRL)  # 0.30 s at 100 Hz before 0x083 RES fallback


class AccCommandVeoneer:
  """Veoneer TriCore split-range ACC command (2021-23 F-150 & F-150 Lightning)."""

  def __init__(self, accel_min: float = CarControllerParams.ACCEL_MIN,
               accel_max: float = CarControllerParams.ACCEL_MAX):
    self.accel_min = accel_min
    self.accel_max = accel_max
    self.dt = DT_CTRL * CarControllerParams.ACC_CONTROL_STEP
    self.brake_request = False
    self.brake_accel = 0.0
    self.shortfall = 0.0
    self.time_since_accel_request = SHORTFALL_HOLD_TIME
    self.propulsion_time = 0.0  # s spent continuously in propulsion
    self.brake_above_frames = 0
    self.stopping_last = False  # True if the previous 50 Hz frame was in stopping state
    self.launch = False

  def brake_min(self, v_ego: float) -> float:
    # Lower deceleration limit (m/s^2) at current speed v_ego (m/s), clamped inside safety accel_min.
    return max(float(np.interp(v_ego, BRAKE_MIN_BP, BRAKE_MIN_V)), self.accel_min)

  def reset(self) -> None:
    # Clear brake latch, shortfall integrator, and handover timers when disengaging or leaving stop.
    self.brake_request = False
    self.shortfall = 0.0
    self.propulsion_time = 0.0
    self.brake_above_frames = 0

  def _update_brake_latch(self, accel: float, v_ego: float, accel_meas: float,
                          accel_meas_valid: bool, feedback: dict, is_coasting: bool = False) -> None:
    if accel > SHORTFALL_HOLD_ACCEL:
      self.time_since_accel_request = 0.0
    else:
      self.time_since_accel_request = min(self.time_since_accel_request + self.dt, SHORTFALL_HOLD_TIME)

    if is_coasting and accel >= 0.0:  # Coast Downhills releases brake latch immediately and suppresses re-latching
      self.brake_request = False
      self.shortfall = 0.0
      self.brake_above_frames = 0
    elif not self.brake_request:
      if self.time_since_accel_request < SHORTFALL_HOLD_TIME:
        self.shortfall = 0.0
      elif accel_meas_valid:
        self.shortfall = max(0.0, self.shortfall + (accel_meas - accel - SHORTFALL_OFFSET) * self.dt)
      below_coasting = (not accel_meas_valid or accel < accel_meas) and accel < np.interp(v_ego, COAST_BP, COAST_V)
      propulsion_at_min = feedback["propulsion_at_min"] and self.propulsion_time >= np.interp(
        v_ego, PROPULSION_MIN_TIME_BP, PROPULSION_MIN_TIME_V)
      if below_coasting and (propulsion_at_min or self.shortfall >= np.interp(v_ego, SHORTFALL_BP, SHORTFALL_V)):
        self.brake_request = True
        self.brake_accel = accel
    elif accel_meas_valid and accel > accel_meas + BRAKE_RELEASE_MARGIN and (
      feedback["brake_at_min"] or self.brake_above_frames * self.dt >= BRAKE_ABOVE_MEASURED_TIME - self.dt / 2
    ):  # currently braking and setpoint rose above measured accel with brakes unloaded: release back to propulsion
      self.brake_request = False
      self.shortfall = 0.0
      self.brake_above_frames = 0

  def update(self, long_active: bool, accel: float, v_ego: float, stopping: bool, standstill: bool,
             feedback: dict, is_coasting: bool = False) -> tuple[float, float, bool, bool]:
    """50 Hz ACCDATA step: returns (gas, brake_accel, decel_bit, stop_bit)."""
    gas = CarControllerParams.INACTIVE_GAS
    if not long_active:
      self.reset()
      self.launch = False
      return gas, 0.0, False, False

    accel = float(np.clip(accel, self.accel_min, self.accel_max))
    accel_meas = feedback["accel"]
    accel_meas_valid = abs(accel_meas) < ACCEL_MEAS_MAX_VALID
    brake_min = self.brake_min(v_ego)

    if stopping:  # openpilot requests a stop: hold stop_bit and decel_bit high with clamped brake command
      self.reset()
      self.brake_request = self.stopping_last = True
      self.launch = feedback["stopped"]  # arm launch handover if ABS already reports vehicle stopped
      self.brake_accel = max(min(accel, 0.0), brake_min)
      return gas, self.brake_accel, True, True
    if self.stopping_last:
      self.stopping_last = False
      self.reset()
    if self.launch and (feedback["brake_active"] or feedback["brake_at_min"] or v_ego > LAUNCH_END_SPEED):
      self.launch = False

    if standstill:  # PCM standstill flag active: hold neutral output while waiting for auto-resume
      self.propulsion_time = 0.0
      return gas, 0.0, False, False

    self._update_brake_latch(accel, v_ego, accel_meas, accel_meas_valid, feedback, is_coasting=is_coasting)

    if self.brake_request:
      self.brake_accel = min(accel, self.brake_accel + float(np.interp(v_ego, BRAKE_RISE_BP, BRAKE_RISE_V)) * self.dt)
      self.brake_accel = max(self.brake_accel, brake_min)
      if accel_meas_valid:
        self.brake_above_frames = self.brake_above_frames + 1 if self.brake_accel > accel_meas + BRAKE_ABOVE_MEASURED else 0
      self.propulsion_time = 0.0
      self.launch = False
      return gas, self.brake_accel, True, False

    if not self.launch and (feedback["brake_active"] or not feedback["brake_at_min"]):
      # Wait for ABS brakes to finish unloading before commanding engine torque
      self.propulsion_time = 0.0
      return gas, 0.0, False, False
    self.propulsion_time += self.dt
    return max(accel, CarControllerParams.MIN_GAS), 0.0, False, False


class AutoResumeExt:
  """F-150 2021-23 zero-button PCM standstill hold release via ACCDATA.AccAutoResum_D_Rq (1 -> 2
  with AccStopStat_B_Rq = 0), retaining 0x083 RES button presses as a 0.30 s fallback."""

  def __init__(self, CP):
    self.enabled = bool(CP.openpilotLongitudinalControl) and CP.carFingerprint == CAR.FORD_F_150_MK14
    self.pending_time = 0.0
    self.active_frames = 0   # 100 Hz frames spent in Active (AccAutoResum_D_Rq = 2)
    self.active = False      # True while commanding 1 -> 2 hold release

  def suppress_resume_button(self, CC, CS) -> bool:
    """100 Hz button step: arm active 1 -> 2 release and suppress 0x083 RES for 0.30 s before fallback."""
    armed = self.enabled and self.pending_time >= AUTO_RESUME_MIN_PENDING_TIME - 1e-6
    self.active = armed and bool(CC.longActive) and bool(CC.cruiseControl.resume) and bool(CS.out.cruiseState.standstill)
    suppress = self.active and self.active_frames < AUTO_RESUME_FALLBACK_FRAMES
    self.active_frames = self.active_frames + 1 if self.active else 0
    return suppress

  def update_acc(self, CC, CS, stopping: bool) -> tuple[int, bool]:
    """50 Hz ACC step: returns (AccAutoResum_D_Rq, acc_stopping)."""
    if not self.enabled:  # non-F-150 or stock ACC: pass stopping through unchanged with AccAutoResum_D_Rq = 0
      return AUTO_RESUME_OFF, stopping
    if not CC.longActive:  # longitudinal disengaged: reset Pending dwell
      self.pending_time = 0.0
      return AUTO_RESUME_OFF, stopping
    if self.active:  # active release: send AccAutoResum_D_Rq = 2 and clear AccStopStat_B_Rq
      return AUTO_RESUME_ACTIVE, False
    if (stopping and CS.acc_feedback["stopped"]) or (CS.out.cruiseState.standstill and not CC.cruiseControl.resume):
      # Stopped or held at standstill: send Pending (1) and accumulate dwell up to 0.10 s
      self.pending_time = min(self.pending_time + DT_CTRL * CarControllerParams.ACC_CONTROL_STEP,
                              AUTO_RESUME_MIN_PENDING_TIME)
      return AUTO_RESUME_PENDING, stopping
    self.pending_time = 0.0  # rolling normally: return to Off (0)
    return AUTO_RESUME_OFF, stopping
