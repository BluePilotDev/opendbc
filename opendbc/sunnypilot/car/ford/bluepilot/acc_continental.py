"""Continental ACC command at 50 Hz.

Hand braking back to propulsion after the brake module reports release.
Allow a low interval between requests so the module can accept the next one.
"""
from collections import deque

import numpy as np

from opendbc.car import DT_CTRL, rate_limit
from opendbc.car.ford.values import CarControllerParams

ACCEL_MEAS_MAX_VALID = 15.0  # m/s^2: ignore Fault (+17.905), Unknown (+17.87), and zero-frame (-17.9) on 0x213

_VLE_COAST_BP = [1.0, 2.2, 4.2, 9.7, 27.8, 38.9, 52.8]  # m/s speed breakpoints for coasting deadband
_VLE_PROPULSION_MIN_TIME_BP, _VLE_PROPULSION_MIN_TIME_V = [0.0, 5.0, 15.0], [0.0, 0.0, 0.7]  # m/s -> s propulsion dwell
_VLE_SHORTFALL_OFFSET = 0.05  # m/s^2 deadband before integrating deceleration shortfall
_VLE_SHORTFALL_HOLD_TIME, _VLE_SHORTFALL_HOLD_ACCEL = 0.2, 0.1  # s / m/s^2 quiet holdout after positive accel
_VLE_BRAKE_RELEASE_MARGIN = 0.2  # m/s^2 hysteresis above measured accel required before releasing brake latch
_VLE_BRAKE_ABOVE_MEASURED, _VLE_BRAKE_ABOVE_MEASURED_TIME = 0.7, 0.8  # m/s^2 / s stuck-above fallback release timer
_VLE_BRAKE_MIN_BP, _VLE_BRAKE_MIN_V = [0.0, 1.9], [-0.1, CarControllerParams.ACCEL_MIN]  # m/s -> m/s^2 lower brake clamp
_VLE_BRAKE_RISE_BP, _VLE_BRAKE_RISE_V = [0.5, 1.0, 10.0, 25.0, 40.0, 55.0], [0.5, 3.5, 3.0, 2.7, 2.4, 2.3]  # m/s^3
_VLE_LAUNCH_END_SPEED = 2.0  # m/s: leave stop-and-go launch shaping once rolling past this speed

EXPLORER_COAST_V = [0.0, 0.0, 0.0, -0.05, -0.15, -0.20, -0.30]  # m/s^2 coasting curve across _VLE_COAST_BP
EXPLORER_SHORTFALL_V = 0.3

# residual torque release gate and moving cancel pulse
EXPLORER_BRAKE_RELEASE_TORQUE = 20.0   # Nm (BrakeSnData_4 0x07D BrkTot_Tq_Actl) floor for clean brake release
EXPLORER_BRAKE_RELEASE_TIMEOUT = 0.8   # s bounded timeout if torque sensor stays high while brake_at_min is True
EXPLORER_MOVING_FLOOR_MIN_SPEED = 1.0  # m/s: moving speed threshold for downhill bleed and release
EXPLORER_RELEASE_BLEED_MARGIN = 0.35   # m/s^2: target above a_meas while waiting for ABS to bleed <= 20 Nm on downhills
EXPLORER_MILD_RELEASE_DWELL = 0.16     # s (8 frames at 50 Hz): floor-drop dwell when accel < 0 (anti-SET- chatter)
EXPLORER_PROPULSION_SAT_ACCEL = -0.45  # m/s^2: near MIN_GAS (-0.50) saturation where waiting 0.70 s adds unbraked lag
EXPLORER_PROPULSION_SAT_MIN_TIME = 0.15  # s: shortened propulsion wait when accel <= -0.45 and PrplTqMnSat=1
EXPLORER_MIN_GAS_SAT_ACCEL = -0.60     # m/s^2: 0.10 below MIN_GAS (-0.50), impossible for AccPrpl_A_Rq to command
EXPLORER_MIN_GAS_SAT_MARGIN = 0.10     # m/s^2: required (a_meas - accel) deficit proving gravity isn't already covering accel
EXPLORER_CANCEL_PULSE_FRAMES = 6       # 50 Hz frames (0.12 s) max cancel pulse to clear stuck moving brake torque
EXPLORER_CANCEL_PULSE_MARGIN = 0.6     # m/s^2 above measured accel commanded during cancel pulse
EXPLORER_CANCEL_PULSE_MIN_SPEED = 0.5  # m/s: never fire cancel pulse at or near standstill

# falling brake slew limits, positive-accel onset gate, and firm pre-charge threshold
EXPLORER_BRAKE_FALL_RATE = 3.5            # m/s^3 normal downward brake rate limit
EXPLORER_BRAKE_FALL_EMERGENCY_RATE = 5.0  # m/s^3 faster downward rate limit for emergency braking
EXPLORER_BRAKE_FALL_EMERGENCY_ACCEL = -2.2  # m/s^2 setpoint below which emergency fall rate applies
EXPLORER_BRAKE_ONSET_POS_ACCEL = 0.15     # m/s^2: while accelerating above this, let coast handle mild requests (> -0.35)
EXPLORER_BRAKE_ONSET_MILD_REQ = -0.35     # m/s^2: mild braking request threshold for positive-accel onset gate
EXPLORER_PRECHARGE_ACCEL = -0.8           # m/s^2 setpoint at or below which AccBrkPrchg_B_Rq (0x186) is set

# ABS low-bit re-arm and unanswered-braking watchdog
EXPLORER_REARM_TIME = 0.1      # s (5 frames at 50 Hz) with all brake bits low so ABS cleanly re-arms
EXPLORER_UNANSWERED_TIME = 0.5  # s (25 frames at 50 Hz) before dropping unanswered braking to force a re-arm

# standstill stop-bit speed cap and post-gas-tap launch guard
EXPLORER_STOP_BIT_MAX_SPEED = 1.1          # m/s (~4 km/h): highest speed at which AccStopStat_B_Rq may be set
EXPLORER_HOLD_AT_REST_SPEED = 0.1          # m/s: below this with <= 0 accel, route into stopping hold rather than decel alone
EXPLORER_OVERRIDE_LAUNCH_ACCEL = -0.35     # m/s^2: braking harder than this ends post-override launch guard immediately
EXPLORER_OVERRIDE_LAUNCH_MAX_TORQUE = 400.0  # Nm: brake torque ceiling for treating vehicle as free of standstill hold
EXPLORER_OVERRIDE_LAUNCH_MAX_TIME = 0.90   # s max duration of post-gas-tap launch guard
EXPLORER_OVERRIDE_LAUNCH_EXIT_GRACE = 0.30  # s (15 frames at 50 Hz) grace after standstill flag clears

# stop-and-go launch shaping
EXPLORER_LAUNCH_HOLD_TORQUE = 150.0           # Nm: brake torque above this means ABS hold is still bleeding off
EXPLORER_LAUNCH_CLIMB_PITCH = 0.15            # m/s^2 (~1.5% uphill grade): bypass bleed cap so car does not roll back
EXPLORER_LAUNCH_DOWNHILL_PITCH = -0.35        # m/s^2 (~-3.6% downhill grade): hold 0.0 m/s^2 gas while bleeding
EXPLORER_LAUNCH_DOWNHILL_GAS_CAP = 0.0        # m/s^2 launch gas cap on real downhills while brakes bleed
EXPLORER_LAUNCH_FLAT_GAS_CAP = 0.20           # m/s^2 launch gas cap on flat ground while brakes bleed
EXPLORER_LAUNCH_HOLD_RAMP_DELAY = 0.40        # s stall-rescue delay if torque stops bleeding
EXPLORER_LAUNCH_HOLD_RAMP_RATE = 1.2          # m/s^3 ramp rate for climb and stall-rescue gas cap
EXPLORER_LAUNCH_BLEED_WINDOW = 14             # 50 Hz samples (0.26 s) sliding window to detect active brake bleed
EXPLORER_LAUNCH_BLEED_DROP = 100.0            # Nm torque drop across window confirming brakes are actively bleeding
EXPLORER_LAUNCH_RELEASE_RATE = 2.0            # m/s^3 upward gas ramp rate after hold finishes bleeding


class AccCommandExplorer:
  """Continental VLE ACC command (Explorer, Escape, Bronco Sport, Maverick)."""

  def __init__(self):
    self.dt = DT_CTRL * CarControllerParams.ACC_CONTROL_STEP
    self.brake_accel = 0.0
    self.time_since_accel_request = _VLE_SHORTFALL_HOLD_TIME
    self.stopping_last = False
    self.need_rearm = True
    self.low_for = 0.0
    self.stop_bit_sent = False
    self.launch = False
    self.launch_torque_history: deque[float] = deque(maxlen=EXPLORER_LAUNCH_BLEED_WINDOW)
    self.reset()
    self._reset_launch()
    self._reset_override_launch()

  def _reset_launch(self) -> None:
    # Clear stop-and-go launch shaping timers, ramp state, and bleed torque history.
    self.launch_time = 0.0
    self.launch_stall_time = 0.0
    self.launch_gas = 0.0
    self.launch_torque_history.clear()

  def _reset_override_launch(self) -> None:
    self.override_launch = False
    self.override_launch_time = 0.0
    self.override_launch_exit_time = 0.0

  def reset(self) -> None:
    self.brake_request = False
    self.shortfall = 0.0
    self.propulsion_time = 0.0
    self.min_gas_sat_time = 0.0
    self.brake_above_frames = 0
    self.brake_release_wait = 0.0
    self.mild_release_dwell = 0.0
    self.brake_unanswered_time = 0.0
    self.cancel_pulse_frames = 0
    self.cancel_pulse_spent = False

  def _tick_override_launch_timer(self) -> None:
    if self.override_launch:
      self.override_launch_time += self.dt
      if self.override_launch_time >= EXPLORER_OVERRIDE_LAUNCH_MAX_TIME - self.dt / 2:
        self._reset_override_launch()

  def _handle_inactive(self, cruise_active: bool, override: bool, gas_pressed: bool,
                       brake_pressed: bool) -> tuple[float, float, bool, bool, bool]:
    self.reset()
    self.low_for = min(self.low_for + self.dt, EXPLORER_REARM_TIME)  # accumulate all-low re-arm time (s)
    self.need_rearm = self.low_for < EXPLORER_REARM_TIME - self.dt / 2  # keep re-arming until 0.10 s reached
    self.stopping_last = False
    self.stop_bit_sent = False
    self.launch = False
    self._reset_launch()
    if (override or gas_pressed) and cruise_active and not brake_pressed:  # driver gas tap/override: arm launch guard
      self._reset_override_launch()
      self.override_launch = True
    elif not cruise_active or brake_pressed:  # cruise off or driver braked: cancel any override launch guard
      self._reset_override_launch()
    else:  # inactive for another reason: let existing override timer tick down
      self._tick_override_launch_timer()
    return CarControllerParams.INACTIVE_GAS, 0.0, False, False, False

  def _handle_override_launch(self, accel: float, v_ego: float, standstill: bool,
                              stop_active: bool, brake_torque: float | None) -> tuple[float, float, bool, bool, bool] | None:
    low_torque_free = not stop_active and (brake_torque is None or brake_torque < EXPLORER_OVERRIDE_LAUNCH_MAX_TORQUE)
    within_time = self.override_launch_time < EXPLORER_OVERRIDE_LAUNCH_MAX_TIME - self.dt / 2
    within_exit = standstill or self.override_launch_exit_time < EXPLORER_OVERRIDE_LAUNCH_EXIT_GRACE - self.dt / 2
    if (low_torque_free and v_ego < EXPLORER_STOP_BIT_MAX_SPEED and
        accel > EXPLORER_OVERRIDE_LAUNCH_ACCEL and within_time and within_exit):  # hold neutral while car rolls away
      self.override_launch_time += self.dt
      if not standstill:  # standstill cleared: count 0.30 s exit grace
        self.override_launch_exit_time += self.dt
      self.propulsion_time = 0.0
      self.min_gas_sat_time = 0.0
      self.low_for = min(self.low_for + self.dt, EXPLORER_REARM_TIME)
      return CarControllerParams.INACTIVE_GAS, 0.0, False, False, False
    self._reset_override_launch()  # guard expired or firmer braking requested: resume normal stopping
    return None

  def _handle_stopping(self, accel: float, v_ego: float, brake_min: float,
                       stop_active: bool, stopped: bool) -> tuple[float, float, bool, bool, bool]:
    gas = CarControllerParams.INACTIVE_GAS
    self.reset()
    self._reset_override_launch()
    self.brake_request = self.stopping_last = True
    self.low_for = 0.0
    self._reset_launch()
    self.stop_bit_sent = v_ego < EXPLORER_STOP_BIT_MAX_SPEED  # stop bit only below 4 km/h (1.1 m/s)
    self.launch = self.stop_bit_sent and (stopped or stop_active)  # arm stop-and-go launch shaping once held at rest
    self.brake_accel = max(min(accel, 0.0), brake_min)
    return gas, self.brake_accel, True, self.stop_bit_sent, True

  def _cancel_pulse(self, accel: float, accel_meas: float, accel_meas_valid: bool, brake_min: float) -> tuple[float, float, bool, bool, bool]:
    self.cancel_pulse_frames -= 1
    self.low_for = 0.0
    self.propulsion_time = 0.0
    self.min_gas_sat_time = 0.0
    pulse_ref = (accel_meas + EXPLORER_CANCEL_PULSE_MARGIN) if accel_meas_valid else EXPLORER_CANCEL_PULSE_MARGIN
    pulse_accel = float(np.clip(max(accel, pulse_ref), brake_min, CarControllerParams.ACCEL_MAX))
    return CarControllerParams.INACTIVE_GAS, pulse_accel, True, False, False

  def _update_brake_latch(self, accel: float, v_ego: float, accel_meas: float, accel_meas_valid: bool,
                          brake_torque: float | None, feedback: dict, is_coasting: bool) -> bool:
    below_coasting = (not accel_meas_valid or accel < accel_meas) and accel < np.interp(v_ego, _VLE_COAST_BP, EXPLORER_COAST_V)
    if self.cancel_pulse_frames:
      self.min_gas_sat_time = 0.0
      if below_coasting:  # A new braking request interrupts the pulse immediately.
        self.cancel_pulse_frames = 0
        self.brake_request = True
      return False

    if accel > _VLE_SHORTFALL_HOLD_ACCEL:
      self.time_since_accel_request = 0.0
    else:
      self.time_since_accel_request = min(self.time_since_accel_request + self.dt, _VLE_SHORTFALL_HOLD_TIME)

    torque_at_floor = feedback["brake_at_min"] and (brake_torque is None or brake_torque <= EXPLORER_BRAKE_RELEASE_TORQUE)
    if not self.brake_request:
      self.mild_release_dwell = 0.0
      if self.time_since_accel_request < _VLE_SHORTFALL_HOLD_TIME:
        self.shortfall = 0.0
      elif accel_meas_valid:
        self.shortfall = max(0.0, self.shortfall + (accel_meas - accel - _VLE_SHORTFALL_OFFSET) * self.dt)
      pos_accel_gate = not (accel_meas_valid and accel_meas > EXPLORER_BRAKE_ONSET_POS_ACCEL and accel > EXPLORER_BRAKE_ONSET_MILD_REQ)
      propulsion_min_time = float(np.interp(v_ego, _VLE_PROPULSION_MIN_TIME_BP, _VLE_PROPULSION_MIN_TIME_V))
      if accel <= EXPLORER_PROPULSION_SAT_ACCEL:
        propulsion_min_time = min(propulsion_min_time, EXPLORER_PROPULSION_SAT_MIN_TIME)
      propulsion_at_min = feedback["propulsion_at_min"] and self.propulsion_time >= propulsion_min_time - self.dt / 2
      # Uphill MIN_GAS clamp saturation: AccPrpl_A_Rq is hard-clamped at MIN_GAS (-0.50 m/s^2), so on uphill grades
      # where gravity + coasting hold ~-0.45..-0.50 m/s^2 the PCM keeps PrplTqMnSat=0 even while accel demands <= -0.60.
      # Latch D=1 once accel <= -0.60 with >= 0.10 m/s^2 measured deficit continuously for 0.15 s.
      min_gas_deficit = (accel_meas_valid and accel <= EXPLORER_MIN_GAS_SAT_ACCEL
                         and accel_meas - accel >= EXPLORER_MIN_GAS_SAT_MARGIN - 1e-9)
      self.min_gas_sat_time = (min(self.min_gas_sat_time + self.dt, EXPLORER_PROPULSION_SAT_MIN_TIME)
                               if min_gas_deficit else 0.0)
      min_gas_clamped = self.min_gas_sat_time >= EXPLORER_PROPULSION_SAT_MIN_TIME - self.dt / 2
      rearmed = self.low_for >= EXPLORER_REARM_TIME - self.dt / 2  # require 0.1 s low bits before re-latching
      if below_coasting and pos_accel_gate and (propulsion_at_min or min_gas_clamped or self.shortfall >= EXPLORER_SHORTFALL_V) and rearmed:
        self.brake_request = True
        self.min_gas_sat_time = 0.0
        self.cancel_pulse_spent = False
      return False

    # 0x213 measured accel lags ~200 ms: while ABS is still actively braking and setpoint still asks for braking,
    # do not start a release from the lagging gap
    want_release = (accel_meas_valid and accel > accel_meas + _VLE_BRAKE_RELEASE_MARGIN
                    and not (feedback["brake_active"] and accel < 0.0))
    # No braking wanted (setpoint >= 0) while moving or at floor / Coast Downhills coasting: begin clean release bleed
    want_release = want_release or (accel >= 0.0 and (v_ego > EXPLORER_MOVING_FLOOR_MIN_SPEED or torque_at_floor or is_coasting))
    if want_release and accel < 0.0:
      self.mild_release_dwell = min(self.mild_release_dwell + self.dt, EXPLORER_MILD_RELEASE_DWELL)
    else:
      self.mild_release_dwell = 0.0
    self.brake_release_wait = self.brake_release_wait + self.dt if (want_release and feedback["brake_at_min"]) else 0.0
    release_timed_out = self.brake_release_wait >= EXPLORER_BRAKE_RELEASE_TIMEOUT - self.dt / 2
    stuck_above = self.brake_above_frames * self.dt >= _VLE_BRAKE_ABOVE_MEASURED_TIME - self.dt / 2
    floor_ready = torque_at_floor and (accel >= 0.0 or self.mild_release_dwell >= EXPLORER_MILD_RELEASE_DWELL - self.dt / 2)
    if want_release and (floor_ready or release_timed_out or stuck_above):
      self.reset()
      self.low_for = 0.0
      return False
    return want_release

  def _step_active_braking(self, accel: float, v_ego: float, accel_meas: float, accel_meas_valid: bool,
                           brake_min: float, brake_just_latched: bool, brake_active: bool,
                           stop_active: bool, want_release: bool = False) -> tuple[float, float, bool, bool, bool]:
    gas = CarControllerParams.INACTIVE_GAS
    if brake_just_latched:
      # Start the same ramp at measured acceleration when braking begins.
      self.brake_accel = max(accel_meas, accel) if accel_meas_valid else accel
      self.brake_release_wait = 0.0
      self.mild_release_dwell = 0.0
      self.brake_unanswered_time = 0.0

    brake_target = accel
    if not brake_just_latched and want_release and accel_meas_valid and v_ego > EXPLORER_MOVING_FLOOR_MIN_SPEED:
      # Command strictly above measured accel while waiting for Continental ABS to bleed <= 20 Nm on steep downhills
      # (0.35 m/s^2 stays strictly below _VLE_BRAKE_ABOVE_MEASURED = 0.70 m/s^2).
      brake_target = min(max(accel, accel_meas + EXPLORER_RELEASE_BLEED_MARGIN), CarControllerParams.ACCEL_MAX)

    fall_rate = EXPLORER_BRAKE_FALL_EMERGENCY_RATE if brake_target < EXPLORER_BRAKE_FALL_EMERGENCY_ACCEL else EXPLORER_BRAKE_FALL_RATE
    rise_rate = float(np.interp(v_ego, _VLE_BRAKE_RISE_BP, _VLE_BRAKE_RISE_V))
    request = rate_limit(brake_target, self.brake_accel, -fall_rate * self.dt, rise_rate * self.dt)
    self.brake_accel = float(np.clip(request, brake_min, CarControllerParams.ACCEL_MAX))
    self.brake_above_frames = (self.brake_above_frames + 1
                               if (accel_meas_valid and self.brake_accel > accel_meas + _VLE_BRAKE_ABOVE_MEASURED) else 0)
    self.propulsion_time = 0.0
    self.low_for = 0.0
    self.launch = False

    if accel_meas_valid and self.brake_accel < accel_meas - 0.1 and not (brake_active or stop_active):
      # After 0.5 s without brake feedback, drop the request for 0.1 s before trying again.
      self.brake_unanswered_time += self.dt
      if self.brake_unanswered_time >= EXPLORER_UNANSWERED_TIME - self.dt / 2:
        self.reset()
        self.need_rearm = True
        self.low_for = 0.0
        return gas, 0.0, False, False, False
    else:  # ABS acknowledged braking or demand is mild: reset watchdog timer
      self.brake_unanswered_time = 0.0
    return gas, self.brake_accel, True, False, self.brake_accel <= EXPLORER_PRECHARGE_ACCEL

  def _step_launch(self, accel: float, brake_torque: float | None,
                   stop_active: bool, accel_due_to_pitch: float) -> tuple[float, float, bool, bool, bool]:
    self.launch_time += self.dt
    self.propulsion_time += self.dt
    brake_holding = stop_active or (brake_torque is not None and brake_torque > EXPLORER_LAUNCH_HOLD_TORQUE)
    bleed_gas_cap = (EXPLORER_LAUNCH_DOWNHILL_GAS_CAP if accel_due_to_pitch < EXPLORER_LAUNCH_DOWNHILL_PITCH
                     else EXPLORER_LAUNCH_FLAT_GAS_CAP)
    if accel <= 0.0:  # setpoint dropped non-positive during launch: reset ramp and coast
      self.launch_gas = 0.0
      self.launch_stall_time = 0.0
      self.launch_torque_history.clear()
      if not brake_holding:
        self.launch = False
      return max(accel, CarControllerParams.MIN_GAS), 0.0, False, False, False

    if brake_holding:  # ABS still holding/bleeding brake pressure
      if brake_torque is not None:
        self.launch_torque_history.append(brake_torque)
      actively_bleeding = (brake_torque is not None and len(self.launch_torque_history) >= 2 and
                           (self.launch_torque_history[0] - brake_torque) >= EXPLORER_LAUNCH_BLEED_DROP)
      if accel_due_to_pitch > EXPLORER_LAUNCH_CLIMB_PITCH:  # uphill grade: provide climb feed-forward + ramp
        gas_cap = max(0.35 + accel_due_to_pitch, 0.35 + EXPLORER_LAUNCH_HOLD_RAMP_RATE * self.launch_time)
      else:  # flat or downhill: stay at bleed_gas_cap while torque drops, else ramp after 0.40 s stall delay
        if actively_bleeding:
          if self.launch_stall_time <= EXPLORER_LAUNCH_HOLD_RAMP_DELAY:
            self.launch_stall_time = 0.0
        else:
          self.launch_stall_time += self.dt
        overtime = max(0.0, self.launch_stall_time - EXPLORER_LAUNCH_HOLD_RAMP_DELAY)
        gas_cap = bleed_gas_cap + EXPLORER_LAUNCH_HOLD_RAMP_RATE * overtime
      self.launch_gas = min(accel, gas_cap)
      return self.launch_gas, 0.0, False, False, False

    # Hold released: ramp gas smoothly at 2.0 m/s^3 to planner setpoint
    ramp_base = max(self.launch_gas, min(accel, bleed_gas_cap))
    gas_out = min(accel, ramp_base + EXPLORER_LAUNCH_RELEASE_RATE * self.dt)
    self.launch_gas = gas_out
    if gas_out >= accel - 1e-6:  # caught up to planner setpoint: exit launch shaping
      self.launch = False
    return gas_out, 0.0, False, False, False

  def _step_propulsion(self, accel: float, v_ego: float, accel_meas: float, accel_meas_valid: bool,
                       brake_min: float, brake_torque: float | None, stop_active: bool,
                       feedback: dict) -> tuple[float, float, bool, bool, bool]:
    gas = CarControllerParams.INACTIVE_GAS
    if feedback["brake_active"] or not feedback["brake_at_min"] or stop_active:
      # Wait for ABS brakes to unload before commanding propulsion torque
      self.propulsion_time = 0.0
      return gas, 0.0, False, False, False
    residual = brake_torque is not None and brake_torque > EXPLORER_BRAKE_RELEASE_TORQUE
    if not residual:
      self.cancel_pulse_spent = False
    elif v_ego > EXPLORER_CANCEL_PULSE_MIN_SPEED and not self.cancel_pulse_spent:
      if accel > 0.0:
        self.cancel_pulse_spent = True
        self.cancel_pulse_frames = EXPLORER_CANCEL_PULSE_FRAMES
        return self._cancel_pulse(accel, accel_meas, accel_meas_valid, brake_min)
      self.propulsion_time = 0.0
      return gas, 0.0, False, False, False
    self.propulsion_time += self.dt
    return max(accel, CarControllerParams.MIN_GAS), 0.0, False, False, False

  def update(self, long_active: bool, accel: float, v_ego: float, stopping: bool, standstill: bool,
             feedback: dict, accel_due_to_pitch: float = 0.0,
             is_coasting: bool = False) -> tuple[float, float, bool, bool, bool]:
    """50 Hz ACCDATA step: returns (gas, brake_accel, decel_bit, stop_bit, precharge_bit)."""
    cruise_active = feedback.get("cruise_active", True)
    override = feedback.get("override", False)
    gas_pressed = feedback.get("gas_pressed", False)
    brake_pressed = feedback.get("brake_pressed", False)

    if not long_active or not cruise_active or override or brake_pressed:
      return self._handle_inactive(cruise_active, override, gas_pressed, brake_pressed)

    if self.need_rearm:  # hold all brake bits low for 0.1 s after disengage/watchdog before commanding
      self.low_for = min(self.low_for + self.dt, EXPLORER_REARM_TIME)
      self._tick_override_launch_timer()
      if self.low_for >= EXPLORER_REARM_TIME - self.dt / 2:
        self.need_rearm = False
      return CarControllerParams.INACTIVE_GAS, 0.0, False, False, False

    accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    accel_meas = feedback["accel"]
    accel_meas_valid = abs(accel_meas) < ACCEL_MEAS_MAX_VALID
    brake_min = float(np.interp(v_ego, _VLE_BRAKE_MIN_BP, _VLE_BRAKE_MIN_V))
    brake_torque = feedback.get("brake_torque")
    stop_active = feedback.get("stop_active", False)

    if self.override_launch and stopping:  # check post-gas-tap launch guard before re-entering stopping
      if (guard_out := self._handle_override_launch(accel, v_ego, standstill, stop_active, brake_torque)) is not None:
        return guard_out

    # never hold at rest on decel alone; route near-rest non-positive demand into stopping hold
    hold_at_rest = v_ego < EXPLORER_HOLD_AT_REST_SPEED and accel <= 0.0 and (self.brake_request or self.stopping_last)
    if stopping or hold_at_rest:
      return self._handle_stopping(accel, v_ego, brake_min, stop_active, feedback["stopped"])

    if self.stopping_last:  # leaving stopping on a single frame; arm launch shaping if stop bit was sent
      self.stopping_last = False
      if self.stop_bit_sent:
        self.launch = self.launch or feedback["stopped"] or stop_active
        self.stop_bit_sent = False
        self.reset()
        self.low_for = 0.0
        self._reset_launch()

    if standstill:  # PCM standstill active: hold neutral output while waiting for resume
      self.propulsion_time = 0.0
      self.min_gas_sat_time = 0.0
      self.cancel_pulse_frames = 0
      self._tick_override_launch_timer()
      self.low_for = min(self.low_for + self.dt, EXPLORER_REARM_TIME)
      return CarControllerParams.INACTIVE_GAS, 0.0, False, False, False
    self._reset_override_launch()

    if self.launch and (feedback["brake_active"] or v_ego > _VLE_LAUNCH_END_SPEED):
      # Exit launch shaping once rolling past 2.0 m/s or if brakes become active again
      self.launch = False

    was_braking = self.brake_request
    want_release = self._update_brake_latch(accel, v_ego, accel_meas, accel_meas_valid, brake_torque, feedback, is_coasting)
    if self.cancel_pulse_frames:
      return self._cancel_pulse(accel, accel_meas, accel_meas_valid, brake_min)
    if self.brake_request:
      return self._step_active_braking(accel, v_ego, accel_meas, accel_meas_valid, brake_min,
                                       not was_braking, feedback["brake_active"], stop_active, want_release=want_release)

    self.low_for = min(self.low_for + self.dt, EXPLORER_REARM_TIME)  # all brake bits low on this frame
    if not self.launch and stop_active and not feedback["brake_active"] and v_ego <= _VLE_LAUNCH_END_SPEED:
      # ABS standstill hold still active while trying to pull away: engage launch shaping
      self.launch = True
      self._reset_launch()
    if self.launch:  # stop-and-go launch shaping branch
      return self._step_launch(accel, brake_torque, stop_active, accel_due_to_pitch)

    return self._step_propulsion(accel, v_ego, accel_meas, accel_meas_valid, brake_min,
                                 brake_torque, stop_active, feedback)
