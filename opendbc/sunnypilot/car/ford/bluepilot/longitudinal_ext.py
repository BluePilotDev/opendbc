"""
BluePilot (full BluePilot only): Ford highway following, from BluePilot 7.

On top of upstream's accel/gas, above 50 mph (off again below 45) it classifies the lead as gaining,
pacing or trailing and limits gas and accel for each, rate-limits the start of braking unless a
collision is close, and replaces upstream's brake request with separate brake and pre-charge
hysteresis. Applies only while openpilot longitudinal is active.

Called at 50 Hz from the longitudinal block of opendbc/car/ford/carcontroller.py. The lead comes
from CarControlSP.leadOne (sunnypilot copies radarState.leadOne into it); the settings from
CarControlSP.params (BPX_LONG_PARAMS), which the host publishes.
"""
from collections import deque, namedtuple

import numpy as np

from opendbc.car.ford.values import CAR, CarControllerParams
from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import FORD_FLAG_BP_HEV_CLUSTER_DATA
from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool
from opendbc.sunnypilot.car.ford.bluepilot.values_bp import (FORD_REGEN_MASS_DEFAULT_KG, FORD_REGEN_MASS_KG, REGEN_MIN_GAS,
                                                             FordSafetyFlagsBP)

# setting: BP7's default when the host doesn't publish it
BPX_LONG_PARAMS = {
  "disable_BP_long_UI": False,
  "disable_downhill_comp_UI": False,
  "BPLongRegenBlend": False,
}

MAX_URBAN_SPEED_MPH = 45.0
FOLLOWING_ACCEL_ROC = 0.002  # max accel change per step in following mode
# with no lead, a planner slowdown down to this is coasted (BP7); a firmer one is braked for, so a red light, a curve
# or a lower limit is braked for above 50 mph too. Compared with the planner's own demand (CC.actuators.accel): the
# request this extension gets is already rate limited against the last one sent, which from coasting is 0
NO_LEAD_COAST_BAND = -0.5  # m/s^2

# The brake-onset limit lets the car coast up to a slower lead. It's skipped when coasting can't stop the closing in
# time: matching the lead's speed before the gap falls to MIN_GAP_DIST + MIN_GAP_TIME would take more than COAST_DECEL.
COAST_DECEL = -0.4  # m/s^2
MIN_GAP_DIST = 4.0  # m
MIN_GAP_TIME = 0.8  # s

# brake and pre-charge hysteresis, m/s^2
BRAKE_ACTUATE_TARGET = -0.14
BRAKE_ACTUATE_RELEASE = -0.06
PRECHARGE_ACTUATE_TARGET = -0.12
PRECHARGE_ACTUATE_RELEASE = -0.06

INACTIVE_GAS = CarControllerParams.INACTIVE_GAS
MIN_GAS = CarControllerParams.MIN_GAS

# Regen coasting: decel goes through a negative propulsion request (regen) and the brake flag only comes in for real
# braking. Thresholds are on pitch-compensated accel: flag on below `on`, off above `off`.
BrakeThresholds = namedtuple('BrakeThresholds', ['on', 'off'])
BRAKE_STOCK = BrakeThresholds(on=BRAKE_ACTUATE_TARGET, off=BRAKE_ACTUATE_RELEASE)
BRAKE_REGEN = BrakeThresholds(on=-0.55, off=-0.40)  # panda floor at MIN_GAS
# Hybrid: regen flattens out past a request of about -0.25 (-0.5 delivers about -0.34), and the car blends its own regen into
# a light brake request, so the brake flag comes in earlier than on an EV. Measured on the F-150 hybrid.
BRAKE_REGEN_HYBRID = BrakeThresholds(on=-0.30, off=-0.15)
REGEN_EV_CARS = (CAR.FORD_F_150_LIGHTNING_MK1, CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_MUSTANG_MACH_E_MK1_5)
REGEN_MIN_SPEED = 3.0  # m/s; below this (and when stopping) regen is off

# Deep regen. On the Mach-E the car delivers ~0.63-0.66x of a propulsion request (+ drag), so a planned decel
# deeper than REGEN_CAL_KNEE is requested REGEN_CAL_SLOPE times deeper. Everything else works in planned-decel units.
REGEN_CAL_KNEE = 0.3
REGEN_CAL_SLOPE = 1.5
REGEN_LIMIT_MARGIN = 0.95  # share of the pack's charge-power limit regen is assumed to use
FRICTION_BACKUP_MIN_REQUEST = 0.3  # m/s^2: the failing-regen backup needs at least this much brake request


def required_decel(d_rel, v_rel, v_lead, a_lead):
  """Accel that brings the closing speed to zero at the minimum gap, if the lead keeps its current accel."""
  room = max(d_rel - (MIN_GAP_DIST + MIN_GAP_TIME * max(v_lead, 0.)), 0.5)
  closing = -v_rel
  return a_lead - closing * abs(closing) / (2 * room)


def regen_request(decel):
  """Propulsion request (negative) that makes the car decelerate by the planned `decel` (negative)."""
  if decel >= -REGEN_CAL_KNEE:
    return decel
  return -(REGEN_CAL_KNEE + (-decel - REGEN_CAL_KNEE) * REGEN_CAL_SLOPE)


def regen_decel(request):
  """Inverse of regen_request."""
  if request >= -REGEN_CAL_KNEE:
    return request
  return -(REGEN_CAL_KNEE + (-request - REGEN_CAL_KNEE) / REGEN_CAL_SLOPE)


REGEN_PLAN_FLOOR = regen_decel(REGEN_MIN_GAS)  # deepest planned decel propulsion regen covers: -1.167
BRAKE_REGEN_DEEP = BrakeThresholds(on=REGEN_PLAN_FLOOR - 0.05, off=REGEN_PLAN_FLOOR + 0.1)


def regen_floor(panda_floor, limit_kw, v_ego, mass_kg):
  """Deepest regen to ask for: the panda's floor, or shallower when the pack can't absorb it. None limit: the floor."""
  if limit_kw is None:
    return panda_floor
  return max(panda_floor, -REGEN_LIMIT_MARGIN * limit_kw * 1000. / (mass_kg * max(v_ego, 1.)))


def regen_thresholds(floor, panda_floor, hybrid=False):
  """Brake flag thresholds: the friction brakes take over just past what regen can do."""
  base = BRAKE_REGEN_DEEP if panda_floor == REGEN_PLAN_FLOOR else BRAKE_REGEN_HYBRID if hybrid else BRAKE_REGEN
  if floor <= panda_floor:
    return base
  on = float(np.clip(floor - 0.05, base.on, BRAKE_STOCK.on))
  return BrakeThresholds(on=on, off=float(np.clip(on + 0.15, base.off, BRAKE_STOCK.off)))


class RegenShortfallMonitor:
  """Flags regen that clearly under-delivers (aEgo vs the modeled answer to the request, held 2 s)."""
  DT = 0.02  # 50 Hz
  DELAY_FRAMES = 8
  K = DT / (0.3 + DT)
  MIN_DECEL = 0.25
  SHORTFALL = 0.35  # m/s^2 less decel than expected
  HOLD_FRAMES = 100

  def __init__(self):
    self.reset(0.0)

  def reset(self, a_ego):
    self.history = deque([a_ego] * self.DELAY_FRAMES, maxlen=self.DELAY_FRAMES)
    self.expected = a_ego
    self.count = 0

  def update(self, regen_cmd, a_ego):
    self.expected += self.K * (self.history[0] - self.expected)
    self.history.append(regen_cmd)
    short = self.expected < -self.MIN_DECEL and (a_ego - self.expected) > self.SHORTFALL
    self.count = self.count + 1 if short else 0
    return self.count >= self.HOLD_FRAMES


class LongitudinalExt:
  def __init__(self, CP=None, CP_SP=None):
    self.bp_accel_last = 0.0
    self.bp_speed_allow = False
    self.op_brake_actuate_last = False
    self.no_lead_braking = False
    self.no_lead_brake_bits = False
    self.accel_pred = INACTIVE_GAS  # AccPrpl_A_Pred to send: mirrors gas under regen coasting
    self.regen_brake_on = False
    self.regen_monitor = RegenShortfallMonitor()
    self.regen_capable = CP is not None and bool(CP.flags & FORD_FLAG_BP_HEV_CLUSTER_DATA)  # hybrid/EV: ICE has no regen
    self.regen_hybrid = self.regen_capable and CP is not None and CP.carFingerprint not in REGEN_EV_CARS
    # the panda's gas floor is fixed at init: never go deeper than it
    self.deep_regen_allowed = CP_SP is not None and bool(CP_SP.safetyParam & FordSafetyFlagsBP.REGEN_BLEND)
    self.regen_mass_kg = FORD_REGEN_MASS_KG.get(CP.carFingerprint if CP is not None else None, FORD_REGEN_MASS_DEFAULT_KG)

  def _regen(self, CS, accel, gas, accel_due_to_pitch):
    """Regen coasting on the final request. Returns (gas, brake_actuate, gas_floor)."""
    deep = self.deep_regen_allowed
    gas_floor = REGEN_MIN_GAS if deep else MIN_GAS
    plan_floor = REGEN_PLAN_FLOOR if deep else MIN_GAS
    floor = regen_floor(plan_floor, getattr(getattr(CS, 'bp', None), 'regen_power_limit_kw', None), CS.out.vEgo, self.regen_mass_kg)
    thresholds = regen_thresholds(floor, plan_floor, self.regen_hybrid)
    accel_pitch = accel + accel_due_to_pitch
    if accel_pitch > thresholds.off:
      self.regen_brake_on = False
    elif accel_pitch < thresholds.on:
      self.regen_brake_on = True

    regen_only = False
    if not self.regen_brake_on:
      decel_req = min(accel, gas)  # any negative request is braking: gas is never positive while decelerating
      if decel_req < 0.0:
        gas = max(decel_req, floor)
        regen_only = gas < 0.0
    # backup: regen clearly under-delivering -> friction brakes, only when there is a real brake request for them
    if regen_only and self.regen_monitor.update(gas, CS.out.aEgo) and accel_pitch < -FRICTION_BACKUP_MIN_REQUEST:
      self.regen_brake_on = True
    if not regen_only:
      self.regen_monitor.reset(CS.out.aEgo)
    if deep and regen_only:
      gas = max(regen_request(gas), gas_floor)
    if self.regen_brake_on or gas < gas_floor:
      gas = INACTIVE_GAS
    return gas, self.regen_brake_on, gas_floor

  def update(self, CC, CC_SP, CS, op_accel: float, op_gas: float, accel_due_to_pitch: float, stopping: bool = False):
    """Returns (accel, gas, brake_actuate, precharge_actuate) for the ACCDATA message. op_gas is the raw planner
    request; with regen coasting off, one below the panda's floor means propulsion off."""
    regen_active = (published_bool(CC_SP, "BPLongRegenBlend", BPX_LONG_PARAMS) and self.regen_capable and CC.longActive and
                    not stopping and CS.out.vEgo > REGEN_MIN_SPEED)
    if not regen_active and op_gas < MIN_GAS:
      op_gas = INACTIVE_GAS
    disable_bp_long = published_bool(CC_SP, "disable_BP_long_UI", BPX_LONG_PARAMS)
    if published_bool(CC_SP, "disable_downhill_comp_UI", BPX_LONG_PARAMS) and accel_due_to_pitch < 0:
      accel_due_to_pitch = 0.

    accel_pitch_compensated = op_accel + accel_due_to_pitch
    op_brake_actuate = self.op_brake_actuate_last
    if accel_pitch_compensated > BRAKE_ACTUATE_RELEASE or not CC.longActive:
      op_brake_actuate = False
    elif accel_pitch_compensated < BRAKE_ACTUATE_TARGET:
      op_brake_actuate = True

    # speed deadband: engage above 50 mph, disallow below 45 mph
    v_ego_mph = CS.out.vEgo * 2.23694
    if v_ego_mph > MAX_URBAN_SPEED_MPH + 5:
      self.bp_speed_allow = True
    if v_ego_mph < MAX_URBAN_SPEED_MPH:
      self.bp_speed_allow = False

    accel, gas = op_accel, op_gas
    brake_actuate = precharge_actuate = op_brake_actuate
    if disable_bp_long or not CC.longActive:
      self.no_lead_braking = self.no_lead_brake_bits = False   # nothing carried across the bypass or a disengage
    if not disable_bp_long:
      lead = CC_SP.leadOne if CC_SP.leadOne.status else None
      v_ego = max(CS.out.vEgo, 0.5)
      lead_time_sec = 999.0
      v_rel = v_lead = 0.0
      if lead is not None:
        v_rel, v_lead = float(lead.vRel), float(lead.vLead)
        if lead.dRel > 0:
          lead_time_sec = float(lead.dRel) / v_ego
      lead_time_sec = float(np.clip(lead_time_sec, 0.0, 999.0))

      ttc_sec = 120.0
      if lead is not None:
        ttc_sec = float(lead.dRel) / -v_rel if (lead.dRel > 0 and v_rel < 0) else 60.0
      ttc_sec = float(np.clip(ttc_sec, 0.2, 120.0))

      # gas/accel limits by lead state: gaining, pacing or trailing
      min_gas = max_gas = op_gas
      min_accel = max_accel = op_accel
      # with no lead, braking starts once the planner's demand is past the coasting band and goes on, following the
      # planner, until its request is back above the brake release; one threshold for both let a demand wavering at
      # the band release the brakes in a frame
      if lead is not None or not CC.longActive:
        self.no_lead_braking = False
      elif CC.actuators.accel < NO_LEAD_COAST_BAND:
        self.no_lead_braking = True
      elif op_accel > BRAKE_ACTUATE_RELEASE:
        self.no_lead_braking = False
      no_lead_brake = self.no_lead_braking
      if lead is not None:
        if v_rel < -0.1:  # gaining: no gas within 1.5 s
          if lead_time_sec < 1.5:
            min_gas = max_gas = 0.0
        elif v_rel <= 0.1:  # pacing: capped gas
          # 0.2 m/s^2 plus the slope, held at the floor of 0: on a downhill steeper than about 2 % 0.2 + slope goes
          # below 0, and the clip below would then send that negative cap as the gas request
          min_gas = 0.0
          max_gas = max(min_gas, 0.2 + accel_due_to_pitch)
      elif not no_lead_brake:
        # no lead: BP7 coasts through a gentle slowdown instead of braking. It held the brake request at 0 for any
        # slowdown, so above 50 mph nothing without a lead was braked for; a firmer one now goes through as the car
        # controller rate limits it (3.5 m/s^3 from coasting)
        min_accel = max_accel = 0
      else:
        # braking with no lead: the request on this brake channel, never above 0 (the car controller's request can still
        # be positive when braking starts from acceleration, review: Gemini)
        min_accel = max_accel = min(op_accel, 0.)

      bp_gas = float(np.clip(op_gas, min_gas, max_gas))
      bp_accel = float(np.clip(op_accel, min_accel, max_accel))

      # dampen the initial brake hit unless a collision is close or coasting can't match the lead's speed in time;
      # the ramp starts at 0 at most, so a wound-up positive request doesn't delay braking. Not when braking with no
      # lead: this ramp, 0.1 m/s^2 per second, held braking back for a red light
      coast_too_slow = (lead is not None and lead.dRel > 0 and
                        required_decel(float(lead.dRel), v_rel, v_lead, float(lead.aLeadK)) < COAST_DECEL)
      if not no_lead_brake and ttc_sec > 8.0 and lead_time_sec > 0.5 and not coast_too_slow:
        bp_accel = float(np.clip(bp_accel, min(self.bp_accel_last, 0.0) - FOLLOWING_ACCEL_ROC, 999))

      bp_brake_actuate = bp_accel < BRAKE_ACTUATE_TARGET
      bp_precharge_actuate = bp_accel < PRECHARGE_ACTUATE_TARGET
      if no_lead_brake:
        # braking with no lead passes the planner's request through, which eases off through these thresholds: the
        # brake and pre-charge bits take a latch with hysteresis (on at -0.14, off at -0.06, pitch compensated as the
        # base's) that starts cleared with each no-lead braking, so nothing earlier carries in
        if bp_accel + accel_due_to_pitch < BRAKE_ACTUATE_TARGET:
          self.no_lead_brake_bits = True
        elif bp_accel + accel_due_to_pitch > BRAKE_ACTUATE_RELEASE:
          self.no_lead_brake_bits = False
        bp_brake_actuate = bp_precharge_actuate = self.no_lead_brake_bits
      else:
        self.no_lead_brake_bits = False

      apply_bp_long = (self.bp_speed_allow and not CS.out.gasPressed and not CS.out.brakePressed and
                       (lead is None or v_lead * 2.23694 > 40.0))
      if apply_bp_long and CC.longActive:
        accel, gas = bp_accel, bp_gas
        brake_actuate, precharge_actuate = bp_brake_actuate, bp_precharge_actuate
      self.bp_accel_last = bp_accel

    gas_floor = MIN_GAS
    self.accel_pred = INACTIVE_GAS
    if regen_active:
      gas, brake_actuate, gas_floor = self._regen(CS, accel, gas, accel_due_to_pitch)
      precharge_actuate = brake_actuate
      self.accel_pred = gas
    else:
      self.regen_brake_on = False

    # no brake and gas at the same time
    if brake_actuate:
      gas = CarControllerParams.INACTIVE_GAS

    # clip to the panda's ACCDATA limits
    accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    if gas != CarControllerParams.INACTIVE_GAS:
      gas = float(np.clip(gas, gas_floor, CarControllerParams.ACCEL_MAX))

    self.op_brake_actuate_last = op_brake_actuate
    return accel, gas, brake_actuate, precharge_actuate
