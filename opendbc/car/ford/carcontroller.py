import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, apply_hysteresis, structs
from opendbc.car.ford import fordcan
from opendbc.car.ford.values import CarControllerParams, FordFlags, CAR
from opendbc.car.interfaces import CarControllerBase, V_CRUISE_MAX
from opendbc.safety import ALTERNATIVE_EXPERIENCE  # BluePilot
from opendbc.bluepilot_lateral.hosts.sunnypilot.lateral import BluePilotLateral  # BluePilot
from opendbc.bluepilot_lateral.can.fordcan_ext import with_angle_mode_bits  # BluePilot
from opendbc.sunnypilot.car.ford.bluepilot import fordcan_ext  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.bluepilot.firmware_long import FirmwareLongitudinal, firmware_long_enabled  # BluePilot
from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import LongitudinalExt  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.bluepilot.icbm import IcbmExt  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.bluepilot.hud_ext import HudExt  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.bluepilot.lka_ext import LkaExt  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.bluepilot import turn_request  # BluePilot (bp-full)

LongCtrlState = structs.CarControl.Actuators.LongControlState
VisualAlert = structs.CarControl.HUDControl.VisualAlert

def anti_overshoot(apply_curvature, apply_curvature_last, v_ego):
  diff = 0.1
  tau = 5  # 5s smooths over the overshoot
  dt = DT_CTRL * CarControllerParams.STEER_STEP
  alpha = 1 - np.exp(-dt / tau)

  lataccel = apply_curvature * (v_ego ** 2)
  last_lataccel = apply_curvature_last * (v_ego ** 2)
  last_lataccel = apply_hysteresis(lataccel, last_lataccel, diff)
  last_lataccel = alpha * lataccel + (1 - alpha) * last_lataccel

  output_curvature = last_lataccel / (max(v_ego, 1) ** 2)

  return float(np.interp(v_ego, [5, 10], [apply_curvature, output_curvature]))


def apply_creep_compensation(accel: float, v_ego: float) -> float:
  creep_accel = np.interp(v_ego, [1., 3.], [0.6, 0.])
  creep_accel = np.interp(accel, [0., 0.2], [creep_accel, 0.])
  accel -= creep_accel
  return float(accel)


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.CAN = fordcan.CanBus(CP)
    self.bp = BluePilotLateral(CP, CP_SP, self.packer, self.CAN)  # BluePilot
    self.bp_long = LongitudinalExt(CP, CP_SP)  # BluePilot (bp-full)
    self.bp_icbm = IcbmExt()  # BluePilot (bp-full)
    self.bp_hud = HudExt(CP)  # BluePilot (bp-full)
    self.bp_lka = LkaExt(CP)  # BluePilot (bp-full): Ford's own lane keeping while openpilot isn't steering

    self.apply_curvature_last = 0
    self.anti_overshoot_curvature_last = 0
    self.accel = 0.0
    self.gas = 0.0
    self.bp_brake_actuate = False  # BluePilot (bp-full): for the braking indicator
    self.firmware_long: FirmwareLongitudinal | None = None  # BluePilot
    self.brake_request = False
    self.main_on_last = False
    self.lkas_enabled_last = False
    self.steer_alert_last = False
    self.lead_distance_bars_last = None
    self.distance_bar_frame = 0

  def update(self, CC, CC_SP, CS, now_nanos):
    can_sends = []
    bp_active = self.bp.update(CC_SP)  # BluePilot

    actuators = CC.actuators
    hud_control = CC.hudControl

    main_on = CS.out.cruiseState.available
    steer_alert = hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
    fcw_alert = hud_control.visualAlert == VisualAlert.fcw

    # BluePilot (bp-full): drop the sender's state when the host turns it off
    if firmware_long_enabled(self.CP, CC_SP):
      if self.firmware_long is None:
        self.firmware_long = FirmwareLongitudinal(self.CP)
    else:
      self.firmware_long = None
    suppress_resume = self.firmware_long is not None and self.firmware_long.resume.suppress_resume_button(CC, CS)
    # End BluePilot

    ### acc buttons ###
    if CC.cruiseControl.cancel:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, cancel=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, cancel=True))
    elif CC.cruiseControl.resume and (self.frame % CarControllerParams.BUTTONS_STEP) == 0:
      if not suppress_resume:  # BluePilot: allow the F-150 PCM to resume first
        can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, resume=True))
        can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, resume=True))
    # if stock lane centering isn't off, send a button press to toggle it off
    # the stock system checks for steering pressed, and eventually disengages cruise control
    # BluePilot: held like a real press (a single frame took the camera 26 s or more), only while engaged and not on openpilot longitudinal
    elif ((CC.enabled or CC.latActive) and not self.CP.openpilotLongitudinalControl and CS.acc_tja_status_stock_values["Tja_D_Stat"] != 0
          and (self.frame % CarControllerParams.TJA_PRESS_STEP) < CarControllerParams.TJA_PRESS_FRAMES):
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, tja_toggle=True))
    can_sends.extend(self.bp_icbm.update(CC_SP, CS, self.packer, self.CAN, self.frame))  # BluePilot (bp-full): ICBM set-speed presses
    can_sends.extend(CS.bp_mads_main_off.update_controller(CC, CC_SP, CS, self.packer, self.CAN, self.frame))  # BluePilot (bp-full): TRON main ends MADS

    # send lka msg at 33Hz
    # BluePilot (bp-full): upstream's where the status isn't read; elsewhere openpilot's own from the frame it starts
    # sending one, ahead of that frame's steering message (lka_ext.py)
    lka_sends = self.bp_lka.update(CC, CS, self.packer, self.CAN, (self.frame % CarControllerParams.LKA_STEP) == 0)
    # BluePilot (bp-full): on TRON, the turn request holds the blinker through openpilot's lane change (turn_request.py)
    lka_turn_request = turn_request.turn_request(self.CP, CC, CC_SP)
    lka_sends = [turn_request.with_turn_request(msg, lka_turn_request) for msg in lka_sends]
    # BluePilot: BluePilot's own lateral (classic) tells the panda in that frame whether angle mode is engaged
    # (bluepilot_lateral/can/LANE_ASSIST_DATA1.md). Byte 4 is shared with the turn request: angle mode is bit 0, the
    # turn request bits 3-4, and each keeps the other's bits
    lka_bits = self.bp.lka_bits() if bp_active else None
    if lka_bits is not None:
      lka_sends = [with_angle_mode_bits(msg, *lka_bits) for msg in lka_sends]
    can_sends.extend(lka_sends)

    ### lateral control ###
    # send steer msg at 20Hz
    if bp_active and (self.frame % CarControllerParams.STEER_STEP) == 0:  # BluePilot
      lat_sends, self.apply_curvature_last = self.bp.step_lateral(CC, CS, self.apply_curvature_last)
      can_sends.extend(lat_sends)
    elif (self.frame % CarControllerParams.STEER_STEP) == 0:
      # BluePilot: with sunnypilot's MADS on, lateral-only or with openpilot engaged too, the stock path stops asking once
      # the panda withdraws lateral control (a MADS exit there, such as safety_tick's on a lagging safety message), as
      # the BluePilot path does: the refused frames until the host's own latActive ends are a gap the module times out
      # on (LJ9C-GA, confirmed: 1 s, then 5 s to come back). With MADS off it is comma's controller, unchanged (lateral-only
      # engagement is MADS's, so not CC.enabled means MADS). MADS on is the bit the panda was configured with
      # (CarParams.alternativeExperience, card's snapshot of the setting), not the host's own later read of it
      mads = bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
      follow_panda = mads or not CC.enabled
      lat_active = CC.latActive and (not follow_panda or CC_SP.lateralInputs.pandaLateralAllowed)
      # Bronco and some other cars consistently overshoot curv requests
      # Apply some deadzone + smoothing convergence to avoid oscillations
      if self.CP.carFingerprint in (CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_F_150_MK14, CAR.FORD_F_150_MK14_5):
        self.anti_overshoot_curvature_last = anti_overshoot(actuators.curvature, self.anti_overshoot_curvature_last, CS.out.vEgoRaw)
        apply_curvature = self.anti_overshoot_curvature_last
      else:
        apply_curvature = actuators.curvature

      # apply rate limits, curvature error limit, and clip to signal range
      current_curvature = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)
      # No blending at low speed due to lack of torque wind-up and inaccurate current curvature
      if CS.out.vEgoRaw > 9:
        apply_curvature = float(np.clip(apply_curvature, current_curvature - CarControllerParams.CURVATURE_ERROR,
                                        current_curvature + CarControllerParams.CURVATURE_ERROR))
      apply_curvature = CarControllerParams.CURVATURE_LIMITS.apply_limits(apply_curvature, self.apply_curvature_last, CS.out.vEgoRaw,
                                                                          0., lat_active, CarControllerParams.STEER_STEP)
      self.apply_curvature_last = apply_curvature

      if self.CP.flags & FordFlags.CANFD:
        # TODO: extended mode
        # Ford uses four individual signals to dictate how to drive to the car. Curvature alone (limited to 0.02 m^-1)
        # can actuate the steering for a large portion of any lateral movements. However, in order to get further control on
        # steer actuation, the other three signals are necessary. Ford controls vehicles differently than most other makes.
        # A detailed explanation on ford control can be found here:
        # https://www.f150gen14.com/forum/threads/introducing-bluepilot-a-ford-specific-fork-for-comma3x-openpilot.24241/#post-457706
        mode = 1 if lat_active else 0
        counter = (self.frame // CarControllerParams.STEER_STEP) % 0x10
        can_sends.append(fordcan.create_lat_ctl2_msg(self.packer, self.CAN, mode, 0., 0., -self.apply_curvature_last, 0., counter))
      else:
        can_sends.append(fordcan.create_lat_ctl_msg(self.packer, self.CAN, lat_active, 0., 0., -self.apply_curvature_last, 0.))

    ### longitudinal control ###
    # send acc msg at 50Hz
    if self.CP.openpilotLongitudinalControl and (self.frame % CarControllerParams.ACC_CONTROL_STEP) == 0:
      accel = actuators.accel
      gas = accel

      if CC.longActive:
        # Compensate for engine creep at low speed.
        # Either the ABS does not account for engine creep, or the correction is very slow
        # TODO: verify this applies to EV/hybrid
        accel = apply_creep_compensation(accel, CS.out.vEgo)

        # The stock system has been seen rate limiting the brake accel to 5 m/s^3,
        # however even 3.5 m/s^3 causes some overshoot with a step response.
        accel = max(accel, self.accel - (3.5 * CarControllerParams.ACC_CONTROL_STEP * DT_CTRL))

      accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      gas = float(np.clip(gas, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

      # Both gas and accel are in m/s^2, accel is used solely for braking
      # BluePilot: gas below MIN_GAS is regen, so LongitudinalExt decides (it turns it into INACTIVE_GAS when regen is off)
      if not CC.longActive:
        gas = CarControllerParams.INACTIVE_GAS

      # PCM applies pitch compensation to gas/accel, but we need to compensate for the brake/pre-charge bits
      accel_due_to_pitch = 0.0
      if len(CC.orientationNED) == 3:
        accel_due_to_pitch = math.sin(CC.orientationNED[1]) * ACCELERATION_DUE_TO_GRAVITY

      accel_pitch_compensated = accel + accel_due_to_pitch
      if accel_pitch_compensated > 0.3 or not CC.longActive:
        self.brake_request = False
      elif accel_pitch_compensated < 0.0:
        self.brake_request = True

      stopping = CC.actuators.longControlState == LongCtrlState.stopping
      # BluePilot (bp-full): keep the original sender unless startup tuning and the live setting agree
      target, resume, accel_pred = V_CRUISE_MAX, 0, CarControllerParams.INACTIVE_GAS
      if self.firmware_long is not None:
        accel, gas, brake_actuate, precharge_actuate, stopping, resume, target = self.firmware_long.update(
          CC, CC_SP, CS, stopping, accel_due_to_pitch)
        accel_pred = gas
      else:
        accel, gas, brake_actuate, precharge_actuate = self.bp_long.update(CC, CC_SP, CS, accel, gas, accel_due_to_pitch, stopping)
        accel_pred = self.bp_long.accel_pred
      can_sends.append(fordcan_ext.create_acc_msg(self.packer, self.CAN, CC.longActive, gas, accel, stopping,
                                                  brake_actuate, precharge_actuate, v_ego_kph=target,
                                                  accel_pred=accel_pred, aeb_torque_cut=CS.stock_aeb_torque_cut,
                                                  auto_resume=resume))
      # End BluePilot

      self.accel = accel
      self.gas = gas
      self.bp_brake_actuate = bool(brake_actuate)  # BluePilot (bp-full): for the braking indicator

    ### ui ###
    # BluePilot (bp-full): BP7's cluster display replaces upstream's UI block (sunnypilot/car/ford/bluepilot/hud_ext.py)
    # the camera's IPMA_Data and ACCDATA_3 are not replaced on TRON platforms
    if not self.CP.flags & FordFlags.TRON:
      can_sends.extend(self.bp_hud.update(CC, CC_SP, CS, main_on, steer_alert, fcw_alert, self.packer, self.CAN, self.frame))

    new_actuators = actuators.as_builder()
    new_actuators.curvature = self.apply_curvature_last
    new_actuators.accel = self.accel
    new_actuators.gas = self.gas
    # BluePilot: split-range ACC carries propulsion on the gas channel.
    if self.firmware_long is not None and self.gas != CarControllerParams.INACTIVE_GAS:
      new_actuators.accel = self.gas
    # End BluePilot

    self.frame += 1
    return new_actuators, can_sends
