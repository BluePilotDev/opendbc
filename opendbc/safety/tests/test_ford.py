#!/usr/bin/env python3
import struct
import math
import numpy as np
import random
import unittest

import opendbc.safety.tests.common as common
from opendbc.car.lateral import MAX_LATERAL_ACCEL, MAX_LATERAL_JERK
from opendbc.car.ford.values import FordSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.sunnypilot.car.ford.bluepilot.interfaces_ext import FORD_SAFETY_BP_STATUS_417, FORD_SAFETY_BP_STOCK_LONG
from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP

MSG_BrakeSysFeatures = 0x415       # RX from ABS, for vehicle speed
MSG_EngVehicleSpThrottle2 = 0x202  # RX from PCM, for second vehicle speed
MSG_Yaw_Data_FD1 = 0x91            # RX from RCM, for yaw rate
MSG_BrakeSnData_3 = 0x77           # RX from ABS, for compensated yaw rate (firmware control's curvature measurement)
MSG_Steering_Data_FD1 = 0x083      # TX by OP, various driver switches and LKAS/CC buttons
MSG_ACCDATA = 0x186                # TX by OP, ACC controls
MSG_ACCDATA_3 = 0x18A              # TX by OP, ACC/TJA user interface
MSG_Lane_Assist_Data1 = 0x3CA      # TX by OP, Lane Keep Assist
MSG_LateralMotionControl = 0x3D3   # TX by OP, Lateral Control message
MSG_LateralMotionControl2 = 0x3D6  # TX by OP, alternate Lateral Control message
MSG_IPMA_Data = 0x3D8              # TX by OP, IPMA and LKAS user interface
MSG_Personality_Data_FD1 = 0x3E0   # TX by OP on bus 2, TRON camera ACC cancel/restore
FORD_LKA_HOLD_FRAMES = 7           # modes/ford.h: the camera's frames held after openpilot's own Lane_Assist_Data1 or active request
TIMER_REVOLUTION_US = 2 ** 32      # the panda's 32-bit microsecond clock
MSG_BodyInfo_3_FD1 = 0x3B3         # RX from GWM, for CAN ignition on 16-byte (2026 F-150) cars
class Buttons:
  CANCEL = 0
  RESUME = 1
  TJA_TOGGLE = 2
# Ford safety has four different configurations tested here:
#  * CAN with openpilot longitudinal
#  * CAN FD with stock longitudinal
#  * CAN FD with openpilot longitudinal
#  * CAN FD with stock longitudinal on the 16-byte Fords (TRON: the 2024-26 F-150, the 2025-26 Explorer and Aviator)

class TestFordSafetyBase(common.CarSafetyTest):
  DBC = "ford_lincoln_base_pt"
  SAFETY_MODEL = CarParams.SafetyModel.ford

  STANDSTILL_THRESHOLD = 1
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                                 MSG_LateralMotionControl2, MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                               MSG_LateralMotionControl2, MSG_IPMA_Data]}

  STEER_MESSAGE = 0

  # Curvature control limits
  DEG_TO_CAN = 50000   # CAN units per rad/m
  MAX_CURVATURE = 0.02 # rad/m, 1000 CAN units
  MAX_CURVATURE_ERROR = 0.002         # rad/m, 100 CAN units
  CURVATURE_ERROR_MIN_SPEED = 10.0    # m/s
  LATERAL_FREQUENCY = 20              # Hz, for per-frame jerk limit

  lat_ctl_frame = 0

  def setUp(self):
    # BluePilot: _lat_ctl_msg sets the panda's clock from this class-level frame count. Set back for each test, as comma's
    # current mutation runner does for every class counter, so no test depends on how many steering frames the tests
    # before it built (past 85,899 frames in one class the 50 ms steps no longer fit the 32-bit timer)
    self.__class__.lat_ctl_frame = 0
    super().setUp()

  def _get_max_curvature_can(self, speed):
    fudged_speed = max(speed - 1.0, 1.0)
    return int(MAX_LATERAL_ACCEL / (fudged_speed * fudged_speed) * self.DEG_TO_CAN) + 1

  def _get_max_curvature_delta_can(self, speed):
    fudged_speed = max(speed - 1.0, 1.0)
    return int(MAX_LATERAL_JERK / (fudged_speed * fudged_speed) / self.LATERAL_FREQUENCY * self.DEG_TO_CAN) + 1

  def _get_max_curvature_delta_relaxed_can(self, speed):
    # flipped fudge, this is the least movement toward the error bounds safety requires
    fudged_speed = speed + 1.0
    return int(MAX_LATERAL_JERK / (fudged_speed * fudged_speed) / self.LATERAL_FREQUENCY * self.DEG_TO_CAN) - 1

  def _get_max_curvature_relaxed_can(self, speed):
    # flipped fudge, safety never requires commanding more curvature than openpilot can send
    fudged_speed = speed + 1.0
    max_curvature_accel_can = int(MAX_LATERAL_ACCEL / (fudged_speed * fudged_speed) * self.DEG_TO_CAN) - 1
    return min(max_curvature_accel_can, round(self.MAX_CURVATURE * self.DEG_TO_CAN))

  def _set_prev_desired_angle(self, t):
    t = round(t * self.DEG_TO_CAN)
    self.safety.set_desired_curvature_last(t)

  def _reset_curvature_measurement(self, curvature, speed):
    for _ in range(6):
      self._rx(self._speed_msg(speed))
      self._rx(self._speed_msg_2(speed))
      self._rx(self._yaw_rate_msg(curvature, speed))
    if self._firmware_control:
      # BluePilot: firmware control measures on 0x077, whose 0.00064 rad/s steps cannot express every curvature these
      # tests command against, and its decoding is test_angle_measurements': hold the measurement at the exact curvature
      for _ in range(6):
        self._rx(self._yaw_rate_comp_msg(curvature, speed))
      curvature_can = round(curvature * self.DEG_TO_CAN)
      self.safety.set_curvature_meas(curvature_can, curvature_can)

  @property
  def _firmware_control(self) -> bool:
    """BluePilot: firmware control was selected at car start (startup bit 6): the panda measures the curvature on 0x077
    and requires it"""
    return bool(self._safety_param_sp & FordSafetyFlagsSP.BP_FIRMWARE)

  # Driver brake pedal
  def _user_brake_msg(self, brake: bool):
    # brake pedal and cruise state share same message, so we have to send
    # the other signal too
    enable = self.safety.get_controls_allowed()
    values = {
      "BpedDrvAppl_D_Actl": 2 if brake else 1,
      "CcStat_D_Actl": 5 if enable else 0,
    }
    return self.packer.make_can_msg_safety("EngBrakeData", 0, values)

  # ABS vehicle speed
  def _speed_msg(self, speed: float):
    values = {"Veh_V_ActlBrk": speed * 3.6, "VehVActlBrk_D_Qf": 3}
    return self.packer.make_can_msg_safety("BrakeSysFeatures", 0, values)

  # PCM vehicle speed
  def _speed_msg_2(self, speed: float):
    # Ford relies on speed for driver curvature limiting, so it checks two sources
    values = {"Veh_V_ActlEng": speed * 3.6, "VehVActlEng_D_Qf": 3}
    return self.packer.make_can_msg_safety("EngVehicleSpThrottle2", 0, values)

  # Standstill state
  def _vehicle_moving_msg(self, speed: float):
    values = {"VehStop_D_Stat": 1 if speed <= self.STANDSTILL_THRESHOLD else random.choice((0, 2, 3))}
    return self.packer.make_can_msg_safety("DesiredTorqBrk", 0, values)

  RX_QUALITY_FLAGS = {
    "BrakeSysFeatures": {"VehVActlBrk_D_Qf": (3,)},
    "EngVehicleSpThrottle2": {"VehVActlEng_D_Qf": (3,)},
    "Yaw_Data_FD1": {"VehYawWActl_D_Qf": (3,)},
    # BluePilot: a receive check with firmware control only; no quality flag signal, its no-value patterns are the flag
    # (test_yaw_rate_comp_no_value)
    "BrakeSnData_3": {},
  }

  # Current curvature
  def _yaw_rate_msg(self, curvature: float, speed: float):
    values = {"VehYaw_W_Actl": curvature * speed, "VehYawWActl_D_Qf": 3}
    return self.packer.make_can_msg_safety("Yaw_Data_FD1", 0, values)

  # BluePilot: the brake module's compensated yaw rate, the curvature measurement (deg/s on the wire)
  def _yaw_rate_comp_msg(self, curvature: float, speed: float, no_value: int = 0):
    msg = self.packer.make_can_msg_safety("BrakeSnData_3", 0, {"VehYawComp_W_Actl": math.degrees(curvature * speed)})
    if no_value:  # the raw value 0xFFE or 0xFFF: the brake module has no value
      msg[0].data[2] = (msg[0].data[2] & 0xF0) | (no_value >> 8)
      msg[0].data[3] = no_value & 0xFF
    return msg

  def _comp_curvature_can(self, yaw_rate: float, speed: float):
    # VehYawComp_W_Actl as the panda decodes it: 0.03663 deg/s steps from -75 deg/s
    raw = round((math.degrees(yaw_rate) + 75) / 0.03663)
    return round((raw * 0.03663 - 75) * math.pi / 180 / max(speed, 0.1) * self.DEG_TO_CAN)

  # Drive throttle input
  def _user_gas_msg(self, gas: float):
    values = {"ApedPos_Pc_ActlArb": gas}
    return self.packer.make_can_msg_safety("EngVehicleSpThrottle", 0, values)

  # Cruise status
  def _pcm_status_msg(self, enable: bool):
    # brake pedal and cruise state share same message, so we have to send
    # the other signal too
    brake = self.safety.get_brake_pressed_prev()
    values = {
      "BpedDrvAppl_D_Actl": 2 if brake else 1,
      "CcStat_D_Actl": 5 if enable else 0,
    }
    return self.packer.make_can_msg_safety("EngBrakeData", 0, values)

  # BluePilot: where the panda reads the steering module's lane-centering status, for the camera's Lane_Assist_Data1
  # (modes/ford.h ford_fwd_hook): "3CC" on CAN FD, "417" on the modules that send it on 0x417, None elsewhere (never
  # forwarded, as before)
  LKA_STATUS = None

  def _lc_status_msg(self, state: int):
    if self.LKA_STATUS == "3CC":
      return self.packer.make_can_msg_safety("Lane_Assist_Data3_FD1", 0, {"LatCtlSte_D_Stat": state})
    return self.packer.make_can_msg_safety("TrailerAid_Data2", 0, {"LatCtlSte_D_Stat_417": state})

  def _camera_lka_forwarded(self) -> bool:
    return self.safety.safety_fwd_hook(2, MSG_Lane_Assist_Data1) == 0

  def _admit_active_request(self):
    """an active steering request this mode lets through, at the timer as it stands"""
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    self._reset_curvature_measurement(0, 10)
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

  def _camera_frames_held(self, limit: int = 3 * FORD_LKA_HOLD_FRAMES) -> int:
    """the camera's frames, one per call as they arrive, held before one is forwarded (limit: none forwarded)"""
    for n in range(limit):
      if self._camera_lka_forwarded():
        return n
    return limit

  def test_camera_lane_assist_forwarded_while_openpilot_sends_none(self):
    """Ford's Lane Keeping Aid while openpilot isn't steering: the camera's Lane_Assist_Data1 reaches the steering
    module wherever the panda reads the module's lane-centering status, and only there, from the
    first frame: before the first status too, so a host that already saw the module idle (it sends no frame of its
    own) and the camera never leave the module without one (1.02 s on the Explorer before)"""
    self.assertEqual(self.LKA_STATUS is not None, self._camera_lka_forwarded())
    for state in (0, 1, 4):
      self._rx(self._lc_status_msg(state))
      self.assertEqual(self.LKA_STATUS is not None, self._camera_lka_forwarded(), state)

  def test_camera_lane_assist_waits_for_openpilots_own(self):
    """After openpilot's own Lane_Assist_Data1 the camera's next FORD_LKA_HOLD_FRAMES frames are held: the two senders
    never both reach the module (interleaved, its state flips every frame); a refused frame holds nothing"""
    if self.LKA_STATUS is None:
      return
    for refused in (False, True):
      with self.subTest(refused=refused):
        self.setUp()
        self._rx(self._lc_status_msg(1))
        self.assertEqual(not refused, self._tx(self._lkas_command_msg(2 if refused else 0)))
        self.assertEqual(0 if refused else FORD_LKA_HOLD_FRAMES, self._camera_frames_held())

  def test_camera_lane_assist_hold_restarts_with_each_frame(self):
    if self.LKA_STATUS is None:
      return
    self._rx(self._lc_status_msg(1))
    self._tx(self._lkas_command_msg(0))
    self.assertEqual(FORD_LKA_HOLD_FRAMES - 1, self._camera_frames_held(FORD_LKA_HOLD_FRAMES - 1))
    self._tx(self._lkas_command_msg(0))
    self.assertEqual(FORD_LKA_HOLD_FRAMES, self._camera_frames_held())

  def test_camera_lane_assist_hold_never_comes_back(self):
    """The hold counts the camera's frames, not the clock: one timer revolution after openpilot's last frame, with the
    module idle, the camera's still passes (before: held again for 200 ms, 7 frames, at 2^32 us)"""
    if self.LKA_STATUS is None:
      return
    self.safety.set_timer(1000000)
    self._rx(self._lc_status_msg(1))
    self.assertTrue(self._tx(self._lkas_command_msg(0)))
    for k in range(FORD_LKA_HOLD_FRAMES):
      self.safety.set_timer(1000000 + 30000 * k)
      self.assertFalse(self._camera_lka_forwarded(), k)
    self.safety.set_timer(1000000 + 30000 * FORD_LKA_HOLD_FRAMES)
    self.assertTrue(self._camera_lka_forwarded())
    for elapsed in (TIMER_REVOLUTION_US - 1, TIMER_REVOLUTION_US, TIMER_REVOLUTION_US + 199999):
      self.safety.set_timer((1000000 + elapsed) % TIMER_REVOLUTION_US)
      self._rx(self._lc_status_msg(1))
      self.assertTrue(self._camera_lka_forwarded(), elapsed)

  def test_camera_lane_assist_shut_out_from_the_first_active_request(self):
    """The camera's Lane_Assist_Data1 is shut out in the frame an active steering request is let through, before
    openpilot's own Lane_Assist_Data1 and before the module reports lane centering (it enters it within 8 ms on the
    F-150's, confirmed), and stays out for FORD_LKA_HOLD_FRAMES of its frames after the last one
    and until the module reports idle"""
    if self.LKA_STATUS is None:
      return
    for status_after in (False, True):
      with self.subTest(status_after=status_after):
        self.setUp()
        self._rx(self._lc_status_msg(1))
        self.assertTrue(self._camera_lka_forwarded())
        self._admit_active_request()
        if status_after:  # an idle report the module sent before it took the request
          self._rx(self._lc_status_msg(1))
          self.assertEqual(FORD_LKA_HOLD_FRAMES, self._camera_frames_held())
        else:
          self.assertEqual(3 * FORD_LKA_HOLD_FRAMES, self._camera_frames_held())
          self._rx(self._lc_status_msg(1))
          self.assertTrue(self._camera_lka_forwarded())

  def test_camera_lane_assist_not_shut_out_by_a_refused_or_inactive_request(self):
    self._rx(self._lc_status_msg(1))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))
    self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False)))
    self.assertEqual(self.LKA_STATUS is not None, self._camera_lka_forwarded())

  def test_camera_lane_assist_waits_for_lane_centering_to_end(self):
    """While the module reports lane centering active or ramping out (LatCtlSte_D_Stat 2 or 3) the camera's
    Lane_Assist_Data1 is not forwarded, whatever openpilot sends: an intervention reaching the module in the ramp-out
    after a release puts it back to lane centering on openpilot's last command (confirmed)"""
    for state in range(8):
      self._rx(self._lc_status_msg(state))
      self.assertEqual(self.LKA_STATUS is not None and state not in (2, 3), self._camera_lka_forwarded(), state)

  def test_camera_lane_assist_stays_out_when_the_status_stops(self):
    """A status stream lost after an active request, or with the module ramping out, keeps the camera out however
    many of its frames come (the host sends its own while the status is 2, 3 or unknown to it)"""
    if self.LKA_STATUS is None:
      return
    for last in (None, 3):
      with self.subTest(last=last):
        self.setUp()
        self._rx(self._lc_status_msg(1))
        self._admit_active_request()
        if last is not None:
          self._rx(self._lc_status_msg(last))
        self.assertEqual(3 * FORD_LKA_HOLD_FRAMES, self._camera_frames_held())

  def test_camera_lane_assist_state_resets_at_init(self):
    """A reset clears what openpilot held: the camera's passes until the module reports 2 or 3 (or openpilot asks)"""
    self._rx(self._lc_status_msg(1))
    self._tx(self._lkas_command_msg(0))
    self._admit_active_request()
    self.setUp()
    self.assertEqual(self.LKA_STATUS is not None, self._camera_lka_forwarded())
    self._rx(self._lc_status_msg(3))
    self.assertFalse(self._camera_lka_forwarded())
    self._rx(self._lc_status_msg(1))
    self.assertEqual(self.LKA_STATUS is not None, self._camera_lka_forwarded())

  def _lateral_steer_msg(self):
    return self._lat_ctl_msg(True, 0, 0, 0, 0)

  def test_acc_main_on_from_cruise_state(self):
    for cruise_state in range(8):
      self._rx(self.packer.make_can_msg_safety("EngBrakeData", 0, {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": cruise_state}))
      self.assertEqual(cruise_state in (3, 4, 5), self.safety.get_acc_main_on(), cruise_state)

  def test_enable_control_allowed_from_queue_assist(self):
    msg = self.packer.make_can_msg_safety("EngBrakeData", 0, {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": 4})
    self.assertTrue(self._rx(msg))
    self.assertTrue(self.safety.get_controls_allowed())

  # LKAS command
  def _lkas_command_msg(self, action: int):
    values = {
      "LkaActvStats_D2_Req": action,
    }
    return self.packer.make_can_msg_safety("Lane_Assist_Data1", 0, values)

  # LCA command
  def _lat_ctl_msg(self, enabled: bool, path_offset: float, path_angle: float, curvature: float, curvature_rate: float,
                   increment_timer: bool = True):
    if increment_timer:
      self.safety.set_timer(self.lat_ctl_frame * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.lat_ctl_frame += 1
    if self.STEER_MESSAGE == MSG_LateralMotionControl:
      values = {
        "LatCtl_D_Rq": 1 if enabled else 0,
        "LatCtlPathOffst_L_Actl": path_offset,     # Path offset [-5.12|5.11] meter
        "LatCtlPath_An_Actl": path_angle,          # Path angle [-0.5|0.5235] radians
        "LatCtlCurv_NoRate_Actl": curvature_rate,  # Curvature rate [-0.001024|0.00102375] 1/meter^2
        "LatCtlCurv_No_Actl": curvature,           # Curvature [-0.02|0.02094] 1/meter
      }
      return self.packer.make_can_msg_safety("LateralMotionControl", 0, values)
    elif self.STEER_MESSAGE == MSG_LateralMotionControl2:
      values = {
        "LatCtl_D2_Rq": 1 if enabled else 0,
        "LatCtlPathOffst_L_Actl": path_offset,     # Path offset [-5.12|5.11] meter
        "LatCtlPath_An_Actl": path_angle,          # Path angle [-0.5|0.5235] radians
        "LatCtlCrv_NoRate2_Actl": curvature_rate,  # Curvature rate [-0.001024|0.001023] 1/meter^2
        "LatCtlCurv_No_Actl": curvature,           # Curvature [-0.02|0.02094] 1/meter
      }
      return self.packer.make_can_msg_safety("LateralMotionControl2", 0, values)

  # Cruise control buttons
  def _acc_button_msg(self, button: int, bus: int):
    values = {
      "CcAslButtnCnclPress": 1 if button == Buttons.CANCEL else 0,
      "CcAsllButtnResPress": 1 if button == Buttons.RESUME else 0,
      "TjaButtnOnOffPress": 1 if button == Buttons.TJA_TOGGLE else 0,
    }
    return self.packer.make_can_msg_safety("Steering_Data_FD1", bus, values)

  def test_rx_hook_speed_mismatch(self):
    for speed in np.arange(0, 40, 0.5):
      for speed_delta in np.arange(-5, 5, 0.1):
        speed_2 = round(max(speed + speed_delta, 0), 1)
        self._rx(self._speed_msg(speed))
        self._rx(self._speed_msg_2(speed_2))
        self.safety.set_controls_allowed(True)
        self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0))

        within_delta = common.speeds_within_delta(speed, speed_2)
        self.assertEqual(self.safety.get_controls_allowed(), within_delta)

  def test_speed_mismatch_leaves_lateral_only_engagement(self):
    # BluePilot: a speed mismatch does what comma's check does, on every Ford check: it ends controls_allowed
    # (test_rx_hook_speed_mismatch) and leaves sunnypilot's lateral-only engagement (MADS) as it is
    self.safety.set_mads_params(True, False, False)
    for speed in np.arange(0, 40, 0.5):
      for speed_delta in np.arange(-5, 5, 0.1):
        speed_2 = round(max(speed + speed_delta, 0), 1)
        self._rx(self._speed_msg(speed + 10))  # an older sample far off: the newest is compared
        self._rx(self._speed_msg(speed))
        self._rx(self._speed_msg_2(speed_2))
        self.safety.set_controls_allowed_lateral(True)
        self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0))

        self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_angle_measurements(self):
    """Tests rx hook correctly parses the curvature measurement from the vehicle speed and yaw rate"""
    if self._firmware_control:  # BluePilot: firmware control measures on the compensated yaw rate
      self._angle_measurements_comp()
      return
    for speed in np.arange(0.5, 40, 0.5):
      for curvature in np.arange(0, self.MAX_CURVATURE * 2, 2e-3):
        self._rx(self._speed_msg(speed))
        for c in (curvature, -curvature, 0, 0, 0, 0):
          self._rx(self._yaw_rate_msg(c, speed))

        self.assertEqual(self.safety.get_curvature_meas_min(), round(-curvature * self.DEG_TO_CAN))
        self.assertEqual(self.safety.get_curvature_meas_max(), round(curvature * self.DEG_TO_CAN))

        self._rx(self._yaw_rate_msg(0, speed))
        self.assertEqual(self.safety.get_curvature_meas_min(), round(-curvature * self.DEG_TO_CAN))
        self.assertEqual(self.safety.get_curvature_meas_max(), 0)

        self._rx(self._yaw_rate_msg(0, speed))
        self.assertEqual(self.safety.get_curvature_meas_min(), 0)
        self.assertEqual(self.safety.get_curvature_meas_max(), 0)

  def _angle_measurements_comp(self):
    """BluePilot: with firmware control, the curvature measurement from the vehicle speed and compensated yaw rate"""
    for speed in np.arange(0.5, 40, 0.5):
      for curvature in np.arange(0, self.MAX_CURVATURE * 2, 2e-3):
        if curvature * speed > 1.3:  # VehYawComp_W_Actl's range is +-75 deg/s
          continue
        self._rx(self._speed_msg(speed))
        for c in (curvature, -curvature, 0, 0, 0, 0):
          self._rx(self._yaw_rate_msg(c, speed))
          self._rx(self._yaw_rate_comp_msg(c, speed))

        # VehYawComp_W_Actl has no zero: its steps lie 0.0183 deg/s either side of it
        pos, neg, zero = (self._comp_curvature_can(c * speed, speed) for c in (curvature, -curvature, 0))
        self.assertAlmostEqual(self.safety.get_curvature_meas_min(), min(neg, zero), delta=1)
        self.assertAlmostEqual(self.safety.get_curvature_meas_max(), max(pos, zero), delta=1)

        self._rx(self._yaw_rate_comp_msg(0, speed))
        self.assertAlmostEqual(self.safety.get_curvature_meas_min(), min(neg, zero), delta=1)
        self.assertAlmostEqual(self.safety.get_curvature_meas_max(), max(neg, zero), delta=1)

        self._rx(self._yaw_rate_comp_msg(0, speed))
        self.assertAlmostEqual(self.safety.get_curvature_meas_min(), zero, delta=1)
        self.assertAlmostEqual(self.safety.get_curvature_meas_max(), zero, delta=1)

  def test_learnt_yaw_offset(self):
    """BluePilot, firmware control: a healthy truck whose brake module has learnt the restraints module's yaw offset:
    0x091 reads the truck's yaw rate plus the offset, 0x077 the truck's own, which the steering module steers on.
    Commanding the truck's own curvature (a left curve, a straight, a right curve) is allowed at every offset the
    brake module can learn (up to its clamp, 0.1745 rad/s), and the band still holds the command to
    0x077: a command 0.0025 1/m beside it is refused. On a band measured on 0x091 the fleet's 0.025 rad/s alone moved
    the band 0.0023 1/m at 11 m/s, and the curve or the straight was refused. Without firmware control the band is
    0x091's, as before (test_measured_on_0x077_only_with_firmware_control)"""
    if not self._firmware_control:
      return
    for speed in (11., 15., 25.):
      for offset in (-0.1745, -0.05, -0.025, 0.025, 0.05, 0.1745):
        for curvature in (0.003, 0., -0.003):
          for beside in (0., 0.0025, -0.0025):
            with self.subTest(speed=speed, offset=offset, curvature=curvature, beside=beside):
              self.safety.set_controls_allowed(True)
              for _ in range(6):
                self._rx(self._speed_msg(speed))
                self._rx(self._speed_msg_2(speed))
                self._rx(self._yaw_rate_msg(curvature + offset / speed, speed))
                self._rx(self._yaw_rate_comp_msg(curvature, speed))
              self._set_prev_desired_angle(curvature + beside)
              self.assertEqual(beside == 0., self._tx(self._lat_ctl_msg(True, 0, 0, curvature + beside, 0)))

  def test_measured_on_0x077_only_with_firmware_control(self):
    """BluePilot: the curvature is measured on the compensated yaw rate (0x077) only with firmware control selected at
    car start (startup bit 6). Without it (stock, or BluePilot's own lateral) it is measured on the restraints module's
    yaw rate (0x091), as before, and 0x077 moves nothing"""
    for param_sp in (0, int(FordSafetyFlagsSP.BP_LATERAL), int(FordSafetyFlagsSP.BP_FIRMWARE)):
      with self.subTest(param_sp=param_sp):
        self._safety_param_sp = param_sp
        self._reset_safety_hooks()
        for _ in range(6):
          self._rx(self._speed_msg(20.))
          self._rx(self._yaw_rate_msg(0.002, 20.))
          self._rx(self._yaw_rate_comp_msg(-0.002, 20.))
        expected = self._comp_curvature_can(-0.002 * 20., 20.) if self._firmware_control else 100
        self.assertEqual(self.safety.get_curvature_meas_min(), expected)
        self.assertEqual(self.safety.get_curvature_meas_max(), expected)

  def test_yaw_rate_raw_not_measured(self):
    """BluePilot, firmware control: the restraints module's yaw rate (0x091) keeps every receive check it has but no
    longer moves the curvature measurement"""
    if not self._firmware_control:
      return
    for speed in (5., 20.):
      self._reset_curvature_measurement(0, speed)
      for _ in range(6):
        self.assertTrue(self._rx(self._yaw_rate_msg(0.1 / speed, speed)))
      self.assertEqual(self.safety.get_curvature_meas_min(), 0)
      self.assertEqual(self.safety.get_curvature_meas_max(), 0)

  def test_yaw_rate_comp_no_value(self):
    """BluePilot: with firmware control, the brake module's no-value patterns on the compensated yaw rate (raw 0xFFE
    while it starts, 0xFFF when 0x091 fails its checks) are an invalid message, as the steering module treats the
    first, and do not move the measurement. Without it 0x077 is not a receive check: no frame of it ends controls"""
    for no_value in (0, 0xFFD, 0xFFE, 0xFFF):
      with self.subTest(no_value=no_value):
        self._reset_curvature_measurement(0.001, 20.)
        self.safety.set_controls_allowed(True)
        valid = no_value < 0xFFE or not self._firmware_control
        self.assertEqual(valid, self._rx(self._yaw_rate_comp_msg(0.001, 20., no_value=no_value)))
        self.assertEqual(valid, self.safety.get_controls_allowed())
        if not valid or not self._firmware_control:
          self.assertEqual(self.safety.get_curvature_meas_min(), 50)
          self.assertEqual(self.safety.get_curvature_meas_max(), 50)

  def test_yaw_rates_must_keep_coming(self):
    """BluePilot: controls end when the restraints module's yaw rate (0x091) stops for 1 s; with firmware control
    selected at car start, also when the compensated one (0x077, its measurement) does. Without it a Ford that never
    sends 0x077 keeps controls, as before. Every other receive check is current"""
    for param_sp in (0, int(FordSafetyFlagsSP.BP_LATERAL), int(FordSafetyFlagsSP.BP_FIRMWARE)):
      for addr in (MSG_BrakeSnData_3, MSG_Yaw_Data_FD1, None):
        with self.subTest(param_sp=param_sp, addr=addr):
          self._safety_param_sp = param_sp
          self._reset_safety_hooks()
          self.safety.set_timer(0)
          if addr is not None:
            self._rx(self._yaw_rate_comp_msg(0, 0) if addr == MSG_BrakeSnData_3 else self._yaw_rate_msg(0, 0))
          self.safety.set_timer(int(1.5e6))
          self.safety.set_unseen_rx_checks_valid()  # every other receive check seen now
          self.safety.set_controls_allowed(True)
          self.safety.safety_tick()
          stopped = addr == MSG_Yaw_Data_FD1 or (addr == MSG_BrakeSnData_3 and self._firmware_control)
          self.assertEqual(not stopped, self.safety.get_controls_allowed())

  def test_max_lateral_acceleration(self):
    # Ford CAN FD can achieve a higher max lateral acceleration than CAN so we limit curvature based on speed
    max_curvature_can = round(self.MAX_CURVATURE * self.DEG_TO_CAN)
    for speed in np.arange(0, 40, 0.5):
      max_can = min(self._get_max_curvature_can(speed), max_curvature_can)
      for offset in (-5, -1, 0, 1, 5):
        curvature_can = max_can + offset
        curvature = curvature_can / self.DEG_TO_CAN

        for sign in (-1, 1):
          signed_curvature = sign * curvature
          self.safety.set_controls_allowed(True)
          self._set_prev_desired_angle(signed_curvature)
          self._reset_curvature_measurement(signed_curvature, speed)

          should_tx = abs(curvature_can) <= max_can
          self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, 0, signed_curvature, 0)))

  def _lat_ctl_mode_msg(self, request: int, precision: int, hands_off: int, curvature_can: int = 0):
    """A lateral frame with every field set (unset fields pack as raw 0, which is not every field's inactive value), one
    frame on at the lateral rate as _lat_ctl_msg steps the clock (comma's real-time message count)."""
    canfd = self.STEER_MESSAGE == MSG_LateralMotionControl2
    self.safety.set_timer(self.lat_ctl_frame * int(1e6 / self.LATERAL_FREQUENCY))
    self.__class__.lat_ctl_frame += 1
    values = {"LatCtlPathOffst_L_Actl": 0, "LatCtlPath_An_Actl": 0, "LatCtlCurv_No_Actl": curvature_can / self.DEG_TO_CAN,
              ("LatCtlCrv_NoRate2_Actl" if canfd else "LatCtlCurv_NoRate_Actl"): 0,
              ("LatCtl_D2_Rq" if canfd else "LatCtl_D_Rq"): request, "LatCtlPrecision_D_Rq": precision, "HandsOffCnfm_B_Rq": hands_off}
    return self.packer.make_can_msg_safety("LateralMotionControl2" if canfd else "LateralMotionControl", 0, values)

  def test_lat_ctl_mode_fields(self):
    # BluePilot (before: 540 sub-cases accepted): request
    # 0 or 1, precision 0 or 1, HandsOffCnfm 0; anything else refused, on either check, inactive frames included
    accepted_active = 0
    for request in range(8):
      for precision in range(4):
        for hands_off in (0, 1):
          self.safety.set_controls_allowed(True)
          self._set_prev_desired_angle(0)
          self._reset_curvature_measurement(0, 15)
          legal = self._tx(self._lat_ctl_mode_msg(min(request, 1), 1, 0))
          accepted_active += legal and request >= 1
          ok = request <= 1 and precision <= 1 and hands_off == 0
          with self.subTest(request=request, precision=precision, hands_off=hands_off):
            self.assertEqual(legal and ok, self._tx(self._lat_ctl_mode_msg(request, precision, hands_off)))
    self.assertGreater(accepted_active, 0, "no legal steering frame was accepted: the test would prove nothing")

  def test_a_frame_refused_for_its_mode_is_not_the_last_frame_sent(self):
    # BluePilot (fails with the mode lines after the steering check): a frame refused for its mode
    # never reaches the module, so the next frame's jerk step is taken from the last one that did. Else a faulty sender
    # walks the check's last command with refused frames and then sends a step the module takes from zero
    d = self._get_max_curvature_delta_can(15)
    a = (2 * d) // 3
    for request, precision, hands_off in ((2, 1, 0), (1, 2, 0), (1, 1, 1)):
      with self.subTest(request=request, precision=precision, hands_off=hands_off):
        self.safety.set_controls_allowed(True)
        self._set_prev_desired_angle(0)
        self._reset_curvature_measurement(0, 15)
        self.assertTrue(self._tx(self._lat_ctl_mode_msg(1, 1, 0, 0)))
        self.assertFalse(self._tx(self._lat_ctl_mode_msg(request, precision, hands_off, a)))
        self.assertFalse(self._tx(self._lat_ctl_mode_msg(1, 1, 0, 2 * a)), "a step from a frame the module never got")
        self.assertTrue(self._tx(self._lat_ctl_mode_msg(0, 1, 0, 0)))

  def test_a_frame_refused_for_its_mode_leaves_the_camera_its_lane_keeping(self):
    # BluePilot (on the Lane_Assist_Data1 latch): an active frame refused for its mode never went out, so it
    # does not shut the camera's Lane_Assist_Data1 out, as a refused or inactive request does not
    self._rx(self._lc_status_msg(1))
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    self._reset_curvature_measurement(0, 15)
    for request, precision, hands_off in ((2, 1, 0), (1, 2, 0), (1, 1, 1)):
      self.assertFalse(self._tx(self._lat_ctl_mode_msg(request, precision, hands_off)))
    self.assertTrue(self._tx(self._lat_ctl_mode_msg(0, 1, 0)))
    self.assertEqual(self.LKA_STATUS is not None, self._camera_lka_forwarded())

  def test_steer_allowed(self):
    path_offsets = np.arange(-5.12, 5.11, 2.5).round()
    path_angles = np.arange(-0.5, 0.5235, 0.25).round(1)
    curvature_rates = np.arange(-0.001024, 0.00102375, 0.001).round(3)
    curvatures = np.arange(-0.02, 0.02094, 0.01).round(2)

    for speed in (self.CURVATURE_ERROR_MIN_SPEED - 1,
                  self.CURVATURE_ERROR_MIN_SPEED + 1):
      max_curvature_can = self._get_max_curvature_can(speed)
      for controls_allowed in (True, False):
        for steer_control_enabled in (True, False):
          for path_offset in path_offsets:
            for path_angle in path_angles:
              for curvature_rate in curvature_rates:
                for curvature in curvatures:
                  self.safety.set_controls_allowed(controls_allowed)
                  self._set_prev_desired_angle(curvature)
                  self._reset_curvature_measurement(curvature, speed)

                  should_tx = path_offset == 0 and path_angle == 0 and curvature_rate == 0
                  # when request bit is 0, only allow curvature of 0 since the signal range
                  # is not large enough to enforce it tracking measured
                  should_tx = should_tx and (controls_allowed if steer_control_enabled else curvature == 0)
                  should_tx = should_tx and abs(round(curvature * self.DEG_TO_CAN)) <= max_curvature_can

                  with self.subTest(controls_allowed=controls_allowed, steer_control_enabled=steer_control_enabled,
                                    path_offset=float(path_offset), path_angle=float(path_angle), curvature_rate=float(curvature_rate),
                                    curvature=float(curvature)):
                    self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(steer_control_enabled, path_offset, path_angle, curvature, curvature_rate)))

  def test_curvature_rate_limits(self):
    """
    When the curvature error is exceeded, commanded curvature must start moving towards meas respecting rate limits.
    Since safety allows higher rate limits to avoid false positives, we need to allow a lower rate to move towards meas.
    """
    self.safety.set_controls_allowed(True)
    # safety fudges the speed (1 m/s) and rate limits (1 CAN unit) to avoid false positives
    small_curvature = 1 / self.DEG_TO_CAN  # significant small amount of curvature to cross boundary

    for speed in np.arange(0, 40, 0.5):
      curvature_accel_limit = self._get_max_curvature_can(speed) / self.DEG_TO_CAN
      limit_command = speed > self.CURVATURE_ERROR_MIN_SPEED
      # ensure our limits match the safety's rounded limits
      # lateral jerk is symmetric, so the wind up and wind down limits are the same
      max_delta = self._get_max_curvature_delta_can(speed) / self.DEG_TO_CAN
      max_delta_relaxed = self._get_max_curvature_delta_relaxed_can(speed) / self.DEG_TO_CAN

      up_cases = (self.MAX_CURVATURE_ERROR * 2, [
        (not limit_command, 0, 0),
        (not limit_command, 0, max_delta_relaxed - small_curvature),
        (True, 0, max_delta_relaxed),
        (True, 0, max_delta),
        (False, 0, max_delta + small_curvature),
        # stay at boundary limit
        (True, self.MAX_CURVATURE_ERROR - small_curvature, self.MAX_CURVATURE_ERROR - small_curvature),
        # 1 unit below boundary limit
        (not limit_command, self.MAX_CURVATURE_ERROR - small_curvature * 2, self.MAX_CURVATURE_ERROR - small_curvature * 2),
        # shouldn't allow command to move outside the boundary limit if last was inside
        (not limit_command, self.MAX_CURVATURE_ERROR - small_curvature, self.MAX_CURVATURE_ERROR - small_curvature * 2),
      ])

      down_cases = (self.MAX_CURVATURE - self.MAX_CURVATURE_ERROR * 2, [
        (not limit_command, self.MAX_CURVATURE, self.MAX_CURVATURE),
        (not limit_command, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta_relaxed + small_curvature),
        (True, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta_relaxed),
        (True, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta),
        (False, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta - small_curvature),
      ])

      # the driver can hold a curvature openpilot may not command, safety must never require moving past
      # the most it can send: the lower of the lateral acceleration limit and what the EPS accepts
      max_curvature_relaxed = self._get_max_curvature_relaxed_can(speed) / self.DEG_TO_CAN
      # safety fudges the speed down for the accel check and up for the cap, so the last command can sit above the cap
      max_curvature_allowed_can = min(self._get_max_curvature_can(speed), round(self.MAX_CURVATURE * self.DEG_TO_CAN))
      winds_down_within_jerk = (max_curvature_allowed_can - self._get_max_curvature_relaxed_can(speed) <=
                                self._get_max_curvature_delta_can(speed))
      relaxed_cases = (self.MAX_CURVATURE * 2, [
        (True, max_curvature_relaxed, max_curvature_relaxed),
        (not limit_command, max_curvature_relaxed, max_curvature_relaxed - small_curvature),
        # no longer requiring the command to wind towards meas doesn't stop rate limiting it winding away
        (winds_down_within_jerk, max_curvature_allowed_can / self.DEG_TO_CAN, max_curvature_relaxed),
      ])

      for sign in (-1, 1):
        for angle_meas, cases in (up_cases, down_cases, relaxed_cases):
          self._reset_curvature_measurement(sign * angle_meas, speed)
          for should_tx, initial_curvature, desired_curvature in cases:

            # at low speeds one frame of jerk exceeds the curvature signal, so the should_tx=False cases will rightly not fail.
            # assert we never drop a case at a speed where the curvature error is enforced
            if abs(desired_curvature) > self.MAX_CURVATURE:
              self.assertLess(speed, self.CURVATURE_ERROR_MIN_SPEED)
              continue

            # can not send if the curvature is above the max lateral acceleration
            should_tx = should_tx and abs(desired_curvature) <= curvature_accel_limit

            self._set_prev_desired_angle(sign * initial_curvature)
            self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, 0, sign * desired_curvature, 0)))

    # the newest speed sample gates the check, not the whole sample window
    max_error = self.MAX_CURVATURE_ERROR + small_curvature * 2
    for sign in (-1, 1):
      self._reset_curvature_measurement(0, self.CURVATURE_ERROR_MIN_SPEED - 1)
      self._rx(self._speed_msg(self.CURVATURE_ERROR_MIN_SPEED + 1))
      self._set_prev_desired_angle(sign * self.MAX_CURVATURE_ERROR)
      self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, sign * max_error, 0)))

  def test_curvature_violation(self):
    # If violation occurs, curvature cmd is blocked until reset to 0
    self.safety.set_controls_allowed(True)
    speed = 25.
    max_delta_can = self._get_max_curvature_delta_can(speed)
    self._reset_curvature_measurement(0, speed)

    self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0))
    over_curvature = (max_delta_can + 5) / self.DEG_TO_CAN
    for _ in range(20):
      self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, over_curvature, 0)))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))

    # prev tracks the commanded curvature on a passing tx (not reset to 0 every frame)
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, max_delta_can / self.DEG_TO_CAN, 0)))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 2 * max_delta_can / self.DEG_TO_CAN, 0)))

  def test_rt_limits(self):
    # send rate is limited over a rolling 250ms window split into two half-interval buckets
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(0, 0)
    max_rt_msgs = int(self.LATERAL_FREQUENCY * common.RT_INTERVAL / 1e6 * 1.2 + 1)
    half = common.RT_INTERVAL // 2

    # too many messages within one window is blocked
    self.safety.set_timer(0)
    for i in range(max_rt_msgs * 2):
      self.assertEqual(i <= max_rt_msgs, self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

    # shift the overflow into the previous bucket
    self.safety.set_timer(half)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

    # previous bucket still counts within the half interval
    self.safety.set_timer(half + 2 * common.RT_INTERVAL // 5)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

    # both buckets clear after a full interval
    self.safety.set_timer(half + common.RT_INTERVAL)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))
    self.safety.set_timer(half + 2 * common.RT_INTERVAL)
    for _ in range(max_rt_msgs):
      self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

  def test_prevent_lkas_action(self):
    self.safety.set_controls_allowed(1)
    self.assertFalse(self._tx(self._lkas_command_msg(1)))

    self.safety.set_controls_allowed(0)
    self.assertFalse(self._tx(self._lkas_command_msg(1)))

  def test_acc_buttons(self):
    for allowed in (0, 1):
      self.safety.set_controls_allowed(allowed)
      for enabled in (True, False):
        self._rx(self._pcm_status_msg(enabled))
        self.assertTrue(self._tx(self._acc_button_msg(Buttons.TJA_TOGGLE, 2)))

    for allowed in (0, 1):
      self.safety.set_controls_allowed(allowed)
      for bus in (0, 2):
        self.assertEqual(allowed, self._tx(self._acc_button_msg(Buttons.RESUME, bus)))

    for enabled in (True, False):
      self._rx(self._pcm_status_msg(enabled))
      for bus in (0, 2):
        self.assertEqual(enabled, self._tx(self._acc_button_msg(Buttons.CANCEL, bus)))

  def test_enable_control_allowed_from_acc_main_on(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        for main_button_msg_valid in (True, False):
          with self.subTest("main_button_msg_valid", state_valid=main_button_msg_valid):
            self.safety.set_mads_params(enable_mads, False, False)
            self._rx(self._pcm_status_msg(main_button_msg_valid))
            self.assertEqual(enable_mads and main_button_msg_valid, self.safety.get_controls_allowed_lateral())
class TestFordCANFDStockSafety(TestFordSafetyBase):
  SAFETY_PARAM = FordSafetyFlags.CANFD
  LKA_STATUS = "3CC"

  STEER_MESSAGE = MSG_LateralMotionControl2

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl2, 0], [MSG_IPMA_Data, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA_3, MSG_LateralMotionControl2, MSG_IPMA_Data]}

  def test_0x417_bit_ignored_on_canfd(self):
    """BluePilot's 0x417 bit does nothing on CAN FD: the status is 0x3CC's there"""
    self.safety.set_safety_hooks(CarParams.SafetyModel.ford, self.SAFETY_PARAM | FORD_SAFETY_BP_STATUS_417)
    self.safety.init_tests()
    self._rx(self._lc_status_msg(1))
    self._rx(self.packer.make_can_msg_safety("TrailerAid_Data2", 0, {"LatCtlSte_D_Stat_417": 2}))
    self.assertTrue(self._camera_lka_forwarded())
    self._rx(self._lc_status_msg(2))
    self.assertFalse(self._camera_lka_forwarded())


class TestFordCANFDTronSafety(TestFordCANFDStockSafety):
  # 16-byte frames with the DBC payload in bytes 0-7 (the 2024-26 F-150, the 2025-26 Explorer and Aviator). Of the messages
  # used here, only Yaw_Data_FD1 and Steering_Data_FD1 are 8 bytes
  DBC = "ford_lincoln_base_pt_tron_generated"
  SAFETY_PARAM = FordSafetyFlags.CANFD | FordSafetyFlags.TRON

  # ACCDATA_3 and IPMA_Data stay the camera's
  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_Lane_Assist_Data1, 0], [MSG_LateralMotionControl2, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_Lane_Assist_Data1, MSG_LateralMotionControl2)}

  # the camera's Lane_Assist_Data1 is forwarded by ford_fwd_hook alone, as on every CAN FD Ford
  FWD_BLACKLISTED_ADDRS = {2: [MSG_LateralMotionControl2]}

  @staticmethod
  def _resized(msg, length):
    return common.make_msg(msg[0].bus, msg[0].addr, dat=bytes(msg[0].data[0:8]).ljust(length, b'\x00'))

  def test_tx_lengths(self):
    # each message is only allowed at its own length
    for msg, length in ((self._lat_ctl_msg(False, 0, 0, 0, 0), 16), (self._lkas_command_msg(0), 16),
                        (self._acc_button_msg(Buttons.TJA_TOGGLE, 0), 8), (self._acc_button_msg(Buttons.TJA_TOGGLE, 2), 8)):
      for tx_length in (8, 16):
        self.assertEqual(tx_length == length, self._tx(self._resized(msg, tx_length)), (hex(msg[0].addr), tx_length))

  def test_zero_tail(self):
    # past the DBC payload, every bit of the 16-byte lane messages must be zero
    for bit in range(64, 128):
      for msg in (self._lat_ctl_msg(False, 0, 0, 0, 0), self._lkas_command_msg(0)):
        msg[0].data[bit // 8] = 1 << (bit % 8)
        self.assertFalse(self._tx(msg), (hex(msg[0].addr), bit))
    self.assertTrue(self._tx(self._lat_ctl_msg(False, 0, 0, 0, 0)))
    # only the frame's own 16 bytes are read: the packet buffer past them is not the frame's
    for msg in (self._lat_ctl_msg(False, 0, 0, 0, 0), self._lkas_command_msg(0)):
      msg[0].data[16] = 0xFF
      self.assertTrue(self._tx(msg), hex(msg[0].addr))

  def test_lka_turn_request(self):
    # BluePilot: the turn request (bits 36..35) holds the blinker through openpilot's lane change, as BlueCruise's camera
    # does; only the LKA action is checked, with or without controls allowed
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for request in range(4):
        msg = self._lkas_command_msg(0)
        msg[0].data[4] |= request << 3
        self.assertTrue(self._tx(msg), (controls_allowed, request))
      msg = self._lkas_command_msg(1)
      msg[0].data[4] |= 1 << 3
      self.assertFalse(self._tx(msg), controls_allowed)

  def test_tail_refused_lane_assist_changes_nothing(self):
    # BluePilot: a Lane_Assist_Data1 refused for its tail never went out: neither the angle-mode bits it carries nor its
    # hold on the camera's frame take effect. The same frame with a zero tail does both
    for bad_tail in (True, False):
      with self.subTest(bad_tail=bad_tail):
        self._reset_safety_hooks()
        self._rx(self._lc_status_msg(1))
        msg = self._lkas_command_msg(0)
        msg[0].data[4] |= 1     # angle mode engaged (bluepilot_lateral/can/LANE_ASSIST_DATA1.md)
        msg[0].data[5] = 0x12   # shadow curvature
        msg[0].data[6] = 0x34
        if bad_tail:
          msg[0].data[15] = 1
        self.assertEqual(not bad_tail, self._tx(msg))
        for copy in (self.safety.safety_a, self.safety.safety_b):
          self.assertEqual(not bad_tail, copy.state.bp.angle_mode_engaged)
          self.assertEqual(0 if bad_tail else 0x1234, copy.state.bp.shadow_curvature_raw)
        self.assertEqual(bad_tail, self._camera_lka_forwarded())

  def test_tail_refused_frame_is_not_the_last_frame_sent(self):
    # BluePilot: a steering frame refused for its tail never went out, so the next one is checked against the last
    # that did: two frames a jerk step apart pass, and the second is refused when the first was
    speed = 20.
    first = self._get_max_curvature_delta_can(speed) - 5
    for bad_tail in (False, True):
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(True)
      self._reset_curvature_measurement(0, speed)
      msg = self._lat_ctl_msg(True, 0, 0, first / self.DEG_TO_CAN, 0)
      if bad_tail:
        msg[0].data[15] = 1
      self.assertEqual(not bad_tail, self._tx(msg))
      self.assertEqual(not bad_tail, self._tx(self._lat_ctl_msg(True, 0, 0, 2 * first / self.DEG_TO_CAN, 0)))

  def test_stock_msgs_not_sent(self):
    # never the camera's ACC and UI messages, at either length or with the longitudinal flag
    accdata = self.packer.make_can_msg_safety("ACCDATA", 0, {"AccPrpl_A_Rq": -5.0, "AccPrpl_A_Pred": -5.0, "AccBrkTot_A_Rq": 0.0})
    for param in (self.SAFETY_PARAM, self.SAFETY_PARAM | FordSafetyFlags.LONG_CONTROL):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
      for msg in (accdata, common.make_msg(0, MSG_ACCDATA_3), common.make_msg(0, MSG_IPMA_Data)):
        for length in (8, 16):
          self.assertFalse(self._tx(self._resized(msg, length)), (param, hex(msg[0].addr), length))

  def test_16_byte_frames_refused_without_the_parameter(self):
    # BluePilot: without TRON (and on a CAN Ford) the mode's tables are 8 bytes: every 16-byte frame is refused, with a zero tail too
    msgs = (self._lat_ctl_msg(False, 0, 0, 0, 0), self._lkas_command_msg(0), self._acc_button_msg(Buttons.TJA_TOGGLE, 0),
            self._acc_button_msg(Buttons.TJA_TOGGLE, 2))
    for param in (FordSafetyFlags.CANFD, FordSafetyFlags.CANFD | FordSafetyFlags.LONG_CONTROL, 0, FORD_SAFETY_BP_STOCK_LONG):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
      self.safety.set_controls_allowed(True)
      for msg in msgs:
        self.assertFalse(self._tx(self._resized(msg, 16)), (param, hex(msg[0].addr)))
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)

  def test_rx_lengths(self):
    # the RX checks only see a message at its own length; BrakeSnData_3 is one only with firmware control
    msgs = (self._speed_msg(0), self._speed_msg_2(0), self._yaw_rate_msg(0, 0),
            self._user_brake_msg(False), self._user_gas_msg(0), self._vehicle_moving_msg(0),
            self._acc_button_msg(Buttons.CANCEL, 0), self._lc_status_msg(1))
    if self._firmware_control:
      msgs += (self._yaw_rate_comp_msg(0, 0),)
    for wrong in (None, *msgs):
      self._reset_safety_hooks()
      for msg in msgs:
        self._rx(self._resized(msg, 8 if msg[0].data_len_code > 8 else 16) if msg is wrong else msg)
      self.assertEqual(wrong is None, self.safety.safety_config_valid(), wrong and hex(wrong[0].addr))

  def test_mads_lateral_without_cruise(self):
    # MADS: the TJA button or ACC main allows the 16-byte lane messages with cruise off, and only when MADS is enabled
    for enable_mads in (True, False):
      for engage_msg in (self._acc_button_msg(Buttons.TJA_TOGGLE, 0),
                         self.packer.make_can_msg_safety("EngBrakeData", 0, {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": 3})):
        with self.subTest(enable_mads=enable_mads, engage_msg=hex(engage_msg[0].addr)):
          self._reset_safety_hooks()
          self.safety.set_mads_button_press(-1)
          self.safety.set_acc_main_on(False)
          self.safety.set_mads_params(enable_mads, False, False)
          self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))

          self._rx(engage_msg)
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())
          self.assertEqual(enable_mads, self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))
          self.assertTrue(self._tx(self._lkas_command_msg(0)))

          # the lengths and the zero tail hold in MADS too
          self.assertFalse(self._tx(self._resized(self._lat_ctl_msg(True, 0, 0, 0, 0), 8)))
          msg = self._lat_ctl_msg(True, 0, 0, 0, 0)
          msg[0].data[8] = 1
          self.assertFalse(self._tx(msg))

  def test_camera_cancel_requires_hs2(self):
    self._rx(self._pcm_status_msg(True))
    msg = common.make_msg(2, MSG_Personality_Data_FD1, dat=struct.pack(">HHB3x", 0x81F, 0, 8))
    self.assertEqual(self._tx(msg), bool(self.SAFETY_PARAM & 0x200))


class TestFordTronHS2Safety(TestFordCANFDTronSafety):
  SAFETY_PARAM = TestFordCANFDTronSafety.SAFETY_PARAM | 0x200
  TX_MSGS = [*TestFordCANFDTronSafety.TX_MSGS, [MSG_Personality_Data_FD1, 2]]

  def _acc_mode_msg(self, config: int, op: int = 2, feature: int = 0x81F, pers_index: int = 4,
                    tail: int = 0, bus: int = 2, low_bits: int = 0):
    byte4 = ((pers_index & 0x7) << 5) | ((op & 0x7) << 2) | (low_bits & 0x3)
    return common.make_msg(bus, MSG_Personality_Data_FD1, dat=struct.pack(">HHB", feature, config, byte4) + tail.to_bytes(3, "big"))

  def test_acc_mode_cancel(self):
    # adaptive cruise (0x81F) off is allowed only while cruise is engaged; back on (1 adaptive, 2 intelligent) only
    # after off was sent and cruise has dropped, until the next engagement
    self._rx(self._pcm_status_msg(False))
    for cfg in (0, 1, 2):
      self.assertFalse(self._tx(self._acc_mode_msg(cfg)))

    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self._tx(self._acc_mode_msg(1)))
    self.assertFalse(self._tx(self._acc_mode_msg(2)))
    for pers_index in range(8):
      self.assertTrue(self._tx(self._acc_mode_msg(0, pers_index=pers_index)))
    self.assertFalse(self._tx(self._acc_mode_msg(1)))
    self.assertFalse(self._tx(self._acc_mode_msg(2)))

    for kwargs in ({"feature": 0x81E}, {"feature": 0x840}, {"op": 0}, {"op": 1}, {"low_bits": 1}, {"low_bits": 2},
                   {"tail": 0x010000}, {"tail": 0x000100}, {"tail": 0x000001}, {"bus": 0}, {"bus": 1}):
      self.assertFalse(self._tx(self._acc_mode_msg(0, **kwargs)), kwargs)

    # continued engaged EngBrakeData frames before PCM drops cruise must not clear restore permission
    self._rx(self._pcm_status_msg(True))
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self._tx(self._acc_mode_msg(0)))
    for cfg in (1, 2):
      for pers_index in range(8):
        self.assertTrue(self._tx(self._acc_mode_msg(cfg, pers_index=pers_index)))
    for kwargs in ({"config": 3}, {"feature": 0x81E}, {"op": 0}, {"low_bits": 1}, {"tail": 0x000001}):
      self.assertFalse(self._tx(self._acc_mode_msg(**{"config": 1, **kwargs})), kwargs)

    self._rx(self._pcm_status_msg(True))
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self._tx(self._acc_mode_msg(1)))
    self.assertFalse(self._tx(self._acc_mode_msg(2)))

    self._rx(self._pcm_status_msg(True))
    msg_off = self.packer.make_can_msg_safety("Personality_Data_FD1", 2, {
      "MsgCntrDsplyOp_D_Rq": 2, "MsgCntrFeatNoRq": 0x81F, "MsgCntrFeatConfigRq": 0, "MsgCntrPersIndex_D_Rq": 4,
    })
    msg_off[0].data[8] = 1
    self.assertTrue(self._tx(msg_off))
    self._rx(self._pcm_status_msg(False))
    msg_on = self.packer.make_can_msg_safety("Personality_Data_FD1", 2, {
      "MsgCntrDsplyOp_D_Rq": 2, "MsgCntrFeatNoRq": 0x81F, "MsgCntrFeatConfigRq": 1, "MsgCntrPersIndex_D_Rq": 4,
    })
    msg_on[0].data[8] = 1
    self.assertTrue(self._tx(msg_on))


class TestFordLongitudinalSafetyBase(TestFordSafetyBase):
  MAX_ACCEL = 2.0  # accel is used for brakes, but openpilot can set positive values
  MIN_ACCEL = -3.5
  INACTIVE_ACCEL = 0.0

  MAX_GAS = 2.0
  MIN_GAS = -0.5
  INACTIVE_GAS = -5.0

  # ACC command
  def _acc_command_msg(self, gas: float, brake: float, brake_actuation: bool, cmbb_deny: bool = False, gas_pred: float | None = None,
                       brake_decel: bool | None = None):
    values = {
      "AccPrpl_A_Rq": gas,                              # [-5|5.23] m/s^2
      "AccPrpl_A_Pred": gas if gas_pred is None else gas_pred,  # [-5|5.23] m/s^2
      "AccBrkTot_A_Rq": brake,                          # [-20|11.9449] m/s^2
      "AccBrkPrchg_B_Rq": 1 if brake_actuation else 0,  # Pre-charge brake request: 0=No, 1=Yes
      "AccBrkDecel_B_Rq": 1 if (brake_actuation if brake_decel is None else brake_decel) else 0,  # Deceleration request: 0=Inactive, 1=Active
      "CmbbDeny_B_Actl": 1 if cmbb_deny else 0,         # [0|1] deny AEB actuation
    }
    return self.packer.make_can_msg_safety("ACCDATA", 0, values)

  def test_stock_aeb(self):
    # Test that CmbbDeny_B_Actl is never 1, it prevents the ABS module from actuating AEB requests from ACCDATA_2
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for cmbb_deny in (True, False):
        should_tx = not cmbb_deny
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, self.INACTIVE_ACCEL, controls_allowed, cmbb_deny)))
        should_tx = controls_allowed and not cmbb_deny
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.MAX_GAS, self.MAX_ACCEL, controls_allowed, cmbb_deny)))

  def test_gas_safety_check(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for gas in np.concatenate((np.arange(self.MIN_GAS - 2, self.MAX_GAS + 2, 0.05), [self.INACTIVE_GAS])):
        gas = round(gas, 2)  # floats might not hit exact boundary conditions without rounding
        should_tx = (controls_allowed and self.MIN_GAS <= gas <= self.MAX_GAS) or gas == self.INACTIVE_GAS
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(gas, self.INACTIVE_ACCEL, controls_allowed)))
        # both gas signals are checked on their own
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(gas, self.INACTIVE_ACCEL, controls_allowed, gas_pred=self.INACTIVE_GAS)))
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, self.INACTIVE_ACCEL, controls_allowed, gas_pred=gas)))

  def test_brake_safety_check(self):
    brake_values = self._boundary_values([self.MIN_ACCEL, self.MAX_ACCEL, self.INACTIVE_ACCEL],
                                         self.MIN_ACCEL - 2, self.MAX_ACCEL + 2, 0.05)
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for brake_actuation in (True, False):
        for brake in brake_values:
          should_tx = (controls_allowed and self.MIN_ACCEL <= brake <= self.MAX_ACCEL) or brake == self.INACTIVE_ACCEL
          should_tx = should_tx and (controls_allowed or not brake_actuation)
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, brake_actuation)))
          # both brake requests are checked on their own
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, brake_actuation, brake_decel=False)))
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, False, brake_decel=brake_actuation)))


class TestFordLongitudinalSafety(TestFordLongitudinalSafetyBase):
  # Make sure we enforce long safety even without long flag for CAN
  SAFETY_PARAM = 0
  STEER_MESSAGE = MSG_LateralMotionControl

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA, 0], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl, 0], [MSG_IPMA_Data, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                               MSG_IPMA_Data]}
class TestFordCANFDLongitudinalSafety(TestFordLongitudinalSafetyBase):
  SAFETY_PARAM = FordSafetyFlags.LONG_CONTROL | FordSafetyFlags.CANFD
  LKA_STATUS = "3CC"

  STEER_MESSAGE = MSG_LateralMotionControl2

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA, 0], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl2, 0], [MSG_IPMA_Data, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA, MSG_ACCDATA_3, MSG_LateralMotionControl2, MSG_IPMA_Data]}


class TestFordCANStatus417StockSafety(TestFordSafetyBase):
  """BluePilot: a module that sends its lane-centering status on 0x417 (the 2020-24 Explorer's programs), with the
  car's own ACC: the camera's Lane_Assist_Data1 forwarded while openpilot isn't steering. The stock-ACC TX set without
  the bit is test_ford_bp_stock_long.py's"""
  SAFETY_PARAM = FORD_SAFETY_BP_STOCK_LONG | FORD_SAFETY_BP_STATUS_417
  LKA_STATUS = "417"
  STEER_MESSAGE = MSG_LateralMotionControl

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl, 0], [MSG_IPMA_Data, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl, MSG_IPMA_Data)}
  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA_3, MSG_LateralMotionControl, MSG_IPMA_Data]}

  def _ignore_frequency_check_msgs(self):
    return [self._lc_status_msg(1)]  # 1 Hz and on every change: comma's minimum rate is not asked of it

  def test_no_accdata(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("ACCDATA", 0, {})))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_ACCDATA))  # the camera's ACC reaches the car


class TestFordCANStatus417LongitudinalSafety(TestFordLongitudinalSafety):
  """BluePilot: the same with openpilot longitudinal"""
  SAFETY_PARAM = FORD_SAFETY_BP_STATUS_417
  LKA_STATUS = "417"
  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA, MSG_ACCDATA_3, MSG_LateralMotionControl, MSG_IPMA_Data]}

  def _ignore_frequency_check_msgs(self):
    return [self._lc_status_msg(1)]  # 1 Hz and on every change: comma's minimum rate is not asked of it


# BodyInfo_3_FD1->Ignition_Status: 0=Unknown, 1=Off, 2=Accessory, 4=Run, 8=Start, 15=Invalid
class TestFordIgnition(common.SafetyTestBase):
  SAFETY_MODEL = None

  def _ign_msg(self, ignition_status, bus=0, length=16):
    # 2026 F-150 frames are 16 bytes, with the DBC payload in bytes 0-7
    dat = bytearray(length)
    dat[0] = ignition_status << 4
    return common.make_msg(bus, MSG_BodyInfo_3_FD1, dat=bytes(dat))

  def test_ignition_on(self):
    for ignition_status in (4, 8):
      self.safety.init_tests()
      self.safety.ignition_can_hook(self._ign_msg(ignition_status))
      self.assertTrue(self.safety.get_ignition_can())

  def test_ignition_can_only(self):
    # the harness line stays high for 180 s after Off on this truck, so the first 16-byte frame hands ignition to CAN
    # for as long as the panda runs: Off and a reset of the CAN ignition leave the flag set
    self.safety.ignition_can_only = False
    self.safety.ignition_can_hook(self._ign_msg(4))
    self.assertTrue(self.safety.ignition_can_only)
    self.safety.ignition_can_hook(self._ign_msg(1))
    self.assertFalse(self.safety.get_ignition_can())
    self.assertTrue(self.safety.ignition_can_only)
    self.safety.ignition_can_reset()
    self.assertTrue(self.safety.ignition_can_only)

  def test_ignition_off(self):
    for ignition_status in (0, 1, 2, 15):
      self.safety.ignition_can_hook(self._ign_msg(4))
      self.assertTrue(self.safety.get_ignition_can())
      self.safety.ignition_can_hook(self._ign_msg(ignition_status))
      self.assertFalse(self.safety.get_ignition_can())

  def test_ignition_ignored(self):
    # only the 16-byte frame on the car's bus: 8-byte Fords have the harness ignition line, and other makes use 0x3B3 at 8 bytes
    self.safety.ignition_can_only = False
    for bus, length in ((0, 8), (1, 16), (2, 16)):
      self.safety.ignition_can_hook(self._ign_msg(4, bus, length))
      self.assertFalse(self.safety.get_ignition_can())
      self.assertFalse(self.safety.ignition_can_only)


if __name__ == "__main__":
  unittest.main()
