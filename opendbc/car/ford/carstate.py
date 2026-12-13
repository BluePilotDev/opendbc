import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import DBC, CarControllerParams, FordFlags
from opendbc.car.interfaces import CarStateBase
from opendbc.bluepilot_lateral.host_types import PscmStatus  # BluePilot
from opendbc.bluepilot_lateral.core.strategy import limit_status_on_0x417  # BluePilot
from opendbc.bluepilot_lateral.core.values_ext import firmware_control  # BluePilot

from opendbc.sunnypilot.car.ford.mads import MadsCarState
from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import CarStateExt as BluePilotCarStateExt, can_messages, \
  CLUSTER_MIN_SPEED, CLUSTER_SPEED_HYST_GAP  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.carstate_ext import CarStateExt  # BluePilot (bp-full): Edge MK2
from opendbc.sunnypilot.car.ford.bluepilot.mads_main_off import MadsMainOffExt  # BluePilot (bp-full): TRON main ends MADS

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType
# BluePilot: the brake module's compensated yaw rate (BrakeSnData_3, 0x077), the yaw every steering module run steers on.
# The brake module's first frames after it starts carry every signal at its top (raw 0xFFE, +74.96 deg/s): no sample
YAW_RATE_077_NO_SAMPLE = 0xFFE * 0.03663 - 75 - 0.01  # deg/s: at or above it, the power-up pattern
# BluePilot: the module's limit status on 0x417 is sent on every change and once a second (period 1000 ms;
# on a logged drive at most 1.04 s between frames): once its last frame is
# three periods old the module has stopped sending it, and the status is not known
PSCM_LIMIT_417_MAX_AGE_FRAMES = 300                    # 3 s


class CarState(CarStateBase, MadsCarState, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    MadsCarState.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)  # BluePilot (bp-full): Edge MK2
    self.stock_aeb_torque_cut = False  # BluePilot: the camera's AEB engine-torque cut, passed on in openpilot's ACCDATA
    self.bp = BluePilotCarStateExt(CP)  # BluePilot (bp-full)
    self.bp_mads_main_off = MadsMainOffExt(CP)  # BluePilot (bp-full): TRON main ends MADS
    self.steering_tx_blocked = 0  # BluePilot: steering frames the panda refused, counted by CarInterface.update
    self.steering_returns: list[tuple[bytes, bool]] = []  # BluePilot: steering frames returned (on the bus or refused)
    self.cluster_min_speed, self.cluster_speed_hyst_gap = CLUSTER_MIN_SPEED, CLUSTER_SPEED_HYST_GAP  # BluePilot (bp-full)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    if CP.transmissionType == TransmissionType.automatic:
      self.shifter_values = can_define.dv["PowertrainData_10"]["TrnRng_D_Rq"]

    self.distance_button = 0
    self.lc_button = 0
    self.pscm_status = None  # BluePilot: set on cars whose steering module reports its status (CAN FD)
    # BluePilot: the module's limit status where it is sent on 0x417 rather than 0x3CC (the 2020-24 Explorer's programs,
    # bluepilot_lateral core/strategy.py limit_status_on_0x417); None until its first frame and on every other car
    self.pscm_limit = None
    # BluePilot (bp-full): the module's lane-centering status (LatCtlSte_D_Stat's values) for openpilot's own
    # Lane_Assist_Data1 (sunnypilot/car/ford/bluepilot/lka_ext.py): 0x3CC on CAN FD, 0x417 where the module sends it
    # there (held and aged out as the limit status); None until known and on every other car
    self.pscm_lc_state = None
    self.limit_status_0x417 = not CP.flags & FordFlags.CANFD and limit_status_on_0x417(CP)
    self._limit_417_ts, self._limit_417_age = 0, PSCM_LIMIT_417_MAX_AGE_FRAMES
    # BluePilot: with firmware control selected at car start (startup bit 6), the yaw rate the band on its rows without
    # path angle is measured on, as the panda measures it (modes/ford.h): the last 0x077 sample that carries a value,
    # held over a late or no-value frame as the panda holds its measurement; 0 before any, and always 0 without it.
    # The panda divides each sample by the speed it holds when the frame arrives, and 0x077 and the speed (0x415) each
    # come every 20 ms, about 10 ms apart: yaw_rate_meas_speeds are the speeds it can have used for this sample, the
    # speed before and after the frames that brought it (one when no speed frame came with it)
    self.yaw_rate_meas = 0.0
    self.yaw_rate_meas_speeds: tuple[float, ...] = (0.0,)
    self._speed_ts, self._speed_last = 0, 0.0
    self._yaw_077_meas_ts = 0
    self.yaw_rate_077 = firmware_control(CP_SP.safetyParam)  # BluePilot: 0x077 is parsed (get_can_parsers)

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # Occasionally on startup, the ABS module recalibrates the steering pinion offset, so we need to block engagement
    # The vehicle usually recovers out of this state within a minute of normal driving
    if not self.CP.flags & FordFlags.ALT_STEER_ANGLE:  # BluePilot (bp-full): the Edge MK2 has no SteeringPinion_Data
      ret.vehicleSensorsInvalid = cp.vl["SteeringPinion_Data"]["StePinCompAnEst_D_Qf"] != 3

    # car speed
    ret.vEgoRaw = cp.vl["BrakeSysFeatures"]["Veh_V_ActlBrk"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.yawRate = cp.vl["Yaw_Data_FD1"]["VehYaw_W_Actl"]
    ret.standstill = cp.vl["DesiredTorqBrk"]["VehStop_D_Stat"] == 1

    # gas pedal
    ret.gasPressed = cp.vl["EngVehicleSpThrottle"]["ApedPos_Pc_ActlArb"] / 100. > 1e-6

    # brake pedal
    ret.brakePressed = cp.vl["EngBrakeData"]["BpedDrvAppl_D_Actl"] == 2
    ret.parkingBrake = cp.vl["DesiredTorqBrk"]["PrkBrkStatus"] in (1, 2)

    # steering wheel
    if self.CP.flags & FordFlags.ALT_STEER_ANGLE:  # BluePilot (bp-full): Edge MK2
      ret.steeringAngleDeg = CarStateExt.update_alt_steering_angle(self, cp)
    else:
      ret.steeringAngleDeg = cp.vl["SteeringPinion_Data"]["StePinComp_An_Est"]
    ret.steeringTorque = cp.vl["EPAS_INFO"]["SteeringColumnTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    ret.steerFaultTemporary = cp.vl["EPAS_INFO"]["EPAS_Failure"] == 1
    ret.steerFaultPermanent = cp.vl["EPAS_INFO"]["EPAS_Failure"] in (2, 3)
    ret.espDisabled = cp.vl["Cluster_Info1_FD1"]["DrvSlipCtlMde_D_Rq"] != 0  # 0 is default mode
    # the PSCM stops lane assist (LaActAvail_D_Actl -> 0) when ABS is active
    ret.espActive = bool(cp.vl["DesiredTorqBrk"]["AbsActv_B_Actl"])
    # BluePilot: or stability-control braking (StabCtlBrkActv_B_Actl, same frame, byte 2 bit 7). The steering module ramps
    # lane centering out on either flag and reports Unavailable until both clear, so openpilot steps back with it. Read
    # in the 2021-26 F-150, Mach-E, Escape and Bronco Sport steering modules' firmware
    ret.espActive = ret.espActive or bool(cp.vl["DesiredTorqBrk"]["StabCtlBrkActv_B_Actl"])

    if self.CP.flags & FordFlags.CANFD:
      # this signal is always 0 on non-CAN FD cars
      ret.steerFaultTemporary |= cp.vl["Lane_Assist_Data3_FD1"]["LatCtlSte_D_Stat"] not in (1, 2, 3)
      # BluePilot: the steering module's whole lane-centering status, for the lateral controller
      self.pscm_status = PscmStatus.from_can(cp.vl["Lane_Assist_Data3_FD1"])
    if self.yaw_rate_077:
      ts_077 = cp.ts_nanos["BrakeSnData_3"]["VehYawComp_W_Actl"]
      yaw_077 = cp.vl["BrakeSnData_3"]["VehYawComp_W_Actl"]
      ts_speed = cp.ts_nanos["BrakeSysFeatures"]["Veh_V_ActlBrk"]
      if ts_077 != 0 and ts_077 != self._yaw_077_meas_ts and yaw_077 < YAW_RATE_077_NO_SAMPLE:
        self.yaw_rate_meas = math.radians(yaw_077)
        came_with = ts_speed != self._speed_ts and self._speed_ts != 0
        self.yaw_rate_meas_speeds = (self._speed_last, ret.vEgoRaw) if came_with else (ret.vEgoRaw,)
      self._yaw_077_meas_ts = ts_077
      if ts_speed != self._speed_ts:
        self._speed_ts, self._speed_last = ts_speed, ret.vEgoRaw
    if self.limit_status_0x417:
      # BluePilot: 0x417 byte 2, sent on every change and once a second, so the value held between its frames is exact;
      # none once its last frame is PSCM_LIMIT_417_MAX_AGE_FRAMES old (the module stopped sending it)
      ts_417 = cp.ts_nanos["TrailerAid_Data2"]["LatCtlLim_D_Stat_417"]
      self._limit_417_age = 0 if ts_417 != self._limit_417_ts else self._limit_417_age + 1
      self._limit_417_ts = ts_417
      self.pscm_limit = int(cp.vl["TrailerAid_Data2"]["LatCtlLim_D_Stat_417"]) \
        if ts_417 != 0 and self._limit_417_age < PSCM_LIMIT_417_MAX_AGE_FRAMES else None
      self.pscm_lc_state = int(cp.vl["TrailerAid_Data2"]["LatCtlSte_D_Stat_417"]) if self.pscm_limit is not None else None  # bp-full
    elif self.CP.flags & FordFlags.CANFD:
      self.pscm_lc_state = int(cp.vl["Lane_Assist_Data3_FD1"]["LatCtlSte_D_Stat"])  # BluePilot (bp-full)

    # cruise state
    is_metric = cp.vl["INSTRUMENT_PANEL"]["METRIC_UNITS"] == 1 if not self.CP.flags & FordFlags.CANFD else self.bp.canfd_is_metric(cp_cam)  # BluePilot
    ret.cruiseState.speed = cp.vl["EngBrakeData"]["Veh_V_DsplyCcSet"] * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)
    ret.cruiseState.enabled = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (4, 5)
    ret.cruiseState.available = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (3, 4, 5)
    ret.cruiseState.nonAdaptive = cp.vl["Cluster_Info1_FD1"]["AccEnbl_B_RqDrv"] == 0
    ret.cruiseState.standstill = cp.vl["EngBrakeData"]["AccStopMde_D_Rq"] == 3
    ret.accFaulted = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (1, 2)
    if not self.CP.openpilotLongitudinalControl:
      ret.accFaulted = ret.accFaulted or cp_cam.vl["ACCDATA"]["CmbbDeny_B_Actl"] == 1
    else:
      # BluePilot: the ABS's ACC monitor has latched on DesiredTorqBrk (0x213); check on every openpilot-longitudinal
      # Ford since camera 0x186 is blocked under openpilot longitudinal
      ret.accFaulted = ret.accFaulted or cp.vl["DesiredTorqBrk"]["AccBrkDeny_B_Actl"] == 1
      # End BluePilot
    # BluePilot: the brake module has withdrawn ACC braking (hot discs) and the PCM is not told, so cruise stays on asking
    # for braking it no longer gets. The module's disc model sets AccBrkDis_B_Actl (DesiredTorqBrk, 0x213) at 450 degC,
    # ramps its ACC brake torque to 0 over about 1.4 s, and holds the bit until the disc has cooled to 250 degC. Only with
    # cruise on: the module also reads "not enabled" for its first 1-10 s after ignition, with cruise off. Its warning
    # (AccBrkWarm_B_Actl, 50-100 degC earlier) is not a fault: it still brakes as cold then
    if self.CP.openpilotLongitudinalControl and ret.cruiseState.enabled:
      ret.accFaulted = ret.accFaulted or cp.vl["DesiredTorqBrk"]["AccBrkDis_B_Actl"] == 1
    # End BluePilot
    self.bp_mads_main_off.update_carstate(ret, cp)  # BluePilot (bp-full): TRON main in MADS hides the truck's engage

    # gear
    if self.CP.transmissionType == TransmissionType.automatic:
      if self.CP.flags & FordFlags.ALT_STEER_ANGLE:  # BluePilot (bp-full): Edge MK2
        gear = CarStateExt.alt_gear(self, cp)
      elif self.CP.flags & FordFlags.CANFD:  # BluePilot (bp-full): the shifter's request, as in BP7
        gear = self.bp.canfd_gear(cp)
      else:
        gear = self.shifter_values.get(cp.vl["PowertrainData_10"]["TrnRng_D_Rq"])
      ret.gearShifter = self.parse_gear_shifter(gear)
    elif self.CP.transmissionType == TransmissionType.manual:
      if bool(cp.vl["BCM_Lamp_Stat_FD1"]["RvrseLghtOn_B_Stat"]):
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive

    # safety
    ret.stockFcw = bool(cp_cam.vl["ACCDATA_3"]["FcwVisblWarn_B_Rq"])
    ret.stockAeb = bool(cp_cam.vl["ACCDATA_2"]["CmbbBrkDecel_B_Rq"])
    # BluePilot: the camera's AEB engine-torque cut (its ACCDATA, 0x186, CmbbEngTqMn_B_Rq) with 200 ms freshness
    # watchdog in carstate_ext.py so a camera dropout mid-AEB cannot latch engine-torque cut on
    self.stock_aeb_torque_cut = self.bp.camera_aeb_torque_cut(cp_cam)
    # End BluePilot

    # button presses
    ret.leftBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 1
    ret.rightBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 2
    # TODO: block this going to the camera otherwise it will enable stock TJA
    ret.genericToggle = bool(cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"])
    prev_distance_button = self.distance_button
    prev_lc_button = self.lc_button
    self.distance_button = cp.vl["Steering_Data_FD1"]["AccButtnGapTogglePress"]
    self.lc_button = bool(cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"])

    # lock info
    ret.doorOpen = any([cp.vl["BodyInfo_3_FD1"]["DrStatDrv_B_Actl"], cp.vl["BodyInfo_3_FD1"]["DrStatPsngr_B_Actl"],
                        cp.vl["BodyInfo_3_FD1"]["DrStatRl_B_Actl"], cp.vl["BodyInfo_3_FD1"]["DrStatRr_B_Actl"]])
    ret.seatbeltUnlatched = cp.vl["RCMStatusMessage2_FD1"]["FirstRowBuckleDriver"] == 2

    # blindspot sensors
    if self.CP.flags & FordFlags.HAS_BSM:
      cp_bsm = cp_cam if self.CP.flags & FordFlags.CANFD else cp
      ret.leftBlindspot = cp_bsm.vl["Side_Detect_L_Stat"]["SodDetctLeft_D_Stat"] != 0
      ret.rightBlindspot = cp_bsm.vl["Side_Detect_R_Stat"]["SodDetctRight_D_Stat"] != 0

    # Stock steering buttons so that we can passthru blinkers etc.
    self.buttons_stock_values = cp.vl["Steering_Data_FD1"]
    # Stock values from IPMA so that we can retain some stock functionality
    self.acc_tja_status_stock_values = cp_cam.vl["ACCDATA_3"]
    self.lkas_status_stock_values = cp_cam.vl["IPMA_Data"]
    self.lka_stock_values = cp_cam.vl["Lane_Assist_Data1"]  # BluePilot (bp-full): lka_ext.py

    MadsCarState.update_mads(self, ret, can_parsers)
    self.bp.update(ret, ret_sp, cp, cp_cam)  # BluePilot (bp-full): cruise buttons, posted limit, hybrid values

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(self.lc_button, prev_lc_button, {1: ButtonType.lkas}),
      *self.bp.button_events,  # BluePilot (bp-full)
      *self.bp_mads_main_off.button_events,  # BluePilot (bp-full): TRON main ends MADS when the truck refuses
    ]
    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    pt_messages, cam_messages = can_messages(CP)  # BluePilot (bp-full): its optional messages, before anything reads them
    if CP.flags & FordFlags.ALT_STEER_ANGLE:  # BluePilot (bp-full): Edge MK2
      pt_messages += CarStateExt.alt_steer_angle_messages()
    if not CP.flags & FordFlags.CANFD and limit_status_on_0x417(CP):  # BluePilot: optional, never required to arrive
      pt_messages.append(("TrailerAid_Data2", float('nan')))
    if firmware_control(CP_SP.safetyParam):  # BluePilot: required with firmware control only, as the panda requires it
      pt_messages.append(("BrakeSnData_3", 50))
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).main),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).camera),
    }
