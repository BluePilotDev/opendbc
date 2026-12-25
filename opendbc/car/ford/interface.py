from typing import cast

import numpy as np
from opendbc.car import DT_CTRL, Bus, get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.radar_interface import RadarInterface
from opendbc.car.ford.values import CarControllerParams, DBC, Ecu, FordFlags, RADAR, FordSafetyFlags
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.sunnypilot.car.ford.bluepilot.interfaces_ext import apply_ford_ext_params, apply_ford_ext_params_sp
from opendbc.sunnypilot.car.ford.bluepilot.radar_canfd import record_radar_on_bus  # BluePilot

TransmissionType = structs.CarParams.TransmissionType


# BluePilot: pandad returns each frame the panda refused on its bus plus this, and each frame it put on the bus on its bus
# plus the other (selfdrive/pandad/panda.h; the panda pushes both into its one receive queue, board/drivers/can_common.h
# can_send and fdcan.h, so they come back in the order the panda handled them)
CAN_REJECTED_BUS_OFFSET = 0xC0
CAN_RETURNED_BUS_OFFSET = 0x80
STEERING_ADDRS = (0x3D3, 0x3D6)  # LateralMotionControl, LateralMotionControl2
# BluePilot: the returned steering frames kept for BluePilot lateral, one second's worth (20 Hz). Its controller takes them
# at every steering frame on a row with path angle; on every other Ford nobody takes them, and the list must not grow
STEERING_RETURNS_KEPT = round(1 / (DT_CTRL * CarControllerParams.STEER_STEP))


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.low, structs.CarState.GearShifter.manumatic)

  def update(self, can_packets):
    # BluePilot: one packet (timestamp, frames) as well as a list of them, as comma's CANParser.update takes either
    if can_packets and not isinstance(can_packets[0], list | tuple):
      can_packets = [can_packets]
    # BluePilot: the steering frames the panda refused, for BluePilot lateral's restart and health check. Any other
    # refused message (a cancel press the panda refuses once cruise is off) is not one
    main = CanBus(self.CP).main
    rejected, returned = main + CAN_REJECTED_BUS_OFFSET, main + CAN_RETURNED_BUS_OFFSET
    # (address, data, source) by position: CanData, or a plain tuple as some hosts' tests pass
    CS = cast(CarState, self.CS)  # Ford's own car state (CarState above), which carries these fields
    CS.steering_tx_blocked += sum(f[2] == rejected and f[0] in STEERING_ADDRS for _, frames in can_packets for f in frames)
    # and every steering frame that came back, in order, with its bytes: on the bus (True) or refused (False), so BluePilot
    # lateral knows which of its frames the panda took (the controller takes them, core/carcontroller_ext.py)
    CS.steering_returns += [(bytes(f[1]), f[2] == returned) for _, frames in can_packets for f in frames
                                 if f[2] in (rejected, returned) and f[0] in STEERING_ADDRS]
    del CS.steering_returns[:-STEERING_RETURNS_KEPT]
    # BluePilot (bp-full): the car's own 0x443 and 0x227 with their bytes, for the trailer-light relay (trailer_light.py)
    CS.bp.trailer_light.observe(can_packets)
    return super().update(can_packets)

  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    # PCM doesn't allow acceleration near cruise_speed,
    # so limit limits of pid to prevent windup
    ACCEL_MAX_VALS = [CarControllerParams.ACCEL_MAX, 0.2]
    ACCEL_MAX_BP = [cruise_speed - 2., cruise_speed - .4]
    return CarControllerParams.ACCEL_MIN, np.interp(current_speed, ACCEL_MAX_BP, ACCEL_MAX_VALS)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "ford"

    ret.radarUnavailable = Bus.radar not in DBC[candidate]
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 1.0
    ret.steerAtStandstill = True

    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.5]

    if not ret.radarUnavailable and DBC[candidate][Bus.radar] == RADAR.DELPHI_MRR:
      # average of 33.3 Hz radar timestep / 4 scan modes = 60 ms
      # MRR_Header_Timestamps->CAN_DET_TIME_SINCE_MEAS reports 61.3 ms
      ret.radarDelay = 0.06

    CAN = CanBus(fingerprint=fingerprint)
    cfgs = [get_safety_config(structs.CarParams.SafetyModel.ford)]
    if CAN.main >= 4:
      cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
    ret.safetyConfigs = cfgs

    # ACC stays stock on TRON platforms
    ret.alphaLongitudinalAvailable = ret.radarUnavailable and not ret.flags & FordFlags.TRON
    if (alpha_long and ret.alphaLongitudinalAvailable) or not ret.radarUnavailable:
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.LONG_CONTROL.value
      ret.openpilotLongitudinalControl = True

    if ret.flags & FordFlags.CANFD:
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.CANFD.value

      # LateralMotionControl2, ACCDATA are 16 bytes on TRON platforms
      if ret.flags & FordFlags.TRON:
        ret.dashcamOnly = is_release
        if fingerprint[CAN.camera].get(0x3d6) == 16:
          ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.TRON.value
        # BluePilot: "not docs": the docs and the vehicle list (sunnypilot/car/platform_list.py) describe the car with its
        # 16-byte camera, and their empty fingerprint is no camera at all, so it alone doesn't make the platform dashcam
        # only. A car's own start is never docs. End BluePilot
        elif not docs:
          carlog.error('dashcamOnly: expected 16 byte messages from the camera')
          ret.dashcamOnly = True
      # Other platforms with these cameras are not supported
      elif len(fingerprint[CAN.camera]):
        if fingerprint[CAN.camera].get(0x3d6) != 8 or fingerprint[CAN.camera].get(0x186) != 8:
          carlog.error('dashcamOnly: SecOC is unsupported')
          ret.dashcamOnly = True
    else:
      # Lock out if the car does not have needed lateral and longitudinal control APIs.
      # Note that we also check CAN for adaptive cruise, but no known signal for LCA exists
      pscm_config = next((fw for fw in car_fw if fw.ecu == Ecu.eps and b'\x22\xDE\x01' in fw.request), None)
      if pscm_config:
        if len(pscm_config.fwVersion) != 24:
          carlog.error('dashcamOnly: Invalid EPS FW version')
          ret.dashcamOnly = True
        else:
          config_tja = pscm_config.fwVersion[7]  # Traffic Jam Assist
          config_lca = pscm_config.fwVersion[8]  # Lane Centering Assist
          if config_tja != 0xFF or config_lca != 0xFF:
            carlog.error('dashcamOnly: Car lacks required lateral control APIs')
            ret.dashcamOnly = True

    # Auto Transmission: 0x732 ECU or Gear_Shift_by_Wire_FD1
    found_ecus = [fw.ecu for fw in car_fw]
    if Ecu.shiftByWire in found_ecus or 0x5A in fingerprint[CAN.main] or docs:
      ret.transmissionType = TransmissionType.automatic
    else:
      ret.transmissionType = TransmissionType.manual
      ret.minEnableSpeed = 20.0 * CV.MPH_TO_MS

    # BSM: Side_Detect_L_Stat, Side_Detect_R_Stat
    # TODO: detect bsm in car_fw?
    if 0x3A6 in fingerprint[CAN.main] and 0x3A7 in fingerprint[CAN.main]:
      ret.flags |= FordFlags.HAS_BSM.value

    # LCA can steer down to zero
    ret.minSteerSpeed = 0.

    ret.autoResumeSng = ret.minEnableSpeed == -1.
    ret.centerToFront = ret.wheelbase * 0.44

    # BluePilot: the alpha toggle decides openpilot longitudinal vs stock ACC on every Ford but the 16-byte (TRON) platforms
    apply_ford_ext_params(ret, alpha_long, fingerprint)
    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    apply_ford_ext_params_sp(ret, stock_cp)  # BluePilot (bp-full): every Ford but the 16-byte (TRON) platforms ICBM-available
    record_radar_on_bus(ret, fingerprint)  # BluePilot: the CAN FD radar on bus 1, for its setting at setup_interfaces
    return ret
