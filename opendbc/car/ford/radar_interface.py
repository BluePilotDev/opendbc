from math import cos, sin
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import DBC, RADAR
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.sunnypilot.car.ford.bluepilot.radar_mrr import DelphiMrrTracker, create_delphi_mrr_radar_can_parser  # BluePilot
from opendbc.sunnypilot.car.ford.bluepilot.radar_ext import STEER_ASSIST_DATA_ADDR, SteerAssistRadar, create_steer_assist_data_parser
from opendbc.sunnypilot.car.ford.bluepilot.radar_canfd import CanFdRadar, uses_canfd_radar  # BluePilot

DELPHI_ESR_RADAR_MSGS = list(range(0x500, 0x540))

DELPHI_MRR_RADAR_START_ADDR = 0x120
DELPHI_MRR_RADAR_HEADER_ADDR = 0x174  # MRR_Header_SensorCoverage
DELPHI_MRR_RADAR_MSG_COUNT = 64

DELPHI_MRR_RADAR_RANGE_COVERAGE = {0: 42, 1: 164, 2: 45, 3: 175}  # scan index to detection range (m)
DELPHI_MRR_MIN_LONG_RANGE_DIST = 30  # meters
DELPHI_MRR_RADAR_UNAVAILABLE_HOLD_FRAMES = 33  # BluePilot: ~1 s of radar frames, see _update_delphi_mrr


def _create_delphi_esr_radar_can_parser(CP) -> CANParser:
  msg_n = len(DELPHI_ESR_RADAR_MSGS)
  messages = list(zip(DELPHI_ESR_RADAR_MSGS, [20] * msg_n, strict=True))

  return CANParser(RADAR.DELPHI_ESR, messages, CanBus(CP).radar)


def _create_delphi_mrr_radar_can_parser(CP) -> CANParser:
  return create_delphi_mrr_radar_can_parser(CP, DELPHI_MRR_RADAR_MSG_COUNT)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)

    self.radar = DBC[CP.carFingerprint].get(Bus.radar)
    # BluePilot: the CAN FD front radar in place of 0x3D7, when its setting was on at car start (radar_canfd.py)
    if uses_canfd_radar(CP, CP_SP):
      self.radar = RADAR.DELPHI_MRR_CANFD
    # End BluePilot
    self.scan_index_invalid_cnt = 0
    self.radar_unavailable_cnt = 0
    self.prev_headerScanIndex = 0
    self.radar_unavailable_hold_frames = 0  # BluePilot
    if CP.radarUnavailable:
      self.rcp = None
    elif self.radar == RADAR.DELPHI_ESR:
      self.rcp = _create_delphi_esr_radar_can_parser(CP)
      self.trigger_msg = DELPHI_ESR_RADAR_MSGS[-1]
      self.valid_cnt = {key: 0 for key in DELPHI_ESR_RADAR_MSGS}
    elif self.radar == RADAR.DELPHI_MRR:
      self.rcp = _create_delphi_mrr_radar_can_parser(CP)
      self.trigger_msg = DELPHI_MRR_RADAR_HEADER_ADDR
      # BluePilot: 16.67 Hz (0,1)+(2,3) scan-pair accumulation and track stability
      self.mrr_tracker = DelphiMrrTracker()
      # End BluePilot
    elif self.radar == RADAR.STEER_ASSIST_DATA:  # BluePilot
      self.rcp = create_steer_assist_data_parser(CP)
      self.trigger_msg = STEER_ASSIST_DATA_ADDR
      self.steer_assist = SteerAssistRadar()
    elif self.radar == RADAR.DELPHI_MRR_CANFD:  # BluePilot
      self.canfd = CanFdRadar(CP)
      self.rcp = self.canfd.rcp
    else:
      raise ValueError(f"Unsupported radar: {self.radar}")

  def update(self, can_strings):
    if self.rcp is not None and self.radar == RADAR.DELPHI_MRR_CANFD:  # BluePilot: it reads its slot frames itself, every scan
      return self.canfd.update(can_strings)
    return super().update(can_strings)

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.radar == RADAR.DELPHI_ESR:
      self._update_delphi_esr(rcp, updated_messages)
    elif self.radar == RADAR.DELPHI_MRR:
      if not self._update_delphi_mrr(rcp, ret):
        return None
    elif self.radar == RADAR.STEER_ASSIST_DATA:  # BluePilot
      self.steer_assist.update(rcp.vl["Steer_Assist_Data"], self.pts)

    ret.points = list(self.pts.values())
    return ret

  def _update_delphi_esr(self, rcp: CANParser, updated_messages: set[int]):
    for ii in sorted(updated_messages):
      cpt = rcp.vl[ii]

      if cpt['X_Rel'] > 0.00001:
        self.valid_cnt[ii] = 0    # reset counter

      if cpt['X_Rel'] > 0.00001:
        self.valid_cnt[ii] += 1
      else:
        self.valid_cnt[ii] = max(self.valid_cnt[ii] - 1, 0)
      #print ii, self.valid_cnt[ii], cpt['VALID'], cpt['X_Rel'], cpt['Angle']

      # radar point only valid if there have been enough valid measurements
      if self.valid_cnt[ii] > 0:
        if ii not in self.pts:
          self.pts[ii] = structs.RadarData.RadarPoint()
          self.pts[ii].trackId = self.track_id
          self.track_id += 1
        self.pts[ii].dRel = cpt['X_Rel']  # from front of car
        self.pts[ii].yRel = cpt['X_Rel'] * cpt['Angle'] * CV.DEG_TO_RAD  # in car frame's y axis, left is positive
        self.pts[ii].vRel = cpt['V_Rel']
      else:
        if ii in self.pts:
          del self.pts[ii]

  def _update_delphi_mrr(self, rcp: CANParser, ret: structs.RadarData):
    header_scan_full = int(rcp.vl["MRR_Header_InformationDetections"]['CAN_SCAN_INDEX'])
    headerScanIndex = header_scan_full & 0b11

    # In reverse, the radar continually sends the last messages. Mark this as invalid
    if (self.prev_headerScanIndex + 1) % 4 != headerScanIndex:
      self.radar_unavailable_cnt += 1
    else:
      self.radar_unavailable_cnt = 0
    self.prev_headerScanIndex = headerScanIndex

    if self.radar_unavailable_cnt >= 5:
      self.pts.clear()
      self.mrr_tracker.reset()
      ret.errors.radarUnavailableTemporary = True
      self.radar_unavailable_hold_frames = DELPHI_MRR_RADAR_UNAVAILABLE_HOLD_FRAMES  # BluePilot: re-armed while frozen
      return True

    # BluePilot: the scan index un-freezes before the radar has valid detections again (0.6-0.9 s on
    # Reverse -> Drive, Explorer MK6). Keep the radar unavailable a little longer so commIssue doesn't
    # fire in that gap. BluePilotDev/bluepilot#188
    if self.radar_unavailable_hold_frames > 0:
      self.radar_unavailable_hold_frames -= 1
      self.pts.clear()
      self.mrr_tracker.reset()
      ret.errors.radarUnavailableTemporary = True
      return True

    if DELPHI_MRR_RADAR_RANGE_COVERAGE[headerScanIndex] != int(rcp.vl["MRR_Header_SensorCoverage"]["CAN_RANGE_COVERAGE"]):
      self.scan_index_invalid_cnt += 1
    else:
      self.scan_index_invalid_cnt = 0

    # Rarely MRR_Header_InformationDetections can fail to send a message. The scan index is skipped in this case
    if self.scan_index_invalid_cnt >= 5:
      ret.errors.wrongConfig = True

    # BluePilot: collect all 4 scan modes into (0, 1) and (2, 3) pairs for 16.67 Hz tracking
    detections: list[tuple[float, float, float]] = []
    # End BluePilot
    for ii in range(1, DELPHI_MRR_RADAR_MSG_COUNT + 1):
      msg = rcp.vl[f"MRR_Detection_{ii:03d}"]

      # SCAN_INDEX rotates through 0..3 on each message for different measurement modes
      # Indexes 0 and 2 have a max range of ~40m, 1 and 3 are ~170m (MRR_Header_SensorCoverage->CAN_RANGE_COVERAGE)
      # Indexes 0 and 1 have a Doppler coverage of +-71 m/s, 2 and 3 have +-60 m/s
      scanIndex = msg[f"CAN_SCAN_INDEX_2LSB_{ii:02d}"]

      # Throw out old measurements. Very unlikely to happen, but is proper behavior
      if scanIndex != headerScanIndex:
        continue

      valid = bool(msg[f"CAN_DET_VALID_LEVEL_{ii:02d}"])

      # Long range measurement mode is more sensitive and can detect the road surface
      dist = msg[f"CAN_DET_RANGE_{ii:02d}"]  # m [0|255.984]
      if scanIndex in (1, 3) and dist < DELPHI_MRR_MIN_LONG_RANGE_DIST:
        valid = False

      if valid:
        azimuth = msg[f"CAN_DET_AZIMUTH_{ii:02d}"]              # rad [-3.1416|3.13964]
        distRate = msg[f"CAN_DET_RANGE_RATE_{ii:02d}"]          # m/s [-128|127.984]
        dRel = cos(azimuth) * dist                              # m from front of car
        yRel = -sin(azimuth) * dist                             # in car frame's y axis, left is positive

        # BluePilot: pass physical (dRel, yRel, vRel) directly to DelphiMrrTracker
        detections.append((dRel, yRel, distRate))
        # End BluePilot

    # BluePilot: buffer short-range scans (0, 2) and publish confirmed tracks on long-range scans (1, 3)
    return self.mrr_tracker.update(header_scan_full, detections, self.pts, v_ego=getattr(rcp, "v_ego", None))
    # End BluePilot
