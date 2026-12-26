"""
BluePilot (full BluePilot only): Steer_Assist_Data as a one-track radar for CAN FD Fords, from
BluePilot 7. CAN FD Fords have no radar on the bus; the camera's collision-mitigation object
(Steer_Assist_Data, 0x3D7, camera bus) gives one lead track instead of a vision-only lead.

Called from opendbc/car/ford/radar_interface.py when the platform's radar is
RADAR.STEER_ASSIST_DATA (opendbc/car/ford/values.py).
"""
import collections

from opendbc.can import CANParser
from opendbc.car import structs
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import RADAR

STEER_ASSIST_DATA_ADDR = 0x3d7
STEER_ASSIST_DATA_DT = 0.05  # s, 20 Hz period of Steer_Assist_Data (0x3D7)
V_REL_HISTORY_LEN = 6  # samples (0.30 s at 20 Hz) for distance-differentiated relative speed


def create_steer_assist_data_parser(CP) -> CANParser:
  return CANParser(RADAR.STEER_ASSIST_DATA, [("Steer_Assist_Data", 20)], CanBus(CP).camera)


class SteerAssistRadar:
  def __init__(self):
    self.track_id = 0
    self.last_camera_speed = 0.0
    self.v_rel_history: collections.deque[float] = collections.deque(maxlen=V_REL_HISTORY_LEN)

  def update(self, msg, pts: dict[int, structs.RadarData.RadarPoint]) -> None:
    d_rel = msg['CmbbObjDistLong_L_Actl']
    if msg['CmbbObjConfdnc_D_Stat'] <= 0:
      pts.pop(0, None)
      return

    # A distance tick at 20 Hz can move the estimate by 2 m/s. Use only camera readings to identify a new object.
    v_rel = round(msg['CmbbObjRelLong_V_Actl'], 1)
    d_step = round(d_rel - pts[0].dRel, 1) if 0 in pts else 0.0
    new_track = 0 not in pts or abs(round(v_rel - self.last_camera_speed, 1)) > 2 or abs(d_step) > 5
    self.last_camera_speed = v_rel
    if new_track:
      pts[0] = structs.RadarData.RadarPoint(trackId=self.track_id)
      self.track_id += 1

    if new_track or v_rel != 0.0:
      self.v_rel_history.clear()
    else:
      self.v_rel_history.append(d_step)
      v_rel = sum(self.v_rel_history) / (len(self.v_rel_history) * STEER_ASSIST_DATA_DT)

    pts[0].dRel = d_rel  # from front of car
    pts[0].yRel = msg['CmbbObjDistLat_L_Actl']  # in car frame's y axis, left is positive
    pts[0].vRel = v_rel
