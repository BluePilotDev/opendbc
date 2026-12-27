"""
BluePilot (full BluePilot only): the steering wheel shakes for openpilot's alerts, the way Ford's lane-departure warning
shakes it.

openpilot sends its own Lane_Assist_Data1 (0x3CA) in place of the camera's, with no lane-departure warning in it. This
fills in the warning's two fields, LdwActvStats_D_Req and LdwActvIntns_D_Req (byte 0, bits 4-0):

  lane departure   openpilot's own detection while it isn't steering        medium, on that side
  take control     a steerRequired alert                                    medium
  critical         a steerRequired alert with a warning sound               high

The vibration comes in bursts with a rest in between, so a long alert doesn't buzz without a break.

- LkaActvStats_D2_Req (byte 0, bits 7-5), the lane keeping aid's action, is kept as it is: zero, all the panda lets
  through. So are bytes 1-7, which carry BluePilot lateral's angle-mode bits.
- Between bursts the frame says "idle, intensity high". On a 2023 Expedition a burst sent from upstream's "idle,
  intensity none" did nothing: the steering module reported the warning as suppressed (Lane_Assist_Data3_FD1
  LaActAvail_D_Actl 0 or 2) throughout. With an intensity in the idle frames it reports it as available and shakes.
- Only on frames openpilot sends anyway. Where the panda passes the camera's frame while openpilot isn't steering
  (lka_ext.py), nothing shakes here then: openpilot's frame would replace Ford's own lane keeping and lane warning,
  which the driver needs most while an alert is up. A burst that is running when openpilot stops steering ends there.

Not on TRON platforms: whether the module takes the request from openpilot's frame there is not known.
Settings, from CarControlSP.params: send_wheel_vibration_alerts, and IsLdwEnabled (openpilot's lane departure
warnings) for the lane departure; each off when it isn't published.
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.values import FordFlags
from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool

VisualAlert = structs.CarControl.HUDControl.VisualAlert
AudibleAlert = structs.CarControl.HUDControl.AudibleAlert

# settings: the defaults when the host doesn't publish it
WHEEL_ALERT_PARAMS = {
  "send_wheel_vibration_alerts": False,
  "IsLdwEnabled": False,
}

LANE_ASSIST_DATA1 = 0x3CA
LKA_ACTION_MASK = 0xE0  # LkaActvStats_D2_Req, left untouched
# LdwActvStats_D_Req
LDW_IDLE, LDW_WARNING_LEFT, LDW_WARNING_RIGHT = 0, 2, 4
# LdwActvIntns_D_Req
INTENSITY_NONE, INTENSITY_MEDIUM, INTENSITY_HIGH = 0, 2, 3

NONE, DEPARTURE, TAKE_CONTROL, CRITICAL = 0, 1, 2, 3
BURST_S = {DEPARTURE: 1.0, TAKE_CONTROL: 1.0, CRITICAL: 2.0}
REST_S = {DEPARTURE: 2.0, TAKE_CONTROL: 3.0, CRITICAL: 1.0}
NEXT_ALERT_REST_S = 0.5  # the rest is for an alert that stays up: once it ends, the next one waits only this
INTENSITY = {DEPARTURE: INTENSITY_MEDIUM, TAKE_CONTROL: INTENSITY_MEDIUM, CRITICAL: INTENSITY_HIGH}
BASELINE_INTENSITY = INTENSITY_HIGH  # sent with LDW_IDLE between bursts while the setting is on


def wanted(hud_control) -> tuple[int, int]:
  """(level, LdwActvStats_D_Req) for this frame's alerts."""
  if hud_control.visualAlert == VisualAlert.steerRequired:
    critical = hud_control.audibleAlert in (AudibleAlert.warningSoft, AudibleAlert.warningImmediate)
    return (CRITICAL if critical else TAKE_CONTROL), LDW_WARNING_LEFT
  if hud_control.leftLaneDepart:
    return DEPARTURE, LDW_WARNING_LEFT
  if hud_control.rightLaneDepart:
    return DEPARTURE, LDW_WARNING_RIGHT
  return NONE, LDW_IDLE


def set_ldw_request(msg: CanData, status: int, intensity: int) -> CanData:
  address, dat, bus = msg
  dat = bytearray(dat)
  dat[0] = (dat[0] & LKA_ACTION_MASK) | ((status & 0x7) << 2) | (intensity & 0x3)
  return CanData(address, bytes(dat), bus)


class WheelAlertExt:
  def __init__(self, CP):
    self.available = not CP.flags & FordFlags.TRON
    self.reset()

  def reset(self):
    self.level = NONE
    self.status = LDW_IDLE
    self.burst_frames = 0
    self.rest_frames = 0

  @property
  def vibrating(self) -> bool:
    return self.burst_frames > 0

  def update(self, CC, CC_SP, can_sends: list[CanData], holds_frame: bool) -> list[CanData]:
    """Call every frame, after the Lane_Assist_Data1 frame (if any this frame) is in can_sends. holds_frame: openpilot's
    frame is the one the module has now (lka_ext.py), also between two of them."""
    if not self.available or not holds_frame or not published_bool(CC_SP, "send_wheel_vibration_alerts", WHEEL_ALERT_PARAMS):
      self.reset()
      return can_sends

    level, status = wanted(CC.hudControl)
    no_departure = CC.latActive or not published_bool(CC_SP, "IsLdwEnabled", WHEEL_ALERT_PARAMS)
    if level == DEPARTURE and no_departure:
      level, status = NONE, LDW_IDLE
    if self.level == DEPARTURE and no_departure:  # openpilot took the steering, or the warning was switched off: it is over
      self.reset()

    if level == NONE:
      self.rest_frames = min(self.rest_frames, round(NEXT_ALERT_REST_S / DT_CTRL))

    idle = self.burst_frames == 0 and self.rest_frames == 0
    if level != NONE and (idle or level > self.level):
      # a new burst; a more serious alert doesn't wait for the current burst or rest to finish
      self.level, self.status = level, status
      self.burst_frames = round(BURST_S[level] / DT_CTRL)
      self.rest_frames = round(REST_S[level] / DT_CTRL)
    elif self.burst_frames > 0:
      self.burst_frames -= 1
    elif self.rest_frames > 0:
      self.rest_frames -= 1
      if self.rest_frames == 0:
        self.level = NONE

    status, intensity = (self.status, INTENSITY[self.level]) if self.vibrating else (LDW_IDLE, BASELINE_INTENSITY)
    return [set_ldw_request(m, status, intensity) if m[0] == LANE_ASSIST_DATA1 else m for m in can_sends]
