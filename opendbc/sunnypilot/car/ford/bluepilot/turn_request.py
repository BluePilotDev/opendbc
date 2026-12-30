"""BluePilot (bp-full): the camera's turn request, so the truck holds the blinker through openpilot's lane change.

BlueCruise keeps the turn signal on for its whole lane change by setting a 2-bit turn request in Lane_Assist_Data1
(0x3CA): Motorola start bit 36 (bits 36..35, byte 4 bits 4..3), 0 none, 1 left, 2 right. The steering column module
latches the turn signal while it is set, reports it in Steering_Data_FD1's TurnLghtSwtch_D_Stat (carState's
left/rightBlinker), and drops it within one frame of the request clearing. Decoded from a 2025-26 F-150 (TRON) capture
with BlueCruise driving: 7 of 7 lane changes, the request set 0.1 s after the driver's tap and held until about 1-1.5 s
after the truck crossed the line.

openpilot replaces the camera's 0x3CA, so without this a one-touch tap gives 3 flashes and the blinker stops before the
lane change finishes. Here the request follows openpilot's lane-change blinker (CarControl.left/rightBlinker, set by
controlsd while the lane change state isn't off), only while openpilot steers. The panda checks only the LKA action
(LkaActvStats_D2_Req) in 0x3CA, so the request passes.

Bytes 8-15 of the camera's 0x3CA carry a counter and an authentication code; openpilot sends zeros there. The steering
module steers on openpilot's unsigned LateralMotionControl2, but whether the column module honors an unsigned turn
request is known only from the road. If it doesn't, the blinker behaves as it does without this.

Where it is sent (turn_request_supported): TRON, and the 8-byte Fords in TURN_REQUEST_CARS, the ones whose logs show
their camera setting it. The F-150 Lightning: 21 of 21 stock BlueCruise 1.4 lane changes (2024 Lightning, three drives
with openpilot passive) set the same bits, held 5-19 s; the column's turn signal status turned off 10-41 ms after the
request cleared in 19 of them, and 0.76 s and 1.59 s after in the other 2. 28 stalk uses without BlueCruise steering
never set them. On the 8-byte frame byte 4's bits 4..1 carry no other signal (bluepilot_lateral
can/LANE_ASSIST_DATA1.md), and bit 0, BluePilot's angle-mode flag, is kept (carcontroller.py). Setting:
BPLaneChangeBlinkerHold, from CarControlSP.params.
"""
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.values import CAR, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool

# setting: the default when the host doesn't publish it
TURN_REQUEST_PARAMS = {
  "BPLaneChangeBlinkerHold": False,
}

TURN_REQUEST_BYTE = 4
TURN_REQUEST_SHIFT = 3
TURN_REQUEST_MASK = 0x3 << TURN_REQUEST_SHIFT
TURN_NONE, TURN_LEFT, TURN_RIGHT = 0, 1, 2


# the 8-byte Fords whose logs show the camera's turn request (the docstring); TRON has it on every platform
TURN_REQUEST_CARS = (CAR.FORD_F_150_LIGHTNING_MK1,)


def turn_request_supported(CP) -> bool:
  """Whether the car takes the turn request: TRON, or a car in TURN_REQUEST_CARS. The host's settings use this too."""
  return bool(CP.flags & FordFlags.TRON) or CP.carFingerprint in TURN_REQUEST_CARS


def turn_request(CP, CC, CC_SP) -> int:
  """The turn request for this frame: openpilot's lane-change blinker while it steers, on a supported car with the setting on."""
  if not turn_request_supported(CP) or not CC.latActive:
    return TURN_NONE
  if CC.leftBlinker == CC.rightBlinker:
    return TURN_NONE
  if not published_bool(CC_SP, "BPLaneChangeBlinkerHold", TURN_REQUEST_PARAMS):
    return TURN_NONE
  return TURN_LEFT if CC.leftBlinker else TURN_RIGHT


def with_turn_request(msg: CanData, request: int) -> CanData:
  """Lane_Assist_Data1 as upstream builds it, with the turn request set."""
  if request == TURN_NONE:
    return msg
  dat = bytearray(msg[1])
  dat[TURN_REQUEST_BYTE] = (dat[TURN_REQUEST_BYTE] & ~TURN_REQUEST_MASK & 0xFF) | (request << TURN_REQUEST_SHIFT)
  return CanData(msg[0], bytes(dat), msg[2])
