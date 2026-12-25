"""BluePilot (bp-full): Ford ICBM (Intelligent Cruise Button Management), from BluePilot 7.

While openpilot asks for a set-speed change (CC_SP.intelligentCruiseButtonManagement.sendButton),
press Set+ or Set- on Steering_Data_FD1 on the camera and main buses, the way cancel/resume are sent.
A press goes out only while press_allowed holds on the frame being sent. The panda passes these presses only
while controls are allowed (ford.h), so openpilot's own button frames must not carry one: see drop_held_set_buttons.

Called from CarController.update() in opendbc/car/ford/carcontroller.py.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford import fordcan

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

# the Steering_Data_FD1 signal each request presses
BUTTON_SIGNALS = {
  SendButtonState.increase: "CcAslButtnSetIncPress",
  SendButtonState.decrease: "CcAslButtnSetDecPress",
}
# Every cruise, speed limiter and gap button on Steering_Data_FD1. Wheels differ in which they use (a combined
# Cancel/Resume or two buttons, On/Off with or without Cancel), so all of them count as the driver's.
DRIVER_BUTTON_SIGNALS = (
  "AccButtnGapDecPress", "AccButtnGapIncPress", "AccButtnGapTogglePress",
  "AslButtnOnOffCnclPress", "AslButtnOnOffPress",
  "CcAslButtnCnclPress", "CcAslButtnCnclResPress", "CcAslButtnIndxDecPress", "CcAslButtnIndxIncPress",
  "CcAslButtnOffCnclPress", "CcAslButtnOnOffCncl", "CcAslButtnOnPress", "CcAslButtnResDecPress", "CcAslButtnResIncPress",
  "CcAslButtnSetDecPress", "CcAslButtnSetIncPress", "CcAslButtnSetPress", "CcAsllButtnResPress",
  "CcButtnOffPress", "CcButtnOnOffCnclPress", "CcButtnOnOffPress", "CcButtnOnPress",
)
ICBM_STEP = 6  # frames between presses (about 17 Hz): BP7's (frame - last press) * DT_CTRL > 0.05
STEERING_DATA_FD1 = 0x083
SET_BUTTONS_BYTE, SET_BUTTONS_MASK = 3, 0x18  # CcAslButtnSetIncPress (bit 27) and CcAslButtnSetDecPress (bit 28)


def drop_held_set_buttons(can_sends: list[CanData]) -> list[CanData]:
  """Clear Set+/Set- in openpilot's own cancel/resume/TJA frames.

  Those frames copy whatever the driver is pressing. The driver's own frame is already on the bus, and the
  panda rejects a frame carrying Set+/Set- while controls aren't allowed, which would block a cancel sent
  while the driver holds one of them. The Off press that ends MADS on a TRON Ford clears them where it builds
  its frame (mads_main_off.py).
  """
  out = []
  for msg in can_sends:
    address, dat, bus = msg
    if address == STEERING_DATA_FD1 and len(dat) > SET_BUTTONS_BYTE and dat[SET_BUTTONS_BYTE] & SET_BUTTONS_MASK:
      dat = bytearray(dat)
      dat[SET_BUTTONS_BYTE] &= ~SET_BUTTONS_MASK & 0xFF
      msg = CanData(address, bytes(dat), bus)
    out.append(msg)
  return out


def press_allowed(CC, CS) -> bool:
  """Whether an ICBM press may go out on the frame being sent. Stricter than the host's rule where the request is made.

  sunnypilot's update_readiness asks for openpilot engaged, no cancel, resume or override, and no cruise button under
  the driver's finger. This adds the car's own cruise being engaged and neither pedal pressed, and counts every cruise,
  speed limiter and gap button the car reports (DRIVER_BUTTON_SIGNALS).

  The request reaches the car controller a frame or more late, and CC is a cycle older than CS, so on its own the
  request can be stale: across a disengage, with a pedal just pressed, or with a cruise button just pressed. For that
  one cycle around a disengage CC itself can still read engaged, and a press can go out that the panda then drops: it
  rejects Set+/Set- while controls aren't allowed (ford.h)."""
  cruise = CC.cruiseControl
  if not (CC.enabled and CS.out.cruiseState.enabled) or cruise.cancel or cruise.resume or cruise.override:
    return False
  if CS.out.gasPressed or CS.out.brakePressed:
    return False
  return not any(CS.buttons_stock_values.get(signal) for signal in DRIVER_BUTTON_SIGNALS)


class IcbmExt:
  def __init__(self):
    self.last_button_frame = 0

  def update(self, CC, CC_SP, CS, packer, CAN, frame: int) -> list[CanData]:
    button = CC_SP.intelligentCruiseButtonManagement.sendButton
    if button == SendButtonState.none or frame - self.last_button_frame < ICBM_STEP or not press_allowed(CC, CS):
      return []

    # upstream's builder passes the stock values through: hand it the stock values with the button pressed
    stock = {**CS.buttons_stock_values, BUTTON_SIGNALS[button]: 1}
    self.last_button_frame = frame
    return [fordcan.create_button_msg(packer, CAN.camera, stock),
            fordcan.create_button_msg(packer, CAN.main, stock)]
