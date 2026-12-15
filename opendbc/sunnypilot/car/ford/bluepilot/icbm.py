"""Ford Set+/Set- on both buses. Stock cruise follows the host's button pulses.
With openpilot longitudinal, step the PCM toward the displayed openpilot target.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford import fordcan
from opendbc.car.ford.values import CAR

State = structs.IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState
SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

BUTTON_BY_STATE = {State.increasing: SendButtonState.increase, State.decreasing: SendButtonState.decrease}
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
ICBM_STEP = 23  # 230 ms between presses so they move relative to the 100 ms wheel messages
DRIVER_HOLD_OFF = 40  # 400 ms after the driver's last press
VLE_SET_SPEED_CARS = (CAR.FORD_EXPLORER_MK6, CAR.FORD_ESCAPE_MK4, CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MAVERICK_MK1)
SET_SPEED_STEP_CARS = (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1, *VLE_SET_SPEED_CARS)
STEERING_DATA_FD1 = 0x083
SET_BUTTONS_BYTE, SET_BUTTONS_MASK = 3, 0x18  # CcAslButtnSetIncPress (bit 27) and CcAslButtnSetDecPress (bit 28)


def drop_held_set_buttons(can_sends: list[CanData]) -> list[CanData]:
  """Clear Set+/Set- in openpilot's own cancel/resume/TJA frames.

  Those frames copy whatever the driver is pressing. The driver's own frame is already on the bus, and the
  panda rejects a frame carrying Set+/Set- while controls aren't allowed, which would block a cancel sent
  while the driver holds one of them.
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


class IcbmExt:
  def __init__(self, CP):
    self.op_long = CP.openpilotLongitudinalControl
    self.can_step = CP.carFingerprint in SET_SPEED_STEP_CARS
    self.min_speed = (20, 33) if CP.carFingerprint in VLE_SET_SPEED_CARS else (15, 25)  # mph, km/h
    self.driver_frame = -DRIVER_HOLD_OFF - 1
    self.last_button_frame = -ICBM_STEP
    self.last_button = SendButtonState.none

  def _step_button(self, CC, CS):
    metric = CS.cruise_speed_metric
    unit = CV.KPH_TO_MS if metric else CV.MPH_TO_MS
    current = round(CS.out.cruiseState.speed / unit)
    if not current or not 0 < CC.hudControl.setSpeed < 250 * CV.KPH_TO_MS:
      return SendButtonState.none
    target = max(round(CC.hudControl.setSpeed / unit), self.min_speed[metric])
    if target == current:
      return SendButtonState.none
    return SendButtonState.increase if target > current else SendButtonState.decrease

  def update(self, CC, CC_SP, CS, packer, CAN, frame: int) -> list[CanData]:
    if self.op_long and not self.can_step:
      return []
    if any(CS.buttons_stock_values.get(signal) for signal in DRIVER_BUTTON_SIGNALS):
      self.driver_frame = frame
    # Recheck both frames of each press against the newest driver and cruise inputs.
    cruise = CC.cruiseControl
    if (not CC.enabled or not CS.out.cruiseState.enabled or cruise.cancel or cruise.resume or cruise.override or
        CS.out.gasPressed or CS.out.brakePressed or frame - self.driver_frame <= DRIVER_HOLD_OFF):
      return []

    elapsed = frame - self.last_button_frame
    second_frame = elapsed == 1
    if not second_frame and (elapsed < ICBM_STEP or (self.op_long and frame % ICBM_STEP)):
      return []
    if self.op_long:
      button = self._step_button(CC, CS)
    else:
      icbm = CC_SP.intelligentCruiseButtonManagement
      button = icbm.sendButton
      # The host pulses once per step. Its state still tells us whether to finish the press.
      if second_frame and button == SendButtonState.none:
        button = BUTTON_BY_STATE.get(icbm.state, SendButtonState.none)
    if button == SendButtonState.none or (second_frame and button != self.last_button):
      return []

    if not second_frame:
      self.last_button_frame = frame
      self.last_button = button
    stock = {**CS.buttons_stock_values, BUTTON_SIGNALS[button]: 1}
    return [fordcan.create_button_msg(packer, CAN.camera, stock),
            fordcan.create_button_msg(packer, CAN.main, stock)]
