"""BluePilot (bp-full): Hardened Ford ICBM and openpilot-longitudinal PCM set-speed stepping.

Both IcbmExt (stock ACC) and SetSpeedStepExt (openpilot longitudinal) share the same button wire protocol and safety
gate:
- press_allowed(CC, CS) verifies on the exact frame being sent that openpilot and the PCM are engaged with no cancel,
  resume, override, fresh gas/brake pedal press, or held driver cruise/limiter/gap button;
- drop_held_set_buttons(can_sends) clears Set+/Set- from openpilot's own cancel/resume/TJA frames so a cancel sent
  while the driver holds Set± is never rejected by panda safety;
- 2 consecutive frames 10 ms apart per press (avoids single-frame collision loss against 100 ms wheel frames),
- 230 ms (23-frame) coprime step period (avoids beating against 100 ms Steering_Data_FD1),
- full suppression during any of the 22 Steering_Data_FD1 cruise/limiter/gap buttons plus a 0.4 s (40-frame) cooldown.

Called from CarController.update() in opendbc/car/ford/carcontroller.py.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford import fordcan
from opendbc.car.ford.values import CAR

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

BUTTON_SIGNALS = {
  SendButtonState.increase: "CcAslButtnSetIncPress",
  SendButtonState.decrease: "CcAslButtnSetDecPress",
}
ICBM_STEP = 23  # frames (0.23 s coprime period against 100 ms Steering_Data_FD1)
BUTTON_BURST_FRAMES = 2  # consecutive 10 ms frames per press
STEERING_DATA_FD1 = 0x083
SET_BUTTONS_BYTE, SET_BUTTONS_MASK = 3, 0x18  # CcAslButtnSetIncPress (bit 27) and CcAslButtnSetDecPress (bit 28)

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
DRIVER_BUTTONS = DRIVER_BUTTON_SIGNALS
DRIVER_HOLD_OFF = 40  # frames (0.4 s cooldown after the driver's last cruise button press)

# Platforms where openpilot keeps its own cruise speed and SetSpeedStepExt steps the PCM's set speed to match
VLE_SET_SPEED_CARS = (CAR.FORD_EXPLORER_MK6, CAR.FORD_ESCAPE_MK4, CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MAVERICK_MK1)
SET_SPEED_STEP_CARS = (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1, *VLE_SET_SPEED_CARS)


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


def press_allowed(CC, CS) -> bool:
  """The host's own rule for an ICBM press (sunnypilot's update_readiness), checked again on the frame being sent.

  The request reaches the car controller a frame or more late, and CC is a cycle older than CS, so on its own the
  request can be stale: across a disengage, with a pedal just pressed, or with a cruise button under the driver's
  finger. The panda also rejects Set+/Set- while controls aren't allowed (ford.h)."""
  cruise = CC.cruiseControl
  if not (CC.enabled and CS.out.cruiseState.enabled) or cruise.cancel or cruise.resume or cruise.override:
    return False
  if CS.out.gasPressed or CS.out.brakePressed:
    return False
  return not any(CS.buttons_stock_values.get(signal) for signal in DRIVER_BUTTON_SIGNALS)


class _CruiseButtonBurster:
  """Shared 2-frame (10 ms) button-burst sender with 22-button driver guard and 0.4 s cooldown."""

  def __init__(self, hold_off: int = DRIVER_HOLD_OFF, burst_frames: int = BUTTON_BURST_FRAMES):
    self.hold_off = hold_off
    self.burst_frames = burst_frames
    self.driver_frame = -hold_off - 1
    self.burst_remaining = 0
    self.burst_signal: str | None = None
    self.burst_frame = -1

  def cancel_burst(self) -> None:
    self.burst_remaining = 0
    self.burst_signal = None

  def driver_blocked(self, stock_values: dict, frame: int) -> bool:
    if any(stock_values.get(sig, 0) for sig in DRIVER_BUTTON_SIGNALS):
      self.driver_frame = frame
      self.cancel_burst()
      return True
    if frame - self.driver_frame <= self.hold_off:
      self.cancel_burst()
      return True
    return False

  @staticmethod
  def _emit(signal: str, stock_values: dict, packer, CAN) -> list[CanData]:
    stock = {**stock_values, signal: 1}
    return [fordcan.create_button_msg(packer, CAN.camera, stock),
            fordcan.create_button_msg(packer, CAN.main, stock)]

  def continue_burst(self, stock_values: dict, packer, CAN, frame: int) -> list[CanData]:
    if self.burst_remaining <= 0 or self.burst_signal is None:
      return []
    if frame != self.burst_frame + 1:
      self.cancel_burst()
      return []
    signal = self.burst_signal
    self.burst_remaining -= 1
    self.burst_frame = frame
    if self.burst_remaining == 0:
      self.burst_signal = None
    return self._emit(signal, stock_values, packer, CAN)

  def start_burst(self, signal: str, stock_values: dict, packer, CAN, frame: int) -> list[CanData]:
    self.burst_remaining = self.burst_frames - 1
    self.burst_signal = signal if self.burst_remaining > 0 else None
    self.burst_frame = frame
    return self._emit(signal, stock_values, packer, CAN)


class IcbmExt:
  """Stock ACC only: hardened 2-frame / 230 ms / press_allowed + 22-button-guarded Set+ and Set- presses."""
  DRIVER_BUTTONS = DRIVER_BUTTON_SIGNALS
  DRIVER_HOLD_OFF = DRIVER_HOLD_OFF
  STEP = ICBM_STEP

  def __init__(self):
    self.last_button_frame = -self.STEP
    self._burster = _CruiseButtonBurster(self.DRIVER_HOLD_OFF, BUTTON_BURST_FRAMES)

  def update(self, CC, CC_SP, CS, packer, CAN, frame: int) -> list[CanData]:
    if self._burster.driver_blocked(CS.buttons_stock_values, frame):
      return []
    if not press_allowed(CC, CS):
      self._burster.cancel_burst()
      return []
    if msgs := self._burster.continue_burst(CS.buttons_stock_values, packer, CAN, frame):
      return msgs

    button = CC_SP.intelligentCruiseButtonManagement.sendButton
    if button == SendButtonState.none or frame - self.last_button_frame < self.STEP:
      return []

    self.last_button_frame = frame
    return self._burster.start_burst(BUTTON_SIGNALS[button], CS.buttons_stock_values, packer, CAN, frame)


class SetSpeedStepExt:
  """Openpilot longitudinal on supported Ford platforms: steps the PCM's set speed (Veh_V_DsplyCcSet)
  to match openpilot's cruise speed using 2-frame (10 ms) bursts every 0.23 s so the PCM's near-set
  acceleration taper and above-set coasting track openpilot's set speed."""
  STEP = ICBM_STEP
  MIN_SET_SPEED = {False: 15, True: 25}      # F-150 / Lightning: 15 mph / 25 km/h
  VLE_MIN_SET_SPEED = {False: 20, True: 33}  # Continental VLE: 20 mph / 33 km/h
  VLE_CARS = VLE_SET_SPEED_CARS
  ENABLED_CARS = SET_SPEED_STEP_CARS
  DRIVER_BUTTONS = DRIVER_BUTTON_SIGNALS
  DRIVER_HOLD_OFF = DRIVER_HOLD_OFF

  def __init__(self, CP):
    self.enabled = bool(CP.openpilotLongitudinalControl) and CP.carFingerprint in self.ENABLED_CARS
    self.min_set_speed = self.VLE_MIN_SET_SPEED if CP.carFingerprint in self.VLE_CARS else self.MIN_SET_SPEED
    self._burster = _CruiseButtonBurster(self.DRIVER_HOLD_OFF, BUTTON_BURST_FRAMES)

  def update(self, CC, CS, packer, CAN, frame: int) -> list[CanData]:
    if not self.enabled:
      return []
    if self._burster.driver_blocked(CS.buttons_stock_values, frame):
      return []
    if not press_allowed(CC, CS):
      self._burster.cancel_burst()
      return []
    unit = CV.KPH_TO_MS if CS.cruise_speed_metric else CV.MPH_TO_MS
    if not 0 < CC.hudControl.setSpeed < 250 * CV.KPH_TO_MS:
      self._burster.cancel_burst()
      return []
    target = max(round(CC.hudControl.setSpeed / unit), self.min_set_speed[CS.cruise_speed_metric])
    current = round(CS.out.cruiseState.speed / unit)
    if current == 0 or target == current:
      self._burster.cancel_burst()
      return []

    signal = "CcAslButtnSetIncPress" if target > current else "CcAslButtnSetDecPress"
    # The target or displayed speed can change between the two frames of a press.
    if self._burster.burst_signal is not None and self._burster.burst_signal != signal:
      self._burster.cancel_burst()
    if msgs := self._burster.continue_burst(CS.buttons_stock_values, packer, CAN, frame):
      return msgs
    if frame % self.STEP != 0:
      return []
    return self._burster.start_burst(signal, CS.buttons_stock_values, packer, CAN, frame)
