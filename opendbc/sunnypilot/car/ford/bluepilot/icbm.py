"""BluePilot (bp-full): Hardened Ford ICBM and openpilot-longitudinal PCM set-speed stepping.

Both IcbmExt (stock ACC) and SetSpeedStepExt (openpilot longitudinal) share the same button wire protocol:
- 2 consecutive frames 10 ms apart per press (avoids single-frame collision loss against 100 ms wheel frames),
- 230 ms (23-frame) coprime step period (avoids beating against 100 ms Steering_Data_FD1),
- full suppression during any of the 15 PCM-read driver cruise buttons plus a 0.4 s (40-frame) cooldown.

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

# Every cruise press signal of Steering_Data_FD1 read by the PCM: while any is held, a synthetic frame
# between wheel frames looks like a release and re-press of the driver's button.
DRIVER_BUTTONS = (
  "AslButtnOnOffCnclPress", "AslButtnOnOffPress", "CcAslButtnCnclPress", "CcAslButtnCnclResPress",
  "CcAslButtnIndxDecPress", "CcAslButtnIndxIncPress", "CcAslButtnOnPress", "CcAslButtnResIncPress",
  "CcAslButtnSetDecPress", "CcAslButtnSetIncPress", "CcAsllButtnResPress", "CcButtnOffPress",
  "CcButtnOnOffCnclPress", "CcButtnOnOffPress", "CcButtnOnPress",
)
DRIVER_HOLD_OFF = 40  # frames (0.4 s cooldown after the driver's last cruise button press)

# Platforms where openpilot keeps its own cruise speed and SetSpeedStepExt steps the PCM's set speed to match
VLE_SET_SPEED_CARS = (CAR.FORD_EXPLORER_MK6, CAR.FORD_ESCAPE_MK4, CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MAVERICK_MK1)
SET_SPEED_STEP_CARS = (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1, *VLE_SET_SPEED_CARS)


class _CruiseButtonBurster:
  """Shared 2-frame (10 ms) button-burst sender with 15-button driver guard and 0.4 s cooldown."""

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
    if any(stock_values.get(sig, 0) for sig in DRIVER_BUTTONS):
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
  """Stock ACC only: hardened 2-frame / 230 ms / 15-button-guarded Set+ and Set- presses."""
  DRIVER_BUTTONS = DRIVER_BUTTONS
  DRIVER_HOLD_OFF = DRIVER_HOLD_OFF
  STEP = ICBM_STEP

  def __init__(self):
    self.last_button_frame = -self.STEP
    self._burster = _CruiseButtonBurster(self.DRIVER_HOLD_OFF, BUTTON_BURST_FRAMES)

  def update(self, CC_SP, CS, packer, CAN, frame: int) -> list[CanData]:
    if self._burster.driver_blocked(CS.buttons_stock_values, frame):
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
  DRIVER_BUTTONS = DRIVER_BUTTONS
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
    if not (CC.enabled and CS.out.cruiseState.enabled) or CC.cruiseControl.cancel or CC.cruiseControl.resume:
      self._burster.cancel_burst()
      return []
    if msgs := self._burster.continue_burst(CS.buttons_stock_values, packer, CAN, frame):
      return msgs
    if frame % self.STEP != 0:
      return []

    unit = CV.KPH_TO_MS if CS.cruise_speed_metric else CV.MPH_TO_MS
    if not 0 < CC.hudControl.setSpeed < 250 * CV.KPH_TO_MS:
      return []
    target = max(round(CC.hudControl.setSpeed / unit), self.min_set_speed[CS.cruise_speed_metric])
    current = round(CS.out.cruiseState.speed / unit)
    if current == 0 or target == current:
      return []

    signal = "CcAslButtnSetIncPress" if target > current else "CcAslButtnSetDecPress"
    return self._burster.start_burst(signal, CS.buttons_stock_values, packer, CAN, frame)
