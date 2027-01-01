"""BluePilot: 1-Pedal Drive on while openpilot is engaged (BPAutoOnePedal), then back to how the driver had it.

The car only has a toggle: one APIM_Data_FD1 frame with the request bit set, then one with it clear, as SYNC sends for a
tap on its screen. A tap by the driver makes the setting theirs again.
"""
from opendbc.sunnypilot.car.ford.bluepilot.values_bp import FordSafetyFlagsBP

PULSE_FRAMES = 20     # 0.2 s, SYNC's own pulse
SETTLE_FRAMES = 150   # the status must have answered a pulse before another one may go out
MAX_PULSES = 2        # per engage or disengage


class OnePedalExt:
  def __init__(self, CP_SP):
    self.enabled = bool(CP_SP.safetyParam & FordSafetyFlagsBP.ONE_PEDAL_AUTO)
    self.engaged = False
    self.decided = False    # this engagement's look at the driver's state is done
    self.owned = False      # openpilot turned it on and has to turn it off
    self.confirmed = False  # the car reported it on during this engagement
    self.pulses = 0
    self.clear_frame: int | None = None
    self.settle_frame = 0
    self._last: dict = {}   # the frame the pulse was built from

  def update(self, CC, CS, packer, CAN, frame: int) -> list:
    if not self.enabled:
      return []
    if CC.enabled != self.engaged:
      self.engaged = CC.enabled
      self.decided = self.confirmed = False
      self.pulses = 0

    if CS.bp.apim_tapped:
      self.owned = False
      self.decided = self.engaged

    state = CS.bp.one_pedal_state
    if self.engaged and not self.decided and state is not None:
      self.decided = True
      self.owned = self.owned or not state

    if self.clear_frame is not None:
      if frame < self.clear_frame:
        return []
      self.clear_frame = None
      return [self._request(packer, CAN, self._last, False)]

    if not self.owned or state is None or frame < self.settle_frame:
      return []
    if state == self.engaged:
      self.confirmed = self.engaged
      self.owned = self.engaged
      return []
    # turned off some other way while engaged, or the car isn't taking the request: leave it be
    if self.confirmed or self.pulses >= MAX_PULSES:
      self.owned = False
      return []

    # right behind SYNC's own frame, so its next one (1 Hz) can't land inside the pulse
    apim = CS.bp.apim_frame
    # never repeat a lighting request (bytes 0-1), which the panda refuses anyway
    if apim is None or any(v for k, v in apim.items() if k.startswith(("ExtLght", "AutoLght"))):
      return []
    self._last = apim
    self.pulses += 1
    self.clear_frame = frame + PULSE_FRAMES
    self.settle_frame = frame + SETTLE_FRAMES
    return [self._request(packer, CAN, apim, True)]

  @staticmethod
  def _request(packer, CAN, apim: dict, pressed: bool):
    return packer.make_can_msg("APIM_Data_FD1", CAN.main, {**apim, "OnePdlDrv_B_RqTgl": int(pressed)})
