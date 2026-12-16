"""BluePilot (bp-full): the trailer-light relay, the F-150 Lightning's trailer side view on the turn signal.

While the driver holds the turn stalk in a forward gear, the camera side of the harness is told a trailer light is
plugged in, so the truck shows its own trailer side view. It gets the car's own frames with one field changed:
TrailerInfo_FD1 (0x443) with TrlrLampCnnct_B_Actl set, and APIM_Request_Signals_1_FD1 (0x227) with a short trailer
length (Btt_L_Actl2, setting BPTrailerLightLength in tenths of a meter, 0 to 0.9 m). The length goes first and the
light about 100 ms later, the order the car sends them in when a light is plugged in; when the stalk returns, the car's
own frames go back, the light first. The panda allows only these copies of the car's fresh frames, only while the
stalk is held in a forward gear, and holds the car's own frames from the camera side meanwhile (safety/modes/ford.h,
ford_trlr_tx_443); its safety-param bit is set at car init from BPTrailerLightSideView, so the setting takes effect
after a restart, and turning it off stops the relay at once.

Nothing is sent when the car already says a light is plugged in, and its own trailer length (a SYNC trailer profile)
is left as it is.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.values import CAR, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool, published_int

GearShifter = structs.CarState.GearShifter

# Safety param bit (ford.h FORD_PARAM_BP_TRAILER_LIGHT): without it the panda refuses every copy and adds nothing
FORD_SAFETY_BP_TRAILER_LIGHT = 0x2000

# settings: their defaults when the host doesn't publish them (a missing setting is off)
TRAILER_LIGHT_PARAMS: dict[str, bool | int] = {
  "BPTrailerLightSideView": False,
  "BPTrailerLightLength": 0,  # tenths of a meter, 0-9
}
# the car-init setting behind the safety bit
STARTUP_PARAMS = {"BPTrailerLightSideView": False}

# the trucks it has been driven on
SUPPORTED_CARS = (CAR.FORD_F_150_LIGHTNING_MK1,)

TRAILER_INFO = 0x443   # TrailerInfo_FD1
APIM_REQUEST_1 = 0x227  # APIM_Request_Signals_1_FD1
RELAYED = (TRAILER_INFO, APIM_REQUEST_1)

LIGHT_BIT = 0x80        # TrlrLampCnnct_B_Actl, byte 0 bit 7
LEN_NO_DATA = 126       # Btt_L_Actl2: no length
LEN_MAX = 9             # 0.9 m, the longest the car itself has been seen sending; the panda refuses more

# each a margin inside the panda's: fresh 1.5 s, changed copies 100 ms apart, a minute per signal
FRESH_NS = 1_400_000_000
MIN_GAP_FRAMES = 11       # 100 Hz frames
LIGHT_DELAY_FRAMES = 10   # the light ~100 ms after the length
REFRESH_FRAMES = 90       # a copy at least every 0.9 s, inside the panda's 1.2 s hold
MAX_SIGNAL_FRAMES = 5900  # 59 s
FORWARD_GEARS = (GearShifter.drive, GearShifter.sport, GearShifter.low)


def apply_trailer_light_safety_param(CP, params_dict: dict) -> None:
  """Called from setup_interfaces at car init: the safety bit, on a supported truck with the setting on."""
  if CP.brand != "ford" or not CP.flags & FordFlags.CANFD or CP.flags & FordFlags.TRON:
    return
  if CP.carFingerprint not in SUPPORTED_CARS:
    return
  if all(params_dict.get(key, default) in (True, 1, b"1", "1") for key, default in STARTUP_PARAMS.items()):
    CP.safetyConfigs[-1].safetyParam |= FORD_SAFETY_BP_TRAILER_LIGHT


def trailer_light_on(CP) -> bool:
  return any(sc.safetyParam & FORD_SAFETY_BP_TRAILER_LIGHT for sc in CP.safetyConfigs)


def with_light(info: bytes) -> bytes:
  return bytes([info[0] | LIGHT_BIT]) + info[1:]


def with_length(frame: bytes, length: int) -> bytes:
  return frame[:6] + bytes([(length << 1) | (frame[6] & 1)]) + frame[7:]


class TrailerLightFrames:
  """The car's own last 0x443 and 0x227 on the main bus, with when they came (CarInterface.update hands it the raw
  frames: the parser keeps signals, and the DBC doesn't define most of these frames' bytes, which a copy must keep)."""

  def __init__(self, CP, main_bus: int):
    self.on = trailer_light_on(CP)
    self.main_bus = main_bus
    self.frames: dict[int, tuple[bytes, int]] = {}
    self.now_nanos = 0

  def observe(self, can_packets) -> None:
    if not self.on:
      return
    for nanos, frames in can_packets:
      self.now_nanos = max(self.now_nanos, nanos)
      for f in frames:  # (address, data, source) by position: CanData, or a plain tuple
        if f[2] == self.main_bus and f[0] in RELAYED and len(f[1]) == 8:
          self.frames[f[0]] = (bytes(f[1]), nanos)

  def fresh(self, address: int) -> tuple[bytes, int] | None:
    frame = self.frames.get(address)
    if frame is not None and 0 <= self.now_nanos - frame[1] < FRESH_NS:
      return frame
    return None


class TrailerLight:
  def __init__(self, CP):
    self.on = trailer_light_on(CP)
    self.active = False           # copies sent this signal
    self.signal_frames = 0        # frames the stalk has been held
    self.start_frame = 0          # when this signal's copies began
    self.sent: dict[int, tuple[int, int]] = {}  # address -> (the car's frame time copied, frame sent)

  def _changed(self, address: int, source: tuple[bytes, int], length: int, frame: int, bus: int) -> list[CanData]:
    """A changed copy of the car's frame when it is new, or due for a refresh, and the panda's gap has passed."""
    dat, nanos = source
    last = self.sent.get(address)
    if last is not None:
      if frame - last[1] < MIN_GAP_FRAMES:
        return []
      if last[0] == nanos and frame - last[1] < REFRESH_FRAMES:
        return []
    self.sent[address] = (nanos, frame)
    copy = with_light(dat) if address == TRAILER_INFO else with_length(dat, length)
    return [CanData(address, copy, bus)]

  def update(self, CC_SP, CS, CAN, frame: int) -> list[CanData]:
    if not self.on:
      return []
    frames: TrailerLightFrames = CS.bp.trailer_light
    info = frames.fresh(TRAILER_INFO)
    length_frame = frames.fresh(APIM_REQUEST_1)
    light_ok = info is not None and not info[0][0] & LIGHT_BIT  # no light plugged in
    length_ok = length_frame is not None and (length_frame[0][6] >> 1) == LEN_NO_DATA  # no length of the car's own

    signal = CS.out.leftBlinker != CS.out.rightBlinker
    self.signal_frames = self.signal_frames + 1 if signal else 0
    want = (published_bool(CC_SP, "BPTrailerLightSideView", TRAILER_LIGHT_PARAMS) and signal and light_ok and
            CS.out.gearShifter in FORWARD_GEARS and self.signal_frames <= MAX_SIGNAL_FRAMES)

    sends: list[CanData] = []
    if want:
      if not self.active:
        self.active = True
        self.start_frame = frame
        self.sent = {}
      length = max(0, min(LEN_MAX, published_int(CC_SP, "BPTrailerLightLength", TRAILER_LIGHT_PARAMS)))
      if length_ok and length_frame is not None:
        sends += self._changed(APIM_REQUEST_1, length_frame, length, frame, CAN.camera)
      # the light after the length, as the car sends them
      if info is not None and (not length_ok or frame - self.start_frame >= LIGHT_DELAY_FRAMES):
        sends += self._changed(TRAILER_INFO, info, 0, frame, CAN.camera)
    elif self.active:
      # the car's own frames, at once, the light first; the panda's hold has already ended with the stalk
      self.active = False
      if TRAILER_INFO in self.sent and light_ok and info is not None:
        sends.append(CanData(TRAILER_INFO, info[0], CAN.camera))
      if APIM_REQUEST_1 in self.sent and length_ok and length_frame is not None:
        sends.append(CanData(APIM_REQUEST_1, length_frame[0], CAN.camera))
      self.sent = {}
    return sends
