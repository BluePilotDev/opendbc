"""BluePilot (bp-full): the trailer-light relay: a Ford's trailer side view on the turn signal.

The camera side of the harness is told a trailer light is plugged in, so the truck shows its own trailer side view
while the stalk is held, as it does with a real light. It gets the car's own frames with one field changed:
TrailerInfo_FD1 (0x443) with TrlrLampCnnct_B_Actl set, and APIM_Request_Signals_1_FD1 (0x227) with a 0.9 m trailer
(Btt_L_Actl2), what the truck itself reports with a light plugged in. The length goes first and the light about 100 ms
later, the order the car sends them in when a light is plugged in.

The light is on for a session: from the stalk held to one side in a forward gear until the truck is stopped with the
stalk in neutral, or in Park or Reverse; then the car's own frames go back, the light first. Taking the light away
while the truck moves turns its blind-spot monitoring off until it stops (route 0000006b), and a shorter trailer turns
it off at once (route 0000006a). The panda allows only these copies of the car's fresh frames, only in a session, and
holds the car's own frames from the camera side meanwhile (safety/modes/ford.h, ford_trlr_tx_443). Every limit here is
a margin inside the panda's, so no copy is refused: the panda's session ends 0.5 s after it sees the end, and this one
when it does. Its safety-param bit is set at car init from BPTrailerLightSideView, so the setting takes effect after a
restart, and turning it off stops the relay at once.

Nothing is sent when the car already says a light is plugged in, and its own trailer length (a SYNC trailer profile)
is left as it is. A real light plugged in during a session replaces the copied light, and the copied length stays until
the session ends, so the camera side never sees the length go while the truck moves (route 0000007a). Known limit: the
length taken away while a light stays connected turns blind-spot monitoring off even at a stop (routes 00000074 and
0000007a), so with the real light still in, it is off from the session's end until the light is unplugged. Only a
light plugged in, or reconnecting, during a session does this; one plugged in while parked doesn't (route 00000075).

openpilot reads a lane as clear from the blind-spot detection alone, and detection reads clear while the truck has
blind-spot monitoring off ("Trailer_Tow_Off": on the known limit above, or on a Ford that takes the light differently).
So with the bit set, a side whose monitoring status isn't On reads as occupied, which holds lane changes toward it, and
carStateBP says monitoring is off for the driver's alert (blind_spot_off, carstate_ext.py).

It is offered on the Fords whose own 0x443, 0x227 and 0x5A come on bus 0 (TRAILER_LIGHT_CARS), with an automatic
transmission, for a factory Trailer Side View or one enabled with FORScan; it was driven on an F-150 Lightning and a
2021-23 F-150. With the bit set the panda RX-checks all three frames, so on a Ford that lacks one openpilot couldn't
engage: comma's public drive data has no 0x443 from the Mustang Mach-E or the 2023+ Escape, and a manual sends no 0x5A.
The 16-byte Fords (TRON) and the CAN Fords are left out too: their frames are another layout.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.values import CAR, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool

GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType

# Safety param bit (ford.h FORD_PARAM_BP_TRAILER_LIGHT): without it the panda refuses every copy and adds nothing
FORD_SAFETY_BP_TRAILER_LIGHT = 0x2000

# settings: their defaults when the host doesn't publish them (a missing setting is off)
TRAILER_LIGHT_PARAMS: dict[str, bool] = {
  "BPTrailerLightSideView": False,
}
# the car-init setting behind the safety bit
STARTUP_PARAMS = {"BPTrailerLightSideView": False}

# the Fords whose logs show the car's own 0x443, 0x227 and 0x5A on bus 0, each at its rate (comma's public drive data,
# and the two trucks it was driven on); the panda RX-checks all three with the bit set
TRAILER_LIGHT_CARS = (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1, CAR.FORD_RANGER_MK2)

# blind-spot monitoring status (SodLeft_D_Stat / SodRight_D_Stat): only On watches the lane; the truck sends
# Trailer_Tow_Off (1) when it takes a trailer as too short or removed while moving
SOD_ON = 2
BLIND_SPOT_STATUS = (("Side_Detect_L_Stat", "SodLeft_D_Stat"), ("Side_Detect_R_Stat", "SodRight_D_Stat"))

TRAILER_INFO = 0x443   # TrailerInfo_FD1
APIM_REQUEST_1 = 0x227  # APIM_Request_Signals_1_FD1
RELAYED = (TRAILER_INFO, APIM_REQUEST_1)

LIGHT_BIT = 0x80        # TrlrLampCnnct_B_Actl, byte 0 bit 7
LEN_NO_DATA = 126       # Btt_L_Actl2: no length
TRAILER_LENGTH = 9      # 0.9 m, what the truck reports with a light plugged in; the panda allows no other

# each a margin inside the panda's: fresh 1.5 s, changed copies 100 ms apart, hold 1.2 s
FRESH_NS = 1_400_000_000
MIN_GAP_FRAMES = 15       # 100 Hz frames: 150 ms
LIGHT_DELAY_FRAMES = 10   # the light ~100 ms after the length
REFRESH_FRAMES = 90       # a copy at least every 0.9 s
FORWARD_GEARS = (GearShifter.drive, GearShifter.sport, GearShifter.low)
END_GEARS = (GearShifter.park, GearShifter.reverse)


def apply_trailer_light_safety_param(CP, params_dict: dict) -> None:
  """Called from setup_interfaces at car init: the safety bit, with the setting on, on a CAN FD Ford (not TRON) in
  TRAILER_LIGHT_CARS with an automatic (its 0x5A)."""
  if CP.brand != "ford" or not CP.flags & FordFlags.CANFD or CP.flags & FordFlags.TRON:
    return
  if CP.carFingerprint not in TRAILER_LIGHT_CARS or CP.transmissionType != TransmissionType.automatic:
    return
  if all(params_dict.get(key, default) in (True, 1, b"1", "1") for key, default in STARTUP_PARAMS.items()):
    CP.safetyConfigs[-1].safetyParam |= FORD_SAFETY_BP_TRAILER_LIGHT


def trailer_light_on(CP) -> bool:
  return any(sc.safetyParam & FORD_SAFETY_BP_TRAILER_LIGHT for sc in CP.safetyConfigs)


def blind_spot_off(cp_bsm) -> tuple[bool, bool]:
  """(left, right): the truck's blind-spot monitoring isn't On for that side. Nothing before the side's first frame
  (the parser's 0 would read Off); the truck reports On from its first frame (routes 0000006a to 0000007a)."""
  left, right = (cp_bsm.ts_nanos[msg][sig] > 0 and cp_bsm.vl[msg][sig] != SOD_ON for msg, sig in BLIND_SPOT_STATUS)
  return left, right


def with_light(info: bytes) -> bytes:
  return bytes([info[0] | LIGHT_BIT]) + info[1:]


def with_length(frame: bytes, length: int = TRAILER_LENGTH) -> bytes:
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
    self.session = False          # the light is on: from the stalk in a forward gear until stopped, or Park/Reverse
    self.start_frame = 0          # when this session's copies began
    self.sent: dict[int, tuple[int, int]] = {}  # address -> (the car's frame time copied, frame sent)

  def _changed(self, address: int, source: tuple[bytes, int], frame: int, bus: int) -> list[CanData]:
    """A changed copy of the car's frame when it is new, or due for a refresh, and the gap has passed."""
    dat, nanos = source
    last = self.sent.get(address)
    if last is not None:
      if frame - last[1] < MIN_GAP_FRAMES:
        return []
      if last[0] == nanos and frame - last[1] < REFRESH_FRAMES:
        return []
    self.sent[address] = (nanos, frame)
    copy = with_light(dat) if address == TRAILER_INFO else with_length(dat)
    return [CanData(address, copy, bus)]

  def update(self, CC_SP, CS, CAN, frame: int) -> list[CanData]:
    if not self.on:
      return []
    frames: TrailerLightFrames = CS.bp.trailer_light
    info = frames.fresh(TRAILER_INFO)
    length_frame = frames.fresh(APIM_REQUEST_1)
    light_ok = info is not None and not info[0][0] & LIGHT_BIT  # no light plugged in
    length_ok = length_frame is not None and (length_frame[0][6] >> 1) == LEN_NO_DATA  # no length of the car's own

    # the panda's session (ford_trlr_update_session), seen from the same frames a little later
    signal = CS.out.leftBlinker != CS.out.rightBlinker
    gear = CS.out.gearShifter
    enabled = published_bool(CC_SP, "BPTrailerLightSideView", TRAILER_LIGHT_PARAMS)
    if signal and gear in FORWARD_GEARS:
      starting = not self.session
      self.session = True
    else:
      starting = False
      if (CS.out.standstill and not signal) or gear in END_GEARS:
        self.session = False

    # a real light plugged in during a session: its own frames reach the camera side, and the 0.9 m length stays until
    # the session ends. The length taken away under a connected light turns blind-spot monitoring off until the light is
    # unplugged (routes 00000074 and 0000007a), so this keeps it on while the truck moves; a real light with no length
    # of its own is fine (route 00000075)
    keep_length = APIM_REQUEST_1 in self.sent
    sends: list[CanData] = []
    if self.session and enabled and (light_ok or keep_length):
      if starting or not self.sent:
        self.start_frame = frame
        self.sent = {}
      if length_ok and length_frame is not None:
        sends += self._changed(APIM_REQUEST_1, length_frame, frame, CAN.camera)
      # the light after the length, as the car sends them
      if light_ok and info is not None and (not length_ok or frame - self.start_frame >= LIGHT_DELAY_FRAMES):
        sends += self._changed(TRAILER_INFO, info, frame, CAN.camera)
    elif self.sent:
      # the car's own frames, at once, the light first
      if TRAILER_INFO in self.sent and light_ok and info is not None:
        sends.append(CanData(TRAILER_INFO, info[0], CAN.camera))
      if APIM_REQUEST_1 in self.sent and length_ok and length_frame is not None:
        sends.append(CanData(APIM_REQUEST_1, length_frame[0], CAN.camera))
      self.sent = {}
    return sends
