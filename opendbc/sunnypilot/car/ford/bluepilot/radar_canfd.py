"""
BluePilot: the CAN FD front radar's own detections as radar tracks (Ford Radar Leads).

# ---- plain-English guide ----
# On a CAN FD Ford, with the setting FordPrefCanFdRadarLeads on at car start and the radar seen on bus 1, the radar's
# detections replace the camera's one 0x3D7 object (radar_ext.py) as radarTracks. radard is unchanged: it fuses the
# camera model's lead with these tracks as on every comma radar car. With the setting off, on a CAN Ford, or with no
# radar on bus 1, 0x3D7 stays the one track.
#
# The radar is ML3T-14D049-AL. Its frames are only read (bus 1): nothing is sent to it, and the Ford safety mode covers
# buses 0 and 2. The facts below come from the radar's firmware and from logged drives.
#   - A scan: 0x120-0x134 at 64 bytes, six 72-bit detection slots each; 0x135 at 24 bytes, two slots; headers on
#     0x1A0-0x1A5. 0x1A3 ends the scan. Each scan is a full-range look, 20 a second, and every one is published: the
#     CAN radar's "scans 2 and 3 only" halves the rate to 10 Hz in pairs, 4 % above radard's 8 Hz floor, which is the
#     "Radar Error: Restart the Car" of bp-4.0 / bp-5.
#   - The range rate is folded: the radar sends v = ((r + 23) mod span) - 23, span = this scan's 0x1A3 Doppler coverage,
#     with no mark of the fold (executed on the radar's own code). unfold3 below undoes it.
#   - The side: yRel = -o * sin(az) * r, o the camera's mounting-row orientation: a +-1 the
#     camera's As-Built picks per vehicle, -1 on the 2021-23 F-150 and +1 on the Escape. The comma can't read the
#     As-Built without sending, so o is checked on every drive from the radar's own data (SideCheck: a turn's yaw
#     moves the radar sideways, which shows in standing objects' range rates on one side). Platforms whose row Ford's
#     records give (KNOWN_ORIENTATION) start with it and drop back to 0x3D7 if the check disagrees; the others publish
#     0x3D7 until the check has decided, usually in the drive's first turn.
#   - Tracking: one track per object, kept through missed scans (ObjectTracker). comma's CAN rule (a scan's detections
#     join the previous scan's nearest group, every other detection starts its own group) left several groups on each
#     car, and radard hopped between them: 18.5 lead track changes a minute on a logged drive, against 3.5 with this.
#   - Creep gate: below 4 m/s radard takes any track 0.75-25 m ahead within 1 m of the path as the lead, even with no
#     camera lead (its low-speed override). Such a track is published only when the camera's 0x3D7 object is within
#     5 m of it, so the radar adds no creep-speed lead that today's 0x3D7 wouldn't give.
#   - Reverse and a frozen scan: in Reverse (0x05A, or 0x176 before it has come), and while the scan index stands still
#     for SCAN_FREEZE_COUNT scans and SCAN_UNAVAILABLE_HOLD scans after, no track is published and radard gets
#     radarUnavailableTemporary, as the CAN radar does.
#   - A radar that stops sending altogether is reported as canError, and a 0x3D7 older than 0.5 s is not used.
#
# Two layers: RadarFrontEnd (frames to each scan's unfolded detections in the car frame, with the guards above; no CAN
# parser and no tracker) and CanFdRadar (the lead tracks for card). BluePilot's radard uses RadarFrontEnd too, for the
# in-lane nudge's side tracks, so both read the radar one way.
#
# Called from opendbc/car/ford/radar_interface.py (the interface), interface.py _get_params_sp (the radar on bus 1) and
# opendbc/sunnypilot/car/interfaces.py setup_interfaces (the setting).
# ---------------------------------
"""
from dataclasses import dataclass

import numpy as np

from opendbc.can import CANParser
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.carlog import carlog
from opendbc.car.ford.values import CAR, RADAR, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot.radar_ext import STEER_ASSIST_DATA_ADDR, SteerAssistRadar

# the setting, read at car start (sunnypilot's initialize_params passes it to setup_interfaces)
STARTUP_PARAM = "FordPrefCanFdRadarLeads"

# CarParamsSP.flags bits (host-only, never sent to the panda). The lateral library has bit 0 (FordLateralFlagsSP)
FORD_SP_FLAG_CANFD_RADAR_ON_BUS = 1 << 16  # the car start's fingerprint holds the radar on bus 1
FORD_SP_FLAG_CANFD_RADAR = 1 << 17         # the radar's tracks replace 0x3D7 (all three conditions held at car start)

# the camera's mounting-row orientation, the sign that turns the radar's azimuth into openpilot's side, where Ford's
# As-Built records give the row (DE13 byte 7 picks a row of the camera's table). Every other CAN FD
# platform (the TRON ones, the Expedition, the Bronco Sport, ...) learns it on the drive (SideCheck), as these are checked
KNOWN_ORIENTATION: dict[str, float] = {
  CAR.FORD_F_150_MK14: -1.0,             # 2021-23 F-150 (row 1): a positive raw azimuth is to the left; 3 routes agree
  CAR.FORD_F_150_LIGHTNING_MK1: -1.0,    # 2022 Lightning (row 14)
  CAR.FORD_MUSTANG_MACH_E_MK1: -1.0,     # 2021 Mach-E (row 2)
  CAR.FORD_RANGER_MK2: -1.0,             # 2024-25 Ranger (row 16)
  CAR.FORD_ESCAPE_MK4_5: 1.0,            # 2023-24 Escape (2025's row 19): positive is to the right; 1 route agrees
}

# SideCheck: standing detections while turning. In the car frame (x ahead, y left, yaw rate w left-positive), a radar
# x_m ahead of the turning center moves sideways at w * x_m, so a standing object at raw azimuth az has
#   e = rangeRate + vEgo * cos(az) = -s * x_m * w * sin(az) + y_m * w * cos(az)      (s = +1: positive az is left)
# and the slope a of e on w * sin(az) is o * x_m (o = -s, the orientation above). Measured from rlogs with this code:
# the 2021-23 F-150 a = -4.0 to -4.6 m on three routes and the 2023 Escape +3.15 m, each past |a / se| = 30 within
# the drive's first turn
SIDE_V_MIN = 3.0               # m/s, moving
SIDE_YAW_MIN = 0.04            # rad/s, turning
SIDE_E_MAX = 1.5               # m/s, |e|: standing
SIDE_RANGE = (5.0, 80.0)       # m
SIDE_AZ = (0.08, 0.7)          # rad, |az|: off the axis (sin(az) carries the sign), inside the beam
SIDE_N_MIN = 1000              # standing detections before deciding
SIDE_Z_MIN = 10.0              # |a| / its standard error before deciding
SIDE_SLOPE = (1.0, 8.0)        # m, |a| = the radar's distance ahead of the turning center: a car, not noise
# BrakeSnData_3 (0x077, main bus): ABS bias-compensated yaw rate (VehYawComp_W_Actl, deg/s, left-positive), preferred
# over raw Yaw_Data_FD1 (0x091) so gyro zero-offset cannot bias SideCheck; raw >= 0xFFE is the ABS power-up filler
YAW_COMP_ADDR = 0x077
YAW_COMP_NO_SAMPLE = 0xFFE * 0.03663 - 75 - 0.01  # deg/s: at or above it, power-up filler (no sample)
YAW_ADDR = 0x091               # Yaw_Data_FD1 (main bus): VehYaw_W_Actl, rad/s, left-positive fallback before 0x077

# Reverse-gear and frozen-scan guard: suppress false leads while reversing or while CAN_SCAN_INDEX freezes
GEAR_ADDR = 0x05A              # Gear_Shift_by_Wire_FD1 (main bus): TrnRng_D_RqGsm (1 = Reverse)
GEAR_FALLBACK_ADDR = 0x176     # PowertrainData_10 (main bus): TrnRng_D_Rq (1 = Reverse, fallback if 0x05A absent)
GEAR_REVERSE = 1               # wire value for Reverse on both TrnRng_D_RqGsm and TrnRng_D_Rq
SCAN_FREEZE_COUNT = 5          # consecutive repeated CAN_SCAN_INDEX scans (0.25 s at 20 Hz) before flagging unavailable
SCAN_UNAVAILABLE_HOLD = 18     # scans (0.90 s at 20 Hz) held unavailable after CAN_SCAN_INDEX unfreezes

# Camera 0x3D7 staleness timeout: drop stale Steer_Assist_Data after 0.5 s (10 missed 20 Hz frames)
CAMERA_TIMEOUT_NS = 500_000_000  # ns (0.5 s)

DET_START = 0x120                  # MRR_Detection_001, the first of the detection frames
N_FRAMES = 22                      # 0x120-0x135
DET_END = DET_START + N_FRAMES - 1  # MRR_Detection_022 (0x135)
SLOTS = 6                          # detection slots in a 64-byte frame (0x135 has two)
FRAME_BYTES = 64                   # CAN FD frame length of the detection frames
HEADER_INFO = 0x1A0                # MRR_Header_InformationDetections: the scan index
HEADER_COVERAGE = 0x1A3            # MRR_Header_SensorCoverage: the Doppler coverage (the fold's span); ends the scan
SPEED_ADDR = 0x415                 # BrakeSysFeatures (main bus): the ABS's speed, Veh_V_ActlBrk

# s, the radar's time since measurement, median 102 ms (radar-firmware.md 5.4, measured): radard lines the ego speed up
RADAR_DELAY = 0.1

# m, comma's DELPHI_MRR_CLUSTER_THRESHOLD, a distance in (dRel m, 2 * yRel m, 2 * vRel m/s)
CLUSTER_THRESHOLD = 5.0

# unfold3's rule. The thresholds are chosen, checked on a sweep of every speed pair and on two vehicles' drives, not
# taken from the radar's firmware
STAND = 1.0        # m/s, how close to standing still a candidate must be to count as a standing object
DR = 1.5           # m, how close a partner's range must be after moving by the candidate's rate for one scan
DAZ = 0.05         # rad, how close a partner's azimuth must be
DV = 0.6           # m/s, how close one of a partner's own candidate rates must be
UONC = 45.0        # m/s, an admissible candidate's ground speed along the line of sight is >= -45 (an oncoming car)
RMAX = 25.0        # m/s, ... and its range rate is <= +25
KS = np.arange(-1, 3, dtype=np.float64)   # the fold counts k tried, v - k * span: -1 (an opener above the window's top) to 2
DT_SCAN = 0.05     # s, the radar's scan period (the scan index steps by one every 50 ms)
# 100 Hz update calls (0.50 s, matching rcp's 20 Hz header timeout) before reporting canError when no scan has ever arrived
CAN_ERROR_STARTUP_UPDATES = 50

# the slot fields read, by their DBC names (FORD_MRR_CANFD.dbc, generated from the radar's own tables)
FIELDS = ("CAN_DET_VALID_LEVEL", "CAN_SCAN_INDEX_2LSB", "CAN_DET_RANGE", "CAN_DET_RANGE_RATE", "CAN_DET_AZIMUTH",
          "CAN_DET_AMPLITUDE", "CAN_DET_CONFID_AZIMUTH", "CAN_DET_SUPER_RES_TARGET", "CAN_DET_AZ_QUALITY_LOW",
          "CAN_DET_SECOND_PASS")

# The creep gate: radard's low-speed override (selfdrive/controls/radard.py potential_low_speed_lead) takes a track as the
# lead below V_EGO_STATIONARY when it is CREEP_BOX_D m ahead and within CREEP_BOX_Y m of the path. Inside that box, at
# that speed, a track is published only with the camera's 0x3D7 object within CREEP_AGREE m of it. On the logged drives
# it takes the creep-speed radar-only leads from 26 / 57 to 1 / 4 episodes, and costs radar backing of stopped leads in
# stop-and-go that 0x3D7 doesn't report (BD 75.0 to 72.0 % of the model's lead steps; vision keeps the lead). Chosen
# strict, without an age exemption
CREEP_GATE = True
V_EGO_STATIONARY = 4.0         # m/s, radard's
CREEP_BOX_D = (0.75, 25.0)     # m, radard's
CREEP_BOX_Y = 1.0              # m, radard's
CREEP_AGREE = 5.0              # m, between the track and the camera's object

# the fields a scan needs (the rest of FIELDS stay decodable, for checks against the DBC)
SCAN_FIELDS = ("CAN_DET_VALID_LEVEL", "CAN_DET_RANGE", "CAN_DET_RANGE_RATE", "CAN_DET_AZIMUTH")

# Quality: drop detections whose azimuth-quality flag (bit 56) is set. Off: on the logged drives it dropped 82 % of
# the detections, lost leads and raised the creep-speed phantoms (a replay of the logged drives)
DROP_AZ_QUALITY_LOW = False


def radar_on_bus(fingerprint: dict[int, dict[int, int]]) -> bool:
  """The radar is on bus 1: 0x120 at 64 bytes and its 0x1A3 header in the car start's fingerprint."""
  bus = fingerprint.get(CanBus(fingerprint=fingerprint).radar, {})  # every frame seen on the radar bus, by address
  return bus.get(DET_START) == FRAME_BYTES and HEADER_COVERAGE in bus  # the radar's first detection frame and its header


def record_radar_on_bus(CP_SP: structs.CarParamsSP, fingerprint: dict[int, dict[int, int]]) -> None:
  """Called from interface.py _get_params_sp, which has the fingerprint (setup_interfaces doesn't)."""
  if radar_on_bus(fingerprint):  # the radar answered on bus 1 at this start:
    CP_SP.flags |= FORD_SP_FLAG_CANFD_RADAR_ON_BUS  # remember it for the setting's check below


def _on(value) -> bool:
  """A start-up setting as Params hands it over: on is True, 1, b"1" or "1"; anything else (missing too) is off."""
  return value in (True, 1, b"1", "1")


def init_canfd_radar(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict) -> None:
  """Called from setup_interfaces at car init, before card builds the RadarInterface: the radar's tracks replace
  0x3D7 only when the setting is on, the platform is a CAN FD Ford, and bus 1 showed the radar."""
  if CP.brand != "ford" or not CP.flags & FordFlags.CANFD:  # not a CAN FD Ford:
    return  # ...0x3D7 stays
  if not CP_SP.flags & FORD_SP_FLAG_CANFD_RADAR_ON_BUS or not _on(params_dict.get(STARTUP_PARAM, False)):  # no radar, or off:
    return  # ...0x3D7 stays
  CP_SP.flags |= FORD_SP_FLAG_CANFD_RADAR  # the RadarInterface reads the radar
  CP.radarUnavailable = False  # radard runs with radar tracks (it already did with 0x3D7)
  CP.radarDelay = RADAR_DELAY  # s, radard's ego-speed delay for this radar's measurement age


def uses_canfd_radar(CP: structs.CarParams, CP_SP: structs.CarParamsSP | None) -> bool:
  """The radar's tracks replace 0x3D7 on this drive (decided once, at car start)."""
  return CP_SP is not None and bool(CP_SP.flags & FORD_SP_FLAG_CANFD_RADAR) and bool(CP.flags & FordFlags.CANFD)


def _slot_bit_indices(dbc, field: str) -> tuple[np.ndarray, int]:
  """For one field, where each slot's bits sit in a frame's bits (np.unpackbits order: byte by byte, most significant
  bit first), most significant first: shape (SLOTS, size). From the DBC's own signals (big-endian, unsigned), so the
  DBC stays the one definition of the layout."""
  msg = dbc.msgs[DET_START]  # MRR_Detection_001: every detection frame has the same layout
  rows = []
  size = 0
  for k in range(1, SLOTS + 1):  # each of the six slots:
    sig = msg.sigs[f"{field}_01_{k:02d}"]
    assert not sig.is_little_endian and not sig.is_signed  # the layout below holds for big-endian, unsigned fields only
    size = sig.size  # bits
    first = (sig.msb // 8) * 8 + (7 - sig.msb % 8)  # the field's top bit, counted from the frame's first bit
    rows.append(np.arange(first, first + size))  # a big-endian field runs on through the following bits
  return np.array(rows), size


class SlotDecoder:
  """Every slot of a scan's 22 frames at once: (N_FRAMES, 64) bytes in, one array per field out (N_FRAMES * SLOTS),
  in physical units (the DBC's factor and offset). No Python loop over slots: a few array operations per field."""
  def __init__(self, dbc_name: str = RADAR.DELPHI_MRR_CANFD):
    dbc = DBCFile(dbc_name)
    self.fields = {}
    for field in FIELDS:  # each field read: where its bits are, their weights, the DBC's scaling
      idx, size = _slot_bit_indices(dbc, field)
      sig = dbc.msgs[DET_START].sigs[f"{field}_01_01"]
      weights = (1 << np.arange(size - 1, -1, -1)).astype(np.int64)  # 2^(size-1) ... 1: the bits back into a number
      self.fields[field] = (idx, weights, sig.factor, sig.offset)
    # 0x135 is 24 bytes and carries two slots: the rest of its padded frame is not a slot
    exists = np.ones((N_FRAMES, SLOTS), dtype=bool)
    exists[N_FRAMES - 1, 2:] = False
    self.slot_exists = exists.reshape(-1)

  def decode(self, frames: np.ndarray, fields=FIELDS) -> dict[str, np.ndarray]:
    bits = np.unpackbits(frames, axis=1).astype(np.int64)  # (N_FRAMES, 512) single bits
    out = {}
    for field in fields:
      idx, weights, factor, offset = self.fields[field]
      raw = bits[:, idx] @ weights  # (N_FRAMES, SLOTS) wire steps
      out[field] = (raw * factor + offset).reshape(-1)  # physical units, slot by slot
    return out


def _partners(cand: np.ndarray, adm: np.ndarray, az: np.ndarray, rng: np.ndarray, scan, dt: float, v_ego: float) -> np.ndarray:
  """The partner test for every detection at once: (n, len(KS)), True where candidate k has a partner in the earlier
  scan: a detection within DAZ in azimuth, whose range is this one's after moving by c_k for dt (within DR), and one
  of whose own admissible candidates (its own span) is within DV of c_k."""
  ok = np.zeros(cand.shape, dtype=bool)
  prr, paz, prng, pspan = scan  # the earlier scan's folded rates, azimuths, ranges and span
  if len(prr) == 0 or len(cand) == 0:  # nothing to pair with:
    return ok
  pc = prr[:, None] - KS[None, :] * pspan  # m/s, the earlier detections' candidate rates
  padm = (pc + v_ego * np.cos(paz)[:, None] >= -UONC) & (pc <= RMAX)  # ...those that are physically possible
  pc = np.where(padm, pc, np.inf)  # an impossible candidate never matches
  ii, jj = np.nonzero(np.abs(paz[None, :] - az[:, None]) < DAZ)  # every (this detection, earlier detection) pair in azimuth
  if not len(ii):
    return ok
  c = cand[ii]  # m/s, this detection's candidates for each pair
  near = np.abs(c[:, :, None] - pc[jj][:, None, :]).min(axis=2) < DV  # a rate of the earlier one agrees with c_k
  moved = np.abs((rng[ii] - prng[jj])[:, None] - c * dt) < DR  # its range moved as c_k says
  # any pair backing candidate k backs it (ii comes sorted, so each detection's pairs are one run)
  rows, first = np.unique(ii, return_index=True)
  ok[rows] = np.logical_or.reduceat(near & moved & adm[ii], first, axis=0)
  return ok


def unfold3(rr: np.ndarray, az: np.ndarray, rng: np.ndarray, span: float, v_ego: float, prev, dt: float = DT_SCAN,
            prev2=None, dt2: float = 2 * DT_SCAN) -> tuple[np.ndarray, np.ndarray]:
  """The true range rate of each detection of one scan, over arrays (the reference unfold3 with kmin=-1, no
  per-detection loop; equal to it on the logged scans, tests/test_bluepilot_radar_canfd.py). prev / prev2: (rr, az,
  rng, span) of the previous scan and the one before, or None. Standing, unless both earlier looks (two other spans)
  agree on one other k; with no standing candidate, the one k the previous scan backs, else the one the scan before
  backs; otherwise left out. Returns (rate m/s, how): how 0 standing, 1 moving, 2 left out (rate nan)."""
  n = len(rr)
  out = np.full(n, np.nan)
  how = np.full(n, 2, dtype=np.int8)
  if n == 0:  # an empty scan
    return out, how
  cand = rr[:, None] - KS[None, :] * span  # m/s, each detection's candidate true rates
  cosz = np.cos(az)
  adm = (cand + v_ego * cosz[:, None] >= -UONC) & (cand <= RMAX)  # physically possible candidates
  stand = adm & (np.abs(cand + v_ego * cosz[:, None]) < STAND)  # candidates that make it a standing object
  no_scan = np.zeros(cand.shape, dtype=bool)
  ok1 = _partners(cand, adm, az, rng, prev, dt, v_ego) if prev is not None else no_scan  # backed by the previous scan
  ok2 = _partners(cand, adm, az, rng, prev2, dt2, v_ego) if prev2 is not None else no_scan  # ...by the scan before

  rows = np.arange(n)
  has_s = stand.any(axis=1)  # a standing candidate exists
  s = np.argmax(stand, axis=1)  # the smallest standing k
  both = ok1 & ok2  # k backed by both earlier looks
  both[rows, s] &= ~has_s  # ...less the standing k, where there is one
  # overrule "standing" only when both earlier looks agree on one other k and neither backs the standing one
  override = has_s & (both.sum(axis=1) == 1) & ~ok1[rows, s] & ~ok2[rows, s]
  n1, n2 = ok1.sum(axis=1), ok2.sum(axis=1)  # how many k each earlier look backs
  a = np.where(override, np.argmax(both, axis=1), s)  # with a standing candidate: it, or the overruling k
  a = np.where(has_s, a, np.where(n1 == 1, np.argmax(ok1, axis=1), np.argmax(ok2, axis=1)))  # without: the backed one
  resolved = has_s | (n1 == 1) | ((n1 == 0) & (n2 == 1))  # otherwise ambiguous: left out

  out[resolved] = cand[rows, a][resolved]
  how[resolved] = np.where(stand[rows, a], 0, 1)[resolved]
  return out, how


def _measure(label: np.ndarray, d: np.ndarray, y: np.ndarray, v: np.ndarray, m: int):
  """Per label 0..m-1: whether it has detections, their nearest range (m), mean side (m) and median speed (m/s)."""
  c = np.bincount(label, minlength=m)  # detections per label
  seen = c > 0
  if not len(label):  # no detections at all
    return seen, np.full(m, np.inf), np.zeros(m), np.zeros(m)
  start = np.cumsum(c) - c  # where each label's run starts once sorted by label
  last = len(label) - 1
  # nearest range: sorted by label then range, each label's first
  near = np.where(seen, d[np.lexsort((d, label))][np.minimum(start, last)], np.inf)
  mean_y = np.bincount(label, y, minlength=m) / np.maximum(c, 1)
  # median speed: sorted by label then speed, each label's middle one (the mean of the middle two when even)
  vs = v[np.lexsort((v, label))]
  med = (vs[np.clip(start + (c - 1) // 2, 0, last)] + vs[np.clip(start + c // 2, 0, last)]) / 2
  return seen, near, mean_y, np.where(seen, med, 0.0)


class ObjectTracker:
  """One track per object, kept through missed scans (comma's CAN rule, a group per unmatched detection,
  gave 18.5 lead track changes a minute; this gives 3.5 on the same drive).

  # ---- plain-English guide ----
  # Each scan:
  #   1. predict: every track's distance moves by its speed for one scan (constant speed);
  #   2. gate: a detection belongs to a track when it lies inside the track's window: from GD_NEAR m in front of the
  #      track's near edge to GD_FAR m behind it (a car's detections spread back from its rear), GY m to either side
  #      and GV m/s in speed. Each detection goes to the track it fits best;
  #   3. update: a track's measurement is its detections' nearest range, mean side and median speed; first-order
  #      filters (gains KD, KY, KV) pull the track toward it. The near edge is the car's rear, and it is what the
  #      following distance is kept to, so it is not given up easily: when the measurement lies more than EDGE_BACK m
  #      behind the edge (the rear's detection dropped out and only the ones deeper in the car are left), the edge
  #      stays on its prediction for up to EDGE_HOLD scans before it follows;
  #   4. new tracks: the detections no track took, nearest first; each seeds a track and takes the free ones inside its
  #      window (not chained on from them, so a guard rail doesn't become one long object);
  #   5. lifecycle: a new track is tentative until it has CONFIRM hits within its first CONFIRM_OF scans, and is
  #      dropped if it doesn't; a confirmed track coasts on its prediction for up to COAST scans without detections;
  #   6. merge: two confirmed tracks closer than one car (MERGE_D m in distance, MERGE_Y m plus MERGE_Y_PER_M m per m
  #      of range to the side, MERGE_V m/s in speed) become the older one, at the nearer of their two edges: of two
  #      readings of one car's distance the nearer is used. A tentative track is left to confirm first, so a rear
  #      that comes back in front of its track (beyond GD_NEAR) is taken once it has shown for CONFIRM scans, and a
  #      single stray detection is not;
  #   7. publish: confirmed tracks only.
  # The numbers were tuned on two logged 2021-23 F-150 drives.
  # ---------------------------------
  """
  GD_NEAR, GD_FAR, GY, GV = 2.0, 5.0, 2.0, 2.0       # m, m, m, m/s: a track's window for its detections
  KD, KY, KV = 0.6, 0.25, 0.5                         # filter gains for distance, side and speed (0..1 per scan)
  CONFIRM, CONFIRM_OF, COAST = 5, 6, 6               # hits to confirm, within that many scans; scans to coast
  MERGE_D, MERGE_Y, MERGE_Y_PER_M, MERGE_V = 4.5, 2.0, 0.015, 1.5  # m, m, m per m of range, m/s: one car
  EDGE_BACK, EDGE_HOLD = 1.5, 20                     # m behind the near edge; scans the edge holds there (1 s)

  def __init__(self):
    self.d = np.zeros(0)  # m, each track's near edge from the front of the car
    self.y = np.zeros(0)  # m, its side, left positive
    self.v = np.zeros(0)  # m/s, its speed relative to ours
    self.ids = np.zeros(0, dtype=np.int64)  # trackIds, never reused
    self.age = np.zeros(0, dtype=np.int64)  # scans since the track started
    self.hits = np.zeros(0, dtype=np.int64)  # scans it had detections
    self.miss = np.zeros(0, dtype=np.int64)  # scans in a row without detections
    self.back = np.zeros(0, dtype=np.int64)  # scans in a row its detections were all EDGE_BACK m behind its near edge
    self.next_id = 0

  def _cost(self, dd, yy, vv, td, ty, tv) -> np.ndarray:
    """(detections, tracks): how well each detection fits each track's window, inf outside it."""
    rd = dd[:, None] - td[None, :]  # m, how far behind the track's near edge (negative: in front)
    dy = yy[:, None] - ty[None, :]
    dv = vv[:, None] - tv[None, :]
    inside = (rd > -self.GD_NEAR) & (rd < self.GD_FAR) & (np.abs(dy) < self.GY) & (np.abs(dv) < self.GV)
    cost = (np.maximum(rd, 0) / self.GD_FAR + np.maximum(-rd, 0) / self.GD_NEAR) ** 2 + (dy / self.GY) ** 2 + (dv / self.GV) ** 2
    return np.where(inside, cost, np.inf)

  def update(self, d: np.ndarray, y: np.ndarray, v: np.ndarray, dt: float = DT_SCAN):
    """One scan's unfolded detections in; (trackId, dRel m, yRel m, vRel m/s) of the confirmed tracks out."""
    n, m = len(d), len(self.d)
    # 1. predict: each track moves on by its speed
    self.d = self.d + self.v * dt
    self.age += 1
    # 2. gate: each detection to the track it fits best, if any
    track_of = np.full(n, -1)
    if n and m:
      cost = self._cost(d, y, v, self.d, self.y, self.v)
      best = np.argmin(cost, axis=1)
      fits = np.isfinite(cost[np.arange(n), best])
      track_of[fits] = best[fits]
    # 3. update: each track with detections moves toward its measurement
    has = track_of >= 0
    seen, zd, zy, zv = _measure(track_of[has], d[has], y[has], v[has], m)
    zd = np.where(seen, zd, self.d)
    behind = seen & (zd - self.d > self.EDGE_BACK)  # only detections deeper in the car: its rear dropped out
    self.back = np.where(behind, self.back + 1, 0)
    hold = behind & (self.back <= self.EDGE_HOLD)  # ...the near edge stays on its prediction
    self.d = np.where(seen & ~hold, self.d + self.KD * (zd - self.d), self.d)  # toward the near edge
    self.y = np.where(seen, self.y + self.KY * (zy - self.y), self.y)  # toward the detections' mean side
    self.v = np.where(seen, self.v + self.KV * (zv - self.v), self.v)  # toward their median speed
    self.hits += seen
    self.miss = np.where(seen, 0, self.miss + 1)
    # 4. new tracks from the detections no track took, nearest first
    free = np.where(track_of < 0)[0]
    free = free[np.argsort(d[free], kind="stable")]
    fd, fy, fv = d[free], y[free], v[free]
    fits = np.isfinite(self._cost(fd, fy, fv, fd, fy, fv))  # [j, i]: free detection j is inside seed i's window
    seed_of = np.full(len(free), -1)
    k = 0
    for i in range(len(free)):  # each free detection not yet taken seeds a track, nearest first
      if seed_of[i] >= 0:
        continue
      seed_of[fits[:, i] & (seed_of < 0)] = k
      k += 1
    if k:
      _, new_d, new_y, new_v = _measure(seed_of, fd, fy, fv, k)
      ones = np.ones(k, dtype=np.int64)
      self.d, self.y, self.v = np.concatenate((self.d, new_d)), np.concatenate((self.y, new_y)), np.concatenate((self.v, new_v))
      self.ids = np.concatenate((self.ids, self.next_id + np.arange(k, dtype=np.int64)))
      self.next_id += k
      self.age, self.hits = np.concatenate((self.age, ones)), np.concatenate((self.hits, ones))
      self.miss, self.back = np.concatenate((self.miss, ones - 1)), np.concatenate((self.back, ones - 1))
    # 5. lifecycle: confirmed tracks coast COAST scans; tentative ones must keep hitting until confirmed
    confirmed = self.hits >= self.CONFIRM
    keep = np.where(confirmed, self.miss <= self.COAST, (self.age < self.CONFIRM_OF) | ((self.age == self.CONFIRM_OF) & (self.miss == 0)))
    keep &= confirmed | (self.age <= self.CONFIRM_OF)
    # 6. merge: of two confirmed tracks closer than one car, the younger goes and the older takes the nearer edge
    order = np.where(keep)[0]
    order = order[np.argsort(self.ids[order])]  # oldest first
    dd, oy, ov = self.d[order], self.y[order], self.v[order]
    same = (np.abs(dd[:, None] - dd[None, :]) < self.MERGE_D) & (np.abs(ov[:, None] - ov[None, :]) < self.MERGE_V) & \
           (np.abs(oy[:, None] - oy[None, :]) < self.MERGE_Y + self.MERGE_Y_PER_M * dd[:, None])
    conf = confirmed[order]
    same = np.triu(same & conf[:, None] & conf[None, :], 1)  # [a, b]: b is younger than a and on the same car
    for a in np.where(same.any(axis=1))[0]:  # only the tracks with a duplicate (few)
      if keep[order[a]]:  # a track already merged away merges nothing
        younger = order[same[a]]
        if self.d[younger].min() < self.d[order[a]]:
          self.d[order[a]], self.back[order[a]] = self.d[younger].min(), 0
        keep[younger] = False
    for name in ("d", "y", "v", "ids", "age", "hits", "miss", "back"):
      setattr(self, name, getattr(self, name)[keep])
    # 7. publish the confirmed tracks
    pub = self.hits >= self.CONFIRM
    return self.ids[pub], self.d[pub], self.y[pub], self.v[pub]


class SideCheck:
  """The radar's orientation from its own data (see SIDE_*): a least-squares fit of e on (w * sin(az), w * cos(az)),
  summed scan by scan over the standing detections while turning, until the slope's sign is settled. Then it stops."""
  def __init__(self):
    self.s = np.zeros(6)  # sums: xx, xc, cc, xe, ce, ee (x = w * sin(az), c = w * cos(az))
    self.n = 0  # standing detections summed
    self.orientation: float | None = None  # +1 / -1 once decided
    self.slope = 0.0  # m, the fit's a when decided

  def fit(self) -> tuple[float, float] | None:
    """(a, its standard error), or None before the sums can be solved."""
    sxx, sxc, scc, sxe, sce, see = self.s
    det = sxx * scc - sxc * sxc
    if self.n < 3 or det <= 0:
      return None
    a = (sxe * scc - sce * sxc) / det
    b = (sce * sxx - sxe * sxc) / det
    var = max(see - a * sxe - b * sce, 0.0) / (self.n - 2)  # the residuals' variance
    return a, float(np.sqrt(var * scc / det))

  def update(self, rate: np.ndarray, az: np.ndarray, rng: np.ndarray, v_ego: float, yaw: float | None) -> float | None:
    """One scan's unfolded detections; returns the orientation once decided (None before)."""
    if self.orientation is not None or yaw is None or v_ego < SIDE_V_MIN or abs(yaw) < SIDE_YAW_MIN:
      return self.orientation
    e = rate + v_ego * np.cos(az)  # m/s, ~0 for a standing object before the yaw's part
    aaz = np.abs(az)
    k = (np.abs(e) < SIDE_E_MAX) & (rng > SIDE_RANGE[0]) & (rng < SIDE_RANGE[1]) & (aaz > SIDE_AZ[0]) & (aaz < SIDE_AZ[1])
    m = int(k.sum())
    if not m:
      return None
    # exact lateral-geometry regressors: x = w * sin(az) (forward arm x_m) and c = w * cos(az) (lateral offset y_m)
    x = yaw * np.sin(az[k])
    c = yaw * np.cos(az[k])
    ek = e[k]
    self.s += (x @ x, x @ c, c @ c, x @ ek, c @ ek, ek @ ek)
    self.n += m
    if self.n >= SIDE_N_MIN and (f := self.fit()) is not None:
      a, se = f
      if se > 0 and abs(a) / se >= SIDE_Z_MIN and SIDE_SLOPE[0] <= abs(a) <= SIDE_SLOPE[1]:
        self.orientation, self.slope = float(np.sign(a)), float(a)
    return self.orientation


@dataclass
class Scan:
  """One scan's detections after the unfold, in the car frame (those the unfold left out are not in it)."""
  dt: float                      # s since the scan before it (from the scan index: longer after a dropped scan)
  d: np.ndarray                  # m ahead of the front of the car
  y: np.ndarray                  # m to the side, left is positive
  rate: np.ndarray               # m/s, the unfolded range rate (closing is negative)
  amplitude: np.ndarray | None   # dBsm, when the front end was asked for it


class RadarFrontEnd:
  """Radar-bus frames in, each scan's detections out: the part every user of this radar shares.

  # ---- plain-English guide ----
  # frame() takes every frame of the radar bus and says when one ended a scan (0x1A3). scan() then gives that scan's
  # detections: decoded from the frames that came since the last scan, the range rate unfolded, the side turned into
  # the car's left / right. It returns None, and the caller publishes no radar tracks, while
  #   - the car is in Reverse, the scan index stands still, or for SCAN_UNAVAILABLE_HOLD scans after that (unavailable);
  #   - the side isn't known: the platform isn't in KNOWN_ORIENTATION and this drive's check hasn't decided, or the
  #     check disagreed with the records (side_failed, for the rest of the drive).
  # It reads no CAN itself and imports nothing of openpilot: the caller passes the ego speed, the yaw rate and Reverse.
  # Two callers: CanFdRadar below (the lead tracks, in card) and BluePilot's radard (the in-lane nudge's side tracks).
  # ---------------------------------
  """
  def __init__(self, platform: str | None = None, amplitude: bool = False):
    self.platform = platform
    self.known = KNOWN_ORIENTATION.get(platform) if platform is not None else None  # the platform's orientation from Ford's records, if any
    self.orientation = self.known  # the sign of the side in use; None: not known (yet), or the check disagreed
    self.side = SideCheck()  # checks it on this drive
    self.side_failed = False  # the check disagreed with the records: no side for the rest of the drive
    dbc = DBCFile(RADAR.DELPHI_MRR_CANFD)
    self.scan_index_sig = dbc.msgs[HEADER_INFO].sigs["CAN_SCAN_INDEX"]  # 0x1A0's scan counter
    self.coverage_sig = dbc.msgs[HEADER_COVERAGE].sigs["CAN_DOPPLER_COVERAGE"]  # 0x1A3's span, m/s
    self.decoder = SlotDecoder()
    self.amplitude = amplitude  # also decode each detection's amplitude (the nudge's tools read it)
    self.raw = [bytes(FRAME_BYTES)] * N_FRAMES  # the latest bytes of each detection frame
    self.fresh = np.zeros(N_FRAMES, dtype=bool)  # which detection frames came since the last scan ended
    self.header_info = bytes(8)  # the latest 0x1A0
    self.coverage = bytes(8)  # the latest 0x1A3
    self.history: list = []  # the two previous scans: (scan index, rr, az, rng, span)
    self.prev_scan_index: int | None = None  # the previous scan's 16-bit CAN_SCAN_INDEX
    self.scan_freeze_cnt = 0  # scans in a row with the same CAN_SCAN_INDEX
    self.unavailable_hold = 0  # scans left of the hold after the index moved again
    self.unavailable = False  # Reverse, a scan index standing still, or the hold after it

  def frame(self, address: int, dat: bytes) -> bool:
    """One frame of the radar bus. True when it ended a scan (0x1A3: its slot frames and 0x1A0 came first)."""
    if DET_START <= address <= DET_END:  # a detection frame: keep its bytes
      self.raw[address - DET_START] = dat
      self.fresh[address - DET_START] = True
    elif address == HEADER_INFO:  # 0x1A0: keep it for the scan index
      self.header_info = dat
    elif address == HEADER_COVERAGE:  # 0x1A3: the scan is complete
      self.coverage = dat
      return True
    return False

  def scan_detections(self, coverage: bytes):
    """One scan's valid detections: (scan index, span m/s, each field's values for the slots used)."""
    scan_index = self.scan_index_sig.get_raw_value(self.header_info)
    span = self.coverage_sig.get_raw_value(coverage) * self.coverage_sig.factor + self.coverage_sig.offset
    buf = b"".join(dat.ljust(FRAME_BYTES, b"\x00")[:FRAME_BYTES] for dat in self.raw)  # 0x135 padded to 64 bytes
    fields = SCAN_FIELDS
    if self.amplitude:
      fields += ("CAN_DET_AMPLITUDE",)
    if DROP_AZ_QUALITY_LOW:
      fields += ("CAN_DET_AZ_QUALITY_LOW",)
    f = self.decoder.decode(np.frombuffer(buf, dtype=np.uint8).reshape(N_FRAMES, FRAME_BYTES), fields)
    # a slot of this scan (its frame came since the last scan ended), marked valid by the radar. Not the slots' own 2-bit
    # scan index: the 2024+ F-150's radar leaves it 0 (seen on a logged drive), while the 2021-23
    # F-150's and the Escape's count it with the header
    use = self.decoder.slot_exists & (f["CAN_DET_VALID_LEVEL"] == 1) & np.repeat(self.fresh, SLOTS)
    self.fresh[:] = False
    if DROP_AZ_QUALITY_LOW:  # off (see above)
      use &= f["CAN_DET_AZ_QUALITY_LOW"] == 0
    return scan_index, span, {k: a[use] for k, a in f.items()}

  def _check_reverse_or_frozen(self, scan_index: int, reverse: bool) -> bool:
    """Reverse, or a CAN_SCAN_INDEX that stands still: no detections are used, so none becomes a lead or biases the
    side check."""
    if self.prev_scan_index is not None and scan_index == self.prev_scan_index:  # the scan counter did not move:
      self.scan_freeze_cnt += 1
    else:  # it moved (or this is the first scan):
      self.scan_freeze_cnt = 0
    self.prev_scan_index = scan_index

    if self.scan_freeze_cnt >= SCAN_FREEZE_COUNT:  # standing still: the radar re-sends its last scan
      self.unavailable_hold = SCAN_UNAVAILABLE_HOLD  # ...and is held unavailable for a while after it moves again
      self.unavailable = True
    elif reverse:  # in Reverse: no detections from the first scan on
      self.unavailable = True
    elif self.unavailable_hold > 0:  # the hold after the index moved again
      self.unavailable_hold -= 1
      self.unavailable = True
    else:
      self.unavailable = False
    if self.unavailable:
      self.history.clear()  # nothing from before is paired with what comes after
    return self.unavailable

  def check_side(self, rate, az, rng, v_ego: float, yaw: float | None) -> None:
    """Feed the side check; act once it decides: the side is known from now on (a platform without a record), or it is
    dropped for the drive (it disagrees with Ford's records)."""
    if self.side.orientation is not None or self.side_failed:
      return
    found = self.side.update(rate, az, rng, v_ego, yaw)
    if found is None:
      return
    carlog.info({"event": "ford_canfd_radar_side", "platform": str(self.platform), "known": self.known, "found": found,
                 "slope_m": round(self.side.slope, 2), "detections": self.side.n})
    if self.known is None:  # learned
      self.orientation = found
    elif found != self.known:  # the records say otherwise: something isn't what they say
      carlog.error({"event": "ford_canfd_radar_side_mismatch", "platform": str(self.platform), "known": self.known, "found": found})
      self.side_failed = True
      self.orientation = None

  def scan(self, v_ego: float, yaw: float | None, reverse: bool) -> Scan | None:
    """The scan frame() just ended. v_ego m/s, yaw rad/s left-positive (None: not known), reverse: the car is in Reverse.
    None while unavailable or while the side isn't known (see the guide above)."""
    scan_index, span, f = self.scan_detections(self.coverage)
    if self._check_reverse_or_frozen(scan_index, reverse):
      return None
    rr, az, rng = f["CAN_DET_RANGE_RATE"], f["CAN_DET_AZIMUTH"], f["CAN_DET_RANGE"]  # m/s (folded), rad, m

    # the two previous scans, when they are the last ones (the scan index steps by one a scan)
    prev = prev2 = None
    dt, dt2 = DT_SCAN, 2 * DT_SCAN
    if self.history:
      d1 = (scan_index - self.history[-1][0]) & 0xFFFF  # scans since the last one kept
      if 0 < d1 < 4:  # recent enough to pair with:
        prev, dt = self.history[-1][1:], DT_SCAN * d1
        if len(self.history) > 1:
          d2 = (scan_index - self.history[-2][0]) & 0xFFFF
          if d1 < d2 < 6:
            prev2, dt2 = self.history[-2][1:], DT_SCAN * d2
    if span > 1:  # a real span: undo the fold
      rate, how = unfold3(rr, az, rng, span, v_ego, prev, dt, prev2, dt2)
    else:  # no span in 0x1A3 (not seen on the logs): take the rates as sent
      rate, how = rr, np.zeros(len(rr), dtype=np.int8)
    self.history = (self.history + [(scan_index, rr, az, rng, span)])[-2:]

    keep = how != 2  # detections the unfold left out are not used
    az_k, rng_k, rate_k = az[keep], rng[keep], rate[keep]
    self.check_side(rate_k, az_k, rng_k, v_ego, yaw)  # the side, from this drive's turns, until it is decided
    if self.orientation is None:  # not known: no detections go out
      return None
    amplitude = f["CAN_DET_AMPLITUDE"][keep] if self.amplitude else None
    return Scan(dt=dt,
                d=np.cos(az_k) * rng_k,  # m from the front of the car
                y=-self.orientation * np.sin(az_k) * rng_k,  # m, in the car frame's y axis, left is positive
                rate=rate_k, amplitude=amplitude)


class CanFdRadar:
  """The interface's work for this radar; radar_interface.py RadarInterface.update hands it every CAN batch."""
  def __init__(self, CP: structs.CarParams):
    can = CanBus(CP)
    self.bus = can.radar  # bus 1 (with the harness offset)
    self.front = RadarFrontEnd(CP.carFingerprint)  # the scans: decoded, unfolded, with the side (shared with the nudge)
    self.steer_assist = SteerAssistRadar()  # 0x3D7 as one track, while the side isn't known
    self.steer_assist_pts: dict = {}
    # the headers through comma's parser for its timeout and validity checks (canError); the slots are decoded by front
    self.rcp = CANParser(RADAR.DELPHI_MRR_CANFD, [("MRR_Header_InformationDetections", 20), ("MRR_Header_SensorCoverage", 20)], can.radar)
    # vEgo for the unfold and the creep gate (the interface sees only CAN): the ABS's speed, BrakeSysFeatures 0x415, as
    # carstate.py reads it; the compensated yaw 0x077 (0x091 before its first sample); Reverse from 0x05A / 0x176; and
    # the camera's 0x3D7 object. Kept as bytes by the frame loop below and decoded only at a scan: a comma parser for
    # each would walk every frame of every 10 ms batch again
    self.main_bus, self.camera_bus = can.main, can.camera
    pt = DBCFile("ford_lincoln_base_pt")
    self.speed_sig = pt.msgs[SPEED_ADDR].sigs["Veh_V_ActlBrk"]
    self.yaw_comp_sig = pt.msgs[YAW_COMP_ADDR].sigs["VehYawComp_W_Actl"]  # 0x077, deg/s, the ABS's compensated yaw
    self.yaw_sig = pt.msgs[YAW_ADDR].sigs["VehYaw_W_Actl"]  # 0x091, rad/s
    self.gear_sig = pt.msgs[GEAR_ADDR].sigs["TrnRng_D_RqGsm"]  # 0x05A, the shifter's position
    self.gear_fallback_sig = pt.msgs[GEAR_FALLBACK_ADDR].sigs["TrnRng_D_Rq"]  # 0x176, the PCM's
    cam = pt.msgs[STEER_ASSIST_DATA_ADDR].sigs
    self.cam_sigs = (cam["CmbbObjConfdnc_D_Stat"], cam["CmbbObjDistLong_L_Actl"], cam["CmbbObjDistLat_L_Actl"])
    self.cam_all_sigs = {name: cam[name] for name in ("CmbbObjConfdnc_D_Stat", "CmbbObjDistLong_L_Actl", "CmbbObjDistLat_L_Actl",
                                                       "CmbbObjRelLong_V_Actl")}
    self.speed_raw: bytes | None = None  # the latest 0x415
    self.yaw_comp_raw: bytes | None = None  # the latest 0x077
    self.yaw_raw: bytes | None = None  # the latest 0x091
    self.gear_raw: bytes | None = None  # the latest 0x05A
    self.gear_fallback_raw: bytes | None = None  # the latest 0x176
    self.camera_raw: bytes | None = None  # the latest 0x3D7
    self.camera_ts: int | None = None  # ns, when it came
    self.last_ts: int = 0  # ns, the latest CAN batch's time
    self.tracker = ObjectTracker()
    self.result = None  # the last scan's (trackId, dRel, yRel, vRel)
    self.seen_scan = False  # a scan has ended since car start
    self.no_scan_updates = 0  # update() calls in a row in which no scan ended

  # the front end's state, under the names this class had before the split
  @property
  def orientation(self) -> float | None:
    return self.front.orientation

  @property
  def known(self) -> float | None:
    return self.front.known

  @property
  def side(self) -> SideCheck:
    return self.front.side

  @property
  def side_failed(self) -> bool:
    return self.front.side_failed

  @property
  def radar_unavailable(self) -> bool:
    return self.front.unavailable

  def update(self, can_packets) -> structs.RadarDataT | None:
    if can_packets and not isinstance(can_packets[0], list | tuple):  # one packet, as CANParser.update also takes
      can_packets = [can_packets]
    scans = 0
    for ts, frames in can_packets:
      self.last_ts = ts  # ns, the clock 0x3D7's age is measured on
      for address, dat, src in frames:
        if src != self.bus:  # not the radar bus:
          if src == self.main_bus and address == SPEED_ADDR:  # ...the ABS's speed: keep it
            self.speed_raw = dat
          elif src == self.main_bus and address == YAW_COMP_ADDR:  # ...the compensated yaw rate, for the side check
            self.yaw_comp_raw = dat
          elif src == self.main_bus and address == YAW_ADDR:  # ...the yaw rate before 0x077's first sample
            self.yaw_raw = dat
          elif src == self.main_bus and address == GEAR_ADDR:  # ...the shifter's position
            self.gear_raw = dat
          elif src == self.main_bus and address == GEAR_FALLBACK_ADDR:  # ...the PCM's, before 0x05A has come
            self.gear_fallback_raw = dat
          elif src == self.camera_bus and address == STEER_ASSIST_DATA_ADDR:  # ...the camera's object: keep it
            self.camera_raw = dat
            self.camera_ts = ts
          continue
        if self.front.frame(address, dat):  # a radar frame; 0x1A3 ended a scan
          self._scan()
          scans += 1
    self.rcp.update(can_packets)  # comma's timeout checks on the headers
    can_valid = self.rcp.can_valid  # read once an update (reading it counts the invalid ones)
    if scans:
      self.seen_scan = True
      self.no_scan_updates = 0
    else:  # no scan ended in this batch:
      self.no_scan_updates += 1
      # nothing to publish (card publishes radarTracks only on a scan) while the headers are valid, or before the
      # first scan of a car start
      if can_valid or (not self.seen_scan and self.no_scan_updates < CAN_ERROR_STARTUP_UPDATES):
        return None
      ret = structs.RadarData()
      ret.errors.canError = True  # the headers timed out and no scan comes at all: radard reports it
      return ret

    ret = structs.RadarData()
    if not can_valid:  # a header timed out or is invalid:
      ret.errors.canError = True  # ...radard reports it
    if self.front.unavailable:  # Reverse, a scan index standing still, or the hold after it: no tracks
      ret.errors.radarUnavailableTemporary = True
      return ret
    if self.front.orientation is None or self.result is None:  # the side isn't known (yet): the camera's 0x3D7 object, as with the setting off
      ret.points = self.camera_track()
      return ret
    ids, d, y, v = self.gate(*self.result)
    points = ret.init("points", len(ids))  # one radar point per group
    for i in range(len(ids)):
      p = points[i]
      p.trackId = int(ids[i])
      p.dRel = float(d[i])  # m from the front of the car
      p.yRel = float(y[i])  # m, left is positive
      p.vRel = float(v[i])  # m/s, closing is negative
    return ret

  @staticmethod
  def _value(sig, dat: bytes) -> float:
    """One signal of a frame's bytes, in physical units (as comma's parser decodes it)."""
    raw = sig.get_raw_value(dat)
    if sig.is_signed:
      raw -= ((raw >> (sig.size - 1)) & 0x1) * (1 << sig.size)
    return raw * sig.factor + sig.offset

  def v_ego(self) -> float:
    """m/s, the ABS's latest speed (0 before the first 0x415)."""
    return self._value(self.speed_sig, self.speed_raw) * CV.KPH_TO_MS if self.speed_raw is not None else 0.0

  def yaw_rate(self) -> float | None:
    """rad/s, left-positive: the ABS's compensated 0x077 (VehYawComp_W_Actl), or 0x091 before its first sample."""
    if self.yaw_comp_raw is not None:  # 0x077 came: use it unless it is the power-up pattern
      deg_s = self._value(self.yaw_comp_sig, self.yaw_comp_raw)
      if deg_s < YAW_COMP_NO_SAMPLE:
        return deg_s * CV.DEG_TO_RAD
    return self._value(self.yaw_sig, self.yaw_raw) if self.yaw_raw is not None else None

  def in_reverse(self) -> bool:
    """The car is in Reverse (0x05A TrnRng_D_RqGsm, or 0x176 TrnRng_D_Rq before 0x05A has come)."""
    if self.gear_raw is not None:
      return int(self._value(self.gear_sig, self.gear_raw)) == GEAR_REVERSE
    if self.gear_fallback_raw is not None:
      return int(self._value(self.gear_fallback_sig, self.gear_fallback_raw)) == GEAR_REVERSE
    return False

  def _reset_tracking(self) -> None:
    """Drop the tracks while the radar is unavailable. trackIds are never reused."""
    next_id = self.tracker.next_id
    self.tracker = ObjectTracker()
    self.tracker.next_id = next_id
    self.result = None
    self.steer_assist_pts.clear()

  def camera_fresh(self) -> bool:
    """The latest 0x3D7 came within CAMERA_TIMEOUT_NS of the latest CAN batch."""
    if self.camera_raw is None or self.camera_ts is None:
      return False
    return 0 <= (self.last_ts - self.camera_ts) <= CAMERA_TIMEOUT_NS

  def camera_track(self) -> list:
    """The camera's 0x3D7 object as radar_ext.py's one track (radar_interface.py's STEER_ASSIST_DATA path)."""
    if not self.camera_fresh():  # a 0x3D7 that stopped coming is not published
      self.steer_assist_pts.clear()
      return []
    assert self.camera_raw is not None
    self.steer_assist.update({name: self._value(sig, self.camera_raw) for name, sig in self.cam_all_sigs.items()},
                             self.steer_assist_pts)
    return list(self.steer_assist_pts.values())

  def _side_changed(self, before: float | None) -> None:
    """What this class does when the front end's side changed: learned (the radar's tracks from now on, with ids after
    0x3D7's), or dropped for the drive (0x3D7 again)."""
    now = self.front.orientation
    if now == before:
      return
    if now is not None:  # learned
      self.tracker.next_id = max(self.tracker.next_id, self.steer_assist.track_id + 1)
    else:  # the check disagreed with Ford's records
      self.steer_assist_pts.clear()

  def check_side(self, rate, az, rng, v_ego) -> None:
    """Feed the side check with this class's yaw rate (the front end does it on every scan)."""
    before = self.front.orientation
    self.front.check_side(rate, az, rng, v_ego, self.yaw_rate())
    self._side_changed(before)

  def camera_object(self) -> tuple[float, float] | None:
    """The camera's 0x3D7 object (distance m, side m, left positive), or None when it reports none or stopped coming."""
    if not self.camera_fresh():
      return None
    assert self.camera_raw is not None
    conf, dist, lat = (self._value(sig, self.camera_raw) for sig in self.cam_sigs)
    return (dist, lat) if conf > 0 else None

  def gate(self, ids, d, y, v):
    """The creep gate (see CREEP_GATE): drop the tracks radard's low-speed override could take as a lead on their own,
    unless the camera's object is there too."""
    if not CREEP_GATE or self.v_ego() >= V_EGO_STATIONARY:  # off, or not at creep speed: every track goes out
      return ids, d, y, v
    in_box = (d > CREEP_BOX_D[0]) & (d < CREEP_BOX_D[1]) & (np.abs(y) < CREEP_BOX_Y)
    cam = self.camera_object()
    if cam is not None:  # the camera has an object: keep the tracks near it
      near_cam = np.hypot(d - cam[0], y - cam[1]) < CREEP_AGREE
    else:  # no object: none is backed
      near_cam = np.zeros(len(d), dtype=bool)
    out = ~in_box | near_cam
    return ids[out], d[out], y[out], v[out]

  def _scan(self) -> None:
    """The scan the front end just completed, into the tracker."""
    before = self.front.orientation
    scan = self.front.scan(self.v_ego(), self.yaw_rate(), self.in_reverse())
    self._side_changed(before)
    if self.front.unavailable:  # Reverse or a frozen scan index: no tracks carry over
      self._reset_tracking()
      return
    if scan is None:  # the side isn't known: no tracks (update publishes 0x3D7)
      return
    self.result = self.tracker.update(scan.d, scan.y, scan.rate, dt=scan.dt)  # dt: the prediction spans a dropped scan
