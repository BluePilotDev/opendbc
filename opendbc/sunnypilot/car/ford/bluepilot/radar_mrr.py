"""
BluePilot: Classic CAN Delphi MRR 16.67 Hz scan-pair tracking and long-vehicle merge.

# ---- plain-English guide ----
# Ford's Classic CAN Delphi MRR (FORD_CADS.dbc: 0x120-0x15F detections, 0x170 MRR_Header_InformationDetections,
# 0x174 MRR_Header_SensorCoverage) runs at 33.33 Hz (30 ms per scan) cycling through four scan modes (CAN_SCAN_INDEX
# mod 4):
#   - 0: short range (42 m, Doppler +-71 m/s)
#   - 1: long range  (164 m, Doppler +-71 m/s)
#   - 2: short range (45 m, Doppler +-60 m/s)
#   - 3: long range  (175 m, Doppler +-60 m/s)
#
# Upstream opendbc drops scans 0 and 1 and publishes only on scan 3 (8.33 Hz, 120 ms period — just 4% above radard's
# 8 Hz floor) using centroid clustering with no velocity prediction, no M-of-N confirmation, and no coasting.
#
# This module pairs every short-range scan with its immediately following long-range scan — (0, 1) and (2, 3) —
# publishing at 16.67 Hz (60 ms period, cutting cut-in latency by 60 ms with >2x margin over radard's 8 Hz floor),
# tracks objects with M-of-N confirmation and coasting so multi-return vehicles stay on one stable trackId through
# brief dropouts, and merges moving in-lane multi-reflections up to 9.0 m apart (semi-trucks) to the safer near edge.
#
# Called from opendbc/car/ford/radar_interface.py RadarInterface._update_delphi_mrr.
# ---------------------------------
"""
import numpy as np

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import DBC, RADAR

DELPHI_MRR_SCAN_DT = 0.03        # s, single scan period at 33.33 Hz (MRR_Header_SensorCoverage, 0x174)
DELPHI_MRR_PAIR_DT = 0.06        # s, (0, 1) / (2, 3) scan-pair publish period at 16.67 Hz
DELPHI_MRR_MAX_DELTA_SCANS = 8   # scans (0.24 s), cap on predicted gap across dropped pairs
DELPHI_MRR_CONFIRM = 3           # scan pairs (0.18 s at 16.67 Hz) required to confirm a new track
DELPHI_MRR_CONFIRM_OF = 4        # scan-pair window (0.24 s) to reach DELPHI_MRR_CONFIRM hits
DELPHI_MRR_COAST = 5             # scan pairs (0.30 s at 16.67 Hz) a confirmed track coasts through dropouts
DELPHI_MRR_SPEED_MAX_AGE_NS = 200_000_000  # ns (0.20 s): max BrakeSysFeatures (0x415) age for moving long-vehicle merge


def _measure(label: np.ndarray, d: np.ndarray, y: np.ndarray, v: np.ndarray, m: int):
  """Per label 0..m-1: whether it has detections, their nearest range (m), mean side (m) and median speed (m/s)."""
  c = np.bincount(label, minlength=m)
  seen = c > 0
  if not len(label):
    return seen, np.full(m, np.inf), np.zeros(m), np.zeros(m)
  start = np.cumsum(c) - c
  last = len(label) - 1
  near = np.where(seen, d[np.lexsort((d, label))][np.minimum(start, last)], np.inf)
  mean_y = np.bincount(label, y, minlength=m) / np.maximum(c, 1)
  vs = v[np.lexsort((v, label))]
  med = (vs[np.clip(start + (c - 1) // 2, 0, last)] + vs[np.clip(start + c // 2, 0, last)]) / 2
  return seen, near, mean_y, np.where(seen, med, 0.0)


class ClassicMrrObjectTracker:
  """Vectorized multi-target tracker for Classic CAN Delphi MRR at 16.67 Hz with long-vehicle merge.

  Each scan pair:
    1. Predict each track forward by vRel * dt.
    2. Gate detections into each track's asymmetric (GD_NEAR, GD_FAR, GY, GV) window.
    3. Update tracks toward nearest dRel, mean yRel, and median vRel via first-order alpha filters.
    4. Seed new tentative tracks from remaining detections, nearest first.
    5. Confirm tracks with CONFIRM hits inside CONFIRM_OF pairs; coast confirmed tracks up to COAST pairs.
    6. Merge duplicate tracks within one car (MERGE_D) or moving in-lane long-vehicle reflections up to LONG_MERGE_D
       (9.0 m) when ego speed confirms ground motion (> 5 m/s), adopting the nearer confirmed edge without trackId flips.
  """
  GD_NEAR, GD_FAR, GY, GV = 2.0, 5.0, 2.0, 2.0
  KD, KY, KV = 0.6, 0.25, 0.5
  CONFIRM, CONFIRM_OF, COAST = DELPHI_MRR_CONFIRM, DELPHI_MRR_CONFIRM_OF, DELPHI_MRR_COAST
  MERGE_D, MERGE_Y, MERGE_Y_PER_M, MERGE_V = 4.5, 2.0, 0.015, 1.5
  # Semi-truck / multi-reflection merge: merge in-lane moving reflections 4.5-9.0 m apart on one long vehicle
  # (keeps separate passenger cars >= 10 m apart and stopped queues below 5 m/s distinct)
  LONG_MERGE_D, LONG_MERGE_Y, LONG_MERGE_V, LONG_MERGE_V_ABS = 9.0, 1.0, 1.0, 5.0

  def __init__(self):
    self.d = np.zeros(0)  # m, each track's near edge from front of car
    self.y = np.zeros(0)  # m, lateral position, left positive
    self.v = np.zeros(0)  # m/s, relative speed, closing negative
    self.ids = np.zeros(0, dtype=np.int64)
    self.age = np.zeros(0, dtype=np.int64)
    self.hits = np.zeros(0, dtype=np.int64)
    self.miss = np.zeros(0, dtype=np.int64)
    self.next_id = 0

  def _cost(self, dd: np.ndarray, yy: np.ndarray, vv: np.ndarray,
            td: np.ndarray, ty: np.ndarray, tv: np.ndarray) -> np.ndarray:
    """(detections, tracks): normalized fit cost inside each track's window, inf outside."""
    rd = dd[:, None] - td[None, :]
    dy = yy[:, None] - ty[None, :]
    dv = vv[:, None] - tv[None, :]
    inside = (rd > -self.GD_NEAR) & (rd < self.GD_FAR) & (np.abs(dy) < self.GY) & (np.abs(dv) < self.GV)
    cost = (np.maximum(rd, 0) / self.GD_FAR + np.maximum(-rd, 0) / self.GD_NEAR) ** 2 + (dy / self.GY) ** 2 + (dv / self.GV) ** 2
    return np.where(inside, cost, np.inf)

  def update(self, d: np.ndarray, y: np.ndarray, v: np.ndarray,
             dt: float = DELPHI_MRR_PAIR_DT, v_ego: float | None = None):
    """One scan pair's detections in; (trackId, dRel m, yRel m, vRel m/s) of confirmed tracks out."""
    n, m = len(d), len(self.d)
    self.d = self.d + self.v * dt
    self.age += 1

    track_of = np.full(n, -1)
    if n and m:
      cost = self._cost(d, y, v, self.d, self.y, self.v)
      best = np.argmin(cost, axis=1)
      fits = np.isfinite(cost[np.arange(n), best])
      track_of[fits] = best[fits]

    has = track_of >= 0
    seen, zd, zy, zv = _measure(track_of[has], d[has], y[has], v[has], m)
    self.d = np.where(seen, self.d + self.KD * (np.where(seen, zd, 0.0) - self.d), self.d)
    self.y = np.where(seen, self.y + self.KY * (zy - self.y), self.y)
    self.v = np.where(seen, self.v + self.KV * (zv - self.v), self.v)
    self.hits += seen
    self.miss = np.where(seen, 0, self.miss + 1)

    free = np.where(track_of < 0)[0]
    free = free[np.argsort(d[free], kind="stable")]
    fd, fy, fv = d[free], y[free], v[free]
    fits = np.isfinite(self._cost(fd, fy, fv, fd, fy, fv))
    seed_of = np.full(len(free), -1)
    k = 0
    for i in range(len(free)):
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
      self.miss = np.concatenate((self.miss, ones - 1))

    # Confirmed tracks coast COAST pairs; tentative tracks expire once age reaches CONFIRM_OF unconfirmed
    confirmed = self.hits >= self.CONFIRM
    keep = np.where(confirmed, self.miss <= self.COAST, self.age < self.CONFIRM_OF)

    # Merge duplicate tracks: confirmed beats tentative and oldest trackId survives
    order = np.where(keep)[0]
    order = order[np.lexsort((self.ids[order], self.hits[order] < self.CONFIRM))]
    dd, oy, ov = self.d[order], self.y[order], self.v[order]
    same = (np.abs(dd[:, None] - dd[None, :]) < self.MERGE_D) & (np.abs(ov[:, None] - ov[None, :]) < self.MERGE_V) & \
           (np.abs(oy[:, None] - oy[None, :]) < self.MERGE_Y + self.MERGE_Y_PER_M * dd[:, None])
    long_same = np.zeros_like(same)
    if v_ego is not None and len(order) > 1:
      v_abs = v_ego + ov
      moving = (v_abs[:, None] > self.LONG_MERGE_V_ABS) & (v_abs[None, :] > self.LONG_MERGE_V_ABS)
      # Wait until a younger nearer reflection confirms before merging so a single-scan blip never pulls d forward
      younger_ready = (self.hits[order][None, :] >= self.CONFIRM) | (dd[None, :] >= dd[:, None])
      long_same = moving & younger_ready & \
                  (np.abs(dd[:, None] - dd[None, :]) < self.LONG_MERGE_D) & \
                  (np.abs(oy[:, None] - oy[None, :]) < self.LONG_MERGE_Y) & \
                  (np.abs(ov[:, None] - ov[None, :]) < self.LONG_MERGE_V)
    same = np.triu(same | long_same, 1)
    long_same = np.triu(long_same, 1)
    for a in np.where(same.any(axis=1))[0]:
      if keep[order[a]]:
        keep[order[same[a]]] = False
        nearer_long = long_same[a] & (self.hits[order] >= self.CONFIRM)
        if nearer_long.any():
          self.d[order[a]] = min(float(self.d[order[a]]), float(dd[nearer_long].min()))
    for name in ("d", "y", "v", "ids", "age", "hits", "miss"):
      setattr(self, name, getattr(self, name)[keep])

    pub = self.hits >= self.CONFIRM
    return self.ids[pub], self.d[pub], self.y[pub], self.v[pub]


class DelphiMrrCanParser(CANParser):
  """CANParser for Classic CAN Delphi MRR that also taps optional BrakeSysFeatures (0x415) on main bus for ego speed."""
  def __init__(self, CP, messages: list[tuple[str | int, float]]):
    super().__init__(RADAR.DELPHI_MRR, messages, CanBus(CP).radar)
    self._pt_rcp = CANParser(DBC[CP.carFingerprint][Bus.pt], [("BrakeSysFeatures", float("nan"))], CanBus(CP).main)
    self._latest_ts = 0
    self.v_ego: float | None = None

  def update(self, strings, sendcan: bool = False):
    if strings and not isinstance(strings[0], (list, tuple)):
      strings = [strings]
    self._pt_rcp.update(strings)
    updated = super().update(strings, sendcan=sendcan)
    if strings:
      self._latest_ts = max(self._latest_ts, max(int(t) for t, _ in strings))
    ts_speed = int(self._pt_rcp.ts_nanos["BrakeSysFeatures"]["Veh_V_ActlBrk"])
    qf = int(self._pt_rcp.vl["BrakeSysFeatures"]["VehVActlBrk_D_Qf"])
    fresh = ts_speed > 0 and (self._latest_ts == 0 or (self._latest_ts - ts_speed) <= DELPHI_MRR_SPEED_MAX_AGE_NS)
    if fresh and qf == 3:
      self.v_ego = float(self._pt_rcp.vl["BrakeSysFeatures"]["Veh_V_ActlBrk"] * CV.KPH_TO_MS)
    else:
      self.v_ego = None
    return updated


def create_delphi_mrr_radar_can_parser(CP, msg_count: int) -> CANParser:
  """Build the Classic CAN Delphi MRR parser with optional main-bus ego speed for long-vehicle merge."""
  messages: list[tuple[str | int, float]] = [
    ("MRR_Header_InformationDetections", 33),
    ("MRR_Header_SensorCoverage", 33),
  ]
  for i in range(1, msg_count + 1):
    messages.append((f"MRR_Detection_{i:03d}", 33))
  return DelphiMrrCanParser(CP, messages)


class DelphiMrrTracker:
  """Accumulates (0, 1) and (2, 3) Classic CAN Delphi MRR scan pairs and runs ClassicMrrObjectTracker at 16.67 Hz."""
  def __init__(self):
    self.tracker = ClassicMrrObjectTracker()
    self._short_detections: list[tuple[float, float, float]] = []
    self._short_scan_full: int | None = None
    self._last_pub_scan_full: int | None = None

  def reset(self) -> None:
    """Clear in-flight tracks and pair buffers on radar freeze or unavailable hold, keeping trackIds monotonic."""
    next_id = self.tracker.next_id
    self.tracker = ClassicMrrObjectTracker()
    self.tracker.next_id = next_id
    self._short_detections.clear()
    self._short_scan_full = None
    self._last_pub_scan_full = None

  def update(self, scan_full: int, detections: list[tuple[float, float, float]],
             pts: dict[int, structs.RadarData.RadarPoint], v_ego: float | None = None) -> bool:
    """Feed one Classic CAN Delphi MRR scan's (dRel m, yRel m, vRel m/s) detections.

    Short-range scans (mod 4 in (0, 2)) buffer their detections and return False. Long-range scans (mod 4 in (1, 3))
    combine with the immediately preceding short-range scan, advance ClassicMrrObjectTracker by the elapsed scan
    interval, update pts in place, and return True (16.67 Hz).
    """
    scan_mod = scan_full & 0b11
    if scan_mod in (0, 2):
      self._short_detections = list(detections)
      self._short_scan_full = scan_full
      return False

    if self._short_scan_full is not None and ((scan_full - self._short_scan_full) & 0xFFFF) == 1:
      combined = self._short_detections + detections
    else:
      combined = detections
    self._short_detections = []
    self._short_scan_full = None

    dt = DELPHI_MRR_PAIR_DT
    if self._last_pub_scan_full is not None:
      delta = (scan_full - self._last_pub_scan_full) & 0xFFFF
      if 0 < delta <= DELPHI_MRR_MAX_DELTA_SCANS:
        dt = DELPHI_MRR_SCAN_DT * delta
    self._last_pub_scan_full = scan_full

    if combined:
      arr = np.asarray(combined, dtype=np.float64)
      d, y, v = arr[:, 0], arr[:, 1], arr[:, 2]
    else:
      empty = np.zeros(0, dtype=np.float64)
      d = y = v = empty

    ids, td, ty, tv = self.tracker.update(d, y, v, dt=dt, v_ego=v_ego)

    for idx in range(len(ids)):
      if idx not in pts:
        pts[idx] = structs.RadarData.RadarPoint()
      pts[idx].trackId = int(ids[idx])
      pts[idx].dRel = float(td[idx])
      pts[idx].yRel = float(ty[idx])
      pts[idx].vRel = float(tv[idx])

    for idx in range(len(ids), len(pts)):
      del pts[idx]

    return True
