"""BluePilot: the CAN FD front radar's own detections as radar tracks (sunnypilot/car/ford/bluepilot/radar_canfd.py).

data/canfd_radar_scans.npz holds 60 logged scans (3 s) of a 2021 F-150 at 23 m/s: the CAN batches card would hand the
interface (only the frames it reads), each scan's detections decoded with comma's CANParser on the DBC, and the
unfolding a reference (per-detection) unfold3 gives them."""
import math
import os
import unittest
import unittest.mock

import numpy as np

from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.radar_interface import RadarInterface
from opendbc.car.ford.values import CAR, RADAR, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot import radar_canfd as rc
from opendbc.sunnypilot.car.interfaces import setup_interfaces

DATA = os.path.join(os.path.dirname(__file__), "data", "canfd_radar_scans.npz")
SLOTS = [(i, k) for i in range(1, 23) for k in range(1, (2 if i == 22 else 6) + 1)]


def load():
  z = np.load(DATA)
  batches = [[] for _ in range(int(z["batch"].max()) + 1)]
  for b, src, addr, n, dat in zip(z["batch"], z["src"], z["address"], z["length"], z["data"], strict=True):
    batches[b].append((int(addr), bytes(dat[:n]), int(src)))
  packets = [(int(1e9 + i * 1e7), frames) for i, frames in enumerate(batches)]
  return z, packets


PACKER = CANPacker("ford_lincoln_base_pt")


def feed_speed_and_camera(radar, v_ego, cam_conf=0, cam_d=0.0, cam_y=0.0):
  """Hand the interface a 0x415 at v_ego m/s and a camera 0x3D7 object, as packed frames in one CAN batch."""
  speed = PACKER.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": v_ego * 3.6})
  cam = PACKER.make_can_msg("Steer_Assist_Data", 2, {"CmbbObjConfdnc_D_Stat": cam_conf, "CmbbObjDistLong_L_Actl": cam_d,
                                                     "CmbbObjDistLat_L_Actl": cam_y})
  radar.update([(0, [speed, cam])])


CANFD_PLATFORMS = [p for p in CAR if p.config.flags & FordFlags.CANFD]
CAN_PLATFORMS = [p for p in CAR if not p.config.flags & FordFlags.CANFD]


def feed_yaw(radar, yaw):
  """Hand the interface a 0x091 at yaw rad/s (left-positive)."""
  radar.update([(0, [PACKER.make_can_msg("Yaw_Data_FD1", 0, {"VehYaw_W_Actl": yaw})])])


def feed_yaw_comp(radar, yaw_deg_s, ts=0):
  """Hand the interface a BrakeSnData_3 (0x077) at yaw_deg_s deg/s (left-positive)."""
  radar.update([(ts, [PACKER.make_can_msg("BrakeSnData_3", 0, {"VehYawComp_W_Actl": yaw_deg_s})])])


def feed_gear(radar, gear_val, ts=0, fallback=False):
  """Hand the interface a main-bus gear frame (0x05A TrnRng_D_RqGsm or 0x176 TrnRng_D_Rq; 1 = Reverse, 3 = Drive)."""
  msg = (PACKER.make_can_msg("PowertrainData_10", 0, {"TrnRng_D_Rq": gear_val}) if fallback
         else PACKER.make_can_msg("Gear_Shift_by_Wire_FD1", 0, {"TrnRng_D_RqGsm": gear_val}))
  radar.update([(ts, [msg])])


def standing_scan(orientation, v_ego, yaw, x_m=4.0, n=40, seed=0):
  """One scan of standing objects as the radar sees them while turning (see radar_canfd.py SIDE_*): raw azimuths,
  ranges and unfolded range rates for a radar x_m ahead of the turning center."""
  rng = np.random.default_rng(seed)
  az = rng.uniform(-0.6, 0.6, n)
  r = rng.uniform(8.0, 70.0, n)
  rate = -v_ego * np.cos(az) + orientation * x_m * yaw * np.sin(az) + rng.normal(0.0, 0.1, n)
  return rate, az, r


def radar_fingerprint(radar=True):
  fingerprint = gen_empty_fingerprint()
  fingerprint[0] = {0x415: 8}
  if radar:
    fingerprint[1] = {0x120: 64, 0x135: 24, 0x1A0: 8, 0x1A3: 8}
  return fingerprint


def car_start(platform, setting, radar=True):
  """CP, CP_SP and the RadarInterface as card builds them at car start."""
  fingerprint = radar_fingerprint(radar)
  CP = CarInterface.get_params(platform, fingerprint, [], False, False, False)
  CP_SP = CarInterface.get_params_sp(CP, platform, fingerprint, [], False, False, False)
  setup_interfaces(CarInterface, CP, CP_SP, [{rc.STARTUP_PARAM: setting}])
  return CP, CP_SP, RadarInterface(CP, CP_SP)


class TestDecode(unittest.TestCase):
  def test_slots_against_comma_parser(self):
    """Every field of every slot of every logged scan: the vectorized decode against comma's CANParser on the DBC."""
    _, packets = load()
    radar = rc.CanFdRadar(CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14))
    cp = CANParser(RADAR.DELPHI_MRR_CANFD, [(f"MRR_Detection_{i:03d}", 20) for i in range(1, 23)], 1)
    scans = 0
    for pkt in packets:
      cp.update([pkt])
      if not any(addr == rc.HEADER_COVERAGE for addr, _, _ in pkt[1]):
        for addr, dat, src in pkt[1]:
          if src == 1 and rc.DET_START <= addr <= rc.DET_END:
            radar.front.raw[addr - rc.DET_START] = dat
        continue
      for addr, dat, src in pkt[1]:
        if src == 1 and rc.DET_START <= addr <= rc.DET_END:
          radar.front.raw[addr - rc.DET_START] = dat
      buf = b"".join(d.ljust(64, b"\x00") for d in radar.front.raw)
      f = radar.front.decoder.decode(np.frombuffer(buf, dtype=np.uint8).reshape(rc.N_FRAMES, rc.FRAME_BYTES))
      for field in rc.FIELDS:
        for i, k in SLOTS:
          self.assertAlmostEqual(f[field][(i - 1) * rc.SLOTS + k - 1], cp.vl[f"MRR_Detection_{i:03d}"][f"{field}_{i:02d}_{k:02d}"],
                                 places=9, msg=f"{field} slot {i}/{k}")
      scans += 1
    self.assertEqual(scans, 60)

  def test_one_logged_slot(self):
    """The first slot of the first logged 0x120, field by field (its bytes decoded by hand from the DBC's layout)."""
    z, _ = load()
    first = np.where(z["address"] == 0x120)[0][0]
    frames = np.zeros((rc.N_FRAMES, rc.FRAME_BYTES), dtype=np.uint8)
    frames[0] = z["data"][first]
    f = rc.SlotDecoder().decode(frames)
    b = [int(x) for x in z["data"][first][:9]]
    self.assertEqual(f["CAN_DET_VALID_LEVEL"][0], b[0] & 1)
    self.assertEqual(f["CAN_DET_AMPLITUDE"][0], (b[0] >> 1) - 64)
    self.assertEqual(f["CAN_DET_RANGE_RATE"][0], (((b[1] << 6) | (b[2] >> 2)) * 0.015625) - 128)
    self.assertEqual(f["CAN_SCAN_INDEX_2LSB"][0], b[2] & 3)
    self.assertEqual(f["CAN_DET_RANGE"][0], ((b[3] << 6) | (b[4] >> 2)) * 0.015625)
    self.assertEqual(f["CAN_DET_CONFID_AZIMUTH"][0], b[4] & 3)
    self.assertAlmostEqual(f["CAN_DET_AZIMUTH"][0], ((b[5] << 6) | (b[6] >> 2)) * 0.0003834 - 3.1416, places=9)
    self.assertEqual(f["CAN_DET_SUPER_RES_TARGET"][0], b[6] & 1)
    self.assertEqual(f["CAN_DET_AZ_QUALITY_LOW"][0], b[7] & 1)
    self.assertEqual(f["CAN_DET_SECOND_PASS"][0], b[8] & 1)

  def test_0x135_has_two_slots(self):
    frames = np.full((rc.N_FRAMES, rc.FRAME_BYTES), 0xFF, dtype=np.uint8)
    decoder = rc.SlotDecoder()
    self.assertEqual(int(decoder.slot_exists.sum()), 21 * 6 + 2)
    self.assertFalse(decoder.slot_exists[(rc.N_FRAMES - 1) * rc.SLOTS + 2:].any())
    self.assertEqual(len(decoder.decode(frames)["CAN_DET_RANGE"]), rc.N_FRAMES * rc.SLOTS)


class TestUnfold(unittest.TestCase):
  def test_against_unfold_py_on_logged_scans(self):
    """The vectorized unfold3, given each logged scan and the two before it, equals the reference unfold3's result exactly."""
    z, _ = load()
    det, exp = z["detections"], z["expected"]
    history = []
    folded = 0
    for si, span, v_ego, off, n, _ in z["scans"]:
      si, off, n = int(si), int(off), int(n)
      rr, az, rng = det[off:off + n, 0], det[off:off + n, 1], det[off:off + n, 2]
      prev = prev2 = None
      dt = dt2 = rc.DT_SCAN
      if history:
        d1 = (si - history[-1][0]) & 0xFFFF
        if 0 < d1 < 4:
          prev, dt = history[-1][1:], rc.DT_SCAN * d1
          if len(history) > 1:
            d2 = (si - history[-2][0]) & 0xFFFF
            if d1 < d2 < 6:
              prev2, dt2 = history[-2][1:], rc.DT_SCAN * d2
      rate, how = rc.unfold3(rr, az, rng, span, v_ego, prev, dt, prev2, dt2)
      history = (history + [(si, rr, az, rng, span)])[-2:]
      np.testing.assert_array_equal(how, exp[off:off + n, 1].astype(np.int8))
      np.testing.assert_array_equal(rate, exp[off:off + n, 0])
      folded += int(np.sum(np.abs(rate - rr) > 1.0))
    self.assertGreater(folded, 0)  # the stretch holds unfolded detections (k != 0)

  def test_standing_and_folded(self):
    """A car standing ahead at 30 m/s on look 0 (span 35.57) is sent at +5.57 m/s and resolves as standing."""
    rate, how = rc.unfold3(np.array([5.57]), np.array([0.0]), np.array([60.0]), 35.5742, 30.0, None)
    self.assertAlmostEqual(rate[0], 5.57 - 35.5742, places=6)
    self.assertEqual(how[0], 0)

  def test_left_out_without_partners(self):
    """A moving detection with no standing candidate and no earlier scan is left out."""
    rate, how = rc.unfold3(np.array([-5.0]), np.array([0.0]), np.array([40.0]), 35.5742, 20.0, None)
    self.assertTrue(np.isnan(rate[0]))
    self.assertEqual(how[0], 2)


class TestSide(unittest.TestCase):
  def side(self, platform, az):
    radar = rc.CanFdRadar(CarInterface.get_non_essential_params(platform))
    feed_speed_and_camera(radar, 10.0)
    radar.front.history = []
    f = {"CAN_DET_RANGE_RATE": np.array([-10.0]), "CAN_DET_AZIMUTH": np.array([az]), "CAN_DET_RANGE": np.array([20.0])}
    with unittest.mock.patch.object(radar.front, "scan_detections", return_value=(0, 35.5742, f)), \
         unittest.mock.patch.object(radar.tracker, "update", return_value=None) as tracker:
      radar._scan()
    d, y, v = tracker.call_args.args  # what the tracker was given: the detection's position
    return None, d, y, v

  def test_f150_positive_azimuth_is_left(self):
    _, d, y, _ = self.side(CAR.FORD_F_150_MK14, 0.1)
    self.assertAlmostEqual(d[0], np.cos(0.1) * 20, places=5)
    self.assertAlmostEqual(y[0], np.sin(0.1) * 20, places=5)  # left is positive in openpilot

  def test_escape_positive_azimuth_is_right(self):
    _, _, y, _ = self.side(CAR.FORD_ESCAPE_MK4_5, 0.1)
    self.assertAlmostEqual(y[0], -np.sin(0.1) * 20, places=5)


class TestSideCheck(unittest.TestCase):
  def test_finds_each_orientation(self):
    for orientation in (-1.0, 1.0):
      for yaw in (-0.15, 0.1):  # either way round the turn
        with self.subTest(orientation=orientation, yaw=yaw):
          check = rc.SideCheck()
          for k in range(60):
            if check.update(*standing_scan(orientation, 12.0, yaw, seed=k), 12.0, yaw) is not None:
              break
          self.assertEqual(check.orientation, orientation)
          self.assertAlmostEqual(abs(check.slope), 4.0, delta=0.3)

  def test_not_turning_or_not_moving_decides_nothing(self):
    for v_ego, yaw in ((12.0, 0.01), (1.0, 0.2), (12.0, None)):
      with self.subTest(v_ego=v_ego, yaw=yaw):
        check = rc.SideCheck()
        for k in range(200):
          check.update(*standing_scan(1.0, v_ego, yaw or 0.0, seed=k), v_ego, yaw)
        self.assertIsNone(check.orientation)
        self.assertEqual(check.n, 0)

  def test_moving_objects_left_out(self):
    """Detections that aren't standing (|e| >= 1.5 m/s) aren't summed."""
    check = rc.SideCheck()
    rate, az, r = standing_scan(1.0, 12.0, 0.1)
    check.update(rate + 5.0, az, r, 12.0, 0.1)  # everything closing 5 m/s faster than the ground
    self.assertEqual(check.n, 0)

  def test_needs_enough_detections(self):
    check = rc.SideCheck()
    check.update(*standing_scan(1.0, 12.0, 0.1, n=rc.SIDE_N_MIN // 2), 12.0, 0.1)
    self.assertIsNone(check.orientation)


class TestUnknownSide(unittest.TestCase):
  """A CAN FD platform whose row Ford's records don't give: 0x3D7 until the drive's turns settle the side."""
  def setUp(self):
    self.CP, self.CP_SP, self.RI = car_start(CAR.FORD_F_150_MK14_5, True)
    self.radar = self.RI.canfd

  def turn(self, orientation, scans=60):
    feed_speed_and_camera(self.radar, 12.0)
    feed_yaw(self.radar, 0.1)
    for k in range(scans):
      self.radar.check_side(*standing_scan(orientation, 12.0, 0.1, seed=k), 12.0)

  def test_0x3d7_until_decided(self):
    self.assertEqual(self.RI.radar, RADAR.DELPHI_MRR_CANFD)
    self.assertIsNone(self.radar.orientation)
    _, packets = load()  # logged scans, straight ahead: nothing to decide on
    published = [r for r in (self.RI.update([pkt]) for pkt in packets) if r is not None]
    self.assertEqual(len(published), 60)  # still every scan, at 20 Hz
    self.assertTrue(all(len(r.points) <= 1 for r in published))  # the camera's one object at most
    self.assertIsNone(self.radar.orientation)

  def test_learned_then_radar_tracks(self):
    feed_speed_and_camera(self.radar, 12.0, cam_conf=3, cam_d=30.0)
    self.radar.update([(0, [])])
    self.assertEqual(len(self.radar.camera_track()), 1)
    first_ids = self.radar.steer_assist.track_id
    self.turn(1.0)
    self.assertEqual(self.radar.orientation, 1.0)
    self.assertGreaterEqual(self.radar.tracker.next_id, first_ids + 1)  # no trackId reused from 0x3D7's

  def test_yaw_read_from_its_frame(self):
    self.assertIsNone(self.radar.yaw_rate())
    feed_yaw(self.radar, -0.25)
    self.assertAlmostEqual(self.radar.yaw_rate(), -0.25, places=3)


class TestKnownSideChecked(unittest.TestCase):
  def test_agrees_keeps_radar(self):
    CP, CP_SP, RI = car_start(CAR.FORD_F_150_MK14, True)
    radar = RI.canfd
    feed_yaw(radar, 0.1)
    for k in range(60):
      radar.check_side(*standing_scan(-1.0, 12.0, 0.1, seed=k), 12.0)
    self.assertEqual(radar.side.orientation, -1.0)
    self.assertEqual(radar.orientation, -1.0)
    self.assertFalse(radar.side_failed)

  def test_disagrees_drops_to_0x3d7(self):
    CP, CP_SP, RI = car_start(CAR.FORD_F_150_MK14, True)
    radar = RI.canfd
    feed_yaw(radar, 0.1)
    for k in range(60):
      radar.check_side(*standing_scan(1.0, 12.0, 0.1, seed=k), 12.0)
    self.assertTrue(radar.side_failed)
    self.assertIsNone(radar.orientation)
    _, packets = load()
    published = [r for r in (RI.update([pkt]) for pkt in packets) if r is not None]
    self.assertTrue(all(len(r.points) <= 1 for r in published))


def scans(tracker, objects, n, dt=rc.DT_SCAN):
  """Run n scans of objects [(d, y, v, spread)]: each gives three detections spread back over `spread` m; the objects
  move by their speed. Returns the last scan's output."""
  out = None
  for k in range(n):
    d, y, v = [], [], []
    for d0, y0, v0, spread in objects:
      for f in (0.0, 0.5, 1.0):
        d.append(d0 + v0 * dt * k + f * spread)
        y.append(y0 + 0.2 * (f - 0.5))
        v.append(v0)
    out = tracker.update(np.array(d), np.array(y), np.array(v))
  return out


class TestTracker(unittest.TestCase):
  def test_confirmed_after_five_scans(self):
    tracker = rc.ObjectTracker()
    for k in range(1, 7):
      ids, *_ = tracker.update(np.array([30.0 - 0.1 * k]), np.array([0.0]), np.array([-2.0]))
      self.assertEqual(len(ids), 1 if k >= rc.ObjectTracker.CONFIRM else 0)

  def test_one_track_per_car_kept_across_scans(self):
    """A car's spread detections make one track, which keeps its id while the car closes in."""
    tracker = rc.ObjectTracker()
    first, *_ = scans(tracker, [(40.0, 0.0, -3.0, 3.0)], 6)
    ids, d, y, v = scans(tracker, [(40.0 - 3.0 * 0.3, 0.0, -3.0, 3.0)], 40)
    self.assertEqual(list(first), list(ids))
    self.assertEqual(len(ids), 1)
    self.assertAlmostEqual(v[0], -3.0, places=3)
    self.assertLess(abs(d[0] - (40.0 - 0.9 - 3.0 * 0.05 * 39)), 0.5)  # its near edge

  def test_coast_then_drop(self):
    tracker = rc.ObjectTracker()
    ids, *_ = scans(tracker, [(30.0, 0.0, 0.0, 2.0)], 6)
    empty = (np.zeros(0), np.zeros(0), np.zeros(0))
    for _ in range(rc.ObjectTracker.COAST):  # missed scans: it coasts, still published
      out, *_ = tracker.update(*empty)
      self.assertEqual(list(out), list(ids))
    out, *_ = tracker.update(*empty)
    self.assertEqual(len(out), 0)

  def test_short_blip_never_published(self):
    tracker = rc.ObjectTracker()
    for _ in range(3):
      ids, *_ = tracker.update(np.array([12.0]), np.array([0.0]), np.array([-4.0]))
    for _ in range(10):
      ids, *_ = tracker.update(np.zeros(0), np.zeros(0), np.zeros(0))
      self.assertEqual(len(ids), 0)

  def test_separate_objects_stay_separate(self):
    """Two cars in one lane 10 m apart, and a car in the next lane (3.7 m) at the same distance: three tracks."""
    tracker = rc.ObjectTracker()
    ids, *_ = scans(tracker, [(30.0, 0.0, 0.0, 3.0), (40.0, 0.0, 0.0, 3.0), (30.0, 3.7, 0.0, 3.0)], 8)
    self.assertEqual(len(ids), 3)

  def test_duplicates_merge(self):
    """Two tracks on one car (started apart, then on top of each other) become the older one."""
    tracker = rc.ObjectTracker()
    a, *_ = scans(tracker, [(30.0, 0.0, 0.0, 0.0)], 6)
    tracker.update(np.array([30.0, 33.0]), np.array([0.0, 1.8]), np.array([0.0, 0.0]))
    ids, *_ = scans(tracker, [(30.0, 0.0, 0.0, 0.0), (33.0, 1.5, 0.0, 0.0)], 8)
    self.assertEqual(list(ids), list(a))

  def _lead(self):
    """A tracker following a lead whose rear is at 31 m, with a second return 3.5 m deeper in the car."""
    tracker = rc.ObjectTracker()
    self.both = (np.array([31.0, 34.5]), np.array([-0.7, -0.7]), np.array([0.0, 0.0]))
    self.deep = (np.array([34.5]), np.array([-0.7]), np.array([0.0]))
    for _ in range(10):
      ids, d, *_ = tracker.update(*self.both)
    self.assertEqual(len(ids), 1)
    self.assertAlmostEqual(d[0], 31.0, places=1)
    return tracker, ids

  def test_near_edge_holds_while_the_rear_drops_out(self):
    """The rear's detection goes missing and only the deeper one is left: the lead stays where its rear was."""
    tracker, first = self._lead()
    for _ in range(rc.ObjectTracker.EDGE_HOLD):
      ids, d, *_ = tracker.update(*self.deep)
      self.assertEqual(list(ids), list(first))
      self.assertAlmostEqual(d[0], 31.0, places=1)
    ids, d, *_ = tracker.update(*self.both)  # the rear is back
    self.assertAlmostEqual(d[0], 31.0, places=1)

  def test_near_edge_follows_after_the_hold(self):
    tracker, first = self._lead()
    for _ in range(rc.ObjectTracker.EDGE_HOLD + 10):
      ids, d, *_ = tracker.update(*self.deep)
    self.assertEqual(list(ids), list(first))
    self.assertAlmostEqual(d[0], 34.5, places=1)

  def test_a_rear_that_comes_back_in_front_of_its_track_is_taken(self):
    """The track has slid back to the deeper return (the rear was gone for longer than the hold). The rear comes back
    3.5 m in front, outside the track's window: once it has shown for CONFIRM scans the lead reads the rear again,
    under the same id. Before, the rear's new track was deleted every scan and the lead stayed 3.5 m long."""
    tracker, first = self._lead()
    for _ in range(rc.ObjectTracker.EDGE_HOLD + 10):
      tracker.update(*self.deep)
    for k in range(1, rc.ObjectTracker.CONFIRM + 2):
      ids, d, *_ = tracker.update(*self.both)
      if k < rc.ObjectTracker.CONFIRM:
        self.assertAlmostEqual(d[0], 34.5, places=1)  # not on one or two detections
    self.assertEqual(list(ids), list(first))
    self.assertAlmostEqual(d[0], 31.0, places=1)

  def test_a_stray_detection_in_front_does_not_move_the_lead(self):
    tracker, first = self._lead()
    for _ in range(rc.ObjectTracker.EDGE_HOLD + 10):
      tracker.update(*self.deep)
    stray = (np.array([31.0, 34.5]), np.array([-0.7, -0.7]), np.array([0.0, 0.0]))
    for _ in range(3):  # fewer scans than a track needs to be confirmed
      tracker.update(*stray)
    for _ in range(10):
      ids, d, *_ = tracker.update(*self.deep)
      self.assertEqual(list(ids), list(first))
      self.assertAlmostEqual(d[0], 34.5, places=1)

  def test_measure_matches_per_group(self):
    """The grouped nearest range, mean side and median speed against a plain per-group computation."""
    rng = np.random.default_rng(0)
    for _ in range(50):
      n, m = int(rng.integers(1, 40)), int(rng.integers(1, 10))
      label = rng.integers(0, m, n)
      d, y, v = rng.uniform(0, 100, n), rng.normal(0, 2, n), rng.normal(0, 5, n)
      seen, near, mean_y, med_v = rc._measure(label, d, y, v, m)
      for j in range(m):
        s = label == j
        self.assertEqual(seen[j], s.any())
        if s.any():
          self.assertEqual(near[j], d[s].min())
          self.assertAlmostEqual(mean_y[j], y[s].sum() / s.sum(), places=12)
          self.assertAlmostEqual(med_v[j], float(np.median(v[s])), places=12)


class TestCreepGate(unittest.TestCase):
  def test_frames_decoded(self):
    """The speed and the camera's object read from their bytes."""
    radar = rc.CanFdRadar(CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14))
    self.assertEqual(radar.v_ego(), 0.0)
    self.assertIsNone(radar.camera_object())
    feed_speed_and_camera(radar, 12.5, cam_conf=3, cam_d=40.0, cam_y=-1.5)
    self.assertAlmostEqual(radar.v_ego(), 12.5, places=1)
    cam_obj = radar.camera_object()
    assert cam_obj is not None
    d, y = cam_obj
    self.assertAlmostEqual(d, 40.0, places=1)
    self.assertAlmostEqual(y, -1.5, places=1)
    feed_speed_and_camera(radar, 12.5, cam_conf=0, cam_d=40.0)
    self.assertIsNone(radar.camera_object())

  def setUp(self):
    self.radar = rc.CanFdRadar(CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14))
    self.track = (np.array([7]), np.array([10.0]), np.array([0.2]), np.array([-1.0]))

  def set(self, v_ego, cam_conf=0, cam_d=0.0, cam_y=0.0):
    feed_speed_and_camera(self.radar, v_ego, cam_conf, cam_d, cam_y)

  def test_creep_track_needs_the_camera_object(self):
    self.set(2.0)
    self.assertEqual(len(self.radar.gate(*self.track)[0]), 0)
    self.set(2.0, cam_conf=3, cam_d=12.0, cam_y=0.0)
    self.assertEqual(len(self.radar.gate(*self.track)[0]), 1)
    self.set(2.0, cam_conf=3, cam_d=30.0, cam_y=0.0)  # the camera's object is elsewhere
    self.assertEqual(len(self.radar.gate(*self.track)[0]), 0)

  def test_outside_the_box_or_moving_fast(self):
    self.set(2.0)
    for d, y in ((30.0, 0.0), (10.0, 1.5), (0.5, 0.0)):  # beyond 25 m, beside the path, closer than 0.75 m
      self.assertEqual(len(self.radar.gate(np.array([1]), np.array([d]), np.array([y]), np.array([0.0]))[0]), 1)
    self.set(5.0)  # above 4 m/s radard doesn't take radar-only leads
    self.assertEqual(len(self.radar.gate(*self.track)[0]), 1)


class TestPublished(unittest.TestCase):
  def test_logged_scans_published_every_scan(self):
    """Every logged scan is published (20 Hz), from the logged batches as card hands them over."""
    _, packets = load()
    CP, CP_SP, RI = car_start(CAR.FORD_F_150_MK14, True)
    out = [RI.update([pkt]) for pkt in packets]
    published = [r for r in out if r is not None]
    self.assertEqual(len(published), 60)
    self.assertTrue(all(not r.errors.canError for r in published[10:]))
    self.assertGreater(min(len(r.points) for r in published[10:]), 5)
    ids = [{p.trackId for p in r.points} for r in published[10:]]
    shares = [len(a & b) / max(len(a), 1) for a, b in zip(ids, ids[1:], strict=False)]
    kept = sum(shares) / len(shares)
    self.assertGreater(kept, 0.9)  # track ids carry over from scan to scan


def scan_ranges(packets, platform=CAR.FORD_F_150_MK14):
  """Each scan's used detections (their ranges), as scan_detections picks them."""
  radar = rc.CanFdRadar(CarInterface.get_non_essential_params(platform))
  radar.result = (np.zeros(0, np.int64),) + (np.zeros(0),) * 3  # no tracks: only the detections are looked at
  out = []

  def ranges():
    out.append(np.sort(radar.front.scan_detections(radar.front.coverage)[2]["CAN_DET_RANGE"]))
  with unittest.mock.patch.object(radar, "_scan", side_effect=ranges):
    for pkt in packets:
      radar.update([pkt])
  return out


class TestFreshFrames(unittest.TestCase):
  """A scan uses the slots of frames that came since the last scan ended, not the slots' own 2-bit scan index."""
  def test_slot_scan_index_left_0(self):
    """The 2024+ F-150's radar leaves every slot's 2-bit scan index 0 (seen on a logged drive): the same
    detections are used as when it counts with the header."""
    _, packets = load()
    idx, _ = rc._slot_bit_indices(rc.DBCFile(RADAR.DELPHI_MRR_CANFD), "CAN_SCAN_INDEX_2LSB")

    def zeroed(dat, address):
      bits = np.unpackbits(np.frombuffer(dat.ljust(rc.FRAME_BYTES, b"\x00"), dtype=np.uint8))
      bits[idx[:2 if address == rc.DET_END else rc.SLOTS].reshape(-1)] = 0
      return np.packbits(bits).tobytes()[:len(dat)]
    stuck = [(t, [(a, zeroed(d, a) if rc.DET_START <= a <= rc.DET_END and s == 1 else d, s) for a, d, s in frames])
             for t, frames in packets]
    self.assertNotEqual(stuck, packets)
    before, after = scan_ranges(packets), scan_ranges(stuck)
    self.assertEqual(len(before), 60)
    self.assertGreater(min(len(r) for r in before), 5)
    for a, b in zip(before, after, strict=True):
      np.testing.assert_array_equal(a, b)

  def test_frame_not_resent_left_out(self):
    """A detection frame the radar didn't send again before a scan's 0x1A3: its slots (last scan's) aren't used."""
    _, packets = load()
    full = scan_ranges(packets)
    ends = [i for i, (_, frames) in enumerate(packets) if any(a == rc.HEADER_COVERAGE and s == 1 for a, _, s in frames)]
    dropped = [(t, [f for f in frames if not (f[0] == rc.DET_START and f[2] == 1)]) if ends[29] < i <= ends[30] else (t, frames)
               for i, (t, frames) in enumerate(packets)]  # the 31st scan's batches, without 0x120
    used = scan_ranges(dropped)
    for i in range(60):
      if i != 30:
        np.testing.assert_array_equal(used[i], full[i])
    self.assertLess(len(used[30]), len(full[30]))  # 0x120's slots left out of that scan only


class TestSwitch(unittest.TestCase):
  def assert_0x3d7(self, RI):
    self.assertEqual(RI.radar, RADAR.STEER_ASSIST_DATA)
    self.assertIsInstance(RI.update([(0, [])]), type(None))

  def test_on(self):
    for platform in CANFD_PLATFORMS:  # every CAN FD Ford, with the radar on bus 1
      with self.subTest(platform=str(platform)):
        CP, CP_SP, RI = car_start(platform, True)
        self.assertEqual(RI.radar, RADAR.DELPHI_MRR_CANFD)
        self.assertTrue(CP_SP.flags & rc.FORD_SP_FLAG_CANFD_RADAR)
        self.assertAlmostEqual(CP.radarDelay, rc.RADAR_DELAY, places=6)
        self.assertFalse(CP.radarUnavailable)

  def test_setting_off(self):
    for setting in (False, 0, "0", None):
      CP, CP_SP, RI = car_start(CAR.FORD_F_150_MK14, setting)
      self.assertFalse(CP_SP.flags & rc.FORD_SP_FLAG_CANFD_RADAR)
      self.assert_0x3d7(RI)

  def test_can_platforms(self):
    for platform in CAN_PLATFORMS:  # a CAN Ford: never, even with the frames on bus 1
      with self.subTest(platform=str(platform)):
        CP, CP_SP, RI = car_start(platform, True)
        self.assertFalse(CP_SP.flags & rc.FORD_SP_FLAG_CANFD_RADAR)
        self.assertNotEqual(RI.radar, RADAR.DELPHI_MRR_CANFD)

  def test_no_radar_on_bus_1(self):
    CP, CP_SP, RI = car_start(CAR.FORD_F_150_MK14, True, radar=False)
    self.assertFalse(CP_SP.flags & rc.FORD_SP_FLAG_CANFD_RADAR_ON_BUS)
    self.assert_0x3d7(RI)

  def test_radar_frames_too_short(self):
    """0x120 must be the radar's 64-byte frame."""
    fingerprint = radar_fingerprint()
    fingerprint[1][0x120] = 8
    self.assertFalse(rc.radar_on_bus(fingerprint))

  def test_not_a_ford(self):
    CP = structs.CarParams()
    CP.brand = "toyota"
    CP_SP = structs.CarParamsSP()
    CP_SP.flags = rc.FORD_SP_FLAG_CANFD_RADAR_ON_BUS
    rc.init_canfd_radar(CP, CP_SP, {rc.STARTUP_PARAM: True})
    self.assertFalse(CP_SP.flags & rc.FORD_SP_FLAG_CANFD_RADAR)


class TestReverseAndFrozenGuard(unittest.TestCase):
  """Reverse gear (0x05A / 0x176) and frozen CAN_SCAN_INDEX suppress false leads and protect SideCheck."""
  def test_reverse_gear_suppresses_leads_and_sidecheck(self):
    _, packets = load()
    _, _, RI = car_start(CAR.FORD_F_150_MK14, True)
    radar = RI.canfd
    for pkt in packets[:100]:
      RI.update([pkt])
    self.assertIsNotNone(radar.result)
    old_next_id = radar.tracker.next_id

    feed_gear(radar, rc.GEAR_REVERSE, ts=packets[100][0])
    rev_out = [r for r in (RI.update([pkt]) for pkt in packets[100:160]) if r is not None]
    self.assertGreater(len(rev_out), 0)
    self.assertTrue(all(r.errors.radarUnavailableTemporary and len(r.points) == 0 for r in rev_out))
    self.assertEqual(radar.side.n, 0)

    feed_gear(radar, 3, ts=packets[160][0])
    drive_out = [r for r in (RI.update([pkt]) for pkt in packets[160:]) if r is not None]
    self.assertTrue(drive_out and all(not r.errors.radarUnavailableTemporary for r in drive_out))
    self.assertGreaterEqual(radar.tracker.next_id, old_next_id)

    # 0x176 fallback also suppresses leads when 0x05A has not arrived
    _, _, RI_fb = car_start(CAR.FORD_F_150_MK14, True)
    feed_gear(RI_fb.canfd, rc.GEAR_REVERSE, ts=packets[0][0], fallback=True)
    fb_out = [r for r in (RI_fb.update([pkt]) for pkt in packets[:40]) if r is not None]
    self.assertTrue(fb_out and all(r.errors.radarUnavailableTemporary and len(r.points) == 0 for r in fb_out))

  def test_frozen_scan_index_trips_unavailable_and_holds(self):
    radar = rc.CanFdRadar(CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14))
    feed_speed_and_camera(radar, 10.0)
    f = {"CAN_DET_RANGE_RATE": np.array([-10.0]), "CAN_DET_AZIMUTH": np.array([0.0]), "CAN_DET_RANGE": np.array([30.0])}

    def run_scan(si: int):
      with unittest.mock.patch.object(radar.front, "scan_detections", return_value=(si, 35.5742, f)):
        radar._scan()

    for si in range(1, 7):
      run_scan(si)
    self.assertFalse(radar.radar_unavailable)
    for _ in range(rc.SCAN_FREEZE_COUNT - 1):
      run_scan(6)
      self.assertFalse(radar.radar_unavailable)
    run_scan(6)
    self.assertTrue(radar.radar_unavailable)
    self.assertIsNone(radar.result)
    for h in range(rc.SCAN_UNAVAILABLE_HOLD):
      run_scan(7 + h)
      self.assertTrue(radar.radar_unavailable)
    run_scan(7 + rc.SCAN_UNAVAILABLE_HOLD)
    self.assertFalse(radar.radar_unavailable)


class TestYaw077SideCheck(unittest.TestCase):
  """SideCheck prefers bias-free 0x077 (VehYawComp_W_Actl) with exact lateral-offset geometry and 0x091 fallback."""
  def test_prefers_0x077_ignores_filler_and_handles_lateral_offset(self):
    radar = rc.CanFdRadar(CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14_5))
    feed_yaw_comp(radar, 0xFFE * 0.03663 - 75)  # 0xFFE power-up filler ignored
    self.assertIsNone(radar.yaw_rate())
    feed_yaw(radar, -0.25)  # biased 0x091 used only while 0x077 is filler
    yaw = radar.yaw_rate()
    assert yaw is not None
    self.assertAlmostEqual(yaw, -0.25, places=3)

    feed_yaw_comp(radar, math.degrees(0.12))  # valid 0x077 overrides biased 0x091
    yaw = radar.yaw_rate()
    assert yaw is not None
    self.assertAlmostEqual(yaw, 0.12, delta=0.002)
    for k in range(60):
      radar.check_side(*standing_scan(-1.0, 12.0, 0.12, seed=k), 12.0)
    self.assertEqual(radar.orientation, -1.0)
    self.assertAlmostEqual(radar.side.slope, -4.0, delta=0.3)

    # exact (w*sin(az), w*cos(az)) regressors recover slope cleanly with a 0.6 m lateral offset
    rng = np.random.default_rng(42)
    check = rc.SideCheck()
    for _ in range(60):
      az, r = rng.uniform(-0.6, 0.6, 40), rng.uniform(8.0, 70.0, 40)
      rate = -15.0 * np.cos(az) - 4.0 * 0.15 * np.sin(az) + 0.6 * 0.15 * np.cos(az) + rng.normal(0.0, 0.05, 40)
      if check.update(rate, az, r, 15.0, 0.15) is not None:
        break
    self.assertEqual(check.orientation, -1.0)
    self.assertAlmostEqual(check.slope, -4.0, delta=0.15)


class TestCameraStalenessTimeout(unittest.TestCase):
  """0.5 s camera_ts staleness timeout on 0x3D7 for creep gate and fallback camera track."""
  def test_0x3d7_times_out_for_creep_gate_and_fallback(self):
    radar = rc.CanFdRadar(CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14))
    track = (np.array([7]), np.array([10.0]), np.array([0.2]), np.array([-1.0]))
    speed = PACKER.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": 2.0 * 3.6})
    cam = PACKER.make_can_msg("Steer_Assist_Data", 2, {"CmbbObjConfdnc_D_Stat": 3, "CmbbObjDistLong_L_Actl": 11.0,
                                                       "CmbbObjDistLat_L_Actl": 0.0, "CmbbObjRelLong_V_Actl": -1.0})
    t0 = 1_000_000_000
    radar.update([(t0, [speed, cam])])
    self.assertEqual(len(radar.gate(*track)[0]), 1)
    self.assertEqual(len(radar.camera_track()), 1)

    radar.update([(t0 + rc.CAMERA_TIMEOUT_NS, [speed])])  # boundary: still fresh
    self.assertEqual(len(radar.gate(*track)[0]), 1)

    radar.update([(t0 + rc.CAMERA_TIMEOUT_NS + 1, [speed])])  # past 0.5 s: stale
    self.assertIsNone(radar.camera_object())
    self.assertEqual(len(radar.gate(*track)[0]), 0)
    self.assertEqual(radar.camera_track(), [])

    radar.update([(t0 + rc.CAMERA_TIMEOUT_NS + 50_000_000, [speed, cam])])  # fresh again
    self.assertEqual(len(radar.gate(*track)[0]), 1)


class TestDroppedScansAndRadarLoss(unittest.TestCase):
  """The tracker predicts over a dropped scan's real gap; a radar that stops sending is reported as canError."""
  def test_dropped_scan_dt_and_can_error_on_0x1a3_loss(self):
    # dropped-scan dt: -25 m/s lead keeps trackId across 2 dropped scans (d1=3, dt=0.15 s)
    radar = rc.CanFdRadar(CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14))
    feed_speed_and_camera(radar, 25.0)
    span = 35.5742

    def run_scan(k: int):
      f = {"CAN_DET_RANGE_RATE": np.array([-25.0 + span]), "CAN_DET_AZIMUTH": np.array([0.0]),
           "CAN_DET_RANGE": np.array([80.0 - 25.0 * rc.DT_SCAN * k])}
      with unittest.mock.patch.object(radar.front, "scan_detections", return_value=(k, span, f)):
        radar._scan()
      return radar.result
    for k in range(6):
      res = run_scan(k)
    res_after = run_scan(8)
    self.assertEqual(list(res_after[0]), list(res[0]))
    self.assertAlmostEqual(res_after[1][0], 80.0 - 25.0 * rc.DT_SCAN * 8, delta=0.1)

    # startup grace then canError if 0x1A3 never arrives; post-scan loss surfaces canError and recovers
    _, _, RI_boot = car_start(CAR.FORD_F_150_MK14, True)
    t = 1_000_000_000
    for _ in range(rc.CAN_ERROR_STARTUP_UPDATES - 1):
      t += 10_000_000
      self.assertIsNone(RI_boot.update([(t, [])]))
    fault = RI_boot.update([(t + 10_000_000, [])])
    self.assertTrue(fault is not None and fault.errors.canError and len(fault.points) == 0)

    _, packets = load()
    _, _, RI = car_start(CAR.FORD_F_150_MK14, True)
    for pkt in packets:
      RI.update([pkt])
    t = packets[-1][0]
    for _ in range(50):
      t += 10_000_000
      self.assertIsNone(RI.update([(t, [])]))
    late = []
    for _ in range(10):
      t += 10_000_000
      if (r := RI.update([(t, [])])) is not None:
        late.append(r)
    self.assertTrue(late and all(r.errors.canError and len(r.points) == 0 for r in late))
    last_scan = next(f for _, f in reversed(packets) if any(a == rc.HEADER_COVERAGE and s == 1 for a, _, s in f))
    rec = RI.update([(t + 10_000_000, last_scan)])
    self.assertTrue(rec is not None and not rec.errors.canError)


class TestRadarFrontEnd(unittest.TestCase):
  """The front end on its own, as BluePilot's radard uses it for the in-lane nudge: frames in, car-frame detections out."""
  @staticmethod
  def run_front(front, v_ego=23.0, reverse=False):
    _, packets = load()
    scans = []
    for _, frames in packets:
      for address, dat, src in frames:
        if src == 1 and front.frame(address, dat):
          scans.append(front.scan(v_ego, None, reverse))
    return scans

  def test_logged_scans_in_the_car_frame(self):
    front = rc.RadarFrontEnd(CAR.FORD_F_150_MK14, amplitude=True)
    scans = self.run_front(front)
    self.assertEqual(len(scans), 60)
    self.assertTrue(all(s is not None for s in scans))
    last = scans[-1]
    self.assertGreater(len(last.d), 20)
    self.assertEqual(len(last.d), len(last.amplitude))
    self.assertAlmostEqual(last.dt, rc.DT_SCAN)
    # at 23 m/s a standing object closes at 23 m/s, past the folded window's -23: unfolded, most detections are standing
    standing = np.abs(last.rate + 23.0 * last.d / np.hypot(last.d, last.y)) < 1.5
    self.assertGreater(standing.mean(), 0.5)

  def test_the_side_is_the_platforms(self):
    f150 = self.run_front(rc.RadarFrontEnd(CAR.FORD_F_150_MK14))[-1]
    escape = self.run_front(rc.RadarFrontEnd(CAR.FORD_ESCAPE_MK4_5))[-1]
    np.testing.assert_allclose(f150.y, -escape.y)
    np.testing.assert_allclose(f150.d, escape.d)

  def test_no_detections_until_the_side_is_known(self):
    front = rc.RadarFrontEnd(CAR.FORD_EXPEDITION_MK4)  # no record: learned on the drive
    self.assertIsNone(front.orientation)
    self.assertTrue(all(s is None for s in self.run_front(front)))
    self.assertFalse(front.unavailable)

  def test_no_detections_in_reverse(self):
    front = rc.RadarFrontEnd(CAR.FORD_F_150_MK14)
    self.assertTrue(all(s is None for s in self.run_front(front, reverse=True)))
    self.assertTrue(front.unavailable)
    self.assertEqual(front.side.n, 0)


if __name__ == "__main__":
  unittest.main()
