"""BluePilot (bp-full): Steer_Assist_Data as a one-track radar (sunnypilot/car/ford/bluepilot/radar_ext.py),
and the Delphi MRR hold after a scan-index freeze (car/ford/radar_interface.py)."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.radar_interface import DELPHI_MRR_RADAR_RANGE_COVERAGE, RadarInterface
from opendbc.car.ford.values import DBC, RADAR
from opendbc.sunnypilot.car.ford.bluepilot.radar_ext import SteerAssistRadar
from opendbc.sunnypilot.car.ford.bluepilot.radar_mrr import DELPHI_MRR_COAST, DELPHI_MRR_CONFIRM, DelphiMrrCanParser


def msg(d_long, v_long=-1.0, d_lat=0.0, confidence=3):
  return {'CmbbObjDistLong_L_Actl': d_long, 'CmbbObjRelLong_V_Actl': v_long, 'CmbbObjDistLat_L_Actl': d_lat,
          'CmbbObjConfdnc_D_Stat': confidence}


class TestSteerAssistRadar(unittest.TestCase):
  def setUp(self):
    self.radar = SteerAssistRadar()
    self.pts = {}

  def test_track_lifecycle(self):
    self.radar.update(msg(30.0, d_lat=-0.5), self.pts)
    self.assertEqual((self.pts[0].trackId, self.pts[0].dRel, self.pts[0].yRel, self.pts[0].vRel), (0, 30.0, -0.5, -1.0))

    self.radar.update(msg(29.9), self.pts)
    self.assertEqual(self.pts[0].trackId, 0)  # same object

    self.radar.update(msg(29.9, confidence=0), self.pts)
    self.assertEqual(self.pts, {})  # object lost

    self.radar.update(msg(40.0), self.pts)
    self.assertEqual(self.pts[0].trackId, 1)  # a new object is a new track

  def test_jump_is_new_track(self):
    self.radar.update(msg(30.0), self.pts)
    self.radar.update(msg(40.0), self.pts)  # > 5 m jump
    self.assertEqual(self.pts[0].trackId, 1)
    self.radar.update(msg(40.0, v_long=-5.0), self.pts)  # > 2 m/s jump
    self.assertEqual(self.pts[0].trackId, 2)

  def test_speed_from_distance_when_unreported(self):
    self.radar.update(msg(30.0, v_long=0.0), self.pts)
    self.radar.update(msg(30.5, v_long=0.0), self.pts)
    self.radar.update(msg(31.0, v_long=0.0), self.pts)
    self.assertAlmostEqual(self.pts[0].vRel, 1.0, places=4)  # sum of the distance changes
    self.assertEqual(self.pts[0].trackId, 0)


class TestDelphiMrrRadarHold(unittest.TestCase):
  """Delphi MRR on a CAN Ford: radarUnavailableTemporary stays set for 33 radar frames after a scan-index freeze clears."""
  HOLD = 33  # BP7's value, written out here on purpose: the test must fail if the interface's constant changes

  def setUp(self):
    CP = CarInterface.get_params("FORD_EXPLORER_MK6", gen_empty_fingerprint(), [], False, False, False)
    self.assertFalse(CP.radarUnavailable)
    self.bus = CanBus(CP).radar
    self.packer = CANPacker(RADAR.DELPHI_MRR)
    self.ri = RadarInterface(CP, structs.CarParamsSP())
    self.t = 0

  def step(self, scan):
    """One radar cycle at this scan index: headers, one valid detection 40 m ahead, 63 empty detection slots."""
    msgs = [self.packer.make_can_msg("MRR_Header_InformationDetections", self.bus, {"CAN_SCAN_INDEX": scan})]
    msgs += [self.packer.make_can_msg(f"MRR_Detection_{i:03d}", self.bus, {f"CAN_SCAN_INDEX_2LSB_{i:02d}": scan}) for i in range(2, 65)]
    msgs.append(self.packer.make_can_msg("MRR_Detection_001", self.bus, {"CAN_DET_VALID_LEVEL_01": 1, "CAN_DET_RANGE_01": 40.0,
                                                                         "CAN_DET_AZIMUTH_01": 0.0, "CAN_DET_RANGE_RATE_01": -1.0,
                                                                         "CAN_SCAN_INDEX_2LSB_01": scan}))
    msgs.append(self.packer.make_can_msg("MRR_Header_SensorCoverage", self.bus, {"CAN_RANGE_COVERAGE": DELPHI_MRR_RADAR_RANGE_COVERAGE[scan]}))
    self.t += 30_000_000
    return self.ri.update([(self.t, [CanData(a, bytes(d), b) for a, d, b in msgs])])

  def scan_normally(self, cycles):
    for _ in range(cycles):
      for scan in range(4):
        rd = self.step(scan)
    return rd

  def freeze(self, scan, frames):
    return [self.step(scan) for _ in range(frames)]

  def assert_held(self, rd):
    self.assertIsNotNone(rd)
    self.assertTrue(rd.errors.radarUnavailableTemporary)
    self.assertEqual(len(rd.points), 0)

  def assert_tracking(self, rd):
    self.assertIsNotNone(rd)
    self.assertFalse(rd.errors.radarUnavailableTemporary)
    self.assertEqual(len(rd.points), 1)
    self.assertAlmostEqual(rd.points[0].dRel, 40.0, delta=0.1)

  def confirm_after_unhold(self, first_rd, next_scan):
    """After a freeze/hold resets DelphiMrrTracker, confirm over DELPHI_MRR_CONFIRM - 1 more pairs."""
    self.assertIsNotNone(first_rd)
    self.assertFalse(first_rd.errors.radarUnavailableTemporary)
    rd, scan = first_rd, next_scan
    for _ in range((DELPHI_MRR_CONFIRM - 1) * 2):
      rd = self.step(scan)
      scan = (scan + 1) % 4
    return rd

  def freeze_then_recover(self, during_hold=False):
    """A freeze stuck at scan 1, then recovery: returns the HOLD + 1 frames after the freeze.
    Stuck at 1, the hold covers scans 2..34 and the frame after it is a scan-3 (publishing) frame."""
    frozen = self.freeze(1, 5)
    for rd in (frozen if during_hold else frozen[-1:]):  # the 5th repeat trips; during a hold every repeat is held
      self.assert_held(rd)
    return [self.step((2 + i) % 4) for i in range(self.HOLD + 1)]

  def start(self):
    self.assert_tracking(self.scan_normally(3))
    self.step(0)
    self.step(1)

  def test_hold_lasts_33_frames_after_recovery(self):
    self.start()
    after = self.freeze_then_recover()
    for i, rd in enumerate(after[:self.HOLD]):
      with self.subTest(hold_frame=i + 1):
        self.assert_held(rd)
    self.assertFalse(after[self.HOLD].errors.radarUnavailableTemporary)

  def test_points_resume_after_the_hold(self):
    self.start()
    self.assert_tracking(self.confirm_after_unhold(self.freeze_then_recover()[self.HOLD], next_scan=0))

  def test_freeze_during_the_hold_restarts_it(self):
    self.start()
    self.freeze(1, 5)
    for scan in (2, 3, 0, 1, 2, 3, 0, 1):  # 8 frames into the first hold
      self.assert_held(self.step(scan))
    after = self.freeze_then_recover(during_hold=True)  # a second freeze: a full hold again from its recovery
    for i, rd in enumerate(after[:self.HOLD]):
      with self.subTest(hold_frame=i + 1):
        self.assert_held(rd)
    self.assert_tracking(self.confirm_after_unhold(after[self.HOLD], next_scan=0))

  def test_short_repeat_during_the_hold_keeps_counting(self):
    self.start()
    self.freeze(1, 5)
    scans = [2, 3, 3, 3, 3, 3] + [k % 4 for k in range(27)]  # scan 3 repeated 4 times: under the 5 that trip a freeze
    self.assertEqual(len(scans), self.HOLD)
    for i, scan in enumerate(scans):
      with self.subTest(hold_frame=i + 1):
        self.assert_held(self.step(scan))
    self.assert_tracking(self.confirm_after_unhold(self.step(3), next_scan=0))  # the repeats counted toward the hold


class TestDelphiMrr16HzAndTracker(unittest.TestCase):
  """Classic CAN Delphi MRR: 16.67 Hz (0, 1)+(2, 3) scan-pair cadence, track stability, and long-vehicle merge."""
  def setUp(self):
    CP = CarInterface.get_params("FORD_EXPLORER_MK6", gen_empty_fingerprint(), [], False, False, False)
    self.bus = CanBus(CP).radar
    self.main_bus = CanBus(CP).main
    self.packer = CANPacker(RADAR.DELPHI_MRR)
    self.pt_packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self.ri = RadarInterface(CP, structs.CarParamsSP())
    self.t = 0

  def send_scan(self, scan_full: int, detections: list[tuple[float, float, float]], v_ego: float | None = None, qf: int = 3):
    scan_mod = scan_full & 0b11
    msgs = [self.packer.make_can_msg("MRR_Header_InformationDetections", self.bus, {"CAN_SCAN_INDEX": scan_full})]
    if v_ego is not None:
      msgs.append(self.pt_packer.make_can_msg("BrakeSysFeatures", self.main_bus,
                                              {"Veh_V_ActlBrk": v_ego * CV.MS_TO_KPH, "VehVActlBrk_D_Qf": qf}))
    for idx in range(1, 65):
      vals = {f"CAN_SCAN_INDEX_2LSB_{idx:02d}": scan_mod}
      if idx <= len(detections):
        rng, az, rr = detections[idx - 1]
        vals.update({f"CAN_DET_VALID_LEVEL_{idx:02d}": 1, f"CAN_DET_RANGE_{idx:02d}": rng,
                     f"CAN_DET_AZIMUTH_{idx:02d}": az, f"CAN_DET_RANGE_RATE_{idx:02d}": rr})
      msgs.append(self.packer.make_can_msg(f"MRR_Detection_{idx:03d}", self.bus, vals))
    msgs.append(self.packer.make_can_msg("MRR_Header_SensorCoverage", self.bus,
                                         {"CAN_RANGE_COVERAGE": DELPHI_MRR_RADAR_RANGE_COVERAGE[scan_mod]}))
    self.t += 30_000_000
    return self.ri.update([(self.t, [CanData(a, bytes(d), b) for a, d, b in msgs])])

  def send_pair(self, pair: int, short_dets=(), long_dets=(), v_ego: float | None = None, qf: int = 3):
    self.assertIsNone(self.send_scan(pair * 2, list(short_dets), v_ego=v_ego, qf=qf))
    rd = self.send_scan(pair * 2 + 1, list(long_dets), v_ego=v_ego, qf=qf)
    assert rd is not None
    return rd

  def test_publishes_at_16_67_hz_with_short_and_long_targets(self):
    published = [self.send_pair(p, [(18.0, 0.0, 0.0)], [(18.0, 0.0, 0.0), (90.0, 0.0, -2.0)]) for p in range(6)]
    ranges = sorted(round(p.dRel, 1) for p in published[-1].points)
    self.assertEqual(len(ranges), 2)
    self.assertAlmostEqual(ranges[0], 18.0, delta=0.5)
    self.assertAlmostEqual(ranges[1], 90.0, delta=1.5)

  def test_blip_rejected_and_confirmed_track_survives_dropout_and_coasts(self):
    # 2-pair noise blip never confirms
    for p in range(2):
      self.assertEqual(len(self.send_pair(p, [(20.0, 0.0, -5.0)]).points), 0)
    for p in range(2, 5):
      self.assertEqual(len(self.send_pair(p).points), 0)

    # multi-return closing lead confirms, survives a 2-pair dropout without flipping, then coasts and expires
    d0, v, ids = 60.0, -4.0, []
    for k in range(14):
      d_cur = d0 + v * 0.06 * k
      dets = [] if k in (6, 7) else [(d_cur, 0.0, v), (d_cur + 1.5, 0.005, v), (d_cur + 2.8, -0.004, v)]
      rd = self.send_pair(5 + k, long_dets=dets)
      if k >= DELPHI_MRR_CONFIRM - 1:
        self.assertEqual(len(rd.points), 1)
        ids.append(rd.points[0].trackId)
    self.assertEqual(len(set(ids)), 1)

    prev_d = rd.points[0].dRel
    for k in range(DELPHI_MRR_COAST):
      rd = self.send_pair(19 + k)
      self.assertEqual([p.trackId for p in rd.points], [ids[0]])
      self.assertLess(rd.points[0].dRel, prev_d)
      prev_d = rd.points[0].dRel
    self.assertEqual(len(self.send_pair(19 + DELPHI_MRR_COAST).points), 0)

  def test_missed_short_scan_and_dropped_pair_dt(self):
    self.send_scan(0, [(20.0, 0.0, 0.0)])
    rd = self.send_scan(3, [])  # scans 1 and 2 missed: scan 0's points must not leak into scan 3
    assert rd is not None
    self.assertEqual(len(rd.points), 0)
    self.assertEqual(len(self.ri.mrr_tracker.tracker.ids), 0)

    # closing lead survives a dropped full pair (delta = 4 scans = 0.12 s)
    d0, v = 100.0, -20.0
    for p in range(2, 2 + DELPHI_MRR_CONFIRM + 1):
      rd = self.send_pair(p, long_dets=[(d0 + v * 0.03 * (p * 2 + 1), 0.0, v)])
    tid = rd.points[0].trackId
    s_next = (2 + DELPHI_MRR_CONFIRM + 2) * 2
    self.send_scan(s_next, [])
    rd_after = self.send_scan(s_next + 1, [(d0 + v * 0.03 * (s_next + 1), 0.0, v)])
    assert rd_after is not None
    self.assertEqual([p.trackId for p in rd_after.points], [tid])

  def test_moving_long_vehicle_merge_and_stopped_queue_separation(self):
    # Moving semi-truck at 25 m/s: cab reflection at 57 m confirms first, then rear bumper at 50 m (7 m nearer)
    # confirms and merges into the cab's trackId while adopting the safer 50 m near edge
    for p in range(DELPHI_MRR_CONFIRM):
      rd = self.send_pair(p, long_dets=[(57.0, 0.0, 0.0)], v_ego=25.0)
    self.assertEqual(len(rd.points), 1)
    cab_id = rd.points[0].trackId
    for p in range(DELPHI_MRR_CONFIRM, DELPHI_MRR_CONFIRM * 2):
      rd = self.send_pair(p, long_dets=[(50.0, 0.0, 0.0), (57.0, 0.0, 0.0)], v_ego=25.0)
    self.assertEqual(len(rd.points), 1)
    self.assertEqual(rd.points[0].trackId, cab_id)
    self.assertAlmostEqual(rd.points[0].dRel, 50.0, delta=0.5)

    # Stopped queue (v_ego=0, v_rel=0) 7 m apart stays as two distinct tracks (never merged)
    self.setUp()
    for p in range(DELPHI_MRR_CONFIRM):
      rd = self.send_pair(p, long_dets=[(50.0, 0.0, 0.0), (57.0, 0.0, 0.0)], v_ego=0.0)
    self.assertEqual(len(rd.points), 2)

  def test_tentative_track_expires_at_confirm_of_deadline(self):
    # Tentative track with 2/4 hits (hit on scan 4, age == CONFIRM_OF) must expire before scan 5
    # rather than surviving and falsely confirming on a 3rd hit outside the 3-of-4 window.
    for p, dets in ((0, [(50.0, 0.0, 0.0)]), (1, []), (2, []), (3, [(50.0, 0.0, 0.0)])):
      rd = self.send_pair(p, long_dets=dets)
      self.assertEqual(len(rd.points), 0)
    rd5 = self.send_pair(4, long_dets=[(50.0, 0.0, 0.0)])
    self.assertEqual(len(rd5.points), 0)

  def test_v_ego_requires_valid_qf_and_expires_when_stale(self):
    rcp = self.ri.rcp
    assert isinstance(rcp, DelphiMrrCanParser)

    # Invalid quality flag (Qf != 3) must keep v_ego None and never enable moving long-vehicle merge
    for p in range(DELPHI_MRR_CONFIRM):
      rd = self.send_pair(p, long_dets=[(50.0, 0.0, 0.0), (56.5, 0.0, 0.0)], v_ego=25.0, qf=1)
    self.assertIsNone(rcp.v_ego)
    self.assertEqual(len(rd.points), 2)

    # Fresh valid 0x415 (Qf == 3) enables v_ego and merges moving semi-truck reflections into 1 track
    for p in range(DELPHI_MRR_CONFIRM, DELPHI_MRR_CONFIRM + 3):
      rd = self.send_pair(p, long_dets=[(50.0, 0.0, 0.0), (56.5, 0.0, 0.0)], v_ego=25.0, qf=3)
    assert rcp.v_ego is not None
    self.assertAlmostEqual(rcp.v_ego, 25.0, places=2)
    self.assertEqual(len(rd.points), 1)
    self.assertAlmostEqual(rd.points[0].dRel, 50.0, delta=0.5)

    # Drop 0x415 for > 0.20 s (4 pairs = 0.24 s): v_ego expires back to None
    for p in range(DELPHI_MRR_CONFIRM + 3, DELPHI_MRR_CONFIRM + 8):
      self.send_pair(p, long_dets=[(50.0, 0.0, 0.0)], v_ego=None)
    self.assertIsNone(rcp.v_ego)

  def test_reverse_freeze_resets_tracker_with_monotonic_ids(self):
    for p in range(DELPHI_MRR_CONFIRM):
      rd = self.send_pair(p, long_dets=[(45.0, 0.0, 0.0)])
    old_id = rd.points[0].trackId
    for _ in range(5):
      frozen = self.send_scan(1, [(45.0, 0.0, 0.0)])
    assert frozen is not None and frozen.errors.radarUnavailableTemporary and len(frozen.points) == 0
    scan = 2
    for _ in range(33):
      self.assertTrue(self.send_scan(scan, [(45.0, 0.0, 0.0)]).errors.radarUnavailableTemporary)
      scan += 1
    rd_post = self.send_scan(scan, [(45.0, 0.0, 0.0)])
    assert rd_post is not None and not rd_post.errors.radarUnavailableTemporary
    for _ in range((DELPHI_MRR_CONFIRM - 1) * 2):
      scan += 1
      rd_post = self.send_scan(scan, [(45.0, 0.0, 0.0)])
    assert rd_post is not None
    self.assertEqual(len(rd_post.points), 1)
    self.assertGreater(rd_post.points[0].trackId, old_id)


if __name__ == '__main__':
  unittest.main()
