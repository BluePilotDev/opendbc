import unittest

from opendbc.car.ford.values import CarControllerParams
from opendbc.sunnypilot.car.ford.bluepilot.acc_continental import AccCommandExplorer


def _feedback(**changes):
  return dict(accel=0., propulsion_at_min=False, brake_at_min=True, brake_active=False, stop_active=False,
              brake_torque=0., cruise_active=True, override=False, gas_pressed=False, brake_pressed=False, stopped=False) | changes


def _ready(rolling=False):
  cmd = AccCommandExplorer()
  for _ in range(5):  # 100 ms with the brake request off
    cmd.update(False, 0., 10., False, False, _feedback())
  if rolling:
    for _ in range(40):
      cmd.update(True, 0., 20., False, False, _feedback())
  return cmd


class TestContinentalAcc(unittest.TestCase):
  def test_brake_release(self):
    def braking():
      cmd = _ready(rolling=True)
      self.assertTrue(cmd.update(True, -1., 20., False, False, _feedback(accel=-0.5, propulsion_at_min=True))[2])
      return cmd

    cmd = braking()
    self.assertTrue(cmd.update(True, 0.5, 20., False, False, _feedback(accel=-0.2, brake_torque=100))[2])
    self.assertTrue(cmd.update(True, -0.1, 20., False, False, _feedback(accel=-0.5, brake_active=True))[2])
    self.assertFalse(cmd.update(True, 0., 20., False, False, _feedback(brake_torque=20))[2])

    cmd = braking()
    held = _feedback(accel=-0.3, brake_torque=100)
    self.assertEqual([cmd.update(True, 0., 20., False, False, held)[2] for _ in range(40)], [True] * 39 + [False])

    cmd = braking()
    for torque, expected in ((100, True), (12, False)):
      self.assertEqual(cmd.update(True, 0., 20., False, False, _feedback(brake_torque=torque), is_coasting=True)[2], expected)
    self.assertFalse(braking().update(True, 0.5, 20., False, False, _feedback(accel=-0.2, brake_torque=None))[2])

  def test_residual_torque_while_moving(self):
    cmd = _ready()
    for _ in range(6):
      gas, brake, decel, stop, precharge = cmd.update(True, 0.6, 5., False, False, _feedback(accel=-0.3, brake_torque=300))
      self.assertEqual((gas, decel, stop, precharge), (CarControllerParams.INACTIVE_GAS, True, False, False))
      self.assertGreaterEqual(brake, 0.3)
    gas, _, decel, _, _ = cmd.update(True, 0.6, 5., False, False, _feedback(accel=-0.3, brake_torque=300))
    self.assertFalse(decel)
    self.assertGreater(gas, 0.)
    self.assertEqual(_ready().update(True, 0.5, 0.2, False, False, _feedback(brake_torque=300)), (0.5, 0., False, False, False))

  def test_brake_onset_and_precharge(self):
    cmd = _ready()
    # Above the MIN_GAS clamp threshold (-0.60), 0.45 m/s² shortfall reaches 0.3 m/s in 34 frames at 50 Hz.
    for _ in range(33):
      self.assertFalse(cmd.update(True, -0.5, 25., False, False, _feedback())[2])
    _, brake, decel, _, precharge = cmd.update(True, -0.5, 25., False, False, _feedback())
    self.assertTrue(decel)
    self.assertAlmostEqual(brake, -0.07)
    self.assertFalse(precharge)
    for _ in range(15):
      previous = brake
      _, brake, decel, _, precharge = cmd.update(True, -2.8, 25., False, False, _feedback(accel=previous, brake_active=True))
      self.assertTrue(decel)
      self.assertAlmostEqual(previous - brake, 0.1)
      self.assertEqual(precharge, brake <= -0.8)

    cmd = _ready(rolling=True)
    accelerating = _feedback(accel=0.30, propulsion_at_min=True)
    self.assertFalse(cmd.update(True, -0.25, 20., False, False, accelerating)[2])
    for feedback, expected in ((accelerating, 0.23), (_feedback(accel=0.25, brake_active=True), 0.16)):
      _, brake, decel, _, _ = cmd.update(True, -0.60, 20., False, False, feedback)
      self.assertTrue(decel)
      self.assertAlmostEqual(brake, expected)

  def test_rearm_and_unanswered_braking(self):
    cmd = AccCommandExplorer()
    for _ in range(5):
      self.assertEqual(cmd.update(True, -1., 15., True, False, _feedback())[2:], (False, False, False))
    self.assertTrue(cmd.update(True, -1., 15., True, False, _feedback())[2])

    cmd = _ready(rolling=True)
    requested = [cmd.update(True, -1.5, 20., False, False, _feedback(propulsion_at_min=True))[2] for _ in range(26)]
    self.assertEqual(requested, [True] * 25 + [False])

  def test_stop_and_pedal_override(self):
    cmd = _ready()
    self.assertEqual(cmd.update(True, -1., 2., True, False, _feedback(brake_torque=600))[2:], (True, False, True))
    self.assertEqual(cmd.update(True, -0.2, 0.2, True, False, _feedback(brake_torque=100))[1:], (-0.2, True, True, True))

    cmd = _ready()
    cmd.update(False, 0., 0., False, True, _feedback(gas_pressed=True))
    for _ in range(15):
      self.assertEqual(cmd.update(True, -0.15, 0.3, True, False, _feedback(brake_torque=50))[2:], (False, False, False))
    self.assertEqual(cmd.update(True, -0.15, 0.3, True, False, _feedback(brake_torque=50))[2:], (True, True, True))

  def test_launch_on_grades_and_release_ramp(self):
    for pitch, torque in ((-0.5, 950), (0.6, 1100), (0., 950)):
      with self.subTest(pitch=pitch):
        cmd = _ready()
        cmd.update(True, -0.5, 0., True, False, _feedback(stopped=True, stop_active=True, brake_torque=1100))
        gas, _, decel, stop, precharge = cmd.update(True, 1.5, 0., False, False, _feedback(stop_active=True, brake_torque=torque),
                                                    accel_due_to_pitch=pitch)
        self.assertEqual((decel, stop, precharge), (False, False, False))
        if pitch < 0:
          self.assertEqual(gas, 0.)
        elif pitch > 0:
          self.assertGreater(gas, 0.8)
        else:
          self.assertAlmostEqual(gas, 0.2)
          for _ in range(15):
            previous = gas
            gas = cmd.update(True, 1.5, 0.1, False, False, _feedback())[0]
            self.assertAlmostEqual(gas - previous, 0.04)
          self.assertGreater(gas, 0.7)

  def test_downhill_release_bleeds_above_measured_accel(self):
    # On steep downhills, while want_release waits for Continental ABS torque to bleed <= 20 Nm,
    # AccBrkTot_A_Rq must slew above measured accel toward a_meas + 0.35 (strictly below a_meas + 0.70)
    # instead of stalling at accel = +0.01 m/s^2 where ABS holds ~200 Nm against gravity until timeout.
    cmd = _ready(rolling=True)
    for _ in range(10):
      _, _, decel, _, _ = cmd.update(True, -0.25, 23., False, False,
                                     _feedback(accel=-0.20, propulsion_at_min=True, brake_active=True,
                                               brake_at_min=False, brake_torque=200.))
    self.assertTrue(decel)
    brk_cmds = []
    for _ in range(15):
      _, brk_a, decel, _, _ = cmd.update(True, 0.01, 23., False, False,
                                         _feedback(accel=-0.10, brake_active=True, brake_at_min=True, brake_torque=180.))
      self.assertTrue(decel)
      brk_cmds.append(brk_a)
    self.assertGreater(brk_cmds[-1], 0.20)
    self.assertLess(brk_cmds[-1], -0.10 + 0.65)
    # Once torque bleeds <= 20 Nm, D=1 drops cleanly on the next frame
    self.assertFalse(cmd.update(True, 0.01, 23., False, False,
                                _feedback(accel=-0.10, brake_active=False, brake_at_min=True, brake_torque=15.))[2])

  def test_mild_release_dwell_and_min_gas_saturation_latch(self):
    # (a) Brief (< 0.16 s) negative-accel mild-release dip during multi-tap SET- stays latched (no brake-light chatter)
    # (b) Sustained (>= 0.16 s) negative-accel dip at <= 20 Nm still releases cleanly
    # (c) Real release (accel >= 0.0) drops immediately on <= 20 Nm floor
    # (d) At MIN_GAS saturation (accel <= -0.45) with PrplTqMnSat=1, D=1 re-latches within 0.15 s (not 0.70 s)
    cmd = _ready(rolling=True)
    for _ in range(10):
      _, _, decel, _, _ = cmd.update(True, -0.45, 25., False, False,
                                     _feedback(accel=-0.30, propulsion_at_min=True, brake_active=True,
                                               brake_at_min=False, brake_torque=80.))
    self.assertTrue(decel)
    # 5 frames (0.10 s < 0.16 s) at accel=-0.15, a_meas=-0.40, tq=0 must stay latched
    for _ in range(5):
      _, _, decel, _, _ = cmd.update(True, -0.15, 25., False, False,
                                     _feedback(accel=-0.40, propulsion_at_min=True, brake_active=False,
                                               brake_at_min=True, brake_torque=0.))
      self.assertTrue(decel)
    # Real release (accel >= 0.0) drops immediately on <= 20 Nm floor
    _, _, decel, _, _ = cmd.update(True, 0.05, 25., False, False,
                                   _feedback(accel=-0.30, brake_active=False, brake_at_min=True, brake_torque=0.))
    self.assertFalse(decel)
    # Re-request -0.48 m/s^2 with PrplTqMnSat=1: must latch within 0.20 s (10 frames), not 0.70 s (35 frames)
    latched_at = None
    for i in range(15):
      _, _, decel, _, _ = cmd.update(True, -0.48, 25., False, False,
                                     _feedback(accel=-0.30, propulsion_at_min=True, brake_active=False,
                                               brake_at_min=True, brake_torque=0.))
      if decel:
        latched_at = i
        break
    assert latched_at is not None
    self.assertLessEqual(latched_at, 10)

  def test_uphill_min_gas_clamp_onset(self):
    # Uphill MIN_GAS clamp lag (0000004f--3 Ep #3): on a +3% grade where gravity + engine braking already yield
    # a_meas = -0.47 m/s^2, PCM keeps PrplTqMnSat=0 even while accel ramps -0.46 -> -1.08 and AccPrpl_A_Rq is
    # hard-clamped at MIN_GAS (-0.50). D=1 must latch smoothly within ~0.15 s past -0.60 m/s^2 with a real
    # decel deficit (>= 0.10 m/s^2) instead of waiting ~0.70 s for 0.30 m/s shortfall and snapping into P=1.
    cmd = _ready(rolling=True)
    latched_at = None
    latched_req = None
    latched_precharge = None
    crossed_60_at = None
    for i in range(40):
      req = max(-1.08, -0.46 - 0.02 * i)
      if crossed_60_at is None and req <= -0.60:
        crossed_60_at = i
      gas, _, decel, _, precharge = cmd.update(True, req, 22., False, False, _feedback(accel=-0.47))
      if decel:
        latched_at = i
        latched_req = req
        latched_precharge = precharge
        self.assertEqual(gas, CarControllerParams.INACTIVE_GAS)
        break
    assert latched_at is not None
    assert crossed_60_at is not None
    assert latched_req is not None
    self.assertLessEqual(latched_at - crossed_60_at, 8)
    self.assertGreater(latched_req, -0.80)
    self.assertFalse(latched_precharge)

    # Exact float boundary: accel = -0.60, a_meas = -0.50 (-0.50 - (-0.60) = 0.09999999999999998) latches in ~0.15 s
    cmd_edge = _ready(rolling=True)
    edge_latched = next((i for i in range(15) if cmd_edge.update(True, -0.60, 22., False, False, _feedback(accel=-0.50))[2]), None)
    assert edge_latched is not None
    self.assertLessEqual(edge_latched, 8)

    # Uphill gentle / gravity-covered decel and sub-margin dips must NOT latch D=1
    for req, a_meas in ((-0.35, -0.45), (-0.65, -0.70), (-0.55, -0.47), (-0.60, -0.55)):
      with self.subTest(req=req, a_meas=a_meas):
        cmd_no = _ready(rolling=True)
        for _ in range(30):
          self.assertFalse(cmd_no.update(True, req, 22., False, False, _feedback(accel=a_meas))[2])

    # Brief (< 0.14 s) dip to -0.70 followed by recovery to -0.40 resets timer and must NOT latch
    cmd_dip = _ready(rolling=True)
    for req in ([-0.70] * 5 + [-0.40] * 5 + [-0.70] * 5):
      self.assertFalse(cmd_dip.update(True, req, 22., False, False, _feedback(accel=-0.47))[2])

    # Invalid 0x213 accel (Fault +17.905 / zero-frame -17.9) must NOT trigger MIN_GAS saturation latch
    for bad_accel in (17.905, -17.9):
      with self.subTest(bad_accel=bad_accel):
        cmd_bad = _ready(rolling=True)
        for _ in range(15):
          self.assertFalse(cmd_bad.update(True, -0.80, 22., False, False, _feedback(accel=bad_accel))[2])
