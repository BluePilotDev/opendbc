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
    # 0.75 m/s² shortfall reaches 0.3 m/s in 20 frames at 50 Hz.
    for _ in range(19):
      self.assertFalse(cmd.update(True, -0.8, 25., False, False, _feedback())[2])
    _, brake, decel, _, precharge = cmd.update(True, -0.8, 25., False, False, _feedback())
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
