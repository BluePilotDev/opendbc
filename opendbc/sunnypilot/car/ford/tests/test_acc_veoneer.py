import unittest
from types import SimpleNamespace as NS

from opendbc.car.ford.values import CAR
from opendbc.sunnypilot.car.ford.bluepilot.acc_veoneer import (
  AUTO_RESUME_ACTIVE, AUTO_RESUME_OFF, AUTO_RESUME_PENDING, AccCommandVeoneer, AutoResumeExt,
)


def _fb(accel=0.0, propulsion_at_min=False, brake_at_min=True, brake_active=False):
  return {"accel": accel, "propulsion_at_min": propulsion_at_min, "brake_at_min": brake_at_min, "brake_active": brake_active}


class TestVeoneerAcc(unittest.TestCase):
  def test_veoneer_brake_latch_release_and_invalid_accel_guard(self):
    cmd = AccCommandVeoneer()
    for _ in range(40):
      cmd.update(True, 0.0, 20.0, False, False, _fb(accel=0.0))
    _, _, d, _ = cmd.update(True, -1.0, 20.0, False, False, _fb(accel=0.0, propulsion_at_min=True))
    self.assertTrue(d)
    _, _, d, _ = cmd.update(True, 0.5, 20.0, False, False, _fb(accel=17.905, brake_at_min=True))
    self.assertTrue(d)
    _, _, d, _ = cmd.update(True, 0.5, 20.0, False, False, _fb(accel=-0.2, brake_at_min=True))
    self.assertFalse(d)

    for _ in range(40):
      cmd.update(True, 0.0, 25.0, False, False, _fb(accel=0.0))
    _, _, d, _ = cmd.update(True, -1.0, 25.0, False, False, _fb(accel=-0.5, propulsion_at_min=True))
    self.assertTrue(d)
    _, _, d, _ = cmd.update(True, 0.0, 25.0, False, False, _fb(accel=0.0, brake_active=True, brake_at_min=False),
                            is_coasting=True)
    self.assertFalse(d)
    for _ in range(25):
      _, _, d, _ = cmd.update(True, -1.0, 25.0, False, False, _fb(accel=-0.2, propulsion_at_min=True), is_coasting=True)
    self.assertTrue(d)

  def test_f150_auto_resume_pending_active_and_fallback(self):
    cp_f150 = NS(openpilotLongitudinalControl=True, carFingerprint=CAR.FORD_F_150_MK14)
    ar = AutoResumeExt(cp_f150)
    cc_stop = NS(longActive=True, cruiseControl=NS(resume=False))
    cs_stop = NS(acc_feedback={"stopped": True}, out=NS(cruiseState=NS(standstill=True)))
    for _ in range(5):
      req, stopping = ar.update_acc(cc_stop, cs_stop, True)
      self.assertEqual((req, stopping), (AUTO_RESUME_PENDING, True))
    # Resume requested -> suppresses 0x083 RES for 0.30 s (30 frames at 100 Hz) while sending AccAutoResum_D_Rq=2, S=0
    cc_res = NS(longActive=True, cruiseControl=NS(resume=True))
    suppressed = [ar.suppress_resume_button(cc_res, cs_stop) for _ in range(35)]
    self.assertEqual(suppressed[:30], [True] * 30)
    self.assertEqual(suppressed[30:], [False] * 5)
    req, stopping = ar.update_acc(cc_res, cs_stop, True)
    self.assertEqual((req, stopping), (AUTO_RESUME_ACTIVE, False))

    ar_other = AutoResumeExt(NS(openpilotLongitudinalControl=True, carFingerprint=CAR.FORD_EXPLORER_MK6))
    self.assertFalse(ar_other.suppress_resume_button(cc_res, cs_stop))
    self.assertEqual(ar_other.update_acc(cc_stop, cs_stop, True), (AUTO_RESUME_OFF, True))
