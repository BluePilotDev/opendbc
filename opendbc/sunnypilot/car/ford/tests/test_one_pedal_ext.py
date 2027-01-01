import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.sunnypilot.car.ford.bluepilot.one_pedal_ext import OnePedalExt
from opendbc.sunnypilot.car.ford.bluepilot.values_bp import FordSafetyFlagsBP

APIM = dict.fromkeys(("DistToStopover_L_Actl", "StopoverType_D_Stat", "ExtLghtDsply_D_Stat", "ExtLghtRight_D_RqMnu",
                      "AutoLghtOvrrd_B_RqDrv", "ExtLghtRear_D_RqMnu", "ExtLghtLeft_D_RqMnu", "ExtLghtFront_D_RqMnu",
                      "GoTEditMnte_T_RqMnu", "GoTEditHr_T_RqMnu", "BpApimByte2", "OnePdlDrv_B_RqTgl", "BpApimByte6",
                      "BpApimByte7Lo"), 0)


def run(driver, engaged, taps=(), other=(), answers=True, frames=3000):
  """A car that toggles just after a pulse ends. Returns (its final state, frames of the presses)."""
  ext = OnePedalExt(structs.CarParamsSP(safetyParam=int(FordSafetyFlagsBP.ONE_PEDAL_AUTO)))
  packer, can = CANPacker("ford_lincoln_base_pt"), NS(main=0)
  car, flip, pressed, presses = driver, None, False, []
  for frame in range(frames):
    t = frame / 100
    tapped = any(frame == int(x * 100) for x in taps)
    if tapped or any(frame == int(x * 100) for x in other):
      car = not car
    CS = NS(bp=NS(one_pedal_state=car, apim_tapped=tapped, apim_frame=dict(APIM) if frame % 100 == 37 else None))
    CC = NS(enabled=any(a <= t < b for a, b in engaged))
    for _, dat, _ in ext.update(CC, CS, packer, can, frame):
      bit = dat[6] & 1
      if bit:
        presses.append(frame)
      elif pressed and answers:
        flip = frame + 6
      pressed = bool(bit)
    if frame == flip:
      car = not car
  return car, presses


class TestOnePedalExt(unittest.TestCase):
  def _check(self, final, count, **kwargs):
    car, presses = run(**kwargs)
    self.assertEqual((car, len(presses)), (final, count))

  def test_off_is_turned_on_then_back_off(self):
    self._check(False, 2, driver=False, engaged=[(2, 10)])

  def test_on_is_left_alone(self):
    self._check(True, 0, driver=True, engaged=[(2, 10)])

  def test_brief_engagement_is_restored(self):
    self._check(False, 2, driver=False, engaged=[(2.3, 2.6)])

  def test_quick_reengage_is_restored_at_the_end(self):
    self.assertFalse(run(driver=False, engaged=[(2, 10), (10.3, 20)])[0])

  def test_a_driver_tap_keeps_the_drivers_choice(self):
    self._check(False, 1, driver=False, engaged=[(2, 10)], taps=(5,))
    self._check(True, 1, driver=False, engaged=[(2, 10)], taps=(5, 7))

  def test_a_change_from_elsewhere_is_not_undone(self):
    self._check(False, 1, driver=False, engaged=[(2, 10)], other=(5,))

  def test_a_car_that_does_not_answer_gets_two_tries(self):
    self._check(False, 2, driver=False, engaged=[(2, 10)], answers=False)


if __name__ == "__main__":
  unittest.main()
