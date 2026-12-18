"""BluePilot: the Fords whose camera sends 16-byte lane messages are recognized by their firmware.

The F-150 identities are the firmware answers logged at start-up on a 2025 F-150 and a
2026 F-150, and the 2025 truck's answers with its radar and camera as its vehicle
record has them as built. The Explorer identities are built from the vehicle records of the 2025-26 Explorer and Aviator
(no log of one exists): their steering module, camera and radar answer on the camera's bus, the ABS (on FD1, the
others on FD3, as on the 2024-26 F-150) on the OBD port only.
"""
import unittest

from opendbc.car.ford.values import CAR
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.structs import CarParams
from opendbc.sunnypilot.car.ford.fingerprints_ext import match_vin_to_car

Ecu = CarParams.Ecu
ADDRS = {Ecu.eps: 0x730, Ecu.abs: 0x760, Ecu.fwdCamera: 0x706, Ecu.fwdRadar: 0x764, Ecu.engine: 0x7e0,
         Ecu.shiftByWire: 0x732, Ecu.debug: 0x7d0}
VIN_UNKNOWN = "0" * 17
# the 16-byte platforms by name (values.py), so the tests read the same on a tree without them
F150_16, EXPLORER_16 = "FORD_F_150_MK14_5", "FORD_EXPLORER_MK6_5"


def car_fw(bus0: dict, bus1: dict) -> list[CarParams.CarFw]:
  """The F188 answers as the firmware query logs them: bus 0 (the camera's bus) used for matching, bus 1 (the OBD port)
  logged only."""
  fw = []
  for bus, answers, logging in ((0, bus0, False), (1, bus1, True)):
    for ecu, part in answers.items():
      fw.append(CarParams.CarFw(ecu=ecu, address=ADDRS[ecu], subAddress=0, fwVersion=part.encode().ljust(24, b"\x00"),
                                request=[b"\x22\xf1\x88"], brand="ford", bus=bus, logging=logging, obdMultiplexing=True))
  return fw


F150_2025 = car_fw({Ecu.eps: "RL14-14D003-AC", Ecu.fwdRadar: "SJ8T-14D049-AB", Ecu.fwdCamera: "SJ8T-14H102-ABR"},
                   {Ecu.eps: "RL14-14D003-AC", Ecu.fwdRadar: "SJ8T-14D049-AB", Ecu.fwdCamera: "SJ8T-14H102-ABR",
                    Ecu.abs: "SL34-2D053-AH", Ecu.engine: "SL3A-14C204-AGH", Ecu.shiftByWire: "RL3P-7P470-AH",
                    Ecu.debug: "PU5T-14G676-LC"})
F150_2026 = car_fw({Ecu.eps: "RL14-14D003-AC", Ecu.fwdRadar: "SJ8T-14D049-AB", Ecu.fwdCamera: "SJ8T-14H102-ABR"},
                   {Ecu.eps: "RL14-14D003-AC", Ecu.fwdRadar: "SJ8T-14D049-AB", Ecu.fwdCamera: "SJ8T-14H102-ABR",
                    Ecu.abs: "TL34-2D053-AD", Ecu.engine: "TL3A-14C204-AAF", Ecu.shiftByWire: "RL3P-7P470-AH"})
# the 2025 truck's answers with the radar and camera its vehicle record has as built
F150_2025_AS_BUILT = car_fw({Ecu.eps: "RL14-14D003-AC", Ecu.fwdRadar: "RB5T-14D049-AB", Ecu.fwdCamera: "SJ8T-14H102-ABG"},
                            {Ecu.eps: "RL14-14D003-AC", Ecu.fwdRadar: "RB5T-14D049-AB", Ecu.fwdCamera: "SJ8T-14H102-ABG",
                             Ecu.abs: "SL34-2D053-AH"})
# (steering module, ABS, camera, radar) of each vehicle record: the 2025 Explorer, two 2026 Explorers, two 2025 Aviators
EXPLORER_RECORDS = {
  "Explorer 2025": ("R1MC-14D003-AH", "R1MC-2D053-AR", "RC5T-14H102-ABN", "RB5T-14D049-AB"),
  "Explorer 2026": ("R1MC-14D003-AH", "V1MC-2D053-AB", "TJ8T-14H102-ABH", "SJ8T-14D049-AB"),
  "Explorer 2026, ABS -AA": ("R1MC-14D003-AH", "V1MC-2D053-AA", "TJ8T-14H102-ABH", "SJ8T-14D049-AB"),
  "Aviator 2025": ("R1MC-14D003-AH", "R1MC-2D053-AR", "RC5T-14H102-ABN", "RB5T-14D049-AB"),
  "Aviator 2025, V1MC": ("V1MC-14D003-AA", "R1MC-2D053-AR", "RC5T-14H102-ABN", "RB5T-14D049-AB"),
}


def explorer_fw(eps: str, abs_: str, camera: str, radar: str, abs_on_bus0: bool = False) -> list[CarParams.CarFw]:
  bus0 = {Ecu.eps: eps, Ecu.fwdCamera: camera, Ecu.fwdRadar: radar}
  bus1 = {**bus0, Ecu.abs: abs_}
  if abs_on_bus0:
    bus0[Ecu.abs] = abs_
  return car_fw(bus0, bus1)


class TestSixteenByteIdentities(unittest.TestCase):
  def test_the_2024_26_f150s_match_their_16_byte_platform(self):
    for name, fw in (("2025 F-150", F150_2025), ("2026 F-150", F150_2026), ("2025 F-150 as built", F150_2025_AS_BUILT)):
      with self.subTest(name):
        self.assertEqual(match_fw_to_car(fw, VIN_UNKNOWN, log=False), (True, {F150_16}))

  def test_the_2025_26_explorers_match_their_16_byte_platform_never_the_2020_24s(self):
    for name, parts in EXPLORER_RECORDS.items():
      for abs_on_bus0 in (False, True):  # the ABS answering on the camera's bus too, as the synthetic identity has it
        with self.subTest(name, abs_on_bus0=abs_on_bus0):
          exact, matches = match_fw_to_car(explorer_fw(*parts, abs_on_bus0=abs_on_bus0), VIN_UNKNOWN, log=False)
          self.assertEqual((exact, matches), (True, {EXPLORER_16}))
          self.assertNotIn(str(CAR.FORD_EXPLORER_MK6), matches)

  def test_the_unread_2025_explorer_strategies_select_no_platform(self):
    # R1MC-14D003-AE / -AF / -AG: earlier 2025 strategies whose receive is not read. Ford's fuzzy rule alone would take
    # them for the 16-byte platform (platform code 1MC, year R) and car init would arm the 16-byte mode; a 16-byte
    # platform needs its steering module's strategy listed exactly, so they match nothing and stay unrecognized
    for level in ("AE", "AF", "AG"):
      for abs_on_bus0 in (False, True):
        with self.subTest(level=level, abs_on_bus0=abs_on_bus0):
          fw = explorer_fw(f"R1MC-14D003-{level}", *EXPLORER_RECORDS["Explorer 2025"][1:], abs_on_bus0=abs_on_bus0)
          self.assertEqual(match_fw_to_car(fw, VIN_UNKNOWN, log=False)[1], set())

  def test_an_unlisted_camera_or_radar_level_still_matches_by_ford_s_fuzzy_rule(self):
    # only the steering module must be listed exactly: a camera or radar level not yet listed (over the air) keeps the car
    for platform, eps, camera, radar in ((F150_16, "RL14-14D003-AC", "SJ8T-14H102-ABZ", "SJ8T-14D049-AC"),
                                         (EXPLORER_16, "V1MC-14D003-AA", "RC5T-14H102-ABZ", "RB5T-14D049-AC"),
                                         (EXPLORER_16, "R1MC-14D003-AH", "TJ8T-14H102-ABZ", "SJ8T-14D049-AC")):
      for cam, rad in ((camera, None), (None, radar), (camera, radar)):
        with self.subTest(eps=eps, camera=cam, radar=rad):
          bus0 = {Ecu.eps: eps, Ecu.fwdCamera: cam or ("SJ8T-14H102-ABR" if platform == F150_16 else "RC5T-14H102-ABN"),
                  Ecu.fwdRadar: rad or ("SJ8T-14D049-AB" if platform == F150_16 else "RB5T-14D049-AB")}
          self.assertEqual(match_fw_to_car(car_fw(bus0, bus0), VIN_UNKNOWN, log=False), (False, {platform}))

  def test_an_unlisted_steering_module_level_selects_no_16_byte_platform(self):
    for eps, camera, radar in (("RL14-14D003-AD", "SJ8T-14H102-ABR", "SJ8T-14D049-AB"),
                               ("V1MC-14D003-AB", "RC5T-14H102-ABN", "RB5T-14D049-AB"),
                               ("R1MC-14D003-AJ", "TJ8T-14H102-ABH", "SJ8T-14D049-AB")):
      with self.subTest(eps=eps):
        bus0 = {Ecu.eps: eps, Ecu.fwdCamera: camera, Ecu.fwdRadar: radar}
        self.assertEqual(match_fw_to_car(car_fw(bus0, bus0), VIN_UNKNOWN, log=False)[1], set())

  def test_the_2025_26_expedition_and_navigator_stay_unrecognized(self):
    # RL14-14D003-AC and the F-150's cameras, but an SL1T radar (eight vehicle records): no row (data files RL14-14D007-AE /
    # -EE), on no platform, exact or fuzzy
    for camera in ("SJ8T-14H102-ABR", "SJ8T-14H102-ABS", "SJ8T-14H102-ABM"):
      with self.subTest(camera=camera):
        bus0 = {Ecu.eps: "RL14-14D003-AC", Ecu.fwdRadar: "SL1T-14D049-AA", Ecu.fwdCamera: camera}
        self.assertEqual(match_fw_to_car(car_fw(bus0, {**bus0, Ecu.abs: "TL1C-2D053-AB"}), VIN_UNKNOWN, log=False)[1], set())

  def test_no_vin_fallback_for_them(self):
    # the VIN fallback has no 2024-26 F-150 and no 2025-26 Explorer: a car whose firmware matches nothing stays unrecognized
    for vin in ("1FTFW3L51SKXXXXXX", "1FMUK8KH9SGXXXXXX", "1FMWK8GC7TGXXXXXX", "5LM5J9XC2SGXXXXXX"):
      with self.subTest(vin=vin):
        self.assertEqual(match_vin_to_car(vin), set())


if __name__ == "__main__":
  unittest.main()
