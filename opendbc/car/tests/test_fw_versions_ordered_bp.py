"""BluePilot: the ordered firmware query asks a car's own brand even when another brand's answers, through a
fuzzy fallback, already name one car (fw_versions.get_fw_versions_ordered)."""
import unittest
from unittest.mock import patch

from opendbc.car import fw_versions
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu

# A 2021 Mach-E's start: Mazda's F188 query is answered by the Ford modules and asked first (5 of its 6
# addresses present against Ford's 5 of 7); Ford's VIN fallback then names the Mach-E from no Ford answers
MACHE_VIN = "3FMTK3R76MMA00000"  # made up: a 2021 Mach-E model code, not a real car
MAZDA_ANSWERS = [(Ecu.eps, 0x730, b"LJ9C-14D003-GA\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00")]
FORD_ANSWERS = [(Ecu.eps, 0x730, b"LJ9C-14D003-GA\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00")]


def _fw(brand, answers):
  out = []
  for ecu, addr, version in answers:
    f = CarParams.CarFw()
    f.ecu, f.address, f.fwVersion, f.brand = ecu, addr, version, brand
    out.append(f)
  return out


class TestOrderedQueryAsksTheCarsBrand(unittest.TestCase):
  def test_a_match_from_another_brands_answers_does_not_end_the_query(self):
    asked = []

    def fake_get_fw_versions(*args, query_brand=None, **kwargs):
      asked.append(query_brand)
      return _fw(query_brand, {"mazda": MAZDA_ANSWERS, "ford": FORD_ANSWERS}.get(query_brand, []))

    with patch.object(fw_versions, "get_brand_ecu_matches", return_value={"mazda": [True] * 5 + [False],
                                                                          "ford": [True] * 5 + [False] * 2}), \
         patch.object(fw_versions, "get_fw_versions", side_effect=fake_get_fw_versions):
      car_fw = fw_versions.get_fw_versions_ordered(lambda wait_for_one=False: [], lambda msgs: None, lambda obd: None, MACHE_VIN, set())

    self.assertEqual(asked, ["mazda", "ford"])
    self.assertTrue("ford" in {f.brand for f in car_fw})

  def test_a_match_from_the_brand_just_asked_still_ends_the_query(self):
    asked = []

    def fake_get_fw_versions(*args, query_brand=None, **kwargs):
      asked.append(query_brand)
      return _fw(query_brand, FORD_ANSWERS if query_brand == "ford" else [])

    with patch.object(fw_versions, "get_brand_ecu_matches", return_value={"ford": [True] * 5 + [False] * 2,
                                                                          "mazda": [True] * 4 + [False] * 2}), \
         patch.object(fw_versions, "get_fw_versions", side_effect=fake_get_fw_versions):
      fw_versions.get_fw_versions_ordered(lambda wait_for_one=False: [], lambda msgs: None, lambda obd: None, MACHE_VIN, set())

    self.assertEqual(asked, ["ford"])


if __name__ == "__main__":
  unittest.main()
