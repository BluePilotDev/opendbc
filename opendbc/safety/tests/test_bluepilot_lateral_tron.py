#!/usr/bin/env python3
"""BluePilot: its steering check on the 16-byte Fords' safety mode (FordSafetyFlags.TRON: the 2024-26 F-150, the 2025-26
Explorer and Aviator). The library's
tests of the check (opendbc/bluepilot_lateral/safety/tests/) over this tree's 16-byte Ford test class, so the whole
Ford suite, the 16-byte lengths and the zero tail run with the BP_LATERAL bit set: without path angle, as car init
sets it for this truck's steering module today, and with it, for a row whose switch is on."""
import unittest

from opendbc.bluepilot_lateral.safety.tests.test_ford_bluepilot import BluePilotLateralTests
from opendbc.safety.tests import test_ford


class TestFordBluePilotCurvatureOnlyCANFDTronSafety(BluePilotLateralTests, test_ford.TestFordCANFDTronSafety):
  CANFD = True
  PATH_ANGLE = False


class TestFordBluePilotCANFDTronSafety(BluePilotLateralTests, test_ford.TestFordCANFDTronSafety):
  CANFD = True


if __name__ == "__main__":
  unittest.main()
