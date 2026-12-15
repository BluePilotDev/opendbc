import random
import unittest

from opendbc.can.dbc import DBC as CANDBC
from opendbc.car import DT_CTRL, Bus, gen_empty_fingerprint
from opendbc.car.structs import CarControl, CarControlSP, CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC, FW_QUERY_CONFIG, FW_PATTERN, FordFlags, FordSafetyFlags, get_platform_codes, match_fw_to_car_fuzzy
from opendbc.car.ford.fingerprints import FW_VERSIONS
from opendbc.sunnypilot.car.ford.fingerprints_ext import VIN_PLATFORMS
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.testing import fuzzy_test, parameterized
from opendbc.sunnypilot.car.ford.bluepilot.mads_main_off import MadsMainOffExt


def ford_state(CI: CarInterface) -> CarState:
  """The interface's car state as Ford's own, which carries BluePilot's fields (narrows the type for ty)."""
  CS = CI.CS
  assert isinstance(CS, CarState)
  return CS


Ecu = CarParams.Ecu


ECU_ADDRESSES = {
  Ecu.eps: 0x730,          # Power Steering Control Module (PSCM)
  Ecu.abs: 0x760,          # Anti-Lock Brake System (ABS)
  Ecu.fwdRadar: 0x764,     # Cruise Control Module (CCM)
  Ecu.fwdCamera: 0x706,    # Image Processing Module A (IPMA)
  Ecu.engine: 0x7E0,       # Powertrain Control Module (PCM)
  Ecu.shiftByWire: 0x732,  # Gear Shift Module (GSM)
  Ecu.debug: 0x7D0,        # Accessory Protocol Interface Module (APIM)
}


ECU_PART_NUMBER = {
  Ecu.eps: [
    b"14D003",
  ],
  Ecu.abs: [
    b"2D053",
  ],
  Ecu.fwdRadar: [
    b"14D049",
  ],
  Ecu.fwdCamera: [
    b"14F397",  # Ford Q3
    b"14H102",  # Ford Q4
  ],
}


class TestFordCarState(unittest.TestCase):  # BluePilot
  def test_the_steering_frames_the_panda_returned_reach_the_car_state_in_order(self):
    """pandad returns each frame the panda put on the bus on its bus + 0x80 and each one it refused on its bus + 0xC0, in
    the order the panda handled them; the car state keeps the steering frames among them, bytes and which (for BluePilot
    lateral's ledger), and counts the refused ones as before. Other messages and other buses are left out."""
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.interface import CarInterface
    CP = CarInterface.get_non_essential_params(CAR.FORD_EXPLORER_MK6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FORD_EXPLORER_MK6)
    CI = CarInterface(CP, CP_SP)
    frames = [CanData(0x3D3, b'\x01' * 8, 0x80), CanData(0x083, b'\x02' * 8, 0xC0), CanData(0x3D3, b'\x03' * 8, 0xC0),
              CanData(0x3D3, b'\x04' * 8, 0x82), CanData(0x3D3, b'\x05' * 8, 0x80)]
    CI.update([(10_000_000, frames)])
    self.assertEqual(ford_state(CI).steering_returns, [(b'\x01' * 8, True), (b'\x03' * 8, False), (b'\x05' * 8, True)])
    self.assertEqual(ford_state(CI).steering_tx_blocked, 1)

  def test_update_takes_one_packet_as_comma_does(self):
    """comma's car interfaces take one CAN packet (timestamp, frames) as well as a list of them (CANParser.update wraps a
    single one), and upstream's test_models hands update one packet a step (test_car_interface). The Ford interface reads
    the packets itself first (the refused steering frames): it takes both forms alike."""
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.interface import CAN_REJECTED_BUS_OFFSET, CarInterface
    CP = CarInterface.get_non_essential_params(CAR.FORD_EXPLORER_MK6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FORD_EXPLORER_MK6)
    frames = [CanData(0x3D3, b"\x01" * 8, CAN_REJECTED_BUS_OFFSET), CanData(0x083, bytes(8), CAN_REJECTED_BUS_OFFSET)]
    one, many = CarInterface(CP, CP_SP), CarInterface(CP, CP_SP)
    for i in range(3):
      one.update((i * 10_000_000, frames))
      many.update([(i * 10_000_000, frames)])
    self.assertEqual((ford_state(one).steering_tx_blocked, ford_state(many).steering_tx_blocked), (3, 3))
    self.assertEqual(getattr(one.CS, "steering_returns", None), getattr(many.CS, "steering_returns", None))

  def test_the_explorers_limit_status_is_read_from_0x417(self):
    """The 2020-24 Explorer's steering module sends its limit status on 0x417 byte 2 bits 5-6, on every change and
    once a second, and its 0x3CC status is always 0: the car state reads it there,
    holds it between frames, and has none before the first frame. Not on a module that doesn't send it there."""
    from opendbc.can import CANPacker
    from opendbc.car import Bus
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import DBC
    from opendbc.bluepilot_lateral.core.strategy import DID_DATA_FILE, DID_STRATEGY
    from opendbc.bluepilot_lateral.tests.harness import ford_fw_entries

    def interface(car, module):
      CP = CarInterface.get_non_essential_params(car)
      CP.carFw = ford_fw_entries({DID_STRATEGY: module[0].encode() + b"\x00" * 10, DID_DATA_FILE: module[1].encode() + b"\x00" * 9})
      return CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, car)), CANPacker(DBC[CP.carFingerprint][Bus.pt])

    CI, packer = interface(CAR.FORD_EXPLORER_MK6, ("L1MC-14D003-AL", "MB5C-14D007-BA"))
    CI.update([(0, [])])
    self.assertIsNone(ford_state(CI).pscm_limit)
    t = 0
    for limit in (0, 1, 2, 3, 0):
      addr, dat, bus = packer.make_can_msg("TrailerAid_Data2", 0, {"LatCtlLim_D_Stat_417": limit, "LatCtlSte_D_Stat_417": 2,
                                                                   "SelDrvMdeSte_D_Stat": 1, "EsaOn_B_Stat": 1})
      self.assertEqual((dat[2] >> 5) & 3, limit)  # byte 2 bits 5-6, as the module sends it
      self.assertEqual((dat[2] >> 2) & 7, 2)      # and its control status in bits 2-4
      t += 10_000_000
      CI.update([(t, [CanData(addr, dat, bus)])])
      for _ in range(5):  # no frame for 50 ms: held
        t += 10_000_000
        CI.update([(t, [])])
        self.assertEqual(ford_state(CI).pscm_limit, limit)
    for car, module in ((CAR.FORD_EXPLORER_MK6, ("P1MC-14D003-AA", "PB5C-14D007-NB")), (CAR.FORD_F_150_MK14, ("ML3V-14D003-BD", "ML34-14D007-EDL"))):
      CI, packer = interface(car, module)
      addr, dat, bus = packer.make_can_msg("TrailerAid_Data2", 0, {"LatCtlLim_D_Stat_417": 2})
      CI.update([(10_000_000, [CanData(addr, dat, bus)])])
      self.assertIsNone(ford_state(CI).pscm_limit, module)

  def test_the_explorers_limit_status_ages_out_when_0x417_stops(self):
    """0x417 comes on every change and once a second, so a held status is exact while its frames come; when they stop
    the status is no longer known: none once its last frame is 3 s old (three of the module's periods), as before the
    first frame, so the health check does not leave every later frame out for the rest of the drive."""
    from opendbc.can import CANPacker
    from opendbc.car import Bus
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import DBC
    from opendbc.bluepilot_lateral.core.strategy import DID_DATA_FILE, DID_STRATEGY
    from opendbc.bluepilot_lateral.tests.harness import ford_fw_entries
    CP = CarInterface.get_non_essential_params(CAR.FORD_EXPLORER_MK6)
    CP.carFw = ford_fw_entries({DID_STRATEGY: b"L1MC-14D003-AL" + b"\x00" * 10, DID_DATA_FILE: b"MB5C-14D007-BA" + b"\x00" * 9})
    CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.FORD_EXPLORER_MK6))
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    addr, dat, bus = packer.make_can_msg("TrailerAid_Data2", 0, {"LatCtlLim_D_Stat_417": 2, "LatCtlSte_D_Stat_417": 2})
    t = 0
    for _ in range(3):  # once a second, status 2 (the module at its limit), then the frames stop
      for k in range(100):
        t += 10_000_000
        CI.update([(t, [CanData(addr, dat, bus)] if k == 0 else [])])
        self.assertEqual(ford_state(CI).pscm_limit, 2)
    for _ in range(200):  # 1.00 to 2.99 s after the last frame: still held
      t += 10_000_000
      CI.update([(t, [])])
      self.assertEqual(ford_state(CI).pscm_limit, 2)
    for _ in range(300):  # 3 s and more: no status
      t += 10_000_000
      CI.update([(t, [])])
      self.assertIsNone(ford_state(CI).pscm_limit)
    t += 10_000_000
    CI.update([(t, [CanData(addr, dat, bus)])])  # the frames come back
    self.assertEqual(ford_state(CI).pscm_limit, 2)

  def test_a_logged_limit_reaches_the_car_state(self):
    """A logged 2021 Explorer drive (tests/data/explorer_0x417_limit.csv): its module reached its limit with openpilot
    steering and no driver input, and the build that drove it never knew (its limit read "unknown" throughout).
    Every logged 0x417 frame through the car state at 100 Hz: the limit and control
    status it holds equal the module's last frame on every tick, and it holds the limit at 2 for the module's 1.0 s."""
    from pathlib import Path
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.interface import CarInterface
    from opendbc.bluepilot_lateral.core.strategy import DID_DATA_FILE, DID_STRATEGY
    from opendbc.bluepilot_lateral.tests.harness import ford_fw_entries
    frames = [(int(t), bytes.fromhex(d)) for t, d in (line.split(",") for line in
              (Path(__file__).parent / "data" / "explorer_0x417_limit.csv").read_text().splitlines()[4:])]
    CP = CarInterface.get_non_essential_params(CAR.FORD_EXPLORER_MK6)
    CP.carFw = ford_fw_entries({DID_STRATEGY: b"L1MC-14D003-AL" + b"\x00" * 10, DID_DATA_FILE: b"MB5C-14D007-BA" + b"\x00" * 9})
    CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.FORD_EXPLORER_MK6))
    last, at_limit, i = None, 0, 0
    for tick in range(frames[0][0] // 10, 60_000 // 10):
      now = []
      while i < len(frames) and frames[i][0] // 10 <= tick:
        now.append(CanData(0x417, frames[i][1], 0))
        last = frames[i][1]
        i += 1
      CI.update([(tick * 10_000_000, now)])
      if last is not None:
        self.assertEqual(getattr(CI.CS, "pscm_limit", None), (last[2] >> 5) & 3, tick)
        self.assertEqual(getattr(CI.CS, "pscm_lc_state", None), (last[2] >> 2) & 7, tick)
        at_limit += 3400 <= tick < 3600 and getattr(CI.CS, "pscm_limit", None) == 2
    self.assertEqual(at_limit, 70)  # 34.0-36.0 s: 0.70 s at 2 in all, the module's own spans (34.418-35.468 s, flickering)

  def test_the_modules_lane_centering_status(self):
    """The steering module's control status (LatCtlSte_D_Stat's values) for openpilot's own Lane_Assist_Data1
    (bluepilot/lka_ext.py): 0x3CC on CAN FD; 0x417 byte 2 bits 2-4 on the 2020-24 Explorer's programs, whose 0x3CC
    carries none, held between frames; none on any other module"""
    from opendbc.can import CANPacker
    from opendbc.car import Bus
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import DBC
    from opendbc.bluepilot_lateral.core.strategy import DID_DATA_FILE, DID_STRATEGY
    from opendbc.bluepilot_lateral.tests.harness import ford_fw_entries

    def interface(car, module):
      CP = CarInterface.get_non_essential_params(car)
      CP.carFw = ford_fw_entries({DID_STRATEGY: module[0].encode() + b"\x00" * 10, DID_DATA_FILE: module[1].encode() + b"\x00" * 9})
      return CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, car)), CANPacker(DBC[CP.carFingerprint][Bus.pt])

    for state in range(5):
      CI, packer = interface(CAR.FORD_EXPLORER_MK6, ("L1MC-14D003-AL", "MB5C-14D007-BA"))
      CI.update([(0, [])])
      self.assertIsNone(getattr(CI.CS, "pscm_lc_state", None))
      addr, dat, bus = packer.make_can_msg("TrailerAid_Data2", 0, {"LatCtlSte_D_Stat_417": state, "LatCtlLim_D_Stat_417": 1})
      CI.update([(10_000_000, [CanData(addr, dat, bus)])])
      CI.update([(20_000_000, [])])
      self.assertEqual(getattr(CI.CS, "pscm_lc_state", None), state)
      CI, packer = interface(CAR.FORD_F_150_MK14, ("ML3V-14D003-BD", "ML34-14D007-EDL"))
      addr, dat, bus = packer.make_can_msg("Lane_Assist_Data3_FD1", 0, {"LatCtlSte_D_Stat": state})
      for t in (10_000_000, 20_000_000):  # the car state's first update after start is its own
        CI.update([(t, [CanData(addr, dat, bus)])])
      self.assertEqual(getattr(CI.CS, "pscm_lc_state", None), state)
    CI, packer = interface(CAR.FORD_EXPLORER_MK6, ("P1MC-14D003-AA", "PB5C-14D007-NB"))
    addr, dat, bus = packer.make_can_msg("TrailerAid_Data2", 0, {"LatCtlSte_D_Stat_417": 2})
    CI.update([(10_000_000, [CanData(addr, dat, bus)])])
    self.assertIsNone(getattr(CI.CS, "pscm_lc_state", None))

  def test_the_panda_reads_0x417_only_where_the_module_sends_it_there(self):
    """BluePilot's safety bit 0x100 (the panda reads the module's lane-centering status on 0x417, modes/ford.h): set
    at car init on the modules that send it there, never on CAN FD nor on another module"""
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.ford.interface import CarInterface
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    from opendbc.bluepilot_lateral.core.strategy import DID_DATA_FILE, DID_STRATEGY
    from opendbc.bluepilot_lateral.tests.harness import ford_fw_entries
    FORD_SAFETY_BP_STATUS_417 = 0x100  # interfaces_ext.FORD_SAFETY_BP_STATUS_417, modes/ford.h FORD_PARAM_BP_STATUS_417
    for car, module, expected in ((CAR.FORD_EXPLORER_MK6, ("L1MC-14D003-AL", "MB5C-14D007-BA"), True),
                                  (CAR.FORD_EXPLORER_MK6, ("P1MC-14D003-AA", "PB5C-14D007-NB"), False),
                                  (CAR.FORD_F_150_MK14, ("ML3V-14D003-BD", "ML34-14D007-EDL"), False)):
      for alpha_long in (False, True):
        car_fw = ford_fw_entries({DID_STRATEGY: module[0].encode() + b"\x00" * 10, DID_DATA_FILE: module[1].encode() + b"\x00" * 9})
        CP = CarInterface.get_params(car, gen_empty_fingerprint(), car_fw, alpha_long, False, False)
        CP.carFw = car_fw  # as car_helpers.get_car sets it, before car init
        setup_interfaces(CarInterface, CP, CarInterface.get_params_sp(CP, car, gen_empty_fingerprint(), car_fw, alpha_long, False, False))
        self.assertEqual(bool(CP.safetyConfigs[-1].safetyParam & FORD_SAFETY_BP_STATUS_417), expected, (module, alpha_long))

  def test_the_panda_and_the_car_code_read_0x417_from_one_firmware_list(self):
    """The panda's 0x417 bit and the car code's own reads of the module's status decide from the same list: the one car
    init leaves in CarParams.carFw, with the part numbers the module last answered given back when it missed them at
    this start. An Explorer whose module misses F188 at a start (strategy given back from the last answer) otherwise
    stops its own Lane_Assist_Data1 while idle with the panda still blocking the camera's: nothing reaches the module"""
    from typing import Any
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.ford.carcontroller import CarController
    from opendbc.car.ford.interface import CarInterface
    from opendbc.bluepilot_lateral.core.strategy import DID_DATA_FILE, DID_STRATEGY
    from opendbc.bluepilot_lateral.hosts.sunnypilot.safety_param import LAST_ANSWER_PARAM
    from opendbc.bluepilot_lateral.tests.harness import ford_fw_entries
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    FORD_SAFETY_BP_STATUS_417 = 0x100  # interfaces_ext.FORD_SAFETY_BP_STATUS_417, modes/ford.h FORD_PARAM_BP_STATUS_417
    vin = "test-explorer-1"
    al = ("L1MC-14D003-AL", "MB5C-14D007-BA")  # sends its status on 0x417
    record = {LAST_ANSWER_PARAM: {"vin": vin, "strategy": al[0], "dataFile": al[1]}}
    data_file_only = {DID_DATA_FILE: al[1].encode() + b"\x00" * 9}
    both = {DID_STRATEGY: al[0].encode() + b"\x00" * 10, **data_file_only}
    cases: list[tuple[dict, dict[str, Any], bool]] = [(data_file_only, record, True),  # F188 missed, given back
                                                      (data_file_only, {}, False),     # F188 missed, no record
                                                      (both, {}, True)]
    for answers, params, expected in cases:
      with self.subTest(answers=sorted(answers), params=bool(params)):
        car_fw = ford_fw_entries(answers)
        CP = CarInterface.get_params(CAR.FORD_EXPLORER_MK6, gen_empty_fingerprint(), car_fw, False, False, False)
        CP.carVin, CP.carFw = vin, car_fw  # as car_helpers.get_car sets them
        CP_SP = CarInterface.get_params_sp(CP, CAR.FORD_EXPLORER_MK6, gen_empty_fingerprint(), car_fw, False, False, False)
        setup_interfaces(CarInterface, CP, CP_SP, [params])
        CI = CarInterface(CP, CP_SP)
        CC = CI.CC
        assert isinstance(CC, CarController)
        self.assertEqual(bool(CP.safetyConfigs[-1].safetyParam & FORD_SAFETY_BP_STATUS_417), expected)
        self.assertEqual(CC.bp_lka.status_read, expected)
        self.assertEqual(ford_state(CI).limit_status_0x417, expected)

  def test_0x077_is_required_only_with_firmware_control(self):
    """The brake module's compensated yaw rate (0x077) is a required message of the car state only when firmware control
    was selected at car start (startup bit 6); otherwise the car state does not parse it, as before, and a Ford that
    does not send it engages as before. The 16-byte (TRON) platforms the same"""
    from opendbc.car import Bus
    from opendbc.car.ford.interface import CarInterface
    from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP
    for car in (CAR.FORD_F_150_MK14, CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_F_150_MK14_5, CAR.FORD_EXPLORER_MK6_5):
      for param_sp, required in ((0, False), (int(FordSafetyFlagsSP.BP_LATERAL), False),
                                 (int(FordSafetyFlagsSP.BP_FIRMWARE), True)):
        with self.subTest(car=str(car), param_sp=param_sp):
          CP = CarInterface.get_non_essential_params(car)
          CP_SP = CarInterface.get_non_essential_params_sp(CP, car)
          CP_SP.safetyParam = param_sp
          states = CarState.get_can_parsers(CP, CP_SP)[Bus.pt].message_states
          self.assertEqual(required, 0x77 in states)
          if required:
            self.assertFalse(states[0x77].ignore_alive)

  def test_the_compensated_yaw_rate_is_read_from_0x077(self):
    """With firmware control selected: the brake module's compensated yaw rate (0x077, deg/s on the wire), what every
    steering module run steers on, in rad/s for the band on its rows without path angle (yaw_rate_meas): the last sample
    with a value, held over the power-up pattern (raw 0xFFE) and a late frame, as the panda holds its measurement
    (modes/ford.h), and 0 before any."""
    import math
    from opendbc.can import CANPacker
    from opendbc.car import Bus
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import DBC
    from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP
    for car in (CAR.FORD_F_150_MK14, CAR.FORD_EXPLORER_MK6):
      with self.subTest(car=str(car)):
        CP = CarInterface.get_non_essential_params(car)
        CP_SP = CarInterface.get_non_essential_params_sp(CP, car)
        CP_SP.safetyParam = int(FordSafetyFlagsSP.BP_FIRMWARE)
        CI = CarInterface(CP, CP_SP)
        packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
        CI.update([(0, [])])
        self.assertEqual(ford_state(CI).yaw_rate_meas, 0.0)
        t = 0
        for deg_s in (10.0, -5.0, 0xFFE * 0.03663 - 75):
          addr, dat, bus = packer.make_can_msg("BrakeSnData_3", 0, {"VehYawComp_W_Actl": deg_s})
          t += 10_000_000
          CI.update([(t, [CanData(addr, dat, bus)])])
          expect = -5.0 if deg_s > 74.9 else deg_s
          self.assertAlmostEqual(ford_state(CI).yaw_rate_meas, math.radians(expect), delta=math.radians(0.03663))
        addr, dat, bus = packer.make_can_msg("BrakeSnData_3", 0, {"VehYawComp_W_Actl": 2.0})
        t += 10_000_000
        CI.update([(t, [CanData(addr, dat, bus)])])
        for _ in range(12):
          t += 10_000_000
          CI.update([(t, [])])
          self.assertAlmostEqual(ford_state(CI).yaw_rate_meas, math.radians(2.0), delta=math.radians(0.03663))


class TestFordFallbackCarController(unittest.TestCase):  # BluePilot
  def _sent(self, car, switched_off: bool, v: float = 25.0, yaw_offset: float = 0.0) -> list[float]:
    """comma's stock path of the car controller (no BluePilot lateral) for 1 s at v (25 m/s), a 0.002 1/m request on the
    measured curvature: the curvature on the wire at each steering frame. yaw_offset: what the restraints module's yaw
    rate (0x091, CarState.yawRate) reads over the truck's."""
    from opendbc.can import CANPacker, CANParser
    from opendbc.car import Bus, structs
    from opendbc.car.ford.carcontroller import CarController
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import DBC, FordFlags
    from opendbc.bluepilot_lateral.core.values_ext import FordLateralFlagsSP
    request = 0.002
    CP = CarInterface.get_non_essential_params(car)
    dbc = DBC[CP.carFingerprint][Bus.pt]
    CP_SP = structs.CarParamsSP(flags=FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF if switched_off else 0)
    cc = CarController(DBC[CP.carFingerprint], CP, CP_SP)
    stub = CANPacker(dbc).dbc.name_to_msg
    msg = 'LateralMotionControl2' if CP.flags & FordFlags.CANFD else 'LateralMotionControl'
    parser = CANParser(dbc, [(msg, 0)], 0)

    class CS:
      out = structs.CarState(vEgo=v, vEgoRaw=v, yawRate=-request * v + yaw_offset,
                             cruiseState=structs.CarState.CruiseState(available=True)).as_reader()
      buttons_stock_values = {s: 0 for s in stub['Steering_Data_FD1'].sigs}
      acc_tja_status_stock_values = {s: 0 for s in stub['ACCDATA_3'].sigs}
      lkas_status_stock_values = {s: 0 for s in stub['IPMA_Data'].sigs}
      lka_stock_values = {s: 0 for s in stub['Lane_Assist_Data1'].sigs}
      pscm_lc_state = None
      bp_mads_main_off = MadsMainOffExt(structs.CarParams())  # not TRON: sends nothing
    CC = structs.CarControl(latActive=True, enabled=True, actuators=structs.CarControl.Actuators(curvature=request))
    sent = []
    for frame in range(100):  # 1 s
      _, sends = cc.update(CC.as_reader(), structs.CarControlSP(), CS, frame * 10_000_000)
      lat = [tuple(m) for m in sends if m[0] == parser.dbc.name_to_msg[msg].address]
      if lat:
        parser.update([(frame * 10_000_000, lat)])
        sent.append(-parser.vl[msg]['LatCtlCurv_No_Actl'])
    self.assertEqual(len(sent), 20)
    return sent

  def test_the_band_is_on_the_restraints_modules_yaw_rate(self):
    """comma's band around the measured curvature, as comma wrote it: on CarState.yawRate (0x091), as the panda's stock
    check measures it. At 11 m/s with 0x091 reading 0.025 rad/s over the truck the band sits 0.00227 1/m off the
    truck: the 0.002 1/m request is held at 0.00173 (offset +0.025) or pulled to 0.00227 (offset -0.025)"""
    for switched_off in (False, True):
      for yaw_offset, expected in ((0.025, 0.00173), (-0.025, 0.00227)):
        with self.subTest(switched_off=switched_off, yaw_offset=yaw_offset):
          sent = self._sent(CAR.FORD_EXPLORER_MK6, switched_off, v=11.0, yaw_offset=yaw_offset)
          self.assertAlmostEqual(sent[-1], expected, delta=2e-5)

  def test_with_bluepilot_lateral_switched_off_it_is_commas_code(self):
    """"Disable BP Lateral Control" on: comma's stock car controller as comma wrote it, its smoothing included, on the
    F-150 and the Bronco Sport (0.00186 1/m after 1 s); the Explorer as before."""
    for car, smoothed in ((CAR.FORD_F_150_MK14, True), (CAR.FORD_BRONCO_SPORT_MK1, True), (CAR.FORD_EXPLORER_MK6, False)):
      with self.subTest(car=car):
        sent = self._sent(car, switched_off=True)
        if smoothed:
          self.assertAlmostEqual(sent[-1], 0.00186, delta=2e-5)
        else:
          self.assertAlmostEqual(sent[-1], 0.002, delta=2e-5)


class TestFordFW(unittest.TestCase):
  def test_fw_query_config(self):
    for (ecu, addr, subaddr) in FW_QUERY_CONFIG.extra_ecus:
      assert ecu in ECU_ADDRESSES, "Unknown ECU"
      assert addr == ECU_ADDRESSES[ecu], "ECU address mismatch"
      assert subaddr is None, "Unexpected ECU subaddress"

  def test_the_steering_modules_part_numbers_are_asked_last(self):  # BluePilot
    # F188, F10A and F124 from the steering module, after the as-built blocks: the key of the firmware tuning table
    from opendbc.car.ford.values import ASBUILT_BLOCKS, ford_asbuilt_block_request
    asked = [bytes(r.request[-1]) for r in FW_QUERY_CONFIG.requests]
    last_asbuilt = max(asked.index(ford_asbuilt_block_request(block_id)) for block_id, _ in ASBUILT_BLOCKS)
    late = FW_QUERY_CONFIG.requests[last_asbuilt + 1:]
    self.assertEqual([bytes(r.request[-1]) for r in late], [b"\x22\xf1\x88", b"\x22\xf1\x0a", b"\x22\xf1\x24"])
    for r in late:
      self.assertEqual((r.whitelist_ecus, r.bus, r.logging), ([Ecu.eps], 0, True))

  def test_ford_is_asked_even_when_mazdas_answers_already_match(self):  # BluePilot
    # A 2023 F-150 Lightning on a comma 4: four modules answered the presence probe, so Mazda (4 of 6) was asked before
    # Ford (4 of 7). Mazda's F188 answers alone fuzzy-match the Lightning; Ford must still be asked.
    from unittest import mock
    from opendbc.car import fw_versions
    from opendbc.car.can_definitions import CanData

    answers = {0x7E0: (Ecu.engine, b"PL3A-14C204-FY"), 0x764: (Ecu.fwdRadar, b"ML3T-14D049-AL"),
               0x706: (Ecu.fwdCamera, b"RJ6T-14H102-BBC"), 0x730: (Ecu.eps, b"RL38-14D003-AA"),
               0x760: (Ecu.abs, b"RL38-2D053-BD")}

    def query(*_, query_brand, **__):
      asked.append(query_brand)
      if query_brand not in ("mazda", "ford"):
        return []
      return [CarParams.CarFw(ecu=ecu, fwVersion=fw.ljust(24, b"\x00"), address=addr, brand=query_brand,
                              request=[b"\x22\xf1\x88"]) for addr, (ecu, fw) in answers.items()]

    VIN = "1FTVW1EL0PWA00000"  # made up: a 2023 Lightning model code, not a real car

    def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:  # never called: get_fw_versions is mocked
      return []

    present = {(0x70E, None, 0), (0x768, None, 0), (0x76C, None, 0), (0x7CC, None, 0), (0x7CE, None, 0), (0x7E8, None, 0)}
    asked: list[str] = []
    with mock.patch.object(fw_versions, "get_fw_versions", side_effect=query):
      car_fw = fw_versions.get_fw_versions_ordered(can_recv, lambda msgs: None, lambda obd: None, VIN, present)

    self.assertEqual(asked, ["mazda", "ford"])
    self.assertEqual(fw_versions.match_fw_to_car(car_fw, VIN, log=False)[1], {CAR.FORD_F_150_LIGHTNING_MK1})

  @parameterized("car_model, fw_versions", FW_VERSIONS.items())
  def test_fw_versions(self, car_model, fw_versions):
    for (ecu, addr, subaddr), fws in fw_versions.items():
      assert ecu in ECU_PART_NUMBER, "Unexpected ECU"
      assert addr == ECU_ADDRESSES[ecu], "ECU address mismatch"
      assert subaddr is None, "Unexpected ECU subaddress"

      for fw in fws:
        assert len(fw) == 24, "Expected ECU response to be 24 bytes"

        match = FW_PATTERN.match(fw)
        assert match is not None, f"Unable to parse FW: {fw!r}"
        if match:
          part_number = match.group("part_number")
          assert part_number in ECU_PART_NUMBER[ecu], f"Unexpected part number for {fw!r}"

        codes = get_platform_codes([fw])
        assert 1 == len(codes), f"Unable to parse FW: {fw!r}"

  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    """Ensure function doesn't raise an exception"""
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([
      b"JX6A-14C204-BPL\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"NZ6T-14F397-AC\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"PJ6T-14H102-ABJ\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"LB5A-14C204-EAC\x00\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {(b"X6A", b"J"), (b"Z6T", b"N"), (b"J6T", b"P"), (b"B5A", b"L")}

  def test_fuzzy_match(self):
    for platform, fw_by_addr in FW_VERSIONS.items():
      # Ensure there's no overlaps in platform codes
      for _ in range(20):
        car_fw = []
        for ecu, fw_versions in fw_by_addr.items():
          ecu_name, addr, sub_addr = ecu
          fw = random.choice(fw_versions)
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

        CP = CarParams(carFw=car_fw)
        matches = match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
        assert matches == {platform}

  def test_match_fw_fuzzy(self):
    offline_fw = {
      (Ecu.eps, 0x730, None): [
        b"L1MC-14D003-AJ\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"L1MC-14D003-AL\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      (Ecu.abs, 0x760, None): [
        b"L1MC-2D053-BA\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"L1MC-2D053-BD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      (Ecu.fwdRadar, 0x764, None): [
        b"LB5T-14D049-AB\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"LB5T-14D049-AD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      # We consider all model year hints for ECU, even with different platform codes
      (Ecu.fwdCamera, 0x706, None): [
        b"LB5T-14F397-AD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"NC5T-14F397-AF\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
    }
    expected_fingerprint = CAR.FORD_EXPLORER_MK6

    # ensure that we fuzzy match on all non-exact FW with changed revisions
    live_fw = {
      (0x730, None): {b"L1MC-14D003-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x760, None): {b"L1MC-2D053-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x764, None): {b"LB5T-14D049-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x706, None): {b"LB5T-14F397-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
    }
    candidates = match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw})
    assert candidates == {expected_fingerprint}

    # model year hint in between the range should match
    live_fw[(0x706, None)] = {b"MB5T-14F397-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"}
    candidates = match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw,})
    assert candidates == {expected_fingerprint}

    # unseen model year hint should not match
    live_fw[(0x760, None)] = {b"M1MC-2D053-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"}
    candidates = match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw})
    assert len(candidates) == 0, "Should not match new model year hint"


class TestFordDBC(unittest.TestCase):
  def test_tron_dbc(self):
    # Same messages and signals as the base DBC, checksums and counters included. Only the sizes differ
    base = CANDBC(DBC[CAR.FORD_F_150_MK14][Bus.pt])
    tron = CANDBC(DBC[CAR.FORD_F_150_MK14_5][Bus.pt])
    assert base.msgs.keys() == tron.msgs.keys()
    for addr, msg in base.msgs.items():
      assert tron.msgs[addr].sigs == msg.sigs, f"Signals differ for {msg.name}"
      assert tron.msgs[addr].size in (msg.size, 16)

    for name in ("LateralMotionControl2", "Lane_Assist_Data1"):
      assert tron.name_to_msg[name].size == 16


class TestFordTron(unittest.TestCase):
  # LateralMotionControl2 and ACCDATA on the camera bus: 16 bytes on the 2024-26 F-150 and the 2025-26 Explorer, 8 bytes on the 2021-23 F-150
  CAMERA_16 = {0x3d6: 16, 0x186: 16}
  CAMERA_8 = {0x3d6: 8, 0x186: 8}

  @staticmethod
  def _get_params(platform, camera_fingerprint, alpha_long=False, is_release=False):
    fingerprint = gen_empty_fingerprint()
    fingerprint[CanBus(fingerprint=fingerprint).camera] = camera_fingerprint
    return CarInterface.get_params(platform, fingerprint, [], alpha_long, is_release, docs=False)

  @classmethod
  def _get_interface(cls, platform, camera_fingerprint):
    CP = cls._get_params(platform, camera_fingerprint)
    return CarInterface(CP, CarInterface.get_params_sp(CP, platform, gen_empty_fingerprint(), [], False, False, docs=False))

  # BluePilot: the two with FW fingerprints, then the ones chosen in the vehicle list only
  FINGERPRINTED_TRON_PLATFORMS = (CAR.FORD_F_150_MK14_5, CAR.FORD_EXPLORER_MK6_5)
  PICKED_TRON_PLATFORMS = (CAR.FORD_BRONCO_SPORT_MK1_5, CAR.FORD_EXPEDITION_MK5_5, CAR.FORD_F_SUPER_DUTY_MK5, CAR.FORD_MAVERICK_MK1_5,
                           CAR.FORD_MUSTANG_MK7, CAR.FORD_MUSTANG_MACH_E_MK1_5, CAR.FORD_TRANSIT_MK4_5)
  TRON_PLATFORMS = FINGERPRINTED_TRON_PLATFORMS + PICKED_TRON_PLATFORMS
  # BluePilot: every CAN FD platform that is not a 16-byte one, as main has them
  OTHER_CANFD_PLATFORMS = (CAR.FORD_ESCAPE_MK4_5, CAR.FORD_EXPEDITION_MK4, CAR.FORD_F_150_LIGHTNING_MK1, CAR.FORD_F_150_MK14,
                           CAR.FORD_MONDEO_MK5, CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_RANGER_MK2)

  def test_tron(self):
    for platform in self.TRON_PLATFORMS:
      for alpha_long in (False, True):
        CP = self._get_params(platform, self.CAMERA_16, alpha_long=alpha_long)
        hs2 = platform in (CAR.FORD_BRONCO_SPORT_MK1_5, CAR.FORD_MAVERICK_MK1_5, CAR.FORD_MUSTANG_MK7, CAR.FORD_MUSTANG_MACH_E_MK1_5)
        assert CP.safetyConfigs[-1].safetyParam == FordSafetyFlags.CANFD | FordSafetyFlags.TRON | (0x200 if hs2 else 0), platform
        assert not CP.dashcamOnly
        assert not CP.openpilotLongitudinalControl
        assert not CP.alphaLongitudinalAvailable

      assert self._get_params(platform, self.CAMERA_16, is_release=True).dashcamOnly

  def test_the_16_byte_platforms(self):
    # the platforms with FordFlags.TRON, both CAN FD on the 16-byte DBC
    tron = {c for c in CAR if c.config.flags & FordFlags.TRON}
    assert tron == set(self.TRON_PLATFORMS)
    canfd = {c for c in CAR if c.config.flags & FordFlags.CANFD}
    assert canfd == tron | set(self.OTHER_CANFD_PLATFORMS)
    for platform in tron:
      assert DBC[platform] == {Bus.pt: 'ford_lincoln_base_pt_tron_generated'}, platform

  def test_other_canfd_platforms_as_main(self):
    # BluePilot: the change reaches no other platform: with a 16-byte camera dashcam only ("SecOC is unsupported"), with
    # an 8-byte camera steered, parameter CANFD either way (as on main, for all 7 platforms with each of these four
    # camera fingerprints)
    for platform in self.OTHER_CANFD_PLATFORMS:
      for camera_fingerprint, dashcam in ((self.CAMERA_16, True), ({0x3d6: 16, 0x186: 8}, True), ({0x3d6: 8, 0x186: 16}, True),
                                          (self.CAMERA_8, False)):
        CP = self._get_params(platform, camera_fingerprint)
        assert (CP.dashcamOnly, CP.safetyConfigs[-1].safetyParam) == (dashcam, FordSafetyFlags.CANFD), (platform, camera_fingerprint)

  def test_tron_dashcam_on_mismatch(self):
    # the platform and the camera's message lengths must agree
    for platform, camera_fingerprint in ((CAR.FORD_F_150_MK14_5, self.CAMERA_8), (CAR.FORD_F_150_MK14_5, {}),
                                         (CAR.FORD_EXPLORER_MK6_5, self.CAMERA_8), (CAR.FORD_EXPLORER_MK6_5, {}),
                                         (CAR.FORD_EXPLORER_MK6_5, {0x3d6: 12, 0x186: 16}),
                                         (CAR.FORD_F_150_MK14, self.CAMERA_16),
                                         *((p, c) for p in self.PICKED_TRON_PLATFORMS for c in (self.CAMERA_8, {}))):
      CP = self._get_params(platform, camera_fingerprint)
      assert CP.dashcamOnly, (platform, camera_fingerprint)
      assert CP.safetyConfigs[-1].safetyParam == FordSafetyFlags.CANFD

  def test_tron_docs(self):
    # BluePilot: the docs and the vehicle list (docs=True, an empty fingerprint) describe a 16-byte platform as
    # steered, so the vehicle list has it; the docs' release build stays dashcam only, as every 16-byte platform there
    for platform in self.TRON_PLATFORMS:
      for is_release, dashcam in ((False, False), (True, True)):
        CP = CarInterface.get_params(platform, gen_empty_fingerprint(), [], True, is_release, docs=True)
        assert CP.dashcamOnly == dashcam, (platform, is_release)
        assert CP.safetyConfigs[-1].safetyParam == FordSafetyFlags.CANFD, platform

  def test_picked_tron_platforms_have_no_fingerprints(self):
    # BluePilot: reached only by choosing them in the vehicle list
    for platform in self.PICKED_TRON_PLATFORMS:
      assert platform not in FW_VERSIONS, platform
      assert platform not in VIN_PLATFORMS, platform

  def test_not_tron(self):
    for camera_fingerprint in (self.CAMERA_8, {}):
      CP = self._get_params(CAR.FORD_F_150_MK14, camera_fingerprint)
      assert not CP.dashcamOnly
      assert CP.safetyConfigs[-1].safetyParam == FordSafetyFlags.CANFD
      assert CP.alphaLongitudinalAvailable
    # BluePilot: the alpha toggle decides on every Ford but this truck (sunnypilot/car/ford/bluepilot/interfaces_ext.py)
    for platform, camera_fingerprint in ((CAR.FORD_F_150_MK14, self.CAMERA_8), (CAR.FORD_EXPLORER_MK6, {})):
      for alpha_long in (False, True):
        CP = self._get_params(platform, camera_fingerprint, alpha_long=alpha_long)
        assert CP.alphaLongitudinalAvailable
        assert CP.openpilotLongitudinalControl == alpha_long
        assert bool(CP.safetyConfigs[-1].safetyParam & FordSafetyFlags.LONG_CONTROL) == alpha_long

  def test_car_controller(self):
    # Same messages as an 8-byte CAN FD platform with the lane messages zero padded to 16 bytes, except the camera's
    # ACCDATA_3 and IPMA_Data, which are not replaced. All of it is allowed by safety. The Explorer against the Mach-E:
    # neither has comma's smoothing
    for platform, reference in ((CAR.FORD_F_150_MK14_5, CAR.FORD_F_150_MK14), (CAR.FORD_EXPLORER_MK6_5, CAR.FORD_MUSTANG_MACH_E_MK1)):
      with self.subTest(platform=platform):
        self._check_car_controller(platform, reference)

  def _check_car_controller(self, platform, reference):
    CI = self._get_interface(platform, self.CAMERA_16)
    CI_canfd = self._get_interface(reference, self.CAMERA_8)
    safety = libsafety_py.libsafety
    safety.set_safety_hooks(CI.CP.safetyConfigs[-1].safetyModel.raw, CI.CP.safetyConfigs[-1].safetyParam)
    safety.init_tests()
    safety.set_controls_allowed(True)
    safety.set_cruise_engaged_prev(True)

    addrs_sent, addrs_sent_canfd = set(), set()
    now_nanos = 0
    CC_SP = CarControlSP()
    for kwargs in ({}, {"latActive": True}, {"cruiseControl": {"cancel": True}}, {"cruiseControl": {"resume": True}}):
      CC = CarControl(**kwargs).as_reader()
      for _ in range(200):
        CI.update([])
        CI_canfd.update([])
        _, sendcan = CI.apply(CC, CC_SP, now_nanos)
        _, sendcan_canfd = CI_canfd.apply(CC, CC_SP, now_nanos)
        assert sendcan == [(addr, dat.ljust(16 if addr in (0x3ca, 0x3d6) else 8, b'\x00'), bus)
                           for addr, dat, bus in sendcan_canfd if addr not in (0x18a, 0x3d8)]
        addrs_sent_canfd.update(addr for addr, _, _ in sendcan_canfd)

        safety.set_timer(now_nanos // 1000)
        for addr, dat, bus in sendcan:
          assert safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (hex(addr), dat, bus)
          addrs_sent.add(addr)
        now_nanos += int(DT_CTRL * 1e9)
    assert addrs_sent == {0x83, 0x3ca, 0x3d6}
    assert addrs_sent_canfd == addrs_sent | {0x18a, 0x3d8}

  def test_tron_cancel_transport(self):
    from opendbc.can import CANPacker
    for platform in self.TRON_PLATFORMS:
      with self.subTest(platform=platform):
        ci = self._get_interface(platform, self.CAMERA_16)
        packer = CANPacker(DBC[platform][Bus.pt])
        frames = [packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": 5}),
                  packer.make_can_msg("ACCDATA_3", 2, {"AccMemEnbl_B_RqDrv": 1})]
        for ts in (10_000_000, 20_000_000):
          ci.update([(ts, frames)])
        cc = CarControl(cruiseControl=CarControl.CruiseControl(cancel=True)).as_reader()
        _, sent = ci.apply(cc, CarControlSP(), ts)
        cmds = [(addr, bus) for addr, _, bus in sent if addr in (0x83, 0x3E0)]
        if platform in (CAR.FORD_BRONCO_SPORT_MK1_5, CAR.FORD_MAVERICK_MK1_5, CAR.FORD_MUSTANG_MK7, CAR.FORD_MUSTANG_MACH_E_MK1_5):
          self.assertEqual(cmds, [(0x3E0, 2)])
        else:
          self.assertCountEqual(cmds, [(0x83, 0), (0x83, 2)])

  def test_tron_acc_cancel_and_mads_main_off(self):
    # stock-long TRON cancel sends 0x3E0 (0x81F=0) on bus 2 and restores 0x81F=1/2 once PCM drops, passing panda safety;
    # MadsMainOffExt on HS2-SCCM (Maverick) uses 0x3E0 cancel + synthetic lkas instead of dead 0x083 CcButtnOffPress
    from opendbc.can import CANPacker
    from opendbc.car import structs
    CI = self._get_interface(CAR.FORD_MAVERICK_MK1_5, self.CAMERA_16)
    packer = CANPacker(DBC[CAR.FORD_MAVERICK_MK1_5][Bus.pt])
    safety = libsafety_py.libsafety
    self.assertEqual(0, safety.set_safety_hooks(CI.CP.safetyConfigs[-1].safetyModel.raw, CI.CP.safetyConfigs[-1].safetyParam))
    safety.init_tests()

    def step(cruise, main_btn=0, adaptive=True, iacc=False, cancel=False, mads=False, nanos=0):
      frames = [
        packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": cruise}),
        packer.make_can_msg("Cluster_Info1_FD1", 0, {"AccEnbl_B_RqDrv": 1}),
        packer.make_can_msg("Steering_Data_FD1", 0, {"CcButtnOnOffPress": main_btn}),
        packer.make_can_msg("ACCDATA_3", 2, {"AccMemEnbl_B_RqDrv": int(adaptive), "IaccLamp_D_Rq": int(iacc)}),
      ]
      CS, _ = CI.update([(nanos, frames)])
      CC = CarControl(cruiseControl=CarControl.CruiseControl(cancel=cancel)).as_reader()
      CC_SP = CarControlSP()
      CC_SP.mads.enabled = mads
      _, sent = CI.apply(CC, CC_SP, nanos)
      return CS, sent

    # warm up parsers and verify nonAdaptive tracks ACCDATA_3.AccMemEnbl_B_RqDrv
    for i in range(2):
      CS, _ = step(3, adaptive=False, nanos=i)
    self.assertTrue(CS.cruiseState.nonAdaptive)
    for i in range(2, 4):
      CS, _ = step(5, adaptive=True, iacc=True, nanos=i)
    self.assertFalse(CS.cruiseState.nonAdaptive)

    # stock-long CC.cruiseControl.cancel sends 0x81F=0 then restores 0x81F=2 (IACC), all passing safety
    safety.set_controls_allowed(False)
    safety.set_cruise_engaged_prev(True)
    sent_off = []
    for i in range(10):
      _, s = step(5, adaptive=True, iacc=True, cancel=True, nanos=10 + i)
      sent_off += s
    off_3e0 = [(dat, bus) for addr, dat, bus in sent_off if addr == 0x3E0]
    self.assertEqual([(dat[:4].hex(), bus) for dat, bus in off_3e0], [("081f0000", 2)] * 2)
    for addr, dat, bus in sent_off:
      self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (hex(addr), dat, bus))

    safety.set_cruise_engaged_prev(False)
    sent_on = []
    for i in range(40):
      _, s = step(3, adaptive=True, iacc=True, cancel=False, nanos=30 + i)
      sent_on += s
    on_3e0 = [(dat, bus) for addr, dat, bus in sent_on if addr == 0x3E0]
    self.assertEqual([(dat[:4].hex(), bus) for dat, bus in on_3e0], [("081f0002", 2)] * 4)
    for addr, dat, bus in sent_on:
      self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (hex(addr), dat, bus))

    # MadsMainOffExt on Maverick (HS2-SCCM): press main in MADS standby -> PCM engages -> 0x3E0 cancels -> lkas ends MADS
    for i in range(3):
      step(3, mads=True, nanos=100 + i)
    for i in range(3):
      step(3, main_btn=1, mads=True, nanos=110 + i)
    safety.set_cruise_engaged_prev(True)
    for i in range(3):
      CS, s = step(5, main_btn=1, mads=True, nanos=120 + i)
      self.assertFalse(CS.cruiseState.enabled)
      self.assertFalse(any(addr == 0x3E0 for addr, _, _ in s))
    sent_mads_cancel = []
    for i in range(5):
      CS, s = step(5, main_btn=0, mads=True, nanos=130 + i)
      self.assertFalse(CS.cruiseState.enabled)
      sent_mads_cancel += s
    self.assertTrue(any(addr == 0x3E0 for addr, _, _ in sent_mads_cancel))
    self.assertFalse(any(addr == 0x083 for addr, _, _ in sent_mads_cancel))
    for addr, dat, bus in sent_mads_cancel:
      self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (hex(addr), dat, bus))
    safety.set_cruise_engaged_prev(False)
    CS, _ = step(3, main_btn=0, mads=True, nanos=140)
    self.assertTrue(any(ev.type == structs.CarState.ButtonEvent.Type.lkas and ev.pressed for ev in CS.buttonEvents))
