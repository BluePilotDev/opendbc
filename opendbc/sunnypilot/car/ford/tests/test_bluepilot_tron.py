"""BluePilot lateral on the 16-byte Fords (FordFlags.TRON): the 2024-26 F-150 (FORD_F_150_MK14_5) and the 2025-26
Explorer and Aviator (FORD_EXPLORER_MK6_5): their lane messages are 16 bytes with the DBC payload in bytes 0-7. The car's
real interface and car controller against the compiled panda safety in its 16-byte mode, on frames packed from the
16-byte DBC:

  - a steering module with a table row: BluePilot's controller and BluePilot's check on the row's bound, every frame
    accepted (the F-150's row with path angle on bound 12, the Explorers' by curvature on bound 13);
  - "Disable BP Lateral Control", a module without a row, and no answer: comma's controller and comma's check;
  - in every case only the buttons and the two lane messages are sent, the lane messages at 16 bytes with a zero tail.
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC, FordSafetyFlags
from opendbc.bluepilot_lateral.core import strategy
from opendbc.bluepilot_lateral.core.limits import INIT_HOLD
from opendbc.bluepilot_lateral.core.values_ext import FordLateralFlagsSP, FordSafetyFlagsSP
from opendbc.bluepilot_lateral.host_types import SupportLevel
from opendbc.bluepilot_lateral.tests.harness import FIRMWARE, FIRMWARE_OFF, ford_fw_entries, firmware_bits
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import setup_interfaces

CAR_TRON = CAR.FORD_F_150_MK14_5
CAR_EXPLORER = CAR.FORD_EXPLORER_MK6_5
EXPLORER_ROWS = (("V1MC-14D003-AA", "V1MC-14D007-GAA"), ("R1MC-14D003-AH", "T1MC-14D007-ABC"))
STRATEGY = "RL14-14D003-AC"
DATA_FILE = "SL34-14D007-ECD"       # one of the row's data files
OTHER_DATA_FILE = "SL34-14D007-ZZZ"  # the strategy with a data file the row doesn't name
MSG_Steering_Data_FD1, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2 = 0x083, 0x3CA, 0x3D6
LANE_MSGS = (MSG_Lane_Assist_Data1, MSG_LateralMotionControl2)
SPEED = 20.        # m/s
CURVATURE = 0.002  # 1/m, the curve the truck is in and openpilot asks for
STEPS_BEFORE = int(INIT_HOLD * 100) + 100  # 10 ms steps before openpilot asks: the panda's hold after its mode is set
STEPS_STEERING = 400


def fw_answers(strategy_part: str | None, data_file: str | None) -> list:
  answers = {}
  if strategy_part is not None:
    answers[strategy.DID_STRATEGY] = strategy_part.encode() + b"\x00" * 10
  if data_file is not None:
    answers[strategy.DID_DATA_FILE] = data_file.encode() + b"\x00" * 9
  return ford_fw_entries(answers)


class Drive:
  """The truck at a steady speed in a steady curve, openpilot asking for that curve once the panda's hold is over."""

  def __init__(self, car_fw: list, params: dict[str, str] | None = None, car=CAR_TRON, camera_msg_len: int = 16):
    fingerprint = gen_empty_fingerprint()
    # the camera's lane and ACC messages: 16 bytes on TRON, 8 on the other CAN FD Fords (car/ford/interface.py)
    fingerprint[CanBus(fingerprint=fingerprint).camera] = {0x3d6: camera_msg_len, 0x186: camera_msg_len}
    self.CP = CarInterface.get_params(car, fingerprint, car_fw, False, False, docs=False)
    self.CP.carFw = car_fw
    self.CP_SP = CarInterface.get_params_sp(self.CP, car, fingerprint, car_fw, False, False, docs=False)
    self.CI = CarInterface(self.CP, self.CP_SP)  # as get_car builds it, before the car init hooks
    setup_interfaces(self.CI, self.CP, self.CP_SP, [params or {}])
    self.CI = CarInterface(self.CP, self.CP_SP)
    CS, CC = self.CI.CS, self.CI.CC
    assert isinstance(CS, CarState) and isinstance(CC, CarController)  # Ford's own, with BluePilot's fields (narrows for ty)
    self.CS, self.CC = CS, CC

    self.packer = CANPacker(DBC[car][Bus.pt])
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(self.CP_SP.safetyParam)
    self.safety.set_timer(0)
    self.safety.set_safety_hooks(self.CP.safetyConfigs[-1].safetyModel.raw, self.CP.safetyConfigs[-1].safetyParam)
    self.safety.init_tests()
    self.sent: list[tuple[int, bytes, int, bool]] = []  # address, data, bus, accepted
    self.t = 0
    self.asked = False
    self.returned: list[CanData] = []

  def close(self):
    self.safety.set_current_safety_param_sp(0)

  def step(self, lat_active: bool, panda_car_safety: bool = True, left_blinker: bool = False, right_blinker: bool = False):
    self.t += 10_000_000
    self.safety.set_timer(self.t // 1000)
    step = self.t // 10_000_000
    msgs = [
      self.packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": SPEED * 3.6, "VehVActlBrk_D_Qf": 3, "VehVActlBrk_No_Cnt": step % 16}),
      self.packer.make_can_msg("EngVehicleSpThrottle2", 0, {"Veh_V_ActlEng": SPEED * 3.6, "VehVActlEng_D_Qf": 3}),
      self.packer.make_can_msg("Yaw_Data_FD1", 0, {"VehYaw_W_Actl": -CURVATURE * SPEED, "VehYawWActl_D_Qf": 3, "VehRollYaw_No_Cnt": step % 256}),
      self.packer.make_can_msg("Lane_Assist_Data3_FD1", 0, {"LatCtlSte_D_Stat": 2 if self.asked else 1, "LatCtlCpblty_D_Stat": 1}),
    ]
    for addr, dat, bus in msgs:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    self.safety.set_controls_allowed(True)  # cruise is engaged: the rx hook doesn't see cruise messages here
    self.CI.update([(self.t, [CanData(addr, dat, bus) for addr, dat, bus in msgs] + self.returned)])
    self.returned = []

    CC = structs.CarControl.new_message()
    CC.latActive = lat_active
    CC.actuators.curvature = CURVATURE
    CC.leftBlinker, CC.rightBlinker = left_blinker, right_blinker  # openpilot's lane-change blinker (turn_request.py)
    CC_SP = structs.CarControlSP()
    CC_SP.lateralInputs.pandaLateralAllowed = True
    CC_SP.lateralInputs.pandaCarSafety = panda_car_safety
    CC_SP.params = [structs.CarControlSP.Param(key="BPLaneChangeBlinkerHold", value=b"1")]  # the blinker hold on (turn_request.py)
    _, sends = self.CI.apply(CC.as_reader(), CC_SP, self.t)
    for addr, dat, bus in sends:
      accepted = bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
      self.sent.append((addr, bytes(dat), bus, accepted))
      if not accepted:
        self.returned.append(CanData(addr, dat, bus + 0xC0))
      if addr == MSG_LateralMotionControl2:
        self.asked = bool((dat[0] >> 4) & 0x7)

  def run(self):
    for i in range(STEPS_BEFORE):
      self.step(False, panda_car_safety=i >= 5)  # the first panda states are in another mode
    for _ in range(STEPS_STEERING):
      self.step(True)
    return self


def curvature_steps(dat: bytes) -> int:
  """LatCtlCurv_No_Actl of a LateralMotionControl2 frame, wire steps off inactive, in the controller's sign."""
  return 1000 - ((dat[2] << 3) | (dat[3] >> 5))


def path_angle_raw(dat: bytes) -> int:
  return ((dat[3] & 0x1F) << 6) | (dat[4] >> 2)


class TestBluePilotTron(unittest.TestCase):
  def _drive(self, car_fw, params=None, car=CAR_TRON) -> Drive:
    drive = Drive(car_fw, params, car)
    self.addCleanup(drive.close)
    return drive.run()

  def _check_frames(self, drive: Drive, path_angle: bool = False, reaches_request: bool = True):
    """What holds whoever steers: the port's TX set, lengths and zero tail, every frame accepted, the truck steered.
    reaches_request False: BluePilot's own lateral, whose predicted-curvature blend holds the command below the request
    with no model frame (classic/lateral_curv_ext.py)."""
    self.assertEqual(drive.CP.safetyConfigs[-1].safetyParam, FordSafetyFlags.CANFD | FordSafetyFlags.TRON)
    self.assertFalse(drive.CP.dashcamOnly)
    self.assertFalse(drive.CP.openpilotLongitudinalControl)
    self.assertEqual({addr for addr, _, _, _ in drive.sent}, set(LANE_MSGS))
    for addr, dat, bus, accepted in drive.sent:
      self.assertEqual((len(dat), bus), (16, 0), hex(addr))
      self.assertEqual(dat[8:], bytes(8), hex(addr))
      self.assertTrue(accepted, (hex(addr), dat.hex()))
    steering = [dat for addr, dat, _, _ in drive.sent if addr == MSG_LateralMotionControl2]
    active = [dat for dat in steering if (dat[0] >> 4) & 0x7]
    self.assertEqual({(dat[0] >> 4) & 0x7 for dat in active}, {1})
    self.assertGreater(len(active), STEPS_STEERING // 5 - 10)  # 20 Hz from the first step that asks
    inactive = [dat for dat in steering if not (dat[0] >> 4) & 0x7]
    if path_angle:
      self.assertGreater(len({path_angle_raw(dat) for dat in active}), 1)  # path angle sent while curvature catches up
    else:
      self.assertEqual({path_angle_raw(dat) for dat in steering}, {1000})  # path angle inactive: curvature alone
    self.assertEqual({path_angle_raw(dat) for dat in inactive}, {1000})
    if reaches_request:
      self.assertEqual(curvature_steps(active[-1]), round(CURVATURE * 50000))  # it reaches the request
    else:
      self.assertGreater(curvature_steps(active[-1]), 0)
    self.assertEqual({curvature_steps(dat) for dat in inactive}, {0})

  def test_row_runs_bluepilot_lateral(self):
    # the 2024-26 F-150's row: full, path angle on its own curve 9 and bound 12 (RL14-ROW)
    drive = self._drive(fw_answers(STRATEGY, DATA_FILE), FIRMWARE)
    bp = drive.CC.bp
    self.assertEqual((bp.match.level, bp.match.reason), (SupportLevel.full, strategy.MATCHED))
    self.assertTrue(bp.active)
    self.assertTrue(bp.path_angle)
    self.assertEqual(bp.match.plan.panda_bound, 12)
    self.assertEqual(drive.CP_SP.safetyParam, firmware_bits(12))
    self.assertEqual(drive.CP_SP.flags & FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF, 0)
    self._check_frames(drive, path_angle=True)
    self.assertTrue(bp.status().active)
    self.assertEqual(drive.CS.steering_tx_blocked, 0)

  def test_the_explorer_rows_run_bluepilot_lateral(self):
    # the 2025-26 Explorer's rows: curvature, their module's own limit table 8 on bound 13 (no curve)
    for strategy_part, data_file in EXPLORER_ROWS:
      with self.subTest(strategy=strategy_part):
        drive = self._drive(fw_answers(strategy_part, data_file), FIRMWARE, car=CAR_EXPLORER)
        bp = drive.CC.bp
        self.assertEqual((bp.match.level, bp.match.reason), (SupportLevel.curvature, strategy.MATCHED))
        self.assertTrue(bp.active)
        self.assertFalse(bp.path_angle)
        self.assertEqual((bp.match.plan.panda_bound, bp.match.plan.panda_limit), (13, 8))
        self.assertEqual(drive.CP_SP.safetyParam, firmware_bits(13))
        self._check_frames(drive)
        self.assertEqual(drive.CS.steering_tx_blocked, 0)

  def test_switched_off_runs_commas_controller(self):
    drive = self._drive(fw_answers(STRATEGY, DATA_FILE), {"disable_BP_lat_UI": "1"})
    self.assertFalse(drive.CC.bp.active)
    self.assertEqual(drive.CP_SP.safetyParam, 0)
    self.assertTrue(drive.CP_SP.flags & FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF)
    self._check_frames(drive)

  def test_firmware_control_off_runs_bluepilots_own_lateral(self):
    """Database Tuning switched off, on the row's own module: BluePilot's own lateral, 16-byte frames, every one accepted.
    The setting is stored as off: with nothing stored the library's default decides, and that default is on."""
    drive = self._drive(fw_answers(STRATEGY, DATA_FILE), FIRMWARE_OFF)
    bp = drive.CC.bp
    self.assertEqual(bp.match.level, SupportLevel.full)  # read and shown, not used
    self.assertFalse(bp.active)
    self.assertIsNotNone(bp.classic)
    self.assertEqual(drive.CP_SP.safetyParam, FordSafetyFlagsSP.BP_LATERAL)
    self._check_frames(drive, reaches_request=False)
    self.assertEqual(drive.CS.steering_tx_blocked, 0)

  def test_no_row_runs_the_fallback(self):
    # another data file, a strategy not in the table, no data file answer, no answer at all: with firmware control on,
    # BluePilot's own lateral
    for car_fw, reason in ((fw_answers(STRATEGY, OTHER_DATA_FILE), strategy.UNKNOWN_DATA_FILE),
                           (fw_answers("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"), strategy.UNKNOWN_STRATEGY),
                           (fw_answers(STRATEGY, None), strategy.NO_ANSWER), ([], strategy.NO_ANSWER)):
      with self.subTest(reason=reason, answers=len(car_fw)):
        drive = self._drive(car_fw, FIRMWARE)
        bp = drive.CC.bp
        self.assertEqual((bp.match.level, bp.match.reason), (SupportLevel.fallback, reason))
        self.assertFalse(bp.active)
        self.assertIsNotNone(bp.classic)
        self.assertEqual(drive.CP_SP.safetyParam, FordSafetyFlagsSP.BP_LATERAL)  # BluePilot's own lateral's check
        self._check_frames(drive, reaches_request=False)

  def test_buttons_stay_8_bytes(self):
    # cancel and resume go out as upstream sends them, on both buses, and the panda takes them
    drive = Drive(fw_answers(STRATEGY, DATA_FILE))
    self.addCleanup(drive.close)
    drive.CI.update([])
    drive.safety.set_controls_allowed(True)
    drive.safety.set_cruise_engaged_prev(True)
    for button in ("cancel", "resume"):
      CC = structs.CarControl(cruiseControl={button: True})
      drive.CC.frame = 0  # resume is sent every BUTTONS_STEP frames
      _, sends = drive.CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      buttons = [(dat, bus) for addr, dat, bus in sends if addr == MSG_Steering_Data_FD1]
      self.assertEqual(sorted(bus for _, bus in buttons), [0, 2])
      for dat, bus in buttons:
        self.assertEqual(len(dat), 8)
        self.assertTrue(drive.safety.safety_tx_hook(libsafety_py.make_CANPacket(MSG_Steering_Data_FD1, bus, dat)))
      self.assertLessEqual({addr for addr, _, _ in sends}, {MSG_Steering_Data_FD1, *LANE_MSGS})


if __name__ == "__main__":
  unittest.main()
