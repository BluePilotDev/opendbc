"""BluePilot (bp-full): Ford's own Lane Keeping Aid while openpilot isn't steering (sunnypilot/car/ford/bluepilot/lka_ext.py),
through the car controller as it runs, so each test reads what goes on the wire."""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC
from opendbc.bluepilot_lateral.core.limits import INIT_HOLD
from opendbc.bluepilot_lateral.core.strategy import DID_DATA_FILE, DID_STRATEGY, status_on_0x417
from opendbc.bluepilot_lateral.tests import harness
from opendbc.bluepilot_lateral.tests.harness import ford_fw_entries
from opendbc.bluepilot_lateral.tests.sim import STEER_ADDRS, Sim, inactive_frame
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.ford.bluepilot.interfaces_ext import FORD_SAFETY_BP_STATUS_417
from opendbc.sunnypilot.car.ford.bluepilot.mads_main_off import MadsMainOffExt

LKA = 0x3CA
F150 = (CAR.FORD_F_150_MK14, ("ML3V-14D003-BD", "ML34-14D007-EDL"))   # CAN FD: the status on 0x3CC
EXPLORER = (CAR.FORD_EXPLORER_MK6, ("L1MC-14D003-AL", "MB5C-14D007-BA"))  # CAN: the status on 0x417
EXPLORER_OTHER = (CAR.FORD_EXPLORER_MK6, ("P1MC-14D003-AA", "PB5C-14D007-NB"))  # CAN, no status read


def controller(car):
  name, module = car
  CP = CarInterface.get_non_essential_params(name)
  CP.carFw = ford_fw_entries({DID_STRATEGY: module[0].encode() + b"\x00" * 10, DID_DATA_FILE: module[1].encode() + b"\x00" * 9})
  CP_SP = CarInterface.get_non_essential_params_sp(CP, name)
  return CarController(DBC[CP.carFingerprint], CP, CP_SP), DBC[CP.carFingerprint][Bus.pt]


def lane_assist(cc, dbc, lat_active, lc_state, camera=None, frames=3):
  """the Lane_Assist_Data1 frames the controller sends over `frames` frames, decoded"""
  stub = CANPacker(dbc).dbc.name_to_msg
  cam = {s: 0 for s in stub["Lane_Assist_Data1"].sigs}
  cam.update(camera or {})

  class CS:
    out = structs.CarState(vEgo=25., vEgoRaw=25., cruiseState=structs.CarState.CruiseState(available=True)).as_reader()
    buttons_stock_values = {s: 0 for s in stub["Steering_Data_FD1"].sigs}
    acc_tja_status_stock_values = {s: 0 for s in stub["ACCDATA_3"].sigs}
    lkas_status_stock_values = {s: 0 for s in stub["IPMA_Data"].sigs}
    lka_stock_values = cam
    pscm_lc_state = lc_state
    bp_mads_main_off = MadsMainOffExt(structs.CarParams())  # not TRON: sends nothing
    # the yaw the fallback's band is measured on (YAW-FORM-A's CarState fields): none, at the car's speed
    yaw_rate_meas = 0.0
    yaw_rate_meas_speeds = (25.,)
  CC = structs.CarControl(latActive=lat_active, enabled=lat_active).as_reader()
  out = []
  for frame in range(frames):
    _, sends = cc.update(CC, structs.CarControlSP(), CS, frame * 10_000_000)
    for m in sends:
      if m[0] == LKA:
        parser = CANParser(dbc, [("Lane_Assist_Data1", 33)], m[2])
        parser.update([(0, [tuple(m)])])
        out.append(dict(parser.vl["Lane_Assist_Data1"]) | {"raw": bytes(m[1])})
  return out


class HandoffSim(Sim):
  """The library's simulation (the real car interface and controller on the compiled panda) with every frame the
  controller sends in its order through the panda's tx hook, the Lane_Assist_Data1 too, the car's own Ford safety
  param, and the module's status where this car's module sends it (0x3CC on CAN FD, 0x417 on the Explorer's)"""
  def __post_init__(self):
    super().__post_init__()
    param = self.CP.safetyConfigs[0].safetyParam
    if not self.canfd and status_on_0x417(self.CP.carFw):
      param |= FORD_SAFETY_BP_STATUS_417
    self.ford_param = param
    set_at = (2 ** 32 - int(INIT_HOLD * 1e6)) & 0xFFFFFFFF  # as Sim's: the panda's hold over before the drive starts
    self.safety.set_safety_hooks(structs.CarParams.SafetyModel.ford, param)
    self.safety.init_tests()
    self.safety.set_timer(set_at)
    self.safety.safety_tx_hook(libsafety_py.make_CANPacket(*inactive_frame(self.packer, self.canfd)))

  def _can(self, v_ego: float, yaw_rate: float, pscm_state: int, capability: int, yaw_rate_077: float | None = None):
    msgs = super()._can(v_ego, yaw_rate, pscm_state, capability, yaw_rate_077)
    if not self.canfd:
      msgs[-1] = self.packer.make_can_msg("TrailerAid_Data2", 0, {"LatCtlSte_D_Stat_417": pscm_state, "LatCtlLim_D_Stat_417": 0})
    return msgs

  def frame(self, lat_active: bool, pscm_state: int):
    """One 10 ms frame at 25 m/s on a straight road. Returns, for each steering or Lane_Assist_Data1 frame the
    controller sent, in its order: (address, accepted, an active steering request, the camera's forwarded after it)"""
    self.t += 10_000_000
    self.safety.set_timer((self.t // 1000) & 0xFFFFFFFF)
    msgs = self._can(25., 0., pscm_state, 1)
    for addr, dat, bus in msgs:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    self.safety.set_controls_allowed(True)
    self.CI.update([(self.t, [CanData(addr, dat, bus) for addr, dat, bus in msgs])])
    CC = structs.CarControl.new_message()
    CC.latActive = lat_active
    CC_SP = structs.CarControlSP()
    CC_SP.lateralInputs.pandaLateralAllowed = True
    _, sends = self.CI.apply(CC.as_reader(), CC_SP, self.t)
    out = []
    for addr, dat, bus in sends:
      if addr in STEER_ADDRS or addr == LKA:
        accepted = bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
        mode = ((dat[0] >> 4) & 0x7 if addr == 0x3D6 else (dat[4] >> 2) & 0x7) if addr in STEER_ADDRS else 0
        out.append((addr, accepted, accepted and mode != 0, self.safety.safety_fwd_hook(2, LKA) == 0))
    return out


class TestFordLaneKeepingAidHandoff(unittest.TestCase):
  def _engage_and_release(self, car, module, params):
    """openpilot off 1 s with the module available, then steering 1 s (the module reports lane centering from the
    first active request it gets), then released with the module ramping out 0.5 s and then available"""
    sim = HandoffSim(car=car, module=module, params=params)
    events = []
    asked = False
    for step in range(300):
      lat_active = 100 <= step < 200
      state = (2 if asked else 1) if step < 200 else (3 if step < 250 else 1)
      for e in sim.frame(lat_active, state):
        events.append((step,) + e)
        asked = asked or e[2]
    sim.close()
    return events

  def test_the_camera_is_shut_out_before_openpilot_steers(self):
    """Engaging: openpilot's own Lane_Assist_Data1 reaches the panda no later
    than its first active steering request, and from that request on the camera's is never forwarded while openpilot
    steers or the module ramps out; before, with the module's status read, it is; after, it is again"""
    for car, module, params in ((CAR.FORD_F_150_MK14, harness.F150_2021, {}),                          # BluePilot lateral
                                (CAR.FORD_F_150_MK14, harness.F150_2021, {"disable_BP_lat_UI": "1"}),  # comma's steering
                                (CAR.FORD_EXPLORER_MK6, harness.EXPLORER, {})):                        # status on 0x417
      with self.subTest(module=module, params=params):
        events = self._engage_and_release(car, module, params)
        first_active = next(i for i, e in enumerate(events) if e[3])
        before = [e for e in events if e[0] < events[first_active][0]]
        self.assertTrue(before[-1][4], "the camera's forwarded before openpilot steers")
        ramp_end = next(i for i, e in enumerate(events) if e[0] >= 250)
        forwarded = [e[0] for e in events[first_active:ramp_end] if e[4]]
        self.assertEqual(forwarded, [], "the camera's forwarded while openpilot steers or the module ramps out")
        first_own = next(i for i, e in enumerate(events) if e[1] == LKA)
        self.assertLessEqual(first_own, first_active, f"openpilot's own first at step {events[first_own][0]}")
        self.assertEqual(events[first_own][0], events[first_active][0], "in the frame of the first active request")
        self.assertTrue(events[-1][4], "the camera's forwarded again once the module reports lane centering ended")


class TestFordLaneKeepingAidStartUp(unittest.TestCase):
  def test_one_sender_from_the_first_frame_of_ford_mode(self):
    """The panda enters Ford mode while the host already knows the module idle (card parses the car state before the
    panda's mode is set), so the host sends no Lane_Assist_Data1 of its own; the module's status comes once a second
    (0x417) or every 30 ms (0x3CC). From the first frame on, at every one of the camera's 30 ms frames either the
    camera's or openpilot's reaches the module (before: neither for 1.02 s on the Explorer, beyond its
    1 s receive timeout)"""
    for car, module in ((CAR.FORD_EXPLORER_MK6, harness.EXPLORER), (CAR.FORD_EXPLORER_MK6, EXPLORER[1]),
                        (CAR.FORD_F_150_MK14, harness.F150_2021)):
      with self.subTest(module=module):
        class PeriodicStatus(HandoffSim):
          def _can(self, v_ego: float, yaw_rate: float, pscm_state: int, capability: int, yaw_rate_077: float | None = None):
            msgs = super()._can(v_ego, yaw_rate, pscm_state, capability, yaw_rate_077)
            return msgs if (self.canfd or self.t % 1_000_000_000 == 0) else msgs[:-1]
        sim = PeriodicStatus(car=car, module=module)
        try:
          for _ in range(100):
            sim.frame(False, 1)
          self.assertEqual(sim.CI.CS.pscm_lc_state, 1)
          sim.safety.set_safety_hooks(structs.CarParams.SafetyModel.ford, sim.ford_param)  # Ford mode entered
          silent = []
          for tick in range(1, 111):
            own = any(e[0] == LKA and e[1] for e in sim.frame(False, 1))
            if tick % 3 == 0 and not own and sim.safety.safety_fwd_hook(2, LKA) != 0:
              silent.append(tick)
          self.assertEqual(silent, [], "camera frames with neither sender's reaching the module")
        finally:
          sim.close()


class TestFordLaneKeepingAid(unittest.TestCase):
  def test_no_frame_of_its_own_while_openpilot_is_not_steering(self):
    """While openpilot doesn't steer and the module reports lane centering not active, the controller sends no
    Lane_Assist_Data1: the panda forwards the camera's, and Ford's lane keeping and LDW reach the module"""
    for car in (F150, EXPLORER):
      for state in (0, 1, 4):
        cc, dbc = controller(car)
        self.assertEqual(lane_assist(cc, dbc, False, state), [], (car[1], state))

  def test_its_own_frame_while_steering_and_until_lane_centering_ends(self):
    """While it steers, and after a release while the module still reports lane centering active or ramping out
    (2, 3) or its status is not known: openpilot's own frame, one every 30 ms, so the module always has one sender's"""
    for car in (F150, EXPLORER):
      for lat_active, state in ((True, 1), (True, 2), (True, None), (False, 2), (False, 3), (False, None)):
        cc, dbc = controller(car)
        self.assertEqual(len(lane_assist(cc, dbc, lat_active, state, frames=6)), 2, (car[1], lat_active, state))

  def test_its_frame_carries_the_cameras_ldw_intensity(self):
    """Its frame carries the camera's LDW intensity (with intensity 0 the module's LDW is unavailable for 3-4 s after
    every release) and the camera's idle LDW state, never a warning, no intervention, the reference at its physical
    zero and the Quick ramp (the Explorer's own push ends 2.3 times sooner at an engage)"""
    for car in (F150, EXPLORER):
      for stats, intensity, sent_stats in ((7, 2, 7), (0, 1, 0), (5, 3, 5), (2, 2, 7), (4, 1, 7), (1, 3, 7)):
        cc, dbc = controller(car)
        sent = lane_assist(cc, dbc, True, 2, {"LdwActvStats_D_Req": stats, "LdwActvIntns_D_Req": intensity,
                                               "LkaActvStats_D2_Req": 2, "LaRefAng_No_Req": 20.})[0]
        self.assertEqual((sent["LdwActvStats_D_Req"], sent["LdwActvIntns_D_Req"]), (sent_stats, intensity), (car[1], stats))
        self.assertEqual((sent["LkaActvStats_D2_Req"], sent["LaRefAng_No_Req"], sent["LaCurvature_No_Calc"],
                          sent["LaRampType_B_Req"]), (0, 0., 0., 1))

  def test_upstreams_frame_where_the_status_is_not_read(self):
    """On a module whose lane-centering status is not read the panda never forwards the camera's, and the
    controller sends upstream's all-zero frame always, as before"""
    cc, dbc = controller(EXPLORER_OTHER)
    for lat_active in (True, False):
      sent = lane_assist(cc, dbc, lat_active, None, {"LdwActvIntns_D_Req": 2}, frames=6)
      self.assertEqual([m["raw"] for m in sent], [bytes(8)] * 2)


if __name__ == "__main__":
  unittest.main()
