"""
BluePilot (full BluePilot only): Ford's own Lane Keeping Aid and lane-departure vibration while openpilot isn't
steering.

Upstream sends its own all-zero Lane_Assist_Data1 at all times and the panda blocks the camera's, so the steering
module never gets Ford's lane-keeping pushes or LDW, even with openpilot off. Here openpilot sends its frame only while
it steers and until the module reports lane centering ended; otherwise the panda forwards the camera's (modes/ford.h
ford_fwd_hook). What each rule rests on, confirmed on the 2021-23 F-150's ML3V-14D003-BD and the 2021 Explorer's
L1MC-14D003-AL steering modules:
- the frame from the engaging frame on, sent in that frame ahead of its steering message (the panda shuts the camera's
  out from the first active steering request): both modules refuse lane centering while their last Lane_Assist_Data1
  asks for an intervention, and take it 52 ms (BD) / 0.3-0.76 s (the Explorer, its push finishing) after this one;
- until LatCtlSte_D_Stat leaves 2 (active) and 3 (ramping out) after a release: an intervention reaching the module
  in that ramp puts it back to lane centering on openpilot's last frame for as long as the camera asks;
- its content: no intervention, the camera's own LDW intensity and idle LDW state (with the zero intensity LDW is
  unavailable for 3-4 s after every release, with the camera's it warns at once), the reference angle and curvature
  at their physical zero, and LaRampType_B_Req "Quick" (the Explorer ends Ford's push 2.3 times sooner; while steering
  it changes nothing on either module).
Only where the module's lane-centering status is read (CAN FD; the modules that send it on 0x417). On every other Ford
the panda never forwards the camera's and this sends upstream's frame, as before.
"""
from opendbc.bluepilot_lateral.core.strategy import status_on_0x417
from opendbc.car.ford import fordcan
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import FordFlags

LDW_IDLE_STATS = (0, 3, 5, 7)  # LdwActvStats_D_Req: idle and the three suppress values; any other is a warning or demo
LDW_SUPPRESS_BOTH = 7
LC_ENGAGED = (2, 3)            # LatCtlSte_D_Stat: active, ramping out


def create_lka_msg(packer, CAN: CanBus, stock_values: dict):
  """openpilot's own Lane_Assist_Data1 while it steers: no intervention (the panda refuses any), the camera's LDW
  intensity and idle LDW state, the reference angle and curvature at their physical zero, the Quick ramp."""
  ldw_stats = int(stock_values["LdwActvStats_D_Req"])
  values = {
    "LkaActvStats_D2_Req": 0,
    "LkaDrvOvrrd_D_Rq": 0,
    "LdwActvStats_D_Req": ldw_stats if ldw_stats in LDW_IDLE_STATS else LDW_SUPPRESS_BOTH,
    "LdwActvIntns_D_Req": int(stock_values["LdwActvIntns_D_Req"]),
    "LaRefAng_No_Req": 0.,
    "LaCurvature_No_Calc": 0.,
    "LaRampType_B_Req": 1,
  }
  return packer.make_can_msg("Lane_Assist_Data1", CAN.main, values)


class LkaExt:
  def __init__(self, CP):
    # the module's lane-centering status is read on this car (car state pscm_lc_state; the panda the same)
    self.status_read = bool(CP.flags & FordFlags.CANFD) or status_on_0x417(CP.carFw)
    self.sending = False

  @property
  def holds_frame(self) -> bool:
    """openpilot's frame is the one the module has: the panda isn't forwarding the camera's (wheel_alert_ext.py)"""
    return self.sending or not self.status_read

  def sends(self, lat_active: bool, lc_state: int | None) -> bool:
    """Whether openpilot sends its own frame: while it steers, and while the module reports lane centering active
    or ramping out or its status is not known. So the module always has one sender's frame"""
    return lat_active or lc_state is None or lc_state in LC_ENGAGED

  def update(self, CC, CS, packer, CAN: CanBus, on_step: bool) -> list:
    """Every frame; on_step: Lane_Assist_Data1's own 30 ms step. openpilot's frame goes out on the step and in the
    frame it starts sending one, so the module has it before the first active steering request"""
    if not self.status_read:
      return [fordcan.create_lka_msg(packer, CAN)] if on_step else []
    sends = self.sends(CC.latActive, CS.pscm_lc_state)
    starting = sends and not self.sending
    self.sending = sends
    if sends and (on_step or starting):
      return [create_lka_msg(packer, CAN, CS.lka_stock_values)]
    return []
