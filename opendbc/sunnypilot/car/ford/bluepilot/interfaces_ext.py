"""
BluePilot (full BluePilot only): Ford longitudinal mode selection, from BluePilot 7.

Every Ford gets the alpha longitudinal toggle, and the toggle decides: on = openpilot
longitudinal, off = the car's own ACC. Upstream only offers the toggle on Fords without a
radar in the DBC (CAN FD) and always runs openpilot longitudinal on the CAN Fords that have one.

The 16-byte Fords (FordFlags.TRON: the 2024-26 F-150, the 2025-26 Explorer and Aviator) are the exception: the
car's own ACC, and no toggle.

Called at the end of CarInterface._get_params() in opendbc/car/ford/interface.py.
"""
from opendbc.bluepilot_lateral.core.strategy import status_on_0x417
from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import Bus, structs
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import DBC, FordFlags, FordSafetyFlags
from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import (FORD_FLAG_BP_CHARGING_DATA, FORD_FLAG_BP_HEV_BATTERY_DATA,
                                                                FORD_FLAG_BP_HEV_CLUSTER_DATA)
from opendbc.sunnypilot.car.ford.bluepilot.radar_canfd import YAW_COMP_ADDR
from opendbc.sunnypilot.car.ford.bluepilot.values_bp import FORD_REGEN_TORQUE_LIMIT_WHEEL_RADIUS_M, FordSafetyFlagsBP

# Safety param bit (ford.h): restrict a CAN Ford to the stock TX set (no ACCDATA), so the car's
# own ACC runs. Upstream's CAN Ford always gets the longitudinal set, so the bit is BluePilot's
# own and the top bit, as far as possible from where upstream adds Ford flags.
FORD_SAFETY_BP_STOCK_LONG = 0x8000
# Safety param bit (ford.h): the steering module sends its lane-centering status on 0x417 (TrailerAid_Data2 byte 2,
# the 2020-24 Explorer's programs), so the panda can forward the camera's Lane_Assist_Data1 while openpilot isn't
# steering. Below bit 9: StarPilot packs BluePilot's startup bits into bits 9-15
FORD_SAFETY_BP_STATUS_417 = 0x100


def apply_ford_ext_params(ret: structs.CarParams, alpha_long: bool, fingerprint) -> None:
  # the 16-byte Fords (FordFlags.TRON): Ford's own ACC and no toggle, as car/ford/interface.py leaves it
  tron = bool(ret.flags & FordFlags.TRON)
  ret.alphaLongitudinalAvailable = not tron
  ret.openpilotLongitudinalControl = bool(alpha_long) and not tron

  safety = ret.safetyConfigs[-1]
  if ret.openpilotLongitudinalControl:
    safety.safetyParam |= FordSafetyFlags.LONG_CONTROL.value
  else:
    safety.safetyParam &= ~FordSafetyFlags.LONG_CONTROL.value
    if not ret.flags & FordFlags.CANFD:
      safety.safetyParam |= FORD_SAFETY_BP_STOCK_LONG

  # hybrid/EV data the car state reads (carstate_ext.py), from the fingerprint: the cluster's
  # hybrid display message, and all three traction battery messages
  main_bus = fingerprint[CanBus(fingerprint=fingerprint).main]
  if 0x365 in main_bus:  # Cluster_HEV_Data2
    ret.flags |= FORD_FLAG_BP_HEV_CLUSTER_DATA
  if all(addr in main_bus for addr in (0x07A, 0x24B, 0x24C)):  # Battery_Traction_1/3/4_FD1
    ret.flags |= FORD_FLAG_BP_HEV_BATTERY_DATA
  # the pack's charge-power limit (0x24D) on a BEV (0x7B, pack current: hybrids don't send it)
  if 0x24D in main_bus and 0x7B in main_bus:
    ret.flags |= FORD_FLAG_BP_CHARGING_DATA


def apply_regen_safety_param(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """Deep regen coasting needs the live pack limit, so only a BEV that reports it may ask the panda for the deeper floor.
  The Lightning stays at the stock floor: nothing deeper has been driven on it."""
  if (CP.brand == "ford" and CP.flags & FORD_FLAG_BP_CHARGING_DATA and CP.carFingerprint not in FORD_REGEN_TORQUE_LIMIT_WHEEL_RADIUS_M
      and int(params_dict.get("BPLongRegenBlend", 0) or 0) == 1):
    CP_SP.safetyParam |= FordSafetyFlagsBP.REGEN_BLEND


def apply_status_417_safety_param(CP: structs.CarParams) -> None:
  """Called from setup_interfaces at car init, after the library's car init has given back the part numbers the
  steering module last answered (bluepilot_lateral init_ford_lateral_sp): the panda reads the module's lane-centering
  status on 0x417 (modes/ford.h) exactly where the car code does (lka_ext.py, carstate.py), from the same CP.carFw."""
  if CP.brand != "ford" or CP.flags & FordFlags.CANFD:
    return
  safety = CP.safetyConfigs[-1]
  if status_on_0x417(CP.carFw):
    safety.safetyParam |= FORD_SAFETY_BP_STATUS_417
  else:
    safety.safetyParam &= ~FORD_SAFETY_BP_STATUS_417


def apply_ford_ext_params_sp(ret: structs.CarParamsSP, stock_cp: structs.CarParams, fingerprint: dict[int, dict[int, int]]) -> None:
  """Called at the end of CarInterface._get_params_sp() in opendbc/car/ford/interface.py."""
  # ICBM: sunnypilot/car/ford/bluepilot/icbm.py. Not on the 16-byte platforms (FordFlags.TRON): their set-speed presses
  # have not been tried on those cars, and the only button presses sent there are upstream's
  ret.intelligentCruiseButtonManagementAvailable = not stock_cp.flags & FordFlags.TRON
  # the brake module's compensated yaw rate (0x077) on the main bus: BluePilot's own lateral measures on it, in the car
  # state and the panda, as firmware control does (startup bit 12, BluePilotDev/bluepilot-lateral#102). The library
  # applies it only to classic without its pinion source (values_ext.measures_on_0x077, safety/ford.h ford_bp_init). Only
  # at the length the panda's receive check takes, the platform's DBC's (8 bytes; 16 on the 16-byte platforms)
  length = DBCFile(DBC[stock_cp.carFingerprint][Bus.pt]).msgs[YAW_COMP_ADDR].size
  if fingerprint.get(CanBus(fingerprint=fingerprint).main, {}).get(YAW_COMP_ADDR) == length:
    ret.safetyParam |= FordSafetyFlagsSP.COMPENSATED_YAW
