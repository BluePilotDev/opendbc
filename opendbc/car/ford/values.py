import copy
import re
from dataclasses import dataclass, field, replace
from enum import Enum, IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.lateral import CurvatureSteeringLimits
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarFootnote, CarHarness, CarDocs, CarParts, Column
from opendbc.car.fw_query_definitions import FwQueryConfig, LiveFwVersions, OfflineFwVersions, Request, StdQueries, p16

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 5        # LateralMotionControl, 20Hz
  LKA_STEP = 3          # Lane_Assist_Data1, 33Hz
  ACC_CONTROL_STEP = 2  # ACCDATA, 50Hz
  LKAS_UI_STEP = 100    # IPMA_Data, 1Hz
  ACC_UI_STEP = 20      # ACCDATA_3, 5Hz
  TJA_PRESS_FRAMES = 10
  TJA_PRESS_STEP = 110
  BUTTONS_STEP = 5      # Steering_Data_FD1, 10Hz, but send twice as fast

  STEER_DRIVER_ALLOWANCE = 1.0  # Driver intervention threshold, Nm

  # Curvature rate limits
  # Max curvature is limited by the EPS to an equivalent of ~2.0 m/s^2 at all speeds,
  #  however max curvature rate linearly decreases as speed increases:
  #  ~0.009 m^-1/sec at 7 m/s, ~0.002 m^-1/sec at 35 m/s
  # We observed no windup so we allow higher than EPS
  CURVATURE_LIMITS: CurvatureSteeringLimits = CurvatureSteeringLimits(0.02)  # Max curvature for steering command, m^-1
  CURVATURE_ERROR = 0.002  # ~6 degrees at 10 m/s, ~10 degrees at 35 m/s

  ACCEL_MAX = 2.0               # m/s^2 max acceleration
  ACCEL_MIN = -3.5              # m/s^2 max deceleration
  MIN_GAS = -0.5
  INACTIVE_GAS = -5.0

  def __init__(self, CP):
    pass


class FordSafetyFlags(IntFlag):
  LONG_CONTROL = 1
  CANFD = 2
  TRON = 4


class FordFlags(IntFlag):
  # Detected flags
  HAS_BSM = 2  # blind spot monitoring

  # Static flags
  CANFD = 1
  ALT_STEER_ANGLE = 4  # BluePilot: no SteeringPinion_Data (sunnypilot/car/ford/carstate_ext.py)
  # 16 byte messages (the 2024-26 F-150, the 2025-26 Explorer and Aviator). BluePilot: upstream's bit for it is 4,
  # ALT_STEER_ANGLE here; 8 and 16 are the hybrid data bits (sunnypilot/car/ford/bluepilot/carstate_ext.py)
  TRON = 32


class RADAR:
  DELPHI_ESR = 'ford_fusion_2018_adas'
  DELPHI_MRR = 'FORD_CADS'
  STEER_ASSIST_DATA = 'ford_lincoln_base_pt'  # BluePilot: camera's lead object as radar (sunnypilot/car/ford/bluepilot/radar_ext.py)
  # BluePilot: the CAN FD front radar ML3T-14D049-AL on bus 1 (any CAN FD Ford that has it), with its setting on; the
  # platforms keep STEER_ASSIST_DATA (sunnypilot/car/ford/bluepilot/radar_canfd.py)
  DELPHI_MRR_CANFD = 'FORD_MRR_CANFD'


class Footnote(Enum):
  FOCUS = CarFootnote(
    "Refers only to the Focus Mk4 (C519) available in Europe/China/Taiwan/Australasia, not the Focus Mk3 (C346) in " +
    "North and South America/Southeast Asia.",
    Column.MODEL,
  )
  # BluePilot
  NOT_DRIVEN = CarFootnote(
    "Not driven yet.",
    Column.MODEL,
  )


@dataclass
class FordCarDocs(CarDocs):
  package: str = "Co-Pilot360 Assist+"
  hybrid: bool = False
  plug_in_hybrid: bool = False

  def init_make(self, CP: CarParams):
    harness = CarHarness.ford_q4 if CP.flags & FordFlags.CANFD else CarHarness.ford_q3
    self.car_parts = CarParts.common([harness])

    if harness == CarHarness.ford_q4:
      self.setup_video = "https://www.youtube.com/watch?v=uUGkH6C_EQU"

    if CP.carFingerprint in (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1, CAR.FORD_EXPEDITION_MK4):
      self.setup_video = "https://www.youtube.com/watch?v=MewJc9LYp9M"


@dataclass
class FordPlatformConfig(PlatformConfig[FordCarDocs]):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'ford_lincoln_base_pt',
    Bus.radar: RADAR.DELPHI_MRR,
  })

  def init(self):
    for car_docs in list(self.car_docs):
      if car_docs.hybrid:
        name = f"{car_docs.make} {car_docs.model} Hybrid {car_docs.years}"
        self.car_docs.append(replace(copy.deepcopy(car_docs), name=name))
      if car_docs.plug_in_hybrid:
        name = f"{car_docs.make} {car_docs.model} Plug-in Hybrid {car_docs.years}"
        self.car_docs.append(replace(copy.deepcopy(car_docs), name=name))


@dataclass
class FordCANFDPlatformConfig(FordPlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'ford_lincoln_base_pt',
    Bus.radar: RADAR.STEER_ASSIST_DATA,  # BluePilot
  })

  def init(self):
    super().init()
    self.flags |= FordFlags.CANFD


@dataclass
class FordF150LightningPlatform(FordCANFDPlatformConfig):
  def init(self):
    super().init()

    # Don't show in docs until this issue is resolved. See https://github.com/commaai/openpilot/issues/30302
    self.car_docs = []


class CAR(Platforms):
  FORD_BRONCO_SPORT_MK1 = FordPlatformConfig(
    [FordCarDocs("Ford Bronco Sport 2021-24")],
    CarSpecs(wheelbase=2.67, steerRatio=17.7),
  )
  # BluePilot: chosen in the vehicle list only (no FW fingerprints yet). TRON, as the F-150 2024-26: steered
  # only with the camera's 0x3D6 at 16 bytes, dashcam otherwise (interface.py); the steering module's row by its exact
  # part numbers, the fallback without one. Wheelbase 2668 mm and ratio 16.2 are RZ1C-14D007-AAF's (the 2025 row's data
  # file; As-Built 2670 mm)
  FORD_BRONCO_SPORT_MK1_5 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford Bronco Sport 2025-26")],
    CarSpecs(wheelbase=2.67, steerRatio=16.2),
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )
  FORD_EDGE_MK2 = FordPlatformConfig(  # BluePilot
    [FordCarDocs("Ford Edge 2019-24")],
    CarSpecs(steerRatio=15.3, wheelbase=2.824),
    flags=FordFlags.ALT_STEER_ANGLE,
  )
  FORD_ESCAPE_MK4 = FordPlatformConfig(
    [
      FordCarDocs("Ford Escape 2020-22", hybrid=True, plug_in_hybrid=True),
      FordCarDocs("Ford Kuga 2020-23", "Adaptive Cruise Control with Lane Centering", hybrid=True, plug_in_hybrid=True),
    ],
    CarSpecs(wheelbase=2.71, steerRatio=16.7),
  )
  FORD_ESCAPE_MK4_5 = FordCANFDPlatformConfig(
    [
      FordCarDocs("Ford Escape 2023-24", hybrid=True, plug_in_hybrid=True, setup_video="https://www.youtube.com/watch?v=M6uXf4b2SHM"),
      FordCarDocs("Ford Kuga Hybrid 2024", "All"),
      FordCarDocs("Ford Kuga Plug-in Hybrid 2024", "All"),
    ],
    CarSpecs(wheelbase=2.71, steerRatio=16.7),
  )
  FORD_EXPLORER_MK6 = FordPlatformConfig(
    [
      FordCarDocs("Ford Explorer 2020-24", hybrid=True),  # Hybrid: Limited and Platinum only
      FordCarDocs("Lincoln Aviator 2020-24", "Co-Pilot360 Plus", plug_in_hybrid=True),  # Hybrid: Grand Touring only
    ],
    CarSpecs(wheelbase=3.025, steerRatio=16.8),
  )
  # BluePilot: the 2025-26 refresh (V1MC-14D003-AA and R1MC-14D003-AH, 16-byte lane messages; not driven yet). Wheelbase
  # 3025 mm is in each held data file (V1MC-14D007-GAA, T1MC-14D007-ABC, -FAB); the steering ratio 17.5 is GAA's and
  # ABC's (FAB has 16.5) and is learnt on the car; the rest is FORD_EXPLORER_MK6's. No Bus.radar, as the F-150's
  FORD_EXPLORER_MK6_5 = FordCANFDPlatformConfig(
    [
      FordCarDocs("Ford Explorer 2025-26", "Co-Pilot360 Assist 2.0", footnotes=[Footnote.NOT_DRIVEN]),
      FordCarDocs("Lincoln Aviator 2025-26", "Co-Pilot360 Plus", footnotes=[Footnote.NOT_DRIVEN]),
    ],
    CarSpecs(wheelbase=3.025, steerRatio=17.5),
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )
  FORD_EXPEDITION_MK4 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford Expedition 2022-24", "Co-Pilot360 Assist 2.0", hybrid=False)],
    CarSpecs(wheelbase=3.69, steerRatio=17.0),
  )
  # BluePilot: chosen in the vehicle list only, as FORD_BRONCO_SPORT_MK1_5. Its module is RL14-14D003-AC, the F-150
  # 2024-26's, with its own data files (RL14-14D007-AE, -EE, -GE), so it has no row yet. Wheelbase 3109 mm is two cars'
  # As-Built (an Expedition and a Navigator); the ratio is FORD_EXPEDITION_MK4's (learnt on the car). The name is
  # bp-7.1-tron's, so a selection made there carries over
  FORD_EXPEDITION_MK5_5 = FordCANFDPlatformConfig(
    [
      FordCarDocs("Ford Expedition 2025-26", "Co-Pilot360 Assist 2.0"),
      FordCarDocs("Lincoln Navigator 2025-26", "Co-Pilot360 Plus"),
    ],
    CarSpecs(wheelbase=3.11, steerRatio=17.0),
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )
  FORD_F_150_MK14 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford F-150 2021-23", "Co-Pilot360 Assist 2.0", hybrid=True)],
    CarSpecs(wheelbase=3.69, steerRatio=17.0),
  )
  # BluePilot: no Bus.radar, as upstream's port: the camera's lead object as radar (radar_ext.py) reads the 8-byte DBC
  FORD_F_150_MK14_5 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford F-150 2024-26", "Co-Pilot360 Assist 2.0")],
    FORD_F_150_MK14.specs,
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )
  FORD_F_150_LIGHTNING_MK1 = FordF150LightningPlatform(
    [FordCarDocs("Ford F-150 Lightning 2022-25", "Co-Pilot360 Assist 2.0")],  # BluePilot (bp-full): BP7's years
    CarSpecs(wheelbase=3.70, steerRatio=16.9),
  )
  # BluePilot: chosen in the vehicle list only, as FORD_BRONCO_SPORT_MK1_5. Its modules (PC3C-14D003-BG, -BH) are on the
  # fallback. Wheelbase 4.06 m is a crew cab short bed's (3.5-4.8 m by cab and bed; no data file read for it); the ratio
  # is a start value, learnt on the car
  FORD_F_SUPER_DUTY_MK5 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford F-Series Super Duty 2023-26", "Co-Pilot360 Assist 2.0")],
    CarSpecs(wheelbase=4.06, steerRatio=17.0),
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )
  FORD_FOCUS_MK4 = FordPlatformConfig(
    [FordCarDocs("Ford Focus 2018-22", "Adaptive Cruise Control with Lane Centering", footnotes=[Footnote.FOCUS], hybrid=True)],  # mHEV only
    CarSpecs(wheelbase=2.7, steerRatio=15.0),
  )
  FORD_MAVERICK_MK1 = FordPlatformConfig(
    [
      FordCarDocs("Ford Maverick 2022", "LARIAT Luxury", hybrid=True),
      FordCarDocs("Ford Maverick 2023-24", "Co-Pilot360 Assist", hybrid=True),
    ],
    CarSpecs(wheelbase=3.076, steerRatio=17.0),
  )
  # BluePilot: chosen in the vehicle list only, as FORD_BRONCO_SPORT_MK1_5. Its module (SZ1C-14D003-AE) is on the
  # fallback. Wheelbase 3076 mm is a 2025 truck's As-Built, as FORD_MAVERICK_MK1's; the ratio is FORD_MAVERICK_MK1's
  FORD_MAVERICK_MK1_5 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford Maverick 2025-26", "Co-Pilot360 Assist", hybrid=True)],
    FORD_MAVERICK_MK1.specs,
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )
  FORD_MONDEO_MK5 = FordCANFDPlatformConfig(  # BluePilot
    [FordCarDocs("Ford Mondeo 2014-22", "Adaptive Cruise Control with Lane Centering")],
    CarSpecs(wheelbase=2.85, steerRatio=14.8),
  )
  FORD_MUSTANG_MACH_E_MK1 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford Mustang Mach-E 2021-24", "All", setup_video="https://www.youtube.com/watch?v=AR4_eTF3b_A")],
    CarSpecs(wheelbase=2.984, steerRatio=17.0),  # TODO: check steer ratio
  )
  # BluePilot: chosen in the vehicle list only, as FORD_BRONCO_SPORT_MK1_5. Wheelbase 2984 mm and ratio 14.6 are
  # SJ9C-14D007-AAF's and -ABG's (the 2025 row's data files)
  FORD_MUSTANG_MACH_E_MK1_5 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford Mustang Mach-E 2025-26", "All")],
    CarSpecs(wheelbase=2.984, steerRatio=14.6),
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )
  # BluePilot: chosen in the vehicle list only, as FORD_BRONCO_SPORT_MK1_5. The 2024 row (PR3C-14D003-AD) has path
  # angle, never driven; the 2025 row (SR3C-14D003-AA) is curvature only. Wheelbase 2720 mm and ratio 15.5 are SR3C's
  # tables
  FORD_MUSTANG_MK7 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford Mustang 2024-26", "Co-Pilot360 Assist 2.0")],
    CarSpecs(wheelbase=2.72, steerRatio=15.5),
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )
  FORD_RANGER_MK2 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford Ranger 2024", "Adaptive Cruise Control with Lane Centering", setup_video="https://www.youtube.com/watch?v=2oJlXCKYOy0")],
    CarSpecs(wheelbase=3.27, steerRatio=17.0),
  )
  # BluePilot: chosen in the vehicle list only, as FORD_BRONCO_SPORT_MK1_5. No module of it read (the 2024 Transit's
  # KK21-14D003-AM takes no lane centering at all: Not supported). Wheelbase 3.76 m is the 148 in medium wheelbase's;
  # the ratio is a start value
  FORD_TRANSIT_MK4_5 = FordCANFDPlatformConfig(
    [FordCarDocs("Ford Transit 2025-26", "Co-Pilot360 Assist 2.0")],
    CarSpecs(wheelbase=3.76, steerRatio=17.0),
    {Bus.pt: 'ford_lincoln_base_pt_tron_generated'},
    flags=FordFlags.TRON,
  )


# FW response contains a combined software and part number
# A-Z except no I, O or W
# e.g. NZ6A-14C204-AAA
#      1222-333333-444
# 1 = Model year hint (approximates model year/generation)
# 2 = Platform hint
# 3 = Part number
# 4 = Software version
FW_ALPHABET = b'A-HJ-NP-VX-Z'
FW_PATTERN = re.compile(b'^(?P<model_year_hint>[' + FW_ALPHABET + b'])' +
                        b'(?P<platform_hint>[0-9' + FW_ALPHABET + b']{3})-' +
                        b'(?P<part_number>[0-9' + FW_ALPHABET + b']{5,6})-' +
                        b'(?P<software_revision>[' + FW_ALPHABET + b']{2,})\x00*$')


def get_platform_codes(fw_versions: list[bytes] | set[bytes]) -> set[tuple[bytes, bytes]]:
  codes = set()
  for fw in fw_versions:
    match = FW_PATTERN.match(fw)
    if match is not None:
      codes.add((match.group('platform_hint'), match.group('model_year_hint')))

  return codes


def match_fw_to_car_fuzzy(live_fw_versions: LiveFwVersions, vin: str, offline_fw_versions: OfflineFwVersions) -> set[str]:
  candidates: set[str] = set()

  for candidate, fws in offline_fw_versions.items():
    # Keep track of ECUs which pass all checks (platform hint, within model year hint range)
    valid_found_ecus = set()
    valid_expected_ecus = {ecu[1:] for ecu in fws if ecu[0] in PLATFORM_CODE_ECUS}
    for ecu, expected_versions in fws.items():
      addr = ecu[1:]
      # Only check ECUs expected to have platform codes
      if ecu[0] not in PLATFORM_CODE_ECUS:
        continue

      # BluePilot: a 16-byte platform's steering module must answer a strategy listed for it exactly: its 16-byte receive
      # and its row are read per strategy, so an unlisted level is not taken for one (camera and radar stay fuzzy)
      if ecu[0] == Ecu.eps and CAR(candidate).config.flags & FordFlags.TRON and \
         not set(live_fw_versions.get(addr, set())) & set(expected_versions):
        break

      # Expected platform codes & model year hints
      codes = get_platform_codes(expected_versions)
      expected_platform_codes = {code for code, _ in codes}
      expected_model_year_hints = {model_year_hint for _, model_year_hint in codes}

      # Found platform codes & model year hints
      codes = get_platform_codes(live_fw_versions.get(addr, set()))
      found_platform_codes = {code for code, _ in codes}
      found_model_year_hints = {model_year_hint for _, model_year_hint in codes}

      # Check platform code matches for any found versions
      if not any(found_platform_code in expected_platform_codes for found_platform_code in found_platform_codes):
        break

      # Check any model year hint within range in the database. Note that some models have more than one
      # platform code per ECU which we don't consider as separate ranges
      if not any(min(expected_model_year_hints) <= found_model_year_hint <= max(expected_model_year_hints) for
                 found_model_year_hint in found_model_year_hints):
        break

      valid_found_ecus.add(addr)

    # If all live ECUs pass all checks for candidate, add it as a match
    if valid_expected_ecus.issubset(valid_found_ecus):
      candidates.add(candidate)

  # BluePilot: last resort when the firmware told us nothing; stays flagged fuzzy because a VIN
  # identifies the vehicle, not its ADAS hardware
  if not candidates:
    from opendbc.sunnypilot.car.ford.fingerprints_ext import match_vin_to_car
    candidates = match_vin_to_car(vin)

  return candidates


# All of these ECUs must be present and are expected to have platform codes we can match
PLATFORM_CODE_ECUS = (Ecu.abs, Ecu.fwdCamera, Ecu.fwdRadar, Ecu.eps)

DATA_IDENTIFIER_FORD_ASBUILT = 0xDE00

ASBUILT_BLOCKS: list[tuple[int, list]] = [
  (1, [Ecu.debug, Ecu.fwdCamera, Ecu.eps]),
  (2, [Ecu.abs, Ecu.debug, Ecu.eps]),
  (3, [Ecu.abs, Ecu.debug, Ecu.eps]),
  (4, [Ecu.debug, Ecu.fwdCamera]),
  (5, [Ecu.debug]),
  (6, [Ecu.debug]),
  (7, [Ecu.debug]),
  (8, [Ecu.debug]),
  (9, [Ecu.debug]),
  (16, [Ecu.debug, Ecu.fwdCamera]),
  (18, [Ecu.fwdCamera]),
  (20, [Ecu.fwdCamera]),
  (21, [Ecu.fwdCamera]),
]


def ford_asbuilt_block_request(block_id: int):
  return bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + p16(DATA_IDENTIFIER_FORD_ASBUILT + block_id - 1)


def ford_asbuilt_block_response(block_id: int):
  return bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + p16(DATA_IDENTIFIER_FORD_ASBUILT + block_id - 1)


FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"[A-HJ-NP-VX-Z][0-9A-HJ-NP-VX-Z]{3}-[0-9A-HJ-NP-VX-Z]{5,6}-[A-HJ-NP-VX-Z]{2,}\x00*",
  requests=[
    # CAN and CAN FD queries are combined.
    # FIXME: For CAN FD, ECUs respond with frames larger than 8 bytes on the powertrain bus
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.debug, Ecu.engine, Ecu.eps, Ecu.fwdCamera, Ecu.fwdRadar, Ecu.shiftByWire],
      logging=True,
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.debug, Ecu.engine, Ecu.eps, Ecu.fwdCamera, Ecu.fwdRadar, Ecu.shiftByWire],
      bus=0,
    ),
    *[Request(
      [StdQueries.TESTER_PRESENT_REQUEST, ford_asbuilt_block_request(block_id)],
      [StdQueries.TESTER_PRESENT_RESPONSE, ford_asbuilt_block_response(block_id)],
      whitelist_ecus=ecus,
      bus=0,
      logging=True,
    ) for block_id, ecus in ASBUILT_BLOCKS],
    # BluePilot: the steering module's strategy (F188), data file (F10A) and calibration (F124), logged and never
    # matched: they are the key of the module's row (bluepilot_lateral/core/strategy.py). Each is asked once here. F188
    # is asked again though the first two requests above ask it: a 2021 F-150 started while the comma was booting
    # answered none of the steering module's early requests (F188, DE00-DE02) and both of these later ones, so the row
    # had no strategy and the drive fell back. +0.1 s a start when the module doesn't answer
    *[Request(
      [StdQueries.TESTER_PRESENT_REQUEST, bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + p16(did)],
      [StdQueries.TESTER_PRESENT_RESPONSE, bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + p16(did)],
      whitelist_ecus=[Ecu.eps],
      bus=0,
      logging=True,
    ) for did in (0xF188, 0xF10A, 0xF124)],
    # End BluePilot
  ],
  extra_ecus=[
    (Ecu.engine, 0x7e0, None),        # Powertrain Control Module
                                      # Note: We are unlikely to get a response from behind the gateway
    (Ecu.shiftByWire, 0x732, None),   # Gear Shift Module
    (Ecu.debug, 0x7d0, None),         # Accessory Protocol Interface Module
  ],
  # BluePilot: the 2025 F-150 Lightning Flash EPS at 0x730 responds to Mazda's UDS query but not
  # to Ford's auxiliary (bus 0) query, so all Ford-tagged EPS responses arrive with logging=True
  # and are filtered out of the matching dict. Mark EPS non-essential for MK1 so the missing
  # Ford-tagged matching-eligible EPS response doesn't block matching. The unique TL38-2D053-AD
  # (ABS) + RB5T-14D049-AB (radar) FWs still identify MK1 cleanly.
  non_essential_ecus={Ecu.eps: [CAR.FORD_F_150_LIGHTNING_MK1, CAR.FORD_EXPEDITION_MK4]},
  # Custom fuzzy fingerprinting function using platform and model year hints
  match_fw_to_car_fuzzy=match_fw_to_car_fuzzy,
)

DBC = CAR.create_dbc_map()
