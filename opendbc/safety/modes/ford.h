#ifndef SAFETY_MODES_FORD_H
#define SAFETY_MODES_FORD_H

#include "opendbc/safety/declarations.h"

// Safety-relevant CAN messages for Ford vehicles.
#define FORD_EngBrakeData          0x165U   // RX from PCM, for driver brake pedal and cruise state
#define FORD_EngVehicleSpThrottle  0x204U   // RX from PCM, for driver throttle input
#define FORD_DesiredTorqBrk        0x213U   // RX from ABS, for standstill state
#define FORD_BrakeSysFeatures      0x415U   // RX from ABS, for vehicle speed
#define FORD_EngVehicleSpThrottle2 0x202U   // RX from PCM, for second vehicle speed
#define FORD_Yaw_Data_FD1          0x91U    // RX from RCM, for yaw rate
#define FORD_BrakeSnData_3         0x77U    // RX from ABS, for compensated yaw rate
#define FORD_SteeringPinion_Data   0x7EU    // RX from PSCM, BluePilot's own lateral: its optional angle_meas source
#define FORD_Steering_Data_FD1     0x083U   // TX by OP, various driver switches and LKAS/CC buttons
#define FORD_ACCDATA               0x186U   // TX by OP, ACC controls
#define FORD_ACCDATA_3             0x18AU   // TX by OP, ACC/TJA user interface
#define FORD_Lane_Assist_Data1     0x3CAU   // TX by OP, Lane Keep Assist
#define FORD_LateralMotionControl  0x3D3U   // TX by OP, Lateral Control message
#define FORD_LateralMotionControl2 0x3D6U   // TX by OP, alternate Lateral Control message
#define FORD_IPMA_Data             0x3D8U   // TX by OP, IPMA and LKAS user interface
#define FORD_Lane_Assist_Data3_FD1 0x3CCU   // RX from PSCM, its lane-centering status (CAN FD)
#define FORD_TrailerAid_Data2      0x417U   // RX from PSCM, its lane-centering status (the 2020-24 Explorer's programs)
#define FORD_LaneChange_Disp       0x4D6U   // BluePilot: TX by OP, CAN FD cluster lane-change display
#define FORD_TrailerInfo_FD1       0x443U   // BluePilot: RX from GWM and TX by OP to the camera side, the trailer-light relay
#define FORD_APIM_Request_1_FD1    0x227U   // BluePilot: RX from GWM and TX by OP to the camera side, the trailer-light relay
#define FORD_Gear_Shift_by_Wire_FD1 0x5AU   // BluePilot: RX from GWM, the shifter's position, for the trailer-light relay

// CAN bus numbers.
#define FORD_MAIN_BUS 0U

static uint8_t ford_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cnt
    cnt = (msg->data[2] >> 2) & 0xFU;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYaw_No_Cnt
    cnt = msg->data[5];
  }
  if (msg->addr == FORD_SteeringPinion_Data) {
    // Signal: StePinAn_No_Cnt (47|4@0+)
    cnt = (msg->data[5] >> 4) & 0xFU;
  }
  return cnt;
}

static uint32_t ford_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cs
    chksum = msg->data[3];
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYawW_No_Cs
    chksum = msg->data[4];
  }
  return chksum;
}

static uint32_t ford_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    chksum += msg->data[0] + msg->data[1];  // Veh_V_ActlBrk
    chksum += msg->data[2] >> 6;                    // VehVActlBrk_D_Qf
    chksum += (msg->data[2] >> 2) & 0xFU;           // VehVActlBrk_No_Cnt
    chksum = 0xFFU - chksum;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    chksum += msg->data[0] + msg->data[1];  // VehRol_W_Actl
    chksum += msg->data[2] + msg->data[3];  // VehYaw_W_Actl
    chksum += msg->data[5];                         // VehRollYaw_No_Cnt
    chksum += msg->data[6] >> 6;                    // VehRolWActl_D_Qf
    chksum += (msg->data[6] >> 4) & 0x3U;           // VehYawWActl_D_Qf
    chksum = 0xFFU - chksum;
  }
  return chksum;
}

static bool ford_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == FORD_BrakeSysFeatures) {
    valid = (msg->data[2] >> 6) == 0x3U;           // VehVActlBrk_D_Qf
  }
  if (msg->addr == FORD_EngVehicleSpThrottle2) {
    valid = ((msg->data[4] >> 5) & 0x3U) == 0x3U;  // VehVActlEng_D_Qf
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    valid = ((msg->data[6] >> 4) & 0x3U) == 0x3U;  // VehYawWActl_D_Qf
  }
  if (msg->addr == FORD_BrakeSnData_3) {
    // BluePilot: VehYawComp_W_Actl has no quality flag: its top two values mean no value (the ABS sends 0xFFE while it
    // starts and 0xFFF when the RCM's yaw rate fails its checks; the PSCM drops it on 0xFFE)
    valid = ((((uint32_t)msg->data[2] & 0x0FU) << 8U) | msg->data[3]) < 0xFFEU;
  }
  if (msg->addr == FORD_SteeringPinion_Data) {
    valid = ((msg->data[5] >> 2) & 0x3U) == 0x3U;  // StePinCompAnEst_D_Qf (3=OK)
  }
  return valid;
}

#define FORD_INACTIVE_CURVATURE 1000
#define FORD_INACTIVE_CURVATURE_RATE 4096U
#define FORD_INACTIVE_PATH_OFFSET 512U
#define FORD_INACTIVE_PATH_ANGLE 1000U

#define FORD_CANFD_INACTIVE_CURVATURE_RATE 1024U

static const CurvatureSteeringLimits FORD_STEERING_LIMITS = {
  .max_curvature = 1000,              // 0.02 rad/m * curvature_to_can
  .curvature_to_can = 50000.0f,       // CAN units per rad/m
  .frequency = 20,                    // Hz
  .max_curvature_error = 100,         // 0.002 rad/m * curvature_to_can
  .curvature_error_min_speed = 10.0f,  // m/s
  .max_steer_power = 0,               // disabled, Ford has no steed power signal
};

// BluePilot: Ford's own Lane Keeping Aid while openpilot isn't steering. One rule: exactly one sender's
// Lane_Assist_Data1 reaches the steering module, the camera's unless openpilot holds the module. openpilot holds it
// from an active steering request this mode lets through until the module next reports lane centering neither active
// nor ramping out (LatCtlSte_D_Stat 2 or 3; a report of 2 or 3 holds it too), and for the next FORD_LKA_HOLD_FRAMES of
// the camera's frames after openpilot's own Lane_Assist_Data1 or an active request. An intervention reaching the
// module in lane centering's ramp-out after a release puts it back to lane centering on openpilot's last command for
// as long as the camera asks; two senders interleaved flip its state every frame (confirmed on the F-150's and the
// Explorer's modules). Nothing is held at init, so the camera's passes from the first frame
// (the host sends its own while the module's status is 2, 3 or unknown to it); a lost status stream keeps the last
// state; the hold counts the camera's frames, not time, so it never comes back. Only where that status is read: CAN FD
// (0x3CC) and the modules that send it on 0x417 (BluePilot's bit FORD_PARAM_BP_STATUS_417); elsewhere never forwarded
// One rule, counted in camera frames: a timer and a fresh-status flag were tried and dropped
// The state is in each redundant safety copy (declarations.h): safety_setup.ford_lka_fwd_available, the module's
// lane-centering status is read on this car; safety.ford_lc_held, openpilot asked to steer, or the module reported 2 or
// 3, since its last idle report; safety.ford_lka_hold_frames, camera frames still held after openpilot's own frame or an
// active request. The forward hook runs once per copy, so a global count would go down twice a frame
#define FORD_LKA_HOLD_FRAMES 7U  // a choice: the camera's 30 ms frames, more than six, well under the modules' 1 s receive timeout

static void ford_lc_status_rx(uint8_t state) {
  safety.ford_lc_held = (state == 2U) || (state == 3U);
}

// openpilot's own Lane_Assist_Data1 or an active steering request let through
static void ford_lka_hold(bool lat_active) {
  safety.ford_lka_hold_frames = FORD_LKA_HOLD_FRAMES;
  if (lat_active) {
    safety.ford_lc_held = true;
  }
}

// BluePilot: the trailer-light relay, a Ford's trailer side view on the turn signal (any CAN FD Ford, not the 16-byte
// Fords; driven on an F-150 Lightning). The camera side of the harness is told a trailer light is plugged in (TrailerInfo_FD1 0x443,
// TrlrLampCnnct_B_Actl) with a 0.9 m trailer (APIM_Request_Signals_1_FD1 0x227, Btt_L_Actl2), what the truck itself
// reports with a light plugged in, so it shows its own trailer side view while the stalk is held. Nothing is invented:
// openpilot may send only the car's own frame of each, fresh, either unchanged or with that one field changed, and
// changed only while the car's own field says no light and no length.
// The light is on for a session: it starts when the stalk is held to one side in a forward gear and lasts until the
// truck is stopped with the stalk in neutral, or is in Park or Reverse. Taking the light away while the truck moves
// turns its blind-spot monitoring off until it stops (route 0000006b), so the session doesn't end with the stalk; and
// a shorter trailer turns it off at once (route 0000006a), so the length is exactly 0.9 m.
// The panda's limits are a margin later than the host's, so the host always stops first and a copy already on its way
// is never refused: the session ends FORD_TRLR_END_GRACE_US after the panda sees it end (the host stops when it does,
// a few ms later); a copy of the car's frame before its latest counts while the latest is under FORD_TRLR_PREV_US old.
// While a changed copy holds, the car's own frame is not forwarded to the camera side, so the two don't alternate (the
// view flips every second); the hold ends with the session, and FORD_TRLR_HOLD_US after the last changed copy, so a
// host that stops sending hands the camera side back to the car's own frames
#define FORD_TRLR_FRESH_US 1500000U          // the car sends both at 1 Hz
#define FORD_TRLR_HOLD_US 1200000U           // a little over the car's 1 s
#define FORD_TRLR_INPUT_FRESH_US 300000U     // the stalk (10 Hz) and the gear (10 Hz)
#define FORD_TRLR_MIN_GAP_US 100000U         // a changed copy of each at most every 100 ms (the host: 150 ms)
#define FORD_TRLR_END_GRACE_US 500000U       // changed copies still allowed this long after the session's end
#define FORD_TRLR_PREV_US 200000U            // a copy of the car's frame before its latest, while the latest is this new
#define FORD_TRLR_LEN_NO_DATA 126U           // Btt_L_Actl2's raw value for no length
#define FORD_TRLR_LEN 9U                     // 0.9 m (0.1 m per bit): what the truck reports with a light plugged in
#define FORD_GEAR_PARK 0U                    // TrnRng_D_RqGsm
#define FORD_GEAR_REVERSE 1U

static bool ford_trlr_fresh(bool seen, uint32_t ts, uint32_t limit) {
  return seen && (safety_get_ts_elapsed(safety_ts, ts) < limit);
}

static bool ford_turn_signal_on(void) {
  const bool side = (safety.ford_turn_stalk == 1U) || (safety.ford_turn_stalk == 2U);
  return side && ford_trlr_fresh(true, safety.ford_turn_stalk_ts, FORD_TRLR_INPUT_FRESH_US);
}

static bool ford_trlr_gear_fresh(void) {
  return ford_trlr_fresh(safety.ford_gear_seen, safety.ford_gear_ts, FORD_TRLR_INPUT_FRESH_US);
}

// Drive, Sport or Low: a session starts only in these
static bool ford_forward_gear(void) {
  return (safety.ford_gear >= 3U) && (safety.ford_gear <= 5U) && ford_trlr_gear_fresh();
}

// the session's end: stopped with the stalk in neutral, or Park or Reverse (a trailer light turns the rear parking
// sensors off)
static bool ford_trlr_end_condition(void) {
  const bool park_or_reverse = (safety.ford_gear == FORD_GEAR_PARK) || (safety.ford_gear == FORD_GEAR_REVERSE);
  return (!safety.vehicle_moving && !ford_turn_signal_on()) || park_or_reverse;
}

// called on every frame that moves the session: the stalk, the gear, the standstill flag
static void ford_trlr_update_session(void) {
  if (ford_turn_signal_on() && ford_forward_gear()) {
    safety.ford_trlr_active = true;
    safety.ford_trlr_ending = false;
  } else if (safety.ford_trlr_active) {
    if (!ford_trlr_end_condition()) {
      safety.ford_trlr_ending = false;
    } else if (!safety.ford_trlr_ending) {
      safety.ford_trlr_ending = true;
      safety.ford_trlr_end_ts = safety_ts;
    } else if (safety_get_ts_elapsed(safety_ts, safety.ford_trlr_end_ts) >= FORD_TRLR_END_GRACE_US) {
      safety.ford_trlr_active = false;
      safety.ford_trlr_ending = false;
      safety.ford_trlr_info_held = false;
      safety.ford_trlr_len_held = false;
    } else {
      // ending, within the grace
    }
  } else {
    // no session
  }
}

// the session, with its end's grace, while the stalk and the gear keep coming. The bit is checked by every caller:
// ford_trlr_tx_443/227 before a changed copy, and ford_trlr_held only once one of those has set the hold
static bool ford_trlr_session_on(void) {
  const bool in_grace = !safety.ford_trlr_ending ||
                        (safety_get_ts_elapsed(safety_ts, safety.ford_trlr_end_ts) < FORD_TRLR_END_GRACE_US);
  const bool inputs = ford_trlr_fresh(true, safety.ford_turn_stalk_ts, FORD_TRLR_INPUT_FRESH_US) && ford_trlr_gear_fresh();
  return safety.ford_trlr_active && in_grace && inputs;
}

// a changed copy: in a session, spaced from the last
static bool ford_trlr_changed_allowed(bool held, uint32_t last_tx_ts) {
  const bool spaced = !held || (safety_get_ts_elapsed(safety_ts, last_tx_ts) >= FORD_TRLR_MIN_GAP_US);
  return ford_trlr_session_on() && spaced;
}

// msg is ref, the car's frame, but in the bits of mask in byte changed_byte
static bool ford_trlr_copy(const CANPacket_t *msg, const uint8_t ref[8], uint32_t changed_byte, uint8_t mask) {
  bool copy = true;
  for (uint32_t i = 0U; i < 8U; i++) {
    const uint8_t keep = (i == changed_byte) ? (uint8_t)(~mask) : 0xFFU;
    copy = copy && ((msg->data[i] & keep) == (ref[i] & keep));
  }
  return copy;
}

static bool ford_trlr_held(bool held, uint32_t last_tx_ts) {
  return held && ford_trlr_session_on() && (safety_get_ts_elapsed(safety_ts, last_tx_ts) < FORD_TRLR_HOLD_US);
}

// the car's frame msg copies, one whose field is free (no light, no length): its latest, or the one before while the
// latest is new. 0 if neither. A latest that isn't free doesn't hide the one before: a real light plugged in just
// before a copy of the frame without it arrives
static const uint8_t *ford_trlr_ref(const CANPacket_t *msg, const uint8_t latest[8], const uint8_t prev[8], uint32_t latest_ts,
                                    bool prev_seen, uint32_t changed_byte, uint8_t mask, bool latest_free, bool prev_free) {
  const uint8_t *ref = NULL;
  if (latest_free && ford_trlr_copy(msg, latest, changed_byte, mask)) {
    ref = latest;
  } else if (prev_free && prev_seen && (safety_get_ts_elapsed(safety_ts, latest_ts) < FORD_TRLR_PREV_US) &&
             ford_trlr_copy(msg, prev, changed_byte, mask)) {
    ref = prev;
  } else {
    // a copy of neither
  }
  return ref;
}

static bool ford_trlr_tx_443(const CANPacket_t *msg) {
  bool allowed = false;
  const bool fresh = ford_trlr_fresh(safety.ford_trlr_info_seen, safety.ford_trlr_info_ts, FORD_TRLR_FRESH_US);
  const uint8_t *ref = ford_trlr_ref(msg, safety.ford_trlr_info, safety.ford_trlr_info_prev, safety.ford_trlr_info_ts,
                                     safety.ford_trlr_info_prev_seen, 0U, 0x80U,
                                     (safety.ford_trlr_info[0] & 0x80U) == 0U,         // no light plugged in
                                     (safety.ford_trlr_info_prev[0] & 0x80U) == 0U);
  if (safety_setup.ford_trailer_light && fresh && (ref != NULL)) {
    if ((msg->data[0] & 0x80U) != 0U) {
      allowed = ford_trlr_changed_allowed(safety.ford_trlr_info_held, safety.ford_trlr_info_tx_ts);
      if (allowed) {
        safety.ford_trlr_info_held = true;
        safety.ford_trlr_info_tx_ts = safety_ts;
      }
    } else {
      allowed = true;  // the car's own frame, sooner than forwarding: ends the hold
      safety.ford_trlr_info_held = false;
    }
  }
  return allowed;
}

static bool ford_trlr_tx_227(const CANPacket_t *msg) {
  bool allowed = false;
  const bool fresh = ford_trlr_fresh(safety.ford_trlr_len_seen, safety.ford_trlr_len_ts, FORD_TRLR_FRESH_US);
  const uint8_t *ref = ford_trlr_ref(msg, safety.ford_trlr_len, safety.ford_trlr_len_prev, safety.ford_trlr_len_ts,
                                     safety.ford_trlr_len_prev_seen, 6U, 0xFEU,
                                     (safety.ford_trlr_len[6] >> 1) == FORD_TRLR_LEN_NO_DATA,  // no length of its own
                                     (safety.ford_trlr_len_prev[6] >> 1) == FORD_TRLR_LEN_NO_DATA);
  if (safety_setup.ford_trailer_light && fresh && (ref != NULL)) {
    const uint8_t length = msg->data[6] >> 1;  // Signal: Btt_L_Actl2
    if (length == FORD_TRLR_LEN_NO_DATA) {
      allowed = true;  // the car's own frame, sooner than forwarding: ends the hold
      safety.ford_trlr_len_held = false;
    } else if (length == FORD_TRLR_LEN) {
      allowed = ford_trlr_changed_allowed(safety.ford_trlr_len_held, safety.ford_trlr_len_tx_ts);
      if (allowed) {
        safety.ford_trlr_len_held = true;
        safety.ford_trlr_len_tx_ts = safety_ts;
      }
    } else {
      // any other length: refused (a shorter trailer turns blind-spot monitoring off)
    }
  }
  return allowed;
}

// BluePilot: regen coasting (SP param bit 14), set in ford_init: propulsion requests may go down to -1.6 m/s^2
static bool ford_bp_regen_blend = false;
// End BluePilot

static bool ford_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  if ((bus_num == 2) && (addr == 0x3CA)) {  // the camera's Lane_Assist_Data1
    block_msg = !safety_setup.ford_lka_fwd_available || safety.ford_lc_held || (safety.ford_lka_hold_frames > 0U);
    if (safety.ford_lka_hold_frames > 0U) {
      safety.ford_lka_hold_frames--;
    }
  }
  // BluePilot: the trailer-light relay holds the car's own frames from the camera side while its copies are sent
  if ((bus_num == 0) && (addr == 0x443)) {  // TrailerInfo_FD1
    block_msg = ford_trlr_held(safety.ford_trlr_info_held, safety.ford_trlr_info_tx_ts);
  }
  if ((bus_num == 0) && (addr == 0x227)) {  // APIM_Request_Signals_1_FD1
    block_msg = ford_trlr_held(safety.ford_trlr_len_held, safety.ford_trlr_len_tx_ts);
  }
  return block_msg;
}

// BluePilot: firmware control's steering check, with comma's band on its rows without path angle
// (lateral_declarations.h, host bindings): with firmware control this mode measures the curvature on 0x077, the yaw
// the steering module steers on. Its speed mismatch check is the library's default, comma's speed_mismatch_check
#define BP_HOST_CURVATURE_BAND_LIMITS FORD_STEERING_LIMITS
// cppcheck-suppress misra-c2012-20.1; needs the Ford constants defined above
#include "opendbc/bluepilot_lateral/safety/ford.h"

static void ford_rx_hook(const CANPacket_t *msg) {
  // Update in motion state from standstill signal
  if (msg_matches(msg, FORD_DesiredTorqBrk, FORD_MAIN_BUS)) {
    // Signal: VehStop_D_Stat
    safety.vehicle_moving = ((msg->data[3] >> 3) & 0x3U) != 1U;
  }

  // Update vehicle speed
  if (msg_matches(msg, FORD_BrakeSysFeatures, FORD_MAIN_BUS)) {
    // Signal: Veh_V_ActlBrk
    UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 0, 2) * 0.01f * KPH_TO_MS);
  }

  // Check vehicle speed against a second source
  if (msg_matches(msg, FORD_EngVehicleSpThrottle2, FORD_MAIN_BUS)) {
    // Disable controls if speeds from ABS and PCM ECUs are too far apart.
    // Signal: Veh_V_ActlEng
    float filtered_pcm_speed = (float)GET_BYTES_BE(msg, 6, 2) * 0.01f * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED_2(filtered_pcm_speed);
  }

  // BluePilot, firmware control only: update vehicle curvature from the compensated yaw rate, the one every PSCM run
  // steers on (the ABS forms it from the RCM's yaw rate less the offset it learns). The RCM's yaw rate keeps its
  // receive checks. Not 0x091: with the brake module's learnt offset the band on 0x091 drifts the truck. 0x077 is a
  // receive check, so it reaches this hook, only with firmware control (ford_init's firmware lists)
  if (msg_matches(msg, FORD_BrakeSnData_3, FORD_MAIN_BUS)) {
    // FIXME: safety can receive yaw before new vehicle speed, it should recompute meas on either received
    // Signal: VehYawComp_W_Actl
    // TODO: we should use the speed which results in the closest angle measurement to the desired angle
    uint32_t ford_yaw_raw = GET_BYTES_BE(msg, 2, 2) & 0xFFFU;
    float ford_yaw_rate = (((float)ford_yaw_raw * 0.03663f) - 75.0f) * (3.14159265f / 180.0f);
    float current_curvature = ford_yaw_rate / safety_max_float(vehicle_speed_ms(safety.vehicle_speed.values[0]), 0.1f);
    // convert current curvature into units on CAN for comparison with desired curvature
    update_sample(&safety.curvature_state.meas, ROUND(current_curvature * FORD_STEERING_LIMITS.curvature_to_can));
  }

  // Update vehicle yaw rate
  // BluePilot: not with firmware control (0x077, above), nor with BluePilot's own lateral's pinion source (ford_bpc_rx_hook)
  if (msg_matches(msg, FORD_Yaw_Data_FD1, FORD_MAIN_BUS) && !BP_HOST_STATE.firmware && !BP_HOST_STATE.pinion_curvature) {
    // FIXME: safety can receive yaw before new vehicle speed, it should recompute meas on either received
    // Signal: VehYaw_W_Actl
    // TODO: we should use the speed which results in the closest angle measurement to the desired angle
    float ford_yaw_rate = ((float)GET_BYTES_BE(msg, 2, 2) * 0.0002f) - 6.5f;
    float current_curvature = ford_yaw_rate / safety_max_float(vehicle_speed_ms(safety.vehicle_speed.values[0]), 0.1f);
    // convert current curvature into units on CAN for comparison with desired curvature
    update_sample(&safety.curvature_state.meas, ROUND(current_curvature * FORD_STEERING_LIMITS.curvature_to_can));
  }
  ford_bpc_rx_hook(msg);  // BluePilot's own lateral: its pinion angle_meas source

  // Update gas pedal
  if (msg_matches(msg, FORD_EngVehicleSpThrottle, FORD_MAIN_BUS)) {
    // Pedal position: (0.1 * val) in percent
    // Signal: ApedPos_Pc_ActlArb
    safety.gas_pressed = (GET_BYTES_BE(msg, 0, 2) & 0x3FFU) > 0U;
  }

  // Update brake pedal and cruise state
  if (msg_matches(msg, FORD_EngBrakeData, FORD_MAIN_BUS)) {
    // Signal: BpedDrvAppl_D_Actl
    safety.brake_pressed = ((msg->data[0] >> 4) & 0x3U) == 2U;

    // Signal: CcStat_D_Actl
    uint8_t cruise_state = msg->data[1] & 0x07U;
    bool cruise_engaged = (cruise_state == 4U) || (cruise_state == 5U);
    pcm_cruise_check(cruise_engaged);
    safety.acc_main_on = (cruise_state == 3U) || cruise_engaged;
  }

  if (msg_matches(msg, FORD_Steering_Data_FD1, FORD_MAIN_BUS)) {
    safety.mads_button_press = GET_BIT(msg, 40U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;

    // BluePilot: the trailer-light relay. Signal: TurnLghtSwtch_D_Stat
    safety.ford_turn_stalk = (msg->data[0] >> 4) & 0x3U;
    safety.ford_turn_stalk_ts = safety_ts;
  }

  // BluePilot: the trailer-light relay's sources, RX checked only with its bit (ford_init)
  if (msg_matches(msg, FORD_TrailerInfo_FD1, FORD_MAIN_BUS)) {
    for (uint32_t i = 0U; i < 8U; i++) {
      safety.ford_trlr_info_prev[i] = safety.ford_trlr_info[i];
      safety.ford_trlr_info[i] = msg->data[i];
    }
    safety.ford_trlr_info_prev_seen = safety.ford_trlr_info_seen;
    safety.ford_trlr_info_seen = true;
    safety.ford_trlr_info_ts = safety_ts;
  }
  if (msg_matches(msg, FORD_APIM_Request_1_FD1, FORD_MAIN_BUS)) {
    for (uint32_t i = 0U; i < 8U; i++) {
      safety.ford_trlr_len_prev[i] = safety.ford_trlr_len[i];
      safety.ford_trlr_len[i] = msg->data[i];
    }
    safety.ford_trlr_len_prev_seen = safety.ford_trlr_len_seen;
    safety.ford_trlr_len_seen = true;
    safety.ford_trlr_len_ts = safety_ts;
  }
  if (msg_matches(msg, FORD_Gear_Shift_by_Wire_FD1, FORD_MAIN_BUS)) {
    // Signal: TrnRng_D_RqGsm
    safety.ford_gear = msg->data[6] & 0xFU;
    safety.ford_gear_seen = true;
    safety.ford_gear_ts = safety_ts;
  }
  // the session moves with the stalk, the gear and the standstill flag
  if (msg_matches(msg, FORD_Steering_Data_FD1, FORD_MAIN_BUS) || msg_matches(msg, FORD_Gear_Shift_by_Wire_FD1, FORD_MAIN_BUS) ||
      msg_matches(msg, FORD_DesiredTorqBrk, FORD_MAIN_BUS)) {
    ford_trlr_update_session();
  }

  // BluePilot: the steering module's lane-centering status, for the camera's Lane_Assist_Data1
  if (msg_matches(msg, FORD_Lane_Assist_Data3_FD1, FORD_MAIN_BUS)) {
    // Signal: LatCtlSte_D_Stat
    ford_lc_status_rx(msg->data[2] & 0x7U);
  }
  if (msg_matches(msg, FORD_TrailerAid_Data2, FORD_MAIN_BUS)) {
    // the control status, byte 2 bits 2-4 (LatCtlSte_D_Stat's values; the shared DBC's LatCtlSte_D_Stat_417)
    ford_lc_status_rx((msg->data[2] >> 2) & 0x7U);
  }
}

// BluePilot: the lateral frame's mode fields: only NoLateralControl (0) and
// request 1 (ContinuousPathFollowing on 0x3D3, PathFollowingLimitedMode on 0x3D6); 2 is ExtendedMode on 0x3D6 (the EPS's
// own higher limits) and an intervention on 0x3D3, 3-7 interventions or unused. Precision Comfortable (0) or Precise
// (1); HandsOffCnfm inactive. Checked before the steering check, so a frame refused here never becomes its last frame
// Keep it before both steering checks: a refused frame must never advance either check's tracked command
//
static bool ford_lat_ctl_mode_violation(uint32_t request, uint32_t precision, uint32_t hands_off) {
  return (request > 1U) || (precision > 1U) || (hands_off != 0U);
}

static bool ford_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits FORD_LONG_LIMITS = {
    // acceleration cmd limits (used for brakes)
    // Signal: AccBrkTot_A_Rq
    .max_accel = 5641,       //  1.9999 m/s^s
    .min_accel = 4231,       // -3.4991 m/s^2
    .inactive_accel = 5128,  // -0.0008 m/s^2

    // gas cmd limits
    // Signal: AccPrpl_A_Rq & AccPrpl_A_Pred
    .max_gas = 700,          //  2.0 m/s^2
    .min_gas = 450,          // -0.5 m/s^2
    .inactive_gas = 0,       // -5.0 m/s^2
  };

  // BluePilot: regen coasting lowers only the gas floor
  const LongitudinalLimits FORD_LONG_LIMITS_REGEN = {
    .max_accel = 5641,
    .min_accel = 4231,
    .inactive_accel = 5128,
    .max_gas = 700,
    .min_gas = 340,          // -1.6 m/s^2
    .inactive_gas = 0,
  };
  const LongitudinalLimits *ford_long_limits = ford_bp_regen_blend ? &FORD_LONG_LIMITS_REGEN : &FORD_LONG_LIMITS;
  // End BluePilot

  bool tx = true;

  // the 16-byte Fords (TRON: the 2024-26 F-150, the 2025-26 Explorer and Aviator): the 16-byte lane messages carry the DBC
  // payload in bytes 0-7, and what the host sends must have the rest zero (the camera's own frames need not). Checked
  // before the stateful steering checks and the camera hold
  const bool tail_violation = (GET_LEN(msg) == 16U) && (GET_BYTES_64_LE(msg, 8, 8) != 0U);
  if (tail_violation) {
    tx = false;
  }

  // Safety check for ACCDATA accel and brake requests
  if (msg->addr == FORD_ACCDATA) {
    // Signal: AccPrpl_A_Rq
    uint32_t gas = GET_BYTES_BE(msg, 6, 2) & 0x3FFU;
    // Signal: AccPrpl_A_Pred
    uint32_t gas_pred = GET_BYTES_BE(msg, 2, 2) & 0x3FFU;
    // Signal: AccBrkTot_A_Rq
    uint32_t accel = GET_BYTES_BE(msg, 0, 2) & 0x1FFFU;
    // Signal: CmbbDeny_B_Actl
    bool cmbb_deny = GET_BIT(msg, 37U);

    // Signal: AccBrkPrchg_B_Rq & AccBrkDecel_B_Rq
    bool brake_actuation = GET_BIT(msg, 54U) || GET_BIT(msg, 55U);

    const bool accel_violation = longitudinal_accel_checks((int)accel, *ford_long_limits);
    const bool gas_violation = longitudinal_gas_checks((int)gas, *ford_long_limits);
    const bool gas_pred_violation = longitudinal_gas_checks((int)gas_pred, *ford_long_limits);
    const bool brake_violation = !get_longitudinal_allowed() && brake_actuation;

    // Safety check for stock AEB: do not prevent stock AEB actuation
    bool violation = accel_violation || gas_violation || gas_pred_violation || cmbb_deny || brake_violation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Steering_Data_FD1 button signals
  // Note: Many other signals in this message are not relevant to safety (e.g. blinkers, wiper switches, high beam)
  // which we passthru in OP.
  if (msg->addr == FORD_Steering_Data_FD1) {
    // Violation if resume button is pressed while controls not allowed, or
    // if cancel button is pressed when cruise isn't engaged.
    const bool cancel_violation = GET_BIT(msg, 8U) && !safety.cruise_engaged_prev;   // Signal: CcAslButtnCnclPress (cancel)
    const bool resume_violation = GET_BIT(msg, 25U) && !safety.controls_allowed;     // Signal: CcAsllButtnResPress (resume)
    // BluePilot (bp-full): ICBM presses Set+/Set-; on ACC that's on but not engaged they engage it, like resume
    const bool set_violation = (GET_BIT(msg, 27U) || GET_BIT(msg, 28U)) && !safety.controls_allowed;  // Signals: CcAslButtnSetIncPress, CcAslButtnSetDecPress
    bool violation = cancel_violation || resume_violation || set_violation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Lane_Assist_Data1 action
  // BluePilot: a frame refused for its tail never goes out: its angle-mode bits and its hold on the camera's are not taken
  if ((msg->addr == FORD_Lane_Assist_Data1) && !tail_violation) {
    // Do not allow steering using Lane_Assist_Data1 (Lane-Departure Aid).
    // This message must be sent for Lane Centering to work, and can include
    // values such as the steering angle or lane curvature for debugging,
    // but the action (LkaActvStats_D2_Req) must be set to zero.
    uint8_t action = msg->data[0] >> 5;
    if (action != 0U) {
      tx = false;
    }
    ford_bpc_lka_tx(msg);  // BluePilot's own lateral: angle-mode state from the frame's unused bits
    // BluePilot: while openpilot sends its own, the camera's is not forwarded (ford_fwd_hook)
    if (tx) {
      ford_lka_hold(false);
    }
  }

  // Safety check for LateralMotionControl action
  if (msg->addr == FORD_LateralMotionControl) {
    // Signal: LatCtl_D_Rq
    bool steer_control_enabled = ((msg->data[4] >> 2) & 0x7U) != 0U;
    uint32_t raw_curvature = GET_BYTES_BE(msg, 0, 2) >> 5;
    unsigned int raw_curvature_rate = GET_BYTES_BE(msg, 1, 2) & 0x1FFFU;
    uint32_t raw_path_angle = GET_BYTES_BE(msg, 3, 2) >> 5;
    uint32_t raw_path_offset = GET_BYTES_BE(msg, 5, 2) >> 6;

    // BluePilot: Signals LatCtl_D_Rq, LatCtlPrecision_D_Rq, HandsOffCnfm_B_Rq
    bool violation = ford_lat_ctl_mode_violation((msg->data[4] >> 2) & 0x7U, msg->data[4] & 0x3U, (msg->data[6] >> 3) & 0x1U);
    if (violation) {
      // refused before either steering check: neither takes it as the last frame sent
    } else if (BP_HOST_STATE.firmware) {  // BluePilot: firmware control's steering check
      violation = ford_bp_lmc_tx(false, raw_curvature, raw_curvature_rate, raw_path_offset, raw_path_angle, steer_control_enabled);
    } else if (BP_HOST_STATE.lateral) {  // BluePilot: its own lateral's steering check (classic/)
      violation = ford_bpc_lmc_tx(false, raw_curvature, raw_curvature_rate, raw_path_offset, raw_path_angle, steer_control_enabled);
    } else {
      // These signals are not yet tested with the current safety limits
      violation = (raw_curvature_rate != FORD_INACTIVE_CURVATURE_RATE) || (raw_path_angle != FORD_INACTIVE_PATH_ANGLE) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);

      // Check angle error and steer_control_enabled
      int desired_curvature = from_offset(raw_curvature, FORD_INACTIVE_CURVATURE);  // /FORD_STEERING_LIMITS.curvature_to_can to get real curvature
      const bool curvature_violation = steer_curvature_cmd_checks(desired_curvature, 0, steer_control_enabled, FORD_STEERING_LIMITS);
      violation = violation || curvature_violation;
    }

    if (violation) {
      tx = false;
    }
    if (tx && steer_control_enabled) {
      ford_lka_hold(true);  // BluePilot: the camera's Lane_Assist_Data1 is shut out from here (ford_fwd_hook)
    }
  }

  // Safety check for LateralMotionControl2 action
  // BluePilot: a frame refused for its tail never goes out, so the steering checks don't take it as the last frame sent
  if ((msg->addr == FORD_LateralMotionControl2) && !tail_violation) {
    // Signal: LatCtl_D2_Rq
    bool steer_control_enabled = ((msg->data[0] >> 4) & 0x7U) != 0U;
    uint32_t raw_curvature = GET_BYTES_BE(msg, 2, 2) >> 5;
    uint32_t raw_curvature_rate = GET_BYTES_BE(msg, 6, 2) >> 5;
    uint32_t raw_path_angle = (GET_BYTES_BE(msg, 3, 2) >> 2) & 0x7FFU;
    unsigned int raw_path_offset = GET_BYTES_BE(msg, 4, 2) & 0x3FFU;

    // BluePilot: Signals LatCtl_D2_Rq, LatCtlPrecision_D_Rq, HandsOffCnfm_B_Rq
    bool violation = ford_lat_ctl_mode_violation((msg->data[0] >> 4) & 0x7U, (msg->data[0] >> 2) & 0x3U, msg->data[0] >> 7);
    if (violation) {
      // refused before either steering check: neither takes it as the last frame sent
    } else if (BP_HOST_STATE.firmware) {  // BluePilot: firmware control's steering check
      violation = ford_bp_lmc_tx(true, raw_curvature, raw_curvature_rate, raw_path_offset, raw_path_angle, steer_control_enabled);
    } else if (BP_HOST_STATE.lateral) {  // BluePilot: its own lateral's steering check (classic/)
      violation = ford_bpc_lmc_tx(true, raw_curvature, raw_curvature_rate, raw_path_offset, raw_path_angle, steer_control_enabled);
    } else {
      // These signals are not yet tested with the current safety limits
      violation = (raw_curvature_rate != FORD_CANFD_INACTIVE_CURVATURE_RATE) || (raw_path_angle != FORD_INACTIVE_PATH_ANGLE) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);

      // Check angle error and steer_control_enabled
      int desired_curvature = from_offset(raw_curvature, FORD_INACTIVE_CURVATURE);  // /FORD_STEERING_LIMITS.curvature_to_can to get real curvature
      const bool curvature_violation = steer_curvature_cmd_checks(desired_curvature, 0, steer_control_enabled, FORD_STEERING_LIMITS);
      violation = violation || curvature_violation;
    }

    if (violation) {
      tx = false;
    }
    if (tx && steer_control_enabled) {
      ford_lka_hold(true);  // BluePilot: the camera's Lane_Assist_Data1 is shut out from here (ford_fwd_hook)
    }
  }

  // BluePilot: the trailer-light relay, toward the camera side only (TX lists: bus 2)
  if ((msg->addr == FORD_TrailerInfo_FD1) && !ford_trlr_tx_443(msg)) {
    tx = false;
  }
  if ((msg->addr == FORD_APIM_Request_1_FD1) && !ford_trlr_tx_227(msg)) {
    tx = false;
  }

  return tx;
}

static safety_config ford_init(uint16_t param) {
  // warning: quality flags are not yet checked in openpilot's CAN parser,
  // this may be the cause of blocked messages
  #define FORD_COMMON_RX_CHECKS \
    {.msg = {{FORD_BrakeSysFeatures, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}}, \
    /* FORD_EngVehicleSpThrottle2 has a counter that either randomly skips or by 2, likely ECU bug */ \
    /* Some hybrid models also experience a bug where this checksum mismatches for one or two frames under heavy acceleration with ACC */ \
    /* It has been confirmed that the Bronco Sport's camera only disallows ACC for bad quality flags, not counters or checksums, so we match that */ \
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}}, \
    /* These messages have no counter or checksum */ \
    {.msg = {{FORD_EngBrakeData, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_DesiredTorqBrk, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Steering_Data_FD1, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

  static const RxCheck ford_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
  };

  // BluePilot: with the steering module's lane-centering status (ford_fwd_hook)
  static const RxCheck ford_canfd_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };
  // 1 Hz and on every change
  #define FORD_STATUS_417_RX_CHECK \
    {.msg = {{FORD_TrailerAid_Data2, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
  static const RxCheck ford_status_417_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    FORD_STATUS_417_RX_CHECK
  };

  // BluePilot's own lateral: enforced only while its pinion angle_meas source is on (ford_bp_init), beside each of the
  // above. Never on a 16-byte Ford (no pinion geometry for them, classic/values.py)
  // StePinAn_No_Cs matches no Ford checksum pattern on real frames: integrity via counter (0-15) + quality flag + 100 Hz
  #define FORD_PINION_RX_CHECK \
    {.msg = {{FORD_SteeringPinion_Data, 0, 8, 100U, .max_counter = 15U, .ignore_checksum = true}, { 0 }, { 0 }}},
  static const RxCheck ford_pinion_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    FORD_PINION_RX_CHECK
  };
  static const RxCheck ford_canfd_pinion_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    FORD_PINION_RX_CHECK
  };
  static const RxCheck ford_status_417_pinion_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    FORD_STATUS_417_RX_CHECK
    FORD_PINION_RX_CHECK
  };

  // BluePilot: firmware control only (ford_bp_init), beside each of the above: the compensated yaw rate it measures on.
  // No counter or checksum; the quality flag is VehYawComp_W_Actl's no-value pattern. Every logged Ford sends it on bus
  // 0 at 50 Hz (193 vehicles, 11 platforms), and the Edge MK2 on a logged drive (PSCM K2GC-14D003-AJ, ABS
  // KG9C-2D053-DF); the Mondeo MK5 has no log. A Ford without it cannot engage with firmware control; it does not steer
  // wrongly
  #define FORD_FIRMWARE_RX_CHECK \
    {.msg = {{FORD_BrakeSnData_3, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
  static const RxCheck ford_firmware_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    FORD_FIRMWARE_RX_CHECK
  };
  static const RxCheck ford_canfd_firmware_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    FORD_FIRMWARE_RX_CHECK
  };
  static const RxCheck ford_status_417_firmware_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    FORD_STATUS_417_RX_CHECK
    FORD_FIRMWARE_RX_CHECK
  };

  // BluePilot: the trailer-light relay's sources, beside each CAN FD list above, only with its bit. Both relayed frames
  // come at 1 Hz and on change, like 0x417; the gear at 10 Hz
  #define FORD_TRAILER_LIGHT_RX_CHECKS \
    {.msg = {{FORD_TrailerInfo_FD1, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_APIM_Request_1_FD1, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Gear_Shift_by_Wire_FD1, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

  static const RxCheck ford_canfd_trailer_light_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    FORD_TRAILER_LIGHT_RX_CHECKS
  };
  static const RxCheck ford_canfd_pinion_trailer_light_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    FORD_PINION_RX_CHECK
    FORD_TRAILER_LIGHT_RX_CHECKS
  };
  static const RxCheck ford_canfd_firmware_trailer_light_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    FORD_FIRMWARE_RX_CHECK
    FORD_TRAILER_LIGHT_RX_CHECKS
  };

  #define FORD_COMMON_TX_MSGS \
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false}, \
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false}, \
    {FORD_ACCDATA_3, 0, 8, .check_relay = true},          \
    {FORD_Lane_Assist_Data1, 0, 8, .check_relay = true, .disable_static_blocking = true},  \
    {FORD_IPMA_Data, 0, 8, .check_relay = true},          \

  // BluePilot: the trailer-light relay's copies toward the camera side. Refused by ford_tx_hook without its bit; never
  // statically blocked, so the car's own frames reach the camera side but while ford_fwd_hook holds them
  #define FORD_TRAILER_LIGHT_TX_MSGS \
    {FORD_APIM_Request_1_FD1, 2, 8, .check_relay = false}, \
    {FORD_TrailerInfo_FD1, 2, 8, .check_relay = false},    \

#ifdef ALLOW_DEBUG
  static const CanMsg FORD_CANFD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    FORD_TRAILER_LIGHT_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  // BluePilot: the same with the cluster lane-change display (BluePilot's lane-change display bit)
  static const CanMsg FORD_CANFD_LONG_LANE_CHANGE_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    FORD_TRAILER_LIGHT_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
    {FORD_LaneChange_Disp, 0, 8, .check_relay = true},
  };

  // the 16-byte Fords (TRON): these are 16 bytes with the DBC payload in bytes 0-7, only Yaw_Data_FD1 and Steering_Data_FD1
  // are still 8 bytes (each length in the steering modules' CAN-interface records, RL14-14D003-AC, V1MC-14D003-AA and
  // R1MC-14D003-AH, and the 2025 Explorer's ABS R1MC-2D053-AS; on both logged 2024+ F-150s). The module's lane-centering
  // status as ford_canfd_rx_checks has it, at 16; with firmware control BrakeSnData_3 as FORD_FIRMWARE_RX_CHECK has it,
  // at 16
  #define FORD_TRON_RX_CHECKS \
    {.msg = {{FORD_BrakeSysFeatures, 0, 16, 50U, .max_counter = 15U}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngBrakeData, 0, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 16, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_DesiredTorqBrk, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Steering_Data_FD1, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Lane_Assist_Data3_FD1, 0, 16, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

  static const RxCheck ford_tron_rx_checks[] = {
    FORD_TRON_RX_CHECKS
  };
  static const RxCheck ford_tron_firmware_rx_checks[] = {
    FORD_TRON_RX_CHECKS
    {.msg = {{FORD_BrakeSnData_3, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
  };

  // the lane messages are 16 bytes too, ACCDATA_3 and IPMA_Data stay the camera's; the camera's Lane_Assist_Data1 is
  // forwarded by ford_fwd_hook alone, as on every Ford
  static const CanMsg FORD_TRON_TX_MSGS[] = {
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false},
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false},
    {FORD_Lane_Assist_Data1, 0, 16, .check_relay = true, .disable_static_blocking = true},
    {FORD_LateralMotionControl2, 0, 16, .check_relay = true},
  };
#endif

  static const CanMsg FORD_CANFD_STOCK_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    FORD_TRAILER_LIGHT_TX_MSGS
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  // BluePilot: the same with the cluster lane-change display (BluePilot's lane-change display bit): the camera's 0x4D6 is
  // blocked and openpilot sends it. Without the bit the camera's own 0x4D6 reaches the cluster.
  static const CanMsg FORD_CANFD_STOCK_LANE_CHANGE_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    FORD_TRAILER_LIGHT_TX_MSGS
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
    {FORD_LaneChange_Disp, 0, 8, .check_relay = true},
  };

  static const CanMsg FORD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl, 0, 8, .check_relay = true},
  };

  // BluePilot (bp-full): a CAN Ford running the car's own ACC (alpha longitudinal off): no ACCDATA,
  // so the camera's ACCDATA is forwarded to the car
  static const CanMsg FORD_STOCK_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_LateralMotionControl, 0, 8, .check_relay = true},
  };

  const uint16_t FORD_PARAM_CANFD = 2;
  const bool ford_canfd = GET_FLAG(param, FORD_PARAM_CANFD);
  // the 16-byte Fords (TRON)
  const uint16_t FORD_PARAM_TRON = 4;
  // BluePilot: the module sends its lane-centering status on 0x417 (set by car init from the module's program)
  const uint16_t FORD_PARAM_BP_STATUS_417 = 0x100U;
  const bool ford_status_417 = !ford_canfd && GET_FLAG(param, FORD_PARAM_BP_STATUS_417);
  safety_setup.ford_lka_fwd_available = ford_canfd || ford_status_417;
  safety.ford_lc_held = false;
  safety.ford_lka_hold_frames = 0U;
  // BluePilot: the trailer-light relay (set by car init from its setting), never on the 16-byte Fords
  const uint16_t FORD_PARAM_BP_TRAILER_LIGHT = 0x2000U;
  safety_setup.ford_trailer_light = ford_canfd && !GET_FLAG(param, FORD_PARAM_TRON) && GET_FLAG(param, FORD_PARAM_BP_TRAILER_LIGHT);

  safety_config ret;
  if (ford_canfd) {
    const uint16_t FORD_PARAM_BP_LANE_CHANGE_UI = 0x4000U;  // BluePilot
    const bool bp_lane_change_ui = GET_FLAG(param, FORD_PARAM_BP_LANE_CHANGE_UI);
    ret = bp_lane_change_ui ? BUILD_SAFETY_CFG(ford_canfd_rx_checks, FORD_CANFD_STOCK_LANE_CHANGE_TX_MSGS)
                            : BUILD_SAFETY_CFG(ford_canfd_rx_checks, FORD_CANFD_STOCK_TX_MSGS);
#ifdef ALLOW_DEBUG
    const uint16_t FORD_PARAM_LONGITUDINAL = 1;
    if (GET_FLAG(param, FORD_PARAM_LONGITUDINAL)) {
      ret = bp_lane_change_ui ? BUILD_SAFETY_CFG(ford_canfd_rx_checks, FORD_CANFD_LONG_LANE_CHANGE_TX_MSGS)
                              : BUILD_SAFETY_CFG(ford_canfd_rx_checks, FORD_CANFD_LONG_TX_MSGS);
    }
    if (GET_FLAG(param, FORD_PARAM_TRON)) {
      ret = BUILD_SAFETY_CFG(ford_tron_rx_checks, FORD_TRON_TX_MSGS);
    }
#endif
  } else {
    // BluePilot (bp-full): BluePilot's own bit, set only when the alpha longitudinal toggle is off;
    // without it a CAN Ford is upstream's (always the longitudinal TX set)
    const uint16_t FORD_PARAM_BP_STOCK_LONG = 0x8000U;
    const bool stock_long = GET_FLAG(param, FORD_PARAM_BP_STOCK_LONG);
    if (ford_status_417 && stock_long) {
      ret = BUILD_SAFETY_CFG(ford_status_417_rx_checks, FORD_STOCK_TX_MSGS);
    } else if (ford_status_417) {
      ret = BUILD_SAFETY_CFG(ford_status_417_rx_checks, FORD_LONG_TX_MSGS);
    } else if (stock_long) {
      ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_STOCK_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_LONG_TX_MSGS);
    }
  }

  // BluePilot: regen coasting
  const uint16_t FORD_PARAM_BP_REGEN_BLEND = 0x4000U;
  ford_bp_regen_blend = GET_FLAG(safety_setup.current_safety_param_sp, FORD_PARAM_BP_REGEN_BLEND);
  // End BluePilot

  // BluePilot: its startup bits (which check runs; BluePilot's own lateral's pinion source): the pinion RX check applies
  // only when it is consumed. The 16-byte Fords have no pinion geometry (classic/values.py), and their RX checks no 8-byte
  // pinion message: the pinion bits (0-4) are dropped there, so their curvature is always measured on the yaw rate
  const uint16_t FORD_PARAM_SP_BPC_NO_PINION = 0xFFE0U;  // every bit but the pinion bits, 0-4
  const uint16_t param_sp = GET_FLAG(param, FORD_PARAM_TRON) ? (safety_setup.current_safety_param_sp & FORD_PARAM_SP_BPC_NO_PINION)
                                                             : safety_setup.current_safety_param_sp;
  const bool bp_pinion = ford_bp_init(param_sp);
  if (bp_pinion) {
    if (ford_canfd) {
      SET_RX_CHECKS(ford_canfd_pinion_rx_checks, ret);
    } else if (ford_status_417) {
      SET_RX_CHECKS(ford_status_417_pinion_rx_checks, ret);
    } else {
      SET_RX_CHECKS(ford_pinion_rx_checks, ret);
    }
  } else if (BP_HOST_STATE.firmware) {  // BluePilot: firmware control (never with the pinion source)
    if (ford_canfd) {
      SET_RX_CHECKS(ford_canfd_firmware_rx_checks, ret);
#ifdef ALLOW_DEBUG
      if (GET_FLAG(param, FORD_PARAM_TRON)) {
        SET_RX_CHECKS(ford_tron_firmware_rx_checks, ret);
      }
#endif
    } else if (ford_status_417) {
      SET_RX_CHECKS(ford_status_417_firmware_rx_checks, ret);
    } else {
      SET_RX_CHECKS(ford_firmware_rx_checks, ret);
    }
  } else {
    // stock, or BluePilot's own lateral without its pinion source: the lists above as built
  }

  // BluePilot: the trailer-light relay's sources (CAN FD only, never the 16-byte Fords)
  if (safety_setup.ford_trailer_light) {
    if (bp_pinion) {
      SET_RX_CHECKS(ford_canfd_pinion_trailer_light_rx_checks, ret);
    } else if (BP_HOST_STATE.firmware) {
      SET_RX_CHECKS(ford_canfd_firmware_trailer_light_rx_checks, ret);
    } else {
      SET_RX_CHECKS(ford_canfd_trailer_light_rx_checks, ret);
    }
  }
  return ret;
}

static const safety_hooks ford_hooks = {
  .init = ford_init,
  .rx = ford_rx_hook,
  .tx = ford_tx_hook,
  .fwd = ford_fwd_hook,
  .get_counter = ford_get_counter,
  .get_checksum = ford_get_checksum,
  .compute_checksum = ford_compute_checksum,
  .get_quality_flag_valid = ford_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_FORD_H
