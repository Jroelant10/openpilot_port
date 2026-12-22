#ifndef SAFETY_MODES_SUBARU_H
#define SAFETY_MODES_SUBARU_H

#include "opendbc/safety/declarations.h"

#define SUBARU_STEERING_LIMITS_GENERATOR(steer_max, rate_up, rate_down)               \
  {                                                                                   \
    .max_torque = (steer_max),                                                        \
    .max_rt_delta = 940,                                                              \
    .max_rate_up = (rate_up),                                                         \
    .max_rate_down = (rate_down),                                                     \
    .driver_torque_multiplier = 50,                                                   \
    .driver_torque_allowance = 60,                                                    \
    .type = TorqueDriverLimited,                                                      \
    /* the EPS will temporary fault if the steering rate is too high, so we cut the   \
       the steering torque every 7 frames for 1 frame if the steering rate is high */ \
    .min_valid_request_frames = 7,                                                    \
    .max_invalid_request_frames = 1,                                                  \
    .min_valid_request_rt_interval = 144000,  /* 10% tolerance */                     \
    .has_steer_req_tolerance = true,                                                  \
  }

#define MSG_SUBARU_Brake_Status          0x13cU
#define MSG_SUBARU_CruiseControl         0x240U
#define MSG_SUBARU_Throttle              0x40U
#define MSG_SUBARU_Steering_Torque       0x119U
#define MSG_SUBARU_Steering_2            0x11aU
#define MSG_SUBARU_Wheel_Speeds          0x13aU

#define MSG_SUBARU_ES_LKAS               0x122U
#define MSG_SUBARU_ES_LKAS_ANGLE         0x124U
#define MSG_SUBARU_ES_Brake              0x220U
#define MSG_SUBARU_ES_Distance           0x221U
#define MSG_SUBARU_ES_Status             0x222U
#define MSG_SUBARU_ES_DashStatus         0x321U
#define MSG_SUBARU_ES_LKAS_State         0x322U
#define MSG_SUBARU_ES_Infotainment       0x323U

#define MSG_SUBARU_ES_UDS_Request        0x787U

#define MSG_SUBARU_ES_HighBeamAssist     0x22AU
#define MSG_SUBARU_ES_STATIC_1           0x325U
#define MSG_SUBARU_ES_STATIC_2           0x121U

#define SUBARU_MAIN_BUS 0U
#define SUBARU_ALT_BUS  1U
#define SUBARU_CAM_BUS  2U

#define SUBARU_BASE_TX_MSGS(alt_bus, lkas_msg) \
  {(lkas_msg),                   SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_DashStatus,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_LKAS_State,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_Infotainment,   SUBARU_MAIN_BUS, 8, .check_relay = true},  \

#define SUBARU_COMMON_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance, (alt_bus), 8, .check_relay = false}, \

// openpilot's copies of car messages for the camera; each entry's relay check is what stops the
// car's own frame reaching the camera, so the copy is the only one it sees
#define SUBARU_CAMERA_ECHO_TX_MSGS \
  {MSG_SUBARU_Brake_Status,      SUBARU_CAM_BUS,  8, .check_relay = true}, \
  {MSG_SUBARU_Throttle,          SUBARU_CAM_BUS,  8, .check_relay = true}, \

#define SUBARU_COMMON_LONG_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance,       (alt_bus),       8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_ES_Brake,          (alt_bus),       8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_ES_Status,         (alt_bus),       8, .check_relay = true, .disable_static_blocking = true}, \

#define SUBARU_GEN2_LONG_ADDITIONAL_TX_MSGS() \
  {MSG_SUBARU_ES_UDS_Request,    SUBARU_CAM_BUS,  8, .check_relay = false}, \
  {MSG_SUBARU_ES_HighBeamAssist, SUBARU_MAIN_BUS, 8, .check_relay = false}, \
  {MSG_SUBARU_ES_STATIC_1,       SUBARU_MAIN_BUS, 8, .check_relay = false}, \
  {MSG_SUBARU_ES_STATIC_2,       SUBARU_MAIN_BUS, 8, .check_relay = false}, \

#define SUBARU_COMMON_RX_CHECKS(alt_bus, cruise_msg, cruise_bus)                                                                                           \
  {.msg = {{MSG_SUBARU_Throttle,        SUBARU_MAIN_BUS, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Wheel_Speeds,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Brake_Status,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{(cruise_msg),               (cruise_bus),    8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_ES_LKAS_State,   SUBARU_CAM_BUS,  8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define SUBARU_LONG_RX_CHECKS(alt_bus) \
  SUBARU_COMMON_RX_CHECKS(alt_bus, MSG_SUBARU_CruiseControl, alt_bus) \
  {.msg = {{MSG_SUBARU_ES_Brake,        SUBARU_CAM_BUS,  8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// angle LKAS cars report cruise in the camera's ES_Status: on the alt bus on gen2, on the camera's side of the relay otherwise
#define SUBARU_LKAS_ANGLE_RX_CHECKS(alt_bus, cruise_bus) \
  SUBARU_COMMON_RX_CHECKS(alt_bus, MSG_SUBARU_ES_Status, cruise_bus) \
  {.msg = {{MSG_SUBARU_Steering_2,      SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define SUBARU_LKAS_ANGLE_LONG_RX_CHECKS(alt_bus, cruise_bus) \
  SUBARU_LKAS_ANGLE_RX_CHECKS(alt_bus, cruise_bus) \
  {.msg = {{MSG_SUBARU_ES_Brake,        SUBARU_CAM_BUS,  8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// Camera echo: the camera faults about half a second after the
// car's brake echo or cruise throttle stops matching its own ACC command, and takes PCB and LDW with
// it. Under openpilot longitudinal its Brake_Status and Throttle are openpilot's copies carrying the
// response its command expects; the driver's pedals in them stay true to the car, except the stock
// stop-and-go gas tap that releases its standstill hold.
// The copies are built from the last frame openpilot parsed, so their pedal fields lag the car's by
// a frame or two. A strict match refuses every copy for the whole of a quick pedal movement, and a
// refused copy is one the camera never receives, which faults it. Accept any value the panda itself
// saw in the last SUBARU_PEDAL_HISTORY_LEN frames (100 ms).
static bool subaru_seen_throttle_pedal(uint8_t pedal) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PEDAL_HISTORY_LEN; i++) {
    if (safety.subaru_throttle_pedal[i] == pedal) {
      seen = true;
    }
  }
  return seen;
}

static bool subaru_seen_brake_pedal(bool pressed) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PEDAL_HISTORY_LEN; i++) {
    if (safety.subaru_brake_pedal[i] == pressed) {
      seen = true;
    }
  }
  return seen;
}

// Stock AEB while openpilot has longitudinal (safety.subaru_stock_aeb): the camera's ES_Distance,
// ES_Brake and ES_Status are forwarded and openpilot's refused for as long as the event lasts, as
// honda does. The camera takes the brake when it asks for at least what openpilot is, and keeps it
// until its event has ended and it asks no more, so the stronger request reaches the brake module at
// both edges and the writer never chatters between. All three go together because the camera writes
// them as one burst on one counter, and the car flags a brake and status on the camera's counter
// beside a distance frame on openpilot's within half a second, after which the camera faults. An
// event is its AEB_Status, its collision warning, or its brake while the car's cruise is off: in all
// six warning events in 78 h of logs the camera put 50 to 100 counts on the wire, and the brake
// module acted on them, with AEB_Status still 0, and its pre-charge can follow the warning by half a
// second with neither set. Under openpilot longitudinal the camera's own ACC engages with the car's
// cruise, so a brake of its own with cruise off is pre-collision, and its ordinary ACC braking is
// not handed over.

static uint32_t subaru_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[0];
}

static uint8_t subaru_get_counter(const CANPacket_t *msg) {
  return (uint8_t)(msg->data[1] & 0xFU);
}

static uint32_t subaru_compute_checksum(const CANPacket_t *msg) {
  uint32_t len = GET_LEN(msg);
  uint8_t checksum = (uint8_t)(msg->addr) + (uint8_t)((unsigned int)(msg->addr) >> 8U);
  for (uint32_t i = 1U; i < len; i++) {
    checksum += (uint8_t)msg->data[i];
  }
  return checksum;
}

static void subaru_rx_hook(const CANPacket_t *msg) {
  const unsigned int alt_main_bus = safety_setup.subaru_gen2 ? SUBARU_ALT_BUS : SUBARU_MAIN_BUS;
  const unsigned int angle_cruise_bus = safety_setup.subaru_gen2 ? SUBARU_ALT_BUS : SUBARU_CAM_BUS;

  if (msg_matches(msg, MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS)) {
    int torque_driver_new = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x7FFU, 11);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  if (msg_matches(msg, MSG_SUBARU_ES_LKAS_State, SUBARU_CAM_BUS)) {
    // LKAS_Alert is bits 32-36: 1 and 2 are the forward collision beeps, 5 pre-collision activated;
    // LKAS_Alert_Msg is bits 12-14, 6 being pre-collision braking
    uint8_t lkas_alert = msg->data[4] & 0x1FU;
    uint8_t lkas_alert_msg = (msg->data[1] >> 4) & 0x7U;
    safety.subaru_collision_warning = (lkas_alert == 1U) || (lkas_alert == 2U) || (lkas_alert == 5U) || (lkas_alert_msg == 6U);
  }

  // Steering angle measurement for LKAS_ANGLE cars
  if (safety_setup.subaru_lkas_angle && msg_matches(msg, MSG_SUBARU_Steering_2, SUBARU_MAIN_BUS)) {
    int angle_meas_new = GET_BYTES_LE(msg, 3, 3) & 0x1FFFFU;
    angle_meas_new = -1 * to_signed(angle_meas_new, 17);
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (safety_setup.subaru_lkas_angle && msg_matches(msg, MSG_SUBARU_ES_Status, angle_cruise_bus)) {
    bool cruise_engaged = GET_BIT(msg, 29U);
    pcm_cruise_check(cruise_engaged);
  }
  if (!safety_setup.subaru_lkas_angle && msg_matches(msg, MSG_SUBARU_CruiseControl, alt_main_bus)) {
    bool cruise_engaged = GET_BIT(msg, 41U);
    pcm_cruise_check(cruise_engaged);
  }

  // update vehicle moving with any non-zero wheel speed
  if (msg_matches(msg, MSG_SUBARU_Wheel_Speeds, alt_main_bus)) {
    uint32_t fr = (GET_BYTES_LE(msg, 1, 3) >> 4) & 0x1FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 3, 3) >> 1) & 0x1FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 4, 3) >> 6) & 0x1FFFU;
    uint32_t fl = (GET_BYTES_LE(msg, 6, 2) >> 3) & 0x1FFFU;

    safety.vehicle_moving = (fr | rr | rl | fl) != 0U;

    uint32_t speed = fr + rr + rl + fl;
    UPDATE_VEHICLE_SPEED((float)speed / 4.0f * 0.057f * KPH_TO_MS);
  }

  if (msg_matches(msg, MSG_SUBARU_Brake_Status, alt_main_bus)) {
    safety.brake_pressed = GET_BIT(msg, 62U);
    safety.subaru_brake_pedal[safety.subaru_brake_pedal_idx] = safety.brake_pressed;
    safety.subaru_brake_pedal_idx = (safety.subaru_brake_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
  }

  // AEB_Status is bits 32-35: 8 is actuation, 4 and 12 its related states, 0 none; bit 38 is Cruise_Brake_Active.
  // Under ALT_EXP_DISABLE_STOCK_AEB the latch never opens and the camera's burst stays blocked whole.
  if (msg_matches(msg, MSG_SUBARU_ES_Brake, SUBARU_CAM_BUS) && ((safety_setup.alternative_experience & ALT_EXP_DISABLE_STOCK_AEB) == 0)) {
    bool cam_precharge = GET_BIT(msg, 38U) && !safety.cruise_engaged_prev;
    bool aeb_event = ((msg->data[4] & 0xFU) != 0U) || safety.subaru_collision_warning || cam_precharge;
    int stock_brake = (int)GET_BYTES_LE(msg, 2, 2);
    if (safety.subaru_stock_aeb) {
      safety.subaru_stock_aeb = aeb_event || (stock_brake > safety.subaru_brake);
    } else {
      safety.subaru_stock_aeb = aeb_event && (stock_brake > 0) && (stock_brake >= safety.subaru_brake);
    }
  }

  if (msg_matches(msg, MSG_SUBARU_Throttle, SUBARU_MAIN_BUS)) {
    safety.subaru_throttle_pedal[safety.subaru_throttle_pedal_idx] = msg->data[4];
    safety.subaru_throttle_pedal_idx = (safety.subaru_throttle_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
    safety.gas_pressed = msg->data[4] != 0U;
  }
}

static LongitudinalLimits subaru_long_limits(void) {
  // Speed-dependent gas ceiling, which is the limit #3689 asks for before Subaru longitudinal can
  // be enabled: "the longitudinal limits need to be speed-dependent".
  //
  // A flat limit cannot bound acceleration, because the throttle needed merely to HOLD a speed
  // rises with it - 1818 counts at rest against ~2870 at 65 mph - so the headroom above hold, which
  // is the part that accelerates, shrinks as speed rises. The old flat 3400 therefore permitted
  // +3.96 m/s^2 from a standstill while allowing only +0.77 at 65 mph: far too loose where the car
  // is most able to lunge, and too tight where it needs authority on a grade.
  //
  // Each point is the count that yields 2.0 m/s^2 at that speed, from throttle-above-hold regressed
  // on achieved acceleration on a 2021 Crosstrek. The curve is piecewise-linear and every segment
  // sits at or below the measured envelope, so no speed in between exceeds 2.0 either.
  const struct lookup_t SUBARU_MAX_GAS_LOOKUP = {
    {0.0f, 15.0f, 29.0f},          // m/s
    {2618.0f, 3514.0f, 4250.0f},   // counts yielding +2.0 m/s^2
  };

  // Fudged upward by 1 m/s, and taken from the highest recent sample rather than the lowest, for
  // the same reason lateral.h fudges the other way: the limit must sit slightly LOOSER than the one
  // openpilot applied, or a legitimate command is rejected simply because the panda read a stale
  // speed between frames. A rejected throttle frame is itself a hazard - the panda drops it rather
  // than clipping it, so the car loses longitudinal for that cycle.
  const float fudged_speed = vehicle_speed_ms(safety.vehicle_speed.max) + 1.0f;

  // 4100 is the absolute ceiling, and above roughly 26 m/s it is what binds rather than the curve.
  // Stock EyeSight commands up to 4100 on this car and has been logged slightly above it, so this
  // is not openpilot asking for more authority than the OEM system uses; it is the point past
  // which we decline to follow it.
  const int SUBARU_GEN1_MAX_GAS = safety_min_int((int)safety_interpolate(SUBARU_MAX_GAS_LOOKUP, fudged_speed), 4100);

  // The Ascent needs more throttle for the same acceleration: its camera is above the curve above on 6% of
  // its cruise frames, 8% on the highway, and above this one on 1%. Under stock the counts between the
  // two never made 2.0 m/s^2 (34 cars; 1.5 at most above 8 m/s), and the car's own hold and gain tables
  // put this curve at 1.9 at most on a flat road. A standstill keeps the shared value.
  const struct lookup_t SUBARU_ASCENT_MAX_GAS_LOOKUP = {
    {0.0f, 9.0f, 36.0f},           // m/s
    {2618.0f, 3600.0f, 5000.0f},   // counts
  };

  // The 2017-19 Impreza and 2018-19 Crosstrek get more acceleration out of the same throttle at low speed: by
  // their own hold, step and gain tables the shared curve is worth up to 2.6 m/s^2, at 5.5 m/s. This one stays
  // at or below 2.0 with the fudge included, and never above the shared curve. Five points, so two lookups.
  const struct lookup_t SUBARU_IMPREZA_MAX_GAS_LOW_LOOKUP = {
    {0.0f, 6.5f, 9.0f},            // m/s
    {2600.0f, 2785.0f, 3130.0f},   // counts
  };
  const struct lookup_t SUBARU_IMPREZA_MAX_GAS_HIGH_LOOKUP = {
    {9.0f, 19.0f, 31.0f},          // m/s
    {3130.0f, 3650.0f, 4020.0f},   // counts
  };

  int SUBARU_MAX_GAS = SUBARU_GEN1_MAX_GAS;
  if (safety_setup.subaru_ascent) {
    SUBARU_MAX_GAS = (int)safety_interpolate(SUBARU_ASCENT_MAX_GAS_LOOKUP, fudged_speed);
  } else if (safety_setup.subaru_impreza) {
    const bool low_speed = fudged_speed < 9.0f;
    SUBARU_MAX_GAS = (int)safety_interpolate(low_speed ? SUBARU_IMPREZA_MAX_GAS_LOW_LOOKUP : SUBARU_IMPREZA_MAX_GAS_HIGH_LOOKUP, fudged_speed);
  } else {
    // the shared curve
  }

  const LongitudinalLimits limits = {
    .min_gas = 808,       // appears to be engine braking
    .max_gas = SUBARU_MAX_GAS,
    .inactive_gas = 1818,  // this is zero acceleration
    // approx -3.5 m/s^2; the Ascent makes -2.9 at 600 and its own camera reaches 729
    .max_brake = safety_setup.subaru_ascent ? 700 : 600,

    .min_transmission_rpm = 0,
    .max_transmission_rpm = 3600,
  };
  return limits;
}

static bool subaru_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits SUBARU_STEERING_LIMITS      = SUBARU_STEERING_LIMITS_GENERATOR(2047, 50, 70);
  const TorqueSteeringLimits SUBARU_GEN2_STEERING_LIMITS = SUBARU_STEERING_LIMITS_GENERATOR(1000, 40, 40);
  const LongitudinalLimits SUBARU_LONG_LIMITS = subaru_long_limits();

  bool tx = true;
  bool violation = false;

  // angle steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS_ANGLE) {
    const AngleSteeringLimits SUBARU_ANGLE_STEERING_LIMITS = {
      .max_angle = 190 * 100,
      .angle_deg_to_can = 100.,
      .frequency = 50U,
    };

    // NOTE: based off the Crosstrek 2024-2026
    // referenced also at get_safety_CP() in carcontroller.py
    const AngleSteeringParams SUBARU_STEERING_PARAMS = {
      .slip_factor = -0.0006281955319491566,  // calc_slip_factor(VM)
      .steer_ratio = 13.0,
      .wheelbase = 2.67,
    };

    int desired_angle = GET_BYTES_LE(msg, 5, 3) & 0x1FFFFU;
    desired_angle = -1 * to_signed(desired_angle, 17);
    bool lkas_request = GET_BIT(msg, 12U);

    violation |= steer_angle_cmd_checks_vm(desired_angle, lkas_request, SUBARU_ANGLE_STEERING_LIMITS, SUBARU_STEERING_PARAMS);
  }

  // torque steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS) {
    int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x1FFFU, 13);

    bool steer_req = GET_BIT(msg, 29U);

    const TorqueSteeringLimits limits = safety_setup.subaru_gen2 ? SUBARU_GEN2_STEERING_LIMITS : SUBARU_STEERING_LIMITS;
    violation = steer_torque_cmd_checks(desired_torque, steer_req, limits);
  }

  // check es_brake brake_pressure limits
  if (msg->addr == MSG_SUBARU_ES_Brake) {
    int es_brake_pressure = (int)GET_BYTES_LE(msg, 2, 2);
    safety.subaru_brake = es_brake_pressure;
    // only the camera claims AEB, and while it does its frame is on the bus instead
    const bool aeb_claim = (msg->data[4] & 0xFU) != 0U;
    violation = longitudinal_brake_checks(es_brake_pressure, SUBARU_LONG_LIMITS) || aeb_claim || safety.subaru_stock_aeb;
  }

  // check es_distance cruise_throttle limits
  if (msg->addr == MSG_SUBARU_ES_Distance) {
    uint32_t cruise_throttle = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    bool cruise_cancel = GET_BIT(msg, 56U);
    bool cruise_epb = GET_BIT(msg, 38U);

    if (safety_setup.subaru_longitudinal) {
      // the camera's ES_Distance rides with its ES_Brake while it brakes
      violation = longitudinal_gas_checks((int)cruise_throttle, SUBARU_LONG_LIMITS) || safety.subaru_stock_aeb ||
                  (cruise_epb && safety.vehicle_moving);
    } else {
      // If openpilot is not controlling long, only allow ES_Distance for cruise cancel requests,
      // (when Cruise_Cancel is true, and Cruise_Throttle is inactive)
      violation = (cruise_throttle != (uint32_t)SUBARU_LONG_LIMITS.inactive_gas) || !cruise_cancel ||
                  (cruise_epb && safety.vehicle_moving);
    }
  }

  // check es_status transmission_rpm limits
  if (msg->addr == MSG_SUBARU_ES_Status) {
    uint32_t transmission_rpm = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    violation = longitudinal_transmission_rpm_checks((int)transmission_rpm, SUBARU_LONG_LIMITS) || safety.subaru_stock_aeb;
  }

  // the copies may say what they like about ES braking and cruise throttle, never about the
  // driver's feet: the only invented pedal is the standstill gas tap that wakes the camera's hold
  if (msg->addr == MSG_SUBARU_Brake_Status) {
    violation = !subaru_seen_brake_pedal(GET_BIT(msg, 62U));
  }
  if (msg->addr == MSG_SUBARU_Throttle) {
    // the tap leaves a standstill, and the car creeps before the wheel speeds read zero-free, so the
    // exception runs to walking pace: a refused copy is one the camera never gets
    bool hold_release_tap = (msg->data[4] == 5U) && safety.controls_allowed &&
                            (vehicle_speed_ms(safety.vehicle_speed.max) < 2.0f);
    violation = !(subaru_seen_throttle_pedal(msg->data[4]) || hold_release_tap);
  }

  if (msg->addr == MSG_SUBARU_ES_UDS_Request) {
    // tester present ('\x02\x3E\x80\x00\x00\x00\x00\x00') is allowed for gen2 longitudinal to keep eyesight disabled
    bool is_tester_present = (GET_BYTES_LE(msg, 0, 4) == 0x00803E02U) && (GET_BYTES_LE(msg, 4, 4) == 0x0U);

    // reading ES button data by identifier (b'\x03\x22\x11\x30\x00\x00\x00\x00') is also allowed (DID 0x1130)
    bool is_button_rdbi = (GET_BYTES_LE(msg, 0, 4) == 0x30112203U) && (GET_BYTES_LE(msg, 4, 4) == 0x0U);

    violation = !(is_tester_present || is_button_rdbi);
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static bool subaru_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  // openpilot owns the ES longitudinal burst under gen1 longitudinal except while the camera's AEB
  // actuates; on gen2 the camera is disabled and its ES messages ride the alt bus
  const uint32_t es_addr = (uint32_t)addr;
  const bool es_long = (es_addr == MSG_SUBARU_ES_Distance) || (es_addr == MSG_SUBARU_ES_Brake) || (es_addr == MSG_SUBARU_ES_Status);
  if (((unsigned int)bus_num == SUBARU_CAM_BUS) && es_long) {
    block_msg = safety_setup.subaru_longitudinal && !safety_setup.subaru_gen2 && !safety.subaru_stock_aeb;
  }

  return block_msg;
}

static safety_config subaru_init(uint16_t param) {
  static const CanMsg SUBARU_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
  };

  static const CanMsg SUBARU_LONG_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_LONG_TX_MSGS(SUBARU_MAIN_BUS)
    SUBARU_CAMERA_ECHO_TX_MSGS
  };

  static const CanMsg SUBARU_GEN2_LONG_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_LONG_TX_MSGS(SUBARU_ALT_BUS)
    SUBARU_GEN2_LONG_ADDITIONAL_TX_MSGS()
  };

  static const CanMsg SUBARU_GEN2_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_ALT_BUS)
  };

  static const CanMsg SUBARU_LKAS_ANGLE_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS_ANGLE)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
  };

  static const CanMsg SUBARU_LKAS_ANGLE_LONG_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS_ANGLE)
    SUBARU_COMMON_LONG_TX_MSGS(SUBARU_MAIN_BUS)
    SUBARU_CAMERA_ECHO_TX_MSGS
  };

  static const CanMsg SUBARU_LKAS_ANGLE_GEN2_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS_ANGLE)
    SUBARU_COMMON_TX_MSGS(SUBARU_ALT_BUS)
  };

  const uint16_t SUBARU_PARAM_GEN2 = 1;

  safety_setup.subaru_gen2 = GET_FLAG(param, SUBARU_PARAM_GEN2);
  safety_setup.subaru_lkas_angle = false;
#ifdef ALLOW_DEBUG
  const uint16_t SUBARU_PARAM_LKAS_ANGLE = 8;
  safety_setup.subaru_lkas_angle = GET_FLAG(param, SUBARU_PARAM_LKAS_ANGLE);
#endif

  safety_setup.subaru_longitudinal = false;
  safety_setup.subaru_ascent = false;
  safety_setup.subaru_impreza = false;
#ifdef ALLOW_DEBUG
  const uint16_t SUBARU_PARAM_LONGITUDINAL = 2;
  safety_setup.subaru_longitudinal = GET_FLAG(param, SUBARU_PARAM_LONGITUDINAL);
  const uint16_t SUBARU_PARAM_ASCENT = 32;
  safety_setup.subaru_ascent = GET_FLAG(param, SUBARU_PARAM_ASCENT);
  const uint16_t SUBARU_PARAM_IMPREZA = 64;
  safety_setup.subaru_impreza = GET_FLAG(param, SUBARU_PARAM_IMPREZA);
#endif

  safety_config ret;
  if (safety_setup.subaru_lkas_angle && safety_setup.subaru_gen2) {
    static const RxCheck subaru_lkas_angle_gen2_rx_checks[] = {
      SUBARU_LKAS_ANGLE_RX_CHECKS(SUBARU_ALT_BUS, SUBARU_ALT_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_lkas_angle_gen2_rx_checks, SUBARU_LKAS_ANGLE_GEN2_TX_MSGS);
  } else if (safety_setup.subaru_lkas_angle && safety_setup.subaru_longitudinal) {
    static const RxCheck subaru_lkas_angle_long_rx_checks[] = {
      SUBARU_LKAS_ANGLE_LONG_RX_CHECKS(SUBARU_MAIN_BUS, SUBARU_CAM_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_lkas_angle_long_rx_checks, SUBARU_LKAS_ANGLE_LONG_TX_MSGS);
  } else if (safety_setup.subaru_lkas_angle) {
    static const RxCheck subaru_lkas_angle_rx_checks[] = {
      SUBARU_LKAS_ANGLE_RX_CHECKS(SUBARU_MAIN_BUS, SUBARU_CAM_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_lkas_angle_rx_checks, SUBARU_LKAS_ANGLE_TX_MSGS);
  } else if (safety_setup.subaru_gen2) {
    static const RxCheck subaru_gen2_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS, MSG_SUBARU_CruiseControl, SUBARU_ALT_BUS)
    };
    ret = safety_setup.subaru_longitudinal ? BUILD_SAFETY_CFG(subaru_gen2_rx_checks, SUBARU_GEN2_LONG_TX_MSGS) : \
                                             BUILD_SAFETY_CFG(subaru_gen2_rx_checks, SUBARU_GEN2_TX_MSGS);
  } else if (safety_setup.subaru_longitudinal) {
    static const RxCheck subaru_long_rx_checks[] = {
      SUBARU_LONG_RX_CHECKS(SUBARU_MAIN_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_long_rx_checks, SUBARU_LONG_TX_MSGS);
  } else {
    static const RxCheck subaru_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_MAIN_BUS, MSG_SUBARU_CruiseControl, SUBARU_MAIN_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_rx_checks, SUBARU_TX_MSGS);
  }
  return ret;
}

static const safety_hooks subaru_hooks = {
  .init = subaru_init,
  .rx = subaru_rx_hook,
  .tx = subaru_tx_hook,
  .fwd = subaru_fwd_hook,
  .get_counter = subaru_get_counter,
  .get_checksum = subaru_get_checksum,
  .compute_checksum = subaru_compute_checksum,
};

#endif  // SAFETY_MODES_SUBARU_H
