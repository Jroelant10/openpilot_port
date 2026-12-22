#ifndef SAFETY_MODES_SUBARU_PREGLOBAL_H
#define SAFETY_MODES_SUBARU_PREGLOBAL_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/subaru.h"

// Preglobal platform
// 0x160 is ES_Brake
// 0x161 is ES_CruiseThrottle
// 0x162 is ES_Status
// 0x164 is ES_LKAS

#define MSG_SUBARU_PG_CruiseControl         0x144U
#define MSG_SUBARU_PG_Throttle              0x140U
#define MSG_SUBARU_PG_Wheel_Speeds          0xD4U
#define MSG_SUBARU_PG_Brake_Pedal           0xD1U
#define MSG_SUBARU_PG_Brake_Type            0xD3U
#define MSG_SUBARU_PG_ES_LKAS               0x164U
#define MSG_SUBARU_PG_ES_Brake              0x160U
#define MSG_SUBARU_PG_ES_Distance           0x161U
#define MSG_SUBARU_PG_ES_Status             0x162U
#define MSG_SUBARU_PG_Steering_Torque       0x371U

#define SUBARU_PG_MAIN_BUS 0U
#define SUBARU_PG_CAM_BUS  2U

#define SUBARU_PG_LKAS_TX_MSGS \
  {MSG_SUBARU_PG_ES_LKAS,     SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \

#define SUBARU_PG_COMMON_TX_MSGS \
  {MSG_SUBARU_PG_ES_Distance, SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  SUBARU_PG_LKAS_TX_MSGS \
// The camera's longitudinal burst. The forward hook keeps the camera's own off the car, except while its
// pre-collision braking has the brakes (safety.subaru_stock_aeb, as on the global cars).
// Brake_Type and Throttle are openpilot's copies of the car's for the camera, whose relay check keeps the
// car's own from it: they say nothing new about the driver's feet but the standstill gas tap
#define SUBARU_PG_LONG_TX_MSGS \
  {MSG_SUBARU_PG_ES_Distance, SUBARU_PG_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_PG_ES_Brake,    SUBARU_PG_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_PG_ES_Status,   SUBARU_PG_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_PG_Brake_Type,  SUBARU_PG_CAM_BUS,  7, .check_relay = true}, \
  {MSG_SUBARU_PG_Throttle,    SUBARU_PG_CAM_BUS,  8, .check_relay = true}, \


// TODO: do checksum and counter checks after adding the signals to the outback dbc file
#define SUBARU_PG_COMMON_RX_CHECKS \
  {.msg = {{MSG_SUBARU_PG_Throttle,       SUBARU_PG_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_PG_Steering_Torque, SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_PG_CruiseControl,   SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_PG_Wheel_Speeds,    SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_PG_Brake_Pedal,     SUBARU_PG_MAIN_BUS, 4, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// The 2018-19 Outback 3.6R's camera asks two to three times gen1's throttle for the same acceleration, so
// the flat-six gets its own gas ceiling (SUBARU_PG_PARAM_ENGINE_H6): gen1's 2618 floor at 3 m/s (stock's
// 2330 crawl pinned openpilot pull-aways around +0.8-1.0 m/s^2; 2618 stays well under +2.0 m/s^2 on the H6)
// and stock EyeSight's maxima at 8 and 15.5 m/s. Non-H6 pre-global cars run the Forester's tune and keep gen1's ceiling.
static LongitudinalLimits subaru_pg_long_limits(void) {
  const LongitudinalLimits gen1 = subaru_long_limits();
  int max_gas = gen1.max_gas;
  if (safety_setup.subaru_pg_engine_h6) {
    const struct lookup_t SUBARU_PG_MAX_GAS_LOOKUP = {
      {3.0f, 8.0f, 15.5f},           // m/s
      {2618.0f, 4090.0f, 4590.0f},
    };
    // read a little fast, as gen1's is: a stale speed must not refuse a frame the controller clipped
    const float fudged_speed = vehicle_speed_ms(safety.vehicle_speed.max) + 1.0f;
    max_gas = (int)safety_interpolate(SUBARU_PG_MAX_GAS_LOOKUP, fudged_speed);
  }
  const LongitudinalLimits limits = {
    .min_gas = gen1.min_gas,
    .max_gas = max_gas,
    .inactive_gas = gen1.inactive_gas,
    .max_brake = gen1.max_brake,

    .min_transmission_rpm = gen1.min_transmission_rpm,
    .max_transmission_rpm = gen1.max_transmission_rpm,
  };
  return limits;
}

static void subaru_preglobal_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, MSG_SUBARU_PG_Steering_Torque, SUBARU_PG_MAIN_BUS)) {
    int torque_driver_new = to_signed(GET_BYTES_LE(msg, 3, 2) >> 5, 11);
    torque_driver_new = safety_setup.subaru_pg_reversed_driver_torque ? -torque_driver_new : torque_driver_new;
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (msg_matches(msg, MSG_SUBARU_PG_CruiseControl, SUBARU_PG_MAIN_BUS)) {
    bool cruise_engaged = GET_BIT(msg, 49U);
    pcm_cruise_check(cruise_engaged);
  }

  // update vehicle moving with any non-zero wheel speed
  if (msg_matches(msg, MSG_SUBARU_PG_Wheel_Speeds, SUBARU_PG_MAIN_BUS)) {
    safety.vehicle_moving = (GET_BYTES_LE(msg, 0, 4) | GET_BYTES_LE(msg, 4, 4)) != 0U;

    uint32_t fl = GET_BYTES_LE(msg, 0, 2);
    uint32_t fr = GET_BYTES_LE(msg, 2, 2);
    uint32_t rl = GET_BYTES_LE(msg, 4, 2);
    uint32_t rr = GET_BYTES_LE(msg, 6, 2);
    uint32_t speed = fl + fr + rl + rr;
    UPDATE_VEHICLE_SPEED((float)speed / 4.0f * 0.0592f * KPH_TO_MS);
  }

  if (msg_matches(msg, MSG_SUBARU_PG_Brake_Pedal, SUBARU_PG_MAIN_BUS)) {
    safety.brake_pressed = ((GET_BYTES_LE(msg, 0, 4) >> 16) & 0xFFU) > 0U;
  }

  if (msg_matches(msg, MSG_SUBARU_PG_Brake_Type, SUBARU_PG_MAIN_BUS)) {
    safety.subaru_brake_pedal[safety.subaru_brake_pedal_idx] = GET_BIT(msg, 46U);
    safety.subaru_brake_pedal_idx = (safety.subaru_brake_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
  }

  // The camera's pre-collision braking in its ES_Brake: bit 19 is the braking stage, bits 16 and 27 its
  // warning, and bit 22 (Cruise_Brake_Active) with the car's cruise off its pre-charge of 5 to 20 counts,
  // which leads the others by up to a second. Ordinary cruise braking sets none of the first three. The
  // camera takes the brake when it asks for at least what openpilot is, and keeps it while its event still
  // asks for pressure or exceeds openpilot's brake. Unlike global, an empty camera frame hands the brake
  // back immediately: bits 16/27 linger up to 0.8 s with 0 pressure after EyeSight releases, and pre-global's
  // ES_Brake copies the camera's counter so the hand-back stays counter-continuous.
  if (msg_matches(msg, MSG_SUBARU_PG_ES_Brake, SUBARU_PG_CAM_BUS) && ((safety_setup.alternative_experience & ALT_EXP_DISABLE_STOCK_AEB) == 0)) {
    bool cam_precharge = GET_BIT(msg, 22U) && !safety.cruise_engaged_prev;
    bool aeb_event = GET_BIT(msg, 19U) || GET_BIT(msg, 16U) || GET_BIT(msg, 27U) || cam_precharge;
    int stock_brake = (int)GET_BYTES_LE(msg, 0, 2);
    if (safety.subaru_stock_aeb) {
      safety.subaru_stock_aeb = (aeb_event && (stock_brake > 0)) || (stock_brake > safety.subaru_brake);
    } else {
      safety.subaru_stock_aeb = aeb_event && (stock_brake > 0) && (stock_brake >= safety.subaru_brake);
    }
  }

  if (msg_matches(msg, MSG_SUBARU_PG_Throttle, SUBARU_PG_MAIN_BUS)) {
    safety.subaru_throttle_pedal[safety.subaru_throttle_pedal_idx] = msg->data[0];
    safety.subaru_throttle_pedal_idx = (safety.subaru_throttle_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
    safety.gas_pressed = msg->data[0] != 0U;
  }
}

static bool subaru_preglobal_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits SUBARU_PG_STEERING_LIMITS = {
    // the 2018-19 Outback's own camera commands up to 2243
    .max_torque = safety_setup.subaru_pg_outback_2018_torque ? 2243 : 2047,
    .max_rt_delta = 940,
    .max_rate_up = 50,
    .max_rate_down = 70,
    .driver_torque_multiplier = 50,
    .driver_torque_allowance = 60,
    .type = TorqueDriverLimited,
  };

  bool tx = true;

  // steer cmd checks
  if (msg->addr == MSG_SUBARU_PG_ES_LKAS) {
    int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 8) & 0x1FFFU, 13);

    bool steer_req = GET_BIT(msg, 24U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, SUBARU_PG_STEERING_LIMITS)) {
      tx = false;
    }
  }

  if (safety_setup.subaru_longitudinal) {
    const LongitudinalLimits limits = subaru_pg_long_limits();

    if (msg->addr == MSG_SUBARU_PG_ES_Brake) {
      int es_brake_pressure = (int)GET_BYTES_LE(msg, 0, 2);
      safety.subaru_brake = es_brake_pressure;
      // only the camera claims pre-collision braking, and while it does its frame is on the bus instead
      const bool aeb_claim = GET_BIT(msg, 16U) || GET_BIT(msg, 18U) || GET_BIT(msg, 19U) || GET_BIT(msg, 25U) || GET_BIT(msg, 27U);
      if (longitudinal_brake_checks(es_brake_pressure, limits) || aeb_claim || safety.subaru_stock_aeb) {
        tx = false;
      }
    }

    // the camera's ES_Distance and ES_Status ride with its ES_Brake while it brakes
    if (msg->addr == MSG_SUBARU_PG_ES_Distance) {
      const uint32_t es_throttle = GET_BYTES_LE(msg, 0, 2);
      const uint32_t gas = es_throttle & 0x1FFFU;
      // Upper 3 bits of ES_Distance throttle word must stay at stock 1 (2 commands full throttle).
      const bool stock_top_bits = (es_throttle >> 13) == 1U;
      if (longitudinal_gas_checks((int)gas, limits) || !stock_top_bits || safety.subaru_stock_aeb) {
        tx = false;
      }
    }

    if ((msg->addr == MSG_SUBARU_PG_ES_Status) &&
        (longitudinal_transmission_rpm_checks((int)GET_BYTES_LE(msg, 2, 2), limits) || safety.subaru_stock_aeb)) {
      tx = false;
    }

    if ((msg->addr == MSG_SUBARU_PG_Brake_Type) && !subaru_seen_brake_pedal(GET_BIT(msg, 46U))) {
      tx = false;
    }

    if (msg->addr == MSG_SUBARU_PG_Throttle) {
      // the only invented pedal is the gas tap that wakes the camera's standstill hold, to walking pace as gen1's
      bool hold_release_tap = (msg->data[0] == 5U) && safety.controls_allowed &&
                              (vehicle_speed_ms(safety.vehicle_speed.max) < 2.0f);
      if (!(subaru_seen_throttle_pedal(msg->data[0]) || hold_release_tap)) {
        tx = false;
      }
    }
  }

  return tx;
}

static bool subaru_preglobal_fwd_hook(int bus_num, int addr) {
  const uint32_t es_addr = (uint32_t)addr;
  const bool es_long = (es_addr == MSG_SUBARU_PG_ES_Distance) || (es_addr == MSG_SUBARU_PG_ES_Brake) || (es_addr == MSG_SUBARU_PG_ES_Status);
  return ((unsigned int)bus_num == SUBARU_PG_CAM_BUS) && es_long && safety_setup.subaru_longitudinal && !safety.subaru_stock_aeb;
}

static safety_config subaru_preglobal_init(uint16_t param) {
  static const CanMsg SUBARU_PG_TX_MSGS[] = {
    SUBARU_PG_COMMON_TX_MSGS
  };

  static const CanMsg SUBARU_PG_LONG_TX_MSGS_LIST[] = {
    SUBARU_PG_LKAS_TX_MSGS
    SUBARU_PG_LONG_TX_MSGS
  };

  static const RxCheck subaru_preglobal_rx_checks[] = {
    SUBARU_PG_COMMON_RX_CHECKS
  };

  // the driver's pedal in openpilot's Brake_Type copy is checked against the car's
  static const RxCheck subaru_preglobal_long_rx_checks[] = {
    SUBARU_PG_COMMON_RX_CHECKS
    {.msg = {{MSG_SUBARU_PG_Brake_Type,     SUBARU_PG_MAIN_BUS, 7, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_SUBARU_PG_ES_Brake,       SUBARU_PG_CAM_BUS,  8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  const uint16_t SUBARU_PG_PARAM_REVERSED_DRIVER_TORQUE = 4;

  safety_setup.subaru_pg_reversed_driver_torque = GET_FLAG(param, SUBARU_PG_PARAM_REVERSED_DRIVER_TORQUE);

  const uint16_t SUBARU_PG_PARAM_OUTBACK_2018_TORQUE = 16;
  safety_setup.subaru_pg_outback_2018_torque = GET_FLAG(param, SUBARU_PG_PARAM_OUTBACK_2018_TORQUE);

  const uint16_t SUBARU_PG_PARAM_ENGINE_H6 = 256;
  safety_setup.subaru_pg_engine_h6 = GET_FLAG(param, SUBARU_PG_PARAM_ENGINE_H6);

  safety_setup.subaru_longitudinal = false;
  safety_setup.subaru_ascent = false;
  safety_setup.subaru_impreza = false;
#ifdef ALLOW_DEBUG
  const uint16_t SUBARU_PG_PARAM_LONGITUDINAL = 2;
  safety_setup.subaru_longitudinal = GET_FLAG(param, SUBARU_PG_PARAM_LONGITUDINAL);
#endif

  safety_config ret;
  if (safety_setup.subaru_longitudinal) {
    ret = BUILD_SAFETY_CFG(subaru_preglobal_long_rx_checks, SUBARU_PG_LONG_TX_MSGS_LIST);
  } else {
    ret = BUILD_SAFETY_CFG(subaru_preglobal_rx_checks, SUBARU_PG_TX_MSGS);
  }
  return ret;
}

const safety_hooks subaru_preglobal_hooks = {
  .init = subaru_preglobal_init,
  .rx = subaru_preglobal_rx_hook,
  .tx = subaru_preglobal_tx_hook,
  .fwd = subaru_preglobal_fwd_hook,
};

#endif  // SAFETY_MODES_SUBARU_PREGLOBAL_H
