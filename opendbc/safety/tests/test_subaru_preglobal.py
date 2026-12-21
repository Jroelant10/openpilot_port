#!/usr/bin/env python3
import json
import unittest
from pathlib import Path

import numpy as np

from opendbc.car.structs import CarParams
from opendbc.car.subaru.values import SubaruSafetyFlags
import opendbc.safety.tests.common as common
from opendbc.car.common.conversions import Conversions as CV
from opendbc.safety.tests import test_subaru
from opendbc.safety.tests.libsafety import libsafety_py

# real camera ES_Brake frames from four pre-collision braking events and the camera's ACC braking (see "source")
AEB_EVENTS = json.loads((Path(__file__).parent / "subaru_preglobal_aeb_events.json").read_text())
class TestSubaruPreglobalSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  SAFETY_MODEL = CarParams.SafetyModel.subaruPreglobal

  DBC = "subaru_outback_2015_generated"
  TX_MSGS = [[0x161, 0], [0x164, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161)}
  FWD_BLACKLISTED_ADDRS = {2: [0x161, 0x164]}

  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", 0, values)

  def _user_brake_msg(self, brake):
    values = {"Brake_Pedal": brake}
    return self.packer.make_can_msg_safety("Brake_Pedal", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Command": torque, "LKAS_Active": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", 0, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", 0, values)


class TestSubaruPreglobalReversedDriverTorqueSafety(TestSubaruPreglobalSafety):
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE

  DBC = "subaru_outback_2019_generated"


class TestSubaruPreglobalOutback2018Safety(TestSubaruPreglobalReversedDriverTorqueSafety):
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE | SubaruSafetyFlags.PREGLOBAL_OUTBACK_2018_TORQUE

  MAX_TORQUE_LOOKUP = [0], [2243]


class TestSubaruPreglobalLongitudinalSafety(TestSubaruPreglobalReversedDriverTorqueSafety, common.LongitudinalGasBrakeSafetyTest):
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE | SubaruSafetyFlags.LONG

  TX_MSGS = TestSubaruPreglobalSafety.TX_MSGS + [[0x160, 0], [0x162, 0], [0xD3, 2], [0x140, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161, 0x160, 0x162), 2: (0xD3, 0x140)}
  FWD_BLACKLISTED_ADDRS = {2: [0x160, 0x161, 0x162, 0x164], 0: [0xD3, 0x140]}

  GEN1 = test_subaru.TestSubaruLongitudinalSafetyBase
  MIN_GAS = GEN1.MIN_GAS
  INACTIVE_GAS = GEN1.INACTIVE_GAS
  MAX_POSSIBLE_GAS = 2**13
  MIN_BRAKE = GEN1.MIN_BRAKE
  MAX_BRAKE = GEN1.MAX_BRAKE
  MAX_POSSIBLE_BRAKE = 2**16
  MAX_RPM = GEN1.MAX_RPM

  # non-H6 pre-global cars run the Forester's tune and use gen1's gas ceiling
  MAX_GAS_BP = [0., 15., 29.]
  MAX_GAS_V = [2618., 3514., 4250.]
  MAX_GAS_CAP = 4100

  @classmethod
  def _max_gas_at(cls, speed):
    limit = int(np.interp(speed + 1., cls.MAX_GAS_BP, cls.MAX_GAS_V))
    return min(limit, cls.MAX_GAS_CAP) if cls.MAX_GAS_CAP is not None else limit

  def setUp(self):
    super().setUp()
    self.MAX_GAS = self._max_gas_at(0.)

  def test_gas_ceiling_follows_speed(self):
    self.safety.set_controls_allowed(True)
    for speed in (0., 5., 10., 20., 35.):
      with self.subTest(speed=speed):
        for _ in range(6):
          self.assertTrue(self._rx(self._speed_msg(speed * CV.MS_TO_KPH)))
        self.assertAlmostEqual(self.safety.get_vehicle_speed_max(), speed, delta=0.1)
        limit = self._max_gas_at(self.safety.get_vehicle_speed_max())
        self.assertTrue(self._tx(self._send_gas_msg(limit)))
        self.assertFalse(self._tx(self._send_gas_msg(limit + 1)))

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, 0, self.MAX_RPM, 0, 2**16, 1)

  def _brake_type_msg(self, bus, cruise_braking, pedal):
    return self.packer.make_can_msg_safety("Brake_Type", bus, {"Brake_Cruise_On": cruise_braking, "Brake_Pedal_On": pedal})

  def test_brake_type_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 1):
      for _ in range(10):
        self.assertTrue(self._rx(self._brake_type_msg(0, 0, pedal)))
      for cruise_braking in (0, 1):
        self.assertTrue(self._tx(self._brake_type_msg(2, cruise_braking, pedal)))
        self.assertFalse(self._tx(self._brake_type_msg(2, cruise_braking, 1 - pedal)))

  def _cam_throttle_msg(self, pedal_raw):
    msg = self.packer.make_can_msg_safety("Throttle", 2, {})
    msg[0].data[0] = pedal_raw
    return msg

  def _car_throttle_msg(self, pedal_raw):
    msg = self.packer.make_can_msg_safety("Throttle", 0, {})
    msg[0].data[0] = pedal_raw
    return msg

  def test_throttle_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 30, 5):
      for _ in range(10):
        self.assertTrue(self._rx(self._car_throttle_msg(pedal)))
      self.assertTrue(self._tx(self._cam_throttle_msg(pedal)))
      self.assertFalse(self._tx(self._cam_throttle_msg(pedal + 1)))

  def test_throttle_copy_lag(self):
    ramp = [0, 4, 11, 17, 19, 22, 30, 41, 55, 60]
    for pedal in ramp:
      self.assertTrue(self._rx(self._car_throttle_msg(pedal)))
    for pedal in ramp:
      self.assertTrue(self._tx(self._cam_throttle_msg(pedal)), pedal)
    self.assertFalse(self._tx(self._cam_throttle_msg(61)))
    for pedal in range(70, 80):
      self.assertTrue(self._rx(self._car_throttle_msg(pedal)))
    for pedal in ramp:
      self.assertFalse(self._tx(self._cam_throttle_msg(pedal)), pedal)

  def test_throttle_copy_gas_tap_only_below_walking_pace_while_engaged(self):
    for _ in range(10):
      self.assertTrue(self._rx(self._car_throttle_msg(0)))
    for controls_allowed in (False, True):
      for v_ms in (0.0, 1.0, 5.0):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_speed_measurement(v_ms * CV.MS_TO_KPH)
        self.assertEqual(controls_allowed and v_ms < 2., self._tx(self._cam_throttle_msg(5)), (controls_allowed, v_ms))

  def _send_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("ES_Brake", 0, {"Brake_Pressure": brake})

  def _send_gas_msg(self, gas, signal1=1):
    return self.packer.make_can_msg_safety("ES_Distance", 0, {"Cruise_Throttle": gas, "Signal1": signal1})

  def test_gas_signal1(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      gases = (self.INACTIVE_GAS, self.MAX_GAS) if controls_allowed else (self.INACTIVE_GAS,)
      for gas in gases:
        for signal1 in range(8):
          self.assertEqual(signal1 == 1, self._tx(self._send_gas_msg(gas, signal1)), (controls_allowed, gas, signal1))

  def _send_rpm_msg(self, rpm):
    return self.packer.make_can_msg_safety("ES_Status", 0, {"Cruise_RPM": rpm})

  def _cam_brake_msg(self, pressure, **stage):
    return self.packer.make_can_msg_safety("ES_Brake", 2, {"Brake_Pressure": pressure, **stage})

  def _cam_burst_forwarded(self):
    forwarded = [self.safety.safety_fwd_hook(2, addr) == 0 for addr in (0x160, 0x161, 0x162)]
    self.assertEqual(1, len(set(forwarded)), forwarded)
    return forwarded[0]

  def _ours_accepted(self):
    accepted = [self._tx(self._send_brake_msg(100)), self._tx(self._send_rpm_msg(1000)), self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1))]
    self.assertEqual(1, len(set(accepted)), accepted)
    return accepted[0]

  def test_stock_aeb_passthrough(self):
    """The camera's ES_Distance, ES_Brake and ES_Status are forwarded and openpilot's refused, from its
    pre-collision braking asking at least openpilot's brake until the event has ended and it asks no more."""
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self._rx(self._cam_brake_msg(0)))
    self.assertFalse(self._cam_burst_forwarded())
    self.assertTrue(self._ours_accepted())

    # its own cruise braking is not handed over, at any pressure
    self.assertTrue(self._rx(self._cam_brake_msg(600, Cruise_Brake_Active=1, Cruise_Activated=1)))
    self.assertFalse(self._cam_burst_forwarded())

    # a weaker stock request never replaces a stronger one of ours, nor does a stage without pressure
    self.assertTrue(self._rx(self._cam_brake_msg(50, PCB_Braking=1)))
    self.assertFalse(self._cam_burst_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertTrue(self._rx(self._cam_brake_msg(0, PCB_Braking=1)))
    self.assertFalse(self._cam_burst_forwarded())
    # a single count of pressure with PCB active opens the latch against zero brake of ours
    self.assertTrue(self._rx(self._cam_brake_msg(1, PCB_Braking=1)))
    self.assertTrue(self._cam_burst_forwarded())
    self.assertTrue(self._rx(self._cam_brake_msg(0)))
    self.assertFalse(self._cam_burst_forwarded())

    # unrelated alternative experience bits leave stock AEB passthrough enabled
    self.safety.set_alternative_experience(1)
    self.assertTrue(self._rx(self._cam_brake_msg(1111, PCB_Braking=1)))
    self.assertTrue(self._cam_burst_forwarded())
    self.assertTrue(self._rx(self._cam_brake_msg(0)))
    self.assertFalse(self._cam_burst_forwarded())
    self.safety.set_alternative_experience(0)

    for stage in ({"PCB_Braking": 1}, {"PCB_Warning": 1}, {"PCB_Warning_2": 1}, {"PCB_Braking": 1, "PCB_Full": 1, "PCB_Full_2": 1}):
      with self.subTest(stage=stage):
        self.assertTrue(self._tx(self._send_brake_msg(100)))
        self.assertTrue(self._rx(self._cam_brake_msg(1111, **stage)))
        self.assertTrue(self._cam_burst_forwarded())
        self.assertFalse(self._ours_accepted())
        # latched while the camera still asks for non-zero pressure mid-event
        self.assertTrue(self._rx(self._cam_brake_msg(1, **stage)))
        self.assertTrue(self._cam_burst_forwarded())
        # an empty camera frame hands the brake back even while warning/stage bits linger
        self.assertTrue(self._rx(self._cam_brake_msg(0, **stage)))
        self.assertFalse(self._cam_burst_forwarded())
        self.assertTrue(self._ours_accepted())
        self.assertTrue(self._rx(self._cam_brake_msg(1111, **stage)))
        self.assertTrue(self._cam_burst_forwarded())
        # the stage ends with the camera still above openpilot's last brake: it keeps the brakes
        self.assertTrue(self._rx(self._cam_brake_msg(300)))
        self.assertTrue(self._cam_burst_forwarded())
        self.assertTrue(self._rx(self._cam_brake_msg(100)))
        self.assertFalse(self._cam_burst_forwarded())
        self.assertTrue(self._ours_accepted())

  @staticmethod
  def _logged_frame(hex_dat):
    dat = bytes.fromhex(hex_dat)
    raw = int.from_bytes(dat, "little")
    return libsafety_py.make_CANPacket(0x160, 2, dat), raw & 0xFFFF, raw

  def _replay_aeb(self, frames, cruise_engaged, our_brake=0):
    self.safety.set_controls_allowed(cruise_engaged)
    self.assertTrue(self._rx(self._pcm_status_msg(cruise_engaged)))
    self.assertTrue(self._tx(self._send_brake_msg(our_brake)))
    out = []
    for hex_dat in frames:
      msg, pressure, raw = self._logged_frame(hex_dat)
      self.assertTrue(self._rx(msg))
      forwarded = self._cam_burst_forwarded()
      ours_sent = self._tx(self._send_brake_msg(our_brake))
      self.assertNotEqual(forwarded, ours_sent, "exactly one ES_Brake reaches the car")
      out.append((pressure, raw, pressure if forwarded else our_brake))
    return out

  def test_logged_events_reach_the_brake_whole_with_cruise_off(self):
    for event in AEB_EVENTS["events"]:
      with self.subTest(event=event["label"]):
        out = self._replay_aeb(event["es_brake"], cruise_engaged=False)
        self.assertEqual([got for _, _, got in out], [pressure for pressure, _, _ in out])
        self.assertEqual(max(got for _, _, got in out), max(pressure for pressure, _, _ in out))
        self.assertFalse(self._cam_burst_forwarded())

  def test_logged_events_take_the_brake_from_openpilot_engaged(self):
    for event in AEB_EVENTS["events"]:
      with self.subTest(event=event["label"]):
        out = self._replay_aeb(event["es_brake"], cruise_engaged=True, our_brake=100)
        self.assertEqual(max(got for _, _, got in out), max(pressure for pressure, _, _ in out))
        for i, (pressure, raw, got) in enumerate(out):
          if pressure >= 100 and (raw >> 19) & 1:
            self.assertEqual(got, pressure, f"frame {i}: the braking stage has the brake")
          # never drop to 0 while openpilot is asking for 100
          self.assertTrue(got == 100 or got == pressure > 0, f"frame {i}: camera {pressure}, car got {got}")

  def test_logged_acc_braking_is_never_forwarded(self):
    self.assertGreater(AEB_EVENTS["acc_braking_count"], 5000)
    out = self._replay_aeb(AEB_EVENTS["acc_braking_frames"], cruise_engaged=True)
    self.assertEqual(max(pressure for pressure, _, _ in out), 620)
    self.assertEqual({got for _, _, got in out}, {0})

  def test_precharge_with_cruise_off_is_handed_over(self):
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    for pressure in (5, 10, 15, 20):
      self.assertTrue(self._rx(self._cam_brake_msg(pressure, Cruise_Brake_Active=1, Cruise_Activated=1)))
      self.assertTrue(self._cam_burst_forwarded())
    self.assertTrue(self._rx(self._cam_brake_msg(0, Cruise_Activated=1)))
    self.assertFalse(self._cam_burst_forwarded())

  def test_openpilot_never_claims_pre_collision_braking(self):
    self.safety.set_controls_allowed(True)
    for stage in ("PCB_Warning", "PCB_Full", "PCB_Braking", "PCB_Full_2", "PCB_Warning_2"):
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("ES_Brake", 0, {"Brake_Pressure": 100, stage: 1})), stage)

  def test_stock_aeb_off_keeps_the_burst(self):
    """ALT_EXP_DISABLE_STOCK_AEB: the camera's burst stays blocked through every stage."""
    self.safety.set_alternative_experience(common.ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB)
    self.safety.set_controls_allowed(True)
    for stage in ({"PCB_Braking": 1}, {"PCB_Warning": 1, "PCB_Warning_2": 1}, {"PCB_Braking": 1, "PCB_Full": 1, "PCB_Full_2": 1}):
      self.assertTrue(self._rx(self._cam_brake_msg(1111, **stage)))
      self.assertFalse(self._cam_burst_forwarded())
      self.assertTrue(self._ours_accepted())


class TestSubaruPreglobalOutback2018LongitudinalSafety(TestSubaruPreglobalLongitudinalSafety):
  SAFETY_PARAM = TestSubaruPreglobalLongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.PREGLOBAL_OUTBACK_2018_TORQUE

  MAX_TORQUE_LOOKUP = [0], [2243]


class TestSubaruPreglobalOutbackH6LongitudinalSafety(TestSubaruPreglobalOutback2018LongitudinalSafety):
  SAFETY_PARAM = TestSubaruPreglobalOutback2018LongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.PREGLOBAL_ENGINE_H6

  # mirrors SUBARU_PG_MAX_GAS_LOOKUP in opendbc/safety/modes/subaru_preglobal.h
  MAX_GAS_BP = [3., 8., 15.5]
  MAX_GAS_V = [2618., 4090., 4590.]
  MAX_GAS_CAP = None


if __name__ == "__main__":
  unittest.main()
