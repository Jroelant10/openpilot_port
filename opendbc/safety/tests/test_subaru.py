#!/usr/bin/env python3
import enum
import unittest

import numpy as np

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.values import CAR, CarControllerParams, SubaruSafetyFlags, long_tune
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.structs import CarParams, CarControl, CarState
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from functools import partial


class SubaruMsg(enum.IntEnum):
  Brake_Status      = 0x13c
  CruiseControl     = 0x240
  Throttle          = 0x40
  Steering_Torque   = 0x119
  Wheel_Speeds      = 0x13a
  ES_LKAS           = 0x122
  ES_LKAS_ANGLE     = 0x124
  ES_Brake          = 0x220
  ES_Distance       = 0x221
  ES_Status         = 0x222
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323
  ES_UDS_Request    = 0x787
  ES_HighBeamAssist = 0x22A
  ES_STATIC_1       = 0x325
  ES_STATIC_2       = 0x121
SUBARU_MAIN_BUS = 0
SUBARU_ALT_BUS  = 1
SUBARU_CAM_BUS  = 2


def lkas_tx_msgs(alt_bus, lkas_msg=SubaruMsg.ES_LKAS):
  return [[lkas_msg,                    SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Distance,       alt_bus],
          [SubaruMsg.ES_DashStatus,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment,   SUBARU_MAIN_BUS]]


def long_tx_msgs(alt_bus):
  return [[SubaruMsg.ES_Brake,          alt_bus],
          [SubaruMsg.ES_Status,         alt_bus]]


def gen2_long_additional_tx_msgs():
  return [[SubaruMsg.ES_UDS_Request,    SUBARU_CAM_BUS],
          [SubaruMsg.ES_HighBeamAssist, SUBARU_MAIN_BUS],
          [SubaruMsg.ES_STATIC_1,       SUBARU_MAIN_BUS],
          [SubaruMsg.ES_STATIC_2,       SUBARU_MAIN_BUS]]


def fwd_blacklisted_addr(lkas_msg=SubaruMsg.ES_LKAS):
  return {SUBARU_CAM_BUS: [lkas_msg, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}


class TestSubaruSafetyBase(common.CarSafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  ALT_MAIN_BUS = SUBARU_MAIN_BUS

  INACTIVE_GAS = 1818

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", self.ALT_MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)


class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)

  def test_epb_blocked_while_moving(self):
    self._rx(self._speed_msg(0))
    epb_msg = self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS,
                                              {"Cruise_Throttle": self.INACTIVE_GAS, "Cruise_Cancel": 1, "Cruise_EPB": 1})
    self.assertTrue(self._tx(epb_msg))
    self._rx(self._speed_msg(5))
    self.assertFalse(self._tx(epb_msg))
class TestSubaruLongitudinalSafetyBase(TestSubaruSafetyBase, common.LongitudinalGasBrakeSafetyTest):
  MIN_GAS = 808
  INACTIVE_GAS = 1818
  MAX_POSSIBLE_GAS = 2**13

  # Mirrors SUBARU_MAX_GAS_LOOKUP in opendbc/safety/modes/subaru.h. The gas ceiling is speed
  # dependent, so there is no single MAX_GAS: the generic limit test gets whatever the curve allows
  # at the speed that test runs at, which is a standstill.
  MAX_GAS_BP = [0., 15., 29.]
  MAX_GAS_V = [2618., 3514., 4250.]
  ABSOLUTE_MAX_GAS = 4100

  MIN_BRAKE = 0
  MAX_BRAKE = 600
  MAX_POSSIBLE_BRAKE = 2**16

  MIN_RPM = 0
  MAX_RPM = 3600
  MAX_POSSIBLE_RPM = 2**13

  FWD_BLACKLISTED_ADDRS = {2: [SubaruMsg.ES_LKAS, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance,
                               SubaruMsg.ES_Status, SubaruMsg.ES_DashStatus,
                               SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}

  @classmethod
  def _max_gas_at(cls, speed):
    """What the safety model should allow at `speed` m/s, including its 1 m/s upward fudge."""
    # the speed the panda decodes: wheel speeds in 0.057 km/h counts, kept to the mm/s
    seen = round(round(speed * CV.MS_TO_KPH / 0.057) * 0.057 * CV.KPH_TO_MS * 1000) / 1000
    y = np.interp(seen + 1., cls.MAX_GAS_BP, cls.MAX_GAS_V)
    return min(int(y), cls.ABSOLUTE_MAX_GAS)

  def setUp(self):
    super().setUp()
    # The generic gas test sweeps a flat range, so pin it to the ceiling at the speed it runs at.
    self.MAX_GAS = self._max_gas_at(0.)

  def _set_speed(self, speed):
    # vehicle_speed keeps the last 6 samples and the hook reads .max, so flush the whole window
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed * CV.MS_TO_KPH)))

  def test_gas_ceiling_follows_speed(self):
    """The ceiling tracks the measured 2.0 m/s^2 envelope rather than a flat count."""
    self.safety.set_controls_allowed(True)
    for speed in (0., 5., 10., 15., 20., 25., 29., 35.):
      with self.subTest(speed=speed):
        self._set_speed(speed)
        limit = self._max_gas_at(speed)
        self.assertTrue(self._tx(self._send_gas_msg(limit)), f"{limit} should be allowed at {speed} m/s")
        self.assertFalse(self._tx(self._send_gas_msg(limit + 1)), f"{limit + 1} should be refused at {speed} m/s")

  def test_gas_ceiling_never_exceeds_absolute(self):
    """However fast the car is going, 4100 is the end of it."""
    self.safety.set_controls_allowed(True)
    self._set_speed(60.)                       # far beyond the last breakpoint
    self.assertTrue(self._tx(self._send_gas_msg(self.ABSOLUTE_MAX_GAS)))
    self.assertFalse(self._tx(self._send_gas_msg(self.ABSOLUTE_MAX_GAS + 1)))

  def test_gas_ceiling_is_tightest_at_a_standstill(self):
    """The curve binds hardest from rest, where a given count buys the most acceleration: 3400
    counts is inside the absolute ceiling but well above what 2.0 m/s^2 needs at 0 m/s."""
    self.safety.set_controls_allowed(True)
    self._set_speed(0.)
    self.assertFalse(self._tx(self._send_gas_msg(3400)))

  def test_epb_blocked_while_moving(self):
    self.safety.set_controls_allowed(True)
    self._set_speed(0.)
    epb_msg = self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, {"Cruise_Throttle": self.INACTIVE_GAS, "Cruise_EPB": 1})
    self.assertTrue(self._tx(epb_msg))
    self._set_speed(5.)
    self.assertFalse(self._tx(epb_msg))

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, self.MIN_RPM, self.MAX_RPM, 0, self.MAX_POSSIBLE_RPM, 1)

  def _send_brake_msg(self, brake, aeb_status=0):
    values = {"Brake_Pressure": brake, "AEB_Status": aeb_status}
    return self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, values)

  def _send_gas_msg(self, gas):
    values = {"Cruise_Throttle": gas}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def _send_rpm_msg(self, rpm):
    values = {"Cruise_RPM": rpm}
    return self.packer.make_can_msg_safety("ES_Status", self.ALT_MAIN_BUS, values)

  def _cam_brake_msg(self, aeb_status, brake, active=0):
    # its own packer: the camera's counter sequence is independent of openpilot's ES_Brake
    if not hasattr(self, "cam_packer"):
      self.cam_packer = common.CANPackerSafety("subaru_global_2017_generated")
    values = {"AEB_Status": aeb_status, "Brake_Pressure": brake, "Cruise_Brake_Active": active}
    return self.cam_packer.make_can_msg_safety("ES_Brake", SUBARU_CAM_BUS, values)


class TestSubaruTorqueSafetyBase(TestSubaruSafetyBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 7
  MAX_INVALID_STEERING_FRAMES = 1
  STEER_STEP = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Request": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", SUBARU_MAIN_BUS, values)


class TestSubaruGen1TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS)


class TestSubaruGen2TorqueSafetyBase(TestSubaruTorqueSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS

  MAX_RATE_UP = 40
  MAX_RATE_DOWN = 40
  MAX_TORQUE_LOOKUP = [0], [1000]


class TestSubaruGen2TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2

  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS)
class TestSubaruGen1LongitudinalSafety(TestSubaruLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  """Gen1 long feeds the camera the response its own command expects: openpilot's copies of Brake_Status
  and Throttle replace the car's on the camera bus, free to say anything about ES braking and cruise
  throttle, honest about the driver's pedals, except the standstill gas tap."""
  SAFETY_PARAM = SubaruSafetyFlags.LONG
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + long_tx_msgs(SUBARU_MAIN_BUS) + \
            [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  FWD_BLACKLISTED_ADDRS = {2: TestSubaruLongitudinalSafetyBase.FWD_BLACKLISTED_ADDRS[2], 0: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}

  def _cam_brake_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Brake) == SUBARU_MAIN_BUS

  def _cam_status_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Status) == SUBARU_MAIN_BUS

  def _cam_distance_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Distance) == SUBARU_MAIN_BUS

  def test_stock_aeb_passthrough(self):
    """The camera's ES_Distance, ES_Brake and ES_Status are forwarded and openpilot's refused, from the
    camera claiming AEB with at least openpilot's brake until its event has ended and it asks no more
    than openpilot."""
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertFalse(self._cam_status_forwarded())
    self.assertFalse(self._cam_distance_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.assertTrue(self._tx(self._send_rpm_msg(1000)))
    self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

    # a weaker stock request never replaces a stronger one of ours
    self.assertTrue(self._rx(self._cam_brake_msg(8, 50)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    # nor does a status without pressure, even against no brake of ours
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertTrue(self._rx(self._cam_brake_msg(8, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    # a single count of pressure with AEB active opens the latch against zero brake of ours
    self.assertTrue(self._rx(self._cam_brake_msg(8, 1)))
    self.assertTrue(self._cam_brake_forwarded())
    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    # unrelated alternative experience bits leave stock AEB passthrough enabled
    self.safety.set_alternative_experience(1)
    self.assertTrue(self._rx(self._cam_brake_msg(8, 300)))
    self.assertTrue(self._cam_brake_forwarded())
    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.safety.set_alternative_experience(0)

    for aeb_status in (8, 4, 12):
      with self.subTest(aeb_status=aeb_status):
        self.assertTrue(self._rx(self._cam_brake_msg(aeb_status, 300)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertTrue(self._cam_status_forwarded())
        self.assertTrue(self._cam_distance_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        self.assertFalse(self._tx(self._send_rpm_msg(0)))
        self.assertFalse(self._tx(self._send_gas_msg(self.INACTIVE_GAS)))
        # latched: the camera easing off mid-event does not hand the brake back
        self.assertTrue(self._rx(self._cam_brake_msg(aeb_status, 10)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        # nor does the event ending while the camera still asks for more than we do
        self.assertTrue(self._rx(self._cam_brake_msg(0, 150)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())
        self.assertFalse(self._cam_status_forwarded())
        self.assertFalse(self._cam_distance_forwarded())
        self.assertTrue(self._tx(self._send_brake_msg(100)))
        self.assertTrue(self._tx(self._send_rpm_msg(1000)))
        self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

  def _cam_warning_msg(self, lkas_alert=0, lkas_alert_msg=0):
    values = {"LKAS_Alert": lkas_alert, "LKAS_Alert_Msg": lkas_alert_msg}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_CAM_BUS, values)

  def test_collision_warning_forwards_the_precharge(self):
    """The camera brakes during its warning stage with AEB_Status still 0, and the brake module acts
    on it, so the warning opens the latch on the same terms as the status."""
    self.safety.set_controls_allowed(True)
    for alert, alert_msg in ((1, 0), (2, 0), (5, 0), (0, 6)):
      with self.subTest(alert=alert, alert_msg=alert_msg):
        self.assertTrue(self._tx(self._send_brake_msg(0)))
        self.assertTrue(self._rx(self._cam_warning_msg()))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())

        self.assertTrue(self._rx(self._cam_warning_msg(alert, alert_msg)))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))

        # the warning ending releases it only once the camera asks no more than openpilot
        self.assertTrue(self._rx(self._cam_warning_msg()))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())
        self.assertTrue(self._tx(self._send_brake_msg(0)))

  def test_ordinary_camera_braking_is_not_forwarded(self):
    # the camera's own ACC braking carries no warning, whatever it asks for
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self._rx(self._cam_warning_msg()))
    for brake in (100, 346, 579):
      self.assertTrue(self._rx(self._cam_brake_msg(0, brake, active=1)))
      self.assertFalse(self._cam_brake_forwarded(), brake)

  def test_precharge_with_cruise_off_is_forwarded(self):
    """The camera's pre-charge can arrive after its warning has cleared, with AEB_Status still 0; with
    the car's cruise off a brake of its own is pre-collision and opens the latch on the same terms."""
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.assertTrue(self._rx(self._cam_warning_msg()))
    self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
    self.assertFalse(self._cam_brake_forwarded())

    self.assertTrue(self._rx(self._cam_brake_msg(0, 100, active=1)))
    self.assertTrue(self._cam_brake_forwarded())
    self.assertTrue(self._cam_status_forwarded())
    self.assertTrue(self._cam_distance_forwarded())
    self.assertFalse(self._tx(self._send_brake_msg(0)))

    # released once it stops asking
    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(0)))

  def test_no_aeb_claim(self):
    # only the camera claims AEB
    self.safety.set_controls_allowed(True)
    for aeb_status in (4, 8, 12):
      self.assertFalse(self._tx(self._send_brake_msg(100, aeb_status)))
    self.assertTrue(self._tx(self._send_brake_msg(100, 0)))

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment, SubaruMsg.ES_Brake, SubaruMsg.ES_Status,
                                               SubaruMsg.ES_Distance),
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}

  def _cam_brake_status_msg(self, es_brake, brake):
    values = {"ES_Brake": es_brake, "Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", SUBARU_CAM_BUS, values)

  def _cam_throttle_msg(self, pedal, cruise):
    values = {"Throttle_Pedal": pedal, "Throttle_Cruise": cruise}
    return self.packer.make_can_msg_safety("Throttle", SUBARU_CAM_BUS, values)

  def test_brake_status_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 1):
      for _ in range(10):
        self._rx(self._user_brake_msg(pedal))
      for es_brake in (0, 1):
        self.assertTrue(self._tx(self._cam_brake_status_msg(es_brake, pedal)))
        self.assertFalse(self._tx(self._cam_brake_status_msg(es_brake, 1 - pedal)))

  def test_brake_status_lag(self):
    for _ in range(10):
      self._rx(self._user_brake_msg(0))
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self._tx(self._cam_brake_status_msg(0, 0)))
    self.assertTrue(self._tx(self._cam_brake_status_msg(0, 1)))
    for _ in range(9):
      self._rx(self._user_brake_msg(1))
    self.assertFalse(self._tx(self._cam_brake_status_msg(0, 0)))
    self.assertTrue(self._tx(self._cam_brake_status_msg(0, 1)))

  def test_throttle_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 30, 5):
      for _ in range(10):
        self._rx(self._user_gas_msg(pedal))
      for cruise in (0, 45, 87):
        self.assertTrue(self._tx(self._cam_throttle_msg(pedal, cruise)))
        self.assertFalse(self._tx(self._cam_throttle_msg(pedal + 1, cruise)))

  def test_copies_may_lag_the_car_by_100ms(self):
    # a pedal moving fast leaves the copy a frame or two behind; a refused copy is one the camera
    # never gets, and it faults on the gap
    ramp = [0, 4, 11, 17, 19, 22, 30, 41, 55, 60]
    for pedal in ramp:
      self._rx(self._user_gas_msg(pedal))
    for pedal in ramp:
      self.assertTrue(self._tx(self._cam_throttle_msg(pedal, 45)), pedal)
    self.assertFalse(self._tx(self._cam_throttle_msg(61, 45)))
    # and no further back than that
    for pedal in range(70, 80):
      self._rx(self._user_gas_msg(pedal))
    for pedal in ramp:
      self.assertFalse(self._tx(self._cam_throttle_msg(pedal, 45)), pedal)

  def test_throttle_copy_gas_tap_only_below_walking_pace_while_engaged(self):
    self._rx(self._user_gas_msg(0))
    for controls_allowed in (False, True):
      for v_ms in (0.0, 1.0, 5.0):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_speed_measurement(v_ms * CV.MS_TO_KPH)
        self.assertEqual(controls_allowed and v_ms < 2., self._tx(self._cam_throttle_msg(5, 0)), (controls_allowed, v_ms))


class TestSubaruGen1LongitudinalStockAebOffSafety(TestSubaruGen1LongitudinalSafety):
  """ALT_EXP_DISABLE_STOCK_AEB: the camera's ES burst stays openpilot's through its AEB claim, its warning and
  its pre-charge, as stock openpilot does."""

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(common.ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB)

  def _burst_stays_ours(self, cam_frames):
    self.safety.set_controls_allowed(True)
    for frame in cam_frames:
      self.assertTrue(self._rx(frame))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertFalse(self._cam_status_forwarded())
    self.assertFalse(self._cam_distance_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.assertTrue(self._tx(self._send_rpm_msg(1000)))
    self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

  def test_stock_aeb_passthrough(self):
    for aeb_status in (8, 4, 12):
      with self.subTest(aeb_status=aeb_status):
        self._burst_stays_ours([self._cam_brake_msg(aeb_status, 300)])

  def test_collision_warning_forwards_the_precharge(self):
    for alert, alert_msg in ((1, 0), (2, 0), (5, 0), (0, 6)):
      with self.subTest(alert=alert, alert_msg=alert_msg):
        self._burst_stays_ours([self._cam_warning_msg(alert, alert_msg), self._cam_brake_msg(0, 100)])

  def test_precharge_with_cruise_off_is_forwarded(self):
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self._burst_stays_ours([self._cam_brake_msg(0, 100, active=1)])


class TestSubaruGen1AscentLongitudinalSafety(TestSubaruGen1LongitudinalSafety):
  """The Ascent's gas ceiling and brake cap are the ones its car code clips to."""
  SAFETY_PARAM = SubaruSafetyFlags.LONG | SubaruSafetyFlags.ASCENT
  MAX_BRAKE = long_tune(CAR.SUBARU_ASCENT)["BRAKE_MAX"]
  MAX_GAS_BP = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX_BP"]
  MAX_GAS_V = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX_V"]
  ABSOLUTE_MAX_GAS = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX"]


class TestSubaruGen1ImprezaLongitudinalSafety(TestSubaruGen1LongitudinalSafety):
  """The 2017-19 Impreza and 2018-19 Crosstrek have a tighter gas ceiling, the one their car code clips to."""
  SAFETY_PARAM = SubaruSafetyFlags.LONG | SubaruSafetyFlags.IMPREZA
  MAX_GAS_BP = long_tune(CAR.SUBARU_IMPREZA)["THROTTLE_MAX_BP"]
  MAX_GAS_V = long_tune(CAR.SUBARU_IMPREZA)["THROTTLE_MAX_V"]
  ABSOLUTE_MAX_GAS = 4020

  def _highest_allowed_gas(self, speed):
    self._reset_speed_measurement(speed * CV.MS_TO_KPH)
    self.safety.set_controls_allowed(True)
    lo, hi = self.INACTIVE_GAS, 5000
    while lo < hi:
      mid = (lo + hi + 1) // 2
      lo, hi = (mid, hi) if self._tx(self._send_gas_msg(mid)) else (lo, mid - 1)
    return lo

  def test_ceiling_is_at_most_2_mps2(self):
    # what the safety code really lets through, turned into acceleration with the car's own measured tables
    t = long_tune(CAR.SUBARU_IMPREZA)
    for speed in np.arange(0., 40., 0.25):
      hold, step, gain = (float(np.interp(speed, t[f"THROTTLE_{n}_BP"], t[f"THROTTLE_{n}_V"])) for n in ("HOLD", "STEP", "GAIN"))
      gas = self._highest_allowed_gas(speed)
      accel = (gas - hold - step) / gain
      self.assertLessEqual(accel, 2.0, speed)
      # and never looser than what every other gen1 car gets
      self.assertLessEqual(gas, min(np.interp(speed + 1.1, [0., 15., 29.], [2618., 3514., 4250.]), 4100), speed)

  def test_car_code_stays_below_the_ceiling(self):
    # the panda drops a frame over the limit, it doesn't clip it
    t = long_tune(CAR.SUBARU_IMPREZA)
    for speed in np.arange(0., 40., 0.25):
      self.assertLessEqual(np.interp(speed, t["THROTTLE_MAX_BP"], t["THROTTLE_MAX_V"]), self._highest_allowed_gas(speed), speed)


class TestSubaruGen2LongitudinalSafety(TestSubaruLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.LONG | SubaruSafetyFlags.GEN2
  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS) + long_tx_msgs(SUBARU_ALT_BUS) + gen2_long_additional_tx_msgs()
  FWD_BLACKLISTED_ADDRS = {2: [SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                               SubaruMsg.ES_Infotainment]}
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment),
                             SUBARU_ALT_BUS: (SubaruMsg.ES_Brake, SubaruMsg.ES_Status, SubaruMsg.ES_Distance)}

  def _rdbi_msg(self, did: int):
    return b'\x03\x22' + did.to_bytes(2) + b'\x00\x00\x00\x00'

  def _es_uds_msg(self, msg: bytes):
    return libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, 2, msg)

  def test_es_uds_message(self):
    tester_present = b'\x02\x3E\x80\x00\x00\x00\x00\x00'
    not_tester_present = b"\x03\xAA\xAA\x00\x00\x00\x00\x00"

    button_did = 0x1130

    # Tester present is allowed for gen2 long to keep eyesight disabled
    self.assertTrue(self._tx(self._es_uds_msg(tester_present)))
    self.assertFalse(self._tx(self._es_uds_msg(b'\x02\x3E\x80\x00\x01\x00\x00\x00')))

    # Non-Tester present is not allowed
    self.assertFalse(self._tx(self._es_uds_msg(not_tester_present)))

    # Only button_did is allowed to be read via UDS
    for did in range(0xFFFF):
      should_tx = (did == button_did)
      self.assertEqual(self._tx(self._es_uds_msg(self._rdbi_msg(did))), should_tx)
    self.assertFalse(self._tx(self._es_uds_msg(b'\x03\x22\x11\x30\x01\x00\x00\x00')))

    # any other msg is not allowed
    for sid in range(0xFF):
      msg = b'\x03' + sid.to_bytes(1) + b'\x00' * 6
      self.assertFalse(self._tx(self._es_uds_msg(msg)))


class TestSubaruAngleSafetyBase(TestSubaruSafetyBase, common.AngleSteeringSafetyTest):
  ANGLE_CRUISE_BUS: int
  FLAGS: int = 0
  STEER_ANGLE_MAX = 190
  DEG_TO_CAN = 100

  LATERAL_FREQUENCY = 50

  def setUp(self):
    self.cnt_angle_cmd = 0
    super().setUp()
    cp = get_safety_CP()
    self.VM = VehicleModel(cp)
    self.limits = CarControllerParams(cp)

  def _speed_msg(self, speed):
    speed_kph = speed * 3.6
    values = {s: speed_kph for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _angle_cmd_msg(self, angle, enabled, increment_timer=True):
    values = {"LKAS_Output": angle, "LKAS_Request": enabled, "SET_3": 3}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("ES_LKAS_ANGLE", SUBARU_MAIN_BUS, values)

  def _angle_meas_msg(self, angle):
    values = {"Steering_Angle": angle}
    return self.packer.make_can_msg_safety("Steering_2", SUBARU_MAIN_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("ES_Status", self.ANGLE_CRUISE_BUS, values)

  def test_rx_wrong_bus(self):
    for make_msg, get_value in ((self._angle_meas_msg, self.safety.get_angle_meas_max),
                                (self._pcm_status_msg, self.safety.get_controls_allowed)):
      for bus in range(3):
        with self.subTest(message=make_msg.__name__, bus=bus):
          self.setUp()
          msg = make_msg(1)
          if bus != msg[0].bus:
            msg[0].bus = bus
            self._rx(msg)
            self.assertEqual(get_value(), 0)

  def test_stale_es_brake_cannot_engage(self):
    self._rx(self._speed_msg(0))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(False))
    self._rx(self._user_brake_msg(False))
    # ES_Brake may remain high after ACC cancels at a stop.
    self._rx(self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, {"Cruise_Activated": 1}))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_controller_angle_continuity(self):
    platform = CAR.SUBARU_CROSSTREK_2025 if self.FLAGS & SubaruSafetyFlags.GEN2 else CAR.SUBARU_FORESTER_2022
    # Engagement above the nominal bound, and a speed increase that lowers the bound.
    for start_speed, end_speed, measured, desired in ((13.24, 13.24, 51.59, 46.21), (13.0, 13.5, 46.75, 46.75)):
      for sign in (-1, 1):
        with self.subTest(sign=sign, start_speed=start_speed, end_speed=end_speed):
          self.setUp()
          ci = CarInterface(CarInterface.get_non_essential_params(platform))
          ci.update([])
          angle = sign * measured
          for _ in range(6):
            self._rx(self._angle_meas_msg(angle))
          cc = CarControl()
          cc.actuators.steeringAngleDeg = sign * desired
          angle_messages = 0
          for frame in range(100):
            speed = start_speed if frame < 20 else end_speed
            ci.CS.out = CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=angle)
            self._reset_speed_measurement(speed)
            cc.latActive = frame not in (0, 50)
            self.safety.set_controls_allowed(cc.latActive)
            self.safety.set_timer(frame * 10000)
            _, messages = ci.CC.update(cc.as_reader(), ci.CS, frame * 10000000)
            for addr, data, bus in messages:
              if addr == SubaruMsg.ES_LKAS_ANGLE:
                angle_messages += 1
                # The first frame after engaging is inactive
                self.assertEqual(bool(data[1] & 0x10), cc.latActive and frame not in (2, 52))
                self.assertTrue(self._tx(libsafety_py.make_CANPacket(addr, bus, data)), f"frame {frame}")
          self.assertEqual(angle_messages, 50)

  def test_engage_while_steering(self):
    # Panda receives each Steering_2 sample before openpilot's CarState does. When the driver is turning while
    # engaging, panda's latest angle is one sample ahead of the angle openpilot rate limits from.
    platform = CAR.SUBARU_CROSSTREK_2025 if self.FLAGS & SubaruSafetyFlags.GEN2 else CAR.SUBARU_FORESTER_2022
    engage_frame, total_frames = 51, 150
    for speed in (5., 15., 26., 35.):
      for rate in (-100., -16., 16., 100.):
        with self.subTest(speed=speed, rate=rate):
          self.setUp()
          ci = CarInterface(CarInterface.get_non_essential_params(platform))
          ci.update([])
          self._reset_speed_measurement(speed)
          cc = CarControl()
          # The driver turns for 0.1 s up to the engage, crossing center to stay within the lateral accel limit
          angle = angle_prev = -rate * 0.05
          for frame in range(total_frames):
            # Steering_2 is 50 Hz
            if frame % 2 == 0:
              angle_prev = angle
              if engage_frame - 10 <= frame < engage_frame:
                angle += rate * 0.02
              self._rx(self._angle_meas_msg(angle))
            ci.CS.out = CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=angle_prev)
            # openpilot engages on the same ES_Status edge panda does
            cc.latActive = frame >= engage_frame
            cc.actuators.steeringAngleDeg = angle_prev
            self.safety.set_controls_allowed(cc.latActive)
            self.safety.set_timer(frame * 10000)
            _, messages = ci.CC.update(cc.as_reader(), ci.CS, frame * 10000000)
            for addr, data, bus in messages:
              if addr == SubaruMsg.ES_LKAS_ANGLE:
                self.assertTrue(self._tx(libsafety_py.make_CANPacket(addr, bus, data)), f"frame {frame}")

  def test_angle_cmd_when_enabled(self):
    for speed in np.linspace(0, 50, 101):
      self._reset_speed_measurement(speed)
      # Use the decoded wheel speed, including safety's 1 m/s tolerance.
      limit_speed = max(self.safety.get_vehicle_speed_min() - 1, 1)
      for sign in (-1, 1):
        for jerk in (False, True):
          get_limit = get_max_angle_delta_vm if jerk else get_max_angle_vm
          limit = get_limit(limit_speed, self.VM, self.limits)
          # Bracket the boundary with room for C float rounding and the one CAN-unit tolerance.
          for offset, allowed in ((-1, True), (2, False)):
            angle_can = int(limit * self.DEG_TO_CAN) + offset
            if angle_can > self.STEER_ANGLE_MAX * self.DEG_TO_CAN:
              continue
            with self.subTest(speed=speed, sign=sign, jerk=jerk, offset=offset):
              self.safety.set_controls_allowed(True)
              self.safety.set_desired_angle_last(0 if jerk else angle_can * sign)
              self.assertEqual(allowed, self._tx(self._angle_cmd_msg(angle_can / self.DEG_TO_CAN * sign, True)))


class TestSubaruGen1AngleStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruAngleSafetyBase):
  ANGLE_CRUISE_BUS = SUBARU_CAM_BUS
  FLAGS = SubaruSafetyFlags.LKAS_ANGLE
  SAFETY_PARAM = FLAGS
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS, SubaruMsg.ES_LKAS_ANGLE)
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr(SubaruMsg.ES_LKAS_ANGLE)


class TestSubaruGen2AngleStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruAngleSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS
  ANGLE_CRUISE_BUS = SUBARU_ALT_BUS
  FLAGS = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE
  SAFETY_PARAM = FLAGS
  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS, SubaruMsg.ES_LKAS_ANGLE)
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr(SubaruMsg.ES_LKAS_ANGLE)


class TestSubaruGen1AngleLongitudinalSafety(TestSubaruLongitudinalSafetyBase, TestSubaruAngleSafetyBase):
  ANGLE_CRUISE_BUS = SUBARU_CAM_BUS
  FLAGS = SubaruSafetyFlags.LKAS_ANGLE | SubaruSafetyFlags.LONG
  SAFETY_PARAM = FLAGS
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS, SubaruMsg.ES_LKAS_ANGLE) + long_tx_msgs(SUBARU_MAIN_BUS) + \
            [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status,
                                               SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment),
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status,
                                            SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment],
                           SUBARU_MAIN_BUS: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}

  def test_the_cars_own_frames_satisfy_every_rx_check(self):
    for counter in range(2):
      for name, bus in (("Throttle", SUBARU_MAIN_BUS), ("Steering_Torque", SUBARU_MAIN_BUS), ("Wheel_Speeds", SUBARU_MAIN_BUS),
                        ("Brake_Status", SUBARU_MAIN_BUS), ("Steering_2", SUBARU_MAIN_BUS), ("ES_Status", SUBARU_CAM_BUS),
                        ("ES_LKAS_State", SUBARU_CAM_BUS), ("ES_Brake", SUBARU_CAM_BUS)):
        self.assertTrue(self._rx(self.packer.make_can_msg_safety(name, bus, {"COUNTER": counter})), name)
    self.assertTrue(self.safety.safety_config_valid())

  def _set_speed(self, speed):
    # the angle tests' _speed_msg takes m/s
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed)))


class TestSubaruReleaseSafety(unittest.TestCase):
  def test_angle_commands_blocked(self):
    safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(release=True))
    for gen2 in (0, SubaruSafetyFlags.GEN2):
      with self.subTest(gen2=bool(gen2)):
        self.assertEqual(safety.set_safety_hooks(CarParams.SafetyModel.subaru, gen2 | SubaruSafetyFlags.LKAS_ANGLE), 0)
        safety.init_tests()
        safety.set_controls_allowed(True)
        self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(SubaruMsg.ES_LKAS_ANGLE, SUBARU_MAIN_BUS, b"\x00" * 8)))


if __name__ == "__main__":
  unittest.main()
