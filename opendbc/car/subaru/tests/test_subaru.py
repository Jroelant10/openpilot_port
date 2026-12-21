import itertools
import math
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, DT_CTRL
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.carstate import HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_GATE_SPEED_KPH, HIGH_ANGLE_HANDS_ON_TORQUE, HIGH_ANGLE_RESTORE_DEG
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car import structs
from opendbc.car.subaru.values import DBC, LONG_TUNE, OUTBACK_H6_ENGINE_FW, CarControllerParams, SubaruFlags, SubaruSafetyFlags, long_tune
from opendbc.safety import ALTERNATIVE_EXPERIENCE
import numpy as np
from opendbc.car.lateral import MAX_LATERAL_ACCEL
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.carstate import CarState
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR
from opendbc.car.vehicle_model import VehicleModel


ButtonType = structs.CarState.ButtonEvent.Type

class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruFlags(unittest.TestCase):
  def test_flags_distinct(self):
    # IntFlag silently aliases a reused value, so a static flag can switch on a detected one
    values = [f.value for f in SubaruFlags.__members__.values()]
    assert len(values) == len(set(values)), SubaruFlags.__members__

  def test_bsm_only_when_detected(self):
    CarInterface = interfaces["SUBARU_FORESTER"]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params("SUBARU_FORESTER", fingerprints, [], alpha_long=False, is_release=False, docs=False)
    assert not CP.flags & SubaruFlags.HAS_BSM
    fingerprints = {**fingerprints, 0: {0x228: 8}}
    CP = CarInterface.get_params("SUBARU_FORESTER", fingerprints, [], alpha_long=False, is_release=False, docs=False)
    assert CP.flags & SubaruFlags.HAS_BSM


class TestSubaruHighAngleGuard(unittest.TestCase):
  def _interface(self, car):
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=False, is_release=False, docs=False)
    ci, packer = CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self._step(ci, packer, 0)  # the parser drops the first frame after construction
    return ci, packer

  def _step(self, ci, packer, angle, warning=0, torque=0, speed=0, eps_angle=None):
    eps_angle = angle if eps_angle is None else eps_angle
    frames = [
      packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": angle}),
      packer.make_can_msg("Brake_Pedal", 0, {"Speed": speed}),
      packer.make_can_msg("Steering_Torque", 0, {"Steering_Angle": eps_angle, "Steer_Warning": warning, "Steer_Torque_Sensor": torque}),
    ]
    cs = ci.update([(0, [CanData(*f) for f in frames])])
    return cs.steerFaultTemporary

  def test_eps_generation_gating(self):
    for car in ("SUBARU_FORESTER", "SUBARU_OUTBACK", "SUBARU_LEGACY", "SUBARU_IMPREZA_2020"):
      ci, packer = self._interface(car)
      assert ci.CP.flags & SubaruFlags.STEER_RATE_LIMITED, car
      assert self._step(ci, packer, HIGH_ANGLE_CUT_DEG + 30), car
    ci, packer = self._interface("SUBARU_IMPREZA")
    assert not self._step(ci, packer, HIGH_ANGLE_CUT_DEG + 30)

  def test_latch_with_hysteresis(self):
    ci, packer = self._interface("SUBARU_FORESTER")
    # Steering_Angle is quantized to 0.0217 deg, keep test angles a degree clear of the thresholds
    cut, restore = HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_RESTORE_DEG
    for angle in (0, 50, cut - 1):
      assert not self._step(ci, packer, angle), angle
    assert self._step(ci, packer, cut + 1)
    # inside the band the latch holds, in either direction
    for angle in (cut - 1, restore + 1, cut + 5, restore + 1):
      assert self._step(ci, packer, angle), angle
    assert not self._step(ci, packer, restore - 1)
    assert not self._step(ci, packer, cut - 1)
    # sign does not matter
    assert self._step(ci, packer, -(cut + 1))
    assert not self._step(ci, packer, -(restore - 1))

  def test_one_transition_per_excursion(self):
    ci, packer = self._interface("SUBARU_FORESTER")
    profile = list(range(130)) + list(range(130, -1, -1))
    flags = [self._step(ci, packer, a) for a in profile]
    edges = sum(1 for a, b in zip(flags, flags[1:], strict=False) if a != b)
    assert edges == 2, edges
    assert flags[profile.index(HIGH_ANGLE_CUT_DEG + 1)]
    assert not flags[-1]

  def test_hands_on_defers_cut(self):
    ci, packer = self._interface("SUBARU_FORESTER")
    cut, restore, hands_on = HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_RESTORE_DEG, HIGH_ANGLE_HANDS_ON_TORQUE + 10
    for angle in (cut + 1, cut + 40, cut + 80, -(cut + 80)):
      assert not self._step(ci, packer, angle, torque=hands_on), angle
    assert not self._step(ci, packer, cut + 80, torque=-hands_on)
    # steered through by hand the whole way: no cut, whatever the grip does once back under the band
    assert not self._step(ci, packer, restore - 1, torque=0)
    # grip relaxes at the apex: cut, held through a re-grip until the wheel unwinds
    assert not self._step(ci, packer, cut + 80, torque=hands_on)
    assert self._step(ci, packer, cut + 80, torque=HIGH_ANGLE_HANDS_ON_TORQUE - 10)
    assert self._step(ci, packer, cut + 80, torque=hands_on)
    assert self._step(ci, packer, restore + 1, torque=hands_on)
    assert not self._step(ci, packer, restore - 1, torque=hands_on)

  def test_vdc_angle_source(self):
    ci, packer = self._interface("SUBARU_FORESTER")
    cut = HIGH_ANGLE_CUT_DEG
    assert not self._step(ci, packer, cut - 5, eps_angle=cut + 20)
    assert self._step(ci, packer, cut + 5, eps_angle=cut - 20)

  def test_gate_speed_threshold(self):
    ci, packer = self._interface("SUBARU_FORESTER")
    cut, fast = HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_GATE_SPEED_KPH + 5
    for angle in (cut + 1, cut + 80):
      assert not self._step(ci, packer, angle, speed=fast), angle
    # a latch taken at parking speed releases as soon as the module's gate disarms
    assert self._step(ci, packer, cut + 40, speed=HIGH_ANGLE_GATE_SPEED_KPH - 5)
    assert not self._step(ci, packer, cut + 40, speed=fast)

  def test_eps_warning_passthrough(self):
    ci, packer = self._interface("SUBARU_FORESTER")
    assert self._step(ci, packer, 0, warning=1)
    assert not self._step(ci, packer, 0, warning=0)


class TestSubaruStockAeb(unittest.TestCase):
  def _interface(self):
    car = "SUBARU_FORESTER"
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    return CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])

  def _drive(self, ci, packer, aeb_status, pressure, pcb_off, lkas_alert=0, active=0, cruise=0):
    frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"AEB_Status": aeb_status, "Brake_Pressure": pressure, "Cruise_Brake_Active": active})),
              CanData(*packer.make_can_msg("ES_LKAS_State", 2, {"LKAS_Alert": lkas_alert})),
              CanData(*packer.make_can_msg("ES_DashStatus", 2, {"PCB_Off": pcb_off})),
              CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_Activated": cruise}))]
    cs = ci.update([(0, frames)])
    ci.CS.out.vEgo = 25.0
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    thr = brake_active = dash_pcb_off = None
    for _ in range(10):
      _, sends = ci.apply(CC, 0)
      for addr, dat, _ in sends:
        if addr == 0x221:
          thr = int.from_bytes(dat[2:4], "little") & 0x1FFF
          brake_active = (dat[4] >> 4) & 1
        if addr == 0x321:
          dash_pcb_off = (dat[1] >> 4) & 1
    return cs.stockAeb, thr, brake_active, dash_pcb_off

  def test_stock_aeb_passthrough(self):
    """The controller's latch follows the panda's: the camera claiming AEB with pressure takes the
    drive away until its event has ended and it asks no more brake than openpilot does."""
    ci, packer = self._interface()
    self._drive(ci, packer, 0, 0, 0)  # the parser drops the first frame after construction
    hold = int(round(np.interp(25.0, long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_BP"], long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_V"])))
    assert self._drive(ci, packer, 0, 0, 0) == (False, hold, 0, 0)
    assert self._drive(ci, packer, 8, 0, 0) == (False, hold, 0, 0)
    for aeb_status in (8, 4, 12):
      assert self._drive(ci, packer, aeb_status, 300, 0) == (True, 808, 1, 0), aeb_status
      assert self._drive(ci, packer, 0, 150, 0) == (False, 808, 1, 0), aeb_status
      assert self._drive(ci, packer, 0, 0, 0) == (False, hold, 0, 0), aeb_status
    assert self._drive(ci, packer, 8, 300, 1) == (True, 808, 1, 1)
    assert self._drive(ci, packer, 0, 0, 0) == (False, hold, 0, 0)

  def test_disable_stock_aeb_flag(self):
    ci, packer = self._interface()
    ci.CP.alternativeExperience = ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB
    self._drive(ci, packer, 0, 0, 0)
    hold = int(round(np.interp(25.0, long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_BP"], long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_V"])))
    for aeb_status in (8, 4, 12):
      assert self._drive(ci, packer, aeb_status, 300, 0)[1:] == (hold, 0, 0), aeb_status

  def test_collision_warning_latch(self):
    # the camera brakes during its warning stage with AEB_Status still 0, and the panda forwards it
    ci, packer = self._interface()
    self._drive(ci, packer, 0, 0, 0)
    hold = int(round(np.interp(25.0, long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_BP"], long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_V"])))
    for alert in (1, 2):
      assert self._drive(ci, packer, 0, 100, 0, lkas_alert=alert)[1:] == (808, 1, 0), alert
      assert self._drive(ci, packer, 0, 0, 0) == (False, hold, 0, 0), alert
    # pressure without the camera's active bit is not a command of any kind
    assert self._drive(ci, packer, 0, 346, 0)[1:] == (hold, 0, 0)

  def test_precharge_latch(self):
    # the camera's brake with the car's cruise off is its pre-collision pre-charge, which the panda forwards
    ci, packer = self._interface()
    self._drive(ci, packer, 0, 0, 0)
    hold = int(round(np.interp(25.0, long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_BP"], long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_V"])))
    assert self._drive(ci, packer, 0, 100, 0, active=1)[1:] == (808, 1, 0)
    assert self._drive(ci, packer, 0, 0, 0) == (False, hold, 0, 0)


class TestSubaruBrakeLamps(unittest.TestCase):
  """The lamps follow the camera's rule: a brake held past the delay lights them, and above a crawl only
  while the car is actually slowing."""

  def _interface(self):
    car = "SUBARU_FORESTER"
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ES_Brake", 20)], 0)
    return CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt]), parser

  def _drive(self, ci, packer, parser, v, a_ego, accel, steps):
    frames = [CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_Activated": 1}))]
    ci.update([(0, frames)])
    ci.CS.out.vEgo, ci.CS.out.aEgo = v, a_ego
    CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=accel)).as_reader()
    sent = []
    for _ in range(steps):
      _, sends = ci.apply(CC, 0)
      sent += [CanData(addr, dat, 0) for addr, dat, bus in sends if addr == 0x220 and bus == 0]
    parser.update([(0, sent)])
    return int(parser.vl["ES_Brake"]["Brake_Pressure"]), bool(parser.vl["ES_Brake"]["Cruise_Brake_Lights"])

  def test_held_brake_lamps(self):
    ci, packer, parser = self._interface()
    v = 20.0
    self._drive(ci, packer, parser, v, 0.0, 0.0, 80)
    brake, lamp = self._drive(ci, packer, parser, v, -1.5, -2.0, 30)
    assert brake >= CarControllerParams.BRAKE_LAMP_ON and not lamp
    assert self._drive(ci, packer, parser, v, -1.5, -2.0, 60)[1]
    # holding speed downhill: braking, but the car is not slowing
    assert not self._drive(ci, packer, parser, v, 0.0, -2.0, 60)[1]
    # at a crawl the counts alone decide
    assert self._drive(ci, packer, parser, 2.0, 0.0, -2.0, 60)[1]


class TestSubaruCameraOutage(unittest.TestCase):
  def _dash(self, ci, packer, parser, pcb_off, ldw_off, soft_disable, fault=0):
    frames = [CanData(*packer.make_can_msg("ES_DashStatus", 2, {"PCB_Off": pcb_off, "LDW_Off": ldw_off, "Cruise_Soft_Disable": soft_disable,
                                                                "Cruise_Fault": fault}))]
    ci.update([(0, frames)])
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    sent = []
    for _ in range(10):
      _, sends = ci.apply(CC, 0)
      sent += [CanData(addr, dat, 0) for addr, dat, bus in sends if (addr, bus) == (0x321, 0)]
    parser.update([(0, sent)])
    return tuple(int(parser.vl["ES_DashStatus"][s]) for s in ("PCB_Off", "LDW_Off", "Cruise_Soft_Disable", "Cruise_Fault"))

  def test_camera_fault_passthrough(self):
    car = "SUBARU_FORESTER"
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    ci, packer = CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])
    parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ES_DashStatus", 10)], 0)
    self._dash(ci, packer, parser, 0, 0, 0)  # the parser drops the first frame after construction
    assert self._dash(ci, packer, parser, 1, 1, 1) == (1, 1, 1, 0)
    assert self._dash(ci, packer, parser, 1, 1, 0, fault=1) == (1, 1, 0, 1)
    # the camera's boot state and an ordinary cancel keep openpilot's own dash
    assert self._dash(ci, packer, parser, 1, 1, 0) == (1, 0, 0, 0)
    assert self._dash(ci, packer, parser, 0, 0, 1) == (0, 0, 0, 0)


class TestSubaruCameraAccBrake(unittest.TestCase):
  """The camera's own ACC brakes behind a lead whenever ours does; a command of its own the car does
  not honor faults it once it moves on, so it is never given less than it asks for."""

  def _interface(self):
    car = "SUBARU_FORESTER"
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ES_Brake", 20), ("ES_Distance", 20)], 0)
    return CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt]), parser

  def _drive(self, ci, packer, parser, pressure, active, accel=0.0, steps=10, v_ego=25.0):
    frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Brake_Pressure": pressure, "Cruise_Brake_Active": active})),
              CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_Activated": 1}))]
    ci.update([(0, frames)])
    ci.CS.out.vEgo = v_ego
    ci.CS.out.standstill = v_ego == 0.0
    CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=accel)).as_reader()
    sent = []
    for _ in range(steps):
      _, sends = ci.apply(CC, 0)
      sent += [CanData(addr, dat, 0) for addr, dat, bus in sends if addr in (0x220, 0x221) and bus == 0]
    parser.update([(0, sent)])
    return int(parser.vl["ES_Brake"]["Brake_Pressure"]), int(parser.vl["ES_Distance"]["Cruise_Throttle"])

  def test_camera_brake_override(self):
    ci, packer, parser = self._interface()
    self._drive(ci, packer, parser, 0, 0)  # the parser drops the first frame after construction
    _, hold = self._drive(ci, packer, parser, 0, 0)
    assert hold > CarControllerParams.THROTTLE_MIN
    assert self._drive(ci, packer, parser, 346, 1) == (346, CarControllerParams.THROTTLE_MIN)
    assert self._drive(ci, packer, parser, 700, 1) == (CarControllerParams.BRAKE_MAX, CarControllerParams.THROTTLE_MIN)
    assert self._drive(ci, packer, parser, 0, 0) == (0, hold)

  def test_openpilot_brake_priority(self):
    ci, packer, parser = self._interface()
    self._drive(ci, packer, parser, 0, 0)
    # the controller ramps its own request in over many frames
    ours, _ = self._drive(ci, packer, parser, 0, 0, accel=-2.5, steps=300)
    assert ours > 100
    assert self._drive(ci, packer, parser, 100, 1, accel=-2.5, steps=300) == (ours, CarControllerParams.THROTTLE_MIN)

  def test_standstill_hold_release(self):
    ci, packer, parser = self._interface()
    self._drive(ci, packer, parser, 0, 0)
    # easing off its own hold, openpilot is still held to the camera's
    self._drive(ci, packer, parser, 329, 1, accel=-2.0, steps=300, v_ego=0.0)
    assert self._drive(ci, packer, parser, 329, 1, accel=0.1, steps=30, v_ego=0.0) == (329, CarControllerParams.THROTTLE_MIN)
    # brake off and throttle on, which is what the gas tap waits for, and it stays so while the hold decays
    brake, throttle = self._drive(ci, packer, parser, 329, 1, accel=1.5, steps=300, v_ego=0.0)
    assert brake == 0 and throttle > CarControllerParams.THROTTLE_INACTIVE
    brake, throttle = self._drive(ci, packer, parser, 225, 1, accel=1.5, v_ego=0.3)
    assert brake == 0 and throttle > CarControllerParams.THROTTLE_INACTIVE
    # the camera lets go, and the next stop is mirrored again
    self._drive(ci, packer, parser, 0, 0, accel=1.5, v_ego=2.0)
    assert self._drive(ci, packer, parser, 346, 1, v_ego=5.0) == (346, CarControllerParams.THROTTLE_MIN)


class TestSubaruCameraSoftDisable(unittest.TestCase):
  """The camera raises Cruise_Soft_Disable on braking it did not command, and the ECM cancels ACC
  on it; a burst without the bit has the ECM drop cruise main and the camera latch a fault."""

  def _interface(self):
    car = "SUBARU_FORESTER"
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    return CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt]), CANParser(DBC[CP.carFingerprint][Bus.pt], [("ES_Distance", 20)], 0)

  def _distance(self, ci, packer, parser, soft_disable, lights=0, fault=0, stopped=0):
    frames = [CanData(*packer.make_can_msg("ES_Distance", 2, {"Cruise_Soft_Disable": soft_disable, "Cruise_Fault": fault})),
              CanData(*packer.make_can_msg("ES_DashStatus", 2, {"PCB_Off": stopped, "LDW_Off": stopped, "Cruise_Soft_Disable": stopped})),
              CanData(*packer.make_can_msg("Brake_Pedal", 0, {"Brake_Lights": lights}))]
    ci.update([(0, frames)])
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    sent = []
    for _ in range(10):
      _, sends = ci.apply(CC, 0)
      sent += [CanData(addr, dat, 0) for addr, dat, bus in sends if addr == 0x221 and bus == 0]
    parser.update([(0, sent)])
    return int(parser.vl["ES_Distance"]["Cruise_Soft_Disable"]), int(parser.vl["ES_Distance"]["Cruise_Fault"])

  def test_soft_disable_passthrough(self):
    ci, packer, parser = self._interface()
    self._distance(ci, packer, parser, 0)  # the parser drops the first frame after construction
    assert self._distance(ci, packer, parser, 0) == (0, 0)
    assert self._distance(ci, packer, parser, 1, lights=1) == (1, 0)
    assert self._distance(ci, packer, parser, 0, lights=1) == (0, 0)
    # without lamps the ECM keeps main whatever the bit says, and the camera raises it after
    # pull-aways and on throttle the car does not follow, so it stays zeroed as upstream has it
    assert self._distance(ci, packer, parser, 1, lights=0) == (0, 0)

  def test_faulted_camera_zeroed(self):
    # the car does not drop main on lamps alone once the camera has stopped itself or latched its
    # fault, and carrying the held bit would cancel every lamp-lit brake until it clears
    ci, packer, parser = self._interface()
    self._distance(ci, packer, parser, 0)
    assert self._distance(ci, packer, parser, 1, lights=1, stopped=1) == (0, 0)
    assert self._distance(ci, packer, parser, 1, lights=1, fault=1) == (0, 0)
    assert self._distance(ci, packer, parser, 1, lights=1) == (1, 0)


class TestSubaruCameraCopies(unittest.TestCase):
  def _interface(self, car="SUBARU_FORESTER"):
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    return CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])

  @staticmethod
  def _copies(ci, frames, addr, n, accel=0.0, v_ego=10.0, brake_last=None, throttle_last=None):
    CC = structs.CarControl(enabled=True, longActive=True)
    CC.actuators.accel = accel
    CC = CC.as_reader()
    ci.update([(0, frames)])  # the parser drops the first frame after construction
    ci.apply(CC, 0)
    out = []
    for _ in range(n):
      ci.update([(0, frames)])
      ci.CS.out.vEgo = v_ego
      ci.CS.out.standstill = v_ego == 0.0
      if brake_last is not None:
        ci.CC.brake_last = brake_last
      if throttle_last is not None:
        ci.CC.throttle_last = throttle_last
      _, sends = ci.apply(CC, 0)
      out += [dat for a, dat, bus in sends if (a, bus) == (addr, 2)]
    return out

  def test_brake_status_copy(self):
    ci, packer = self._interface()
    for cam_active, pedal in ((1, 0), (0, 1), (1, 1)):
      frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Cruise_Brake_Active": cam_active, "Brake_Pressure": 100 * cam_active})),
                CanData(*packer.make_can_msg("Brake_Status", 0, {"ES_Brake": 1 - cam_active, "Brake": pedal}))]
      copies = self._copies(ci, frames, 0x13c, 4)
      assert len(copies) == 2
      for d in copies:
        assert (d[7] >> 2) & 1 == cam_active, (cam_active, pedal)  # ES_Brake, bit 58
        assert (d[7] >> 6) & 1 == pedal, (cam_active, pedal)       # Brake, bit 62

  def test_throttle_copy(self):
    ci, packer = self._interface()
    for cam_throttle, expected, pedal in ((808, 0, 0), (2600, 28, 0), (3200, 56, 40), (4100, 87, 0)):
      frames = [CanData(*packer.make_can_msg("ES_Distance", 2, {"Cruise_Throttle": cam_throttle})),
                CanData(*packer.make_can_msg("Throttle", 0, {"Throttle_Pedal": pedal, "Throttle_Cruise": 99, "Throttle_Combo": 77, "Engine_RPM": 1500}))]
      copies = self._copies(ci, frames, 0x40, 3)
      assert len(copies) == 3
      for d in copies:
        assert d[4] == pedal, (cam_throttle, pedal)
        assert d[5] == expected, (cam_throttle, pedal)
        assert d[6] == (expected if pedal == 0 else 77), (cam_throttle, pedal)
        assert int.from_bytes(d[2:4], "little") & 0x1FFF == 1500

  def test_throttle_copy_per_engine(self):
    for car, expected in (("SUBARU_FORESTER", 35), ("SUBARU_IMPREZA_2020", 55), ("SUBARU_IMPREZA", 56), ("SUBARU_ASCENT", 31)):
      ci, packer = self._interface(car)
      frames = [CanData(*packer.make_can_msg("ES_Distance", 2, {"Cruise_Throttle": 2800})),
                CanData(*packer.make_can_msg("Throttle", 0, {}))]
      assert {d[5] for d in self._copies(ci, frames, 0x40, 3)} == {expected}, car

  def _tap(self, ci, packer, brake_last, throttle_last, v_ego=0.0, cam_brake=1, driver_pedal=0):
    frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Cruise_Brake_Active": cam_brake, "Brake_Pressure": 297 * cam_brake})),
              CanData(*packer.make_can_msg("Throttle", 0, {"Throttle_Pedal": driver_pedal}))]
    ci.update([(0, frames)])
    ci.update([(0, frames)])
    ci.CS.out.vEgo = v_ego
    ci.CS.out.standstill = v_ego == 0.0
    ci.CC.brake_last, ci.CC.throttle_last = brake_last, throttle_last
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    out = []
    for frame in range(4):
      out += [(dat[4], dat[6]) for addr, dat, bus in ci.CC.create_camera_copies(ci.CC.packer, CC, ci.CS, frame)
              if (addr, bus) == (0x40, 2)]
    return out

  def test_gas_tap_threshold(self):
    ci, packer = self._interface()
    # openpilot still on its own brake, or not yet asking for throttle: nothing to back a tap up
    assert all(p == (0, 0) for p in self._tap(ci, packer, brake_last=130, throttle_last=2000))
    assert all(p == (0, 0) for p in self._tap(ci, packer, brake_last=0, throttle_last=1818))
    # brake released and real throttle commanded: pedal and combined throttle go out together
    assert all(p == (5, 5) for p in self._tap(ci, packer, brake_last=0, throttle_last=2000))
    # not once the car is moving, and not when the camera is not holding
    assert all(p == (0, 0) for p in self._tap(ci, packer, brake_last=0, throttle_last=2000, v_ego=1.0))
    assert all(p == (0, 0) for p in self._tap(ci, packer, brake_last=0, throttle_last=2000, cam_brake=0))

  def test_gas_tap_release(self):
    ci, packer = self._interface()
    frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Cruise_Brake_Active": 1, "Brake_Pressure": 297})),
              CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_Activated": 1})),
              CanData(*packer.make_can_msg("Throttle", 0, {"Throttle_Pedal": 0}))]
    copies = self._copies(ci, frames, 0x40, 50, accel=1.5, v_ego=0.0)
    assert (copies[-1][4], copies[-1][6]) == (5, 5)

  def test_driver_pedal_priority(self):
    ci, packer = self._interface()
    assert all(p[0] == 17 for p in self._tap(ci, packer, brake_last=0, throttle_last=2000, driver_pedal=17))


class TestSubaruDisengageBeep(unittest.TestCase):
  def _alert(self, alpha_long):
    car = "SUBARU_FORESTER"
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=alpha_long, is_release=False, docs=False)
    ci, packer = CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])
    frames = [CanData(*packer.make_can_msg("ES_LKAS_State", 2, {"LKAS_Alert": 26}))]
    ci.update([(0, frames)])
    out = []
    for _ in range(20):
      ci.update([(0, frames)])
      _, sends = ci.apply(structs.CarControl(enabled=False).as_reader(), 0)
      out += [dat[4] & 0x1F for addr, dat, bus in sends if (addr, bus) == (0x322, 0)]
    return out

  def test_disengage_beep_filter(self):
    assert set(self._alert(alpha_long=False)) == {26}
    assert set(self._alert(alpha_long=True)) == {0}


class TestSubaruLongHold(unittest.TestCase):
  def _interface(self, car, alpha_long):
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=alpha_long, is_release=False, docs=False)
    return CarInterface(CP)

  FORESTER_MEASURED = {"THROTTLE_HOLD_BP", "THROTTLE_HOLD_V", "RPM_HOLD_BP", "RPM_HOLD_V",
                       "THROTTLE_GAIN_BP", "THROTTLE_GAIN_V", "THROTTLE_STEP_V", "ACCEL_MAX",
                       "RPM_GAIN_UP_BP", "RPM_GAIN_UP_V", "THR_DECEL_V"}

  def test_forester_long_tables(self):
    forester, crosstrek = long_tune("SUBARU_FORESTER"), long_tune("SUBARU_IMPREZA_2020")
    for key in self.FORESTER_MEASURED:
      assert forester[key] != crosstrek[key], key
    for key in set(crosstrek) - self.FORESTER_MEASURED:
      assert forester[key] == crosstrek[key], key

  def test_impreza_long_tables(self):
    impreza = long_tune("SUBARU_IMPREZA")
    crosstrek_20 = long_tune("SUBARU_IMPREZA_2020")
    crosstrek_25 = long_tune("SUBARU_IMPREZA_2020", SubaruFlags.ENGINE_25)
    assert impreza["THROTTLE_HOLD_V"] != crosstrek_20["THROTTLE_HOLD_V"]
    assert crosstrek_25["RPM_HOLD_V"] != crosstrek_20["RPM_HOLD_V"]
    assert np.interp(30.0, crosstrek_25["RPM_HOLD_BP"], crosstrek_25["RPM_HOLD_V"]) < np.interp(30.0, crosstrek_20["RPM_HOLD_BP"], crosstrek_20["RPM_HOLD_V"])
    for tune in (impreza, crosstrek_20, crosstrek_25):
      for key in ("THROTTLE_HOLD", "RPM_HOLD", "THROTTLE_GAIN", "THROTTLE_STEP", "RPM_GAIN_UP", "THR_DECEL"):
        assert len(tune[key + "_BP"]) == len(tune[key + "_V"]) and tune[key + "_BP"] == sorted(tune[key + "_BP"]), key

  def test_forester_preglobal_rpm_hold(self):
    pre, forester = long_tune("SUBARU_FORESTER_PREGLOBAL"), long_tune("SUBARU_FORESTER")
    assert pre["RPM_HOLD_V"] != forester["RPM_HOLD_V"]
    assert len(pre["RPM_HOLD_V"]) == len(forester["RPM_HOLD_V"])
    assert np.interp(28.0, pre["RPM_HOLD_BP"], pre["RPM_HOLD_V"]) > np.interp(28.0, forester["RPM_HOLD_BP"], forester["RPM_HOLD_V"])
    for key in set(forester) - {"RPM_HOLD_V"}:
      assert pre[key] == forester[key], key

  def test_impreza_2020_engine_selection(self):
    car = "SUBARU_IMPREZA_2020"
    fps = dict.fromkeys(range(7), {})
    fw_20 = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.engine, fwVersion=b'\xe6!\x60@\x07')]
    fw_25 = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.engine, fwVersion=b'\xcc"f0\x07')]
    cp_20 = interfaces[car].get_params(car, fps, fw_20, alpha_long=True, is_release=False, docs=False)
    cp_25 = interfaces[car].get_params(car, fps, fw_25, alpha_long=True, is_release=False, docs=False)
    assert not (cp_20.flags & SubaruFlags.ENGINE_25)
    assert cp_25.flags & SubaruFlags.ENGINE_25
    assert long_tune(cp_20.carFingerprint, cp_20.flags) == long_tune(car)
    assert long_tune(cp_25.carFingerprint, cp_25.flags) != long_tune(car)

  def test_ascent_long_tables(self):
    ascent, crosstrek = long_tune("SUBARU_ASCENT"), long_tune("SUBARU_IMPREZA_2020")
    measured = {"THROTTLE_HOLD_BP", "THROTTLE_HOLD_V", "RPM_HOLD_BP", "RPM_HOLD_V", "THROTTLE_GAIN_BP", "THROTTLE_GAIN_V",
                "THROTTLE_STEP_BP", "THROTTLE_STEP_V", "RPM_GAIN_UP_BP", "RPM_GAIN_UP_V", "THR_DECEL_V",
                "THROTTLE_MAX_BP", "THROTTLE_MAX_V"}
    for key in measured:
      assert ascent[key] != crosstrek[key], key
    CP = interfaces["SUBARU_ASCENT"].get_params("SUBARU_ASCENT", dict.fromkeys(range(7), {}), [], alpha_long=True, is_release=False, docs=False)
    assert CP.safetyConfigs[0].safetyParam == SubaruSafetyFlags.LONG | SubaruSafetyFlags.ASCENT
    assert CarControllerParams(CP).THROTTLE_MAX == 5000
    p = CarControllerParams(CP)
    assert (p.BRAKE_MAX, max(p.BRAKE_LOOKUP_V)) == (700, 700) and CarControllerParams.BRAKE_MAX == 600
    # the shared line to 435 counts, then weaker: 592 counts for the -2.9 m/s^2 the car made at them
    shared = np.interp(-2.25, CarControllerParams.BRAKE_LOOKUP_BP, CarControllerParams.BRAKE_LOOKUP_V)
    assert abs(np.interp(-2.25, p.BRAKE_LOOKUP_BP, p.BRAKE_LOOKUP_V) - shared) < 60
    assert abs(np.interp(-2.93, p.BRAKE_LOOKUP_BP, p.BRAKE_LOOKUP_V) - 592) < 15
    for key in set(crosstrek) - measured:
      assert ascent[key] == crosstrek[key], key
    for key in ("THROTTLE_HOLD", "RPM_HOLD", "THROTTLE_GAIN", "THROTTLE_STEP", "RPM_GAIN_UP", "THR_DECEL"):
      assert len(ascent[key + "_BP"]) == len(ascent[key + "_V"]) and ascent[key + "_BP"] == sorted(ascent[key + "_BP"]), key

  def test_forester_2022_long_tables(self):
    forester_2022, forester = long_tune("SUBARU_FORESTER_2022"), long_tune("SUBARU_FORESTER")
    measured = {"THROTTLE_HOLD_V", "RPM_HOLD_V", "THROTTLE_GAIN_V", "RPM_GAIN_UP_V", "THR_DECEL_V"}
    for key in measured:
      assert forester_2022[key] != forester[key], key
      assert len(forester_2022[key]) == len(forester[key]), key
    for key in set(forester) - measured:
      assert forester_2022[key] == forester[key], key

  def test_pid_accel_limits(self):
    for car in LONG_TUNE:
      ci = self._interface(car, True)
      assert ci.get_pid_accel_limits(ci.CP, 10.0, 20.0) == (CarControllerParams.ACCEL_MIN, long_tune(car)["ACCEL_MAX"]), car

  def test_zero_accel_hold(self):
    v_ego = 25.0
    for car in LONG_TUNE:
      ci = self._interface(car, True)
      assert ci.CP.openpilotLongitudinalControl, car
      ci.update([(0, [])])
      ci.CS.out.vEgo = v_ego
      CC = structs.CarControl(enabled=True, longActive=True).as_reader()
      thr = rpm = None
      preglobal = bool(ci.CP.flags & SubaruFlags.PREGLOBAL)
      es_distance, es_status = (0x161, 0x162) if preglobal else (0x221, 0x222)
      for _ in range(20):
        _, sends = ci.apply(CC, 0)
        for addr, dat, _ in sends:
          if addr == es_distance:
            thr = int.from_bytes(dat[0:2] if preglobal else dat[2:4], "little") & 0x1FFF
          if addr == es_status:
            rpm = int.from_bytes(dat[2:4], "little") & 0x1FFF
      tune = long_tune(car)
      assert thr == int(round(np.interp(v_ego, tune["THROTTLE_HOLD_BP"], tune["THROTTLE_HOLD_V"]))), (car, thr)
      assert rpm == int(round(np.interp(v_ego, tune["RPM_HOLD_BP"], tune["RPM_HOLD_V"]))), (car, rpm)


class TestSubaruPreglobalCameraFrames(unittest.TestCase):
  """Frames a 2019 Outback's camera sent, rebuilt from their parsed values by the builders that replace them."""

  ES_BRAKE = ("0000000000000404", "0000800000000282", "0500c000000003c8", "fa01d000000002cd")
  ES_DISTANCE = ("1a2780ff000000c0", "282391ff0050002b", "d73081ff003000b7", "2823e39b00400009")
  ES_STATUS = ("0000000004000400", "00037f0489000300", "0002de05e7000200")
  BRAKE_TYPE = ("0005c00f4023df", "8005c00f142788", "8005e00f6427b7", "0005e00f006773", "8005c00f506324")
  THROTTLE = ("0041f003100b16a0", "0042f703100b1620", "0040f30514141da0", "1344f503100b17a0", "2148fd0310211720")

  def setUp(self):
    dbc = DBC["SUBARU_OUTBACK_PREGLOBAL_2018"][Bus.pt]
    self.packer = CANPacker(dbc)
    self.parser = CANParser(dbc, [("ES_Brake", 20), ("ES_Distance", 20), ("ES_Status", 20), ("Brake_Type", 50), ("Throttle", 100)], 2)

  def _parsed(self, name, addr, frame):
    self.parser.update([(0, [CanData(addr, bytes.fromhex(frame), 2)])])
    return self.parser.vl[name]

  def test_preglobal_frame_builders(self):
    for frame in self.ES_BRAKE:
      v = self._parsed("ES_Brake", 0x160, frame)
      sent = subarucan.create_preglobal_es_brake(self.packer, v, bool(v["Cruise_Activated"]), int(v["Brake_Pressure"]), bool(v["Cruise_Brake_Lights"]))
      assert sent[1].hex() == frame
    for frame in self.ES_DISTANCE:
      v = self._parsed("ES_Distance", 0x161, frame)
      sent = subarucan.create_preglobal_es_distance(self.packer, v["Cruise_Button"], v, True, bool(v["Cruise_Brake_Active"]), int(v["Cruise_Throttle"]))
      assert sent[1].hex() == frame
    for frame in self.ES_STATUS:
      v = self._parsed("ES_Status", 0x162, frame)
      sent = subarucan.create_preglobal_es_status(self.packer, v, bool(v["Cruise_Activated"]), bool(v["Brake"]), int(v["Cruise_RPM"]))
      assert sent[1].hex() == frame

  def test_preglobal_brake_type_copy(self):
    lamps_seen = set()
    for frame in self.BRAKE_TYPE:
      v = self._parsed("Brake_Type", 0xD3, frame)
      lamps_seen.add(int(v["Brake_Light"]))
      for cam_braking in (0, 1):
        for cam_lamps in (0, 1):
          sent = subarucan.create_preglobal_brake_type(self.packer, v, cam_braking, cam_lamps)
          want = bytearray.fromhex(frame)
          if cam_braking != v["Brake_Cruise_On"]:
            want[5] ^= 0x04
            want[0] ^= 0x80  # the parity bit
          # the camera's lamps light the copy's; the car's own lit lamps are never put out
          if cam_lamps and not v["Brake_Light"]:
            want[2] ^= 0x20
            want[0] ^= 0x80
          assert (sent[0], sent[1].hex(), sent[2]) == (0xD3, want.hex(), 2), (frame, cam_braking, cam_lamps)
    assert lamps_seen == {0, 1}

  def test_preglobal_throttle_copy(self):
    for frame in self.THROTTLE:
      v = self._parsed("Throttle", 0x140, frame)
      assert subarucan.create_preglobal_throttle(self.packer, v, 0) == (0x140, bytes.fromhex(frame), 2)
      tapped = subarucan.create_preglobal_throttle(self.packer, v, 5)[1]
      assert tapped[0] == (bytes.fromhex(frame)[0] or 5) and tapped[1:7] == bytes.fromhex(frame)[1:7]
      assert int.from_bytes(tapped, "little").bit_count() % 2 == 1


class TestSubaruPreglobalBrakeEcho(unittest.TestCase):
  def test_preglobal_brake_echo_relay(self):
    car = "SUBARU_OUTBACK_PREGLOBAL_2018"
    CI = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CI.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    ci = CI(CP)
    packer = CANPacker(DBC[car][Bus.pt])
    counter, throttle_counter, now = 177, 9, 0
    for cam_braking, accel in ((0, -2.0), (1, 0.5)):
      relayed, throttles = [], []
      for step in range(120):
        # the car sends Brake_Type at 50 Hz, so a control frame carries none, one or two
        # the car's cruise is on: with it off, the camera's brake would be its pre-collision pre-charge
        frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Cruise_Brake_Active": cam_braking, "Brake_Pressure": 100 * cam_braking,
                                                               "Cruise_Brake_Lights": cam_braking})),
                  CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": 1}))]
        for _ in range((0, 1, 1, 2)[step % 4]):
          counter = (counter + 1) % 256
          frames.append(CanData(*packer.make_can_msg("Brake_Type", 0, {"Signal2": 5, "Brake_Cruise_On": 1 - cam_braking, "COUNTER": counter})))
        for _ in range((1, 0, 2, 1)[step % 4]):  # Throttle at 100 Hz
          throttle_counter = (throttle_counter + 1) % 16
          frames.append(CanData(*packer.make_can_msg("Throttle", 0, {"Throttle_Cruise": 16, "COUNTER": throttle_counter})))
        now += 10_000_000
        ci.update([(now, frames)])
        ci.CS.out.vEgo = 15.0
        CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=accel)).as_reader()
        for _ in range(2):  # a second apply on the same car state relays nothing twice
          _, sends = ci.apply(CC, 0)
          relayed += [dat for addr, dat, bus in sends if addr == 0xD3 and bus == 2]
          throttles += [dat for addr, dat, bus in sends if addr == 0x140 and bus == 2]
      first = relayed[0][6]
      assert [dat[6] for dat in relayed] == [(first + i) % 256 for i in range(len(relayed))], [dat[6] for dat in relayed][:12]
      assert len(relayed) >= 118, len(relayed)
      assert all((dat[5] >> 2) & 1 == cam_braking and dat[1] == 5 and len(dat) == 7 for dat in relayed), (cam_braking, accel)
      # its lamps, the car's own being off here
      assert all((dat[2] >> 5) & 1 == cam_braking for dat in relayed), (cam_braking, accel)
      assert all(int.from_bytes(dat, "little").bit_count() % 2 == 1 for dat in relayed + throttles), (cam_braking, accel)
      first = throttles[0][1] & 0xF
      assert [dat[1] & 0xF for dat in throttles] == [(first + i) % 16 for i in range(len(throttles))]
      assert len(throttles) >= 118 and all(dat[4] == 16 for dat in throttles), len(throttles)
      # stopped on the camera's hold with openpilot asking to go: the gas tap, and never without the hold
      assert {dat[0] for dat in throttles} == ({0, 5} if cam_braking else {0}), (cam_braking, accel)


class TestSubaruPreglobalPreCollision(unittest.TestCase):
  """ES_Brake frames from a 2019 Outback's four pre-collision brakes, cruise off (stock, 20 Hz)."""
  PRECHARGE = "1400c000000007db"   # pressure 20, Cruise_Brake_Active
  WARNING = "1400c108000000dd"     # the same with both warning bits
  BRAKING = "ef03990800000497"     # pressure 1007, the braking stage, lamps, warning
  FULL = "57049d0a00000002"        # pressure 1111 with the two top-stage bits

  def test_preglobal_aeb_stages(self):
    car = "SUBARU_OUTBACK_PREGLOBAL_2018"
    CI = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CI.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    ci = CI(CP)
    now = 0
    for frame, fcw, aeb in ((self.PRECHARGE, False, False), (self.WARNING, True, False), (self.BRAKING, True, True), (self.FULL, True, True)):
      now += 10_000_000
      ci.update([(now, [CanData(0x160, bytes.fromhex(frame), 2)])])
      assert (ci.CS.out.stockFcw, ci.CS.out.stockAeb) == (fcw, aeb), frame
      v = ci.CS.es_brake_msg
      assert bool(v["PCB_Full"]) == bool(v["PCB_Full_2"]) == (frame == self.FULL), frame


class TestSubaruPreglobalCameraAccBrake(unittest.TestCase):
  def _interface(self):
    car = "SUBARU_OUTBACK_PREGLOBAL_2018"
    fingerprints = dict.fromkeys(range(7), {})
    fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.engine, fwVersion=b'\xc4"@0\x07')]
    CP = interfaces[car].get_params(car, fingerprints, fw, alpha_long=True, is_release=False, docs=False)
    dbc = DBC[car][Bus.pt]
    return interfaces[car](CP), CANPacker(dbc), CANParser(dbc, [("ES_Brake", 20), ("ES_Distance", 20)], 0)

  def _drive(self, ci, packer, parser, pressure, active, accel=0.0, steps=10, v_ego=15.0):
    frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Brake_Pressure": pressure, "Cruise_Brake_Active": active,
                                                           "Cruise_Brake_Lights": int(pressure > 100)})),
              CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": 1}))]
    ci.update([(0, frames)])
    ci.CS.out.vEgo = v_ego
    ci.CS.out.standstill = v_ego == 0.0
    CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=accel)).as_reader()
    sent = []
    for _ in range(steps):
      _, sends = ci.apply(CC, 0)
      sent += [CanData(addr, dat, 0) for addr, dat, bus in sends if addr in (0x160, 0x161) and bus == 0]
    parser.update([(0, sent)])
    return int(parser.vl["ES_Brake"]["Brake_Pressure"]), int(parser.vl["ES_Distance"]["Cruise_Throttle"])

  def test_camera_acc_brake_ignored(self):
    ci, packer, parser = self._interface()
    self._drive(ci, packer, parser, 0, 0)
    _, throttle = self._drive(ci, packer, parser, 0, 0, accel=0.5, steps=100)
    assert throttle > CarControllerParams.THROTTLE_INACTIVE
    for cam in (20, 150, 858):
      assert self._drive(ci, packer, parser, cam, 1, accel=0.5) == (0, throttle), cam
    ours, _ = self._drive(ci, packer, parser, 0, 0, accel=-1.5, steps=300)
    assert ours > 0
    assert self._drive(ci, packer, parser, ours // 2, 1, accel=-1.5)[0] == ours
    assert self._drive(ci, packer, parser, ours * 2, 1, accel=-1.5)[0] == ours

  def test_low_speed_cancel_mask(self):
    ci, packer, _ = self._interface()
    counter = itertools.count()
    for enabled, long_active in ((True, True), (True, False), (False, False)):
      for cam_signal2 in range(4):
        for _ in range(2):
          frames = [CanData(*packer.make_can_msg("ES_Distance", 2, {"Signal2": cam_signal2, "COUNTER": next(counter) % 8})),
                    CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": int(enabled)}))]
          ci.update([(0, frames)])
        ci.CS.out.vEgo, ci.CS.out.standstill = 4.0, False
        CC = structs.CarControl(enabled=enabled, longActive=long_active).as_reader()
        sent = []
        for _ in range(10):
          _, sends = ci.apply(CC, 0)
          sent += [dat for addr, dat, bus in sends if addr == 0x161 and bus == 0]
        dat = sent[-1]
        want = cam_signal2 & 1 if enabled else cam_signal2
        assert (dat[2] >> 1) & 0x7 == want, (enabled, long_active, cam_signal2)

  def test_pcb_warning_throttle(self):
    ci, packer, parser = self._interface()
    self._drive(ci, packer, parser, 0, 0)
    _, throttle = self._drive(ci, packer, parser, 0, 0, accel=0.5, steps=100)
    frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Brake_Pressure": 0, "Cruise_Brake_Active": 1, "PCB_Warning": 1})),
              CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": 1}))]
    ci.update([(0, frames)])
    assert ci.CS.out.stockFcw
    ci.CS.out.vEgo, ci.CS.out.standstill = 15.0, False
    CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=0.5)).as_reader()
    sent = []
    for _ in range(10):
      _, sends = ci.apply(CC, 0)
      sent += [CanData(addr, dat, 0) for addr, dat, bus in sends if addr in (0x160, 0x161) and bus == 0]
    parser.update([(0, sent)])
    assert int(parser.vl["ES_Distance"]["Cruise_Throttle"]) == throttle > CarControllerParams.THROTTLE_INACTIVE


class TestSubaruOutbackEngines(unittest.TestCase):
  def _params(self, engine_fw, car="SUBARU_OUTBACK_PREGLOBAL_2018"):
    fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.engine, fwVersion=engine_fw)]
    return interfaces[car].get_params(car, dict.fromkeys(range(7), {}), fw, alpha_long=True, is_release=False, docs=False)

  def test_h6_tune_selection(self):
    for car, fw in (("SUBARU_OUTBACK_PREGLOBAL_2018", OUTBACK_H6_ENGINE_FW[0]),
                    ("SUBARU_OUTBACK_PREGLOBAL", OUTBACK_H6_ENGINE_FW[1])):
      h6 = self._params(fw, car)
      assert h6.flags & SubaruFlags.ENGINE_H6, car
      assert h6.openpilotLongitudinalControl and not h6.dashcamOnly, car
      assert h6.safetyConfigs[0].safetyParam & SubaruSafetyFlags.PREGLOBAL_ENGINE_H6, car
      assert long_tune(h6.carFingerprint, h6.flags)["THROTTLE_GAIN_V"][-1] == 2400, car
      assert CarControllerParams(h6).THROTTLE_MAX == 4590, car
    for car, fw in (("SUBARU_OUTBACK_PREGLOBAL_2018", b'\xc4"@0\x07'),
                    ("SUBARU_OUTBACK_PREGLOBAL", b'\xb4"@p\x07')):
      other = self._params(fw, car)
      assert not (other.safetyConfigs[0].safetyParam & SubaruSafetyFlags.PREGLOBAL_ENGINE_H6), car
      assert CarControllerParams(other).THROTTLE_MAX == CarControllerParams.THROTTLE_MAX
    # the 2015-17 2.5i keeps the Forester's tune; the 2018-19 2.5i's is test_outback_25_tune
    other = self._params(b'\xb4"@p\x07', "SUBARU_OUTBACK_PREGLOBAL")
    assert long_tune(other.carFingerprint, other.flags) == long_tune("SUBARU_FORESTER")

  def test_outback_25_tune(self):
    other = self._params(b'\xc4"@0\x07', "SUBARU_OUTBACK_PREGLOBAL_2018")
    outback, forester = long_tune(other.carFingerprint, other.flags), long_tune("SUBARU_FORESTER")
    measured = {"THR_DECEL_V", "THROTTLE_GAIN_V", "THROTTLE_HOLD_V"}
    floor = {"THROTTLE_DECEL_FLOOR_BP", "THROTTLE_DECEL_FLOOR_V"}
    for key in measured:
      assert outback[key] != forester[key], key
      assert len(outback[key]) == len(forester[key]), key
    for key in set(forester) - measured - floor:
      assert outback[key] == forester[key], key
    for v in (9.0, 12.0, 16.0, 20.0, 24.0, 28.0):
      floor_at = np.interp(v, outback["THROTTLE_DECEL_FLOOR_BP"], outback["THROTTLE_DECEL_FLOOR_V"])
      assert abs(floor_at + np.interp(v, outback["THR_DECEL_BP"], outback["THR_DECEL_V"])) < 1e-6, v
    for v in (2.0, 5.0, 8.0):
      assert np.interp(v, outback["THROTTLE_DECEL_FLOOR_BP"], outback["THROTTLE_DECEL_FLOOR_V"]) == \
             np.interp(v, forester["THROTTLE_DECEL_FLOOR_BP"], forester["THROTTLE_DECEL_FLOOR_V"]), v
    for v in (3.0, 5.0, 9.0, 16.0, 24.0):
      assert np.interp(v, outback["THR_DECEL_BP"], outback["THR_DECEL_V"]) > np.interp(v, forester["THR_DECEL_BP"], forester["THR_DECEL_V"]), v
    hold = outback["THROTTLE_HOLD_V"]
    assert hold[:4] == forester["THROTTLE_HOLD_V"][:4]
    assert all(o < f for o, f in zip(hold[4:], forester["THROTTLE_HOLD_V"][4:], strict=True))
    assert hold == sorted(hold) and min(hold) == CarControllerParams.THROTTLE_INACTIVE
    assert (outback["THROTTLE_MAX_BP"], outback["THROTTLE_MAX_V"]) == (forester["THROTTLE_MAX_BP"], forester["THROTTLE_MAX_V"])

  def test_outback_25_brake_sizing(self):
    car = "SUBARU_OUTBACK_PREGLOBAL_2018"
    CP = self._params(b'\xc4"@0\x07', car)
    ci = interfaces[car](CP)
    ci.update([(0, [])])
    ci.CS.out.vEgo = 6.0
    CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=-1.35)).as_reader()
    brake = None
    for _ in range(200):
      _, sends = ci.apply(CC, 0)
      for addr, dat, bus in sends:
        if addr == 0x160 and bus == 0:
          brake = int.from_bytes(dat[0:2], "little")
    assert brake is not None
    assert abs(brake - 187) <= 10, brake

  def test_outback_25_throttle_floor(self):
    car = "SUBARU_OUTBACK_PREGLOBAL_2018"
    CP = self._params(b'\xc4"@0\x07')
    braked = 0
    for v in (10.0, 15.0, 19.0, 24.0):
      for accel in (-0.2, -0.35, -0.45, -0.55, -0.7, -1.0):
        ci = interfaces[car](CP)
        ci.update([(0, [])])
        ci.CS.out.vEgo = v
        parser = CANParser(DBC[car][Bus.pt], [("ES_Brake", 20), ("ES_Distance", 20)], 0)
        CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=accel)).as_reader()
        sent = []
        for _ in range(200):
          _, sends = ci.apply(CC, 0)
          sent += [CanData(addr, dat, 0) for addr, dat, bus in sends if addr in (0x160, 0x161) and bus == 0]
        parser.update([(0, sent[:-2])])
        parser.update([(0, sent[-2:])])
        brake, throttle = int(parser.vl["ES_Brake"]["Brake_Pressure"]), int(parser.vl["ES_Distance"]["Cruise_Throttle"])
        braked += brake > 0
        if brake > 0:
          assert throttle == CarControllerParams.THROTTLE_MIN, (v, accel, brake, throttle)
    assert braked >= 8, braked


class TestSubaruThrottleShapes(unittest.TestCase):
  """Stock steps its throttle when it starts accelerating, and closes it entirely for a small
  deceleration rather than part-closing it and braking for the rest."""

  def _interface(self):
    car = "SUBARU_FORESTER"
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ES_Brake", 20), ("ES_Distance", 20)], 0)
    return CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt]), parser

  def _drive(self, ci, packer, parser, v, accel, steps=80):
    frames = [CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_Activated": 1}))]
    ci.update([(0, frames)])
    ci.CS.out.vEgo = v
    CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=accel)).as_reader()
    sent = []
    for _ in range(steps):
      _, sends = ci.apply(CC, 0)
      sent += [CanData(addr, dat, 0) for addr, dat, bus in sends if addr in (0x220, 0x221) and bus == 0]
    parser.update([(0, sent)])
    return int(parser.vl["ES_Distance"]["Cruise_Throttle"]), int(parser.vl["ES_Brake"]["Brake_Pressure"])

  def test_launch_step_gain(self):
    ci, packer, parser = self._interface()
    tune = long_tune("SUBARU_FORESTER")
    v = 4.0
    hold = np.interp(v, tune["THROTTLE_HOLD_BP"], tune["THROTTLE_HOLD_V"])
    gain = np.interp(v, tune["THROTTLE_GAIN_BP"], tune["THROTTLE_GAIN_V"])
    step = np.interp(v, tune["THROTTLE_STEP_BP"], tune["THROTTLE_STEP_V"])
    self._drive(ci, packer, parser, v, 0.0)
    assert self._drive(ci, packer, parser, v, 1.0)[0] == int(round(hold + step + 1.0 * gain))
    # the step comes in with the request, so a small one gets a share of it
    assert self._drive(ci, packer, parser, v, 0.1)[0] == int(round(hold + step / 3 + 0.1 * gain))
    assert self._drive(ci, packer, parser, v, 0.0)[0] == int(round(hold))

  def test_small_decel_coast(self):
    ci, packer, parser = self._interface()
    tune = long_tune("SUBARU_FORESTER")
    v = 20.0
    hold = np.interp(v, tune["THROTTLE_HOLD_BP"], tune["THROTTLE_HOLD_V"])
    self._drive(ci, packer, parser, v, 0.0)
    thr, brake = self._drive(ci, packer, parser, v, -0.5)
    assert thr == int(round(hold - 0.5 / 0.7 * (hold - CarControllerParams.THROTTLE_MIN)))
    assert brake == 0
    assert self._drive(ci, packer, parser, v, -0.7)[0] == CarControllerParams.THROTTLE_MIN
    # below 8 m/s any deceleration at all closes it, as stock does
    assert self._drive(ci, packer, parser, 6.0, -0.2)[0] == CarControllerParams.THROTTLE_MIN

  def test_planner_floor_full_brake(self):
    ci, packer, parser = self._interface()
    v = 20.0
    self._drive(ci, packer, parser, v, 0.0)
    thr, brake = self._drive(ci, packer, parser, v, -3.0, steps=400)
    assert thr == CarControllerParams.THROTTLE_MIN
    assert 0 < brake < CarControllerParams.BRAKE_MAX
    assert self._drive(ci, packer, parser, v, CarControllerParams.ACCEL_MIN, steps=400)[1] == CarControllerParams.BRAKE_MAX


class TestSubaruAngleLimits(unittest.TestCase):
  def setUp(self):
    cp = get_safety_CP()
    self.limits = CarControllerParams(cp)
    self.vm = VehicleModel(cp)

  def make_angle_controller(self, speed, platform=CAR.SUBARU_CROSSTREK_2025):
    cp = CarInterface.get_non_essential_params(platform)
    ci = CarInterface(cp)
    ci.update([])
    ci.CS.out = structs.CarState(vEgo=speed, vEgoRaw=speed)
    return ci

  def test_outback_and_ascent_angle_rate(self):
    for platform in (CAR.SUBARU_OUTBACK_2023, CAR.SUBARU_ASCENT_2023):
      with self.subTest(platform=platform):
        ci = self.make_angle_controller(3.0, platform)
        cc = structs.CarControl(latActive=True)
        cc.actuators.steeringAngleDeg = 90.0
        angles = [ci.CC.update(cc.as_reader(), ci.CS, 0)[0].steeringAngleDeg for _ in range(400)]
        self.assertAlmostEqual(max(np.diff(angles[::2])), 1.0, places=3)

  def test_angle_filter_speed_schedule(self):
    for speed, tau in ((0.0, 0.3), (5.0, 0.3), (7.5, 0.2), (10.0, 0.1), (15.0, 0.05), (20.0, 0.0), (25.0, 0.0)):
      with self.subTest(speed=speed):
        ci = self.make_angle_controller(speed)
        ci.CC.lat_active_last = True  # skip the inactive frame sent after engaging
        cc = structs.CarControl(latActive=True)
        cc.actuators.steeringAngleDeg = 0.1
        actuators, _ = ci.CC.update(cc.as_reader(), ci.CS, 0)
        self.assertAlmostEqual(actuators.steeringAngleDeg, 0.1 * 0.01 / (tau + 0.01))

  def test_lateral_accel_limit(self):
    commanded_accel = 6.0  # m/s^2
    for speed in np.arange(2.0, 40.5, 0.5).tolist():
      for sign in (1, -1):
        with self.subTest(kmh=round(speed * 3.6), turn="left" if sign > 0 else "right"):
          ci = self.make_angle_controller(speed)
          vm_car = VehicleModel(ci.CP)
          requested = sign * math.degrees(vm_car.get_steer_from_curvature(commanded_accel / speed ** 2, speed, 0.0))

          cc = structs.CarControl(latActive=True)
          cc.actuators.steeringAngleDeg = requested

          worst = 0.0
          for _ in range(600):
            actuators, _ = ci.CC.update(cc.as_reader(), ci.CS, 0)
            curvature = self.vm.calc_curvature(math.radians(actuators.steeringAngleDeg), speed, 0.0)
            worst = max(worst, abs(curvature) * speed ** 2)

          self.assertLessEqual(worst, MAX_LATERAL_ACCEL + 1e-3)

class TestSubaruCruiseState(unittest.TestCase):
  def test_angle_cruise_uses_es_status(self):
    for platform in CAR:
      if not platform.config.flags & SubaruFlags.LKAS_ANGLE:
        continue
      cp = CarInterface.get_non_essential_params(platform)
      cs = CarState(cp)
      parsers = cs.get_can_parsers(cp)
      cruise_parser = parsers[Bus.alt if cp.flags & SubaruFlags.GLOBAL_GEN2 else Bus.cam]
      brake_parser = parsers[Bus.alt if cp.flags & SubaruFlags.GLOBAL_GEN2 else Bus.pt]
      for brake_pressed, status, brake_status in itertools.product((False, True), repeat=3):
        with self.subTest(platform=platform, brake=brake_pressed, status=status, es_brake=brake_status):
          brake_parser.vl["Brake_Status"]["Brake"] = brake_pressed
          cruise_parser.vl["ES_Status"]["Cruise_Activated"] = status
          cruise_parser.vl["ES_Brake"]["Cruise_Activated"] = brake_status
          self.assertEqual(cs.update(parsers).cruiseState.enabled, status)


class TestSubaruDistanceButton(unittest.TestCase):
  def test_distance_button_step(self):
    for platform in (CAR.SUBARU_FORESTER, CAR.SUBARU_FORESTER_2022, CAR.SUBARU_OUTBACK_PREGLOBAL_2018):
      with self.subTest(platform=platform):
        cp = CarInterface.get_non_essential_params(platform)
        cs = CarState(cp)
        parsers = cs.get_can_parsers(cp)
        presses = []
        for bars in (0, 2, 2, 3, 2, 0, 2):
          parsers[Bus.cam].vl["ES_DashStatus"]["Cruise_Distance"] = bars
          presses.append([(be.type, be.pressed) for be in cs.update(parsers).buttonEvents])
        step = [(ButtonType.gapAdjustCruise, True), (ButtonType.gapAdjustCruise, False)]
        self.assertEqual(presses, [[], [], [], step, step, [], []])


class TestSubaruSteerRateFaultAvoidance(unittest.TestCase):
  def _request_bits(self, deg_per_s, seconds=1.0):
    """LKAS_Request of each ES_LKAS frame while the wheel turns at a steady rate with lateral active."""
    CarInterface = interfaces["SUBARU_FORESTER"]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params("SUBARU_FORESTER", fingerprints, [], alpha_long=False, is_release=False, docs=False)
    ci, packer = CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])
    CC = structs.CarControl(latActive=True)
    CC.actuators.torque = 0.2
    bits = []
    for frame in range(round(seconds / DT_CTRL)):
      angle = deg_per_s * frame * DT_CTRL
      frames = [packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": angle}),
                packer.make_can_msg("Steering_Torque", 0, {"Steering_Angle": angle})]
      ci.update([(frame * 10_000_000, [CanData(*f) for f in frames])])
      _, can_sends = ci.apply(CC.as_reader(), frame * 10_000_000)
      bits += [bool(dat[3] & 0x20) for address, dat, _ in can_sends if address == 0x122]
    return bits

  def test_steer_rate_cut(self):
    # 21 deg/s is under MAX_STEER_RATE, and the EPS warns at 20 deg within a second of unbroken request
    bits = self._request_bits(21)
    cut = bits.index(False)
    assert 21 * cut * DT_CTRL * 2 < 20  # ES_LKAS goes out every second frame
    assert all(bits[:cut])

  def test_slow_wheel_no_cut(self):
    assert all(self._request_bits(10, seconds=3.0))


class TestSubaruEsDistanceSafetyFields(unittest.TestCase):
  def test_global_cruise_epb_clear(self):
    from opendbc.car.subaru.subarucan import create_es_distance
    packer = CANPacker("subaru_global_2017_generated")
    parser = CANParser("subaru_global_2017_generated", [("ES_Distance", 20)], 0)
    src = {s: 0 for s in ["CHECKSUM", "Signal1", "Cruise_Fault", "Cruise_Throttle", "Signal2", "Car_Follow",
                          "Low_Speed_Follow", "Cruise_Soft_Disable", "Signal7", "Cruise_Brake_Active",
                          "Distance_Swap", "Cruise_EPB", "Signal4", "Close_Distance", "Signal5",
                          "Cruise_Cancel", "Cruise_Set", "Cruise_Resume", "Signal6"]}
    src["Cruise_EPB"] = 1
    src["Cruise_Fault"] = 1
    addr, dat, _ = create_es_distance(packer, 0, src, 0, False, long_enabled=True, brake_cmd=False, cruise_throttle=1818)
    parser.update([(0, [CanData(addr, dat, 0)])])
    self.assertEqual(parser.vl["ES_Distance"]["Cruise_EPB"], 0)
    self.assertEqual(parser.vl["ES_Distance"]["Cruise_Fault"], 0)

  def test_preglobal_cruise_fault_clear(self):
    from opendbc.car.subaru.subarucan import create_preglobal_es_distance
    packer = CANPacker("subaru_outback_2015_generated")
    parser = CANParser("subaru_outback_2015_generated", [("ES_Distance", 20)], 0)
    src = {s: 0 for s in ["Cruise_Throttle", "Signal1", "Car_Follow", "Signal2", "Cruise_Brake_Active",
                          "Distance_Swap", "Standstill", "Signal3", "Close_Distance", "Signal4",
                          "Standstill_2", "Cruise_Fault", "Signal5", "COUNTER", "Signal6", "Cruise_Button", "Signal7"]}
    src["Cruise_Fault"] = 1
    addr, dat, _ = create_preglobal_es_distance(packer, 0, src, long_enabled=True, brake_cmd=False, cruise_throttle=1818)
    parser.update([(0, [CanData(addr, dat, 0)])])
    self.assertEqual(parser.vl["ES_Distance"]["Cruise_Fault"], 0)

  def test_preglobal_es_distance_signal1(self):
    from opendbc.car.subaru.subarucan import create_preglobal_es_distance
    packer = CANPacker("subaru_outback_2015_generated")
    parser = CANParser("subaru_outback_2015_generated", [("ES_Distance", 20)], 0)
    src = {s: 0 for s in ["Cruise_Throttle", "Signal1", "Car_Follow", "Signal2", "Cruise_Brake_Active",
                          "Distance_Swap", "Standstill", "Signal3", "Close_Distance", "Signal4",
                          "Standstill_2", "Cruise_Fault", "Signal5", "COUNTER", "Signal6", "Cruise_Button", "Signal7"]}
    for long_enabled in (False, True):
      for cam_signal1 in range(8):
        src["Signal1"] = cam_signal1
        addr, dat, _ = create_preglobal_es_distance(packer, 0, src, long_enabled=long_enabled, brake_cmd=False, cruise_throttle=808)
        parser.update([(0, [CanData(addr, dat, 0)])])
        self.assertEqual(parser.vl["ES_Distance"]["Signal1"], 1 if long_enabled else cam_signal1, (long_enabled, cam_signal1))
        self.assertEqual(dat[1] >> 5, 1 if long_enabled else cam_signal1)

  def test_preglobal_es_distance_signal2(self):
    from opendbc.car.subaru.subarucan import create_preglobal_es_distance
    packer = CANPacker("subaru_outback_2015_generated")
    parser = CANParser("subaru_outback_2015_generated", [("ES_Distance", 20)], 0)
    src = {s: 0 for s in ["Cruise_Throttle", "Signal1", "Car_Follow", "Signal2", "Cruise_Brake_Active",
                          "Distance_Swap", "Standstill", "Signal3", "Close_Distance", "Signal4",
                          "Standstill_2", "Cruise_Fault", "Signal5", "COUNTER", "Signal6", "Cruise_Button", "Signal7"]}
    for long_enabled in (False, True):
      for engaged in (False, True):
        for cam_signal2 in range(8):
          src["Signal2"] = cam_signal2
          addr, dat, _ = create_preglobal_es_distance(packer, 0, src, long_enabled=long_enabled, cruise_throttle=808, engaged=engaged)
          parser.update([(0, [CanData(addr, dat, 0)])])
          want = cam_signal2 & 1 if (long_enabled and engaged) else cam_signal2
          self.assertEqual(parser.vl["ES_Distance"]["Signal2"], want, (long_enabled, engaged, cam_signal2))

class TestSubaruGear(unittest.TestCase):
  PARK, REVERSE, NEUTRAL, DRIVE = 4, 3, 2, 121
  MANUAL_STEPS = [129 + 8 * step for step in range(1, 9)]

  def _gear_shifter(self, platform, raw_gear):
    CarInterface = interfaces[platform]
    CI = CarInterface(CarInterface.get_non_essential_params(platform))
    packer = CANPacker(DBC[platform][Bus.pt])
    CI.update([])
    addr, dat, bus = packer.make_can_msg("Transmission", 0, {"Gear": raw_gear})
    return CI.update([(0, [CanData(addr, dat, bus)])]).gearShifter

  def test_drive_and_manual_gears(self):
    GearShifter = structs.CarState.GearShifter
    for platform in CAR:
      if interfaces[platform].get_non_essential_params(platform).flags & (SubaruFlags.PREGLOBAL | SubaruFlags.HYBRID):
        continue
      for raw in (self.DRIVE, *self.MANUAL_STEPS):
        with self.subTest(platform=platform, raw=raw):
          self.assertEqual(self._gear_shifter(platform, raw), GearShifter.drive)

  def test_non_drive_gears(self):
    GearShifter = structs.CarState.GearShifter
    for gear, raw in ((GearShifter.park, self.PARK), (GearShifter.reverse, self.REVERSE),
                      (GearShifter.neutral, self.NEUTRAL), (GearShifter.unknown, 0), (GearShifter.unknown, 200)):
      with self.subTest(gear=gear, raw=raw):
        self.assertEqual(self._gear_shifter(CAR.SUBARU_OUTBACK, raw), gear)
