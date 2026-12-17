import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.carstate import HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_GATE_SPEED_KPH, HIGH_ANGLE_HANDS_ON_TORQUE, HIGH_ANGLE_RESTORE_DEG
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car import structs
from opendbc.car.subaru.values import DBC, LONG_TUNE, CarControllerParams, SubaruFlags, long_tune
from opendbc.safety import ALTERNATIVE_EXPERIENCE
import numpy as np


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruFlags(unittest.TestCase):
  def test_flags_are_distinct(self):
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

  def test_follows_the_eps_generation(self):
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

  def test_reads_the_vdc_angle(self):
    ci, packer = self._interface("SUBARU_FORESTER")
    cut = HIGH_ANGLE_CUT_DEG
    assert not self._step(ci, packer, cut - 5, eps_angle=cut + 20)
    assert self._step(ci, packer, cut + 5, eps_angle=cut - 20)

  def test_only_below_the_gate_speed(self):
    ci, packer = self._interface("SUBARU_FORESTER")
    cut, fast = HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_GATE_SPEED_KPH + 5
    for angle in (cut + 1, cut + 80):
      assert not self._step(ci, packer, angle, speed=fast), angle
    # a latch taken at parking speed releases as soon as the module's gate disarms
    assert self._step(ci, packer, cut + 40, speed=HIGH_ANGLE_GATE_SPEED_KPH - 5)
    assert not self._step(ci, packer, cut + 40, speed=fast)

  def test_real_warning_still_reported(self):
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

  def test_stock_aeb_stops_the_drive_and_keeps_the_dash_honest(self):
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

  def test_the_latch_stays_shut_under_disable_stock_aeb(self):
    ci, packer = self._interface()
    ci.CP.alternativeExperience = ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB
    self._drive(ci, packer, 0, 0, 0)
    hold = int(round(np.interp(25.0, long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_BP"], long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_V"])))
    for aeb_status in (8, 4, 12):
      assert self._drive(ci, packer, aeb_status, 300, 0)[1:] == (hold, 0, 0), aeb_status

  def test_the_collision_warning_takes_the_drive_away_too(self):
    # the camera brakes during its warning stage with AEB_Status still 0, and the panda forwards it
    ci, packer = self._interface()
    self._drive(ci, packer, 0, 0, 0)
    hold = int(round(np.interp(25.0, long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_BP"], long_tune("SUBARU_FORESTER")["THROTTLE_HOLD_V"])))
    for alert in (1, 2):
      assert self._drive(ci, packer, 0, 100, 0, lkas_alert=alert)[1:] == (808, 1, 0), alert
      assert self._drive(ci, packer, 0, 0, 0) == (False, hold, 0, 0), alert
    # pressure without the camera's active bit is not a command of any kind
    assert self._drive(ci, packer, 0, 346, 0)[1:] == (hold, 0, 0)

  def test_the_precharge_after_the_warning_takes_the_drive_away_too(self):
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

  def test_lamps_light_on_a_held_brake_while_slowing(self):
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

  def test_the_cluster_gets_the_cameras_temporary_stop_and_its_fault_whole(self):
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

  def test_camera_braking_harder_than_openpilot_is_mirrored(self):
    ci, packer, parser = self._interface()
    self._drive(ci, packer, parser, 0, 0)  # the parser drops the first frame after construction
    _, hold = self._drive(ci, packer, parser, 0, 0)
    assert hold > CarControllerParams.THROTTLE_MIN
    assert self._drive(ci, packer, parser, 346, 1) == (346, CarControllerParams.THROTTLE_MIN)
    assert self._drive(ci, packer, parser, 700, 1) == (CarControllerParams.BRAKE_MAX, CarControllerParams.THROTTLE_MIN)
    assert self._drive(ci, packer, parser, 0, 0) == (0, hold)

  def test_openpilot_braking_harder_keeps_its_own(self):
    ci, packer, parser = self._interface()
    self._drive(ci, packer, parser, 0, 0)
    # the controller ramps its own request in over many frames
    ours, _ = self._drive(ci, packer, parser, 0, 0, accel=-2.5, steps=300)
    assert ours > 100
    assert self._drive(ci, packer, parser, 100, 1, accel=-2.5, steps=300) == (ours, CarControllerParams.THROTTLE_MIN)

  def test_openpilot_pulls_away_from_the_cameras_standstill_hold(self):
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

  def test_the_cameras_soft_disable_rides_through_with_the_lamps_and_its_fault_does_not(self):
    ci, packer, parser = self._interface()
    self._distance(ci, packer, parser, 0)  # the parser drops the first frame after construction
    assert self._distance(ci, packer, parser, 0) == (0, 0)
    assert self._distance(ci, packer, parser, 1, lights=1) == (1, 0)
    assert self._distance(ci, packer, parser, 0, lights=1) == (0, 0)
    # without lamps the ECM keeps main whatever the bit says, and the camera raises it after
    # pull-aways and on throttle the car does not follow, so it stays zeroed as upstream has it
    assert self._distance(ci, packer, parser, 1, lights=0) == (0, 0)

  def test_a_stopped_or_faulted_camera_holds_the_bit_and_it_stays_zeroed(self):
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

  def _copies(self, ci, frames, addr, n, accel=0.0, v_ego=10.0, brake_last=None, throttle_last=None):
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

  def test_brake_status_copy_says_what_the_camera_commanded_and_keeps_the_pedal(self):
    ci, packer = self._interface()
    for cam_active, pedal in ((1, 0), (0, 1), (1, 1)):
      frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Cruise_Brake_Active": cam_active, "Brake_Pressure": 100 * cam_active})),
                CanData(*packer.make_can_msg("Brake_Status", 0, {"ES_Brake": 1 - cam_active, "Brake": pedal}))]
      copies = self._copies(ci, frames, 0x13c, 4)
      assert len(copies) == 2
      for d in copies:
        assert (d[7] >> 2) & 1 == cam_active, (cam_active, pedal)  # ES_Brake, bit 58
        assert (d[7] >> 6) & 1 == pedal, (cam_active, pedal)       # Brake, bit 62

  def test_throttle_copy_maps_the_camera_command_and_keeps_the_pedal(self):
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

  def test_throttle_copy_answers_as_each_cars_own_engine_does(self):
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

  def test_the_gas_tap_waits_until_openpilot_is_really_leaving(self):
    ci, packer = self._interface()
    # openpilot still on its own brake, or not yet asking for throttle: nothing to back a tap up
    assert all(p == (0, 0) for p in self._tap(ci, packer, brake_last=130, throttle_last=2000))
    assert all(p == (0, 0) for p in self._tap(ci, packer, brake_last=0, throttle_last=1818))
    # brake released and real throttle commanded: pedal and combined throttle go out together
    assert all(p == (5, 5) for p in self._tap(ci, packer, brake_last=0, throttle_last=2000))
    # not once the car is moving, and not when the camera is not holding
    assert all(p == (0, 0) for p in self._tap(ci, packer, brake_last=0, throttle_last=2000, v_ego=1.0))
    assert all(p == (0, 0) for p in self._tap(ci, packer, brake_last=0, throttle_last=2000, cam_brake=0))

  def test_the_gas_tap_goes_out_when_openpilot_pulls_away_from_the_cameras_hold(self):
    ci, packer = self._interface()
    frames = [CanData(*packer.make_can_msg("ES_Brake", 2, {"Cruise_Brake_Active": 1, "Brake_Pressure": 297})),
              CanData(*packer.make_can_msg("CruiseControl", 0, {"Cruise_Activated": 1})),
              CanData(*packer.make_can_msg("Throttle", 0, {"Throttle_Pedal": 0}))]
    copies = self._copies(ci, frames, 0x40, 50, accel=1.5, v_ego=0.0)
    assert (copies[-1][4], copies[-1][6]) == (5, 5)

  def test_the_drivers_own_pedal_always_wins(self):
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

  def test_acc_disengaged_beep_is_filtered_only_under_openpilot_long(self):
    assert set(self._alert(alpha_long=False)) == {26}
    assert set(self._alert(alpha_long=True)) == {0}


class TestSubaruLongHold(unittest.TestCase):
  def _interface(self, car, alpha_long):
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=alpha_long, is_release=False, docs=False)
    return CarInterface(CP)

  FORESTER_MEASURED = {"THROTTLE_HOLD_BP", "THROTTLE_HOLD_V", "RPM_HOLD_BP", "RPM_HOLD_V",
                       "THROTTLE_GAIN_BP", "THROTTLE_GAIN_V", "THROTTLE_STEP_BP", "THROTTLE_STEP_V", "ACCEL_MAX",
                       "RPM_GAIN_UP_BP", "RPM_GAIN_UP_V", "RPM_GAIN_DOWN", "THR_DECEL_V"}

  def test_forester_has_its_own_measured_tables(self):
    forester, crosstrek = long_tune("SUBARU_FORESTER"), long_tune("SUBARU_IMPREZA_2020")
    for key in self.FORESTER_MEASURED:
      assert forester[key] != crosstrek[key], key
    for key in set(crosstrek) - self.FORESTER_MEASURED:
      assert forester[key] == crosstrek[key], key
    assert long_tune("SUBARU_IMPREZA") == crosstrek

  def test_ascent_has_its_own_hold_pair_gains_step_and_coastdown(self):
    ascent, crosstrek = long_tune("SUBARU_ASCENT"), long_tune("SUBARU_IMPREZA_2020")
    measured = {"THROTTLE_HOLD_BP", "THROTTLE_HOLD_V", "RPM_HOLD_BP", "RPM_HOLD_V", "THROTTLE_GAIN_BP", "THROTTLE_GAIN_V",
                "THROTTLE_STEP_BP", "THROTTLE_STEP_V", "RPM_GAIN_UP_BP", "RPM_GAIN_UP_V", "THR_DECEL_V"}
    for key in measured:
      assert ascent[key] != crosstrek[key], key
    for key in set(crosstrek) - measured:
      assert ascent[key] == crosstrek[key], key
    for key in ("THROTTLE_HOLD", "RPM_HOLD", "THROTTLE_GAIN", "THROTTLE_STEP", "RPM_GAIN_UP", "THR_DECEL"):
      assert len(ascent[key + "_BP"]) == len(ascent[key + "_V"]) and ascent[key + "_BP"] == sorted(ascent[key + "_BP"]), key

  def test_pid_accel_limits(self):
    for car in LONG_TUNE:
      ci = self._interface(car, True)
      assert ci.get_pid_accel_limits(ci.CP, 10.0, 20.0) == (CarControllerParams.ACCEL_MIN, long_tune(car)["ACCEL_MAX"]), car

  def test_zero_accel_commands_the_hold_point(self):
    v_ego = 25.0
    for car in LONG_TUNE:
      ci = self._interface(car, True)
      assert ci.CP.openpilotLongitudinalControl, car
      ci.update([(0, [])])
      ci.CS.out.vEgo = v_ego
      CC = structs.CarControl(enabled=True, longActive=True).as_reader()
      thr = rpm = None
      for _ in range(20):
        _, sends = ci.apply(CC, 0)
        for addr, dat, _ in sends:
          if addr == 0x221:
            thr = int.from_bytes(dat[2:4], "little") & 0x1FFF
          if addr == 0x222:
            rpm = int.from_bytes(dat[2:4], "little") & 0x1FFF
      tune = long_tune(car)
      assert thr == int(round(np.interp(v_ego, tune["THROTTLE_HOLD_BP"], tune["THROTTLE_HOLD_V"]))), (car, thr)
      assert rpm == int(round(np.interp(v_ego, tune["RPM_HOLD_BP"], tune["RPM_HOLD_V"]))), (car, rpm)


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

  def test_the_launch_step_rides_on_the_gain(self):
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

  def test_small_decelerations_close_the_throttle_and_keep_the_brake_off(self):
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

  def test_the_planner_floor_gets_all_the_brake(self):
    ci, packer, parser = self._interface()
    v = 20.0
    self._drive(ci, packer, parser, v, 0.0)
    thr, brake = self._drive(ci, packer, parser, v, -3.0, steps=400)
    assert thr == CarControllerParams.THROTTLE_MIN
    assert 0 < brake < CarControllerParams.BRAKE_MAX
    assert self._drive(ci, packer, parser, v, CarControllerParams.ACCEL_MIN, steps=400)[1] == CarControllerParams.BRAKE_MAX
