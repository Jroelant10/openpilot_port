import copy
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.subaru.values import DBC, CanBus, SubaruFlags
from opendbc.car import CanSignalRateCalculator


# The EPS withholds assist, and 0.17 s later sets Steer_Warning, while LKAS_Request is up with the
# VDC's steering angle (Brake_Pressure_L_R) at 90 deg or more, Brake_Pedal speed under 50 km/h and
# driver torque under 72 on every frame; the warning then holds until the angle has been under 70
# for 4.3 s. It reads those two messages, not its own angle, which runs up to 27 deg apart at
# parking speeds. Measured on a bench rack, see eps-bench/BENCHING.md. Cut at 88 because a third
# of recorded onsets crossed 90 slower than the module tolerates; a request below 90 is accepted at
# once after a clean cut, and after a refusal Steer_Warning carries the fault until the module
# releases. A hold of 120 clears the module's 72 by enough that no recorded fault survived it.
# Reporting the cut as a fault zeroes torque in the frame the request drops, which keeps every
# frame valid to the panda; a request drop with torque up is rationed and can latch Steer_Error_1.
HIGH_ANGLE_CUT_DEG = 88
HIGH_ANGLE_RESTORE_DEG = 84
HIGH_ANGLE_GATE_SPEED_KPH = 50
HIGH_ANGLE_HANDS_ON_TORQUE = 120


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["Transmission"]["Gear"]
    self.distance_bars_prev = 0

    self.angle_rate_calulator = CanSignalRateCalculator(50)
    self.high_angle_cut = False
    self.relay_msgs = {}

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_alt = can_parsers[Bus.alt]
    ret = structs.CarState()

    throttle_msg = cp.vl["Throttle"] if not (self.CP.flags & SubaruFlags.HYBRID) else cp_alt.vl["Throttle_Hybrid"]
    ret.gasPressed = throttle_msg["Throttle_Pedal"] > 1e-5
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      self.brake_lights = False
      ret.brakePressed = cp.vl["Brake_Pedal"]["Brake_Pedal"] > 0
    else:
      self.brake_lights = bool(cp.vl["Brake_Pedal"]["Brake_Lights"])
      cp_brakes = cp_alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else cp
      ret.brakePressed = cp_brakes.vl["Brake_Status"]["Brake"] == 1

    cp_es_distance = cp_alt if self.CP.flags & (SubaruFlags.GLOBAL_GEN2 | SubaruFlags.HYBRID) else cp_cam
    if not (self.CP.flags & SubaruFlags.HYBRID):
      eyesight_fault = bool(cp_es_distance.vl["ES_Distance"]["Cruise_Fault"])

      # if openpilot is controlling long, an eyesight fault is a non-critical fault. otherwise it's an ACC fault
      if self.CP.openpilotLongitudinalControl:
        ret.carFaultedNonCritical = eyesight_fault
      else:
        ret.accFaulted = eyesight_fault

    cp_wheels = cp_alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else cp
    self.parse_wheel_speeds(ret,
      cp_wheels.vl["Wheel_Speeds"]["FL"],
      cp_wheels.vl["Wheel_Speeds"]["FR"],
      cp_wheels.vl["Wheel_Speeds"]["RL"],
      cp_wheels.vl["Wheel_Speeds"]["RR"],
    )
    ret.standstill = ret.vEgoRaw == 0

    # continuous blinker signals for assisted lane change
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["Dashlights"]["LEFT_BLINKER"],
                                                                      cp.vl["Dashlights"]["RIGHT_BLINKER"])

    if self.CP.flags & SubaruFlags.HAS_BSM:
      ret.leftBlindspot = (cp.vl["BSD_RCTA"]["L_ADJACENT"] == 1) or (cp.vl["BSD_RCTA"]["L_APPROACHING"] == 1)
      ret.rightBlindspot = (cp.vl["BSD_RCTA"]["R_ADJACENT"] == 1) or (cp.vl["BSD_RCTA"]["R_APPROACHING"] == 1)

    cp_transmission = cp_alt if self.CP.flags & SubaruFlags.HYBRID else cp
    can_gear = int(cp_transmission.vl["Transmission"]["Gear"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    if not (self.CP.flags & SubaruFlags.LKAS_ANGLE):
      ret.steeringAngleDeg = cp.vl["Steering_Torque"]["Steering_Angle"]
      steering_updated = len(cp.vl_all["Steering_Torque"]["Steering_Angle"]) > 0
    else:
      # Steering_Torque->Steering_Angle exists on SUBARU_FORESTER_2022, SUBARU_OUTBACK_2023, SUBARU_ASCENT_2023 where
      # it is identical to Steering_2's signal. However, it is always zero on newer LKAS_ANGLE cars
      # such as 2024+ Crosstrek, 2023+ Ascent, etc. Use a universal signal for LKAS_ANGLE cars.
      ret.steeringAngleDeg = cp.vl["Steering_2"]["Steering_Angle"]
      steering_updated = len(cp.vl_all["Steering_2"]["Steering_Angle"]) > 0

    if not (self.CP.flags & SubaruFlags.PREGLOBAL):
      # ideally we get this from the car, but unclear if it exists. diagnostic software doesn't even have it
      ret.steeringRateDeg = self.angle_rate_calulator.update(ret.steeringAngleDeg, steering_updated)

    ret.steeringTorque = cp.vl["Steering_Torque"]["Steer_Torque_Sensor"]
    ret.steeringTorqueEps = cp.vl["Steering_Torque"]["Steer_Torque_Output"]

    steer_threshold = 75 if self.CP.flags & SubaruFlags.PREGLOBAL else 80
    ret.steeringPressed = abs(ret.steeringTorque) > steer_threshold

    cp_cruise = cp_alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else cp
    cp_es_brake = cp_alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else cp_cam

    if self.CP.flags & (SubaruFlags.HYBRID | SubaruFlags.LKAS_ANGLE):
      # ES_DashStatus->Cruise_Activated_Dash falls during gas override and at standstill.
      # On Crosstrek 2025, ES_Brake stays high after braking at a stop while ES_Status falls.
      # Hybrids retain ES_Brake because ES_Status is missing.
      # TODO: Validate hybrid cruise state. ES_Status/ES_DashStatus->Signal7 are missing or always zero.
      #  0x27 and 0x225 may be alternatives.
      cruise_msg = "ES_Status" if self.CP.flags & SubaruFlags.LKAS_ANGLE else "ES_Brake"
      ret.cruiseState.enabled = cp_es_brake.vl[cruise_msg]['Cruise_Activated'] != 0
      ret.cruiseState.available = cp_cam.vl["ES_DashStatus"]['Cruise_On'] != 0
    else:
      ret.cruiseState.enabled = cp_cruise.vl["CruiseControl"]["Cruise_Activated"] != 0
      ret.cruiseState.available = cp_cruise.vl["CruiseControl"]["Cruise_On"] != 0
    ret.cruiseState.speed = cp_cam.vl["ES_DashStatus"]["Cruise_Set_Speed"] * CV.KPH_TO_MS

    if (self.CP.flags & SubaruFlags.PREGLOBAL and cp.vl["Dash_State2"]["UNITS"] == 1) or \
       (not (self.CP.flags & SubaruFlags.PREGLOBAL) and cp.vl["Dashlights"]["UNITS"] == 1):
      ret.cruiseState.speed *= CV.MPH_TO_KPH

    ret.seatbeltUnlatched = cp.vl["Dashlights"]["SEATBELT_FL"] == 1
    ret.doorOpen = any([cp.vl["BodyInfo"]["DOOR_OPEN_RR"],
                        cp.vl["BodyInfo"]["DOOR_OPEN_RL"],
                        cp.vl["BodyInfo"]["DOOR_OPEN_FR"],
                        cp.vl["BodyInfo"]["DOOR_OPEN_FL"]])
    ret.steerFaultPermanent = cp.vl["Steering_Torque"]["Steer_Error_1"] == 1

    if self.CP.flags & SubaruFlags.PREGLOBAL:
      self.cruise_button = cp_cam.vl["ES_Distance"]["Cruise_Button"]
      self.ready = not cp_cam.vl["ES_DashStatus"]["Not_Ready_Startup"]
      if self.CP.openpilotLongitudinalControl:
        self.es_brake_msg = copy.copy(cp_cam.vl["ES_Brake"])
        self.es_status_msg = copy.copy(cp_cam.vl["ES_Status"])
        # the camera's pre-collision stages: a warning, then braking as its pre-charge flag (Cruise_Brake_Active) drops
        ret.stockFcw = bool(self.es_brake_msg["PCB_Warning"] or self.es_brake_msg["PCB_Warning_2"])
        ret.stockAeb = bool(self.es_brake_msg["PCB_Braking"]) and self.es_brake_msg["Brake_Pressure"] != 0
        # every Brake_Type and Throttle frame of this update in order, for the camera's copies (carcontroller.py);
        # the parser adds a message on its first read of vl
        for name in ("Brake_Type", "Throttle"):
          frames = cp.vl_all[name] if "COUNTER" in cp.vl[name] else {}
          self.relay_msgs[name] = [{sig: values[i] for sig, values in frames.items()} for i in range(len(frames["COUNTER"]))]
    else:
      if self.CP.flags & SubaruFlags.STEER_RATE_LIMITED:
        gate_angle = abs(cp.vl["Brake_Pressure_L_R"]["Steering_Angle"])
        gate_armed = cp.vl["Brake_Pedal"]["Speed"] < HIGH_ANGLE_GATE_SPEED_KPH
        hands_on = abs(ret.steeringTorque) >= HIGH_ANGLE_HANDS_ON_TORQUE
        if gate_armed and gate_angle >= HIGH_ANGLE_CUT_DEG and not hands_on:
          self.high_angle_cut = True
        elif gate_angle < HIGH_ANGLE_RESTORE_DEG or not gate_armed:
          self.high_angle_cut = False
      ret.steerFaultTemporary = cp.vl["Steering_Torque"]["Steer_Warning"] == 1 or self.high_angle_cut
      ret.cruiseState.nonAdaptive = cp_cam.vl["ES_DashStatus"]["Conventional_Cruise"] == 1
      # Cruise_State is a bitfield (bit0 HOLD, bit1 READY, bit3 OFF), so == 3 was testing
      # READY+HOLD and missing bare HOLD. It reports stock ACC holding itself, which never
      # happens while openpilot drives, and longcontrol's starting_condition blocks on it.
      ret.cruiseState.standstill = not self.CP.openpilotLongitudinalControl and \
                                   cp_cam.vl["ES_DashStatus"]["Cruise_State"] == 3
      ret.stockFcw = (cp_cam.vl["ES_LKAS_State"]["LKAS_Alert"] == 1) or \
                     (cp_cam.vl["ES_LKAS_State"]["LKAS_Alert"] == 2)

      self.es_lkas_state_msg = copy.copy(cp_cam.vl["ES_LKAS_State"])
      self.es_brake_msg = copy.copy(cp_es_brake.vl["ES_Brake"])

      # TODO: Hybrid cars don't have ES_Distance, need a replacement
      if not (self.CP.flags & SubaruFlags.HYBRID):
        # AEB_Status 8 is actuation, 4 and 12 its related states; the panda forwards the camera's
        # frame on any of them with pressure
        ret.stockAeb = (cp_es_distance.vl["ES_Brake"]["AEB_Status"] != 0) and \
                       (cp_es_distance.vl["ES_Brake"]["Brake_Pressure"] != 0)

        self.es_status_msg = copy.copy(cp_es_brake.vl["ES_Status"])
        self.cruise_control_msg = copy.copy(cp_cruise.vl["CruiseControl"])

        # the camera copies' sources, read only on the cars that send them (camera_copies.py)
        if self.CP.openpilotLongitudinalControl and not (self.CP.flags & SubaruFlags.GLOBAL_GEN2):
          self.brake_status_msg = copy.copy(cp.vl["Brake_Status"])
          self.throttle_msg = copy.copy(cp.vl["Throttle"])

    if not (self.CP.flags & SubaruFlags.HYBRID):
      self.es_distance_msg = copy.copy(cp_es_distance.vl["ES_Distance"])

    self.es_dashstatus_msg = copy.copy(cp_cam.vl["ES_DashStatus"])
    # The camera keeps the wheel rocker's follow-distance setting, 1 to 4, 0 with cruise main off; the pre-global
    # Forester's ES_DashStatus has none. A step either way reads as a press of the distance button.
    distance_bars = int(cp_cam.vl["ES_DashStatus"].get("Cruise_Distance", 0))
    if distance_bars and self.distance_bars_prev and distance_bars != self.distance_bars_prev:
      ret.buttonEvents = [structs.CarState.ButtonEvent(pressed=pressed, type=structs.CarState.ButtonEvent.Type.gapAdjustCruise)
                          for pressed in (True, False)]
    self.distance_bars_prev = distance_bars
    if self.CP.flags & SubaruFlags.SEND_INFOTAINMENT:
      self.es_infotainment_msg = copy.copy(cp_cam.vl["ES_Infotainment"])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus.main),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus.camera),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus.alt)
    }
