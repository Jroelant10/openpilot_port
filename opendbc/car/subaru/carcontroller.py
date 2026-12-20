from collections import deque

import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, rate_limit
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import (apply_driver_steer_torque_limits, apply_steer_angle_limits_vm,
                               common_fault_avoidance, get_max_angle_delta_vm)
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.values import CAR, DBC, GLOBAL_ES_ADDR, CanBus, CarControllerParams, SubaruFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from opendbc.car.subaru.camera_copies import CameraCopiesController

# The EPS raises Steer_Warning once the wheel has turned 20 deg within a second of unbroken LKAS_Request with
# no hand on it. One frame with the request off starts its second again. The rate limit catches a wheel
# too fast for the frames a cut has to wait.
MAX_STEER_RATE = 25  # deg/s
MAX_STEER_ANGLE_CHANGE = 14  # deg
STEER_ANGLE_CHANGE_WINDOW = 1.0  # s
MAX_STEER_RATE_FRAMES = 7  # tx control frames needed before torque can be cut

# Gravity is uncompensated by the speed-only feedforward, so the coefficient is 1.0. The clip is
# a backstop against a bad pose estimate; it also trims grades steeper than about 9 deg.
GRADE_FF_GAIN = 1.0
GRADE_FF_MAX = 1.5  # m/s^2
# How far above ACCEL_MIN the brake blends toward BRAKE_MAX: narrow enough that the law commands more
# than the blend until the last 0.1 m/s^2, so only a request at the floor changes.
FULL_BRAKE_SPAN = 0.5  # m/s^2

# Backstop against steps in the actuator command, same value toyota uses. It sits above the
# planner's own jerk budget, so it shapes nothing in normal driving and only catches
# discontinuities such as the longActive rising edge.
ACCEL_RATE_LIMIT = 4.0 * DT_CTRL  # m/s^2 per frame
THROTTLE_STEP_FULL_AT = 0.3  # m/s^2 of request at which the whole launch step is in

PREGLOBAL_GAS_TAP_PEDAL = 5  # raw; the camera starts releasing its hold at 2
PREGLOBAL_GAS_TAP_MAX_FRAMES = int(2.0 / DT_CTRL)

# The model drops a distant lead for a few tenths of a second at a time, which flickers the
# cluster's lead icon. Dash only - the control path still sees the raw signal.
LEAD_HOLD_FRAMES = int(1.0 / DT_CTRL)


def get_safety_CP():
  # Lateral limiting must match safety, so use the most restrictive angle LKAS car.
  # Manufacturer steer ratio and wheelbase:
  #   Crosstrek 2024+, Impreza 2024+: 13.0, 2.67 m
  #   Forester 2022+:                 13.5, 2.67 m (Wilderness 2.66 m)
  #   Outback 2023+:                  13.5, 2.75 m
  #   Ascent 2023+:                   13.5, 2.89 m
  # Most restrictive would be the Crosstrek -
  from opendbc.car.subaru.interface import CarInterface
  CP = CarInterface.get_non_essential_params(CAR.SUBARU_CROSSTREK_2025)
  CP.steerRatio = 13.0
  return CP


class CarController(CarControllerBase, CameraCopiesController):
  def __init__(self, dbc_names, CP):
    CarControllerBase.__init__(self, dbc_names, CP)
    CameraCopiesController.__init__(self, CP)
    self.apply_torque_last = 0
    self.apply_angle_last = 0
    self.lat_active_last = False
    self.relay_counter_last = {}
    self.preglobal_gas_tap_frames = 0

    self.cruise_button_prev = 0
    self.steer_rate_counter = 0

    # Raw pitch is noisy enough to chatter the throttle; grade changes slowly.
    self.pitch = FirstOrderFilter(0.0, 0.5, DT_CTRL)

    self.accel_last = 0.0
    self.rpm_last = None
    self.brake_last = 0
    self.throttle_last = CarControllerParams.THROTTLE_INACTIVE
    self.stock_aeb = False
    self.leaving_hold = False
    self.lead_hold = 0
    self.braking = False
    self.brake_lamp = False
    self.lamp_frames = 0
    self.lamp_accel = FirstOrderFilter(0.0, 0.15, DT_CTRL)
    self.decel_req = False
    self.crawl_floor = 0.0

    self.p = CarControllerParams(CP)
    self.steer_angles = deque(maxlen=round(STEER_ANGLE_CHANGE_WINDOW / (DT_CTRL * self.p.STEER_STEP)))
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])

    if CP.flags & SubaruFlags.LKAS_ANGLE:
      self.VM = VehicleModel(get_safety_CP())
      self.angle_filter = FirstOrderFilter(0.0, 0.3, DT_CTRL)

  def unrelayed(self, name, CS):
    # the car's frames the camera has not been sent yet, in order; the camera faults on a counter that skips or repeats
    msgs = CS.relay_msgs[name]
    counters = [msg["COUNTER"] for msg in msgs]
    last = self.relay_counter_last.get(name)
    msgs = msgs[counters.index(last) + 1 if last in counters else 0:]
    if msgs:
      self.relay_counter_last[name] = msgs[-1]["COUNTER"]
    return msgs

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    # Track pitch every cycle, not just while engaged, so the filter is converged at engagement.
    # Same as toyota/carcontroller.py.
    if len(CC.orientationNED) == 3:
      self.pitch.update(CC.orientationNED[1])
    accel_grade = float(np.clip(GRADE_FF_GAIN * math.sin(self.pitch.x) * ACCELERATION_DUE_TO_GRAVITY,
                                -GRADE_FF_MAX, GRADE_FF_MAX))

    if hud_control.leadVisible:
      self.lead_hold = LEAD_HOLD_FRAMES
    elif self.lead_hold > 0:
      self.lead_hold -= 1
    lead_visible = hud_control.leadVisible or (self.CP.openpilotLongitudinalControl and self.lead_hold > 0)

    # *** steering ***
    if self.CP.flags & SubaruFlags.LKAS_ANGLE:
      # Filter at the control-loop rate, including frames without a steering CAN message.
      if CC.latActive:
        self.angle_filter.update_alpha(float(np.interp(CS.out.vEgo, [5.0, 10.0, 20.0], [0.3, 0.1, 0.0])))
        self.angle_filter.update(actuators.steeringAngleDeg)
      else:
        self.angle_filter.x = actuators.steeringAngleDeg

    if (self.frame % self.p.STEER_STEP) == 0:
      if self.CP.flags & SubaruFlags.LKAS_ANGLE:
        # Panda resets its reference to its newest angle sample on inactive frames sent before it sees the
        # ES_Status engage edge, which may be newer than CarState. Send one more inactive frame after engaging,
        # so panda's reference is this frame's angle, the same one openpilot rate limits from.
        lat_active = CC.latActive and self.lat_active_last
        self.lat_active_last = CC.latActive

        apply_angle = self.angle_filter.x
        # Use filtered speed to smooth changes in the dynamic angle limit.
        apply_angle = apply_steer_angle_limits_vm(apply_angle, self.apply_angle_last, CS.out.vEgo,
                                                 CS.out.steeringAngleDeg, lat_active, self.p, self.VM)
        if lat_active:
          # Preserve the jerk limit when the previous angle is outside the acceleration bound.
          max_delta = min(get_max_angle_delta_vm(max(CS.out.vEgo, 1), self.VM, self.p), self.p.ANGLE_LIMITS.MAX_ANGLE_RATE)
          apply_angle = rate_limit(apply_angle, self.apply_angle_last, -max_delta, max_delta)
        self.apply_angle_last = apply_angle
        can_sends.append(subarucan.create_steering_control_angle(self.packer, self.apply_angle_last, lat_active))
      else:
        apply_torque = int(round(actuators.torque * self.p.STEER_MAX))

        # limits due to driver torque
        new_torque = int(round(apply_torque))
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.p)

        if not CC.latActive:
          apply_torque = 0

        if self.CP.flags & SubaruFlags.PREGLOBAL:
          can_sends.append(subarucan.create_preglobal_steering_control(self.packer, self.frame // self.p.STEER_STEP, apply_torque, CC.latActive))
        else:
          apply_steer_req = CC.latActive

          if self.CP.flags & SubaruFlags.STEER_RATE_LIMITED:
            # Steering rate fault prevention
            self.steer_angles.append(CS.out.steeringAngleDeg)
            turning_too_far = abs(CS.out.steeringAngleDeg - self.steer_angles[0]) > MAX_STEER_ANGLE_CHANGE
            self.steer_rate_counter, apply_steer_req = \
              common_fault_avoidance(turning_too_far or abs(CS.out.steeringRateDeg) > MAX_STEER_RATE, apply_steer_req,
                                     self.steer_rate_counter, MAX_STEER_RATE_FRAMES)
            if not apply_steer_req:
              self.steer_angles.clear()

          can_sends.append(subarucan.create_steering_control(self.packer, apply_torque, apply_steer_req))

        self.apply_torque_last = apply_torque

    # *** longitudinal ***

    # Mirror of the panda's stock AEB latch (safety/modes/subaru.h, subaru_preglobal.h): while it is set the panda forwards
    # the camera's ES_Brake and refuses ours and any throttle above inactive, so the two must agree,
    # DISABLE_STOCK_AEB included.
    cam_brake = 0
    cam_acc_braking = False
    if self.CP.openpilotLongitudinalControl:
      cam_brake_active = bool(CS.es_brake_msg["Cruise_Brake_Active"])
      cam_precharge = cam_brake_active and not CS.out.cruiseState.enabled
      cam_brake = CS.es_brake_msg["Brake_Pressure"]
      if self.CP.flags & SubaruFlags.PREGLOBAL:
        cam_aeb = bool(CS.es_brake_msg["PCB_Braking"] or CS.es_brake_msg["PCB_Warning"] or CS.es_brake_msg["PCB_Warning_2"]) or cam_precharge
      else:
        cam_aeb = CS.es_brake_msg["AEB_Status"] != 0 or CS.out.stockFcw or \
                  CS.es_lkas_state_msg["LKAS_Alert"] == 5 or CS.es_lkas_state_msg["LKAS_Alert_Msg"] == 6 or cam_precharge
        cam_acc_braking = cam_brake_active and not cam_aeb
      if self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB:
        self.stock_aeb = False
      elif self.stock_aeb:
        # pre-global hands the brake back once the camera asks for none, warning or not (subaru_preglobal.h)
        cam_holds = cam_aeb and (cam_brake > 0 or not (self.CP.flags & SubaruFlags.PREGLOBAL))
        self.stock_aeb = cam_holds or cam_brake > self.brake_last
      else:
        self.stock_aeb = cam_aeb and cam_brake > 0 and cam_brake >= self.brake_last

    if CC.longActive:
      # The stock lookup has no speed term, so zero requested accel always commands
      # THROTTLE_INACTIVE, which only holds speed near 36-43 mph.
      v_ego_ff = CS.out.vEgo
      thr_hold = float(np.interp(v_ego_ff, self.p.THROTTLE_HOLD_BP, self.p.THROTTLE_HOLD_V))
      rpm_hold = float(np.interp(v_ego_ff, self.p.RPM_HOLD_BP, self.p.RPM_HOLD_V))
      thr_gain = float(np.interp(v_ego_ff, self.p.THROTTLE_GAIN_BP,
                                 self.p.THROTTLE_GAIN_V))
      accel = rate_limit(actuators.accel, self.accel_last, -ACCEL_RATE_LIMIT, ACCEL_RATE_LIMIT)
      self.accel_last = accel

      # One latched answer to "is a deceleration being requested", used by both protections below.
      # Keyed on the planner's request rather than accel_ff: uphill the grade term is positive and
      # would push accel_ff above the threshold, disabling both exactly where they are needed.
      if self.decel_req:
        self.decel_req = accel < self.p.DECEL_REQ_OFF
      else:
        self.decel_req = accel < self.p.DECEL_REQ_ON

      accel_ff = accel + accel_grade
      if accel_ff >= 0.0:
        step = float(np.interp(v_ego_ff, self.p.THROTTLE_STEP_BP, self.p.THROTTLE_STEP_V))
        thr_raw = thr_hold + step * min(accel_ff / THROTTLE_STEP_FULL_AT, 1.0) + accel_ff * thr_gain
      else:
        floor_at = float(np.interp(v_ego_ff, self.p.THROTTLE_DECEL_FLOOR_BP, self.p.THROTTLE_DECEL_FLOOR_V))
        thr_raw = thr_hold + accel_ff * (thr_hold - CarControllerParams.THROTTLE_MIN) / floor_at
      # Near a stop the hold table holds the car against its own brake, so close the throttle
      # rather than part-closing it. Ramped out by 3 m/s, where delivery is already correct.
      if self.decel_req:
        keep = float(np.interp(v_ego_ff, self.p.THR_DECEL_CUT_BP,
                               self.p.THR_DECEL_CUT_V))
        thr_raw = CarControllerParams.THROTTLE_MIN + (thr_raw - CarControllerParams.THROTTLE_MIN) * keep
      apply_throttle = int(round(thr_raw))
      # The CVT ratio request carries real torque authority, so it gets the same treatment as the
      # throttle: an asymmetric gain and a slew limit, both bounded by what stock respects.
      rpm_gain = float(np.interp(v_ego_ff, self.p.RPM_GAIN_UP_BP, self.p.RPM_GAIN_UP_V)) if accel_ff >= 0.0 else self.p.RPM_GAIN_DOWN
      rpm_raw = rpm_hold + accel_ff * rpm_gain
      if self.rpm_last is None:
        self.rpm_last = rpm_hold
      apply_rpm = int(round(rate_limit(rpm_raw, self.rpm_last,
                                       -self.p.RPM_RATE_DOWN * DT_CTRL,
                                       self.p.RPM_RATE_UP * DT_CTRL)))
      self.rpm_last = apply_rpm

      # The brake supplies only what the throttle cannot. THR_DECEL is what a FULLY closed
      # throttle delivers, so the credit is scaled by how far the throttle is actually closed - a
      # throttle near its hold value is not slowing the car and must not be credited as if it
      # were. accel_ff carries the grade term, so a descent spills more to the brake, as
      # ford/carcontroller.py also does.
      thr_span = max(thr_hold - CarControllerParams.THROTTLE_ENGINE_BRAKE, 1.0)
      thr_closed = float(np.clip((thr_hold - apply_throttle) / thr_span, 0.0, 1.0))
      accel_thr_min = float(np.interp(v_ego_ff, self.p.THR_DECEL_BP,
                                      self.p.THR_DECEL_V)) * thr_closed
      brake_accel = min(0.0, accel_ff - accel_thr_min)
      apply_brake = int(round(np.interp(brake_accel,
                                        self.p.BRAKE_LOOKUP_BP, self.p.BRAKE_LOOKUP_V)))

      # Do not dribble the brake: anything under the deadband is drag, not deceleration. The
      # threshold is hysteretic because a demand parked on a single one toggles the brake, and
      # with it the brake lights, every few frames.
      threshold = self.p.BRAKE_DEADBAND_RELEASE if self.braking else self.p.BRAKE_DEADBAND
      if apply_brake < threshold:
        apply_brake = 0
      self.braking = apply_brake > 0
      # At a crawl the brake map, fitted at speed, under-asks badly against the torque converter.
      # Floor it while a deceleration is requested so the car finishes the stop instead of
      # creeping, ramped in by speed and by time so there is no step. Same gate as the throttle
      # cut: converter creep does not care about the grade.
      crawl_target = float(np.interp(v_ego_ff, self.p.CRAWL_BRAKE_BP,
                                     self.p.CRAWL_BRAKE_V)) if self.decel_req else 0.0
      step = self.p.CRAWL_BRAKE_RATE * DT_CTRL
      self.crawl_floor = rate_limit(crawl_target, self.crawl_floor, -step, step)
      apply_brake = max(apply_brake, int(round(self.crawl_floor)))
      # The planner's floor asks for all the brake there is, and the law leaves it 80 to 90 counts short
      # of BRAKE_MAX once the closed throttle's share is taken off, more on a descent.
      apply_brake = max(apply_brake, int(round(np.interp(accel, [CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MIN + FULL_BRAKE_SPAN],
                                                         [self.p.BRAKE_MAX, 0.0]))))

      # The upper limit is speed dependent for the same reason the panda's is: a flat count is a
      # different acceleration at every speed. Clip here rather than let the panda refuse the
      # frame - it rejects rather than clips, so an over-limit command is dropped entirely and the
      # car loses longitudinal for that cycle.
      thr_ceiling = min(float(np.interp(v_ego_ff, self.p.THROTTLE_MAX_BP,
                                        self.p.THROTTLE_MAX_V)),
                        self.p.THROTTLE_MAX)
      cruise_throttle = np.clip(apply_throttle, CarControllerParams.THROTTLE_MIN, thr_ceiling)
      cruise_rpm = np.clip(apply_rpm, CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX)
      cruise_brake = np.clip(apply_brake, CarControllerParams.BRAKE_MIN, self.p.BRAKE_MAX)

      # The camera's own ACC brakes behind a lead whenever ours does, and a brake command of its
      # own the car does not honor faults it once it moves on (452 asked, 299 given, fault at the
      # stop: subaru-long-aeb-passthrough.md), so it is never given less than it asks for. The
      # panda cannot verify a copy, hence its cap. Its standstill hold is the exception: it lets go
      # only for the gas tap (camera_copies.py), and the tap waits for openpilot's own brake to be off.
      if CS.out.standstill and cruise_brake == 0 and cruise_throttle > CarControllerParams.THROTTLE_INACTIVE:
        self.leaving_hold = True
      elif not cam_acc_braking or cruise_brake > 0:
        self.leaving_hold = False
      mirror_cam = cam_acc_braking and cam_brake > cruise_brake and not self.leaving_hold
      if mirror_cam:
        cruise_brake = min(int(cam_brake), self.p.BRAKE_MAX)
        self.braking = True

      # no drive against the camera's brake
      if self.stock_aeb or mirror_cam:
        cruise_throttle = CarControllerParams.THROTTLE_MIN
        cruise_rpm = CarControllerParams.RPM_MIN
        self.rpm_last = None
    else:
      self.accel_last = 0.0
      self.braking = False
      self.leaving_hold = False
      self.decel_req = False
      self.crawl_floor = 0.0
      self.rpm_last = None      # so the slew limit starts from the hold value, not a stale command
      cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
      cruise_rpm = CarControllerParams.RPM_MIN
      cruise_brake = CarControllerParams.BRAKE_MIN

    self.lamp_accel.update(CS.out.aEgo)
    self.lamp_frames = self.lamp_frames + 1 if cruise_brake >= CarControllerParams.BRAKE_LAMP_ON else 0
    crawl = CS.out.vEgo < CarControllerParams.BRAKE_LAMP_DECEL_V[int(self.brake_lamp)]
    if self.brake_lamp:
      self.brake_lamp = (cruise_brake > CarControllerParams.BRAKE_LAMP_OFF and
                         (crawl or self.lamp_accel.x <= CarControllerParams.BRAKE_LAMP_DECEL_OFF))
    else:
      self.brake_lamp = (self.lamp_frames >= round(CarControllerParams.BRAKE_LAMP_DELAY / DT_CTRL) and
                         (crawl or self.lamp_accel.x <= CarControllerParams.BRAKE_LAMP_DECEL_ON))

    # *** alerts and pcm cancel ***
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      # The brake module reports cruise braking in Brake_Type, and the camera faults half a second after
      # that stops matching its own ES_Brake. Under openpilot longitudinal the panda keeps the car's frame
      # from the camera and each one is relayed here, once and in order, saying what the camera asked for.
      if self.CP.openpilotLongitudinalControl:
        # Camera latches Cruise_Fault if its brake-lamp request goes unanswered in Brake_Type.
        cam_brake_active = CS.es_brake_msg["Cruise_Brake_Active"]
        cam_brake_lamps = CS.es_brake_msg["Cruise_Brake_Lights"]
        for brake_type_msg in self.unrelayed("Brake_Type", CS):
          can_sends.append(subarucan.create_preglobal_brake_type(self.packer, brake_type_msg, cam_brake_active, cam_brake_lamps))

        # The camera holds the car at a standstill on its own brake until the driver touches the gas, and faults
        # when the car drives off under that hold. Its Throttle is relayed the same way, and carries a gas tap
        # once openpilot's own brake is off and real throttle is commanded, so the camera lets go itself.
        leaving_the_hold = CC.longActive and CS.out.standstill and cam_brake_active and \
                           self.brake_last == 0 and self.throttle_last > CarControllerParams.THROTTLE_INACTIVE
        self.preglobal_gas_tap_frames = min(self.preglobal_gas_tap_frames + 1, PREGLOBAL_GAS_TAP_MAX_FRAMES) if leaving_the_hold else 0
        gas_tap = 0 < self.preglobal_gas_tap_frames < PREGLOBAL_GAS_TAP_MAX_FRAMES
        for throttle_msg in self.unrelayed("Throttle", CS):
          can_sends.append(subarucan.create_preglobal_throttle(self.packer, throttle_msg, PREGLOBAL_GAS_TAP_PEDAL if gas_tap else 0))

      if self.frame % 5 == 0:
        # 1 = main, 2 = set shallow, 3 = set deep, 4 = resume shallow, 5 = resume deep
        # disengage ACC when OP is disengaged
        if pcm_cancel_cmd:
          cruise_button = 1
        # turn main on if off and past start-up state
        elif not CS.out.cruiseState.available and CS.ready:
          cruise_button = 1
        else:
          cruise_button = CS.cruise_button

        # unstick previous mocked button press
        if cruise_button == 1 and self.cruise_button_prev == 1:
          cruise_button = 0
        self.cruise_button_prev = cruise_button

        can_sends.append(subarucan.create_preglobal_es_distance(self.packer, cruise_button, CS.es_distance_msg,
                                                                self.CP.openpilotLongitudinalControl, cruise_brake > 0, cruise_throttle,
                                                                engaged=CC.enabled))

        if self.CP.openpilotLongitudinalControl:
          can_sends.append(subarucan.create_preglobal_es_status(self.packer, CS.es_status_msg, CC.longActive, cruise_brake > 0, cruise_rpm))
          can_sends.append(subarucan.create_preglobal_es_brake(self.packer, CS.es_brake_msg, CC.longActive, cruise_brake, self.brake_lamp))
          self.brake_last = cruise_brake
          self.throttle_last = cruise_throttle

    else:
      if self.frame % 10 == 0:
        can_sends.append(subarucan.create_es_dashstatus(self.packer, self.frame // 10, CS.es_dashstatus_msg,
                                                        CC.enabled, self.CP.openpilotLongitudinalControl, CC.longActive,
                                                        lead_visible, hud_control.leadDistanceBars,
                                                        self.brake_lamp, CS.out.brakePressed, CS.out.standstill))

        can_sends.append(subarucan.create_es_lkas_state(self.packer, self.frame // 10, CS.es_lkas_state_msg, CC.enabled, CC.latActive,
                                                        CS.out.cruiseState.available,
                                                        self.CP.openpilotLongitudinalControl, CC.longActive,
                                                        CS.out.standstill, hud_control.visualAlert,
                                                        hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                                        hud_control.leftLaneDepart, hud_control.rightLaneDepart))

        if self.CP.flags & SubaruFlags.SEND_INFOTAINMENT:
          can_sends.append(subarucan.create_es_infotainment(self.packer, self.frame // 10, CS.es_infotainment_msg, hud_control.visualAlert))

      # gen2 moves the cruise messages to the alt bus, which is also where carstate reads them
      # back (carstate.py, cp_es_distance / cp_es_brake). The panda only permits them there for
      # gen2, so sending on main would have every longitudinal frame rejected.
      bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main

      if self.CP.openpilotLongitudinalControl:
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_status(self.packer, self.frame // 5, CS.es_status_msg, bus,
                                                      self.CP.openpilotLongitudinalControl, CC.longActive, cruise_rpm))

          can_sends.append(subarucan.create_es_brake(self.packer, self.frame // 5, CS.es_brake_msg, bus,
                                                     self.CP.openpilotLongitudinalControl, CC.longActive, cruise_brake,
                                                     self.brake_lamp))
          self.brake_last = cruise_brake
          self.throttle_last = cruise_throttle

          # PCB_Off, LDW_Off and Cruise_Soft_Disable together on the camera's own ES_DashStatus is its temporary stop
          camera_stopped = bool(CS.es_dashstatus_msg["PCB_Off"] and CS.es_dashstatus_msg["LDW_Off"] and
                                CS.es_dashstatus_msg["Cruise_Soft_Disable"])
          can_sends.append(subarucan.create_es_distance(self.packer, self.frame // 5, CS.es_distance_msg, bus, pcm_cancel_cmd,
                                                        self.CP.openpilotLongitudinalControl, cruise_brake > 0 or self.stock_aeb,
                                                        cruise_throttle, CS.brake_lights, camera_stopped))
      else:
        if pcm_cancel_cmd:
          if not (self.CP.flags & SubaruFlags.HYBRID):
            can_sends.append(subarucan.create_es_distance(self.packer, CS.es_distance_msg["COUNTER"] + 1, CS.es_distance_msg, bus, pcm_cancel_cmd))

      if self.CP.flags & SubaruFlags.DISABLE_EYESIGHT:
        # Tester present (keeps eyesight disabled)
        if self.frame % 100 == 0:
          can_sends.append(make_tester_present_msg(GLOBAL_ES_ADDR, CanBus.camera, suppress_response=True))

        # Create all of the other eyesight messages to keep the rest of the car happy when eyesight is disabled
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_highbeamassist(self.packer))

        if self.frame % 10 == 0:
          can_sends.append(subarucan.create_es_static_1(self.packer))

        if self.frame % 2 == 0:
          can_sends.append(subarucan.create_es_static_2(self.packer))

    can_sends.extend(CameraCopiesController.create_camera_copies(self, self.packer, CC, CS, self.frame))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.torque = self.apply_torque_last / self.p.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    self.frame += 1
    return new_actuators, can_sends
