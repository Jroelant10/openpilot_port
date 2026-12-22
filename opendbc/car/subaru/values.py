from dataclasses import dataclass, field
from enum import Enum, IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarFootnote, CarHarness, CarDocs, CarParts, Column
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries, p16

Ecu = CarParams.Ecu


# ---------------------------------------------------------------------------------------------
# Longitudinal tuning, per model.
#
# Every number here was measured on a 2021 Crosstrek Sport (SUBARU_IMPREZA_2020). These are plant
# properties - mass, CVT calibration, aero, torque-converter creep - so they do NOT transfer
# between models: an Ascent is some 600 kg heavier than a Crosstrek and will want its own tables.
# Each supported platform gets its own copy, and the copies start identical, so a model can be
# tuned again from tester data in isolation without disturbing the one that is known good.
#
# UNMEASURED platforms are marked below. Until a platform has its own data it runs Crosstrek
# numbers, which is one reason this stays alpha-longitudinal.
#
# One entry is not free to diverge upward: THROTTLE_MAX_V is mirrored by the panda in
# SUBARU_MAX_GAS_LOOKUP (opendbc/safety/modes/subaru.h), and the panda is handed safety flags,
# not a fingerprint - it enforces ONE curve for every Subaru. A model may clip below that freely;
# a model needing MORE counts for the same acceleration cannot be served without raising the
# shared ceiling for everyone, which is a safety-model change rather than a retune.
# ---------------------------------------------------------------------------------------------
_CROSSTREK_LONG: dict = {
  # The per-car lever on how briskly the car answers a speed-up request. 0.6 railed 17.2% of the
  # time below 30 mph; 1.2 cleared that above 30 but still railed 36.3% at 10-20 mph and 18.7% at
  # 20-30. Read off longitudinalPlan, which this does not clip, the demand peaked at 1.52 over a
  # whole drive and never passed 1.43 in either railing band - it is already bounded by the
  # planner's own A_CRUISE_MAX_VALS, which peaks at 1.6. Matching that stops the per-car value
  # shadowing the shared envelope, and stays inside the throttle channel's own speed-dependent
  # ceiling of 2.0 m/s^2 - see THROTTLE_MAX_BP / THROTTLE_MAX_V. The Forester, whose tables
  # deliver what is asked, runs at the ceiling itself.
  "ACCEL_MAX": 1.6,  # m/s^2
  # The count that yields 2.0 m/s^2 at each speed, which is the same curve the panda enforces in
  # SUBARU_MAX_GAS_LOOKUP (opendbc/safety/modes/subaru.h). A flat ceiling cannot bound acceleration
  # here, because the throttle needed merely to hold a speed rises with it, so the headroom above
  # hold - the part that accelerates - shrinks as speed rises: the old flat 3400 allowed +3.96
  # m/s^2 from rest and only +0.77 at 65 mph, which is why hills felt dead.
  # The panda evaluates this same curve one m/s further along, so a command clipped here is always
  # inside what the safety model will accept rather than sitting exactly on its edge.
  "THROTTLE_MAX_BP": [0.0,  15.0, 29.0],  # m/s
  "THROTTLE_MAX_V": [2618, 3514, 4250],  # counts

  # Throttle and CVT RPM required to hold speed (2.0L FB20D: 2020-22 Impreza, 2020-23 Crosstrek).
  "THROTTLE_HOLD_BP": [0.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0],
  "THROTTLE_HOLD_V": [1818, 1960, 2060, 2160, 2240, 2330, 2360, 2410, 2465, 2550, 2620, 2660, 2795, 2930, 2955, 2985],
  "THROTTLE_GAIN_BP": [3.0, 5.5, 8.0, 11.0, 15.5, 21.5, 29.5],  # m/s
  "THROTTLE_GAIN_V": [355, 520, 680, 880, 900, 890, 850],
  "THROTTLE_STEP_BP": [3.0, 5.5, 8.0, 11.0, 15.5],  # m/s
  "THROTTLE_STEP_V": [225, 160, 100, 55, 0],  # counts, reached once the request passes THROTTLE_STEP_FULL_AT
  # Stock closes the throttle entirely for any deceleration below 8 m/s, and from 8 m/s up its cut
  # reaches the engine-brake floor by -0.7 m/s^2 (subaru-forester-long-gains.md), so the cut is
  # the span from hold to floor divided by this acceleration. A flat gain left 1000 to 1700
  # counts open at highway speed and the brake made up the difference.
  "THROTTLE_DECEL_FLOOR_BP": [5.0, 8.0, 11.0],  # m/s
  "THROTTLE_DECEL_FLOOR_V": [0.15, 0.25, 0.7],  # m/s^2 at which the throttle reaches the floor
  # Fraction of the throttle-above-idle kept while a deceleration is requested. Below about 1 m/s
  # the hold table and the torque converter together drive the car forward against its own brake,
  # delivering 17% of the request. Ramped out entirely by 3 m/s, where delivery is already 83-85%.
  "THR_DECEL_CUT_BP": [1.0, 3.0],  # m/s
  "THR_DECEL_CUT_V": [0.0, 1.0],
  # Deceleration the closed throttle makes on its own, per speed. Measured from 3822 coastdown
  # samples - driver off both pedals, cruise and openpilot long off - which is the only way to
  # observe it: this controller never coasts, since the brake engages the moment the throttle
  # floors, so no closed-throttle zero-brake sample exists in its own data. Gravity is removed by
  # ADDING g*sin(pitch), because aEgo carries -g*sin (slope of aEgo on g*sin(pitch) = -1.04).
  #   v m/s     1     3     5     7     9    12    16    20    24    28
  #   a       +.21  -.24  -.28  -.33  -.40  -.44  -.44  -.52  -.55  -.62
  # The old table asserted -0.65 from 5 m/s up. Engine braking does not reach that until ~27 m/s,
  # so between 5 and 20 m/s the brake was being credited up to 0.37 m/s^2 the throttle never
  # produced, and 171 counts per m/s^2 of brake was withheld - worst in the 11-25 mph band where a
  # stop is approached. That is the same double-count defect as before, in the other direction.
  "THR_DECEL_BP": [0.0,  1.0,  3.0,   5.0,   7.0,   9.0,   12.0,  16.0,  20.0,  24.0,  28.0],
  "THR_DECEL_V": [0.25, 0.21, -0.24, -0.28, -0.33, -0.40, -0.44, -0.44, -0.52, -0.55, -0.62],
  # Cruise_RPM and Cruise_Throttle are a coupled pair: retune both together or neither.
  "RPM_HOLD_BP": [0.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0],
  "RPM_HOLD_V": [600, 1070, 1110, 1160, 1200, 1240, 1300, 1385, 1430, 1500, 1640, 1800, 2000, 2210, 2370, 2435],
  "RPM_GAIN_UP_BP": [3.0, 5.5, 8.0, 11.0, 15.5, 21.5, 29.5],  # m/s
  "RPM_GAIN_UP_V": [275, 440, 555, 785, 915, 1180, 1800],
  "RPM_GAIN_DOWN": 100,
  # The DOWN limit stops the ratio request collapsing in a step; stock respects it 99% of the time
  # and never exceeds it while decelerating hard, so it cannot blunt a real deceleration. The UP
  # limit is loose enough to catch only genuine discontinuities, well above the natural slew.
  "RPM_RATE_UP": 2000.0,  # counts per second
  "RPM_RATE_DOWN": 400.0,
  # EyeSight commands 0 rather than a handful of counts, and the car's Brake_Status feedback
  # confirms the hydraulics really do actuate on 1-10 count commands, so those are genuine drag.
  # Zeroing below this takes engaged brake duty from 65.7% to 26.5% with no loss of authority
  # anywhere it matters - the median brake at -2.0 m/s^2 is unchanged.
  "BRAKE_DEADBAND": 30,
  # Release lower than engage, so a steady small request stays on. With a single threshold the
  # brake chatters whenever the demand sits on it - 16.6 applications a minute, median 0.25 s, many
  # of them crossing the brake-light threshold - which is most of gentle downhill braking.
  "BRAKE_DEADBAND_RELEASE": 12,
  # Below walking pace the torque converter creeps the car forward and the brake map, fitted at
  # speed, asks for far too little. Applied as a floor under a decel request, never an addition, so
  # it cannot stack with the demand above it. Sized from what the stock long build sends while
  # completing its own stops (85-136 counts); at 100 the car still rolled the last few feet,
  # delivering 0.69x of the request below 3.4 mph against 1.07x above 6.7.
  "CRAWL_BRAKE_BP": [0.8, 1.5],  # m/s, ramped out so there is no step at the threshold
  "CRAWL_BRAKE_V": [130.0, 0.0],
  # ...and ramped in over time as well as speed. Applying the floor as a step put the full value on
  # the car in one frame, which is the "lurch" at the end of a stop. At this rate the floor above
  # takes 0.39 s to reach, still quick enough to close the gap the brake map leaves at a crawl.
  "CRAWL_BRAKE_RATE": 130.0 / 0.39,  # counts per second: the floor above, reached in 0.39 s

  # Whether a deceleration was requested. Hysteretic for the same reason the brake deadband is: a
  # single threshold chatters whenever the request hovers on it, and each toggle hands the throttle
  # back and drops the crawl floor, so the car creeps forward mid-stop. The two thresholds are far
  # apart because the signals they separate are: a request hovering around zero peaks near
  # +0.1 m/s^2, while a genuine pull-away passes +0.40 within one frame of the car moving.
  "DECEL_REQ_ON": -0.05,  # m/s^2, engage
  "DECEL_REQ_OFF": 0.35,  # m/s^2, release

  # Set on CarParams in interface.py rather than read by the controller, but they are plant
  # properties like everything else here, so they belong with the model's tables.
  #
  # Lag-scanned by correlating throttle-above-hold against achieved accel; the peak is at 0.60 s
  # (r=0.76), far from the 0.15 default. Get this wrong on a new model and the loop destabilises -
  # kp is 0, so the integrator is the only thing holding it together.
  "LONGITUDINAL_ACTUATOR_DELAY": 0.6,   # s
  # Closes the loop: the port commands throttle counts with no car-side feedback, so without ki
  # any mapping error becomes a permanent speed offset. Deliberately low - the hold table already
  # removes most of the bias, leaving the integrator to trim, and 0.6 s of delay plus a CVT makes
  # a large ki the fast route to a limit cycle. ford uses 0.5, honda nidec 1.2/0.8/0.5.
  "KI_BP": [0., 5., 35.],               # m/s
  "KI_V": [0.25, 0.25, 0.2],
  # What the car is told to hold once LongCtrlState.stopping latches. This is the shared default
  # from interfaces.py rather than an independently fitted number, set explicitly here so it is
  # visible and tunable per model instead of silently inherited. Validated on the Crosstrek:
  # -2.01 commanded at a standstill, 407 brake counts, and the car holds. It is a plant property
  # in principle - mass and torque-converter creep decide how hard a car must be held against its
  # own idle - so a heavier model may want more. Peers differ widely: vw -0.55, honda bosch -4.0.
  "STOP_ACCEL": -2.0,                   # m/s^2
}


class CarControllerParams:
  ACCEL_MAX: float
  THROTTLE_MAX_BP: list[float]
  THROTTLE_MAX_V: list[float]
  THROTTLE_HOLD_BP: list[float]
  THROTTLE_HOLD_V: list[float]
  THROTTLE_GAIN_BP: list[float]
  THROTTLE_GAIN_V: list[float]
  THROTTLE_STEP_BP: list[float]
  THROTTLE_STEP_V: list[float]
  THROTTLE_DECEL_FLOOR_BP: list[float]
  THROTTLE_DECEL_FLOOR_V: list[float]
  THR_DECEL_CUT_BP: list[float]
  THR_DECEL_CUT_V: list[float]
  THR_DECEL_BP: list[float]
  THR_DECEL_V: list[float]
  RPM_HOLD_BP: list[float]
  RPM_HOLD_V: list[float]
  RPM_GAIN_UP_BP: list[float]
  RPM_GAIN_UP_V: list[float]
  RPM_GAIN_DOWN: float
  RPM_RATE_UP: float
  RPM_RATE_DOWN: float
  BRAKE_DEADBAND: int
  BRAKE_DEADBAND_RELEASE: int
  CRAWL_BRAKE_BP: list[float]
  CRAWL_BRAKE_V: list[float]
  CRAWL_BRAKE_RATE: float
  DECEL_REQ_ON: float
  DECEL_REQ_OFF: float
  LONGITUDINAL_ACTUATOR_DELAY: float
  KI_BP: list[float]
  KI_V: list[float]
  STOP_ACCEL: float

  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    190,  # deg, EPS faults above ~200
    MAX_ANGLE_RATE=5,  # deg/frame, comfort rate limit
  )

  def __init__(self, CP):
    self.STEER_STEP = 2                # how often we update the steer cmd
    self.STEER_MAX = 2047
    self.STEER_DELTA_UP = 50           # torque increase per refresh, 0.8s to max
    self.STEER_DELTA_DOWN = 70         # torque decrease per refresh
    self.STEER_DRIVER_ALLOWANCE = 60   # allowed driver torque before start limiting
    self.STEER_DRIVER_MULTIPLIER = 50  # weight driver torque heavily
    self.STEER_DRIVER_FACTOR = 1       # from dbc

    if CP.flags & SubaruFlags.GLOBAL_GEN2:
      # TODO: lower rate limits, this reaches min/max in 0.5s which negatively affects tuning
      self.STEER_MAX = 1000
      self.STEER_DELTA_UP = 40
      self.STEER_DELTA_DOWN = 40
    elif CP.carFingerprint == CAR.SUBARU_IMPREZA_2020:
      self.STEER_DELTA_UP = 35
      self.STEER_MAX = 1439
    elif CP.carFingerprint == CAR.SUBARU_FORESTER:
      # the EPS slews torque at about 1300 counts/s (bench rack); a faster command only saturates its ramp.
      # The down rate stays at the panda's: over the driver limit it blocks any frame that drops by less
      self.STEER_DELTA_UP = 26
    elif CP.carFingerprint == CAR.SUBARU_OUTBACK_PREGLOBAL_2018:
      self.STEER_MAX = 2243  # the most this car's own camera commands

    if CP.carFingerprint in (CAR.SUBARU_OUTBACK_2023, CAR.SUBARU_ASCENT_2023):
      # these racks have only been driven at up to 1 deg/frame (martinl's and StarPilot's ports)
      self.ANGLE_LIMITS = AngleSteeringLimitsVM(self.ANGLE_LIMITS.STEER_ANGLE_MAX, MAX_ANGLE_RATE=1)

    # Longitudinal tables resolve per model; see LONG_TUNE below. Cars that cannot enable
    # openpilot longitudinal build this class for the lateral limits above and never read them.
    for _k, _v in long_tune(CP.carFingerprint, CP.flags).items():
      setattr(self, _k, _v)

  # Not a comfort knob - it bounds lead-following and emergency braking too, so it is shared
  # across models and stays at the opendbc default.
  ACCEL_MIN = -3.5  # m/s^2

  THROTTLE_MIN = 808
  # Absolute ceiling, at the top of what stock EyeSight itself commands. The speed-indexed
  # THROTTLE_MAX_BP / THROTTLE_MAX_V binds below it almost everywhere.
  THROTTLE_MAX = 4100

  THROTTLE_INACTIVE = 1818  # corresponds to zero acceleration
  THROTTLE_ENGINE_BRAKE = 808  # while braking, eyesight sets throttle to this, probably for engine braking

  BRAKE_MIN = 0
  BRAKE_MAX = 600  # about -3.5m/s2 from testing
  # The lamps, and the cluster's drawing of them, follow the camera's rule, so a brake hovering near one
  # count cannot flash them; above a crawl the camera keeps them dark while its braking barely slows the
  # car, as when holding speed downhill.
  BRAKE_LAMP_ON = 80
  BRAKE_LAMP_OFF = 20
  BRAKE_LAMP_DELAY = 0.4  # s
  BRAKE_LAMP_DECEL_ON = -0.7  # m/s^2 of aEgo to light them
  BRAKE_LAMP_DECEL_OFF = -0.4  # m/s^2 to keep them lit
  BRAKE_LAMP_DECEL_V = (5.0, 6.0)  # m/s, below which the counts alone decide; a band so a speed held near it cannot flicker them

  RPM_MIN = 0
  RPM_MAX = 3600

  BRAKE_LOOKUP_BP = [-3.5, 0]
  BRAKE_LOOKUP_V = [BRAKE_MAX, BRAKE_MIN]


class SubaruSafetyFlags(IntFlag):
  GEN2 = 1
  LONG = 2
  PREGLOBAL_REVERSED_DRIVER_TORQUE = 4
  LKAS_ANGLE = 8
  PREGLOBAL_OUTBACK_2018_TORQUE = 16
  ASCENT = 32
  IMPREZA = 64
  PREGLOBAL_ENGINE_H6 = 256


class SubaruFlags(IntFlag):
  # Detected flags
  SEND_INFOTAINMENT = 1
  DISABLE_EYESIGHT = 2
  HAS_BSM = 128  # blind spot monitoring
  ENGINE_H6 = 256  # the 3.6 flat-six, from the engine firmware
  ENGINE_25 = 4096  # FB25D 2.5L on 2020-23 Crosstrek/Impreza, from engine firmware byte 1 == 0x22

  # Static flags
  GLOBAL_GEN2 = 4

  # Cars whose EPS temporarily faults when the steering angle rate is greater than some threshold, and when
  # LKAS_Request is held above ~92 deg without the driver's torque on the wheel.
  # Appears to be all torque-based cars produced around 2019 - present
  STEER_RATE_LIMITED = 8
  PREGLOBAL = 16
  HYBRID = 32
  LKAS_ANGLE = 64


GLOBAL_ES_ADDR = 0x787
GEN2_ES_BUTTONS_DID = b'\x11\x30'


class CanBus:
  main = 0
  alt = 1
  camera = 2


class Footnote(Enum):
  GLOBAL = CarFootnote(
    "In the non-US market, openpilot requires the car to come equipped with EyeSight with Lane Keep Assistance.",
    Column.PACKAGE)
  EXP_LONG = CarFootnote(
    "Enabling longitudinal control (alpha) can disable EyeSight functionality, including AEB, LDW, and RAB. Do not rely on them.",
    Column.LONGITUDINAL)


@dataclass
class SubaruCarDocs(CarDocs):
  package: str = "EyeSight Driver Assistance"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.subaru_a]))
  footnotes: list[Enum] = field(default_factory=lambda: [Footnote.GLOBAL])

  def init_make(self, CP: CarParams):
    if CP.alphaLongitudinalAvailable:
      self.footnotes.append(Footnote.EXP_LONG)


@dataclass
class SubaruPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'subaru_global_2017_generated'})

  def init(self):
    if self.flags & SubaruFlags.HYBRID:
      self.dbc_dict = {Bus.pt: 'subaru_global_2020_hybrid_generated'}


@dataclass
class SubaruGen2PlatformConfig(SubaruPlatformConfig):
  def init(self):
    super().init()
    self.flags |= SubaruFlags.GLOBAL_GEN2
    if not (self.flags & SubaruFlags.LKAS_ANGLE):
      self.flags |= SubaruFlags.STEER_RATE_LIMITED


class CAR(Platforms):
  # Global platform
  SUBARU_ASCENT = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Ascent 2019-21", "All")],
    CarSpecs(wheelbase=2.89, steerRatio=13.5),
  )
  SUBARU_OUTBACK = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Outback 2020-22", "All", car_parts=CarParts.common([CarHarness.subaru_b]))],
    CarSpecs(wheelbase=2.67, steerRatio=17),
  )
  SUBARU_LEGACY = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Legacy 2020-22", "All", car_parts=CarParts.common([CarHarness.subaru_b]))],
    SUBARU_OUTBACK.specs,
  )
  SUBARU_IMPREZA = SubaruPlatformConfig(
    [
      SubaruCarDocs("Subaru Impreza 2017-19"),
      SubaruCarDocs("Subaru Crosstrek 2018-19", video="https://youtu.be/Agww7oE1k-s?t=26"),
      SubaruCarDocs("Subaru XV 2018-19", video="https://youtu.be/Agww7oE1k-s?t=26"),
    ],
    CarSpecs(wheelbase=2.67, steerRatio=15),
  )
  SUBARU_IMPREZA_2020 = SubaruPlatformConfig(
    [
      SubaruCarDocs("Subaru Impreza 2020-22"),
      SubaruCarDocs("Subaru Crosstrek 2020-23"),
      SubaruCarDocs("Subaru XV 2020-21"),
    ],
    CarSpecs(wheelbase=2.67, steerRatio=17),
    flags=SubaruFlags.STEER_RATE_LIMITED,
  )
  # TODO: is there an XV and Impreza too?
  SUBARU_CROSSTREK_HYBRID = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Crosstrek Hybrid 2020", car_parts=CarParts.common([CarHarness.subaru_b]))],
    CarSpecs(wheelbase=2.67, steerRatio=17),
    flags=SubaruFlags.HYBRID,
  )
  SUBARU_FORESTER = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Forester 2019-21", "All")],
    CarSpecs(wheelbase=2.67, steerRatio=17),
    flags=SubaruFlags.STEER_RATE_LIMITED,
  )
  SUBARU_FORESTER_HYBRID = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Forester Hybrid 2020")],
    SUBARU_FORESTER.specs,
    flags=SubaruFlags.HYBRID,
  )
  # Pre-global
  SUBARU_FORESTER_PREGLOBAL = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Forester 2017-18")],
    CarSpecs(wheelbase=2.67, steerRatio=20),
    {Bus.pt: 'subaru_forester_2017_generated'},
    flags=SubaruFlags.PREGLOBAL,
  )
  SUBARU_LEGACY_PREGLOBAL = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Legacy 2015-18")],
    CarSpecs(wheelbase=2.67, steerRatio=12.5),
    {Bus.pt: 'subaru_outback_2015_generated'},
    flags=SubaruFlags.PREGLOBAL,
  )
  SUBARU_OUTBACK_PREGLOBAL = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Outback 2015-17")],
    SUBARU_FORESTER_PREGLOBAL.specs,
    {Bus.pt: 'subaru_outback_2015_generated'},
    flags=SubaruFlags.PREGLOBAL,
  )
  SUBARU_OUTBACK_PREGLOBAL_2018 = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Outback 2018-19")],
    SUBARU_FORESTER_PREGLOBAL.specs,
    {Bus.pt: 'subaru_outback_2019_generated'},
    flags=SubaruFlags.PREGLOBAL,
  )
  # Angle LKAS
  SUBARU_FORESTER_2022 = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Forester 2022-24", "All", car_parts=CarParts.common([CarHarness.subaru_c]))],
    SUBARU_FORESTER.specs,
    flags=SubaruFlags.LKAS_ANGLE,
  )
  SUBARU_OUTBACK_2023 = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Outback 2023-25", "All", car_parts=CarParts.common([CarHarness.subaru_d]))],
    SUBARU_OUTBACK.specs,
    flags=SubaruFlags.LKAS_ANGLE,
  )
  SUBARU_ASCENT_2023 = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Ascent 2023", "All", car_parts=CarParts.common([CarHarness.subaru_d]))],
    SUBARU_ASCENT.specs,
    flags=SubaruFlags.LKAS_ANGLE,
  )
  SUBARU_LEGACY_2025 = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Legacy 2025", "All", car_parts=CarParts.common([CarHarness.subaru_d]))],
    SUBARU_OUTBACK.specs,
    flags=SubaruFlags.LKAS_ANGLE,
  )
  SUBARU_CROSSTREK_2025 = SubaruGen2PlatformConfig(
    [
      SubaruCarDocs("Subaru Crosstrek 2024-25", "All", car_parts=CarParts.common([CarHarness.subaru_d])),
      SubaruCarDocs("Subaru Impreza 2024-25", "All", car_parts=CarParts.common([CarHarness.subaru_d])),
    ],
    CarSpecs(wheelbase=2.67, steerRatio=13),
    flags=SubaruFlags.LKAS_ANGLE,
  )

# Measured on a 2021 Forester from stock EyeSight's own Cruise_Throttle and Cruise_RPM. The hold pair
# is the zero-pitch intercept per 1 m/s bin over 1.01M steady frames, two devices agreeing within
# 50 counts; below 8 m/s EyeSight never holds (no ACC under 20 mph), so the stock inactive values
# stay, and 38 m/s is the top of the corpus. The gains are the slope of stock's command above that
# hold against the pitch-corrected acceleration it achieved 300 ms later, per speed band, from the
# medians of 0.2 m/s^2 bins over 690k frames, and the coastdown from 98k free-rolling ones
# (~/projects/docs/subaru-forester-long-gains.md).
# Stock also steps its throttle by 170-480 counts the moment it starts accelerating (the step
# table) and closes the throttle to 808 outright by -0.7 m/s^2 at every speed (the decel floor).
# All the tables come from the same frames; swap them together.
_FORESTER_LONG: dict = {
  **_CROSSTREK_LONG,
  "THROTTLE_HOLD_BP": [0.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0, 38.0],
  "THROTTLE_HOLD_V": [1818, 1876, 1958, 1980, 2119, 2157, 2267, 2467, 2608, 2636, 2701, 2765, 2883, 2999, 3142, 3203, 3216],
  "RPM_HOLD_BP": [0.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0, 38.0],
  "RPM_HOLD_V": [600, 1066, 1095, 1116, 1152, 1169, 1193, 1264, 1334, 1456, 1611, 1677, 1788, 1982, 2156, 2326, 2452],
  "THROTTLE_GAIN_BP": [3.0, 5.5, 8.0, 11.0, 15.5, 21.5],  # m/s
  "THROTTLE_GAIN_V": [480, 615, 600, 895, 650, 780],
  "THROTTLE_STEP_BP": [3.0, 5.5, 8.0, 11.0, 15.5],  # m/s
  "THROTTLE_STEP_V": [173, 222, 447, 300, 0],
  # The shared envelope and the panda's gas ceiling, which Experimental mode asks for in a
  # pull-away (the 1.6 above was matched to the cruise profile and pinned the loop while the
  # car delivered 1.6 to 1.9: subaru-forester-long-gains.md). Stock pulls away at 2.2 to 2.4.
  "ACCEL_MAX": 2.0,  # m/s^2
  "RPM_GAIN_UP_BP": [3.0, 5.5, 8.0, 11.0, 15.5, 21.5],  # m/s
  "RPM_GAIN_UP_V": [210, 330, 450, 650, 1150, 1350],
  "RPM_GAIN_DOWN": 100,
  # Engine braking, measured the way the Crosstrek's was but on 98k frames: both pedals up for a
  # full second, cruise off, gravity removed, parked frames excluded. Roughly twice the Crosstrek's
  # from 3 to 12 m/s and slightly less above 20, peaking in the middle rather than rising with
  # speed, which is the CVT talling out as aero drag takes over. Creep at a standstill is the same.
  # The port credits this to the closed throttle before sizing the brake, so the old numbers had it
  # adding brake for decelerations the closed throttle already covered.
  "THR_DECEL_BP": [0.0,  1.0,  3.0,   5.0,   7.0,   9.0,   12.0,  16.0,  20.0,  24.0,  28.0],
  "THR_DECEL_V": [0.22, 0.05, -0.37, -0.47, -0.65, -0.71, -0.63, -0.55, -0.49, -0.47, -0.51],
}

# Stock EyeSight's own commands. From 8 to 21 m/s the throttle hold, its gain and the closed-throttle
# deceleration are grade corrected, from a 2020 Ascent's stock drive: the 2.4 turbo holds speed on a
# nearly flat 2100 to 2300 counts and barely engine-brakes with the throttle closed (-0.05 to -0.15 m/s^2
# where the Crosstrek makes -0.44). The rest is from comma's public segments, which carry no pitch and
# read the hold about 370 counts high on a hilly route: the RPM pair, the step, the low-speed gains, and
# the hold above 21 m/s as the public shape moved down to meet the measured one.
_ASCENT_LONG: dict = {
  **_CROSSTREK_LONG,
  "THROTTLE_HOLD_BP": [0.0, 8.0, 11.0, 13.0, 15.0, 17.0, 19.0, 21.0, 23.0, 25.0, 27.0, 29.0, 31.0, 34.0, 39.0],
  "THROTTLE_HOLD_V": [1818, 2000, 2100, 2180, 2220, 2260, 2270, 2300, 2391, 2465, 2591, 2704, 2842, 2996, 3260],
  "RPM_HOLD_BP": [0.0, 8.0, 11.0, 13.0, 15.0, 17.0, 19.0, 21.0, 23.0, 25.0, 27.0, 29.0, 31.0, 34.0, 39.0],
  "RPM_HOLD_V": [600, 1134, 1210, 1233, 1279, 1313, 1359, 1389, 1456, 1591, 1784, 1859, 2057, 2267, 2446],
  "THROTTLE_GAIN_BP": [1.5, 4.25, 6.75, 9.5, 13.25, 18.5, 25.75, 36.0],  # m/s
  "THROTTLE_GAIN_V": [848, 663, 881, 800, 980, 1050, 1100, 1125],
  "THROTTLE_STEP_BP": [1.5, 4.25, 6.75, 9.5, 13.25],  # m/s
  "THROTTLE_STEP_V": [319, 83, 112, 80, 0],
  "RPM_GAIN_UP_BP": [5.5, 11.75, 22.75],  # m/s
  "RPM_GAIN_UP_V": [397, 680, 824],
  "THR_DECEL_V": [0.25, 0.21, 0.0, 0.0, 0.0, -0.05, -0.05, -0.10, -0.15, -0.20, -0.25],
  # The panda's Ascent curve (SUBARU_ASCENT_MAX_GAS_LOOKUP, safety/modes/subaru.h). Stock EyeSight is above the shared
  # one on 6% of an Ascent's cruise frames and above this one on 1%; under stock the counts between the two never made
  # 2.0 m/s^2 (34 cars), and these tables put the curve at 1.9 at most on a flat road.
  "THROTTLE_MAX": 5000,
  "THROTTLE_MAX_BP": [0.0, 9.0, 36.0],  # m/s
  "THROTTLE_MAX_V": [2618, 3600, 5000],
  # The brake's own deceleration against its counts over 255 s of steady braking on a 2020 Ascent, stock and
  # openpilot, grade and the closed throttle's share removed: the shared line to about 430 counts, then weaker,
  # -2.93 m/s^2 at 592. 700 is the panda's cap for this car (safety/modes/subaru.h), under the 729 stock reaches.
  "BRAKE_MAX": 700,
  "BRAKE_LOOKUP_BP": [-3.35, -2.25, 0.0],  # m/s^2
  "BRAKE_LOOKUP_V": [700, 435, 0],
}

# Stock EyeSight's own commands on a 2023 Forester, grade corrected, to 18 m/s: the throttle hold is the
# 2019-21 car's within 130 counts, but its camera holds 180 to 400 more Cruise_RPM, asks about a third more
# throttle per m/s^2 at 15 m/s, and the car decelerates 0.1 to 0.3 m/s^2 with the throttle closed where the
# 2019-21 car makes 0.4 to 0.7. Above 18 m/s the RPM hold stays level until the 2019-21 table passes it.
_FORESTER_2022_LONG: dict = {
  **_FORESTER_LONG,
  "THROTTLE_HOLD_V": [1818, 1985, 2000, 2080, 2100, 2200, 2267, 2467, 2608, 2636, 2701, 2765, 2883, 2999, 3142, 3203, 3216],
  "RPM_HOLD_V": [600, 1255, 1305, 1385, 1447, 1560, 1560, 1560, 1600, 1750, 1890, 2020, 2130, 2240, 2350, 2450, 2550],
  "THROTTLE_GAIN_V": [480, 530, 620, 760, 880, 780],
  "RPM_GAIN_UP_V": [210, 290, 400, 510, 560, 700],
  "THR_DECEL_V": [0.22, 0.05, -0.08, -0.12, -0.18, -0.25, -0.25, -0.23, -0.22, -0.25, -0.25],
}

# FB25D 2.5L on 2021-23 Crosstrek Sport/Limited (holds ~250-300 RPM lower than 2.0L at highway speed).
_CROSSTREK_25_LONG: dict = {
  **_CROSSTREK_LONG,
  "THROTTLE_HOLD_BP": [0.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0],
  "THROTTLE_HOLD_V": [1818, 1875, 1980, 2040, 2100, 2160, 2215, 2260, 2350, 2515, 2640, 2655, 2665, 2760, 2905, 3015, 3045],
  "RPM_HOLD_BP": [0.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0],
  "RPM_HOLD_V": [600, 1050, 1075, 1085, 1105, 1120, 1130, 1185, 1225, 1270, 1390, 1510, 1600, 1715, 1865, 2090, 2190],
  "THROTTLE_GAIN_BP": [3.0, 5.5, 8.0, 11.0, 15.5, 21.5],  # m/s
  "THROTTLE_GAIN_V": [410, 545, 760, 860, 880, 900],
  "THROTTLE_STEP_BP": [3.0, 5.5, 8.0, 11.0, 15.5],  # m/s
  "THROTTLE_STEP_V": [120, 140, 120, 130, 0],
  "RPM_GAIN_UP_BP": [3.0, 5.5, 8.0, 11.0, 15.5, 21.5, 29.5],  # m/s
  "RPM_GAIN_UP_V": [115, 285, 495, 770, 1090, 1365, 1460],
  "RPM_GAIN_DOWN": 150,
}

# 2017-19 Impreza and 2018-19 Crosstrek (2.0L FB20D).
_IMPREZA_LONG: dict = {
  **_CROSSTREK_LONG,
  # The panda's own curve for this car (SUBARU_IMPREZA_MAX_GAS_*_LOOKUP, safety/modes/subaru.h). By the hold, step and
  # gain below, the shared one measured on a 2021 Crosstrek is worth up to 2.6 m/s^2 here, at 5.5 m/s.
  "THROTTLE_MAX_BP": [0.0, 6.5, 9.0, 19.0, 31.0],  # m/s
  "THROTTLE_MAX_V": [2600, 2785, 3130, 3650, 4020],  # counts
  "THROTTLE_HOLD_BP": [0.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0],
  "THROTTLE_HOLD_V": [1818, 2050, 2060, 2100, 2210, 2300, 2410, 2440, 2475, 2555, 2620, 2650, 2690, 2795, 2835, 2855, 2870],
  "RPM_HOLD_BP": [0.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0],
  "RPM_HOLD_V": [600, 1100, 1100, 1105, 1135, 1175, 1240, 1295, 1335, 1415, 1545, 1635, 1760, 2005, 2225, 2410, 2550],
  "THROTTLE_GAIN_BP": [3.0, 5.5, 8.0, 11.0, 15.5, 21.5, 29.5],  # m/s
  "THROTTLE_GAIN_V": [415, 360, 525, 655, 680, 620, 650],
  "THROTTLE_STEP_BP": [3.0, 5.5, 8.0, 11.0, 15.5],  # m/s
  "THROTTLE_STEP_V": [0, 50, 225, 195, 0],
  "RPM_GAIN_UP_BP": [3.0, 5.5, 8.0, 11.0, 15.5, 21.5, 29.5],  # m/s
  "RPM_GAIN_UP_V": [180, 460, 555, 720, 970, 1310, 1950],
}

# A 2019 Outback 3.6R, from 12 minutes of stock cruise with the grade removed (34 of driving, to 28 m/s):
# the hold pair, and the throttle and RPM it adds per m/s^2 above 8 m/s, two to three and a half times
# the Forester's. Stock tops out near 4700 counts. The ceiling is three points, the same three the panda
# holds (safety/modes/subaru_preglobal.h): 2618 at 3 m/s (matching gen1's 0 m/s +2.0 m/s^2 floor, since
# stock's 2330 crawl pinned 96% of openpilot pull-aways around +0.8 to +1.0 m/s^2; 2618 yields ~+1.3 to
# +1.4 m/s^2 on the H6) and stock's maxima at 8 and 15.5 m/s. The hold, the throttle gain to 23 m/s and
# the closed-throttle deceleration to 10 m/s are the car's response to openpilot's own commands over 29
# minutes with no pedal, two longitudinal maneuver runs among them; the top gain point is stock's and the
# rest of the coastdown the Forester's. The public 2018-19 Outbacks, on other engine firmware, hold on the
# Forester's pair instead, so this entry is keyed on the engine.
_OUTBACK_H6_LONG: dict = {
  **_FORESTER_LONG,
  "THROTTLE_MAX": 4590,
  "THROTTLE_MAX_BP": [3.0, 8.0, 15.5],  # m/s
  "THROTTLE_MAX_V": [2618, 4090, 4590],
  "THROTTLE_HOLD_BP": [0.0, 4.25, 6.75, 9.5, 11.0, 13.0, 15.0, 16.0, 18.0, 20.0, 22.0, 24.0, 28.0, 31.0],
  "THROTTLE_HOLD_V": [1818, 1915, 2065, 2170, 2220, 2232, 2340, 2400, 2480, 2715, 2850, 2970, 3060, 3130],
  "RPM_HOLD_BP": [0.0, 8.0, 10.0, 20.0, 23.0, 25.0, 27.0, 29.0, 31.0, 33.0, 35.0, 37.0],
  "RPM_HOLD_V": [600, 1066, 1150, 1150, 1221, 1322, 1381, 1495, 1610, 1725, 1840, 1955],
  "THROTTLE_GAIN_BP": [1.5, 3.0, 5.5, 9.5, 13.25, 18.5, 25.75],  # m/s
  "THROTTLE_GAIN_V": [400, 440, 830, 1280, 1755, 2410, 2400],
  "THROTTLE_STEP_BP": [3.0, 5.5, 9.5, 13.25, 18.5],  # m/s
  "THROTTLE_STEP_V": [173, 222, 0, 214, 0],
  "RPM_GAIN_UP_BP": [3.0, 5.5, 9.5, 13.25, 18.5, 25.75],  # m/s
  "RPM_GAIN_UP_V": [210, 330, 290, 450, 870, 960],
  "THR_DECEL_V": [0.22, 0.05, -0.45, -0.50, -0.65, -0.80, -0.63, -0.55, -0.49, -0.47, -0.51],
}
# 2017-18 Forester matches 2019-21 throttle hold, but holds ~100-150 higher RPM above 18 m/s.
_FORESTER_PREGLOBAL_LONG: dict = {
  **_FORESTER_LONG,
  "RPM_HOLD_V": [600, 1066, 1095, 1116, 1152, 1200, 1275, 1390, 1495, 1590, 1705, 1810, 1910, 2020, 2156, 2326, 2452],
}
OUTBACK_H6_ENGINE_FW = (b'\xc4\xa3\x40\x40\x07', b'\xb4\x2b\x40\x70\x07')
IMPREZA_2020_ENGINE_25_BYTE = 0x22

# 2018-19 Outback 2.5i (FB25 CVT): lower engine braking and highway hold than Forester,
# with THROTTLE_DECEL_FLOOR matched to -THR_DECEL from 9 m/s so throttle closes before braking.
_OUTBACK_25_LONG: dict = {
  **_FORESTER_LONG,
  "THROTTLE_HOLD_V": [1818, 1876, 1958, 1980, 2030, 2030, 2110, 2180, 2245, 2245, 2310, 2374, 2492, 2608, 2751, 2812, 2825],
  "THROTTLE_GAIN_V": [480, 615, 600, 895, 1250, 1550],
  "THR_DECEL_V": [0.22, 0.15, -0.17, -0.21, -0.31, -0.33, -0.34, -0.35, -0.33, -0.37, -0.39],
  "THROTTLE_DECEL_FLOOR_BP": [5.0, 8.0, 9.0, 12.0, 16.0, 20.0, 24.0, 28.0],  # m/s
  "THROTTLE_DECEL_FLOOR_V": [0.15, 0.25, 0.33, 0.34, 0.35, 0.33, 0.37, 0.39],
}

LONG_TUNE: dict = {
  CAR.SUBARU_IMPREZA_2020: dict(_CROSSTREK_LONG),   # 2.0L default; 2.5L selected via ENGINE_25
  CAR.SUBARU_IMPREZA:      dict(_IMPREZA_LONG),
  CAR.SUBARU_FORESTER:     dict(_FORESTER_LONG),    # hold pair measured, 2021 Forester; the rest inherited
  CAR.SUBARU_ASCENT:       dict(_ASCENT_LONG),      # hold, gains, step and coastdown measured; the rest inherited
  CAR.SUBARU_OUTBACK_PREGLOBAL_2018: dict(_OUTBACK_25_LONG),  # 3.6R selects _OUTBACK_H6_LONG in long_tune()
  # UNMEASURED - inherited: the pre-global port as the 2018-19 Outback drives it
  CAR.SUBARU_OUTBACK_PREGLOBAL: dict(_FORESTER_LONG),
  CAR.SUBARU_LEGACY_PREGLOBAL: dict(_FORESTER_LONG),
  CAR.SUBARU_FORESTER_PREGLOBAL: dict(_FORESTER_PREGLOBAL_LONG),
  # its camera's ES_Brake, ES_Distance and ES_Status are the gen1 frames bit for bit (50 public segments)
  CAR.SUBARU_FORESTER_2022: dict(_FORESTER_2022_LONG),
}


def long_tune(candidate, flags=0) -> dict:
  """The longitudinal tables for a platform. An entry in LONG_TUNE is what enables openpilot longitudinal.

  Cars without one - most preglobal, gen2, hybrid, angle-LKAS - still build CarParams and
  CarControllerParams for the lateral limits, so this falls back rather than raising. They never
  read a value from it."""
  if candidate in (CAR.SUBARU_OUTBACK_PREGLOBAL, CAR.SUBARU_OUTBACK_PREGLOBAL_2018) and flags & SubaruFlags.ENGINE_H6:
    return _OUTBACK_H6_LONG
  if candidate == CAR.SUBARU_IMPREZA_2020 and flags & SubaruFlags.ENGINE_25:
    return _CROSSTREK_25_LONG
  return LONG_TUNE.get(candidate, _CROSSTREK_LONG)


# the angle LKAS platforms driven on the angle port; the rest stay dashcam
ANGLE_LKAS_CARS = (CAR.SUBARU_CROSSTREK_2025, CAR.SUBARU_FORESTER_2022, CAR.SUBARU_OUTBACK_2023, CAR.SUBARU_ASCENT_2023)

SUBARU_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.APPLICATION_DATA_IDENTIFICATION)
SUBARU_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.APPLICATION_DATA_IDENTIFICATION)

# The EyeSight ECU takes 10s to respond to SUBARU_VERSION_REQUEST properly,
# log this alternate manufacturer-specific query
SUBARU_ALT_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(0xf100)
SUBARU_ALT_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + \
  p16(0xf100)

FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"(?:[\x00-\xff]{4,5}|[\x00-\xff]{8}|[\x00-\xff]{10})",
  requests=[
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, SUBARU_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.eps, Ecu.fwdCamera, Ecu.engine, Ecu.transmission],
      logging=True,
    ),
    # Non-OBD requests
    # Some Eyesight modules fail on TESTER_PRESENT_REQUEST
    # TODO: check if this resolves the fingerprinting issue for the 2023 Ascent and other new Subaru cars
    Request(
      [SUBARU_VERSION_REQUEST],
      [SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.fwdCamera],
      bus=0,
    ),
    Request(
      [SUBARU_ALT_VERSION_REQUEST],
      [SUBARU_ALT_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.fwdCamera],
      bus=0,
      logging=True,
    ),
    Request(
      [StdQueries.DEFAULT_DIAGNOSTIC_REQUEST, StdQueries.TESTER_PRESENT_REQUEST, SUBARU_VERSION_REQUEST],
      [StdQueries.DEFAULT_DIAGNOSTIC_RESPONSE, StdQueries.TESTER_PRESENT_RESPONSE, SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.fwdCamera],
      bus=0,
      logging=True,
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, SUBARU_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.eps, Ecu.fwdCamera, Ecu.engine, Ecu.transmission],
      bus=0,
    ),
    # GEN2 powertrain bus query
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, SUBARU_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.eps, Ecu.fwdCamera, Ecu.engine, Ecu.transmission],
      bus=1,
      obd_multiplexing=False,
    ),
  ],
  # We don't get the EPS from non-OBD queries on GEN2 cars. Note that we still attempt to match when it exists
  non_essential_ecus={
    Ecu.eps: [c for c in CAR if c.config.flags & SubaruFlags.GLOBAL_GEN2],
  }
)

DBC = CAR.create_dbc_map()
