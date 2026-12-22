#!/usr/bin/env python3
"""Boots the built comma 3 firmware on an emulated board and drives it as a Subaru Global (gen1) car.

scons must have built the firmware. Skipped without `pip install unicorn pyelftools`.
"""
import struct
import unittest

try:
  from comma3_emulator import Comma3, CAN
except ImportError:
  Comma3 = None

from opendbc.can import CANPacker
from panda import Panda, pack_can_buffer, unpack_can_buffer

SUBARU, SILENT, NOOUTPUT = 11, 0, 19
MAIN, ALT, CAM = 0, 1, 2
REQ, RESP, BUF = 0x2004F000, 0x2004F100, 0x2004F400  # unused SRAM2

FAULT = {"unused_irq": 1 << 1, "cpu": 1 << 9, "ram": 1 << 10, "flash": 1 << 11, "readback": 1 << 13, "clock": 1 << 16,
         "register": 1 << 18, "adc": 1 << 24, "watchdog": 1 << 26, "mpu": 1 << 28, "timer": 1 << 29}


def subaru_checksum(addr, dat):
  return (sum(dat[1:]) + (addr & 0xFF) + (addr >> 8)) & 0xFF


class EmulatedFlasher:
  """the USB side of the bootstub, calling its handlers directly"""
  def __init__(self, dev):
    self.dev = dev
    self.erased = []

  def controlRead(self, request_type, request, value, index, length, timeout=0):
    self.dev.uc.mem_write(REQ, struct.pack("<BHHH", request, value, index, length))
    n = self.dev.call("comms_control_handler", REQ, RESP, elf="bootstub")
    return bytes(self.dev.uc.mem_read(RESP, n))

  def controlWrite(self, request_type, request, value, index, data, timeout=0, expect_disconnect=False):
    if request == 0xb2:
      self.erased.append(value)
    if request != 0xd8:
      self.controlRead(request_type, request, value, index, 0)

  def bulkWrite(self, endpoint, data, timeout=0):
    for i in range(0, len(data), 64):
      self.dev.uc.mem_write(BUF, data[i:i + 64])
      self.dev.call("comms_endpoint2_write", BUF, len(data[i:i + 64]), elf="bootstub")


class EmulatedDFU:
  def __init__(self):
    self.flash = bytearray(b"\xff" * 0x8000)
    self.erased = []
    self.jumped = None
    self.ptr = 0

  def getStringDescriptor(self, i, _):
    return "@Internal Flash  /0x08000000/04*016Kg,01*064Kg,011*128Kg" if i == 4 else None

  def controlRead(self, request_type, request, value, index, length):
    return b"\0" * length

  def controlWrite(self, request_type, request, value, index, data):
    if request != 1:
      return
    if value == 0:
      addr = struct.unpack("<I", data[1:5])[0]
      if data[0] == 0x41:
        self.erased.append(addr)
      else:
        self.ptr = addr
    elif len(data):
      a = self.ptr - 0x08000000 + (value - 2) * 2048
      self.flash[a:a + len(data)] = data
    else:
      self.jumped = self.ptr

  def close(self):
    pass


@unittest.skipIf(Comma3 is None, "needs unicorn and pyelftools")
class TestComma3(unittest.TestCase):
  def setUp(self):
    self.dev = Comma3()
    self.packer = CANPacker("subaru_global_2017_generated")
    self.counters = {}

  def needs_debug_build(self):
    if b"-DEBUG" not in self.dev.app:
      self.skipTest("the fault injection commands are only in debug builds")

  def boot(self):
    assert self.dev.boot(), "never reached the main loop"

  def control(self, request, p1=0, p2=0, length=0x40):
    self.dev.uc.mem_write(REQ, struct.pack("<BHHH", request, p1, p2, length))
    n = self.dev.call("comms_control_handler", REQ, RESP)
    return bytes(self.dev.uc.mem_read(RESP, n))

  def health(self):
    a = Panda.HEALTH_STRUCT.unpack(self.control(0xd2))
    return {"blocked": a[3], "faults": a[7], "controls": bool(a[8] & Panda.HEALTH_FLAG_CONTROLS_ALLOWED), "harness": a[9], "mode": a[10],
            "ignition": bool(a[8] & Panda.HEALTH_FLAG_IGNITION_LINE), "rx_invalid": bool(a[8] & Panda.HEALTH_FLAG_SAFETY_RX_CHECKS_INVALID),
            "heartbeat_lost": bool(a[8] & Panda.HEALTH_FLAG_HEARTBEAT_LOST), "voltage": a[1]}

  def msg(self, name, values=None):
    c = self.counters[name] = (self.counters.get(name, -1) + 1) % 16
    addr, dat, _ = self.packer.make_can_msg(name, 0, {**(values or {}), "COUNTER": c})
    dat = bytearray(dat)
    dat[0] = subaru_checksum(addr, dat)
    return addr, bytes(dat)

  def rx(self, bus, addr, dat):
    self.dev.can_rx[bus].append((addr, dat))
    self.dev.call(f"CAN{bus + 1}_RX0_IRQHandler")

  def tx(self, addr, dat, bus=MAIN):
    """send over USB like pandad, returns what went out on the wire"""
    self.dev.can_tx.clear()
    buf = bytes(pack_can_buffer([(addr, dat, bus)])[0])
    self.dev.uc.mem_write(BUF, buf)
    self.dev.call("comms_can_write", BUF, len(buf))
    return list(self.dev.can_tx)

  def car(self, engaged=False, brake=False):
    self.rx(MAIN, *self.msg("Throttle"))
    self.rx(MAIN, *self.msg("Steering_Torque"))
    self.rx(MAIN, *self.msg("Wheel_Speeds", dict.fromkeys(("FR", "FL", "RR", "RL"), 20)))
    self.rx(MAIN, *self.msg("Brake_Status", {"Brake": brake}))
    self.rx(MAIN, *self.msg("CruiseControl", {"Cruise_Activated": engaged}))

  def subaru(self):
    self.boot()
    self.dev.tick()
    self.control(0xf3, 0)
    self.control(0xdc, SUBARU, 0)
    self.assertEqual(self.health()["mode"], SUBARU)

  def engage(self):
    self.control(0xf3, 1)
    self.car(False)
    self.car(True)

  def steer(self, torque, req=1):
    self.dev.time_us += 20e3
    return self.tx(*self.msg("ES_LKAS", {"LKAS_Output": torque, "LKAS_Request": req}))

  # ---- boot

  def test_boot(self):
    self.boot()
    h = self.health()
    self.assertEqual(self.control(0xc1), Panda.HW_TYPE_DOS)
    self.assertEqual((h["mode"], h["controls"], h["faults"], h["harness"]), (SILENT, False, 0, Panda.HARNESS_STATUS_NORMAL))
    self.assertTrue(h["ignition"])
    self.assertAlmostEqual(h["voltage"], 12000, delta=50)
    self.assertFalse(self.relay())

  def test_signature_is_checked(self):
    self.dev = Comma3(flash_patch=lambda app: app.__setitem__(5000, app[5000] ^ 1))
    self.assertTrue(self.dev.boot_to("bootstub", "soft_flasher_start"), "a modified app has to stay in the bootstub")

  def test_recover_over_dfu(self):
    """what pandad does first on every reflash, against the ST ROM's DFU protocol (AN3156)"""
    from panda import PandaDFU
    from panda.python.constants import McuType
    from panda.python.usb import STBootloaderUSBHandle
    rom = EmulatedDFU()
    dfu = PandaDFU.__new__(PandaDFU)
    dfu._context = None
    dfu._handle = STBootloaderUSBHandle(None, rom)
    dfu._mcu_type = dfu._handle.get_mcu_type()
    self.assertEqual(dfu._mcu_type, McuType.F4)
    dfu.recover()
    self.assertEqual(rom.erased, [0x08000000, 0x08004000])
    bootstub = bytes(self.dev.uc.mem_read(0x08000000, 0x4000))
    self.assertEqual(bytes(rom.flash[:len(bootstub)]).replace(b"\xff", b"\0"), bootstub.replace(b"\xff", b"\0"))
    self.assertEqual(rom.jumped, 0x08000000)
    dfu.close()

  def test_update_over_usb(self):
    """python's flash_static against the real bootstub, starting from a device that only has the bootstub"""
    from panda.python.constants import McuType
    new_app = bytes(self.dev.app)
    self.dev.uc.mem_write(0x08004000, b"\xff" * len(new_app))
    self.dev.boot_to("bootstub", "soft_flasher_start")
    handle = EmulatedFlasher(self.dev)
    Panda.flash_static(handle, new_app, McuType.F4)
    self.assertEqual(handle.erased, [1, 2, 3, 4], "64K after three 16K sectors")
    self.assertEqual(bytes(self.dev.uc.mem_read(0x08004000, len(new_app))), new_app)

  def test_idle_has_no_faults(self):
    self.subaru()
    for _ in range(20):
      self.control(0xf3, 0)
      self.dev.second()
    self.assertEqual(self.health()["faults"], 0)
    self.assertEqual(self.dev.mpu_violations, [])
    self.assertEqual(self.dev.resets, 0)

  def relay(self):
    odr = self.dev.regs[0x40020800 + 0x14]
    return not (odr >> 11) & 1 or not (odr >> 10) & 1

  # ---- safety, on the real binary

  def test_steering(self):
    self.subaru()
    self.assertTrue(self.relay())
    self.car()
    self.assertEqual(self.steer(50), [], "steering without cruise")
    self.assertEqual(len(self.steer(0, req=0)), 1)
    self.engage()
    self.assertTrue(self.health()["controls"])
    for t in range(50, 301, 50):
      sent = self.steer(t)
      self.assertEqual(len(sent), 1, t)
      self.assertEqual(sent[0][:3], (0, 0x122, 8))
    self.assertEqual(self.steer(351 + 50), [], "rate limit")
    self.assertEqual(self.dev.mpu_violations, [])

  def test_torque_limit(self):
    self.subaru()
    self.engage()
    t = 0
    while t < 2000:
      t += 50
      self.control(0xf3, 1)
      self.dev.time_us += 100e3
      if not self.steer(t):
        break
    # the safety code resets after a violation, so the limit is the last value before it
    self.assertEqual(t, 2000)
    self.assertEqual(self.steer(2048), [])

  def test_wrong_address_and_bus(self):
    self.subaru()
    self.engage()
    self.assertEqual(self.tx(0x123, b"\x00" * 8), [])
    self.assertEqual(self.tx(0x122, b"\x00" * 8, bus=CAM), [])
    self.assertEqual(self.tx(*self.msg("ES_Brake", {"Brake_Pressure": 100})), [], "braking isn't allowed on stock 1.0")
    self.assertGreaterEqual(self.health()["blocked"], 3)

  def test_disengage(self):
    for reason in ("brake", "cancel", "heartbeat"):
      with self.subTest(reason):
        self.setUp()
        self.subaru()
        self.engage()
        self.assertEqual(len(self.steer(50)), 1)
        if reason == "brake":
          self.car(True, brake=True)
        elif reason == "cancel":
          self.car(False)
        else:
          # pandad stops
          for _ in range(6):
            self.dev.second()
          h = self.health()
          self.assertEqual((h["mode"], h["heartbeat_lost"]), (SILENT, True))
          self.assertFalse(self.relay())
        self.assertFalse(self.health()["controls"])
        self.assertEqual(self.steer(50), [])

  def test_can_lost(self):
    self.subaru()
    self.engage()
    for _ in range(3):
      self.control(0xf3, 1)
      self.dev.second()
    h = self.health()
    self.assertTrue(h["rx_invalid"])
    self.assertFalse(h["controls"])

  def test_forwarding(self):
    self.subaru()
    for src, dst, addr, forwarded in ((CAM, MAIN, 0x220, True), (CAM, MAIN, 0x122, False), (CAM, MAIN, 0x321, False), (MAIN, CAM, 0x40, True)):
      self.dev.can_tx.clear()
      dat = bytes(range(8))
      self.rx(src, addr, dat)
      self.assertEqual(self.dev.can_tx, [(dst, addr, 8, dat)] if forwarded else [], hex(addr))

  def test_received_frames(self):
    self.boot()
    self.control(0xc0)
    sent = [(0x123, bytes(range(8))), (0x7ff, b"\xaa"), (0x10, b"")]
    for a, d in sent:
      self.rx(ALT, a, d)
    n = self.dev.call("comms_can_read", BUF, 0x200)
    got, rest = unpack_can_buffer(bytes(self.dev.uc.mem_read(BUF, n)))
    self.assertEqual([(a, bytes(d), b) for a, d, b in got], [(a, d, ALT) for a, d in sent])
    self.assertEqual(len(rest), 0)

  def test_flipped_harness(self):
    self.dev.sbu_mV = [0, 300]
    self.subaru()
    self.dev.can_tx.clear()
    self.rx(MAIN, 0x220, b"\x01" * 8)  # CAN1 is the camera now
    self.assertEqual(self.dev.can_tx, [(CAM, 0x220, 8, b"\x01" * 8)])
    self.assertEqual(self.health()["harness"], Panda.HARNESS_STATUS_FLIPPED)

  # ---- every self check has to catch its failure

  def check_fault(self, name, break_it, seconds=4):
    self.subaru()
    self.control(0xf3, 0)
    self.dev.second()
    self.assertEqual(self.health()["faults"], 0)
    break_it()
    for _ in range(seconds):
      self.control(0xf3, 0)
      self.dev.second()
    self.assertTrue(self.health()["faults"] & FAULT[name], hex(self.health()["faults"]))

  def test_fault_clock(self):
    for hz in (64000, 8000):
      with self.subTest(hz):
        self.setUp()
        self.check_fault("clock", lambda hz=hz: setattr(self.dev, "lsi_hz", hz))

  def test_no_clock_fault_over_lsi_spec(self):
    for hz in (17000, 47000):
      with self.subTest(hz):
        self.setUp()
        self.dev.lsi_hz = hz
        self.subaru()
        for _ in range(4):
          self.control(0xf3, 0)
          self.dev.second()
        self.assertEqual(self.health()["faults"], 0)

  def test_fault_adc(self):
    self.check_fault("adc", lambda: setattr(self.dev, "avdd_mV", 2800))

  def test_fault_register(self):
    self.check_fault("register", lambda: self.dev.regs.__setitem__(CAN[0] + 0x14, 0))

  def test_fault_relay_readback(self):
    self.check_fault("readback", lambda: setattr(self.dev, "relay_stuck", True))

  def test_fault_cpu_ram_flash_injected(self):
    self.needs_debug_build()
    for i, name in enumerate(("cpu", "ram")):
      with self.subTest(name):
        self.setUp()
        self.check_fault(name, lambda i=i: self.control(0xed, i))

  def test_fault_flash_changed(self):
    def corrupt():
      self.dev.uc.mem_write(0x08004000 + 9000, bytes([self.dev.app[9000] ^ 4]))
    self.check_fault("flash", corrupt, seconds=2 * len(self.dev.app) // (8 * 256) + 2)

  def test_fault_write_outside_safety_code(self):
    self.needs_debug_build()
    self.check_fault("mpu", lambda: self.control(0xee))
    self.assertEqual(len(self.dev.mpu_violations), 1)

  def test_mpu_regions(self):
    self.boot()
    self.assertEqual(self.dev.mpu[0][0], self.dev.sym["main"]["safety_start"])
    self.assertEqual(self.dev.mpu[1][0], self.dev.sym["main"]["stack_guard"])

  def test_lost_frames_are_counted(self):
    self.boot()
    self.dev.can_overrun[MAIN] = True
    self.dev.can_rx[MAIN] = [(0x40, b"")] * 2
    self.rx(MAIN, 0x40, b"")
    h = Panda.CAN_HEALTH_STRUCT.unpack(self.control(0xc2, 0))
    self.assertEqual((h[12], h[14]), (1, 3))  # lost, received
    self.assertFalse(self.dev.can_overrun[MAIN])

  def test_ram_test_is_transparent(self):
    self.boot()
    before = bytes(self.dev.uc.mem_read(0x20020000, 0x20000))
    for _ in range(40):
      self.dev.call("self_test_tick")
    self.assertEqual(before, bytes(self.dev.uc.mem_read(0x20020000, 0x20000)))
    self.assertEqual(self.health()["faults"], 0)


class TestCrosstrek2019(TestComma3):
  """openpilot's own 2018-19 Crosstrek port on top of the emulated firmware, with the full loop:
  car and EyeSight frames -> CarState -> CarController -> USB -> safety code -> frames on the wire"""

  ALPHA_LONG = False

  def setUp(self):
    super().setUp()
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.car_helpers import interfaces
    from opendbc.car.subaru.values import CAR
    self.structs = structs
    fingerprint = gen_empty_fingerprint()
    fingerprint[MAIN][0x228] = 8  # Limited trim: blind spot monitoring
    fingerprint[CAM][0x323] = 8  # and dash messages on the center screen
    CarInterface = interfaces[CAR.SUBARU_IMPREZA]
    self.CP = CarInterface.get_params(CAR.SUBARU_IMPREZA, fingerprint, [], alpha_long=self.ALPHA_LONG, is_release=False, docs=False)
    self.CI = CarInterface(self.CP)
    self.frame = 0
    self.sent = []

  def step(self, engaged=True, brake=False, torque=0., driver_torque=0, cancel=False, aeb=False):
    """10ms of driving, the car and EyeSight send at their real rates"""
    f = self.frame
    frames = [(MAIN, *self.msg("Throttle"))]
    if f % 2 == 0:
      frames += [(MAIN, *self.msg("Steering_Torque", {"Steer_Torque_Sensor": driver_torque})),
                 (MAIN, *self.msg("Wheel_Speeds", dict.fromkeys(("FR", "FL", "RR", "RL"), 80))),
                 (MAIN, *self.msg("Brake_Status", {"Brake": brake}))]
    if f % 5 == 0:
      frames += [(MAIN, *self.msg("CruiseControl", {"Cruise_On": 1, "Cruise_Activated": engaged and f > 5})),
                 (CAM, *self.msg("ES_Distance")), (CAM, *self.msg("ES_Status")),
                 (CAM, *self.msg("ES_Brake", {"AEB_Status": 8, "Brake_Pressure": 400} if aeb else {}))]
    if f % 10 == 0:
      frames += [(MAIN, *self.msg("Dashlights")), (MAIN, *self.msg("BodyInfo")), (MAIN, *self.msg("Transmission")),
                 (CAM, *self.msg("ES_DashStatus")), (CAM, *self.msg("ES_LKAS_State")), (CAM, *self.msg("ES_Infotainment"))]
    if f % 2 == 1:
      frames.append((CAM, *self.msg("ES_LKAS")))  # EyeSight's own steering, has to be replaced

    self.forwarded = []
    for bus, addr, dat in frames:
      self.dev.can_tx.clear()
      self.rx(bus, addr, dat)
      self.forwarded += [(b, a) for b, a, _, _ in self.dev.can_tx]

    if f % 10 == 0:
      self.control(0xf3, 1)
    # this step's 10ms, and the 8Hz tick when it's due
    self.t0 = getattr(self, "t0", self.dev.time_us)
    self.dev.time_us = max(self.dev.time_us, self.t0 + (f + 1) * 10e3)
    if (f + 1) * 10 // 125 != f * 10 // 125:
      self.dev.tick(wait=False)

    CS = self.CI.update([(f * 10_000_000, [(addr, dat, bus) for bus, addr, dat in frames])])
    CC = self.structs.CarControl()
    CC.enabled = CC.latActive = CS.cruiseState.enabled and not CS.brakePressed
    CC.actuators.torque = torque
    CC.cruiseControl.cancel = cancel
    _, sends = self.CI.apply(CC.as_reader() if hasattr(CC, "as_reader") else CC, f * 10_000_000)
    for addr, dat, bus in sends:
      wire = self.tx(addr, bytes(dat), bus)
      self.sent.append((f, addr, bus, bool(wire)))
      if addr == 0x122 and wire:
        self.wire_steer = wire[0]
    self.frame += 1
    return CS

  def test_params(self):
    CP = self.CP
    self.assertFalse(CP.dashcamOnly)
    self.assertEqual((CP.safetyConfigs[0].safetyModel, CP.safetyConfigs[0].safetyParam), ("subaru", 64))  # 64 only matters with the toggle on
    self.assertTrue(CP.enableBsm if hasattr(CP, "enableBsm") else True)
    # with the toggle off, EyeSight keeps the gas and the brakes
    self.assertFalse(CP.openpilotLongitudinalControl)

  def test_drive(self):
    self.subaru()
    for i in range(400):
      # to full torque one way, then the other
      CS = self.step(torque=1. if i < 200 else -1.)
    self.assertTrue(CS.cruiseState.enabled)
    self.assertEqual([x for x in self.sent if not x[3]], [], "the firmware blocked something openpilot sent")
    self.assertEqual({a for _, a, _, _ in self.sent}, {0x122, 0x321, 0x322, 0x323})
    h = self.health()
    self.assertTrue(h["controls"])
    self.assertEqual((h["blocked"], h["faults"], h["rx_invalid"]), (0, 0, False))
    self.assertEqual(self.dev.mpu_violations, [])

  def test_driver_override(self):
    self.subaru()
    for _ in range(150):
      self.step(torque=1.)
    for _ in range(100):
      self.step(torque=1., driver_torque=-300)
    self.assertEqual([x for x in self.sent if not x[3]], [])
    self.assertEqual(self.health()["blocked"], 0)

  def test_brake_and_cancel(self):
    self.subaru()
    for _ in range(100):
      self.step(torque=0.5)
    self.assertTrue(self.health()["controls"])
    for _ in range(10):
      self.step(engaged=False, brake=True, torque=0.5, cancel=True)
    self.assertFalse(self.health()["controls"])
    self.assertIn(0x221, {a for _, a, _, ok in self.sent if ok}, "cancel has to reach the car")

  def test_eyesight_keeps_braking(self):
    """steering only: EyeSight's gas, brake and AEB frames pass through, its steering and dash frames don't"""
    self.subaru()
    seen = set()
    for i in range(120):
      CS = self.step(torque=0.5, aeb=i > 60)
      seen |= set(self.forwarded)
    self.assertTrue(CS.stockAeb)
    self.assertLessEqual({(MAIN, 0x220), (MAIN, 0x221), (MAIN, 0x222)}, seen)
    self.assertFalse({(MAIN, 0x122), (MAIN, 0x321), (MAIN, 0x322), (MAIN, 0x323)} & seen)


class TestCrosstrek2019Autospeed(TestCrosstrek2019):
  """the same loop with the alpha longitudinal toggle on: openpilot has the gas and brakes, EyeSight keeps its AEB"""
  ALPHA_LONG = True

  def subaru(self):
    self.boot()
    self.dev.tick()
    self.control(0xf3, 0)
    self.control(0xdc, SUBARU, self.CP.safetyConfigs[0].safetyParam)
    self.assertEqual(self.health()["mode"], SUBARU)

  def setUp(self):
    super().setUp()
    self.accel, self.speed = 0., 80
    self.wire, self.passed = [], []
    apply = self.CI.apply

    def apply_long(CC, now):
      CC = CC.as_builder() if hasattr(CC, "as_builder") else CC
      CC.longActive = CC.enabled
      CC.actuators.accel = self.accel
      return apply(CC.as_reader() if hasattr(CC, "as_reader") else CC, now)
    self.CI.apply = apply_long

  def msg(self, name, values=None):
    if name == "Wheel_Speeds":
      values = dict.fromkeys(("FR", "FL", "RR", "RL"), self.speed)
    return super().msg(name, values)

  def tx(self, addr, dat, bus=MAIN):
    out = super().tx(addr, dat, bus)
    self.wire.append((self.frame, addr, dat, bool(out)))
    return out

  def drive(self, n, **kwargs):
    for _ in range(n):
      self.step(**kwargs)
      self.passed.append(set(self.forwarded))

  def last(self, addr):
    dat = [d for _, a, d, ok in self.wire if a == addr and ok][-1]
    return struct.unpack_from("<H", dat, 2)[0] & (0x1fff if addr == 0x221 else 0xffff)

  def test_params(self):
    self.assertTrue(self.CP.openpilotLongitudinalControl)
    self.assertEqual(self.CP.safetyConfigs[0].safetyParam, 2 | 64)  # longitudinal, this car's own gas ceiling

  def test_gas_and_brakes(self):
    for accel, check in ((1.6, lambda gas, brake: gas > 3000 and brake == 0), (0., lambda gas, brake: 1818 < gas < 3000 and brake == 0),
                         (-3.5, lambda gas, brake: gas == 808 and brake == 600)):
      with self.subTest(accel):
        self.setUp()
        self.accel = accel
        self.subaru()
        self.drive(200)
        h = self.health()
        self.assertTrue(h["controls"])
        self.assertEqual(h["faults"], 0)
        self.assertEqual([hex(a) for f, a, _, ok in self.wire if not ok and f > 30], [], "the firmware blocked something openpilot sent")
        self.assertTrue(check(self.last(0x221), self.last(0x220)), (self.last(0x221), self.last(0x220)))
        # one sender at a time
        self.assertFalse({(MAIN, 0x220), (MAIN, 0x221), (MAIN, 0x222)} & set().union(*self.passed[30:]))
        self.assertEqual(self.dev.mpu_violations, [])

  def test_eyesight_emergency_braking_takes_over(self):
    self.accel = 1.6
    self.subaru()
    self.drive(100)
    self.drive(50, aeb=True)
    self.drive(50)
    through = [i for i in range(100, 150) if (MAIN, 0x220) in self.passed[i]]
    self.assertLessEqual(through[0], 105, "within 50ms")
    self.assertEqual([hex(a) for f, a, _, ok in self.wire if ok and a in (0x220, 0x221, 0x222) and through[0] < f < 150], [])
    self.assertFalse({(MAIN, 0x220)} & set().union(*self.passed[160:]), "and hands back afterwards")

  def test_brake_pedal_and_lost_software(self):
    self.accel = 1.6
    self.subaru()
    self.drive(100)
    self.drive(20, engaged=False, brake=True)
    self.assertFalse(self.health()["controls"])
    self.assertEqual([1 for f, a, d, ok in self.wire if ok and a == 0x221 and f > 105 and struct.unpack_from("<H", d, 2)[0] & 0x1fff > 1818], [])
    # openpilot dies with the gas on: the firmware lets go by itself
    self.setUp()
    self.accel = 1.6
    self.subaru()
    self.drive(100)
    for _ in range(6):
      self.dev.second()
    self.assertEqual(self.health()["mode"], SILENT)

  def test_gas_ceiling_against_bad_software(self):
    """skip the car code and ask the firmware for more than 2 m/s^2"""
    from opendbc.car.subaru.values import long_tune
    import numpy as np
    t = long_tune(self.CP.carFingerprint)
    for kph in (0, 10, 20, 40, 80, 110):
      with self.subTest(kph):
        self.setUp()
        self.speed = kph
        self.subaru()
        self.drive(60)
        self.assertTrue(self.health()["controls"])
        v = kph / 3.6
        hold, step, gain = (np.interp(v, t[f"THROTTLE_{n}_BP"], t[f"THROTTLE_{n}_V"]) for n in ("HOLD", "STEP", "GAIN"))
        for gas, allowed in ((int(hold + step + 2.0 * gain) + 1, 0), (int(np.interp(v, t["THROTTLE_MAX_BP"], t["THROTTLE_MAX_V"])), 1)):
          self.assertEqual(len(self.tx(*self.msg("ES_Distance", {"Cruise_Throttle": gas}))), allowed, gas)


# only the tests above, not the inherited ones again
for name in [n for n in dir(TestComma3) if n.startswith("test_")]:
  setattr(TestCrosstrek2019, name, None)
for name in ("test_drive", "test_driver_override", "test_brake_and_cancel", "test_eyesight_keeps_braking"):
  setattr(TestCrosstrek2019Autospeed, name, None)


if __name__ == "__main__":
  unittest.main()
