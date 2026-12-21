#!/usr/bin/env python3
"""Runs the comma 3 (STM32F413) firmware binary on an emulated Cortex-M4 with a fake board around it.

Covers the logic, not timing or electrical behavior. Needs `pip install unicorn pyelftools`.
"""
import os
import struct

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_BLOCK
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M4, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2)

OBJ = os.path.join(os.path.dirname(os.path.realpath(__file__)), "../board/obj")
RETURN = 0x1FFF0000  # somewhere mapped to return to

GPIOA, GPIOB, GPIOC = 0x40020000, 0x40020400, 0x40020800
RCC, FLASH_R, PWR = 0x40023800, 0x40023C00, 0x40007000
ADC1, ADC_COMMON = 0x40012000, 0x40012300
TIM2, TIM5 = 0x40000000, 0x40000C00
CAN = [0x40006400, 0x40006800, 0x40006C00]
USB = 0x50000000
MPU_TYPE, MPU_CTRL, MPU_RNR, MPU_RBAR, MPU_RASR = 0xE000ED90, 0xE000ED94, 0xE000ED98, 0xE000ED9C, 0xE000EDA0


class Comma3:
  def __init__(self, flash_patch=None, board_id_low=True):
    self.board_id_low = board_id_low
    self.avdd_mV = 3300
    self.sbu_mV = [300, 0]  # harness connected, normal orientation, ignition on
    self.lsi_hz = 32000
    self.relay_stuck = False
    self.time_us = 0.0
    self.insns = 0
    self.can_rx = [[], [], []]
    self.can_tx = []
    self.can_overrun = [False] * 3
    self.mpu = {}
    self.mpu_violations = []
    self.resets = 0

    self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    uc.mem_map(0x08000000, 0x180000)
    uc.mem_map(0x20000000, 0x50000)
    uc.mem_map(0x1FFF0000, 0x10000)
    with open(os.path.join(OBJ, "bootstub.panda.bin"), "rb") as f:
      uc.mem_write(0x08000000, f.read())
    with open(os.path.join(OBJ, "panda.bin.signed"), "rb") as f:
      self.app = bytearray(f.read())
    if flash_patch is not None:
      flash_patch(self.app)
    uc.mem_write(0x08004000, bytes(self.app))
    uc.mem_write(0x1FFF7A10, bytes(range(1, 13)))
    uc.mem_write(0x1FFF7A2A, struct.pack("<H", 1500))  # VREFINT at 3.3V

    self.regs = {}
    for base, size in ((0x40000000, 0x80000), (0x50000000, 0x40000), (0xE0000000, 0x100000)):
      uc.mmio_map(base, size, self._read, base, self._write, base)

    self.sym = {}
    for elf in ("bootstub", "main"):
      with open(os.path.join(OBJ, f"panda/{elf}.elf"), "rb") as f:
        self.sym[elf] = {x.name: x["st_value"] & ~1 if x["st_info"]["type"] == "STT_FUNC" else x["st_value"]
                         for x in ELFFile(f).get_section_by_name(".symtab").iter_symbols()}
    self.safety = (self.sym["main"]["safety_start"], self.sym["main"]["safety_start"] + 2048)
    uc.hook_add(UC_HOOK_BLOCK, self._block)
    self.safety_state = None  # as last seen outside the safety code

  # ---- time: one instruction per cycle at 96 MHz, only good enough to make timeouts and timers move
  def _block(self, uc, addr, size, _):
    n = size / 2.5
    self.insns += n
    self.time_us += n / 96.

    self._check_safety_state(uc, addr)

  def _check_safety_state(self, uc, pc):
    """Safety state may only change with the MPU region open. Stricter than the firmware, which only compares controls_allowed.
    This looks at every basic block, since a unicorn memory hook corrupts the IT state of conditional stores."""
    if self.regs.get(MPU_CTRL, 0) & 1 == 0 or self.u8("mpu_safety_depth") != 0:
      self.safety_state = None
      return
    state = bytes(uc.mem_read(self.safety[0], self.safety[1] - self.safety[0]))
    if self.safety_state is not None and state != self.safety_state:
      self.mpu_violations.append((pc, next(i for i, (x, y) in enumerate(zip(state, self.safety_state, strict=True)) if x != y)))
    self.safety_state = state

  def _lsi_capture(self):
    return int(self.time_us * 1e-6 * self.lsi_hz / 8)

  def _read(self, uc, off, size, base):
    addr = base + off
    val = self._read_word(addr & ~3)
    return (val >> ((addr & 3) * 8)) & ((1 << (size * 8)) - 1)

  def _read_word(self, a):
    r = self.regs.get(a, 0)
    if a == 0xE0042000:
      return 0x10000463
    if a == RCC:  # ready bits follow the enable bits
      return (r & ~0x02020000) | ((r & 0x01010000) << 1)
    if a == RCC + 8:
      return (r & ~0xC) | ((r & 3) << 2)
    if a == FLASH_R + 0x14:
      return 1  # option bytes locked
    if a in (GPIOA + 0x10, GPIOB + 0x10, GPIOC + 0x10):
      return self._idr(a - 0x10)
    if a == ADC1:
      return 1 << 2
    if a == ADC1 + 0x3C:
      ch = (self.regs.get(ADC1 + 0x38, 0) >> 15) & 0x1F
      if ch == 17:
        return int(1500 * 3300 / self.avdd_mV) if self.regs.get(ADC_COMMON + 4, 0) & (1 << 23) else 0
      mV = {10: self.sbu_mV[0], 13: self.sbu_mV[1], 12: 12000 / 11}.get(ch, 0)
      return min(int(mV * 4095 / 3300), 4095)
    if a == TIM2 + 0x24:
      self.time_us += 0.2
      return int(self.time_us) & 0xFFFFFFFF
    if a == TIM5 + 0x10:
      n = self._lsi_capture()
      pending = n - self.captures_seen
      return ((1 << 4) if pending > 0 else 0) | ((1 << 12) if pending > 1 else 0)
    if a == TIM5 + 0x40:
      self.captures_seen = self._lsi_capture()
      psc = self.regs.get(TIM5 + 0x28, 0) + 1
      return int(self.captures_seen * 8 / self.lsi_hz * 96e6 / psc) & 0xFFFFFFFF
    if a == USB + 0x10:
      return (r | (1 << 31)) & ~1
    for i, c in enumerate(CAN):
      if a == c + 4:
        return self.regs.get(c, 0) & 1
      if a == c + 8:
        return (1 << 26) | (r & ~1)
      if a == c + 0xC:
        return min(len(self.can_rx[i]), 3) | (self.can_overrun[i] << 4)
      if c + 0x1B0 <= a < c + 0x1C0 and self.can_rx[i]:
        addr_, dat = self.can_rx[i][0]
        return (addr_ << 21, len(dat), *struct.unpack("<II", dat.ljust(8, b"\x00")))[(a - c - 0x1B0) // 4]
    if a == MPU_TYPE:
      return 8 << 8
    if a in (MPU_RBAR, MPU_RASR):
      return self.mpu.get(self.regs.get(MPU_RNR, 0), (0, 0))[a == MPU_RASR]
    if 0xE000E100 <= a < 0xE000E120:
      return r
    return r

  captures_seen = 0

  def _idr(self, g):
    moder, odr, pupd = (self.regs.get(g + x, 0) for x in (0, 0x14, 0xC))
    v = 0
    for p in range(16):
      if ((moder >> (2 * p)) & 3) == 1:
        bit = (odr >> p) & 1
        if g == GPIOC and p in (10, 11) and self.relay_stuck:
          bit = 1
      else:
        bit = ((pupd >> (2 * p)) & 3) == 1
        if g == GPIOB and p in (1, 7) and self.board_id_low:
          bit = 0
        if g == GPIOC and p in (0, 3):
          bit = self.sbu_mV[p == 3] > 1650
      v |= int(bit) << p
    return v

  def _write(self, uc, off, size, value, base):
    addr = base + off
    a = addr & ~3
    if size < 4:
      sh = (addr & 3) * 8
      mask = ((1 << (size * 8)) - 1) << sh
      value = (self.regs.get(a, 0) & ~mask) | ((value << sh) & mask)
    if a == TIM5 + 0x10:
      self.captures_seen = self._lsi_capture()
    elif 0xE000E100 <= a < 0xE000E120:  # ISER sets, ICER clears
      value |= self.regs.get(a, 0)
    elif 0xE000E180 <= a < 0xE000E1A0:
      self.regs[a - 0x80] = self.regs.get(a - 0x80, 0) & ~value
      value = 0
    elif a == 0xE000ED0C and (value >> 16) == 0x5FA and value & 4:
      self.resets += 1
      uc.emu_stop()
    elif a == ADC1 + 8:
      value &= ~((1 << 22) | (1 << 30))  # conversion start bits clear themselves
    elif a in (MPU_RBAR, MPU_RASR):
      rnr = self.regs.get(MPU_RNR, 0)
      rbar, rasr = self.mpu.get(rnr, (0, 0))
      self.mpu[rnr] = (value, rasr) if a == MPU_RBAR else (rbar, value)
    for i, c in enumerate(CAN):
      if a == c + 0xC:
        if value & (1 << 4):
          self.can_overrun[i] = False
        if value & (1 << 5) and self.can_rx[i]:
          self.can_rx[i].pop(0)
      elif a == c + 0x180 and value & 1:
        self.can_tx.append((i, value >> 21, self.regs.get(c + 0x184, 0) & 0xF,
                            struct.pack("<II", self.regs.get(c + 0x188, 0), self.regs.get(c + 0x18C, 0))))
        value &= ~1
    if a == FLASH_R + 0x10 and value & (1 << 16) and value & 2:  # sector erase
      sector = (value >> 3) & 0xF
      start, size = (sector * 0x4000, 0x4000) if sector < 4 else (0x10000, 0x10000) if sector == 4 else ((sector - 4) * 0x20000, 0x20000)
      uc.mem_write(0x08000000 + start, b"\xff" * size)
      value &= ~(1 << 16)
    self.regs[a] = value

  # ---- control
  def run(self, start, until, max_us=20e6):
    """until is an address or None to run until a reset"""
    self.hit = False
    def stop(uc, addr, size, _):
      self.hit = True
      uc.emu_stop()
    h = self.uc.hook_add(UC_HOOK_CODE, stop, begin=until & ~1, end=until & ~1) if until else None
    try:
      self.uc.emu_start(start | 1, 0xFFFFFFFF, timeout=int(120e6))
    finally:
      if h:
        self.uc.hook_del(h)
    return self.hit

  def boot_to(self, elf, symbol):
    sp, pc = struct.unpack("<II", self.uc.mem_read(0x08000000, 8))
    self.uc.mem_write(self.sym["main"]["enter_bootloader_mode"], struct.pack("<I", 0xdeadb111))
    self.uc.reg_write(UC_ARM_REG_SP, sp)
    return self.run(pc, self.sym[elf][symbol])

  def boot(self):
    return self.boot_to("main", "clock_check_measure")

  def call(self, name, *args, elf="main"):
    """call a firmware function, or an interrupt handler, which are plain functions"""
    uc = self.uc
    saved = uc.context_save()
    for reg, v in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2), args, strict=False):
      uc.reg_write(reg, v & 0xFFFFFFFF)
    uc.reg_write(UC_ARM_REG_LR, RETURN | 1)
    start = self.insns
    ok = self.run(self.sym[elf][name], RETURN)
    ret = uc.reg_read(UC_ARM_REG_R0)
    self.cost = self.insns - start
    uc.context_restore(saved)
    assert ok, f"{name} didn't return"
    return ret

  ticks = 0

  def tick(self, n=1, wait=True):
    for _ in range(n):
      if wait:
        self.time_us += 125e3 - 1000
      self.ticks += 1
      if self.ticks % 8 == 0:  # started just before the tick timer
        self.regs[0x40001010] = 1  # TIM6 SR
        self.call("TIM6_DAC_IRQHandler")
      self.regs[0x40014010] = 1  # TIM9 SR
      self.call("TIM1_BRK_TIM9_IRQHandler")
      self.call("clock_check_measure")

  def second(self):
    self.tick(8)

  def u32(self, name):
    return struct.unpack("<I", self.uc.mem_read(self.sym["main"][name], 4))[0]

  def u8(self, name):
    return self.uc.mem_read(self.sym["main"][name], 1)[0]
