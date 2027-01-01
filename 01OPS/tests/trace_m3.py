"""Run the stock Keil AXF on a Cortex-M3 instruction emulator, offline.
See REPORT.md for the limits of the instruction cost model.
"""
import argparse
import binascii
import hashlib
import json
import math
from pathlib import Path
import struct
import sys

sys.dont_write_bytecode = True
from cycle_model import INSTRUCTION, REDIRECT, WEIGHTS, summarize
from rebuild import NAME

import capstone as cs
from elftools.elf.elffile import ELFFile
from unicorn import (Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE,
                     UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE)
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M3, UC_ARM_REG_SP, UC_ARM_REG_PC,
                               UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_BASEPRI,
                               UC_ARM_REG_PRIMASK)

ROOT = Path(__file__).resolve().parents[1]
FLASH, RAM = 0x08000000, 0x20000000
RCC, FMC, DMA = 0x40021000, 0x40022000, 0x40020000
SYST = 0xE000E010
TIM1, TIM2 = 0x40012C00, 0x40000000
GPIOA, GPIOB, EXTI = 0x40010800, 0x40010C00, 0x40010400
UART1, UART2 = 0x40013800, 0x40004400
END = FLASH + 0xF000


def require(result, reason):
    if not result:
        raise RuntimeError(reason)


class Trace:
    def __init__(self, board):
        self.md = cs.Cs(cs.CS_ARCH_ARM, cs.CS_MODE_THUMB | cs.CS_MODE_MCLASS)
        self.code = bytes(board.cpu.mem_read(FLASH, 65536))
        self.labels = {v & ~1: k for k, v in board.sym.items() if k in {
            "Control_zero_pose", "Link_queue", "Link_next", "Link_free", "Ops_pack",
            "Control_position", "Ops9_tick", "Control_epoch", "IMU_tick", "Control_tick",
            "Serial_tx_start", "Link_poll", "Control_flags", "Ops_crc16"}}
        self.cost = {}
        self.clear()

    def clear(self):
        self.counts = [0]*len(WEIGHTS)
        self.next_pc = None
        self.events = []

    def on_code(self, cpu, addr, size, _):
        if addr in self.labels:
            self.events.append((self.labels[addr], *self.counts))
        if addr not in self.cost:
            i = addr - FLASH
            ins = next(self.md.disasm(self.code[i:i+size], addr))
            name = ins.mnemonic
            events = {}
            if name.startswith(("ldr", "str")):
                events["memory_ops"] = 1
            if name.startswith(("ldrd", "strd")):
                events["second_words"] = 1
            if name.startswith(("umull", "smull", "smlal", "umlal")):
                events["long_products"] = 1
            if name.startswith(("push", "pop", "ldm", "stm")):
                events["multi_registers"] = ins.op_str.split("{")[-1].count(",")+1
            if name.startswith(("udiv", "sdiv")):
                events["divisions"] = 1
            if name in ("dmb", "dsb", "isb", "msr", "mrs"):
                events["system_ops"] = 1
            self.cost[addr] = [(tuple(WEIGHTS).index(k), n) for k, n in events.items()]
        self.counts[INSTRUCTION] += 1
        for index, value in self.cost[addr]:
            self.counts[index] += value
        self.counts[REDIRECT] += int(self.next_pc not in (None, addr))
        self.next_pc = addr + size


class Board:
    """Only register side effects are simulated. Start at vector[1], including
    scatter loading, clock setup, HAL MSP and driver initialization."""
    def __init__(self, axf, pages=None):
        cpu = self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M3)
        cpu.mem_map(FLASH, 65536)
        cpu.mem_write(FLASH, b"\xff"*65536)
        cpu.mem_map(RAM, 0x5000)
        cpu.mem_write(RAM, b"\xa5"*0x5000)
        cpu.mem_map(0x40000000, 0x20000)
        cpu.mem_map(0x40021000, 0xF000)
        self.dma = bytearray(4096)
        cpu.mmio_map(DMA, 4096, self.dma_read, None, self.dma_write, None)
        cpu.mem_map(0x42000000, 0x500000)
        cpu.mem_map(0xE000E000, 0x1000)
        cpu.mem_map(0xE0001000, 0x1000)
        with open(axf, "rb") as f:
            elf = ELFFile(f)
            symbols = list(elf.get_section_by_name(".symtab").iter_symbols())
            self.sym = {s.name: s["st_value"] for s in symbols if s.name}
            self.size = {s.name: s["st_size"] for s in symbols if s.name}
            for seg in elf.iter_segments():
                if seg["p_type"] == "PT_LOAD" and seg["p_filesz"]:
                    cpu.mem_write(seg["p_paddr"], seg.data())
        if pages:
            cpu.mem_write(FLASH + 0xF800, pages)
        self.erases, self.programs, self.enabled = [], [], set()
        self.flash_sr, self.clears, self.byte_reads = 0, [], 0
        self.timer_inputs, self.exti_ready = set(), False
        self.trace = Trace(self)
        self.put(RCC, 0x83)
        self.put(FMC+16, 0x80)
        self.put(GPIOA+8, 0xC00)
        self.put(0xE000ED00, 0x411FC231)
        cpu.hook_add(UC_HOOK_MEM_WRITE, self.nvic, begin=0xE000E100, end=0xE000E107)
        cpu.hook_add(UC_HOOK_MEM_READ, self.flash_read, begin=FMC+12, end=FMC+16)
        cpu.hook_add(UC_HOOK_MEM_READ, self.cal_read, begin=FLASH+0xF800, end=FLASH+65535)
        for timer in (TIM1, TIM2):
            cpu.hook_add(UC_HOOK_MEM_WRITE, self.timer_write, begin=timer+24, end=timer+24)
        cpu.hook_add(UC_HOOK_MEM_READ, self.clock_read, begin=RCC, end=RCC+7)
        cpu.hook_add(UC_HOOK_MEM_WRITE, self.bitband, begin=0x42000000, end=0x424FFFFF)
        cpu.hook_add(UC_HOOK_MEM_WRITE, self.flash_ctl, begin=FMC, end=FMC+24)
        cpu.hook_add(UC_HOOK_MEM_WRITE, self.program, begin=FLASH, end=FLASH+65535)
        cpu.reg_write(UC_ARM_REG_SP, self.val(FLASH))
        self.run(self.val(FLASH + 4), self.sym["Ops9_init"] & ~1)
        self.call("Ops9_init")
        self.put(EXTI+20, 0)  # W1C
        self.now = self.val("uwTick")
        self.next_seq = 0

    def raw(self, name, n=None):
        if isinstance(name, int) and DMA <= name < DMA+4096:
            return bytes(self.dma[name-DMA:name-DMA+n])
        return bytes(self.cpu.mem_read(self.sym.get(name, name), n or self.size[name]))

    def val(self, addr, n=4):
        return int.from_bytes(self.raw(addr, n), "little")

    def put(self, addr, value, n=4):
        if isinstance(addr, int) and DMA <= addr < DMA+4096:
            self.dma[addr-DMA:addr-DMA+n] = int(value).to_bytes(n, "little")
        else:
            self.cpu.mem_write(self.sym.get(addr, addr), int(value).to_bytes(n, "little"))

    def clock_read(self, cpu, access, addr, size, value, data):
        cr = self.val(RCC)
        ready = (1 | 1 << 16 | 1 << 24)
        self.put(RCC, (cr & ~(ready << 1)) | ((cr & ready) << 1))
        cfgr = self.val(RCC+4)
        self.put(RCC+4, (cfgr & ~12) | ((cfgr & 3) << 2))

    def nvic(self, cpu, access, addr, size, value, data):
        for bit in range(32):
            if value & (1 << bit):
                irq = 8*(addr-0xE000E100)+bit
                if irq == 40:
                    require(self.val(RCC+24) & (1 << 11) and self.val(RCC+28) & 1 and
                            self.timer_inputs == {TIM1, TIM2} and
                            all(self.val(t+24) & 0xFF == 0x61 and self.val(t+8) & 0x77 == 0x57
                                for t in (TIM1, TIM2)), "EXTI enabled before TIM1/TIM2")
                    self.exti_ready = True
                self.enabled.add(irq)

    def timer_write(self, cpu, access, addr, size, value, data):
        if value & 3 == 1:
            require(not self.val(addr+8) & 1, "CC1S change while CC1E enabled")
            self.timer_inputs.add(addr-24)

    def flash_read(self, cpu, access, addr, size, value, data):
        if addr == FMC+12:
            self.put(addr, self.flash_sr)
        else:
            self.put(FMC+16, self.val(FMC+16) & ~0x40)  # hardware clears STRT

    def cal_read(self, cpu, access, addr, size, value, data):
        self.byte_reads += int(size == 1)

    def bitband(self, cpu, access, addr, size, value, data):
        byte = 0x40000000 + ((addr - 0x42000000) >> 5)
        bit = (addr >> 2) & 7
        x = self.val(byte, 1) & ~(1 << bit)
        self.put(byte, x | ((value & 1) << bit), 1)

    def dma_read(self, cpu, offset, size, data):
        return self.val(DMA+offset, size)

    def dma_write(self, cpu, offset, size, value, data):
        if offset != 4:
            self.put(DMA+offset, value, size)
            return
        for shift in range(12, 28, 4):
            if value & (1 << shift):
                value |= 15 << shift
        self.put(DMA, self.val(DMA) & ~value)

    def flash_ctl(self, cpu, access, addr, size, value, data):
        if addr == FMC+4 and value == 0xCDEF89AB and self.val(addr) == 0x45670123:
            self.put(FMC+16, self.val(FMC+16) & ~128)
        if addr == FMC+12:
            if value == 0x34:
                require(not self.val(FMC+16) & 128, "clear before unlock")
                self.clears.append(value)
            self.flash_sr &= ~value  # W1C
        if addr == FMC+16 and value & 0x42 == 0x42:
            require(len(self.clears) == len(self.erases)+1 and not self.flash_sr & 0x34,
                    "missing pre-erase flag clear")
            target = self.val(FMC+20)
            require(target in (FLASH+0xF800, FLASH+0xFC00), "unsafe erase")
            self.erases.append(target)
            cpu.mem_write(target, b"\xff"*1024)

    def program(self, cpu, access, addr, size, value, data):
        require(addr >= FLASH+0xF800 and size == 2 and not addr & 1 and
                self.val(FMC+16) & 0x81 == 1 and self.val(addr, 2) == 65535, "unsafe program")
        self.programs.append((addr, value))

    def run(self, start, stop):
        self.cpu.emu_start(start | 1, stop, count=1_000_000)
        pc = self.cpu.reg_read(UC_ARM_REG_PC)
        if pc != stop:
            prev = max((v & ~1, k) for k, v in self.sym.items() if FLASH <= v <= pc+1)
            raise RuntimeError(f"timeout at 0x{pc:08x} near {prev}, CFGR=0x{self.val(RCC+4):x}")

    def call(self, name, *args):
        cpu = self.cpu
        cpu.reg_write(UC_ARM_REG_SP, self.val(FLASH))
        cpu.reg_write(UC_ARM_REG_LR, END+1)
        for i, a in enumerate(args):
            cpu.reg_write(UC_ARM_REG_R0+i, a & 0xFFFFFFFF)
        self.run(self.sym[name], END)
        return cpu.reg_read(UC_ARM_REG_R0)

    def measure(self, name, *args):
        self.trace.clear()
        hook = self.cpu.hook_add(UC_HOOK_CODE, self.trace.on_code)
        self.cpu.ctl_flush_tb()
        self.call(name, *args)
        self.cpu.hook_del(hook)
        self.cpu.ctl_flush_tb()
        return summarize(self.trace.counts)

    def push(self, channel, data):
        base = DMA+8+20*(channel-1)
        size = {5: 64, 6: 128}[channel]
        ptr = self.val(base+12)
        n = self.val(base+4)
        require(0 < n <= size and self.val(base) & 255 == 0xA9, "RX not active")
        for b in data:
            self.put(ptr + size - n, b, 1)
            n -= 1
            if not n:
                n = size
                self.put(DMA, self.val(DMA) | (2 << (4*(channel-1))))
        self.put(base+4, n)

    def hwt(self, kind, raw):
        frame = struct.pack("<BB4xH2x", 0x55, kind, raw & 65535)
        self.push(5, frame + bytes([sum(frame) & 255]))

    def cmd(self, seq, kind, flags=0, arg=b""):
        body = struct.pack("<BBHHBBH24s", 2, 16, seq, 28, kind, flags, 0, arg)
        packet = b"\xa5\x5a" + body + struct.pack("<H", binascii.crc_hqx(body, 65535))
        self.push(6, packet)

    def finish(self, channel, ok=True):
        base = DMA+8+20*(channel-1)
        self.put(base+4, 0)
        self.put(DMA, self.val(DMA) | ((2 if ok else 8) << (4*(channel-1))))
        self.call(f"DMA1_Channel{channel}_IRQHandler")

    def drain(self):
        result = []
        while self.val("in_flight", 1):
            require(self.val(DMA+0x80) & 255 == 0x9B, "TX normal DMA")
            p = self.raw(self.val(DMA+0x8C), self.val(DMA+0x84))
            kind, seq, n = struct.unpack_from("<BHH", p, 3)
            require(p[:3] == b"\xa5\x5a\x02" and len(p) == n+10 and
                    binascii.crc_hqx(p[2:-2], 65535) == int.from_bytes(p[-2:], "little"), "TX CRC")
            require(seq == self.next_seq, "TX sequence")
            self.next_seq = (seq + 1) & 65535
            result.append(struct.unpack("<IHHiiihhhH" if kind == 1 else "<HBBHH6f", p[8:-2]))
            self.finish(7)
        return result

    def tick(self, dt=1, measure=False):
        self.now = (self.now + dt) & 0xFFFFFFFF
        self.put("uwTick", self.now)
        if measure:
            return self.measure("Ops9_tick", self.now)
        self.call("Ops9_tick", self.now)


def check_startup(axf):
    b = Board(axf)
    require(b.val("SystemCoreClock") == 72000000 and b.val(SYST+4) == 71999, "HCLK")
    require(b.val(RCC+4) & 0x3FFFFF == 0x1D840A, "PLL/hclk/pclk")
    require(b.val(0xE000ED0C) & 0x700 == 0x300 and b.val(0xE000ED23, 1) == 16, "SysTick priority")
    for irq, priority in [(40, 0), (14, 2), (15, 2), (37, 2), (16, 3), (17, 3), (38, 3)]:
        require(irq in b.enabled and b.val(0xE000E400+irq, 1) == priority << 4, f"NVIC priority {irq}")
    for timer in (TIM1, TIM2):
        require(b.val(timer) & 0x71 == 1 and b.val(timer+44) == 65535 and
                b.val(timer+40) == 0 and b.val(timer+24) & 0xFF == 0x61 and
                b.val(timer+32) & 0xB == 0 and b.exti_ready and
                b.val(timer+8) & 0x77 == 0x57, "counter trigger/filter")
    require(all(b.val(EXTI+x) & 0xC00 == 0xC00 for x in (0, 8, 12)), "DIR both edges")
    require(b.val(0x40010004) & 0x7000004 == 0x2000004 and
            b.val(GPIOA) & 0xFF0F == 0x8B08 and b.val(GPIOA+4) & 0xFF0F == 0x8808 and
            b.val(GPIOB) >> 24 == 0x8B and b.val(GPIOB+4) >> 24 == 0x44 and
            (b.val(0x40011004) >> 20) & 15 == 2, "AFIO/STEP/DIR/serial/LED/floating PB14/PB15")
    require(b.val(0x40003004) == 4 and b.val(0x40003008) == 1249, "IWDG /64")
    for base, divisor in [(UART1, 625), (UART2, 78)]:
        require(b.val(base+8) == divisor and b.val(base+12) == 0x200C and
                b.val(base+16) == 0 and b.val(base+20) == 0xC1, "8N1 DMA + EIE")
    for n, count, uart in [(4, 0, UART1), (5, 64, UART1), (6, 128, UART2), (7, 0, UART2)]:
        ptr = DMA+8+20*(n-1)
        require(b.val(ptr) == (0x20A9 if count else 0x9A) and b.val(ptr+4) == count and
                b.val(ptr+8) == uart+4, f"DMA1 ch{n}")
    require(b.val("epoch_id", 2) == 0 and b.val("ops9_direction", 1) == 2, "boot state")
    b.call("SysTick_Handler")
    require(b.val("uwTick") == 1, "SysTick handler")
    b.put(TIM1+36, 65530)
    b.put(TIM2+36, 65534)
    b.put(GPIOA+8, 0x400)
    b.put(EXTI+20, 0xC00)
    b.call("EXTI15_10_IRQHandler")
    b.put(EXTI+20, 0)
    b.call("Encoder_reset_accum")
    for n, m, levels in [(4, 2, 0x800), (11, 10, 0x400)]:
        b.put(TIM1+36, n)
        b.put(TIM2+36, m)
        b.put(GPIOA+8, levels)
        b.put(EXTI+20, 0xC00)
        b.call("EXTI15_10_IRQHandler")
        b.put(EXTI+20, 0)
    b.put(TIM1+36, 15)
    b.put(TIM2+36, 13)
    b.call("Encoder_sample", RAM+0x4400)
    require(struct.unpack("<iiB", b.raw(RAM+0x4400, 9)) == (7, 1, 0), "wrap direction")
    for channel, base in [(5, UART1), (6, UART2)]:
        b.put(base, 0x0E)
        b.call(f"USART{channel-4}_IRQHandler")
        require(b.val(base+20) == 0x80, "RX error changed TX")
        b.put(base, 0)
        b.tick()
        require(b.val(base+20) == 0xC1, "error recovery")
        b.put(DMA, 8 << (4*(channel-1)))
        b.call(f"DMA1_Channel{channel}_IRQHandler")
        require(b.val(base+20) == 0x80, "TE ignored")
        b.tick()
        require(b.val(base+20) == 0xC1, "TE recovery")
    return {"sysclk_hz": 72000000, "usart_brr": [625, 78], "nvic_group": 4,
            "ccmr1_low": [b.val(t+24) & 255 for t in (TIM1,TIM2)], "exti_after_timers": b.exti_ready,
            "priorities": [0, 1, 2, 3], "irq_wrap_counts": [7, 1], "rx_dma_bytes": [64, 128]}


def between(events, first, last):
    i = next(i for i, e in enumerate(events) if e[0] == first)
    j = next(i2 for i2 in range(i+1, len(events)) if events[i2][0] == last)
    return summarize([b-a for a, b in zip(events[i][1:], events[j][1:])])


def wire_goldens(axf):
    b = Board(axf)
    goldens = json.loads((ROOT/"protocol_v2.json").read_text(encoding="utf-8"))["golden_frames"]
    src, dst = RAM+0x4100, RAM+0x4200
    results = {}
    for name, frame in goldens.items():
        expected = bytes.fromhex(frame["hex"])
        b.cpu.mem_write(src, expected[8:-2])
        length = b.call("Ops_pack", dst, expected[3], frame["seq"], src)
        require(length == len(expected) and b.raw(dst, length) == expected, "compiled "+name)
        if name == "OPS_CMD":
            b.cpu.mem_write(src, bytes(64))
            for i, byte in enumerate(expected):
                require(b.call("Ops_feed", src, byte, dst) == int(i == len(expected)-1), "parser")
            require(b.raw(dst, 30) == expected[4:6]+expected[8:-2], "compiled decode")
        results[name] = length
    return results


def race_dma(axf):
    class DuringCount(Board):
        armed = None

        def dma_read(self, cpu, offset, size, data):
            prev = super().dma_read(cpu, offset, size, data)
            if offset == self.armed:
                self.armed = None
                self.push(self.channel, b"\x44")
            return prev

    def advance(cpu, access, addr, size, value, data):
        if not b.inserted:
            require(cpu.reg_read(UC_ARM_REG_BASEPRI) == 32 and not cpu.reg_read(UC_ARM_REG_PRIMASK),
                    "RX copy must allow EXTI and SysTick")
            b.inserted = True
            b.push(channel, b"\x66")

    for channel, ring_size in ((5, 64), (6, 128)):
        b = DuringCount(axf)
        b.channel = channel
        port = channel-5
        scratch = RAM+0x4400
        # Enter a wrap between the CNDTR read and the next TC sample.
        b.push(channel, bytes(ring_size-2))
        require(b.call("Serial_take", port, scratch) == ring_size-2, "stage ring")
        b.push(channel, b"\x33")
        b.armed = 12 + 20*(channel-1)
        require(b.call("Serial_take", port, scratch) == 2 and b.raw(scratch, 2) == b"\x33\x44",
                "wrap during CNDTR")
        require(b.call("Serial_take", port, scratch) == 0, "repeat after wrap")
        # A byte arriving during a copy belongs to the NEXT foreground tick.
        start = b.val(DMA+20+20*(channel-1))
        b.inserted = False
        b.push(channel, b"\x55"*9)
        hook = b.cpu.hook_add(UC_HOOK_MEM_READ, advance, begin=start, end=start+ring_size-1)
        b.cpu.ctl_flush_tb()
        require(b.call("Serial_take", port, scratch) == 9 and b.raw(scratch, 9) == b"\x55"*9 and
                b.inserted, "DMA wrote during RX copy")
        b.cpu.hook_del(hook)
        b.cpu.ctl_flush_tb()
        require(b.call("Serial_take", port, scratch) == 1 and b.raw(scratch, 1) == b"\x66",
                "byte deferred to next poll")
        require(b.call("Serial_take", port, scratch) == 0, "duplicate after copy")
    return {"channels": [5, 6], "count_wrap": True, "copy_arrival": True, "copy_basepri": 32}


def crosscheck_dma(axf):
    results = []
    for flush in (False, True):
        b = Board(axf)
        for i in range(160):
            if flush:
                b.cpu.ctl_flush_tb()
            b.cmd(i, 5)
            b.hwt(0x52, -2)
            b.hwt(0x53, 4965)
            b.tick(10)
            ack, p = b.drain()
            require(ack[:3] == (i, 5, 0) and p[-1] == 0, "DMA frame/age")
            require(b.val("state", 2) == (i+1)*22 % 64 and
                    b.val(b.sym["state"]+20, 2) == (i+1)*38 % 128, "DMA cursor")
            require(b.val(b.sym["imu_para"]+24) == i+1, "lost frame")
        results.append(b.raw("filter"))
    require(results[0] == results[1], "translation cache affects replay")
    return {"runs": 2, "pairs_per_run": 160, "rx5_wraps": 55, "rx6_wraps": 47}


def settle(axf):
    b = Board(axf)
    b.hwt(0x52, -2)
    b.hwt(0x53, 4965)
    b.tick()
    p, = b.drain()
    require(p[1] == 1 and p[2] & 1 and p[3:6] == (0, 0, 0), "instant origin")
    for i in range(1, 901):
        b.hwt(0x52, -2)
        b.hwt(0x53, 4965+round(i*0.0015*65536/360))
        b.tick(10)
        p, = b.drain()
        require(p[0] == 1+i*10 and p[1] == 1 and p[2] & 1, "100 Hz standby")
    require(p[2] == 0x9B and abs(p[7]-150) <= 2 and abs(p[8]+122) <= 2, "lock and biases")
    require(not b.val(DMA+0x48), "spurious hardware calibration")
    return b


def zero_traces(axf):
    b = settle(axf)
    before = b.raw("filter")
    require(len(before) == 80, "unexpected filter ABI")
    costs = {}
    b.cmd(7, 1)
    costs["full_locked_tick"] = b.tick(measure=True)
    # The first Control_epoch after Link_next precedes ACK. Select the
    # next one *after* queueing, including the DMA start if the bus is free.
    def ack_time():
        events = b.trace.events
        start = next(i for i, e in enumerate(events) if e[0] == "Link_next")
        entry = next(i for i, e in enumerate(events) if e[0] == "Link_queue")
        end = next(i for i in range(entry+1, len(events)) if events[i][0] == "Control_epoch")
        return between([events[start], events[end]], "Link_next", "Control_epoch")
    costs["dispatch_locked"] = ack_time()
    ack, p = b.drain()
    require(ack[:5] == (7, 1, 0, 2, 0x9B) and p[1:6] == (2, 0x9B, 0, 0, 0)
            and p[7:9] == (150, -122), "locked ACK+POSE")
    require(before == b.raw("filter"), "zero changed filter")
    costs["zero_locked"] = b.measure("Control_zero_pose", 0, 0, 0)
    require(b.val("epoch_id", 2) == 3 and b.raw("filter") == before, "locked direct")
    b.put("epoch_id", 65535, 2)
    costs["zero_wrap"] = b.measure("Control_zero_pose", 0, 0, 0)
    require(b.val("epoch_id", 2) == 1 and b.raw("filter") == before, "epoch wrap")
    b.cmd(8, 2, arg=struct.pack("<iii", -(2**31), 2**31-1, -1800000001))
    b.tick()
    ack, p = b.drain()
    require(ack[:5] == (8, 2, 0, 2, 0x9B) and p[3:6] == (-(2**31), 2**31-1, -1800000001)
            and b.raw("filter") == before, "int32 pose")
    require(abs(struct.unpack("<f", b.raw("yaw_origin", 4))[0]) <= 3.141593, "origin range")
    # Exercise moving zeros at the boundary of the allowed sensor age.
    samples, entries, profiles = [], [], []
    def save_case(kind, sign, age):
        samples.append(ack_time())
        entries.append(between(b.trace.events, "Control_zero_pose", "Control_epoch"))
        profiles.append({"kind": kind, "sign": sign, "age_ms": age,
                         "entry": entries[-1], "dispatch": samples[-1]})
        require(max(r["sensitivity_cycles"] for r in (entries[-1], samples[-1])) < 1440,
                "zero trace over budget")

    for sign in (-1, 1):
        for age in (1, 2, 4, 10, 24, 39, 91, 120, 130, 171, 190, 199, 200):
            b.hwt(0x52, sign*32767)
            b.hwt(0x53, sign*32000)
            b.tick()
            b.drain()
            if age > 1:
                b.tick(age-1)
                b.drain()
            b.cmd(age, 1)
            before = b.raw("filter")
            b.tick(measure=True)
            save_case("integrated", sign, age)
            ack, p = b.drain()
            require(ack[0:3] == (age, 1, 0) and p[3:6] == (0, 0, 0)
                    and before == b.raw("filter"), "moving zero")
    # The first usable 0x52 may arrive only at zero. A separate case
    # recovers an invalid pose following an unbridgeable gap.
    for first_rate in (False, True):
        for sign in (-1, 1):
            for age in (2, 40, 89, 140, 175, 195, 200):
                b = Board(axf)
                b.hwt(0x53, sign*32760)
                b.tick()
                b.drain()
                if not first_rate:
                    b.tick(351)
                    p, = b.drain()
                    require(not p[2] & 1, "stale pose")
                    b.hwt(0x53, sign*32760)
                    b.hwt(0x52, sign*32767)
                    b.tick()
                    b.drain()
                b.tick(age-1)
                b.drain()
                if first_rate:
                    b.hwt(0x52, sign*32767)
                b.cmd(44, 1)
                b.tick(measure=True)
                save_case("first_rate" if first_rate else "recovery", sign, age)
                ack, p = b.drain()
                require(ack[:4] == (44, 1, 0, 2) and p[2] & 1 and p[3:6] == (0, 0, 0), "recovery")
    costs["moving_cases"] = len(samples)
    costs["profiles"] = profiles
    costs["dispatch_moving_max"] = max(samples, key=lambda t:t["weighted_cycles"])
    costs["zero_moving_max"] = max(entries, key=lambda t:t["weighted_cycles"])
    for key in ("zero_locked", "zero_wrap", "zero_moving_max", "dispatch_locked", "dispatch_moving_max"):
        require(costs[key]["sensitivity_cycles"] < 1440, f"{key} >= 20 us: {costs[key]}")
    require(b.cpu.reg_read(UC_ARM_REG_BASEPRI) == b.cpu.reg_read(UC_ARM_REG_PRIMASK) == 0, "mask leak")
    return costs


def flash_and_sensor(axf):
    b = settle(axf)
    cals = [(1, 1.04, 0.785, 2.356, 0.11, 0.03),
            (1, 1.05, 0.805, 2.376, -0.14, 0.03)]
    for seq, cal in enumerate(cals):
        addr = FLASH+0xF800+seq*1024
        b.flash_sr = 0x34
        before = b.byte_reads
        b.cmd(15+seq, 3, 1, struct.pack("<6f", *cal))
        b.push(5, b"\x55\x53\x10")
        b.push(6, b"\xa5\x5a\x02")
        b.tick()
        ack, pose = b.drain()
        require(ack[:5] == (15+seq, 3, 0, seq+2, 0xBB) and pose[1:3] == (seq+2, 0xBB),
                "inconsistent saved cal ACK")
        require(b.erases[-1] == addr and len(b.programs) == 18*(seq+1) and
                b.programs[-1] == (addr+34, 0xA55A) and b.val(FMC+16) & 128, "A/B order")
        require(b.byte_reads-before == 5*36, "expected two page reads plus erase, body and commit checks")
        r = b.raw(addr, 36)
        require(r[8:32] == struct.pack("<6f", *cal) and
                b.val(addr+4) == seq+1 and binascii.crc_hqx(r[:32], 65535) == b.val(addr+32, 2),
                "A/B data")
        require(b.val(DMA+0x5C) == 64 and b.val(DMA+0x70) == 128 and
                b.val("imu_frame_length", 1) == 0, "RX flush")
    pages = bytearray(b.raw(FLASH+0xF800, 2048))
    for index in (1, 0):
        reboot = Board(axf, bytes(pages))
        reboot.cmd(4, 5)
        reboot.tick()
        ack, = reboot.drain()
        require(ack[3] == 0 and ack[4] & 32 and
                struct.pack("<6f", *ack[5:]) == struct.pack("<6f", *cals[index]),
                "A/B reboot")
        pages[1024+34] ^= 1
    b.cmd(17, 4)
    b.tick()
    ack, = b.drain()
    require(ack[2] == 0 and ack[4] & 64, "IMU busy")
    sent = []
    for dt in (1, 1, 20, 1, 20000, 1, 20, 1, 20, 1, 20):
        b.tick(dt)
        b.drain()
        if b.val(DMA+0x44) & 1:
            require(b.val(DMA+0x48) == 5 and b.val(DMA+0x44) == 0x9B, "Ch4 TX")
            sent.append(b.raw(b.val(DMA+0x50), 5).hex())
            b.finish(4)
    require(sent == ["ffaa6988b5", "ffaa480100", "ffaa6988b5", "ffaa480000", "ffaa760000"],
            f"unexpected calibration writes {sent}")
    return {"page_erases": [hex(a) for a in b.erases], "program_halfwords": len(b.programs),
            "w1c": b.clears, "cal_byte_reads": b.byte_reads,
            "reboots": ["B valid", "B torn, A valid"], "hwt101_tx": sent}


def patch_checks(axf):
    """Drive commands through the compiled parser and inspect wire output."""
    axes = []
    for yaw in (0, 90, 180, -90, 37):
        for axis in (0, 1):
            b = Board(axf)
            b.hwt(0x53, 0)
            b.tick()
            b.drain()
            b.cmd(77, 2, 0, struct.pack("<iii", 0, 0, yaw*1000))
            b.tick()
            ack, p = b.drain()
            require(ack[:4] == (77, 2, 0, 2) and p[5] == yaw*1000, "heading setup")
            if not axis:
                b.put(GPIOA+8, 0x800)
                b.put(EXTI+20, 0x400)
                b.call("EXTI15_10_IRQHandler")
                b.put(EXTI+20, 0)
            for timer in (TIM1, TIM2):
                b.put(timer+36, 1987 if axis else 3974)
            b.hwt(0x53, 0)
            b.tick(10)
            p, = b.drain()
            a = math.radians(yaw+90*axis)
            dist = 500 if axis else 1000
            error = math.hypot(p[3]*0.01-dist*math.cos(a), p[4]*0.01-dist*math.sin(a))
            require(p[2] & 1 and error < 0.1, "SO2 displacement")
            axes.append([yaw, axis, p[3], p[4], round(error, 6)])

    b = Board(axf)
    para = b.sym["imu_para"]
    require(b.size["imu_para"] == 48, "IMU snapshot ABI")
    for k in range(51):
        b.hwt(0x52, 9+2*(k % 2))
        b.hwt(0x53, 0)
        b.tick(10)
        p, = b.drain()
        require(not p[2] & 2 and b.val(para+46, 1) == int(k == 50), "DC gate")
    b.cmd(78, 4)
    b.tick()
    ack, = b.drain()
    require(ack[:3] == (78, 4, 0) and ack[4] & 64, "IMU_BIAS_CAL admission")
    sent = 0
    start = b.now
    while b.val(para+44, 1) and b.now-start < 140:
        b.tick()
        b.drain()
        if b.val(DMA+0x44) & 1:
            sent += 1
            b.finish(4, False)
    elapsed = b.now-start
    require(sent == 6 and not b.val(para+44, 1) and b.val(DMA+0x5C) == 64 and
            not b.val(para+46, 1) and not b.val(para+40, 1), "TX abort")
    b.hwt(0x52, 0)
    b.hwt(0x53, 0)
    b.cmd(79, 5)
    b.tick()
    ack = b.drain()[0]
    require(ack[:3] == (79, 5, 0) and ack[4] & 0x59 == 0x19, "RX after abort")

    b = settle(axf)
    before = struct.unpack_from("<QQQI", b.raw("filter"), 24)
    b.tick(1999)
    b.drain()
    b.hwt(0x52, -2)
    b.hwt(0x53, 5210)
    b.cmd(80, 5)
    b.tick()
    ack = b.drain()[0]
    after = struct.unpack_from("<QQQI", b.raw("filter"), 24)
    require(ack[:3] == (80, 5, 0) and not ack[4] & 3 and
            after == (max(10000000, before[0]), 0, 305000000, 4000000) and
            all(before[i] < after[i] for i in (2,3)), "2 s covariance recovery")
    return {"axes_deg_axis_xcmm_ycmm_errmm": axes, "dc_admitted_ms": 500,
            "failed_tx": sent, "abort_ms": elapsed, "p_before": list(before), "p_after": list(after)}


def lever_test(axf):
    # Quantized inverse kinematics through SET_CAL_SAVE, real timer and
    # EXTI handlers, raw sensor DMA, and the transmitted 100 Hz poses.
    unit = 0.029*2*math.pi/1024/(math.sqrt(2)*math.pi/256)
    cal = struct.pack("<6f", 1, 1, math.pi/4, 3*math.pi/4, 12*unit, -4*unit)
    out = {}
    for deg in (90, -90, 180, -180, 360, -360):
        b = Board(axf)
        b.hwt(0x53, 0)
        b.tick()
        b.drain()
        b.cmd(55, 3, 0, cal)
        b.tick()
        ack, p = b.drain()
        require(ack[:4] == (55, 3, 0, 2) and struct.pack("<6f", *ack[5:]) == cal and
                p[1] == 2 and p[3:6] == (0, 0, 0), "lever install")
        sign = 1 if deg > 0 else -1
        count = abs(deg)*128//90
        if sign == -1:
            b.put(GPIOA+8, 0)
            b.put(EXTI+20, 0xC00)
            b.call("EXTI15_10_IRQHandler")
            b.put(EXTI+20, 0)
        peak_x = peak_y = excursion = frames = 0
        for step in range(1, count+1):
            b.put(TIM1+36, 4*step)
            b.put(TIM2+36, 8*step)
            b.hwt(0x53, sign*128*step)
            b.tick()
            if step == count:
                b.tick(10-count%10)
            sent = b.drain()
            require(len(sent) == int(step%10 == 0 or step == count), "lever stream cadence")
            if sent:
                p, = sent
                frames += 1
                peak_x, peak_y = max(peak_x, abs(p[3])), max(peak_y, abs(p[4]))
                excursion = max(excursion, 1000*math.hypot(*struct.unpack("<ff", b.raw("confirmed", 8))))
                require(p[1] == 2 and p[2] & 1 and abs(p[5] - sign*step*180000/256) < 1.01,
                        "lever epoch/heading")
        require(peak_x < 5 and peak_y < 5 and excursion > 100 and abs(p[5]-1000*deg) <= 1,
                f"lever error {deg} deg")
        out[str(deg)] = {"steps": [sign*4*count, sign*8*count], "poses": frames,
                         "peak_abs_cmm": [peak_x, peak_y], "P_peak_mm": round(excursion, 5)}
    return out


def dropout_test(axf):
    out = {}
    for sign in (1, -1):
        b = Board(axf)
        b.hwt(0x52, sign*32000)
        b.hwt(0x53, 0)
        b.tick()
        b.drain()
        rate = sign*32000*2000/32768
        for t in range(1, 351):
            b.put(TIM1+36, t)
            b.put(TIM2+36, 2*t)
            if t in (220, 300):
                b.put(UART1, 4 if t == 220 else 2)
                b.call("USART1_IRQHandler")
                b.put(UART1, 0)
            if t == 350:
                b.hwt(0x53, round(rate*t/1000*65536/360))
            b.tick()
            sent = b.drain()
            require(len(sent) == int(t%10 == 0), "dropout cadence")
            if sent:
                p, = sent
                require(p[2] & 1 and p[-1] == (t if t < 350 else 0) and
                        abs(p[5] - rate*t) < 4, "dropout prediction")
                if t in (220, 300):
                    require(p[2] & (4|8|16) == 4, "RX fault flags")
        require(not (p[2] & 4) and abs(p[3])+abs(p[4]) > 0, "dropout rejoin")
        out[str(sign)] = {"yaw_mdeg": p[5], "poses": 35, "fault_ms": [220, 300],
                          "final_cmm": [p[3], p[4]]}
    return out


def bridge(axf, mode):
    burst = mode in ("plus_burst", "lever_burst")
    lx, ly = (0.12, 0.05) if mode == "lever_burst" else (0.0, 0.0)
    pages = None
    if lx:
        cal = struct.pack("<II6f", 0x33434F50, 1, 1, 1, math.pi/4, 3*math.pi/4, lx, ly)
        pages = (cal+struct.pack("<HH", binascii.crc_hqx(cal, 65535), 0xA55A)).ljust(2048, b"\xff")
    b = Board(axf, pages)
    b.hwt(0x52, 0)
    b.hwt(0x53, 0)
    b.tick()
    b.drain()
    angle, raw = 0.0, 0
    costs = {}
    rates = []
    for t in range(1, 351):
        if mode == "every_ms" or burst or (t-1) % 5 == 0:
            raw = 2949 if mode == "constant" else round(9000*math.cos(t*0.08))
            b.hwt(0x52, raw)
        rate = raw*2000.0/32768*0.001
        rates.append(rate)
        angle += rate
        b.put(TIM1+36, 2*t)
        b.put(TIM2+36, t)
        if burst:
            body = struct.pack("<BBHHBBH24s", 2, 16, 30, 28, 5, 0, 0, b"")
            packet = b"\xa5\x5a" + body + struct.pack("<H", binascii.crc_hqx(body, 65535))
            if t == 349:
                b.push(6, packet[:-1])
            if t == 350:
                b.push(6, packet[-1:])
                b.cmd(31, 5)
                b.push(6, packet[:8])  # 47 bytes arrive, two complete commands
        if t == 350:
            code = round(angle*65536/360)
            b.hwt(0x53, code)
        if t in (1, 340, 350):
            costs[{1:"ordinary", 340:"projection", 350:"commit"}[t]] = b.tick(measure=True)
        else:
            b.tick()
        frames = b.drain()
        if burst and t == 350:
            require([p[:3] for p in frames[:2]] == [(30, 5, 0), (31, 5, 0)], "burst replies")
            frames = frames[2:]
        require(len(frames) == int(t % 10 == 0), "missed 100 Hz slot")
        if frames:
            p, = frames
            require(p[0:2] == (1+t, 1) and p[2] & 1 and bool(p[2] & 4) == (120 < t < 350),
                    f"bridge flags at {t}")
            require(abs(p[5]*0.001 - angle) < 0.004, "bridge heading")
            require(bool(p[2] & 32) == bool(lx), "persisted lever")
    residual = (code*360/65536-angle)/350
    x = y = a = 0.0
    unit = 0.029*2*math.pi/1024/math.sqrt(2)
    for rate in rates:
        d = math.radians(rate+residual)
        m = a+d/2
        q = unit*math.sin(d/2)/(d/2) if d else unit
        x += q*(-math.cos(m)-3*math.sin(m))
        y += q*(-math.sin(m)+3*math.cos(m))
        a += d
    x += (1-math.cos(a))*lx+math.sin(a)*ly
    y += (1-math.cos(a))*ly-math.sin(a)*lx
    require(math.hypot(x*1000-0.01*p[3], y*1000-0.01*p[4]) < 0.02, "AXF SE(2) endpoint")
    for result in costs.values():
        require(result["sensitivity_cycles"] < 72000, f"1 ms budget exceeded: {result}")
    return costs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("axf", type=Path, nargs="?", default=ROOT/"firmware"/(NAME+".axf"))
    parser.add_argument("--out", type=Path, help="write a fresh JSON trace")
    parser.add_argument("--compare", type=Path, help="compare with a previous trace")
    args = parser.parse_args()
    axf = args.axf
    report = {
        "model": "Cortex-M3 weighted instruction trace at 72 MHz, no physical timing",
        "weights": WEIGHTS,
        "axf_sha256": hashlib.sha256(axf.read_bytes()).hexdigest(),
        "startup": check_startup(axf),
        "patch": patch_checks(axf),
        "wire_goldens": wire_goldens(axf),
        "dma_races": race_dma(axf),
        "dma_crosscheck": crosscheck_dma(axf),
        "zero": zero_traces(axf),
        "flash": flash_and_sensor(axf),
        "lever": lever_test(axf),
        "dropout": dropout_test(axf),
        "bridge": {k: bridge(axf, k) for k in ("constant", "variable", "every_ms", "plus_burst", "lever_burst")},
    }
    if args.compare:
        require(json.loads(args.compare.read_text(encoding="utf-8")) == report, "AXF replay mismatch")
    if args.out:
        args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\n")
    if not (args.out or args.compare):
        print(json.dumps(report, indent=2))
    else:
        print("Replayed", report["axf_sha256"], report["zero"]["moving_cases"], "moving ZERO cases")
    print("PASS AXF from reset vector, IO/IRQ, zero, epoch, lever, NE/FE dropout, nonblocking IMU calibration, A/B reboot, 350 ms trajectory")


if __name__ == "__main__":
    main()
