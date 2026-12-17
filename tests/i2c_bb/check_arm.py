# /// script
# requires-python = ">=3.10"
# dependencies = ["unicorn==2.1.4"]
# ///
"""Run with make fw_adv200 && uv run tests/i2c_bb/check_arm.py [elf_prefix] from the repo root.

Exercises the linked ARM driver on a virtual BMI160 bus with a synthetic DWT
cycle counter (crossing 32-bit wraparound) and TIM5 counter. Verifies functional
protocol behavior, NACK propagation, stuck-SDA STOP cleanup, clock stretching
(including post-rise write-bit HIGH duration), and minimum DWT cycle budgets per
rate preset.
"""

import subprocess
import sys
from pathlib import Path
from struct import pack

from unicorn import (
    UC_ARCH_ARM,
    UC_HOOK_CODE,
    UC_MODE_MCLASS,
    UC_MODE_THUMB,
    Uc,
)
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_SP,
    UC_CPU_ARM_CORTEX_M4,
)

FLASH, RAM = 0x08000000, 0x20000000
GPIOA, GPIOB = 0x40020000, 0x40020400
TIM5_CNT = 0x40000C24
DWT_BASE = 0xE0001000
DWT_CYCCNT = DWT_BASE + 4
HCLK = 168_000_000
SAMPLE = bytes.fromhex("017fff3400ab12cd80112255")


def ns_to_cyc(ns):
    return (HCLK * ns + 999_999_999) // 1_000_000_000


EXPECTED_TIMING = {
    0: (ns_to_cyc(4700), ns_to_cyc(4000), ns_to_cyc(10000), ns_to_cyc(250)),
    1: (ns_to_cyc(2500), ns_to_cyc(2000), ns_to_cyc(5000), ns_to_cyc(250)),
    2: (ns_to_cyc(1300), ns_to_cyc(600), ns_to_cyc(2500), ns_to_cyc(150)),
    3: (ns_to_cyc(700), ns_to_cyc(400), ns_to_cyc(1250), ns_to_cyc(100)),
    4: (ns_to_cyc(500), ns_to_cyc(300), ns_to_cyc(1000), ns_to_cyc(100)),
    255: (ns_to_cyc(2500), ns_to_cyc(2000), ns_to_cyc(5000), ns_to_cyc(250)),
}


def bits(byte):
    return [(byte >> i) & 1 for i in reversed(range(8))]


# SDA driven by the controller on each SCL release. An extra rising edge
# precedes the repeated START and another precedes STOP.
BURST = (
    bits(0xD0)
    + [1]
    + bits(0x0C)
    + [1, 1]
    + bits(0xD1)
    + [1]
    + ([1] * 8 + [0]) * 11
    + [1] * 9
    + [0]
)


def check(
    image,
    symbols,
    rate,
    stretch=0,
    step=1,
    rise_reads=0,
    probe=False,
    nack_edge=None,
    stuck_sda_stop=False,
    stuck_sda_reading=False,
):
    cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    cpu.mem_map(FLASH, 0x100000)
    cpu.mem_write(FLASH, image)
    cpu.mem_map(RAM, 0x20000)

    # i2c_bb_state with SDA on PB2 and SCL on PA15, ARM short enums.
    cpu.mem_write(RAM, pack("<IIIIB", GPIOB, 2, GPIOA, 15, rate))
    tx, rx, sp = RAM + 128, RAM + 256, RAM + 0x1F000
    cpu.mem_write(tx, b"\x0c")
    cpu.mem_write(sp, pack("<II", rx, 0 if stuck_sda_stop and not stuck_sda_reading else len(SAMPLE)))
    cpu.reg_write(UC_ARM_REG_SP, sp)
    cpu.reg_write(UC_ARM_REG_LR, FLASH | 1)
    args = (RAM, 1, 1, 0xD0) if probe else (RAM, 0x68, tx, 1)
    for reg, arg in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
        cpu.reg_write(reg, arg)

    edges = []
    sleeps = []
    sda = scl = 1
    timer_reads = scl_reads = 0
    hold_reads = 2 if step > 140000 else 4
    # Start DWT right before 32-bit wraparound so every test crosses 0xFFFFFFFF -> 0.
    dwt = 0xFFFFF800
    dwt_step = 4

    last_scl_low = None
    last_sda_chg = None
    last_scl_obs_high = None
    min_low = None
    min_high = None
    min_period = None
    min_setup = None
    stretched_high_dur = None
    waiting_post_stretch = False
    stop_extra_clocks = 0
    in_stop_recovery = False

    def tick_dwt(uc, pc, size, data):
        nonlocal dwt
        dwt = (dwt + dwt_step) & 0xFFFFFFFF

    def write_gpio(uc, offset, size, value, base):
        nonlocal sda, scl, scl_reads, last_scl_low, last_sda_chg, last_scl_obs_high
        nonlocal min_low, min_high, min_period, min_setup, stretched_high_dur, waiting_post_stretch
        nonlocal stop_extra_clocks
        address = base + offset
        if address in (GPIOB + 24, GPIOB + 26):
            assert value == 1 << 2
            sda = int(address == GPIOB + 24)
            last_sda_chg = dwt
        else:
            assert address in (GPIOA + 24, GPIOA + 26) and value == 1 << 15
            if address == GPIOA + 24 and not scl:
                edges.append(sda)
                scl_reads = 0
                if in_stop_recovery:
                    stop_extra_clocks += 1
                if last_scl_low is not None and not in_stop_recovery:
                    dl = (dwt - last_scl_low) & 0xFFFFFFFF
                    min_low = dl if min_low is None else min(min_low, dl)
                if last_sda_chg is not None and not in_stop_recovery:
                    ds = (dwt - last_sda_chg) & 0xFFFFFFFF
                    min_setup = ds if min_setup is None else min(min_setup, ds)
            elif address == GPIOA + 26 and scl:
                if last_scl_obs_high is not None and not in_stop_recovery:
                    dh = (dwt - last_scl_obs_high) & 0xFFFFFFFF
                    min_high = dh if min_high is None else min(min_high, dh)
                    if waiting_post_stretch:
                        stretched_high_dur = dh
                        waiting_post_stretch = False
                if last_scl_low is not None and not in_stop_recovery:
                    dp = (dwt - last_scl_low) & 0xFFFFFFFF
                    min_period = dp if min_period is None else min(min_period, dp)
                last_scl_low = dwt
                last_scl_obs_high = None
            scl = int(address == GPIOA + 24)

    def read(uc, offset, size, base):
        nonlocal timer_reads, scl_reads, last_scl_obs_high, waiting_post_stretch, in_stop_recovery
        address = base + offset
        edge = len(edges)
        if address == DWT_CYCCNT:
            return dwt
        if address == TIM5_CNT:
            timer_reads += 1
            # Cross the 32-bit wrap on the first elapsed-time check.
            return (0xFFFFFFF0 + (timer_reads - 1) * step) & 0xFFFFFFFF
        if address == GPIOA + 16:
            scl_reads += 1
            if stretch and edge == stretch:
                # Hold SCL low past the 1 us DWT rise-poll window and until
                # wait_for_scl_slow() has performed hold_reads TIM5 samples.
                if timer_reads < hold_reads:
                    return 0
            elif rise_reads and scl and scl_reads <= rise_reads:
                # Model STM32F4 2-HCLK IDR synchronizer + open-drain RC rise.
                return 0
            if scl and last_scl_obs_high is None:
                last_scl_obs_high = dwt
                if stretch and edge == stretch:
                    waiting_post_stretch = True
            return 1 << 15

        assert address == GPIOB + 16
        if stuck_sda_stop and edge >= (137 if stuck_sda_reading else 19) and not in_stop_recovery:
            in_stop_recovery = True
            return 0
        if nack_edge is not None and edge == nack_edge:
            return 1 << 2
        if edge in (9, 18, 28):
            return int(probe) << 2  # Address probe gets a NACK.
        if 29 <= edge <= 136:
            byte, bit = divmod(edge - 29, 9)
            if bit < 8:
                return bits(SAMPLE[byte])[bit] << 2
        return sda << 2

    def skip_os(uc, pc, size, data):
        if pc == symbols["chThdSleep"]:
            assert uc.reg_read(UC_ARM_REG_R0) == 1
            sleeps.append(timer_reads)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    for base in (GPIOA, TIM5_CNT & ~4095, DWT_BASE):
        cpu.mmio_map(base, 4096, read, base, write_gpio, base)
    cpu.hook_add(UC_HOOK_CODE, tick_dwt)
    for name in ("chMtxLock", "chMtxUnlock", "chThdSleep"):
        cpu.hook_add(UC_HOOK_CODE, skip_os, begin=symbols[name], end=symbols[name])

    entry = "i2c_bb_write_byte" if probe else "i2c_bb_tx_rx"
    cpu.emu_start(symbols[entry] | 1, FLASH, timeout=5_000_000)
    assert cpu.reg_read(UC_ARM_REG_PC) == FLASH
    result = cpu.reg_read(UC_ARM_REG_R0)
    error = cpu.mem_read(RAM + 18, 1)[0]
    has_started = cpu.mem_read(RAM + 17, 1)[0]

    if step > 140000:
        assert error and not result and timer_reads == 2 and not sleeps
        assert not has_started and sda and scl
        return

    if stuck_sda_stop:
        assert error and not result and not has_started and sda and scl
        # Read-mode stuck SDA sends 9 recovery clocks + 1 final STOP clock; write-mode sends only 1.
        expected_extra = 10 if stuck_sda_reading else 1
        assert stop_extra_clocks == expected_extra, (stuck_sda_reading, stop_extra_clocks)
        return

    if nack_edge is not None:
        assert not result and not error and not has_started and sda and scl
        return

    assert result and not error and scl and sda and not has_started
    if probe:
        assert edges == bits(0xD0) + [1, 0]
    else:
        assert edges == BURST and cpu.mem_read(rx, len(SAMPLE)) == SAMPLE

    assert timer_reads == (hold_reads if stretch else 0), (stretch, timer_reads)
    assert sleeps == [i + 1 for i in range(1, hold_reads) if i * step > 2800]

    exp_low, exp_high, exp_period, exp_setup = EXPECTED_TIMING[rate]
    if not stretch and not probe:
        assert min_low >= exp_low, (rate, min_low, exp_low)
        assert min_high >= exp_high, (rate, min_high, exp_high)
        assert min_period >= exp_period, (rate, min_period, exp_period)
        assert min_setup >= exp_setup, (rate, min_setup, exp_setup)
    if stretch in (1, 29):
        # Verify post-rise HIGH duration on BOTH write bit (edge 1) and read bit (edge 29).
        assert stretched_high_dur is not None and stretched_high_dur >= exp_high, (
            stretch,
            stretched_high_dur,
            exp_high,
        )


if __name__ == "__main__":
    fw = Path(sys.argv[1] if len(sys.argv) > 1 else "build/adv200/adv200")
    image = fw.with_suffix(".bin").read_bytes()
    nm = subprocess.check_output(["arm-none-eabi-nm", fw.with_suffix(".elf")], text=True)
    symbols = {}
    for line in nm.splitlines():
        fields = line.split()
        if len(fields) == 3:
            symbols[fields[2]] = int(fields[0], 16)

    for rate in (0, 1, 2, 3, 4, 255):
        check(image, symbols, rate)
    # Short open-drain SCL rise (3 low IDR reads on every rising edge) must
    # stay inside the DWT rise-poll fast path with zero TIM5 reads.
    check(image, symbols, 4, rise_reads=3)
    check(image, symbols, 3, rise_reads=3)
    for edge in (1, 19, 29, 137):  # Write, repeated START, read, STOP.
        check(image, symbols, 4, stretch=edge, step=20)
    for step in (2800, 2801, 140001):
        check(image, symbols, 4, stretch=29, step=step)
    check(image, symbols, 4, probe=True)
    check(image, symbols, 2, nack_edge=9)   # Address NACK in tx_rx returns false.
    check(image, symbols, 2, nack_edge=18)  # Data NACK in tx_rx returns false.
    check(image, symbols, 2, stuck_sda_stop=True, stuck_sda_reading=True)
    check(image, symbols, 2, stuck_sda_stop=True, stuck_sda_reading=False)
    print(f"Software I2C ARM checks passed ({fw})")
