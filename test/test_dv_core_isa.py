# SPDX-License-Identifier: Apache-2.0
"""Blind Design Verification (DV) Suite for SISTER v1.2.2 Active Core & ISA (`sister_core`).

Verifies all 8 SISTER ISA v1.2.2 opcodes (`JMP`, `OUT`, `IN`, `SET`, `WAIT_TO`,
`FIFO`, `MOV`, `CAP`), `SIDE` and `[DELAY]` modifiers, open-drain pin modes
(`out_od`, `side_pindir`), `IDLE -> PREFETCH -> RUN` dual-core phase lock, and
zero-jitter branching under `CLKDIV >= 2` strictly against `docs/architecture.md` v1.2.2.
"""

import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

from sw.assembler import assemble, assemble_with_labels
from sw.host_driver import (
    CSR_C0_CLKDIV,
    CSR_C0_DBG,
    CSR_C0_PIN_CFG1,
    CSR_C0_PIN_CFG2,
    CSR_C0_TIMEOUT,
    CSR_C1_CLKDIV,
    CSR_C1_DBG,
    CSR_C1_PIN_CFG1,
    CSR_C1_PIN_CFG2,
    CSR_C1_TIMEOUT,
    CSR_CAP_CTRL,
    CSR_CAP_WPTR,
    CSR_GLOBAL_CTRL,
    CSR_GLOBAL_STATUS,
    CSR_IRQ_CTRL,
    CSR_PIN_OWNER,
    SisterHostDriver,
    pack_ui,
)
from sw.log_analyzer import decode_capture, decode_record

# GLOBAL_CTRL bit masks (Section 7)
CTRL_CORE0_EN = 1 << 0
CTRL_CORE1_EN = 1 << 1
CTRL_CAP_EN = 1 << 2
CTRL_SW_RST_CORES = 1 << 3
CTRL_CAP_CLR = 1 << 4
CTRL_EXT_TRIG_EN = 1 << 5

# GLOBAL_STATUS bit masks (Section 7)
STAT_C0_TX_FULL = 1 << 0
STAT_C0_RX_EMPTY = 1 << 1
STAT_C1_TX_FULL = 1 << 2
STAT_C1_RX_EMPTY = 1 << 3
STAT_CAP_FULL = 1 << 4
STAT_CAP_OVF = 1 << 5
STAT_C0_TIMEOUT = 1 << 6
STAT_C1_TIMEOUT = 1 << 7

# uo_out bit masks (Section 3)
UO_CORE0_ACTIVE = 1 << 1
UO_CORE1_ACTIVE = 1 << 2
UO_CAP_ALERT = 1 << 3
UO_C0_RX_VALID = 1 << 4
UO_C1_RX_VALID = 1 << 5

SET_W_CODE = {1: 0b00, 2: 0b01, 4: 0b10, 5: 0b11}
OUT_W_CODE = {1: 0b00, 2: 0b01, 4: 0b10, 8: 0b11}


def pack_pin_cfg1(
    out_base: int = 0,
    set_base: int = 0,
    side_base: int = 0,
    in_base: int = 0,
    jmp_pin: int = 0,
) -> int:
    """Pack `CORE_PIN_CFG1` (`0x12` / `0x22`) per Section 7."""
    return (
        (out_base & 0x7)
        | ((set_base & 0x7) << 3)
        | ((side_base & 0x7) << 6)
        | ((in_base & 0x7) << 9)
        | ((jmp_pin & 0x7) << 12)
    )


def pack_pin_cfg2(
    shift_dir: int = 0,
    side_en: int = 0,
    side_pindir: int = 0,
    out_od: int = 0,
    set_w: int = 1,
    out_w: int = 1,
    pc_start: int = 0,
) -> int:
    """Pack `CORE_PIN_CFG2` (`0x13` / `0x23`) per Section 5 & Section 7."""
    return (
        (shift_dir & 0x1)
        | ((side_en & 0x1) << 1)
        | ((side_pindir & 0x1) << 2)
        | ((out_od & 0x1) << 3)
        | (SET_W_CODE[set_w] << 4)
        | (OUT_W_CODE[out_w] << 6)
        | ((pc_start & 0xFF) << 8)
    )


def bitrev16(val: int) -> int:
    """16-bit bit-reversal (`val[i] -> out[15 - i]`)."""
    out = 0
    for i in range(16):
        if (val >> i) & 1:
            out |= 1 << (15 - i)
    return out


def rotr8(val: int, sh: int) -> int:
    """Rotate 8-bit `val` right by `sh` bits (`0..7`)."""
    v = val & 0xFF
    s = sh & 0x7
    if s == 0:
        return v
    return ((v >> s) | (v << (8 - s))) & 0xFF


async def init_dut(dut) -> SisterHostDriver:
    """Start 60 MHz clock, assert chip-wide async reset `rst_n`, and return driver."""
    drv = SisterHostDriver(dut)
    clock = Clock(dut.clk, 16666, unit="ps")  # ~60 MHz
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await drv.wait_cycles(10)
    dut.rst_n.value = 1
    await drv.wait_cycles(6)
    return drv


# ==============================================================================
# 1. JMP Conditions (All 8 CONDs, post-decrement, TIMEOUT rules, REL5 bounds)
# ==============================================================================


@cocotb.test()
async def test_jmp_always_and_rel5_bounds(dut):
    """Verify `JMP ALWAYS` (`COND=000`) including exact `REL5` boundaries (+15 and -16)."""
    drv = await init_dut(dut)

    # PC layout exercising REL5 = +15, -16, +13, +3, and 0:
    # PC=0 : CAP 0x01
    # PC=1 : JMP ALWAYS, +15   -> lands at PC=16 (max positive REL5 = +15)
    # PC=2..3: CAP 0xEE        (skipped)
    # PC=4 : CAP 0x04          (target of REL5 = -16 from PC=20)
    # PC=5 : JMP ALWAYS, +13   -> lands at PC=18 (REL5 = +13)
    # PC=6..15: 10x CAP 0xEE   (skipped)
    # PC=16: CAP 0x10
    # PC=17: JMP ALWAYS, +3    -> lands at PC=20 (REL5 = +3)
    # PC=18: CAP 0x12          (final marker)
    # PC=19: JMP ALWAYS, 0     (halt at PC=19, REL5 = 0)
    # PC=20: JMP ALWAYS, -16   -> lands at PC=4  (min negative REL5 = -16)
    prog_lines = [
        "    CAP 0x01",         # 0
        "    JMP ALWAYS, +15",  # 1 -> 16
        "    CAP 0xEE",         # 2
        "    CAP 0xEE",         # 3
        "    CAP 0x04",         # 4
        "    JMP ALWAYS, +13",  # 5 -> 18
    ] + ["    CAP 0xEE"] * 10 + [  # 6..15
        "    CAP 0x10",         # 16
        "    JMP ALWAYS, +3",   # 17 -> 20
        "    CAP 0x12",         # 18
        "    JMP ALWAYS, 0",    # 19 -> 19 (halt)
        "    JMP ALWAYS, -16",  # 20 -> 4
    ]
    prog = assemble("\n".join(prog_lines))
    assert len(prog) == 21

    await drv.wr_prog(0, prog)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0)
    await drv.wr_csr(CSR_CAP_CTRL, 0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)

    await drv.wait_cycles(60)
    dbg = await drv.rd_csr(CSR_C0_DBG)
    assert (dbg & 0xFF) == 19, f"Expected Core 0 halted at PC=19, got PC={dbg & 0xFF}"

    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr == 4, f"Expected 4 CAP events, got CAP_WPTR={wptr}"
    events = decode_capture(await drv.rd_cap(wptr))
    tags = [ev["payload"] for ev in events]
    assert tags == [0x01, 0x10, 0x04, 0x12], f"REL5 boundary jump trace mismatch: {[hex(t) for t in tags]}"

    # Also verify 8-bit PC wraparound (`0xFF -> 0x00` sequential, plus `REL5` wrap across 0x00/0xFF):
    # Start at pc_start = 253 (0xFD):
    #   PC=253: CAP 0xFD
    #   PC=254: JMP ALWAYS, +4   -> (254 + 4) & 0xFF = 2!
    #   PC=255: CAP 0xFA         -> reached via JMP -4 from PC=3, then sequentially wraps 255 -> 0!
    #   PC=0  : CAP 0x00
    #   PC=1  : JMP ALWAYS, 0    -> halt at PC=1
    #   PC=2  : CAP 0x02
    #   PC=3  : JMP ALWAYS, -4   -> (3 - 4) & 0xFF = 255!
    prog_hi = assemble("CAP 0xFD\nJMP ALWAYS, +4\nCAP 0xFA\n")
    prog_lo = assemble("CAP 0x00\nJMP ALWAYS, 0\nCAP 0x02\nJMP ALWAYS, -4\n")
    await drv.wr_prog(0, prog_hi, start_addr=253)
    await drv.wr_prog(0, prog_lo, start_addr=0)
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(pc_start=253))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
    await drv.wait_cycles(50)
    assert ((await drv.rd_csr(CSR_C0_DBG)) & 0xFF) == 1
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    wptr_wrap = await drv.rd_csr(CSR_CAP_WPTR)
    tags_wrap = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr_wrap))]
    assert tags_wrap == [0xFD, 0x02, 0xFA, 0x00], (
        f"8-bit PC wraparound mismatch: expected [0xFD, 0x02, 0xFA, 0x00], got {[hex(t) for t in tags_wrap]}"
    )


@cocotb.test()
async def test_jmp_x_dec_and_y_dec_post_decrement(dut):
    """Verify `JMP X--` (`001`) and `JMP Y--` (`010`) taken/not-taken, 16-bit borrow, & `0 -> 0xFFFF` wrap."""
    drv = await init_dut(dut)

    # 1. X=2 loop -> 3 iterations (2->1 taken, 1->0 taken, 0->0xFFFF fallthrough)
    # 2. Y=3 loop -> 4 iterations (3->2 taken, 2->1 taken, 1->0 taken, 0->0xFFFF fallthrough)
    # 3. 16-bit borrow across byte boundary: X=0x0100 -> taken once -> X=0x00FF; Y=0x0100 -> taken once -> Y=0x00FF
    prog = assemble(
        """
        SET X, 2
    x_loop:
        CAP 0xA0
        JMP X--, x_loop
        MOV ISR, X
        PUSH              ; rx[0] = 0xFFFF

        SET Y, 3
    y_loop:
        CAP 0xB0
        JMP Y--, y_loop
        MOV ISR, Y
        PUSH              ; rx[1] = 0xFFFF

        ; 16-bit borrow test: 0x0100 -> 0x00FF
        PULL              ; 0x0100
        MOV X, OSR
        MOV Y, OSR
        JMP X--, x16_ok
        CAP 0xEE
    x16_ok:
        MOV ISR, X
        PUSH              ; rx[2] = 0x00FF
        JMP Y--, y16_ok
        CAP 0xEE
    y16_ok:
        MOV ISR, Y
        PUSH              ; rx[3] = 0x00FF
    halt:
        JMP halt
        """
    )

    await drv.wr_prog(0, prog)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_CAP_CTRL, 0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.push_tx(0, 0x0100)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)

    await drv.wait_cycles(110)
    dbg = await drv.rd_csr(CSR_C0_DBG)
    assert ((dbg >> 8) & 0xFF) == 0xFF, f"Expected C0_DBG live X[7:0]=0xFF, got 0x{(dbg >> 8) & 0xFF:02X}"

    rx = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]

    assert tags == [0xA0, 0xA0, 0xA0, 0xB0, 0xB0, 0xB0, 0xB0], (
        f"Expected 3x 0xA0 and 4x 0xB0 with no 0xEE, got {[hex(t) for t in tags]}"
    )
    assert rx == [0xFFFF, 0xFFFF, 0x00FF, 0x00FF], (
        f"Post-decrement / 16b borrow mismatch: expected [0xFFFF, 0xFFFF, 0x00FF, 0x00FF], got {[hex(w) for w in rx]}"
    )


@cocotb.test()
async def test_jmp_x_ne_y_16bit(dut):
    """Verify `JMP X!=Y` (`011`) across full 16-bit equality and inequality (upper & lower bytes)."""
    drv = await init_dut(dut)

    prog = assemble(
        """
        ; Pair 1: 0x0105 vs 0x0005 (upper byte differs -> TAKEN)
        PULL
        MOV X, OSR
        PULL
        MOV Y, OSR
        JMP X!=Y, p1_taken
        CAP 0xEE
        JMP p2
    p1_taken:
        CAP 0x11

    p2: ; Pair 2: 0xA55A vs 0xA55B (LSB differs -> TAKEN)
        PULL
        MOV X, OSR
        PULL
        MOV Y, OSR
        JMP X!=Y, p2_taken
        CAP 0xEE
        JMP p3
    p2_taken:
        CAP 0x21
        MOV ISR, X
        PUSH
        MOV ISR, Y
        PUSH

    p3: ; Pair 3: 0xA55A vs 0xA55A (exact 16b match -> NOT TAKEN)
        PULL
        MOV X, OSR
        PULL
        MOV Y, OSR
        JMP X!=Y, bad
        CAP 0x30

        ; Pair 4: 0x0000 vs 0x0000 (zero match -> NOT TAKEN)
        SET X, 0
        SET Y, 0
        JMP X!=Y, bad
        CAP 0x40
    halt:
        JMP halt
    bad:
        CAP 0xFE
        JMP halt
        """
    )

    await drv.wr_prog(0, prog)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_CAP_CTRL, 0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)

    await drv.push_tx(0, [0x0105, 0x0005, 0xA55A, 0xA55B])
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
    await drv.wait_cycles(40)
    await drv.push_tx(0, [0xA55A, 0xA55A])
    await drv.wait_cycles(60)

    rx = await drv.pop_rx(0, 2)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
    assert tags == [0x11, 0x21, 0x30, 0x40], f"JMP X!=Y trace mismatch: {[hex(t) for t in tags]}"
    assert rx == [0xA55A, 0xA55B], f"JMP X!=Y mutated X/Y: got {[hex(w) for w in rx]}"


@cocotb.test()
async def test_jmp_pin_eq1_and_pin_eq0(dut):
    """Verify `JMP PIN==1` (`100`) and `JMP PIN==0` (`101`) taken & not-taken across `jmp_pin` 0, 4, 7."""
    drv = await init_dut(dut)

    prog = assemble(
        """
        JMP PIN==1, p1_taken
        CAP 0x10
        JMP check_p0
    p1_taken:
        CAP 0x11

    check_p0:
        JMP PIN==0, p0_taken
        CAP 0x20
        JMP halt
    p0_taken:
        CAP 0x21
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    for jmp_pin in (0, 4, 7):
        await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(jmp_pin=jmp_pin))

        dut.uio_in.value = 1 << jmp_pin
        await drv.wait_cycles(5)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
        await drv.wait_cycles(30)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        tags_hi = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
        assert tags_hi == [0x11, 0x20], (
            f"jmp_pin={jmp_pin} (pin=1): expected [0x11, 0x20], got {[hex(t) for t in tags_hi]}"
        )

        dut.uio_in.value = (~(1 << jmp_pin)) & 0xFF
        await drv.wait_cycles(5)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
        await drv.wait_cycles(30)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        tags_lo = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
        assert tags_lo == [0x10, 0x21], (
            f"jmp_pin={jmp_pin} (pin=0): expected [0x10, 0x21], got {[hex(t) for t in tags_lo]}"
        )


@cocotb.test()
async def test_jmp_osr_empty_and_saturating_cnt(dut):
    """Verify `JMP OSR_EMPTY` (`111`) tracking across 1/2/4/8 shifts and saturating `osr_cnt`."""
    drv = await init_dut(dut)

    # Place `bad` trap in the middle (`PC=14`) so every instruction before and after is within REL5 (-16..+15)!
    prog = assemble(
        """
        ; 1. Immediately after sw_rst_cores, OSR is empty (osr_cnt == 0)
        JMP OSR_EMPTY, init_empty_ok
        JMP bad
    init_empty_ok:
        CAP 0x01

        ; 2. PULL sets osr_cnt = 16 -> OSR_EMPTY must NOT be taken until all 16 bits shifted
        PULL
        JMP OSR_EMPTY, bad
        OUT NULL, 8       ; osr_cnt = 8
        JMP OSR_EMPTY, bad
        OUT NULL, 4       ; osr_cnt = 4
        JMP OSR_EMPTY, bad
        OUT NULL, 2       ; osr_cnt = 2
        JMP OSR_EMPTY, bad
        OUT NULL, 1       ; osr_cnt = 1
        JMP OSR_EMPTY, bad
        JMP cont_after_bad

    bad:
        CAP 0xEE
        JMP 0

    cont_after_bad:
        CAP 0x02          ; reached with osr_cnt == 1
        OUT NULL, 1       ; osr_cnt = 0 -> now empty!
        JMP OSR_EMPTY, drained_ok
        JMP bad

    drained_ok:
        CAP 0x03
        ; 3. Saturating decrement at 0: MOV OSR sets osr_cnt=16, shift 14b (rem=2),
        ;    then OUT NULL, 8 -> must saturate osr_cnt at 0 (not wrap to 26!)
        SET X, 0x15
        MOV OSR, X
        OUT NULL, 8
        OUT NULL, 4
        OUT NULL, 2
        JMP OSR_EMPTY, bad
        OUT NULL, 8       ; max(0, 2 - 8) = 0
        JMP OSR_EMPTY, sat_ok
        JMP bad

    sat_ok:
        CAP 0x04
    halt:
        JMP halt
        """
    )

    await drv.wr_prog(0, prog)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_CAP_CTRL, 0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.push_tx(0, 0xA55A)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)

    await drv.wait_cycles(100)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
    assert tags == [0x01, 0x02, 0x03, 0x04], (
        f"JMP OSR_EMPTY trace mismatch: expected [0x01, 0x02, 0x03, 0x04], got {[hex(t) for t in tags]}"
    )


@cocotb.test()
async def test_jmp_timeout_and_flag_clearing_rules(dut):
    """Verify `JMP TIMEOUT` (`110`) taken/not-taken and `timeout_flag` persistence & clearing rules."""
    drv = await init_dut(dut)

    # Per `docs/architecture.md` v1.2.2:
    # - Section 4: `IDLE` clears `timeout_flag <= 1'b0`; `sw_rst_cores` resets `timeout_flag`.
    # - Section 5 (`JMP`): `110 TIMEOUT (timeout_flag==1)` (no clear side-effect listed on JMP).
    # - Section 5 (`WAIT_TO`): `WAIT_TO` timeout sets `timeout_flag <= 1`;
    #   "On normal match, clears `timeout_flag <= 0`."
    # - Section 7: `GLOBAL_STATUS[7:6]` exposes live `timeout[1:0]`.
    dut.uio_in.value = 0x02  # uio_in[0]=0 (times out on POL=1), uio_in[1]=1 (matches POL=1), uio_in[2]=0 (spin gate)
    await drv.wait_cycles(5)

    prog = assemble(
        """
        ; 1. Startup: timeout_flag == 0 -> JMP TIMEOUT not taken
        JMP TIMEOUT, bad_mid
        CAP 0x01

        ; 2. Trigger WAIT_TO timeout on PIN 0 (uio_in[0] == 0 != 1)
        WAIT_TO 1, PIN, 0, 1
        JMP TIMEOUT, to_first
        JMP bad_mid

    to_first:
        CAP 0x02
        ; 3. Second consecutive JMP TIMEOUT without intervening WAIT_TO match
        JMP TIMEOUT, to_second
        CAP 0xE2
        JMP spin_check

    bad_mid:
        CAP 0xEE
        JMP 0

    to_second:
        CAP 0x03

    spin_check:
        ; Hold in RUN without executing WAIT_TO so Host can inspect GLOBAL_STATUS[6]
        JMP PIN==0, spin_check

        ; 4. Normal matching WAIT_TO on PIN 1 (uio_in[1] == 1) -> clears timeout_flag <= 0!
        WAIT_TO 1, PIN, 1, 1
        JMP TIMEOUT, bad_mid
        CAP 0x04

        ; 5. Timeout once more so Host can verify GLOBAL_STATUS[6]==1 at halt and IDLE clears it
        WAIT_TO 1, PIN, 0, 1
        CAP 0x05
    halt:
        JMP halt
        """
    )

    await drv.wr_prog(0, prog)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_TIMEOUT, 4)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(jmp_pin=2))
    await drv.wr_csr(CSR_CAP_CTRL, 0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)

    await drv.wait_cycles(50)
    status_mid = await drv.rd_csr(CSR_GLOBAL_STATUS)

    # Release spin_check by setting uio_in[2] = 1 (keeping uio_in[1] = 1, uio_in[0] = 0)
    dut.uio_in.value = 0x06
    await drv.wait_cycles(50)
    status_at_halt = await drv.rd_csr(CSR_GLOBAL_STATUS)

    # Also test sw_rst_cores clearing timeout_flag while core0_en remains 0/idle
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    status_idle = await drv.rd_csr(CSR_GLOBAL_STATUS)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]

    assert (status_at_halt & STAT_C0_TIMEOUT) != 0, (
        f"Expected GLOBAL_STATUS[6] (c0 timeout_flag) == 1 after WAIT_TO timeout at halt, "
        f"got GLOBAL_STATUS=0x{status_at_halt:04X}"
    )
    assert (status_idle & STAT_C0_TIMEOUT) == 0, (
        f"Expected IDLE (core0_en=0) to clear timeout_flag <= 0 per Section 4, "
        f"got GLOBAL_STATUS=0x{status_idle:04X}"
    )
    assert (status_mid & STAT_C0_TIMEOUT) != 0, (
        f"Expected timeout_flag to remain 1 across JMP TIMEOUT (cleared only by WAIT_TO normal match / IDLE / sw_rst_cores "
        f"per Section 4 & 5), got GLOBAL_STATUS=0x{status_mid:04X}, tags={[hex(t) for t in tags]}"
    )
    assert tags == [0x01, 0x02, 0x03, 0x04, 0x05], (
        f"JMP TIMEOUT sequence mismatch: expected [0x01, 0x02, 0x03, 0x04, 0x05], got {[hex(t) for t in tags]}"
    )


# ==============================================================================
# 2. OUT / IN 1/2/4/8-bit MSB & LSB shifts + X/Y zero-extension
# ==============================================================================


@cocotb.test()
async def test_out_msb_lsb_widths_and_destinations(dut):
    """Verify `OUT` 1/2/4/8-bit shifts (`shift_dir` 0 & 1) across `PINS` (`out_od`), `PINDIRS`, `X`, `Y`, `NULL`."""
    drv = await init_dut(dut)

    # Part A: shift_dir = 0 (MSB-first: val = OSR[15:16-N], OSR <= OSR << N)
    prog_msb = assemble(
        """
        PULL
        MOV X, ~NULL
        OUT X, 1
        MOV ISR, X
        PUSH              ; rx[0] = 0x0001

        MOV Y, ~NULL
        OUT Y, 2
        MOV ISR, Y
        PUSH              ; rx[1] = 0x0002

        MOV X, ~NULL
        OUT X, 4
        MOV ISR, X
        PUSH              ; rx[2] = 0x000C

        MOV ISR, OSR
        PUSH              ; rx[3] = 0xD200
    halt:
        JMP halt
        """
    )

    await drv.wr_prog(0, prog_msb)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, 0xD9A4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(40)
    rx_msb1 = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    assert rx_msb1 == [0x0001, 0x0002, 0x000C, 0xD200], (
        f"OUT MSB-first X/Y 1/2/4-bit zero-ext mismatch: {[hex(w) for w in rx_msb1]}"
    )

    # Part A2: MSB-first 8-bit X/Y zero-extension + OUT NULL
    prog_msb8 = assemble(
        """
        PULL
        MOV X, ~NULL
        OUT X, 8
        MOV ISR, X
        PUSH              ; rx[0] = 0x00A5

        OUT NULL, 4
        MOV Y, ~NULL
        OUT Y, 4
        MOV ISR, Y
        PUSH              ; rx[1] = 0x000A
        MOV ISR, OSR
        PUSH              ; rx[2] = 0x0000
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_msb8)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, 0xA55A)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(40)
    rx_msb2 = await drv.pop_rx(0, 3)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    assert rx_msb2 == [0x00A5, 0x000A, 0x0000], (
        f"OUT MSB-first 8b/NULL mismatch: {[hex(w) for w in rx_msb2]}"
    )

    # Part B: shift_dir = 1 (LSB-first: val = OSR[N-1:0], OSR <= OSR >> N)
    prog_lsb = assemble(
        """
        PULL
        MOV X, ~NULL
        OUT X, 1
        MOV ISR, X
        PUSH              ; rx[0] = 0x0001

        MOV Y, ~NULL
        OUT Y, 2
        MOV ISR, Y
        PUSH              ; rx[1] = 0x0002

        MOV X, ~NULL
        OUT X, 4
        MOV ISR, X
        PUSH              ; rx[2] = 0x0004

        MOV Y, ~NULL
        OUT Y, 8
        MOV ISR, Y
        PUSH              ; rx[3] = 0x00B3
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_lsb)
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, 0xD9A5)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(45)
    rx_lsb = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    assert rx_lsb == [0x0001, 0x0002, 0x0004, 0x00B3], (
        f"OUT LSB-first X/Y 1/2/4/8-bit zero-ext mismatch: {[hex(w) for w in rx_lsb]}"
    )

    # Part C: OUT PINDIRS, OUT PINS (push-pull & open-drain out_od=1), and N > out_w masking
    await drv.wr_csr(CSR_PIN_OWNER, 0x5555)

    prog_pins8 = assemble(
        """
        PULL
        OUT PINDIRS, 8
        OUT PINS, 8
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_pins8)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=0))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=1, out_w=8, out_od=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, 0x84A5)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(25)
    assert int(dut.uio_oe.value) == 0xA5
    assert int(dut.uio_out.value) == 0x84
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    # Open-drain OUT PINS (`out_od = 1`): forces uio_out=0, uio_oe = ~d (for 0xA5 -> uio_oe = 0x5A)
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=1, out_w=8, out_od=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, 0xA5FF)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(25)
    assert int(dut.uio_out.value) == 0x00, f"OUT PINS out_od=1 must force uio_out=0, got 0x{int(dut.uio_out.value):02X}"
    assert int(dut.uio_oe.value) == 0x5A, f"OUT PINS out_od=1 expected uio_oe=0x5A, got 0x{int(dut.uio_oe.value):02X}"
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    # N > out_w masking: out_base=2, out_w=2, OUT PINS, 8 shifts 8b from OSR while writing val[1:0] to uio[3:2]
    prog_mask = assemble(
        """
        SET PINDIRS, 0x1F
        SET PINS, 0x1F
        PULL
        OUT PINS, 8
        JMP OSR_EMPTY, bad
        OUT NULL, 8
        JMP OSR_EMPTY, ok
    bad:
        SET PINS, 0
    ok:
        JMP ok
        """
    )
    await drv.wr_prog(0, prog_mask)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=2, set_base=0))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=1, set_w=5, out_w=2, out_od=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, 0x12FA)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(30)
    assert int(dut.uio_oe.value) == 0x1F
    assert int(dut.uio_out.value) == 0x1B
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)


@cocotb.test()
async def test_in_msb_lsb_widths_and_sources(dut):
    """Verify `IN` 1/2/4/8-bit shifts (`shift_dir` 0 & 1) across `PINS` (`in_base` wrap), `X`, `Y`, `ZERO`."""
    drv = await init_dut(dut)

    dut.uio_in.value = 0xB5
    await drv.wait_cycles(5)

    prog_msb = assemble(
        """
        IN PINS, 8
        PUSH              ; rx[0] = 0x00D6

        PULL              ; 0xFFFA
        MOV X, OSR
        IN X, 4
        PUSH              ; rx[1] = 0x000A

        PULL              ; 0xFF3C
        MOV Y, OSR
        SET X, 1
        IN X, 1
        MOV X, ~NULL
        IN X, 2
        IN ZERO, 1
        IN Y, 4
        IN Y, 8
        PUSH              ; rx[2] = 0xEC3C

        MOV ISR, ~NULL
        IN ZERO, 4
        IN PINS, 4
        IN ZERO, 8
        IN PINS, 2
        PUSH              ; rx[3] = 0x1802
    halt:
        JMP halt
        """
    )

    await drv.wr_prog(0, prog_msb)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(in_base=6))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, [0xFFFA, 0xFF3C])
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(60)
    rx_msb = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    assert rx_msb == [0x00D6, 0x000A, 0xEC3C, 0x1802]

    dut.uio_in.value = 0x93
    await drv.wait_cycles(5)

    prog_lsb = assemble(
        """
        IN PINS, 8
        PUSH              ; rx[0] = 0x7200

        IN PINS, 8
        IN ZERO, 8
        PUSH              ; rx[1] = 0x0072

        PULL              ; 0xFFA5 -> X
        MOV X, OSR
        PULL              ; 0xFF3C -> Y
        MOV Y, OSR
        IN X, 1
        IN ZERO, 1
        IN X, 2
        IN Y, 4
        IN X, 8
        PUSH              ; rx[2] = 0xA5C5

        MOV ISR, ~NULL
        IN ZERO, 4
        PUSH              ; rx[3] = 0x0FFF
    halt:
        JMP halt
        """
    )

    await drv.wr_prog(0, prog_lsb)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(in_base=3))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, [0xFFA5, 0xFF3C])
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(60)
    rx_lsb = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    assert rx_lsb == [0x7200, 0x0072, 0xA5C5, 0x0FFF]


# ==============================================================================
# 3. SET (set_w 1/2/4/5 for PINS/PINDIRS, X/Y zero-ext, IRQ_SET/IRQ_CLR 0..3)
# ==============================================================================


@cocotb.test()
async def test_set_pins_pindirs_widths_and_xy_zero_ext(dut):
    """Verify `SET` (`set_w` 1/2/4/5 for `PINS`/`PINDIRS`, `out_od=1`, and `SET X`/`Y` zero-extension)."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_PIN_OWNER, 0x5555)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)

    cases = [
        (0, 1, 0x1F, 0x1F, 0x01),
        (5, 2, 0x1F, 0x1E, 0x60),
        (3, 4, 0x1F, 0x1A, 0x78),
        (2, 5, 0x1F, 0x15, 0x7C),
    ]
    for set_base, set_w, imm_dir, imm_pin, width_mask in cases:
        prog = assemble(
            """
            MOV X, ~NULL
            PULL
            OUT PINDIRS, 8
            MOV PINS, X
            SET PINDIRS, 0
            SET PINS, 0
        halt:
            JMP halt
            """
        )
        await drv.wr_prog(0, prog)
        await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=0, set_base=set_base))
        await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(set_w=set_w, out_w=8))
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
        await drv.push_tx(0, 0xFFFF)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
        await drv.wait_cycles(30)

        exp_cleared = (~width_mask) & 0xFF
        assert int(dut.uio_oe.value) == exp_cleared
        assert int(dut.uio_out.value) == exp_cleared
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

        prog2 = assemble(f"SET PINDIRS, {imm_dir}\nSET PINS, {imm_pin}\nhalt: JMP halt\n")
        await drv.wr_prog(0, prog2)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
        await drv.wait_cycles(25)

        w_mask_local = (1 << set_w) - 1
        exp_oe = ((imm_dir & w_mask_local) << set_base) & 0xFF
        exp_out = ((imm_pin & w_mask_local) << set_base) & 0xFF
        assert int(dut.uio_oe.value) == exp_oe
        assert int(dut.uio_out.value) == exp_out
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    # Open-drain SET PINS (`out_od = 1`)
    prog_od = assemble("SET PINDIRS, 0x1F\nSET PINS, 0x15\nhalt: JMP halt\n")
    await drv.wr_prog(0, prog_od)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(set_base=0))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(set_w=5, out_od=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(25)
    assert int(dut.uio_out.value) == 0x00
    assert int(dut.uio_oe.value) == 0x0A
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    # SET X / SET Y zero-extension
    prog_xy = assemble(
        """
        MOV X, ~NULL
        SET X, 0
        MOV ISR, X
        PUSH

        MOV X, ~NULL
        SET X, 31
        MOV ISR, X
        PUSH

        MOV Y, ~NULL
        SET Y, 0x15
        MOV ISR, Y
        PUSH

        MOV Y, ~NULL
        SET Y, 0
        MOV ISR, Y
        PUSH
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_xy)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(45)
    rx = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    assert rx == [0x0000, 0x001F, 0x0015, 0x0000]


@cocotb.test()
async def test_set_irq_all_flags_and_cross_core(dut):
    """Verify `SET IRQ_SET` / `SET IRQ_CLR` across all 4 shared IRQs (`0..3`) and cross-core handshakes."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C1_CLKDIV, 2)
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    for irq_idx, imm_val in ((0, 0), (1, 1), (2, 6), (3, 3)):
        prog_set = assemble(f"SET IRQ_SET, {imm_val}\nhalt: JMP halt\n")
        await drv.wr_prog(0, prog_set)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
        await drv.wait_cycles(20)

        exp_mask = 1 << irq_idx
        stat = await drv.rd_csr(CSR_GLOBAL_STATUS)
        irq_csr = await drv.rd_csr(CSR_IRQ_CTRL)
        uo_dbg = (int(dut.uo_out.value) >> 6) & 0x3

        assert ((stat >> 8) & 0xF) == exp_mask
        assert (irq_csr & 0xF) == exp_mask
        assert uo_dbg == (exp_mask & 0x3)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

        prog_clr = assemble(f"SET IRQ_CLR, {imm_val}\nhalt: JMP halt\n")
        await drv.wr_prog(1, prog_clr)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE1_EN)
        await drv.wait_cycles(20)

        assert (((await drv.rd_csr(CSR_GLOBAL_STATUS)) >> 8) & 0xF) == 0
        assert ((await drv.rd_csr(CSR_IRQ_CTRL)) & 0xF) == 0
        assert ((int(dut.uo_out.value) >> 6) & 0x3) == 0
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    prog_c0 = assemble(
        """
        SET IRQ_SET, 0
        WAIT 0, IRQ, 0
        CAP 0x20
        SET IRQ_SET, 1
        WAIT 0, IRQ, 1
        CAP 0x21
        SET IRQ_SET, 2
        WAIT 0, IRQ, 2
        CAP 0x22
        SET IRQ_SET, 3
        WAIT 0, IRQ, 3
        CAP 0x23
    halt:
        JMP halt
        """
    )
    prog_c1 = assemble(
        """
        WAIT 1, IRQ, 0
        CAP 0x10
        SET IRQ_CLR, 0
        WAIT 1, IRQ, 1
        CAP 0x11
        SET IRQ_CLR, 1
        WAIT 1, IRQ, 2
        CAP 0x12
        SET IRQ_CLR, 2
        WAIT 1, IRQ, 3
        CAP 0x13
        SET IRQ_CLR, 3
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_c0)
    await drv.wr_prog(1, prog_c1)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CORE1_EN | CTRL_CAP_EN)
    await drv.wait_cycles(120)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
    assert tags == [0x10, 0x20, 0x11, 0x21, 0x12, 0x22, 0x13, 0x23]


# ==============================================================================
# 4. WAIT_TO (PIN & IRQ polarities 0/1, TO_EN=0 infinite wait, exact CORE_TIMEOUT)
# ==============================================================================


@cocotb.test()
async def test_wait_to_pin_and_irq_polarities_and_infinite_wait(dut):
    """Verify `WAIT_TO` on `PIN` (`0..7`) & `IRQ` (`0..3`) polarities 0/1, and `TO_EN=0` infinite wait."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_TIMEOUT, 3)
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    prog = assemble(
        """
        CAP 0x01
        WAIT 1, PIN, 5
        CAP 0x02
        WAIT 0, PIN, 7
        CAP 0x03
        WAIT 1, IRQ, 2
        CAP 0x04
        WAIT 0, IRQ, 3
        CAP 0x05
        JMP TIMEOUT, bad
        CAP 0x06
    halt:
        JMP halt
    bad:
        CAP 0xEE
        JMP halt
        """
    )

    dut.uio_in.value = 0x80
    await drv.wait_cycles(5)

    await drv.wr_prog(0, prog)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0008)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)

    await drv.wait_cycles(80)
    dbg1 = await drv.rd_csr(CSR_C0_DBG)
    stat1 = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (dbg1 & 0xFF) == 1
    assert (stat1 & STAT_C0_TIMEOUT) == 0

    dut.uio_in.value = 0xA0
    await drv.wait_cycles(40)
    assert ((await drv.rd_csr(CSR_C0_DBG)) & 0xFF) == 3

    dut.uio_in.value = 0x20
    await drv.wait_cycles(40)
    assert ((await drv.rd_csr(CSR_C0_DBG)) & 0xFF) == 5

    await drv.wr_csr(CSR_IRQ_CTRL, 0x0004)
    await drv.wait_cycles(40)
    assert ((await drv.rd_csr(CSR_C0_DBG)) & 0xFF) == 7

    await drv.wr_csr(CSR_IRQ_CTRL, 0x0080)
    await drv.wait_cycles(40)
    assert ((await drv.rd_csr(CSR_C0_DBG)) & 0xFF) == 11

    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
    assert tags == [0x01, 0x02, 0x03, 0x04, 0x05, 0x06]

    # Also verify mid-wait dynamic match under TO_EN=1 (before CORE_TIMEOUT expires) clears prior timeout_flag:
    # 1. WAIT_TO 1, PIN, 0, 1 times out after 4 ticks (sets timeout_flag=1).
    # 2. Switch C0_TIMEOUT while stalled? No, use a large C0_TIMEOUT=500 so first WAIT_TO on PIN 0 times out in 500 ticks,
    #    then second WAIT_TO 1, IRQ, 1, 1 stalls while Host verifies timeout_flag==1 and asserts IRQ 1 mid-wait (< 500 ticks),
    #    verifying immediate unblock AND timeout_flag cleared to 0!
    dut.uio_in.value = 0x00
    await drv.wait_cycles(5)
    prog_dyn = assemble(
        """
        WAIT_TO 1, PIN, 0, 1     ; times out after 500 ticks -> timeout_flag = 1
        CAP 0x10
        WAIT_TO 1, IRQ, 1, 1     ; stalls with TO_EN=1; Host asserts IRQ 1 mid-wait -> clears timeout_flag <= 0!
        JMP TIMEOUT, bad_dyn
        CAP 0x20
    halt_dyn:
        JMP halt_dyn
    bad_dyn:
        CAP 0xEE
        JMP halt_dyn
        """
    )
    await drv.wr_prog(0, prog_dyn)
    await drv.wr_csr(CSR_C0_TIMEOUT, 1000)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)

    # First WAIT_TO times out after 1000 ticks (2000 sys-clks at CLKDIV=2).
    # At 2040 sys-clks, 2nd WAIT_TO is ~20 ticks into its 1000-tick (2000 sys-clk) budget;
    # rd_csr (~492 sys-clks) + wr_csr (~396 sys-clks) completes around ~460/1000 ticks (well mid-wait!).
    await drv.wait_cycles(2040)
    stat_mid_wait = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (stat_mid_wait & STAT_C0_TIMEOUT) != 0, f"Expected timeout_flag=1 entering 2nd WAIT_TO, got 0x{stat_mid_wait:04X}"

    # Assert IRQ 1 well before the 2nd 1000-tick timeout expires -> normal match clears timeout_flag <= 0!
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0002)
    await drv.wait_cycles(25)
    stat_cleared = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (stat_cleared & STAT_C0_TIMEOUT) == 0, f"Mid-wait match must clear timeout_flag<=0, got 0x{stat_cleared:04X}"
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    wptr_dyn = await drv.rd_csr(CSR_CAP_WPTR)
    tags_dyn = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr_dyn))]
    assert tags_dyn == [0x10, 0x20], f"Mid-wait match trace mismatch: {[hex(t) for t in tags_dyn]}"


@cocotb.test()
async def test_wait_to_exact_core_timeout_ticks(dut):
    """Verify `WAIT_TO` (`TO_EN=1`) stalls exact `CORE_TIMEOUT` `CLKDIV` ticks directly on `uio_out` pins."""
    drv = await init_dut(dut)
    #Core 0 drives uio[0] via SIDE (`side_base=0, side_en=1`) while monitoring external uio_in[1] and uio_in[2], and IRQ 0!
    await drv.wr_csr(CSR_PIN_OWNER, 0x0001)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(set_base=0, side_base=0))
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    dut.uio_in.value = 0x02  # uio_in[1]=1 (immediate match), uio_in[2]=0 (timeout on POL=1)
    await drv.wait_cycles(5)

    # Measure exact 60 MHz clock cycles spent in each WAIT_TO instruction directly via `SIDE 1` high pulse on uio_out[0]:
    # Pulse 0: WAIT_TO 1, PIN, 1, 1 SIDE 1 [D] (immediate match -> 0 stall ticks -> high for (1 + D) * CLKDIV sys-clks!)
    # Pulse 1: WAIT_TO 1, PIN, 2, 1 SIDE 1 [D] (PIN timeout -> K stall ticks -> high for (1 + K + D) * CLKDIV sys-clks!)
    # Pulse 2: WAIT_TO 1, IRQ, 0, 1 SIDE 1     (IRQ timeout -> K stall ticks -> high for (1 + K) * CLKDIV sys-clks!)
    for clkdiv, k_timeout, delay_val in ((2, 0, 0), (2, 1, 0), (2, 5, 0), (2, 9, 2), (4, 6, 1)):
        prog = assemble(
            f"""
            SET PINDIRS, 1 SIDE 0
            NOP SIDE 0
            WAIT_TO 1, PIN, 1, 1 SIDE 1 [{delay_val}]
            JMP TIMEOUT, bad SIDE 0
            WAIT_TO 1, PIN, 2, 1 SIDE 1 [{delay_val}]
            JMP TIMEOUT, ok1 SIDE 0
            JMP bad SIDE 0
        ok1:
            NOP SIDE 0
            WAIT_TO 1, IRQ, 0, 1 SIDE 1
            JMP TIMEOUT, ok2 SIDE 0
            JMP bad SIDE 0
        ok2:
            CAP 0xA0 SIDE 0
        halt:
            JMP halt SIDE 0
        bad:
            CAP 0xEE SIDE 0
            JMP halt SIDE 0
            """
        )

        await drv.wr_prog(0, prog)
        await drv.wr_csr(CSR_C0_CLKDIV, clkdiv)
        await drv.wr_csr(CSR_C0_TIMEOUT, k_timeout)
        await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(set_w=1, side_en=1, side_pindir=0))
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)

        pin_trace: list[int] = []
        capturing = True

        async def _mon():
            while capturing:
                await RisingEdge(dut.clk)
                pin_trace.append(int(dut.uio_out.value) & 1)

        mon_task = cocotb.start_soon(_mon())
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
        await drv.wait_cycles((25 + 3 * k_timeout + 3 * delay_val) * clkdiv + 20)
        capturing = False
        await RisingEdge(dut.clk)
        mon_task.cancel()

        stat = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (stat & STAT_C0_TIMEOUT) != 0, (
            f"(CLKDIV={clkdiv}, TIMEOUT={k_timeout}) expected timeout_flag=1 at halt, status=0x{stat:04X}"
        )
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
        assert tags == [0xA0], f"(CLKDIV={clkdiv}, TIMEOUT={k_timeout}) unexpected CAP tags: {[hex(t) for t in tags]}"

        pulses: list[int] = []
        cur = 0
        for b in pin_trace:
            if b == 1:
                cur += 1
            elif cur > 0:
                pulses.append(cur)
                cur = 0
        if cur > 0:
            pulses.append(cur)

        exp_pulses = [
            (1 + delay_val) * clkdiv,
            (1 + k_timeout + delay_val) * clkdiv,
            (1 + k_timeout) * clkdiv,
        ]
        assert pulses == exp_pulses, (
            f"WAIT_TO exact CORE_TIMEOUT mismatch (CLKDIV={clkdiv}, TIMEOUT={k_timeout}, DELAY={delay_val}): "
            f"expected 60 MHz pin pulse widths {exp_pulses}, got {pulses}"
        )


# ==============================================================================
# 5. FIFO Block / Non-Block (PULL BLOCK/NOBLOCK, PUSH BLOCK/NOBLOCK, counters)
# ==============================================================================


@cocotb.test()
async def test_fifo_pull_block_and_noblock(dut):
    """Verify `PULL BLOCK` stall/unblock vs `PULL NOBLOCK` `X -> OSR` fallback and `osr_cnt <= 16` reset."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    # Preload [0x1234, 0xBEEF] before enabling Core 0 so both words are already in TX FIFO:
    # 1. PULL BLOCK pops 0x1234 (rx[0] = 0x1234).
    # 2. SET X, 0x1B; PULL NOBLOCK with non-empty TX FIFO pops 0xBEEF (NOT X!) -> rx[1] = 0xBEEF.
    # 3. Drain OSR (16 bits -> osr_cnt == 0), then PULL NOBLOCK on empty TX FIFO loads X (0x001B) -> OSR
    #    and resets osr_cnt <= 16 (rx[2] = 0x001B, verified by 15+1 shifts + JMP OSR_EMPTY).
    # 4. PULL BLOCK on empty TX FIFO stalls at `stall_pull` until Host pushes 0xCAFE (rx[3] = 0xCAFE).
    src = """
        PULL BLOCK
        MOV ISR, OSR
        PUSH              ; rx[0] = 0x1234
        SET X, 0x1B
        PULL NOBLOCK      ; TX has 0xBEEF -> must pop 0xBEEF (NOT X)!
        MOV ISR, OSR
        PUSH              ; rx[1] = 0xBEEF

        OUT NULL, 8
        OUT NULL, 8
        JMP OSR_EMPTY, drained1
        JMP bad_mid
    drained1:
        PULL NOBLOCK      ; TX empty -> loads X (0x001B) -> OSR, resets osr_cnt <= 16!
        JMP OSR_EMPTY, bad_mid
        MOV ISR, OSR
        PUSH              ; rx[2] = 0x001B
        JMP check_cnt

    bad_mid:
        CAP 0xEE
        JMP 0

    check_cnt:
        OUT NULL, 8
        OUT NULL, 4
        OUT NULL, 2
        OUT NULL, 1       ; 15 bits shifted -> osr_cnt == 1 (not empty!)
        JMP OSR_EMPTY, bad_mid
        OUT NULL, 1       ; 16th bit shifted -> osr_cnt == 0 (empty!)
        JMP OSR_EMPTY, nb_cnt_ok
        JMP bad_mid

    nb_cnt_ok:
        CAP 0x01
    stall_pull:
        PULL BLOCK        ; TX empty -> stalls until Host pushes 0xCAFE
        MOV ISR, OSR
        PUSH              ; rx[3] = 0xCAFE
        CAP 0x02
    halt:
        JMP halt
    """
    prog, labels = assemble_with_labels(src)

    await drv.wr_prog(0, prog)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.push_tx(0, [0x1234, 0xBEEF])
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)

    await drv.wait_cycles(75)
    dbg_stalled = await drv.rd_csr(CSR_C0_DBG)
    assert (dbg_stalled & 0xFF) == labels["stall_pull"], (
        f"Expected Core 0 stalled on PULL BLOCK at PC={labels['stall_pull']}, got PC={dbg_stalled & 0xFF}"
    )

    await drv.push_tx(0, 0xCAFE)
    await drv.wait_cycles(40)

    rx = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
    assert tags == [0x01, 0x02], f"PULL BLOCK/NOBLOCK unexpected CAP tags: {[hex(t) for t in tags]}"
    assert rx == [0x1234, 0xBEEF, 0x001B, 0xCAFE], (
        f"PULL BLOCK/NOBLOCK RX mismatch: expected [0x1234, 0xBEEF, 0x001B, 0xCAFE], got {[hex(w) for w in rx]}"
    )


@cocotb.test()
async def test_fifo_push_block_and_noblock(dut):
    """Verify `PUSH BLOCK` stall on 4-deep full RX FIFO vs `PUSH NOBLOCK` drop + `ISR <= 0` clear."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    src_block = """
        SET X, 11
        MOV ISR, X
        PUSH BLOCK
        PUSH BLOCK
        SET X, 22
        MOV ISR, X
        PUSH BLOCK
        SET X, 31
        MOV ISR, X
        PUSH BLOCK
        MOV ISR, ~NULL
    fifth_push:
        PUSH BLOCK
        CAP 0xA5
    halt:
        JMP halt
    """
    prog_block, labels_blk = assemble_with_labels(src_block)

    await drv.wr_prog(0, prog_block)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    assert (int(dut.uo_out.value) & UO_C0_RX_VALID) == 0

    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
    await drv.wait_cycles(50)

    assert (int(dut.uo_out.value) & UO_C0_RX_VALID) != 0
    dbg_full = await drv.rd_csr(CSR_C0_DBG)
    assert (dbg_full & 0xFF) == labels_blk["fifth_push"]

    first_pop = await drv.pop_rx(0, 1)
    assert first_pop == [11]
    await drv.wait_cycles(30)

    dbg_done = await drv.rd_csr(CSR_C0_DBG)
    assert (dbg_done & 0xFF) == labels_blk["halt"]
    rem_pop = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    assert rem_pop == [0x0000, 22, 31, 0xFFFF]
    assert (int(dut.uo_out.value) & UO_C0_RX_VALID) == 0

    prog_nb = assemble(
        """
        SET X, 1
        MOV ISR, X
        PUSH NOBLOCK
        SET X, 2
        MOV ISR, X
        PUSH NOBLOCK
        SET X, 3
        MOV ISR, X
        PUSH NOBLOCK
        SET X, 4
        MOV ISR, X
        PUSH NOBLOCK

        MOV ISR, ~NULL
        PUSH NOBLOCK
        MOV Y, ISR
        CAP 0xB5

        WAIT 1, IRQ, 0
        MOV ISR, Y
        PUSH BLOCK
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_nb)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
    await drv.wait_cycles(50)

    rx4 = await drv.pop_rx(0, 4)
    assert rx4 == [1, 2, 3, 4]

    await drv.wr_csr(CSR_IRQ_CTRL, 0x0001)
    await drv.wait_cycles(25)
    rx_isr_after_drop = await drv.pop_rx(0, 1)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
    assert tags == [0xB5]
    assert rx_isr_after_drop == [0x0000]


# ==============================================================================
# 6. MOV (copy, ~, :: across PINS, X, Y, OSR, ISR, NULL + pins + counter resets)
# ==============================================================================


@cocotb.test()
async def test_mov_modes_sources_destinations_and_counters(dut):
    """Verify `MOV` copy/`~`/`::` across `PINS`,`X`,`Y`,`OSR`,`ISR`,`NULL`, pin mapping, and counter resets."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_PIN_OWNER, 0x5555)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)

    # Part A: Register-to-register MOV across X, Y, OSR, ISR, NULL with copy, ~, and ::
    prog_regs = assemble(
        """
        PULL
        MOV X, OSR
        MOV Y, ~X
        MOV ISR, Y
        PUSH

        MOV ISR, ::X
        PUSH

        MOV OSR, ::Y
        MOV X, ~ISR
        MOV NULL, ~X
        MOV ISR, OSR
        PUSH

        MOV Y, ~NULL
        MOV X, ::NULL
        MOV ISR, Y
        PUSH
    halt:
        JMP halt
        """
    )

    await drv.wr_prog(0, prog_regs)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, 0x1234)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(55)
    rx_a = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    assert rx_a == [0xEDCB, bitrev16(0x1234), bitrev16(0xEDCB), 0xFFFF]

    # Part B: MOV DST, [MOD]PINS and MOV PINS, [MOD]SRC
    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)
    dut.uio_in.value = 0xB5
    await drv.wait_cycles(5)

    prog_in_pins = assemble(
        """
        MOV ISR, PINS
        PUSH
        MOV ISR, ~PINS
        PUSH
        MOV ISR, ::PINS
        PUSH
        MOV ISR, NULL
        PUSH
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_in_pins)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(in_base=6))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(45)
    rx_b = await drv.pop_rx(0, 4)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)
    assert rx_b == [0x00D6, 0xFF29, bitrev16(0x00D6), 0x0000]

    await drv.wr_csr(CSR_PIN_OWNER, 0x5555)
    prog_out_pins = assemble(
        """
        SET PINDIRS, 0x1F
        SET PINS, 0x1F
        SET X, 0x09
        MOV PINS, ~X
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_out_pins)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=2, set_base=1))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(set_w=5, out_w=4, out_od=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(30)
    assert int(dut.uio_oe.value) == 0x3E
    assert int(dut.uio_out.value) == 0x1A
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    prog_mov_od = assemble("PULL\nMOV PINS, OSR\nhalt: JMP halt\n")
    await drv.wr_prog(0, prog_mov_od)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=0))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(out_w=8, out_od=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.push_tx(0, 0x00A5)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(25)
    assert int(dut.uio_out.value) == 0x00
    assert int(dut.uio_oe.value) == 0x5A
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    # Part C: Verify MOV OSR resets osr_cnt <= 16 and MOV ISR overwrites ISR & resets isr_cnt <= 0
    # Place `bad_mid` within REL5 (-16..+15) of all checks!
    prog_cnt = assemble(
        """
        JMP OSR_EMPTY, start_ok
        JMP bad_mid
    start_ok:
        SET X, 0x13
        MOV OSR, X        ; resets osr_cnt <= 16
        JMP OSR_EMPTY, bad_mid
        OUT NULL, 8
        OUT NULL, 4
        OUT NULL, 2
        OUT NULL, 1
        JMP OSR_EMPTY, bad_mid
        OUT NULL, 1
        JMP OSR_EMPTY, osr_ok

    bad_mid:
        CAP 0xEE
        JMP 0

    osr_ok:
        MOV X, ~NULL
        IN X, 8
        IN X, 8
        SET Y, 0x1A
        MOV ISR, Y        ; ISR = 0x001A, resets isr_cnt <= 0
        IN ZERO, 4        ; shift_dir=0 -> ISR = 0x01A0
        PUSH
        CAP 0x07
    halt:
        JMP halt
        """
    )
    await drv.wr_prog(0, prog_cnt)
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=0))
    await drv.wr_csr(CSR_CAP_CTRL, 0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
    await drv.wait_cycles(60)
    rx_c = await drv.pop_rx(0, 1)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
    assert tags == [0x07], f"MOV OSR/ISR counter reset test failed: tags={[hex(t) for t in tags]}"
    assert rx_c == [0x01A0], f"MOV ISR + IN ZERO mismatch: got {[hex(w) for w in rx_c]}"


# ==============================================================================
# 7. SIDE & [DELAY] Modifiers + CAP Opcode
# ==============================================================================


@cocotb.test()
async def test_side_and_delay_modifiers_on_pins(dut):
    """Verify `SIDE` (`side_en=0/1`, overlap precedence, stall vs `[DELAY]` hold, `side_pindir=1`) & `[DELAY]` `0..15`."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_PIN_OWNER, 0x5555)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)

    # 1. side_en = 0 must ignore SIDE 1
    prog_side_off = assemble("SET PINDIRS, 0x7\nSET PINS, 0x0 SIDE 1\nhalt: JMP halt SIDE 1\n")
    await drv.wr_prog(0, prog_side_off)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(set_base=0, side_base=1))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(set_w=4, side_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(25)
    assert int(dut.uio_out.value) == 0x00, f"side_en=0 must ignore SIDE 1, got 0x{int(dut.uio_out.value):02X}"
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    # 2. side_en = 1 precedence over SET / MOV / OUT on overlapping pin (`side_base=2`),
    #    immediate application on WAIT_TO & FIFO stall ticks, and exact `[DELAY]` `0, 1, 3, 15` durations!
    prog_side_prec = assemble(
        """
        SET PINDIRS, 0xF SIDE 0
        SET PINS, 0xF SIDE 0          ; overlap precedence: 0xF with bit 2 forced 0 -> 0xB
        WAIT 1, IRQ, 0 SIDE 0         ; holds 0xB while stalled
        WAIT 1, IRQ, 1 SIDE 1         ; SIDE=1 applies immediately on WAIT stall tick -> 0xF while stalled!
        PULL BLOCK SIDE 0             ; TX FIFO empty -> stalls on PULL BLOCK, SIDE=0 immediately sets 0xB while stalled!
        MOV PINS, OSR SIDE 0 [3]      ; OSR=0x000F -> overlap gives 0xB held for (1+3)*2 = 8 sys-clks!
        OUT PINS, 4 SIDE 1 [15]       ; OSR=0x0000 (shift_dir=0 top 4b=0) -> SIDE=1 gives 0x4 held for (1+15)*2 = 32 sys-clks!
    halt:
        JMP halt SIDE 0
        """
    )
    await drv.wr_prog(0, prog_side_prec)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=0, set_base=0, side_base=2))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=0, set_w=4, out_w=4, side_en=1, side_pindir=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)

    await drv.wait_cycles(25)
    assert int(dut.uio_out.value) == 0x0B, (
        f"Expected SIDE 0 precedence over SET PINS,0xF -> 0x0B, got 0x{int(dut.uio_out.value):02X}"
    )

    # Release IRQ 0 -> stalls on `WAIT 1, IRQ, 1 SIDE 1` -> uio_out must immediately become 0x0F!
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0001)
    await drv.wait_cycles(25)
    assert int(dut.uio_out.value) == 0x0F, (
        f"Expected SIDE 1 on WAIT stall tick -> 0x0F, got 0x{int(dut.uio_out.value):02X}"
    )

    # Release IRQ 1 -> stalls on `PULL BLOCK SIDE 0` -> uio_out must immediately become 0x0B!
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0002)
    await drv.wait_cycles(25)
    assert int(dut.uio_out.value) == 0x0B, (
        f"Expected SIDE 0 on PULL BLOCK stall tick -> 0x0B, got 0x{int(dut.uio_out.value):02X}"
    )

    # Record cycle-by-cycle uio_out while pushing 0x000F to unblock PULL BLOCK!
    # Notice while stalled on PULL BLOCK, uio_out is already 0x0B; then MOV PINS drives 0x0B for 8 clks,
    # then OUT PINS,4 SIDE 1 [15] drives 0x04 for (1+15)*2 = 32 sys-clks, then JMP halt SIDE 0 drives 0x00!
    trace_out: list[int] = []
    stop_rec = False

    async def _rec_out():
        while not stop_rec:
            await RisingEdge(dut.clk)
            trace_out.append(int(dut.uio_out.value))

    rec_task = cocotb.start_soon(_rec_out())
    await drv.push_tx(0, 0x000F)
    await drv.wait_cycles(60)
    stop_rec = True
    await RisingEdge(dut.clk)
    rec_task.cancel()
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    runs: list[tuple[int, int]] = []
    for v in trace_out:
        if runs and runs[-1][0] == v:
            runs[-1] = (v, runs[-1][1] + 1)
        else:
            runs.append((v, 1))

    assert (0x04, 32) in runs, (
        f"Expected OUT PINS,4 SIDE 1 [15] to hold 0x04 for (1+15)*2 = 32 sys-clks with zero DELAY glitch, runs={runs}"
    )

    # 3. side_en = 1, side_pindir = 1 (open-drain SIDE on side_base=3):
    #    Continuously verify !(uio_oe[3] & uio_out[3]), SIDE 0 -> oe=1, SIDE 1 -> oe=0
    prog_side_od = assemble(
        """
        NOP SIDE 0 [2]
        WAIT 1, IRQ, 0 SIDE 0
        NOP SIDE 1 [2]
    halt:
        JMP halt SIDE 1
        """
    )
    await drv.wr_prog(0, prog_side_od)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(side_base=3))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(side_en=1, side_pindir=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)
    await drv.wait_cycles(25)

    assert (int(dut.uio_out.value) & 0x08) == 0, "side_pindir=1 must force uio_out[3]=0"
    assert (int(dut.uio_oe.value) & 0x08) == 0x08, "side_pindir=1 + SIDE 0 must drive uio_oe[3]=1"

    await drv.wr_csr(CSR_IRQ_CTRL, 0x0001)
    await drv.wait_cycles(25)
    assert (int(dut.uio_out.value) & 0x08) == 0, "side_pindir=1 must force uio_out[3]=0"
    assert (int(dut.uio_oe.value) & 0x08) == 0x00, "side_pindir=1 + SIDE 1 must release uio_oe[3]=0"
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)


@cocotb.test()
async def test_cap_opcode_nonstalling_and_sniffer_dt(dut):
    """Verify `CAP` (`111`) non-stalling 1-tick core execution, tags `0x00..0xFE`, and Sniffer `dt_cycles`."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_PIN_OWNER, 0x0001)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(set_base=0, side_base=0))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(set_w=1, side_en=1, side_pindir=0))
    await drv.wr_csr(CSR_CAP_CTRL, 0)  # prescaler=/1, cap_mask=0

    # Verify CAP never stalls the core on uio_out[0] AND check Sniffer CAP records & dt_cycles:
    # - CAP 0x00 SIDE 1       (1 tick = 2 clks high)
    # - CAP 0x01 SIDE 0       (1 tick = 2 clks low)   -> elapsed = 2 sys-clks
    # - CAP 0x55 SIDE 1 [1]   (2 ticks = 4 clks high) -> elapsed = 2 sys-clks
    # - CAP 0xAA SIDE 0 [5]   (6 ticks = 12 clks low) -> elapsed = 4 sys-clks
    # - CAP 0xFE SIDE 1 [15]  (16 ticks = 32 clks high)-> elapsed = 12 sys-clks
    # - CAP 0x42 SIDE 0       (1 tick = 2 clks low)   -> elapsed = 32 sys-clks
    prog_cap = assemble(
        """
        SET PINDIRS, 1 SIDE 0
        CAP 0x00 SIDE 1
        CAP 0x01 SIDE 0
        CAP 0x55 SIDE 1 [1]
        CAP 0xAA SIDE 0 [5]
        CAP 0xFE SIDE 1 [15]
        CAP 0x42 SIDE 0
    halt:
        JMP halt SIDE 0
        """
    )
    await drv.wr_prog(0, prog_cap)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)

    pin_trace: list[int] = []
    recording = True

    async def _mon():
        while recording:
            await RisingEdge(dut.clk)
            pin_trace.append(int(dut.uio_out.value) & 1)

    mon_task = cocotb.start_soon(_mon())
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
    await drv.wait_cycles(90)
    recording = False
    await RisingEdge(dut.clk)
    mon_task.cancel()

    stat = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (stat & STAT_CAP_OVF) == 0, f"Back-to-back CAP at CLKDIV=2 must not overflow: status=0x{stat:04X}"
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    # 1. Verify on physical pin uio_out[0] that CAP + [DELAY] took exact [2, 4, 32] high clocks in sister_core!
    high_pulses: list[int] = []
    cur = 0
    for b in pin_trace:
        if b == 1:
            cur += 1
        elif cur > 0:
            high_pulses.append(cur)
            cur = 0
    if cur > 0:
        high_pulses.append(cur)
    assert high_pulses == [2, 4, 32], (
        f"Core pin timing for CAP [0, 1, 15] at CLKDIV=2 expected [2, 4, 32] clks, got {high_pulses}"
    )

    # 2. Verify Capture SRAM records (type=1, tags) and spec-expected dt_cycles ([2, 2, 4, 12, 32])
    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr == 6, f"Expected 6 CAP records, got CAP_WPTR={wptr}"
    events = decode_capture(await drv.rd_cap(wptr), prescaler=1)
    assert all(ev["type"] == 1 and ev["kind"] == "cap" for ev in events)
    assert [ev["payload"] for ev in events] == [0x00, 0x01, 0x55, 0xAA, 0xFE, 0x42]

    dts = [ev["dt_cycles"] for ev in events[1:]]
    assert dts == [2, 2, 4, 12, 32], (
        f"Spec Section 5 & 6 + sw.log_analyzer expect dt_cycles=[2, 2, 4, 12, 32] "
        f"(matching actual core pin intervals), but Sniffer recorded dt_cycles={dts}"
    )


# ==============================================================================
# 8. PREFETCH Dual-Core Phase Lock (Simultaneous CSR, EXT_TRIG, & sw_rst_cores)
# ==============================================================================


@cocotb.test()
async def test_prefetch_dual_core_phase_lock(dut):
    """Verify 1-cycle `PREFETCH` and exact cycle-for-cycle dual-core phase lock on pins & `CAP`."""
    drv = await init_dut(dut)

    prog0 = assemble(
        """
        SET PINDIRS, 0xF
        SET PINS, 0x5
        CAP 0xC0
        SET PINS, 0xA [1]
        SET PINS, 0xF
    halt:
        JMP halt
        """
    )
    prog1 = assemble(
        """
        SET PINDIRS, 0xF
        SET PINS, 0x5
        CAP 0xC1
        SET PINS, 0xA [1]
        SET PINS, 0xF
    halt:
        JMP halt
        """
    )

    await drv.wr_prog(0, prog0, start_addr=0x10)
    await drv.wr_prog(1, prog1, start_addr=0x20)
    await drv.wr_csr(CSR_PIN_OWNER, 0xAA55)
    await drv.wr_csr(CSR_C0_CLKDIV, 3)
    await drv.wr_csr(CSR_C1_CLKDIV, 3)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(set_base=0))
    await drv.wr_csr(CSR_C1_PIN_CFG1, pack_pin_cfg1(set_base=4))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(set_w=4, pc_start=0x10))
    await drv.wr_csr(CSR_C1_PIN_CFG2, pack_pin_cfg2(set_w=4, pc_start=0x20))
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    async def _verify_lockstep_run(mode: str) -> None:
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
        samples: list[tuple[int, int, int]] = []
        recording = True

        async def _sampler():
            while recording:
                await RisingEdge(dut.clk)
                samples.append(
                    (int(dut.uo_out.value), int(dut.uio_oe.value), int(dut.uio_out.value))
                )

        if mode == "csr":
            task = cocotb.start_soon(_sampler())
            await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CORE1_EN | CTRL_CAP_EN)
            await drv.wait_cycles(35)
            recording = False
            await RisingEdge(dut.clk)
            task.cancel()
        elif mode == "ext_trig":
            await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_EXT_TRIG_EN | CTRL_CORE0_EN)
            await drv.wr_csr(
                CSR_GLOBAL_CTRL,
                CTRL_EXT_TRIG_EN | CTRL_CORE0_EN | CTRL_CORE1_EN | CTRL_CAP_EN,
            )
            assert (int(dut.uo_out.value) & (UO_CORE0_ACTIVE | UO_CORE1_ACTIVE)) == 0
            task = cocotb.start_soon(_sampler())
            dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=1)
            await drv.wait_cycles(40)
            dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
            recording = False
            await RisingEdge(dut.clk)
            task.cancel()
        else:  # "sw_rst_while_running": Section 4 PREFETCH re-entry on sw_rst_cores while running
            await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CORE1_EN)
            await drv.wait_cycles(35)
            task = cocotb.start_soon(_sampler())
            await drv.wr_csr(
                CSR_GLOBAL_CTRL,
                CTRL_CORE0_EN | CTRL_CORE1_EN | CTRL_CAP_EN | CTRL_SW_RST_CORES | CTRL_CAP_CLR,
            )
            await drv.wait_cycles(35)
            recording = False
            await RisingEdge(dut.clk)
            task.cancel()

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

        if mode in ("csr", "ext_trig"):
            c0_act_cyc = next((i for i, (uo, _, _) in enumerate(samples) if uo & UO_CORE0_ACTIVE), None)
            c1_act_cyc = next((i for i, (uo, _, _) in enumerate(samples) if uo & UO_CORE1_ACTIVE), None)
            assert c0_act_cyc is not None and c0_act_cyc == c1_act_cyc, (
                f"Dual-core ACTIVE skew (mode={mode}): c0={c0_act_cyc}, c1={c1_act_cyc}"
            )
            oe_rise_cyc = next((i for i, (_, oe, _) in enumerate(samples) if oe != 0), None)
            assert oe_rise_cyc is not None and oe_rise_cyc > c0_act_cyc, (
                f"Expected 1-cycle PREFETCH before Instr 0 drives uio_oe: active@{c0_act_cyc}, oe@{oe_rise_cyc}"
            )

        for cyc, (_, oe, out) in enumerate(samples):
            c0_oe, c1_oe = oe & 0xF, (oe >> 4) & 0xF
            c0_out, c1_out = out & 0xF, (out >> 4) & 0xF
            assert c0_oe == c1_oe, f"Cycle {cyc} (mode={mode}): uio_oe skew c0=0x{c0_oe:X} vs c1=0x{c1_oe:X}"
            assert c0_out == c1_out, f"Cycle {cyc} (mode={mode}): uio_out skew c0=0x{c0_out:X} vs c1=0x{c1_out:X}"

        out_seq: list[tuple[int, int]] = []
        for _, _, out in samples:
            if out_seq and out_seq[-1][0] == out:
                out_seq[-1] = (out, out_seq[-1][1] + 1)
            else:
                out_seq.append((out, 1))
        assert (0x55, 6) in out_seq, f"(mode={mode}) expected 0x55 held for 6 sys-clks, got {out_seq}"
        assert (0xAA, 6) in out_seq, f"(mode={mode}) expected 0xAA held for 6 sys-clks, got {out_seq}"

        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        assert wptr == 2, f"(mode={mode}) expected 2 CAP records, got CAP_WPTR={wptr}"
        raw_words = await drv.rd_cap(2)
        r0, r1 = decode_record(raw_words[0]), decode_record(raw_words[1])
        assert r0["kind"] == "cap" and r0["payload"] == 0xC0
        assert r1["kind"] == "cap" and r1["payload"] == 0xC1
        assert r1["dt_raw"] == 0, f"(mode={mode}) expected dt_raw==0 on Core 1 CAP, got {r1['dt_raw']}"

    await _verify_lockstep_run("csr")
    await _verify_lockstep_run("ext_trig")
    await _verify_lockstep_run("sw_rst_while_running")


# ==============================================================================
# 9. Zero-Jitter Branching at CLKDIV >= 2 (Cycle-Accurate Pins & Sniffer Parity)
# ==============================================================================


@cocotb.test()
async def test_zero_jitter_branching_clkdiv_ge_2(dut):
    """Verify taken (forward & backward) and untaken `JMP` take exact `(1 + DELAY) * CLKDIV` clocks."""
    drv = await init_dut(dut)
    await drv.wr_csr(CSR_PIN_OWNER, 0x0001)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(set_base=0, side_base=0))
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    # Test across CLKDIV = 1 (clamped to 2), 2, 3, 5, 8 and DELAY = 0, 1, 3
    for raw_clkdiv, eff_clkdiv, dly in ((1, 2, 0), (2, 2, 0), (2, 2, 3), (3, 3, 1), (5, 5, 0), (8, 8, 2)):
        prog = assemble(
            f"""
            SET PINDIRS, 1 SIDE 0
            SET X, 1 SIDE 0

            ; --- Forward taken JMP ---
            CAP 0x10 SIDE 0
            JMP X--, fwd_taken SIDE 1 [{dly}]   ; TAKEN -> uio_out[0]=1 for exact (1+dly)*eff_clkdiv clks
            CAP 0xEE SIDE 0
        fwd_taken:
            CAP 0x11 SIDE 0

            ; --- Untaken fall-through JMP ---
            JMP X--, bad SIDE 1 [{dly}]         ; NOT TAKEN -> uio_out[0]=1 for exact (1+dly)*eff_clkdiv clks
            CAP 0x12 SIDE 0

            ; --- Backward taken loop (2 taken back-edges + 1 untaken fall-through) ---
            SET Y, 2 SIDE 0
        bwd_loop:
            CAP 0x20 SIDE 0
            JMP Y--, bwd_loop SIDE 1 [{dly}]
            CAP 0x21 SIDE 0

        halt:
            JMP halt SIDE 0
        bad:
            CAP 0xFE SIDE 0
            JMP halt SIDE 0
            """
        )

        await drv.wr_prog(0, prog)
        await drv.wr_csr(CSR_C0_CLKDIV, raw_clkdiv)
        await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(set_w=1, side_en=1, side_pindir=0))
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)

        pin_trace: list[int] = []
        capturing = True

        async def _pin_mon():
            while capturing:
                await RisingEdge(dut.clk)
                pin_trace.append(int(dut.uio_out.value) & 1)

        mon_task = cocotb.start_soon(_pin_mon())
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CAP_EN)
        await drv.wait_cycles((25 + 6 * dly) * eff_clkdiv + 20)
        capturing = False
        await RisingEdge(dut.clk)
        mon_task.cancel()
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

        # 1. Cycle-accurate physical pin verification on uio_out[0]:
        #    Every single one of the 5 JMP instructions (1 fwd taken, 1 untaken, 2 bwd taken, 1 bwd untaken)
        #    MUST drive `SIDE 1` for EXACTLY `(1 + dly) * eff_clkdiv` 60 MHz clock cycles!
        high_pulses: list[int] = []
        run_len = 0
        for b in pin_trace:
            if b == 1:
                run_len += 1
            elif run_len > 0:
                high_pulses.append(run_len)
                run_len = 0
        if run_len > 0:
            high_pulses.append(run_len)

        exp_pulse_clks = (1 + dly) * eff_clkdiv
        assert high_pulses == [exp_pulse_clks] * 5, (
            f"Pin-level branch jitter detected (raw_clkdiv={raw_clkdiv}, eff={eff_clkdiv}, DELAY={dly}): "
            f"expected 5 pulses of {exp_pulse_clks} clks, got {high_pulses}"
        )

        # 2. Sniffer timestamp zero-jitter parity verification:
        #    Taken forward JMP, untaken JMP, taken backward JMPs, and loop-exit untaken JMP
        #    must all produce IDENTICAL `dt_raw` / `dt_cycles` (zero branch penalty/bubble)!
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        events = decode_capture(await drv.rd_cap(wptr), prescaler=1)
        tags = [ev["payload"] for ev in events]
        assert tags == [0x10, 0x11, 0x12, 0x20, 0x20, 0x20, 0x21], (
            f"(CLKDIV={raw_clkdiv}, D={dly}) unexpected CAP sequence: {[hex(t) for t in tags]}"
        )

        jmp_dts = [
            events[1]["dt_cycles"],  # fwd taken
            events[2]["dt_cycles"],  # untaken
            events[4]["dt_cycles"],  # bwd taken #1
            events[5]["dt_cycles"],  # bwd taken #2
            events[6]["dt_cycles"],  # bwd untaken exit
        ]
        assert len(set(jmp_dts)) == 1, (
            f"Sniffer timestamp branch jitter detected (raw_clkdiv={raw_clkdiv}, DELAY={dly}): "
            f"taken/untaken dt_cycles differed: {jmp_dts}"
        )


# ==============================================================================
# 10. Core 1 (`u_core1`) Full ISA Parity & `PIN_OWNER` (`00/01/10/11`) Isolation
# ==============================================================================


@cocotb.test()
async def test_core1_full_isa_and_pin_router_parity(dut):
    """Verify `u_core1` CSR/ISA/FIFO/timeout wiring independence from `u_core0` and `PIN_OWNER` `00/01/10/11`."""
    drv = await init_dut(dut)

    # Set deliberately contrasting Core 0 CSRs so any cross-wired C0/C1 port would immediately fail:
    await drv.wr_csr(CSR_C0_CLKDIV, 11)
    await drv.wr_csr(CSR_C0_TIMEOUT, 999)
    await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=0, set_base=0, side_base=0, in_base=0, jmp_pin=0))
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=0, side_en=0, set_w=1, out_w=1, pc_start=0))

    # Configure Core 1 with distinct bases/widths/pc_start:
    # - jmp_pin = 6, in_base = 5, out_base = 4, set_base = 2, side_base = 7
    # - shift_dir = 1 (LSB-first), side_en = 1, set_w = 2, out_w = 2, pc_start = 0x30
    await drv.wr_csr(CSR_C1_CLKDIV, 2)
    await drv.wr_csr(CSR_C1_TIMEOUT, 4)
    await drv.wr_csr(
        CSR_C1_PIN_CFG1,
        pack_pin_cfg1(out_base=4, set_base=2, side_base=7, in_base=5, jmp_pin=6),
    )
    await drv.wr_csr(
        CSR_C1_PIN_CFG2,
        pack_pin_cfg2(shift_dir=1, side_en=1, side_pindir=0, out_od=0, set_w=2, out_w=2, pc_start=0x30),
    )
    await drv.wr_csr(CSR_CAP_CTRL, 0)

    # Configure PIN_OWNER with all 4 ownership codes across uio[7:0]:
    # - uio[0]: 00 (Disabled/Hi-Z)
    # - uio[1]: 01 (Core 0)
    # - uio[2]: 10 (Core 1, set_base=2)
    # - uio[3]: 11 (Reserved/Hi-Z -- even though Core 1 set_w=2 covers uio[3:2], bit 3 must stay Hi-Z!)
    # - uio[4]: 10 (Core 1, out_base=4)
    # - uio[5]: 10 (Core 1, out_base+1=5)
    # - uio[6]: 00 (Disabled/Hi-Z, external input for jmp_pin=6)
    # - uio[7]: 10 (Core 1, side_base=7)
    pin_owner = (
        (0b00 << 0)
        | (0b01 << 2)
        | (0b10 << 4)
        | (0b11 << 6)
        | (0b10 << 8)
        | (0b10 << 10)
        | (0b00 << 12)
        | (0b10 << 14)
    )
    await drv.wr_csr(CSR_PIN_OWNER, pin_owner)

    # Drive external uio_in = 0x61 (0110_0001 -> bit 6 = 1 for jmp_pin=6; rotr8(0x61, 5) = 0x0B)
    dut.uio_in.value = 0x61
    await drv.wait_cycles(5)

    # Core 0 simultaneously tries to drive ALL 8 pins high (only uio[1] is owned by Core 0!)
    prog_c0 = assemble(
        """
        PULL
        OUT PINDIRS, 8
        MOV X, ~NULL
        MOV PINS, X
    halt0:
        JMP halt0
        """
    )
    await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(out_w=8))
    await drv.wr_prog(0, prog_c0, start_addr=0)

    # Core 1 exercises JMP PIN, IN, OUT, SET, MOV, FIFO, WAIT_TO timeout (STAT_C1_TIMEOUT), SIDE, and CAP:
    src_c1 = """
        ; Enable side_base=7 pindir by temporarily... wait: set_base=2, out_base=4;
        ; let's test side_pindir=1 on side_base=7 (open-drain SIDE needs no PINDIRS[7]!) or drive uio[5:4] & uio[3:2]:
        SET PINDIRS, 0x3 SIDE 0       ; drives uio[3:2] pindir=1 (uio[3] is 11=Reserved/Hi-Z -> blocked!)
        SET PINS, 0x3 SIDE 0          ; drives uio[2]=1 (uio[3] blocked)
        PULL BLOCK SIDE 0             ; pops 0x56A3
        OUT PINDIRS, 2 SIDE 0         ; LSB-first low 2b of 0xA3 = 0b11 -> uio[5:4] pindir=1; OSR=0x15A8
        OUT PINS, 2 SIDE 0            ; low 2b of 0x15A8 = 0b00 -> wait: 0x56A3 >> 2 = 0x15A8 (low 2b=00); let's use 0x56AF -> >>2 = 0x15AB (low 2b=0b11->0b10 with 0x56AB: 0b10_11 -> >>2 = 0b10)!
        JMP PIN==1, pin_ok SIDE 0     ; jmp_pin=6 is 1 -> TAKEN!
        CAP 0xEE SIDE 0
    pin_ok:
        IN PINS, 8 SIDE 0             ; shift_dir=1, in_base=5 -> rotr8(0x61, 5)<<8? Wait: uio_in is external 0x61!
        IN ZERO, 8 SIDE 0             ; right-aligns rotated uio_in byte into ISR[7:0]!
        PUSH BLOCK SIDE 0             ; rx1[0] = rotr8(0x61, 5) = 0x000B!
        MOV X, ::OSR SIDE 0           ; bit-reverse OSR
        MOV ISR, X SIDE 0
        PUSH BLOCK SIDE 0             ; rx1[1] = bitrev16(OSR)
        SET X, 0x19 SIDE 0            ; C1_DBG[15:8] must show 0x19!
        WAIT_TO 0, PIN, 6, 1 SIDE 0   ; uio_in[6]==1 != 0 -> times out in 4 ticks, setting GLOBAL_STATUS[7]!
        JMP TIMEOUT, to_ok SIDE 0
        CAP 0xEF SIDE 0
    to_ok:
        CAP 0xC1 SIDE 0               ; side_pindir=1 + SIDE 0 pulls uio[7] low (uio_oe[7]=1, uio_out[7]=0)!
    halt1:
        JMP halt1 SIDE 0
    """
    prog_c1, labels_c1 = assemble_with_labels(src_c1)
    await drv.wr_csr(
        CSR_C1_PIN_CFG2,
        pack_pin_cfg2(shift_dir=1, side_en=1, side_pindir=1, out_od=0, set_w=2, out_w=2, pc_start=0x30),
    )
    await drv.wr_prog(1, prog_c1, start_addr=0x30)

    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.push_tx(0, 0xFFFF)
    await drv.push_tx(1, 0x56AB)  # low 2b = 0b11 (PINDIRS=3), next 2b = 0b10 (PINS=2 -> uio[5]=1, uio[4]=0), OSR rem = 0x056A
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN | CTRL_CORE1_EN | CTRL_CAP_EN)
    await drv.wait_cycles(120)

    # Check uo_out: CORE0_ACTIVE (bit 1), CORE1_ACTIVE (bit 2), C1_RX_VALID (bit 5) must all be 1!
    uo = int(dut.uo_out.value)
    assert (uo & UO_CORE0_ACTIVE) != 0 and (uo & UO_CORE1_ACTIVE) != 0
    assert (uo & UO_C1_RX_VALID) != 0, f"Expected C1_RX_VALID (uo_out[5]) == 1, got uo_out=0x{uo:02X}"

    # Check GLOBAL_STATUS: Core 1 timeout (bit 7) == 1, Core 0 timeout (bit 6) == 0, c1_rx_empty (bit 3) == 0
    stat = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (stat & STAT_C1_TIMEOUT) != 0, f"Expected Core 1 timeout bit 7 == 1, got status=0x{stat:04X}"
    assert (stat & STAT_C0_TIMEOUT) == 0, f"Expected Core 0 timeout bit 6 == 0, got status=0x{stat:04X}"
    assert (stat & STAT_C1_RX_EMPTY) == 0

    # Check C1_DBG: PC == 0x30 + labels_c1["halt1"], X[7:0] == 0x19
    c1_dbg = await drv.rd_csr(CSR_C1_DBG)
    exp_c1_pc = (0x30 + labels_c1["halt1"]) & 0xFF
    assert (c1_dbg & 0xFF) == exp_c1_pc, f"Expected C1_DBG PC=0x{exp_c1_pc:02X}, got 0x{c1_dbg & 0xFF:02X}"
    assert ((c1_dbg >> 8) & 0xFF) == 0x19, f"Expected C1_DBG X[7:0]=0x19, got 0x{(c1_dbg >> 8) & 0xFF:02X}"

    # Check PIN_OWNER routing & Hi-Z enforcement on uio_oe and uio_out:
    # - uio[0] (00 Hi-Z):      oe=0, out=0
    # - uio[1] (01 Core 0):    oe=1, out=1
    # - uio[2] (10 Core 1):    oe=1, out=1
    # - uio[3] (11 Resv/Hi-Z): oe=0, out=0
    # - uio[4] (10 Core 1):    oe=1, out=0
    # - uio[5] (10 Core 1):    oe=1, out=1
    # - uio[6] (00 Hi-Z):      oe=0, out=0
    # - uio[7] (10 Core 1 OD): oe=1, out=0 (side_pindir=1 + SIDE 0)
    exp_oe = 0b1011_0110  # 0xB6
    exp_out = 0b0010_0110  # 0x26
    assert int(dut.uio_oe.value) == exp_oe, (
        f"PIN_OWNER / Core 1 uio_oe mismatch: expected 0x{exp_oe:02X}, got 0x{int(dut.uio_oe.value):02X}"
    )
    assert int(dut.uio_out.value) == exp_out, (
        f"PIN_OWNER / Core 1 uio_out mismatch: expected 0x{exp_out:02X}, got 0x{int(dut.uio_out.value):02X}"
    )

    rx1 = await drv.pop_rx(1, 2)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0)

    assert rx1 == [rotr8(0x61, 5), bitrev16(0x056A)], (
        f"Core 1 RX FIFO mismatch: expected {[hex(rotr8(0x61, 5)), hex(bitrev16(0x056A))]}, got {[hex(w) for w in rx1]}"
    )
    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    tags = [ev["payload"] for ev in decode_capture(await drv.rd_cap(wptr))]
    assert tags == [0xC1], f"Core 1 CAP tags mismatch: {[hex(t) for t in tags]}"
