# SPDX-License-Identifier: Apache-2.0
"""Blind Design Verification Suite for SISTER v1.2.2 — Host SPI & CSR Bank (`spi_csr`).

Verifies `tt_um_sister` strictly against `docs/architecture.md` v1.2.2 Section 2, 3, 4, 5, 7:
  1. All CSR reset defaults & R/W/RO/self-clearing bitmasks + unmapped CSR & SPI abort resilience
  2. `C0_CLKDIV` / `C1_CLKDIV` `< 2` clamp (readback + effective 30 MHz hardware divider rate)
  3. `WR/RD_PROG0/1` (and `RD_CAP`) ownership guards when `core_run[i]` / `cap_run` is active vs inactive
  4. `POP_RX0/1` single-word & burst non-over-pop, exact 1st-edge-of-`HI_OUT` pop timing, and underflow
  5. `EXT_TRIG` rising-edge `trig_fired` start gate, latch persistence, and clear (`ext_trig_en=0`, `sw_rst_cores`)
  6. `sw_rst_cores` vs `core_en` (`1->0->1`) TX/RX FIFO preservation and full architectural reset
  7. `IRQ_CTRL` readback (`{12'b0, irq[3:0]}`), live mirrors, core `IRQ_SET`/`IRQ_CLR`, and set-over-clear priority
"""

import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from sw.assembler import assemble
from sw.host_driver import (
    BIT_CS_N,
    BIT_MOSI,
    BIT_SCLK,
    BIT_TRIG,
    CMD_POP_RX0,
    CMD_POP_RX1,
    CMD_PUSH_TX0,
    CMD_PUSH_TX1,
    CMD_RD_CAP,
    CMD_RD_CSR,
    CMD_RD_PROG0,
    CMD_RD_PROG1,
    CMD_WR_CSR,
    CMD_WR_PROG0,
    CMD_WR_PROG1,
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
from sw.log_analyzer import decode_capture

# GLOBAL_CTRL bit masks (Section 7)
GC_CORE0_EN    = 1 << 0
GC_CORE1_EN    = 1 << 1
GC_CAP_EN      = 1 << 2
GC_SW_RST      = 1 << 3
GC_CAP_CLR     = 1 << 4
GC_EXT_TRIG_EN = 1 << 5

# GLOBAL_STATUS bit masks (Section 7)
GS_C0_TX_FULL  = 1 << 0
GS_C0_RX_EMPTY = 1 << 1
GS_C1_TX_FULL  = 1 << 2
GS_C1_RX_EMPTY = 1 << 3
GS_CAP_FULL    = 1 << 4
GS_CAP_OVF     = 1 << 5
GS_TIMEOUT0    = 1 << 6
GS_TIMEOUT1    = 1 << 7
GS_IRQ_SHIFT   = 8
GS_IRQ_MASK    = 0xF << 8
GS_TRIG_FIRED  = 1 << 12

# uo_out dedicated pin masks (Section 3)
UO_SPI_MISO     = 1 << 0
UO_CORE0_ACTIVE = 1 << 1
UO_CORE1_ACTIVE = 1 << 2
UO_CAP_ALERT    = 1 << 3
UO_C0_RX_VALID  = 1 << 4
UO_C1_RX_VALID  = 1 << 5
UO_IRQ_DBG0     = 1 << 6
UO_IRQ_DBG1     = 1 << 7


async def reset_dut(dut, drv: SisterHostDriver | None = None) -> SisterHostDriver:
    """Start 60 MHz system clock and apply asynchronous `rst_n` reset."""
    if drv is None:
        drv = SisterHostDriver(dut, half_period_clks=6, cs_margin_clks=4)
    clock = Clock(dut.clk, 16666, unit="ps")  # ~60 MHz (16.666 ns)
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0, aux_in=0)
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await drv.wait_cycles(12)
    dut.rst_n.value = 1
    await drv.wait_cycles(8)
    return drv


def set_ext_trig(dut, trig: int, aux_in: int = 0) -> None:
    """Update `EXT_TRIG` (`ui_in[3]`) and `AUX_IN` (`ui_in[7:4]`) while preserving SPI idle pins."""
    cur_low = int(dut.ui_in.value) & 0x07
    dut.ui_in.value = cur_low | ((trig & 1) << BIT_TRIG) | ((aux_in & 0x0F) << 4)


# ==============================================================================
# 1. All CSR Reset Defaults & R/W/RO/Self-Clearing/Unmapped Behavior
# ==============================================================================


@cocotb.test()
async def test_01_csr_reset_defaults(dut):
    """Verify power-on reset values for all 16 mapped CSRs (0x00..0x31) and output pins."""
    drv = await reset_dut(dut)

    # Check top-level registered outputs right after reset (before any SPI traffic)
    assert int(dut.uo_out.value) == 0x00, f"Expected uo_out=0x00 after reset, got 0x{int(dut.uo_out.value):02X}"
    assert int(dut.uio_oe.value) == 0x00, f"Expected uio_oe=0x00 after reset, got 0x{int(dut.uio_oe.value):02X}"
    assert int(dut.uio_out.value) == 0x00, f"Expected uio_out=0x00 after reset, got 0x{int(dut.uio_out.value):02X}"

    expected_defaults = [
        (CSR_GLOBAL_CTRL,   "GLOBAL_CTRL",   0x0000),
        (CSR_GLOBAL_STATUS, "GLOBAL_STATUS", 0x000A),  # c0_rx_empty=1 (bit 1), c1_rx_empty=1 (bit 3)
        (CSR_PIN_OWNER,     "PIN_OWNER",     0x0000),
        (CSR_IRQ_CTRL,      "IRQ_CTRL",      0x0000),
        (CSR_C0_CLKDIV,     "C0_CLKDIV",     0x0002),
        (CSR_C0_TIMEOUT,    "C0_TIMEOUT",    0xFFFF),
        (CSR_C0_PIN_CFG1,   "C0_PIN_CFG1",   0x0000),
        (CSR_C0_PIN_CFG2,   "C0_PIN_CFG2",   0x0000),
        (CSR_C0_DBG,        "C0_DBG",        0x0000),
        (CSR_C1_CLKDIV,     "C1_CLKDIV",     0x0002),
        (CSR_C1_TIMEOUT,    "C1_TIMEOUT",    0xFFFF),
        (CSR_C1_PIN_CFG1,   "C1_PIN_CFG1",   0x0000),
        (CSR_C1_PIN_CFG2,   "C1_PIN_CFG2",   0x0000),
        (CSR_C1_DBG,        "C1_DBG",        0x0000),
        (CSR_CAP_CTRL,      "CAP_CTRL",      0x0000),
        (CSR_CAP_WPTR,      "CAP_WPTR",      0x0000),
    ]

    for addr, name, exp in expected_defaults:
        got = await drv.rd_csr(addr)
        assert got == exp, f"Reset default mismatch on {name} (0x{addr:02X}): expected 0x{exp:04X}, got 0x{got:04X}"


@cocotb.test()
async def test_02_csr_rw_bitmasks_ro_self_clearing_and_unmapped(dut):
    """Verify R/W bitmasks, RO write immunity, self-clearing pulses, unmapped addrs, and CS_N abort."""
    drv = await reset_dut(dut)

    # 1. R/W bitmask walking-1, alternating, all-1s, all-0s checks on static configuration CSRs
    # (addr, name, defined_mask)
    rw_csrs = [
        (CSR_PIN_OWNER,   "PIN_OWNER",   0xFFFF),
        (CSR_C0_TIMEOUT,  "C0_TIMEOUT",  0xFFFF),
        (CSR_C0_PIN_CFG1, "C0_PIN_CFG1", 0x7FFF),  # [14:0] defined; [15] reserved -> 0
        (CSR_C0_PIN_CFG2, "C0_PIN_CFG2", 0xFFFF),
        (CSR_C1_TIMEOUT,  "C1_TIMEOUT",  0xFFFF),
        (CSR_C1_PIN_CFG1, "C1_PIN_CFG1", 0x7FFF),  # [14:0] defined; [15] reserved -> 0
        (CSR_C1_PIN_CFG2, "C1_PIN_CFG2", 0xFFFF),
        (CSR_CAP_CTRL,    "CAP_CTRL",    0x07FF),  # [10:0] defined; [15:11] reserved -> 0
    ]

    test_patterns = [0x0000, 0xFFFF, 0xAAAA, 0x5555, 0xA55A, 0x5AA5] + [1 << b for b in range(16)]
    for addr, name, mask in rw_csrs:
        for pat in test_patterns:
            await drv.wr_csr(addr, pat)
            got = await drv.rd_csr(addr)
            exp = pat & mask
            assert got == exp, (
                f"{name} (0x{addr:02X}) write 0x{pat:04X}: expected 0x{exp:04X} (mask 0x{mask:04X}), got 0x{got:04X}"
            )
        await drv.wr_csr(addr, 0x0000)

    # Cross-core register independence check (C0_* writes never clobber C1_* and vice versa)
    await drv.wr_csr(CSR_C0_TIMEOUT, 0x1111)
    await drv.wr_csr(CSR_C1_TIMEOUT, 0xEEEE)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x1234)
    await drv.wr_csr(CSR_C1_PIN_CFG1, 0x6543)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x89AB)
    await drv.wr_csr(CSR_C1_PIN_CFG2, 0xCDEF)
    assert await drv.rd_csr(CSR_C0_TIMEOUT) == 0x1111
    assert await drv.rd_csr(CSR_C1_TIMEOUT) == 0xEEEE
    assert await drv.rd_csr(CSR_C0_PIN_CFG1) == 0x1234
    assert await drv.rd_csr(CSR_C1_PIN_CFG1) == 0x6543
    assert await drv.rd_csr(CSR_C0_PIN_CFG2) == 0x89AB
    assert await drv.rd_csr(CSR_C1_PIN_CFG2) == 0xCDEF
    # Restore pc_start=0 and clean configs before starting engines below
    for a in (CSR_C0_PIN_CFG1, CSR_C1_PIN_CFG1, CSR_C0_PIN_CFG2, CSR_C1_PIN_CFG2):
        await drv.wr_csr(a, 0x0000)

    # 2. GLOBAL_CTRL persistent bits [5], [2:0] vs self-clearing bits [4:3] vs unused [15:6]
    # Keep EXT_TRIG=0 and ext_trig_en=1 while testing [2:0] so engines stay armed (core_run=0, cap_run=0).
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)
    assert await drv.rd_csr(CSR_GLOBAL_CTRL) == 0x0000, "sw_rst_cores and cap_clr must self-clear to 0"

    await drv.wr_csr(CSR_GLOBAL_CTRL, 0xFFFF)  # all bits written including [15:6], [4:3], [5], [2:0]
    gc_rb = await drv.rd_csr(CSR_GLOBAL_CTRL)
    assert gc_rb == 0x0027, (
        f"GLOBAL_CTRL after writing 0xFFFF: expected 0x0027 ([5] and [2:0] persistent, [4:3] self-cleared, "
        f"[15:6] unimplemented=0), got 0x{gc_rb:04X}"
    )
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    assert await drv.rd_csr(CSR_GLOBAL_CTRL) == 0x0000

    # 3. Read-Only (RO) CSRs: GLOBAL_STATUS (0x01), C0_DBG (0x14), C1_DBG (0x24), CAP_WPTR (0x31)
    # First test at reset values
    for ro_addr, ro_name, exp_val in [
        (CSR_GLOBAL_STATUS, "GLOBAL_STATUS", 0x000A),
        (CSR_C0_DBG,        "C0_DBG",        0x0000),
        (CSR_C1_DBG,        "C1_DBG",        0x0000),
        (CSR_CAP_WPTR,      "CAP_WPTR",      0x0000),
    ]:
        await drv.wr_csr(ro_addr, 0xFFFF)
        assert await drv.rd_csr(ro_addr) == exp_val, f"RO CSR {ro_name} changed after writing 0xFFFF"
        await drv.wr_csr(ro_addr, 0xA55A)
        assert await drv.rd_csr(ro_addr) == exp_val, f"RO CSR {ro_name} changed after writing 0xA55A"

    # Now drive live non-zero state into C0_DBG ({X[7:0], PC[7:0]}), C1_DBG, and CAP_WPTR,
    # then confirm writes to RO registers cannot overwrite live values.
    prog_c0 = assemble("""
        SET X, 0x15
        CAP 0x33
    halt0:
        JMP halt0
    """)
    prog_c1 = assemble("""
        SET X, 0x1A
        NOP
        NOP
    halt1:
        JMP halt1
    """)
    await drv.wr_prog(0, prog_c0, start_addr=0x00)
    await drv.wr_prog(1, prog_c1, start_addr=0x00)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_CORE1_EN | GC_CAP_EN)
    await drv.wait_cycles(30)

    # C0_DBG: X[7:0]=0x15, PC=0x02 -> 0x1502; C1_DBG: X[7:0]=0x1A, PC=0x03 -> 0x1A03; CAP_WPTR=1
    assert await drv.rd_csr(CSR_C0_DBG) == 0x1502, f"Expected C0_DBG=0x1502, got 0x{await drv.rd_csr(CSR_C0_DBG):04X}"
    assert await drv.rd_csr(CSR_C1_DBG) == 0x1A03, f"Expected C1_DBG=0x1A03, got 0x{await drv.rd_csr(CSR_C1_DBG):04X}"
    assert await drv.rd_csr(CSR_CAP_WPTR) == 0x0001, f"Expected CAP_WPTR=1, got {await drv.rd_csr(CSR_CAP_WPTR)}"

    # Attempt to overwrite live RO CSRs with 0x0000 and 0xFFFF
    for val in (0x0000, 0xFFFF):
        await drv.wr_csr(CSR_C0_DBG, val)
        await drv.wr_csr(CSR_C1_DBG, val)
        await drv.wr_csr(CSR_CAP_WPTR, val)
        await drv.wr_csr(CSR_GLOBAL_STATUS, val)
    assert await drv.rd_csr(CSR_C0_DBG) == 0x1502
    assert await drv.rd_csr(CSR_C1_DBG) == 0x1A03
    assert await drv.rd_csr(CSR_CAP_WPTR) == 0x0001
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)

    # 4. Unmapped CSR addresses: writes ignored (no corruption of mapped CSRs), reads return 0x0000
    await drv.wr_csr(CSR_PIN_OWNER, 0xCAFE)
    await drv.wr_csr(CSR_C0_TIMEOUT, 0xBEEF)
    unmapped_addrs = [0x04, 0x05, 0x0F, 0x15, 0x1F, 0x25, 0x2F, 0x32, 0x3F, 0x80, 0xFF]
    for uaddr in unmapped_addrs:
        await drv.wr_csr(uaddr, 0xDEAD)
        urd = await drv.rd_csr(uaddr)
        assert urd == 0x0000, f"Expected unmapped CSR 0x{uaddr:02X} to read 0x0000, got 0x{urd:04X}"
    assert await drv.rd_csr(CSR_PIN_OWNER) == 0xCAFE, "Unmapped CSR write corrupted PIN_OWNER"
    assert await drv.rd_csr(CSR_C0_TIMEOUT) == 0xBEEF, "Unmapped CSR write corrupted C0_TIMEOUT"

    # 5. Host SPI synchronous CS_N abort resilience & unknown SPI opcode immunity
    # (a) Abort WR_CSR after 3 bytes (missing LO byte) -> must NOT write C0_TIMEOUT
    await drv.spi_xfer([CMD_WR_CSR, CSR_C0_TIMEOUT, 0x12])
    assert await drv.rd_csr(CSR_C0_TIMEOUT) == 0xBEEF, "3-byte aborted WR_CSR modified C0_TIMEOUT"

    # (b) Abort WR_CSR mid-4th byte (after 5 of 8 bits of LO byte), then deassert CS_N
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=0)
    await drv.wait_cycles(4)
    partial_bytes = [CMD_WR_CSR, CSR_C0_TIMEOUT, 0x99]
    for b in partial_bytes:
        for bit_idx in range(7, -1, -1):
            m = (b >> bit_idx) & 1
            dut.ui_in.value = pack_ui(sclk=0, mosi=m, cs_n=0)
            await drv.wait_cycles(6)
            dut.ui_in.value = pack_ui(sclk=1, mosi=m, cs_n=0)
            await drv.wait_cycles(6)
    # Clock only 5 bits of the 4th byte (0x77), then abort CS_N=1 synchronously
    for bit_idx in range(7, 2, -1):
        m = (0x77 >> bit_idx) & 1
        dut.ui_in.value = pack_ui(sclk=0, mosi=m, cs_n=0)
        await drv.wait_cycles(6)
        dut.ui_in.value = pack_ui(sclk=1, mosi=m, cs_n=0)
        await drv.wait_cycles(6)
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1)
    await drv.wait_cycles(6)

    assert await drv.rd_csr(CSR_C0_TIMEOUT) == 0xBEEF, "Mid-byte aborted WR_CSR modified C0_TIMEOUT"

    # (c) Unknown SPI command bytes (0x00, 0x7F, 0xFF) + AUX_IN toggling do not corrupt state
    set_ext_trig(dut, trig=0, aux_in=0xA)
    await drv.spi_xfer([0xFF, 0x00, 0xAA, 0x55])
    await drv.spi_xfer([0x7F, 0x11, 0x22, 0x33])
    assert await drv.rd_csr(CSR_C0_TIMEOUT) == 0xBEEF
    assert await drv.rd_csr(CSR_PIN_OWNER) == 0xCAFE


# ==============================================================================
# 2. CLKDIV < 2 Clamp (Readback & Effective Hardware Divider Rate)
# ==============================================================================


@cocotb.test()
async def test_03_clkdiv_clamp_readback_and_effective_rate(dut):
    """Verify C0_CLKDIV and C1_CLKDIV clamp values < 2 to 2 in both CSR readback and core tick rate."""
    drv = await reset_dut(dut)

    # 1. Readback checks on both C0_CLKDIV (0x10) and C1_CLKDIV (0x20)
    clamp_vectors = [
        (0x0000, 0x0002),
        (0x0001, 0x0002),
        (0x0002, 0x0002),
        (0x0003, 0x0003),
        (0x0010, 0x0010),
        (0x8000, 0x8000),
        (0xFFFF, 0xFFFF),
    ]
    for core_idx, csr_addr in [(0, CSR_C0_CLKDIV), (1, CSR_C1_CLKDIV)]:
        for wr_val, exp_val in clamp_vectors:
            await drv.wr_csr(csr_addr, wr_val)
            got = await drv.rd_csr(csr_addr)
            assert got == exp_val, (
                f"Core {core_idx} CLKDIV write 0x{wr_val:04X}: expected 0x{exp_val:04X}, got 0x{got:04X}"
            )

    # 2. Functional tick-rate measurement directly on registered `uio_out` pins for BOTH Core 0 and Core 1.
    # Toggling `SET PINS, 1` / `SET PINS, 0` on back-to-back instructions produces pulse widths on `uio_out`
    # equal to the exact number of 60 MHz system clocks per core tick (`max(2, written_clkdiv)`).
    toggle_prog = assemble("""
        SET PINDIRS, 1
        SET PINS, 1
        SET PINS, 0
        SET PINS, 1
        SET PINS, 0
        SET PINS, 1
        SET PINS, 0
    halt:
        JMP halt
    """)
    await drv.wr_prog(0, toggle_prog, start_addr=0x00)
    await drv.wr_prog(1, toggle_prog, start_addr=0x00)
    # Core 0 owns uio[0] (2'b01), Core 1 owns uio[1] (2'b10 << 2 = 0x0008) -> 0x0009
    await drv.wr_csr(CSR_PIN_OWNER, 0x0009)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)         # Core 0 set_base = 0
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0000)         # set_w = 1, pc_start = 0
    await drv.wr_csr(CSR_C1_PIN_CFG1, (1 << 3))       # Core 1 set_base = 1
    await drv.wr_csr(CSR_C1_PIN_CFG2, 0x0000)         # set_w = 1, pc_start = 0

    for core_idx, csr_addr, en_bit, pin_bit in [
        (0, CSR_C0_CLKDIV, GC_CORE0_EN, 0),
        (1, CSR_C1_CLKDIV, GC_CORE1_EN, 1),
    ]:
        for wr_div, exp_period in [(0, 2), (1, 2), (2, 2), (3, 3), (5, 5)]:
            await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
            await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)
            await drv.wr_csr(csr_addr, wr_div)

            # Arm with ext_trig_en=1 so we can sample every single 60 MHz clock edge from trigger onward
            set_ext_trig(dut, trig=0)
            await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | en_bit)
            await drv.wait_cycles(4)

            pin_trace: list[int] = []
            set_ext_trig(dut, trig=1)
            for cyc in range(60):
                if cyc == 3:
                    set_ext_trig(dut, trig=0)
                await ClockCycles(dut.clk, 1)
                pin_trace.append((int(dut.uio_out.value) >> pin_bit) & 1)

            await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

            # Extract run-lengths of the 3 high pulses and 2 intermediate low pulses
            runs: list[tuple[int, int]] = []
            for bit_val in pin_trace:
                if not runs or runs[-1][0] != bit_val:
                    runs.append((bit_val, 1))
                else:
                    runs[-1] = (bit_val, runs[-1][1] + 1)

            # Strip leading 0-run (pre-trigger / prefetch / SET PINDIRS) and trailing 0-run (halt)
            assert len(runs) >= 7 and runs[0][0] == 0 and runs[-1][0] == 0, (
                f"Core {core_idx} CLKDIV={wr_div}: unexpected pin waveform runs={runs}"
            )
            toggle_widths = [length for _, length in runs[1:6]]  # 1-run, 0-run, 1-run, 0-run, 1-run
            assert toggle_widths == [exp_period] * 5, (
                f"Core {core_idx} written CLKDIV={wr_div}: expected pulse widths {[exp_period]*5} clks, "
                f"got {toggle_widths} (runs={runs})"
            )


# ==============================================================================
# 3. WR/RD_PROG0/1 (and RD_CAP) Ownership Guards When Running
# ==============================================================================


@cocotb.test()
async def test_04_prog_sram_full_rw_and_running_guards(dut):
    """Verify full 256x16 PROG0/1 R/W when stopped and zero-contention blocking when core_run==1."""
    drv = await reset_dut(dut)

    # 1. Full 256-word Program SRAM 0 & 1 burst write/readback (including MSB/LSB boundary patterns)
    pat0 = [((i * 0x0103) ^ 0xA55A) & 0xFFFF for i in range(256)]
    pat1 = [((i * 0x0205) ^ 0x5AA5) & 0xFFFF for i in range(256)]
    # Force tricky bit-0 -> bit-15 transitions at start of SRAM
    pat0[:4] = [0x0001, 0x8000, 0xFFFF, 0x7FFE]
    pat1[:4] = [0xFFFF, 0x0000, 0x8001, 0x7FFF]

    await drv.wr_prog(0, pat0, start_addr=0x00)
    await drv.wr_prog(1, pat1, start_addr=0x00)

    assert await drv.rd_prog(0, 256, start_addr=0x00) == pat0, "Full 256-word RD_PROG0 mismatch"
    assert await drv.rd_prog(1, 256, start_addr=0x00) == pat1, "Full 256-word RD_PROG1 mismatch"
    # Non-zero start_addr burst readback near end of SRAM (0xFC..0xFF)
    assert await drv.rd_prog(0, 4, start_addr=0xFC) == pat0[0xFC:0x100]
    assert await drv.rd_prog(1, 4, start_addr=0xFC) == pat1[0xFC:0x100]

    # 2. Setup safe running loop at 0x00..0x01, trap instructions at 0x40..0x41, and data at 0x80..0x83
    loop_prog = assemble("""
    loop:
        NOP
        JMP loop
    """)
    trap_c0 = assemble("""
        SET IRQ_SET, 3
        CAP 0xEE
    """)
    trap_c1 = assemble("""
        SET IRQ_SET, 2
        CAP 0xDD
    """)
    sentinel0 = [0xCAFE, 0xBABE, 0x1234, 0x5678]
    sentinel1 = [0x9876, 0x5432, 0xF00D, 0xABCD]

    await drv.wr_prog(0, loop_prog, start_addr=0x00)
    await drv.wr_prog(0, trap_c0,   start_addr=0x40)
    await drv.wr_prog(0, sentinel0, start_addr=0x80)

    await drv.wr_prog(1, loop_prog, start_addr=0x00)
    await drv.wr_prog(1, trap_c1,   start_addr=0x40)
    await drv.wr_prog(1, sentinel1, start_addr=0x80)

    await drv.wr_csr(CSR_CAP_CTRL, 0x0000)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)

    # 3. Start Core 0 ONLY (core_run[0]==1, core_run[1]==0, cap_run==1)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_CAP_EN)
    await drv.wait_cycles(10)
    assert (int(dut.uo_out.value) & UO_CORE0_ACTIVE) != 0

    # Attempt WR_PROG0 overwrite on running Core 0 (both active code 0x00 and data 0x80)
    await drv.wr_prog(0, [0xDEAD, 0xBEEF], start_addr=0x00)
    await drv.wr_prog(0, [0x1111, 0x2222, 0x3333, 0x4444], start_addr=0x80)

    # Attempt RD_PROG0 at trap address 0x40 and sentinel address 0x80 while Core 0 is running
    rd_c0_trap = await drv.rd_prog(0, 2, start_addr=0x40)
    rd_c0_sent = await drv.rd_prog(0, 4, start_addr=0x80)

    # Must NOT leak SRAM contents, must return 0x0000, and must NOT disturb Core 0 PC/execution!
    assert rd_c0_trap == [0x0000, 0x0000], (
        f"Blocked RD_PROG0 (trap) expected [0x0000, 0x0000], got {[hex(w) for w in rd_c0_trap]}"
    )
    assert rd_c0_sent == [0x0000, 0x0000, 0x0000, 0x0000], (
        f"Blocked RD_PROG0 (sentinel) expected all 0x0000, got {[hex(w) for w in rd_c0_sent]}"
    )
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x0000, "RD_PROG0 hijacked SRAM addr to trap 0x40!"
    assert await drv.rd_csr(CSR_CAP_WPTR) == 0x0000, "RD_PROG0 caused spurious CAP execution!"

    # Meanwhile, stopped Core 1 (core_run[1]==0) MUST still allow WR_PROG1 and RD_PROG1!
    new_s1 = [0x2468, 0x1357, 0xAAAA, 0x5555]
    await drv.wr_prog(1, new_s1, start_addr=0x80)
    assert await drv.rd_prog(1, 4, start_addr=0x80) == new_s1, "PROG1 access failed while only Core 0 ran"

    # Stop Core 0 and confirm PROG0 memory is 100% untouched
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    assert await drv.rd_prog(0, 2, start_addr=0x00) == loop_prog, "WR_PROG0 corrupted running Core 0 loop!"
    assert await drv.rd_prog(0, 4, start_addr=0x80) == sentinel0, "WR_PROG0 corrupted running Core 0 SRAM!"

    # 4. Symmetrically start Core 1 ONLY (core_run[0]==0, core_run[1]==1, cap_run==1)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE1_EN | GC_CAP_EN)
    await drv.wait_cycles(10)
    assert (int(dut.uo_out.value) & UO_CORE1_ACTIVE) != 0

    await drv.wr_prog(1, [0xDEAD, 0xBEEF], start_addr=0x00)
    await drv.wr_prog(1, [0x9999, 0x8888, 0x7777, 0x6666], start_addr=0x80)
    rd_c1_trap = await drv.rd_prog(1, 2, start_addr=0x40)
    rd_c1_sent = await drv.rd_prog(1, 4, start_addr=0x80)

    assert rd_c1_trap == [0x0000, 0x0000], (
        f"Blocked RD_PROG1 (trap) expected [0x0000, 0x0000], got {[hex(w) for w in rd_c1_trap]}"
    )
    assert rd_c1_sent == [0x0000, 0x0000, 0x0000, 0x0000], (
        f"Blocked RD_PROG1 (sentinel) expected all 0x0000, got {[hex(w) for w in rd_c1_sent]}"
    )
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x0000, "RD_PROG1 hijacked SRAM addr to trap 0x40!"
    assert await drv.rd_csr(CSR_CAP_WPTR) == 0x0000, "RD_PROG1 caused spurious CAP execution!"

    # Stopped Core 0 MUST still allow WR_PROG0 and RD_PROG0 while Core 1 runs
    new_s0 = [0x3141, 0x5926, 0x5358, 0x9793]
    await drv.wr_prog(0, new_s0, start_addr=0x80)
    assert await drv.rd_prog(0, 4, start_addr=0x80) == new_s0, "PROG0 access failed while only Core 1 ran"

    # Stop Core 1 and confirm PROG1 memory is 100% untouched
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    assert await drv.rd_prog(1, 2, start_addr=0x00) == loop_prog, "WR_PROG1 corrupted running Core 1 loop!"
    assert await drv.rd_prog(1, 4, start_addr=0x80) == new_s1, "WR_PROG1 corrupted running Core 1 SRAM!"

    # 5. Verify core_run[0] == 0 guard equation when armed with ext_trig_en=1, trig_fired=0, core0_en=1
    set_ext_trig(dut, trig=0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | GC_CORE0_EN)
    # Armed, not yet triggered -> core_run[0] == 0 -> host still owns Prog SRAM 0
    armed_pat = [0x4242, 0x2424]
    await drv.wr_prog(0, armed_pat, start_addr=0x90)
    assert await drv.rd_prog(0, 2, start_addr=0x90) == armed_pat
    # Fire EXT_TRIG -> core_run[0] becomes 1 -> Prog SRAM 0 now guarded off
    set_ext_trig(dut, trig=1)
    await drv.wait_cycles(6)
    set_ext_trig(dut, trig=0)
    assert await drv.rd_prog(0, 2, start_addr=0x90) == [0x0000, 0x0000]
    await drv.wr_prog(0, [0xFFFF, 0xFFFF], start_addr=0x90)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    assert await drv.rd_prog(0, 2, start_addr=0x90) == armed_pat

    # 6. Verify RD_CAP guard when cap_run == 1 vs cap_run == 0
    cap_once = assemble("""
        CAP 0x7A
    halt:
        JMP halt
    """)
    await drv.wr_prog(0, cap_once, start_addr=0x00)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_CAP_EN)
    await drv.wait_cycles(20)
    assert await drv.rd_csr(CSR_CAP_WPTR) == 1
    # While cap_run == 1, RD_CAP is guarded off (returns 0x0000)
    assert await drv.rd_cap(1, start_addr=0x00) == [0x0000], "Blocked RD_CAP while cap_run==1 must return 0x0000"
    # Once cap_en == 0 (cap_run == 0), RD_CAP returns the valid record
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    rec = await drv.rd_cap(1, start_addr=0x00)
    assert (rec[0] & 0x80FF) == 0x807A, f"Expected CAP record type=1, tag=0x7A, got 0x{rec[0]:04X}"


# ==============================================================================
# 4. POP_RX0/1 Single-Word & Burst Non-Over-Pop, Exact Edge Timing & Underflow
# ==============================================================================


@cocotb.test()
async def test_05_pop_rx_single_burst_timing_and_underflow(dut):
    """Verify POP_RX0/1 single & burst non-over-pop, 1st-edge-of-HI_OUT timing, and underflow safety."""
    drv = await reset_dut(dut)

    loopback_prog = assemble("""
    loop:
        PULL
        MOV ISR, OSR
        PUSH
        JMP loop
    """)
    await drv.wr_prog(0, loopback_prog, start_addr=0x00)
    await drv.wr_prog(1, loopback_prog, start_addr=0x00)

    for core_idx, en_bit, tx_full_mask, rx_empty_mask, rx_valid_uo in [
        (0, GC_CORE0_EN, GS_C0_TX_FULL, GS_C0_RX_EMPTY, UO_C0_RX_VALID),
        (1, GC_CORE1_EN, GS_C1_TX_FULL, GS_C1_RX_EMPTY, UO_C1_RX_VALID),
    ]:
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)

        # Subtest A: 4-deep TX FIFO tx_full flag + mixed 1 + 2 + 1 pops without over-popping
        words_a = [0xA55A, 0x0001, 0x8000, 0x7FFE]
        await drv.push_tx(core_idx, words_a[:3])
        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & tx_full_mask) == 0, "tx_full asserted at 3/4 words"
        await drv.push_tx(core_idx, words_a[3])
        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & tx_full_mask) != 0, "tx_full failed to assert at 4/4 words"
        # Pushing a 5th word when full must not overwrite/corrupt the 4 queued words
        await drv.push_tx(core_idx, 0xDEAD)

        # Run core to transfer all 4 words from TX FIFO -> RX FIFO, then stop core
        await drv.wr_csr(CSR_GLOBAL_CTRL, en_bit)
        await drv.wait_cycles(50)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & rx_empty_mask) == 0
        assert (int(dut.uo_out.value) & rx_valid_uo) != 0

        # Pop 1 word -> 3 words remain
        p1 = await drv.pop_rx(core_idx, 1)
        assert p1 == [0xA55A], f"Core {core_idx} single pop 1: expected [0xA55A], got {[hex(x) for x in p1]}"
        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & rx_empty_mask) == 0
        assert (int(dut.uo_out.value) & rx_valid_uo) != 0

        # Pop 2-word burst (0x0001 LSB=1 -> 0x8000 MSB=1) -> exactly 1 word MUST remain (no CS_N over-pop!)
        p2 = await drv.pop_rx(core_idx, 2)
        assert p2 == [0x0001, 0x8000], (
            f"Core {core_idx} 2-word burst pop: expected [0x0001, 0x8000], got {[hex(x) for x in p2]}"
        )
        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & rx_empty_mask) == 0, (
            f"Core {core_idx} RX FIFO emptied early after 1+2=3 pops (over-popped 4th word on CS_N deassert!)"
        )
        assert (int(dut.uo_out.value) & rx_valid_uo) != 0

        # Pop final 4th word -> RX FIFO now empty
        p3 = await drv.pop_rx(core_idx, 1)
        assert p3 == [0x7FFE], f"Core {core_idx} single pop 4: expected [0x7FFE], got {[hex(x) for x in p3]}"
        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & rx_empty_mask) != 0
        assert (int(dut.uo_out.value) & rx_valid_uo) == 0

        # Subtest B: Full 4-word single-frame burst pop across all MSB/LSB bit transitions
        words_b = [0x0001, 0x8000, 0xFFFF, 0x7FFE]
        await drv.push_tx(core_idx, words_b)
        await drv.wr_csr(CSR_GLOBAL_CTRL, en_bit)
        await drv.wait_cycles(50)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

        p_all = await drv.pop_rx(core_idx, 4)
        assert p_all == words_b, (
            f"Core {core_idx} 4-word burst pop: expected {[hex(x) for x in words_b]}, got {[hex(x) for x in p_all]}"
        )
        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & rx_empty_mask) != 0
        assert (int(dut.uo_out.value) & rx_valid_uo) == 0

        # Subtest C: Underflow / empty RX FIFO pop safety (1-word and 3-word burst when empty)
        empty_1 = await drv.pop_rx(core_idx, 1)
        empty_3 = await drv.pop_rx(core_idx, 3)
        dut._log.info(f"Core {core_idx} empty POP_RX values: 1-word={empty_1}, 3-word={empty_3}")
        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & rx_empty_mask) != 0, (
            f"Core {core_idx} rx_empty deasserted after popping empty RX FIFO (pointer underflow!)"
        )
        assert (int(dut.uo_out.value) & rx_valid_uo) == 0

        # Verify FIFO pointer integrity after empty pops by pushing & popping 2 fresh words
        recovery_words = [0x1357, 0x9BDF]
        await drv.push_tx(core_idx, recovery_words)
        await drv.wr_csr(CSR_GLOBAL_CTRL, en_bit)
        await drv.wait_cycles(30)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        rec_pop = await drv.pop_rx(core_idx, 2)
        assert rec_pop == recovery_words, (
            f"Core {core_idx} FIFO corrupted after empty pop: expected {[hex(x) for x in recovery_words]}, "
            f"got {[hex(x) for x in rec_pop]}"
        )
        assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & rx_empty_mask) != 0

    # Subtest D: Exact "pop on first SPI_SCLK rising edge of [HI_OUT]" timing verification
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)
    await drv.push_tx(0, 0xBEEF)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN)
    await drv.wait_cycles(25)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    assert (int(dut.uo_out.value) & UO_C0_RX_VALID) != 0

    # 1) Send [CMD_POP_RX0, DUMMY] ONLY and deassert CS_N before any [HI_OUT] SCLK rising edge:
    #    The word MUST NOT be popped!
    await drv.spi_xfer([CMD_POP_RX0, 0x00])
    assert (int(dut.uo_out.value) & UO_C0_RX_VALID) != 0, (
        "POP_RX0 popped RX FIFO during [CMD] or [DUMMY] before first SCLK rising edge of [HI_OUT]!"
    )
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_C0_RX_EMPTY) == 0

    # 2) Manually clock [CMD_POP_RX0, DUMMY, HI_OUT, LO_OUT] bit-by-bit and verify C0_RX_VALID
    #    stays 1 right up to the first SCLK rising edge of HI_OUT, then drops to 0 during bit 7 high phase.
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=0)
    await drv.wait_cycles(4)

    for header_byte in (CMD_POP_RX0, 0x00):
        for bit_idx in range(7, -1, -1):
            m = (header_byte >> bit_idx) & 1
            dut.ui_in.value = pack_ui(sclk=0, mosi=m, cs_n=0)
            await drv.wait_cycles(6)
            dut.ui_in.value = pack_ui(sclk=1, mosi=m, cs_n=0)
            await drv.wait_cycles(6)
        assert (int(dut.uo_out.value) & UO_C0_RX_VALID) != 0, "C0_RX_VALID dropped before HI_OUT started!"

    rx_word = 0
    for out_bit in range(15, -1, -1):
        dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=0)
        await drv.wait_cycles(6)
        if out_bit == 15:
            # Immediately before the 1st SCLK rising edge of HI_OUT, RX FIFO must still hold 0xBEEF
            assert (int(dut.uo_out.value) & UO_C0_RX_VALID) != 0, (
                "C0_RX_VALID dropped before 1st SCLK rising edge of HI_OUT!"
            )
        miso = int(dut.uo_out.value) & 1
        rx_word = (rx_word << 1) | miso
        dut.ui_in.value = pack_ui(sclk=1, mosi=0, cs_n=0)
        await drv.wait_cycles(6)
        if out_bit == 15:
            # After 6 sys-clks following the 1st SCLK rising edge of HI_OUT (2-FF sync + pop + reg out),
            # rx_pop has fired and C0_RX_VALID must now be 0!
            assert (int(dut.uo_out.value) & UO_C0_RX_VALID) == 0, (
                "C0_RX_VALID did not drop after 1st SCLK rising edge of HI_OUT!"
            )

    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=0)
    await drv.wait_cycles(4)
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1)
    await drv.wait_cycles(4)

    assert rx_word == 0xBEEF, f"Manual bit-level POP_RX0 expected 0xBEEF, got 0x{rx_word:04X}"


# ==============================================================================
# 5. EXT_TRIG Latched trig_fired Start Gate & Clearing Semantics
# ==============================================================================


@cocotb.test()
async def test_06_ext_trig_start_gate_latch_and_clear(dut):
    """Verify ext_trig_en rising-edge gating, simultaneous release, latching, and both clear paths."""
    drv = await reset_dut(dut)

    prog0 = assemble("""
        CAP 0xA0
    halt0:
        JMP halt0
    """)
    prog1 = assemble("""
        CAP 0xB0
    halt1:
        JMP halt1
    """)
    await drv.wr_prog(0, prog0, start_addr=0x00)
    await drv.wr_prog(1, prog1, start_addr=0x00)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C1_CLKDIV, 2)
    await drv.wr_csr(CSR_CAP_CTRL, 0x00FF)  # enable uio_in[7:0] edge capture too

    # 1. Pulsing EXT_TRIG (0 -> 1 -> 0) while ext_trig_en == 0 must NOT latch trig_fired
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)
    set_ext_trig(dut, trig=0)
    await drv.wait_cycles(4)
    set_ext_trig(dut, trig=1)
    await drv.wait_cycles(6)
    set_ext_trig(dut, trig=0)
    await drv.wait_cycles(6)
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_TRIG_FIRED) == 0, (
        "EXT_TRIG rising edge latched trig_fired while ext_trig_en was 0!"
    )

    # 2. Static high level & falling edge must NOT fire trig_fired (must require RISING edge while armed!)
    set_ext_trig(dut, trig=1)
    await drv.wait_cycles(6)  # let EXT_TRIG=1 propagate through 2-FF synchronizer BEFORE arming
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | GC_CORE0_EN | GC_CORE1_EN | GC_CAP_EN)
    await drv.wait_cycles(20)

    # Toggle uio_in and drop EXT_TRIG 1 -> 0 (falling edge) while armed
    dut.uio_in.value = 0x55
    await drv.wait_cycles(6)
    set_ext_trig(dut, trig=0)
    dut.uio_in.value = 0x00
    await drv.wait_cycles(20)

    status_pre = await drv.rd_csr(CSR_GLOBAL_STATUS)
    uo_pre = int(dut.uo_out.value)
    assert (status_pre & GS_TRIG_FIRED) == 0, (
        f"trig_fired asserted on static high or falling edge! GLOBAL_STATUS=0x{status_pre:04X}"
    )
    assert (uo_pre & (UO_CORE0_ACTIVE | UO_CORE1_ACTIVE)) == 0, (
        f"Cores became active before EXT_TRIG rising edge! uo_out=0x{uo_pre:02X}"
    )
    assert await drv.rd_csr(CSR_CAP_WPTR) == 0, "Sniffer captured events before EXT_TRIG rising edge!"

    # 3. Short rising-edge pulse on EXT_TRIG (0 -> 1 for 3 sys_clks -> 0) latches trig_fired=1
    #    and releases Core 0, Core 1, and Sniffer on the exact same clock edge!
    set_ext_trig(dut, trig=1)
    await drv.wait_cycles(3)
    set_ext_trig(dut, trig=0)  # return EXT_TRIG low immediately to test latch persistence!
    await drv.wait_cycles(25)

    status_fired = await drv.rd_csr(CSR_GLOBAL_STATUS)
    uo_fired = int(dut.uo_out.value)
    assert (status_fired & GS_TRIG_FIRED) != 0, (
        f"Expected trig_fired=1 latched in GLOBAL_STATUS[12], got 0x{status_fired:04X}"
    )
    assert (uo_fired & UO_CORE0_ACTIVE) != 0, "CORE0_ACTIVE failed to stay high after EXT_TRIG pulse"
    assert (uo_fired & UO_CORE1_ACTIVE) != 0, "CORE1_ACTIVE failed to stay high after EXT_TRIG pulse"
    assert await drv.rd_csr(CSR_CAP_WPTR) == 2, f"Expected 2 simultaneous CAP records, got {await drv.rd_csr(CSR_CAP_WPTR)}"

    # Stop cap_en ONLY (keeping ext_trig_en=1) to inspect Capture SRAM AND confirm trig_fired stays 1
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | GC_CORE0_EN | GC_CORE1_EN)
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_TRIG_FIRED) != 0
    recs = decode_capture(await drv.rd_cap(2, start_addr=0x00), prescaler=1)
    assert [recs[0]["payload"], recs[1]["payload"]] == [0xA0, 0xB0], f"Unexpected CAP payloads: {recs}"
    assert recs[1]["dt_raw"] == 0, f"Core 0 and Core 1 did not fire simultaneously on trigger: {recs}"

    # 4. Clear mechanism A: writing ext_trig_en = 0 clears trig_fired
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)  # ext_trig_en = 0
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_TRIG_FIRED) == 0, (
        "Writing ext_trig_en=0 failed to clear trig_fired!"
    )

    # Re-arming with ext_trig_en = 1 must re-gate Core 0 until a new EXT_TRIG rising edge
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | GC_CORE0_EN | GC_CAP_EN)
    await drv.wait_cycles(15)
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_TRIG_FIRED) == 0
    assert (int(dut.uo_out.value) & UO_CORE0_ACTIVE) == 0

    set_ext_trig(dut, trig=1)
    await drv.wait_cycles(4)
    set_ext_trig(dut, trig=0)
    await drv.wait_cycles(15)
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_TRIG_FIRED) != 0
    assert (int(dut.uo_out.value) & UO_CORE0_ACTIVE) != 0

    # 5. Clear mechanism B: pulsing sw_rst_cores = 1 WHILE keeping ext_trig_en = 1 clears trig_fired
    #    and immediately re-gates core_run[0] back to 0!
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | GC_SW_RST | GC_CAP_CLR | GC_CORE0_EN | GC_CAP_EN)
    await drv.wait_cycles(15)
    status_after_swrst = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (status_after_swrst & GS_TRIG_FIRED) == 0, (
        f"sw_rst_cores (with ext_trig_en=1 held) failed to clear trig_fired! GLOBAL_STATUS=0x{status_after_swrst:04X}"
    )
    assert (int(dut.uo_out.value) & UO_CORE0_ACTIVE) == 0, (
        "Core 0 remained active after sw_rst_cores cleared trig_fired with ext_trig_en=1!"
    )
    assert await drv.rd_csr(CSR_CAP_WPTR) == 0

    # One more rising edge on EXT_TRIG releases Core 0 + Sniffer again
    set_ext_trig(dut, trig=1)
    await drv.wait_cycles(4)
    set_ext_trig(dut, trig=0)
    await drv.wait_cycles(15)
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_TRIG_FIRED) != 0
    assert (int(dut.uo_out.value) & UO_CORE0_ACTIVE) != 0
    assert await drv.rd_csr(CSR_CAP_WPTR) == 1


# ==============================================================================
# 6. sw_rst_cores vs core_en (1->0->1) FIFO Preservation & Architectural Reset
# ==============================================================================


@cocotb.test()
async def test_07_sw_rst_cores_vs_core_en_fifo_preservation(dut):
    """Verify toggling core_en 1->0->1 preserves TX/RX FIFOs while sw_rst_cores flushes all core state."""
    drv = await reset_dut(dut)

    # Part A: Single-word pull->push->halt program. Each core_en 0->1->0 cycle must consume
    #         EXACTLY 1 word from TX FIFO and append 1 word to RX FIFO without flushing either FIFO!
    one_word_prog = assemble("""
        PULL
        MOV ISR, OSR
        PUSH
    halt:
        JMP halt
    """)
    await drv.wr_prog(0, one_word_prog, start_addr=0x00)
    await drv.wr_prog(1, one_word_prog, start_addr=0x00)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)

    tx0_init = [0x1101, 0x1102, 0x1103, 0x1104]
    tx1_init = [0x2201, 0x2202, 0x2203, 0x2204]
    await drv.push_tx(0, tx0_init)
    await drv.push_tx(1, tx1_init)
    st = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (st & (GS_C0_TX_FULL | GS_C1_TX_FULL)) == (GS_C0_TX_FULL | GS_C1_TX_FULL)

    # Run #1: consumes word 0 (0x1101 / 0x2201) -> 3 words left in TX FIFO, 1 word in RX FIFO
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_CORE1_EN)
    await drv.wait_cycles(25)
    assert (await drv.rd_csr(CSR_C0_DBG) & 0xFF) == 0x03
    assert (await drv.rd_csr(CSR_C1_DBG) & 0xFF) == 0x03

    # Disable cores (core_en 1 -> 0 WITHOUT sw_rst_cores)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    await drv.wait_cycles(6)
    assert (int(dut.uo_out.value) & (UO_CORE0_ACTIVE | UO_CORE1_ACTIVE)) == 0
    # PC resets to pc_start=0 in IDLE
    assert (await drv.rd_csr(CSR_C0_DBG) & 0xFF) == 0x00
    assert (await drv.rd_csr(CSR_C1_DBG) & 0xFF) == 0x00

    # RX FIFO must still contain word 0
    st_mid = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (st_mid & GS_C0_RX_EMPTY) == 0, "Disabling core0_en flushed Core 0 RX FIFO!"
    assert (st_mid & GS_C1_RX_EMPTY) == 0, "Disabling core1_en flushed Core 1 RX FIFO!"
    assert (int(dut.uo_out.value) & (UO_C0_RX_VALID | UO_C1_RX_VALID)) == (UO_C0_RX_VALID | UO_C1_RX_VALID)
    assert (st_mid & (GS_C0_TX_FULL | GS_C1_TX_FULL)) == 0

    # Prove TX FIFO still has all 3 unconsumed words by pushing 1 more word -> tx_full MUST become 1!
    await drv.push_tx(0, 0x1105)
    await drv.push_tx(1, 0x2205)
    st_refull = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (st_refull & GS_C0_TX_FULL) != 0, "Core 0 TX FIFO lost entries across core0_en 1->0!"
    assert (st_refull & GS_C1_TX_FULL) != 0, "Core 1 TX FIFO lost entries across core1_en 1->0!"

    # Toggle core_en 0->1->0 three more times (total 4 words in RX FIFO: words 0..3; word 4 left in TX FIFO)
    for _ in range(3):
        await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_CORE1_EN)
        await drv.wait_cycles(25)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        await drv.wait_cycles(4)

    assert await drv.pop_rx(0, 4) == [0x1101, 0x1102, 0x1103, 0x1104]
    assert await drv.pop_rx(1, 4) == [0x2201, 0x2202, 0x2203, 0x2204]

    # Final toggle 0->1->0 drains the 5th word (0x1105 / 0x2205)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_CORE1_EN)
    await drv.wait_cycles(25)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    assert await drv.pop_rx(0, 1) == [0x1105]
    assert await drv.pop_rx(1, 1) == [0x2205]
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & (GS_C0_RX_EMPTY | GS_C1_RX_EMPTY)) == (
        GS_C0_RX_EMPTY | GS_C1_RX_EMPTY
    )

    # Part B: Dirty ALL architectural state on Core 0 & Core 1, then verify sw_rst_cores resets:
    #         PC, X, Y, OSR, ISR, timeout_flag, TX/RX FIFOs, pin router outputs/dirs, trig_fired, IRQ[3:0]
    #         while preserving CSRs (PIN_OWNER) and Sniffer CAP_WPTR!
    dirty_prog = assemble("""
        SET PINDIRS, 0x0F
        SET PINS, 0x0A
        SET X, 0x1D
        SET Y, 0x1B
        MOV OSR, ~NULL
        IN X, 4
        CAP 0x55
        WAIT_TO 1, PIN, 7, 1
        PUSH
    halt:
        JMP halt
    """)
    await drv.wr_prog(0, dirty_prog, start_addr=0x00)
    await drv.wr_prog(1, dirty_prog, start_addr=0x00)

    # Core 0 owns uio[3:0] (01_01_01_01 = 0x0055), Core 1 owns uio[7:4] (10_10_10_10 = 0xAA00)
    await drv.wr_csr(CSR_PIN_OWNER, 0xAA55)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)               # set_base=0 for Core 0
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0020)               # set_w = 4 pins (0b10 << 4)
    await drv.wr_csr(CSR_C1_PIN_CFG1, (4 << 3))             # set_base=4 for Core 1
    await drv.wr_csr(CSR_C1_PIN_CFG2, 0x0020)               # set_w = 4 pins (0b10 << 4)
    await drv.wr_csr(CSR_C0_TIMEOUT, 3)
    await drv.wr_csr(CSR_C1_TIMEOUT, 3)
    await drv.wr_csr(CSR_CAP_CTRL, 0x0000)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)

    dut.uio_in.value = 0x00  # keep uio_in[7]==0 so WAIT_TO 1, PIN, 7 times out!
    set_ext_trig(dut, trig=0)
    await drv.wr_csr(CSR_IRQ_CTRL, 0x000F)  # set all IRQ[3:0] = 0xF
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | GC_CORE0_EN | GC_CORE1_EN | GC_CAP_EN)
    await drv.wait_cycles(4)
    set_ext_trig(dut, trig=1)
    await drv.wait_cycles(4)
    set_ext_trig(dut, trig=0)
    await drv.wait_cycles(50)

    # Fill TX FIFOs while cores are STILL in RUN (halted at `halt: JMP halt`) so IDLE does not
    # prematurely clear `timeout_flag` (Section 4: IDLE sets `timeout_flag <= 1'b0`).
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | GC_CORE0_EN | GC_CORE1_EN)
    await drv.push_tx(0, [0xAAAA, 0xBBBB, 0xCCCC, 0xDDDD])
    await drv.push_tx(1, [0x1111, 0x2222, 0x3333, 0x4444])

    # Confirm everything (including timeout[1:0] == 2'b11) is dirty while running right before sw_rst_cores
    st_dirty = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (st_dirty & GS_C0_TX_FULL) != 0
    assert (st_dirty & GS_C1_TX_FULL) != 0
    assert (st_dirty & GS_C0_RX_EMPTY) == 0
    assert (st_dirty & GS_C1_RX_EMPTY) == 0
    assert (st_dirty & (GS_TIMEOUT0 | GS_TIMEOUT1)) == (GS_TIMEOUT0 | GS_TIMEOUT1), (
        f"Expected timeout[1:0]=2'b11 while cores halted in RUN after WAIT_TO timeout, got 0x{st_dirty:04X}"
    )
    assert ((st_dirty & GS_IRQ_MASK) >> GS_IRQ_SHIFT) == 0xF
    assert (st_dirty & GS_TRIG_FIRED) != 0
    assert int(dut.uio_oe.value) == 0xFF, f"Expected uio_oe=0xFF before sw_rst_cores, got 0x{int(dut.uio_oe.value):02X}"
    assert int(dut.uio_out.value) == 0xAA, f"Expected uio_out=0xAA before sw_rst_cores, got 0x{int(dut.uio_out.value):02X}"
    assert (await drv.rd_csr(CSR_C0_DBG) >> 8) == 0x1D
    assert (await drv.rd_csr(CSR_C1_DBG) >> 8) == 0x1D
    assert await drv.rd_csr(CSR_CAP_WPTR) == 2

    # Point pc_start to `halt` (PC=0x09) and pulse sw_rst_cores with ext_trig_en=0, core0_en=1, core1_en=1
    # first to prove sw_rst_cores clears timeout_flag even when cores stay running (RUN -> PREFETCH -> RUN)!
    # Wait: sw_rst_cores ALSO clears trig_fired, so pulsing `GC_EXT_TRIG_EN | GC_SW_RST` tests trig_fired
    # clearing at the exact same time. Let's test `GC_EXT_TRIG_EN | GC_SW_RST` first, then test running sw_rst!
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_EXT_TRIG_EN | GC_SW_RST)
    await drv.wait_cycles(6)

    # Verify every architectural & router state item is cleared while CAP_WPTR & PIN_OWNER remain!
    st_clean = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert st_clean == 0x000A, (
        f"Expected GLOBAL_STATUS=0x000A after sw_rst_cores (FIFOs flushed, timeout=0, irq=0, trig_fired=0), "
        f"got 0x{st_clean:04X}"
    )
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x0000
    assert await drv.rd_csr(CSR_C0_DBG) == 0x0000
    assert await drv.rd_csr(CSR_C1_DBG) == 0x0000
    assert int(dut.uio_oe.value) == 0x00, f"sw_rst_cores failed to clear uio_oe: got 0x{int(dut.uio_oe.value):02X}"
    assert int(dut.uio_out.value) == 0x00, f"sw_rst_cores failed to clear uio_out: got 0x{int(dut.uio_out.value):02X}"
    assert (int(dut.uo_out.value) & (UO_C0_RX_VALID | UO_C1_RX_VALID | UO_IRQ_DBG0 | UO_IRQ_DBG1)) == 0
    assert await drv.rd_csr(CSR_PIN_OWNER) == 0xAA55, "sw_rst_cores must not reset PIN_OWNER CSR"
    assert await drv.rd_csr(CSR_CAP_WPTR) == 2, "sw_rst_cores must not clear Sniffer CAP_WPTR"

    # Dump architectural registers [ISR, X, Y, OSR] from both cores to prove all 4 were cleared to 0x0000
    dump_regs_prog = assemble("""
        PUSH                ; pushes reset ISR (before any MOV)
        MOV ISR, X
        PUSH
        MOV ISR, Y
        PUSH
        MOV ISR, OSR
        PUSH
    halt:
        JMP halt
    """)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    await drv.wr_prog(0, dump_regs_prog, start_addr=0x00)
    await drv.wr_prog(1, dump_regs_prog, start_addr=0x00)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_CORE1_EN)
    await drv.wait_cycles(40)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    c0_regs = await drv.pop_rx(0, 4)
    c1_regs = await drv.pop_rx(1, 4)
    assert c0_regs == [0x0000, 0x0000, 0x0000, 0x0000], (
        f"Core 0 [ISR, X, Y, OSR] not cleared by sw_rst_cores: {[hex(x) for x in c0_regs]}"
    )
    assert c1_regs == [0x0000, 0x0000, 0x0000, 0x0000], (
        f"Core 1 [ISR, X, Y, OSR] not cleared by sw_rst_cores: {[hex(x) for x in c1_regs]}"
    )

    # Conversely, pulsing cap_clr clears CAP_WPTR without flushing preloaded TX FIFO words
    await drv.push_tx(0, [0x1111, 0x2222, 0x3333, 0x4444])
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_C0_TX_FULL) != 0
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CAP_CLR)
    assert await drv.rd_csr(CSR_CAP_WPTR) == 0, "cap_clr failed to clear CAP_WPTR"
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_C0_TX_FULL) != 0, "cap_clr unexpectedly flushed Core 0 TX FIFO!"

    # Also verify sw_rst_cores pulsed WHILE RUNNING (`RUN -> PREFETCH -> RUN`, never entering IDLE)
    # resets timeout_flag, X, pins, FIFOs, and restarts cleanly at `pc_start`!
    live_rst_prog = assemble("""
        WAIT_TO 1, PIN, 7, 1
        SET X, 0x1E
        SET PINDIRS, 1
        SET PINS, 1
    live_halt:
        JMP live_halt
    """)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST | GC_CAP_CLR)
    await drv.wr_prog(0, live_rst_prog, start_addr=0x00)
    await drv.wr_csr(CSR_PIN_OWNER, 0x0001)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0000)  # pc_start = 0x00
    await drv.wr_csr(CSR_C0_TIMEOUT, 2)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN)
    await drv.wait_cycles(30)
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_TIMEOUT0) != 0
    assert await drv.rd_csr(CSR_C0_DBG) == 0x1E04
    assert (int(dut.uio_out.value) & 0x01) == 1

    # Point pc_start to 0x04 (`live_halt`) so after running sw_rst_cores it immediately halts without re-timing-out
    await drv.wr_csr(CSR_C0_PIN_CFG2, (0x04 << 8))
    await drv.push_tx(0, 0xCAFE)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_SW_RST)
    await drv.wait_cycles(15)
    assert (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_TIMEOUT0) == 0, "Running sw_rst_cores failed to clear timeout_flag"
    assert await drv.rd_csr(CSR_C0_DBG) == 0x0004, (
        f"Expected C0_DBG=0x0004 (X=0, PC=pc_start=4) after running sw_rst_cores, got 0x{await drv.rd_csr(CSR_C0_DBG):04X}"
    )
    assert int(dut.uio_oe.value) == 0x00 and int(dut.uio_out.value) == 0x00
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)


# ==============================================================================
# 7. IRQ_CTRL Readback, Core Interaction & Set-Over-Clear Priority
# ==============================================================================


async def _spi_wr_csr_cycle_trace(
    dut,
    addr: int,
    val: int,
    *,
    pre_idle_clks: int = 0,
    trig_cyc: int | None = None,
    trig_uio: int = 0x01,
    half_period_clks: int = 6,
    cs_margin_clks: int = 4,
) -> list[int]:
    """Execute a cycle-counted `WR_CSR` frame, optionally driving `uio_in` at `trig_cyc`.

    Returns `uo6_trace[cyc]` (`IRQ_DBG[0]` = `uo_out[6]`) sampled after every system clock edge.
    """
    tx_bytes = [CMD_WR_CSR, addr & 0xFF, (val >> 8) & 0xFF, val & 0xFF]
    schedule: list[int] = []

    for _ in range(pre_idle_clks):
        schedule.append(pack_ui(sclk=0, mosi=0, cs_n=1))
    for _ in range(cs_margin_clks):
        schedule.append(pack_ui(sclk=0, mosi=0, cs_n=0))
    for b in tx_bytes:
        for bit_idx in range(7, -1, -1):
            m = (b >> bit_idx) & 1
            for _ in range(half_period_clks):
                schedule.append(pack_ui(sclk=0, mosi=m, cs_n=0))
            for _ in range(half_period_clks):
                schedule.append(pack_ui(sclk=1, mosi=m, cs_n=0))
    for _ in range(cs_margin_clks):
        schedule.append(pack_ui(sclk=0, mosi=0, cs_n=0))
    for _ in range(cs_margin_clks + 6):
        schedule.append(pack_ui(sclk=0, mosi=0, cs_n=1))

    uo6_trace: list[int] = []
    for cyc, ui_val in enumerate(schedule):
        if trig_cyc is not None and cyc == trig_cyc:
            dut.uio_in.value = trig_uio
        dut.ui_in.value = ui_val
        await ClockCycles(dut.clk, 1)
        uo6_trace.append((int(dut.uo_out.value) >> 6) & 1)

    return uo6_trace


@cocotb.test()
async def test_08_irq_ctrl_readback_and_set_over_clear_priority(dut):
    """Verify IRQ_CTRL W1S/W1C/readback, core IRQ_SET/IRQ_CLR, and simultaneous set-over-clear priority."""
    drv = await reset_dut(dut)

    # Part A: Host W1S, W1C, W0-noop, {12'b0, irq[3:0]} readback mask, GLOBAL_STATUS & IRQ_DBG mirrors
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0000)
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x0000

    running_mask = 0
    for bit in range(4):
        await drv.wr_csr(CSR_IRQ_CTRL, (1 << bit) | 0xFF00)  # upper [15:8] garbage must be ignored
        running_mask |= (1 << bit)
        rd_irq = await drv.rd_csr(CSR_IRQ_CTRL)
        st_irq = (await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_IRQ_MASK) >> GS_IRQ_SHIFT
        uo_dbg = (int(dut.uo_out.value) >> 6) & 0x3
        assert rd_irq == running_mask, f"IRQ_CTRL W1S bit {bit}: expected 0x{running_mask:04X}, got 0x{rd_irq:04X}"
        assert st_irq == running_mask, f"GLOBAL_STATUS[11:8] mismatch: expected 0x{running_mask:X}, got 0x{st_irq:X}"
        assert uo_dbg == (running_mask & 0x3), f"IRQ_DBG[1:0] mismatch: expected {running_mask & 0x3}, got {uo_dbg}"

    # Clear bits individually via W1C [7:4]
    for bit in (0, 2, 1, 3):
        await drv.wr_csr(CSR_IRQ_CTRL, 1 << (4 + bit))
        running_mask &= ~(1 << bit)
        assert await drv.rd_csr(CSR_IRQ_CTRL) == running_mask
        assert ((await drv.rd_csr(CSR_GLOBAL_STATUS) & GS_IRQ_MASK) >> GS_IRQ_SHIFT) == running_mask
        assert ((int(dut.uo_out.value) >> 6) & 0x3) == (running_mask & 0x3)

    # Part B: Host single-write W1S + W1C collision: `(irq & ~clr) | set`
    # 1) Start at 0x0, write set=0xF & clr=0xF (0x00FF) -> 0x000F
    await drv.wr_csr(CSR_IRQ_CTRL, 0x00FF)
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x000F, "Host W1S+W1C (0x00FF from 0x0): set must win -> 0x000F"

    # 2) Start at 0xF, write clr=0xF & set=0x5 (0x00F5) -> 0x0005
    await drv.wr_csr(CSR_IRQ_CTRL, 0x00F5)
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x0005, "Host W1S+W1C (0x00F5 from 0xF): set must win -> 0x0005"

    # 3) Start at 0xA, write clr=0x6 & set=0x3 (0x0063) -> (0xA & ~0x6) | 0x3 = 0xB
    await drv.wr_csr(CSR_IRQ_CTRL, 0x00FA)  # clear all + set 0xA -> 0xA
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x000A
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0063)
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x000B, "Host W1S+W1C (0x0063 from 0xA): expected 0x000B"
    await drv.wr_csr(CSR_IRQ_CTRL, 0x00F0)
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x0000

    # Part C: Core SET IRQ_SET / SET IRQ_CLR + WAIT IRQ interaction with Host IRQ_CTRL
    # Core 0 sets IRQ[0] & IRQ[3], waits for Host to set IRQ[2] and clear IRQ[0], then clears IRQ[2] & sets IRQ[1]
    handshake_prog = assemble("""
        SET IRQ_SET, 0
        SET IRQ_SET, 3
        WAIT 1, IRQ, 2
        WAIT 0, IRQ, 0
        SET IRQ_CLR, 2
        SET IRQ_SET, 1
    halt:
        JMP halt
    """)
    await drv.wr_prog(0, handshake_prog, start_addr=0x00)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN)
    await drv.wait_cycles(20)

    # Core 0 must have set IRQ[0] and IRQ[3] (0x9) and stalled at PC=2 waiting for IRQ[2]==1
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x0009
    assert (await drv.rd_csr(CSR_C0_DBG) & 0xFF) == 0x02

    # Host sets IRQ[2] (0x0004) -> Core 0 advances to PC=3 waiting for IRQ[0]==0
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0004)
    await drv.wait_cycles(10)
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x000D  # bits 3, 2, 0
    assert (await drv.rd_csr(CSR_C0_DBG) & 0xFF) == 0x03

    # Host clears IRQ[0] (0x0010) -> Core 0 unblocks, clears IRQ[2], sets IRQ[1], halts at PC=6 -> 0xA (bits 3, 1)
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0010)
    await drv.wait_cycles(15)
    assert (await drv.rd_csr(CSR_C0_DBG) & 0xFF) == 0x06
    assert await drv.rd_csr(CSR_IRQ_CTRL) == 0x000A

    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)

    # Part D: Simultaneous Core 0 vs Core 1 same-cycle SET + CLR collision across all 4 IRQ flags
    # Both cores start in phase lock (CLKDIV=2), executing opposing IRQ_SET / IRQ_CLR on the exact same cycle!
    c0_sim = assemble("""
        SET IRQ_SET, 0
        SET IRQ_CLR, 1
        SET IRQ_SET, 2
        SET IRQ_CLR, 3
    halt0:
        JMP halt0
    """)
    c1_sim = assemble("""
        SET IRQ_CLR, 0
        SET IRQ_SET, 1
        SET IRQ_CLR, 2
        SET IRQ_SET, 3
    halt1:
        JMP halt1
    """)
    await drv.wr_prog(0, c0_sim, start_addr=0x00)
    await drv.wr_prog(1, c1_sim, start_addr=0x00)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C1_CLKDIV, 2)

    for init_irq in (0x0, 0xF):
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)
        if init_irq:
            await drv.wr_csr(CSR_IRQ_CTRL, init_irq)
        await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN | GC_CORE1_EN)
        await drv.wait_cycles(30)
        got_irq = await drv.rd_csr(CSR_IRQ_CTRL)
        assert got_irq == 0x000F, (
            f"Simultaneous Core0+Core1 IRQ_SET/IRQ_CLR from init=0x{init_irq:X}: "
            f"expected 0x000F (set wins over clear on all 4 bits), got 0x{got_irq:04X}"
        )

    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)

    # Part E: Cycle-calibrated simultaneous Host WR_CSR(IRQ_CTRL) vs Core 0 SET IRQ_SET / IRQ_CLR
    # 1) Measure exact cycle index `k_host` within `_spi_wr_csr_cycle_trace` where Host W1S updates uo_out[6].
    trace_host = await _spi_wr_csr_cycle_trace(dut, CSR_IRQ_CTRL, 0x0001, pre_idle_clks=0)
    assert 1 in trace_host, "IRQ_DBG[0] never asserted during Host W1S calibration!"
    k_host_base = trace_host.index(1)
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0010)  # clear IRQ[0]

    # 2) Run Core 0 in a continuous triggerable loop (`CLKDIV=2`) so its divider phase stays fixed:
    #    On uio_in[0]==1 -> executes 1-shot `SET IRQ_SET, 0`, then waits for uio_in[0]==0.
    c0_set_loop = assemble("""
    loop:
        WAIT 1, PIN, 0
        SET IRQ_SET, 0
        WAIT 0, PIN, 0
        JMP loop
    """)
    await drv.wr_prog(0, c0_set_loop, start_addr=0x00)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    dut.uio_in.value = 0x00
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN)
    await drv.wait_cycles(20)

    # Calibrate Core 0 trigger-to-uo_out[6] latency for an even cycle inside a dummy trace
    # (Notice `_spi_wr_csr_cycle_trace` to unmapped CSR 0xFF performs no IRQ write while advancing identically!)
    cal_trig = 10
    trace_core_cal = await _spi_wr_csr_cycle_trace(dut, 0xFF, 0x0000, pre_idle_clks=0, trig_cyc=cal_trig)
    assert 1 in trace_core_cal, "IRQ_DBG[0] never asserted during Core 0 calibration!"
    k_core_cal = trace_core_cal.index(1)
    dut.uio_in.value = 0x00
    await drv.wait_cycles(10)
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0010)
    await drv.wait_cycles(4)

    # Note: `_spi_wr_csr_cycle_trace` with `pre_idle_clks=p` has total length `404 + p`.
    # Ensure we know Core 0's active tick parity right before launching the collision trace!
    # Re-verify parity by testing `pre_idle_clks` in {0, 1} so `k_host = k_host_base + pre_idle`
    # matches Core 0's `SET` commit cycle!
    # Even better: measure `k_core` at `trig_cyc = 20` right now, then keep every subsequent helper call an
    # EVEN number of clock cycles so Core 0's `CLKDIV=2` phase never flips!
    dut.uio_in.value = 0x00
    trace_p = await _spi_wr_csr_cycle_trace(dut, 0xFF, 0x0000, pre_idle_clks=0, trig_cyc=20)
    k_core_20 = trace_p.index(1)
    core_lat = k_core_20 - 20  # exact cycles from driving uio_in[0]=1 (at parity of cyc=20) to uo6==1

    # Clean up using ONLY even cycle counts (`_spi_wr_csr_cycle_trace` with pre_idle_clks=0 is 404 clks = EVEN!)
    dut.uio_in.value = 0x00
    await drv.wait_cycles(10)  # 10 = even
    await _spi_wr_csr_cycle_trace(dut, CSR_IRQ_CTRL, 0x0010, pre_idle_clks=0)  # 404 = even

    # Align `k_host = k_host_base + pre_idle` so `(k_host - core_lat)` has the SAME parity as `20` (even)!
    pre_idle = 0 if ((k_host_base - core_lat) % 2 == 0) else 1
    k_host = k_host_base + pre_idle
    exact_trig = k_host - core_lat

    # Sanity proof 1: Fire Core 0 `SET IRQ_SET, 0` 2 clocks EARLY (`exact_trig - 2`), while Host sends W1C `0x0010`.
    # Core sets IRQ[0]=1 at `k_host - 2`, then Host W1C clears IRQ[0]=0 at `k_host` -> final IRQ[0] MUST be 0!
    tr_early = await _spi_wr_csr_cycle_trace(
        dut, CSR_IRQ_CTRL, 0x0010, pre_idle_clks=pre_idle, trig_cyc=exact_trig - 2
    )
    if pre_idle % 2 == 1:
        await drv.wait_cycles(1)  # restore even alignment
    dut.uio_in.value = 0x00
    await drv.wait_cycles(10)
    assert tr_early[k_host - 2] == 1 and tr_early[-1] == 0, (
        f"Calibration check failed: expected early Core SET at {k_host-2} cleared by Host W1C at {k_host}"
    )

    # Collision Test E1: Host W1C `IRQ[0]` (0x0010) + Core 0 `SET IRQ_SET, 0` on the EXACT SAME posedge clk!
    tr_hit1 = await _spi_wr_csr_cycle_trace(
        dut, CSR_IRQ_CTRL, 0x0010, pre_idle_clks=pre_idle, trig_cyc=exact_trig
    )
    if pre_idle % 2 == 1:
        await drv.wait_cycles(1)
    dut.uio_in.value = 0x00
    await drv.wait_cycles(10)
    irq_e1 = await drv.rd_csr(CSR_IRQ_CTRL)
    assert (irq_e1 & 0x1) == 1 and tr_hit1[k_host] == 1 and tr_hit1[-1] == 1, (
        f"Same-cycle Host W1C + Core IRQ_SET failed set-over-clear priority: IRQ_CTRL=0x{irq_e1:04X}"
    )

    # Collision Test E2: Host W1S `IRQ[0]` (0x0001) + Core 0 `SET IRQ_CLR, 0` on the EXACT SAME posedge clk!
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    c0_clr_loop = assemble("""
    loop:
        WAIT 1, PIN, 0
        SET IRQ_CLR, 0
        WAIT 0, PIN, 0
        JMP loop
    """)
    await drv.wr_prog(0, c0_clr_loop, start_addr=0x00)
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_SW_RST)
    await drv.wr_csr(CSR_IRQ_CTRL, 0x0001)  # set IRQ[0]=1 to calibrate exact 1->0 clear latency
    await drv.wr_csr(CSR_GLOBAL_CTRL, GC_CORE0_EN)
    await drv.wait_cycles(20)

    tr_clr_cal = await _spi_wr_csr_cycle_trace(dut, 0xFF, 0x0000, pre_idle_clks=0, trig_cyc=20)
    assert 0 in tr_clr_cal[20:], "IRQ_DBG[0] never cleared during Core 0 IRQ_CLR calibration!"
    k_clr_20 = 20 + tr_clr_cal[20:].index(0)
    clr_lat = k_clr_20 - 20

    dut.uio_in.value = 0x00
    await drv.wait_cycles(10)
    # IRQ[0] is now 0. Align Host W1S (0x0001) at `k_host2` with Core 0 `SET IRQ_CLR, 0`!
    pre_idle2 = 0 if ((k_host_base - clr_lat) % 2 == 0) else 1
    k_host2 = k_host_base + pre_idle2
    exact_trig2 = k_host2 - clr_lat

    tr_hit2 = await _spi_wr_csr_cycle_trace(
        dut, CSR_IRQ_CTRL, 0x0001, pre_idle_clks=pre_idle2, trig_cyc=exact_trig2
    )
    dut.uio_in.value = 0x00
    await drv.wait_cycles(10)
    irq_e2 = await drv.rd_csr(CSR_IRQ_CTRL)
    assert (irq_e2 & 0x1) == 1 and tr_hit2[k_host2] == 1 and tr_hit2[-1] == 1, (
        f"Same-cycle Host W1S + Core IRQ_CLR failed set-over-clear priority: IRQ_CTRL=0x{irq_e2:04X}"
    )
