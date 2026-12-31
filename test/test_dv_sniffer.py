# SPDX-License-Identifier: Apache-2.0
"""Blind Design Verification (DV) test suite for SISTER v1.2.2 Passive Sniffer (`sister_sniffer`).

Verifies `tt_um_sister` strictly against `docs/architecture.md` v1.2.2:
1. Masked edge capture (`cap_mask[7:0]`, full 8-bit `uio_in[7:0]` payload) & zero spurious
   cycle-0 edge record when `cap_en` starts on an already idle-high bus (`0xFF`).
2. Cycle-exact 3-way (`Core0 CAP + Core1 CAP + Edge`) and 2-way simultaneous collisions across
   the `uio_in` 2-FF synchronizer vs. Core `CAP` (+1 clk) pipeline, asserting strict priority
   `Core0 CAP -> Core1 CAP -> Edge` and `dt_raw == 0` on latched losers.
3. Pending-latch overflow (`cap_ovf`) when a source re-fires while its 1-deep latch is occupied,
   and post-collision timestamp continuity across drained pending latches.
4. `cap_wptr > 0` timestamp-wrap gate (no pre-trigger `TAG=0xFF` idle flood), `cap_wrap_en=0`
   7-bit saturation, and exact `dt_cycles` / `t_cycles` reconstruction via `sw.log_analyzer.decode_capture`.
5. All 4 `CAP_CTRL[9:8]` prescalers (`/1, /8, /64, /512`).
6. Linear stop-when-full at `CAP_WPTR == 256` (`cap_full`, `cap_ovf`, `CAP_ALERT` on `uo_out[3]`),
   `cap_wrap_en=1` behavior at full capacity, and `cap_clr` self-clearing reset semantics.
"""

import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

import cocotb
from cocotb.clock import Clock

from sw.assembler import assemble
from sw.host_driver import (
    CSR_C0_CLKDIV,
    CSR_C0_PIN_CFG1,
    CSR_C0_PIN_CFG2,
    CSR_C1_CLKDIV,
    CSR_C1_PIN_CFG1,
    CSR_C1_PIN_CFG2,
    CSR_CAP_CTRL,
    CSR_CAP_WPTR,
    CSR_GLOBAL_CTRL,
    CSR_GLOBAL_STATUS,
    CSR_PIN_OWNER,
    SisterHostDriver,
    pack_ui,
)
from sw.log_analyzer import decode_capture, decode_record, prescaler_from_code

# GLOBAL_CTRL bit masks (Section 7, 0x00)
CTRL_CORE0_EN = 1 << 0
CTRL_CORE1_EN = 1 << 1
CTRL_CAP_EN = 1 << 2
CTRL_SW_RST_CORES = 1 << 3
CTRL_CAP_CLR = 1 << 4
CTRL_EXT_TRIG_EN = 1 << 5

# GLOBAL_STATUS bit masks (Section 7, 0x01)
STAT_CAP_FULL = 1 << 4
STAT_CAP_OVF = 1 << 5
STAT_TRIG_FIRED = 1 << 12

# uo_out bit masks (Section 3)
UO_CORE0_ACTIVE = 1 << 1
UO_CORE1_ACTIVE = 1 << 2
UO_CAP_ALERT = 1 << 3


def make_cap_ctrl(mask: int = 0x00, presc_code: int = 0, wrap_en: int = 0) -> int:
    """Build 16-bit `CAP_CTRL` CSR word (`[7:0]=mask, [9:8]=prescaler, [10]=wrap_en`)."""
    return (mask & 0xFF) | ((presc_code & 0x3) << 8) | ((wrap_en & 0x1) << 10)


async def reset_dut(dut, drv: SisterHostDriver, initial_uio: int = 0x00) -> None:
    """Start 60 MHz clock and apply chip-wide asynchronous reset `rst_n`."""
    clock = Clock(dut.clk, 16666, unit="ps")  # ~60 MHz (16.666 ns)
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    dut.uio_in.value = initial_uio & 0xFF
    dut.rst_n.value = 0
    await drv.wait_cycles(10)
    dut.rst_n.value = 1
    await drv.wait_cycles(8)


@cocotb.test()
async def test_sniffer_idle_high_no_spurious_cycle0_edge(dut):
    """Verify NO spurious cycle-0 edge record when `cap_en` starts with `uio_in` already idle-high."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0x00)

    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)

    # Case A: Reset had uio_in=0x00; pull uio_in idle-high (0xFF, e.g. UART/I2C idle) BEFORE cap_en.
    dut.uio_in.value = 0xFF
    await drv.wait_cycles(10)  # Ensure 0xFF settles completely through 2-FF uio_in synchronizer

    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(40)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr_a = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr_a == 0, (
        f"Spurious cycle-0 edge record emitted when starting cap_en=1 on steady idle-high 0xFF "
        f"(without prior cap_clr): expected CAP_WPTR=0, got {wptr_a}"
    )

    # Case B: With explicit cap_clr pulse while uio_in=0xFF, then cap_en=1.
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(40)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr_b = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr_b == 0, (
        f"Spurious cycle-0 edge record emitted after cap_clr + cap_en=1 on idle-high 0xFF: "
        f"expected CAP_WPTR=0, got {wptr_b}"
    )

    # Case C: Armed via EXT_TRIG while uio_in=0xA5 is steady; fire EXT_TRIG without bus edges.
    dut.uio_in.value = 0xA5
    await drv.wait_cycles(10)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_EXT_TRIG_EN | CTRL_CAP_EN)
    await drv.wait_cycles(10)
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=1)
    await drv.wait_cycles(30)
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr_c = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr_c == 0, (
        f"Spurious cycle-0 edge record emitted on EXT_TRIG start with steady uio_in=0xA5: "
        f"expected CAP_WPTR=0, got {wptr_c}"
    )

    # Case D: Verify transitions and Core CAP pulses while cap_en==0 never leak into SRAM later.
    prog_cap = assemble("CAP 0x77\nhalt:\nJMP halt")
    await drv.wr_prog(0, prog_cap)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CORE0_EN)  # cap_en == 0!
    dut.uio_in.value = 0x00
    await drv.wait_cycles(8)
    dut.uio_in.value = 0xFF
    await drv.wait_cycles(12)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)  # stop Core 0 while uio_in stays 0xFF

    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(20)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr_d = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr_d == 0, (
        f"Stale pre-enable event leaked into Capture SRAM after cap_en asserted: "
        f"expected CAP_WPTR=0, got {wptr_d}"
    )


@cocotb.test()
async def test_sniffer_masked_edge_capture(dut):
    """Verify `cap_mask[7:0]` selective triggering and full 8-bit `uio_in[7:0]` payload capture."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0x00)
    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)

    # 1. cap_mask = 0x00 must ignore all bus transitions.
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0x00, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    for val in (0xFF, 0x55, 0xAA, 0x0F, 0xF0, 0x00):
        dut.uio_in.value = val
        await drv.wait_cycles(6)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    wptr_zero = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr_zero == 0, f"Expected CAP_WPTR=0 with cap_mask=0x00, got {wptr_zero}"

    # 2. Selective mask: cap_mask = 0x12 (bits 4 and 1 enabled; bits 7,6,5,3,2,0 masked out).
    dut.uio_in.value = 0xA1  # bit4=0, bit1=0
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0x12, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(6)

    # Toggle only unmasked bits [7,6,5,3,2,0] while keeping bit4=0, bit1=0 -> NO capture
    for unmasked_val in (0xE1, 0xAD, 0x6C, 0x00, 0xED):
        assert (unmasked_val & 0x12) == 0x00
        dut.uio_in.value = unmasked_val
        await drv.wait_cycles(6)

    # Rising edge on bit 1 (0 -> 1) alongside unmasked bits = 0xC7 (0b1100_0111) -> CAPTURE #0
    dut.uio_in.value = 0xC7
    await drv.wait_cycles(8)

    # Toggle unmasked bits while keeping bit4=0, bit1=1 -> NO capture
    for unmasked_val in (0x02, 0xEA, 0x22):
        assert (unmasked_val & 0x12) == 0x02
        dut.uio_in.value = unmasked_val
        await drv.wait_cycles(6)

    # Rising edge on bit 4 (0 -> 1), bit 1 stays 1: 0x3A (0b0011_1010) -> CAPTURE #1
    dut.uio_in.value = 0x3A
    await drv.wait_cycles(8)

    # Falling edge on bit 1 (1 -> 0), bit 4 stays 1: 0x94 (0b1001_0100) -> CAPTURE #2
    dut.uio_in.value = 0x94
    await drv.wait_cycles(8)

    # Simultaneous bit 4 falling (1 -> 0) and bit 1 rising (0 -> 1): 0x82 -> CAPTURE #3
    dut.uio_in.value = 0x82
    await drv.wait_cycles(8)

    # One-cycle pulse on bit 4 (0x82 -> 0x92 for 1 clk -> 0x82) -> CAPTURE #4 (0x92) & #5 (0x82)
    dut.uio_in.value = 0x92
    await drv.wait_cycles(1)
    dut.uio_in.value = 0x82
    await drv.wait_cycles(8)

    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    expected_payloads = [0xC7, 0x3A, 0x94, 0x82, 0x92, 0x82]
    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr == len(expected_payloads), (
        f"Expected CAP_WPTR={len(expected_payloads)} for selective mask=0x12, got {wptr}"
    )

    words = await drv.rd_cap(wptr)
    events = decode_capture(words, prescaler=1)
    for idx, (ev, exp_p) in enumerate(zip(events, expected_payloads)):
        assert ev["type"] == 0 and ev["kind"] == "edge", f"Record {idx} expected edge, got {ev}"
        assert ev["payload"] == exp_p, (
            f"Record {idx} full 8-bit payload mismatch: expected 0x{exp_p:02X}, "
            f"got 0x{ev['payload']:02X}"
        )

    # 3. Per-bit walk across all 8 bits (0..7) verifying every single bit masks independently.
    for bit in range(8):
        mask = 1 << bit
        other = (~mask) & 0xFF
        dut.uio_in.value = 0x00
        await drv.wait_cycles(6)
        await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=mask, presc_code=0, wrap_en=0))
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
        await drv.wait_cycles(4)

        # Flip all 7 unmasked bits -> ignored
        dut.uio_in.value = other
        await drv.wait_cycles(5)
        # Rising edge on target bit (with unmasked bits high -> 0xFF)
        dut.uio_in.value = 0xFF
        await drv.wait_cycles(5)
        # Flip unmasked bits low while keeping target bit high -> ignored
        dut.uio_in.value = mask
        await drv.wait_cycles(5)
        # Falling edge on target bit (with pattern 0x55 & other)
        fall_val = 0x55 & other
        dut.uio_in.value = fall_val
        await drv.wait_cycles(6)

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        bwptr = await drv.rd_csr(CSR_CAP_WPTR)
        assert bwptr == 2, f"Bit {bit} (mask=0x{mask:02X}): expected 2 edges, got CAP_WPTR={bwptr}"
        bwords = await drv.rd_cap(2)
        r0, r1 = decode_record(bwords[0]), decode_record(bwords[1])
        assert r0["type"] == 0 and r0["payload"] == 0xFF, f"Bit {bit} rise mismatch: {r0}"
        assert r1["type"] == 0 and r1["payload"] == fall_val, f"Bit {bit} fall mismatch: {r1}"


@cocotb.test()
async def test_sniffer_collision_alignment_and_3way_priority(dut):
    """Align Core0 CAP + Core1 CAP + external uio_in edge to the exact same clk edge and verify arbiter."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0x00)

    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0000)
    await drv.wr_csr(CSR_C1_CLKDIV, 2)
    await drv.wr_csr(CSR_C1_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C1_PIN_CFG2, 0x0000)

    await drv.wr_prog(0, assemble("CAP 0xC0\nhalt:\nJMP halt"))
    await drv.wr_prog(1, assemble("CAP 0xC1\nhalt:\nJMP halt"))

    # Spec v1.2.2 pipeline alignment analysis from EXT_TRIG (ui_in[3] rising edge before E_0):
    #   Core CAP path:
    #     E_0, E_1 : EXT_TRIG 2-FF synchronizer (2 clks)
    #     E_2      : trig_fired <= 1 latches rising edge -> core_run=1, cap_run=1
    #     E_3      : Core IDLE -> PREFETCH (1 sys clk)
    #     E_4      : Core PREFETCH -> RUN (MEM[0] latched on SRAM A_DOUT)
    #     E_5      : Core RUN 1st cycle tick_en=1 executes CAP -> registers 1-cycle CAP pulse (+1 clk)
    #     [E_5,E_6): Core CAP pulse arrives at sister_sniffer (clocked at E_6)
    #   External uio_in path:
    #     Driven between E_3 and E_4 (+4 clks after EXT_TRIG):
    #     E_4      : uio_in 1st sync FF
    #     E_5      : uio_in 2nd sync FF (+2 clks)
    #     [E_5,E_6): (uio_in_sync ^ uio_prev) arrives at sister_sniffer (clocked at E_6)
    EDGE_OFFSET_CLKS = 4

    async def measure_standalone(ctrl_mask: int, drive_edge: bool) -> dict:
        dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
        dut.uio_in.value = 0x00
        await drv.wait_cycles(8)
        cap_mask = 0xFF if drive_edge else 0x00
        await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=cap_mask, presc_code=0, wrap_en=0))
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_EXT_TRIG_EN | CTRL_CAP_EN | ctrl_mask)
        await drv.wait_cycles(6)

        dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=1)
        await drv.wait_cycles(EDGE_OFFSET_CLKS)
        if drive_edge:
            dut.uio_in.value = 0x5A
        await drv.wait_cycles(16)

        dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        assert wptr == 1, f"Expected standalone CAP_WPTR=1, got {wptr}"
        words = await drv.rd_cap(1)
        return decode_record(words[0])

    rec_c0 = await measure_standalone(CTRL_CORE0_EN, drive_edge=False)
    rec_c1 = await measure_standalone(CTRL_CORE1_EN, drive_edge=False)
    rec_ed = await measure_standalone(0, drive_edge=True)

    dut._log.info(
        f"Standalone timestamps from EXT_TRIG: Core0={rec_c0}, Core1={rec_c1}, Edge={rec_ed}"
    )
    assert rec_c0["type"] == 1 and rec_c0["payload"] == 0xC0
    assert rec_c1["type"] == 1 and rec_c1["payload"] == 0xC1
    assert rec_ed["type"] == 0 and rec_ed["payload"] == 0x5A
    assert rec_c0["dt_raw"] == rec_c1["dt_raw"] == rec_ed["dt_raw"], (
        f"Standalone arrival cycle mismatch from EXT_TRIG: Core0 dt={rec_c0['dt_raw']}, "
        f"Core1 dt={rec_c1['dt_raw']}, Edge(+{EDGE_OFFSET_CLKS} clk) dt={rec_ed['dt_raw']}"
    )
    expected_dt0 = rec_c0["dt_raw"]

    # Fire ALL 3 simultaneously on the exact same 60 MHz clock edge!
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    dut.uio_in.value = 0x00
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(
        CSR_GLOBAL_CTRL,
        CTRL_EXT_TRIG_EN | CTRL_CAP_EN | CTRL_CORE0_EN | CTRL_CORE1_EN,
    )
    await drv.wait_cycles(6)

    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=1)
    await drv.wait_cycles(EDGE_OFFSET_CLKS)
    dut.uio_in.value = 0x5A
    await drv.wait_cycles(20)

    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    status = await drv.rd_csr(CSR_GLOBAL_STATUS)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr == 3, f"3-way simultaneous collision: expected CAP_WPTR=3, got {wptr}"
    assert (status & STAT_CAP_OVF) == 0, (
        f"3-way single collision must not set cap_ovf (1-deep latches absorb losers), "
        f"got GLOBAL_STATUS=0x{status:04X}"
    )

    raw_words = await drv.rd_cap(3)
    recs = [decode_record(w) for w in raw_words]
    dut._log.info(f"3-way collision records: {recs}")

    # (a) Exact priority order: Core0 CAP -> Core1 CAP -> Edge
    assert recs[0]["type"] == 1 and recs[0]["payload"] == 0xC0, (
        f"3-way collision slot 0 must be Core0 CAP (0xC0), got {recs[0]}"
    )
    assert recs[1]["type"] == 1 and recs[1]["payload"] == 0xC1, (
        f"3-way collision slot 1 must be Core1 CAP (0xC1), got {recs[1]}"
    )
    assert recs[2]["type"] == 0 and recs[2]["payload"] == 0x5A, (
        f"3-way collision slot 2 must be Edge (0x5A), got {recs[2]}"
    )

    # (b) Winner gets dt_raw == expected_dt0; BOTH 2nd and 3rd records MUST have dt_raw == 0!
    assert recs[0]["dt_raw"] == expected_dt0, (
        f"3-way collision winner dt_raw mismatch: expected {expected_dt0}, got {recs[0]['dt_raw']}"
    )
    assert recs[1]["dt_raw"] == 0, (
        f"3-way collision 2nd record (Core1 CAP) MUST have dt_raw==0, got {recs[1]['dt_raw']}"
    )
    assert recs[2]["dt_raw"] == 0, (
        f"3-way collision 3rd record (Edge) MUST have dt_raw==0, got {recs[2]['dt_raw']}"
    )

    decoded = decode_capture(raw_words, prescaler=1)
    assert decoded[0]["t_cycles"] == decoded[1]["t_cycles"] == decoded[2]["t_cycles"], (
        f"Simultaneous 3-way collision events must reconstruct to identical t_cycles: {decoded}"
    )


@cocotb.test()
async def test_sniffer_2way_collisions(dut):
    """Verify all three 2-way simultaneous collisions (`Core0+Core1`, `Core0+Edge`, `Core1+Edge`)."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0x00)

    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0000)
    await drv.wr_csr(CSR_C1_CLKDIV, 2)
    await drv.wr_csr(CSR_C1_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C1_PIN_CFG2, 0x0000)

    await drv.wr_prog(0, assemble("CAP 0xA0\nhalt:\nJMP halt"))
    await drv.wr_prog(1, assemble("CAP 0xB1\nhalt:\nJMP halt"))

    EDGE_OFFSET_CLKS = 4

    async def run_2way(core_ctrl: int, edge_val: int | None) -> list[dict]:
        dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
        dut.uio_in.value = 0x00
        await drv.wait_cycles(8)
        mask = 0xFF if edge_val is not None else 0x00
        await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=mask, presc_code=0, wrap_en=0))
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
        await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_EXT_TRIG_EN | CTRL_CAP_EN | core_ctrl)
        await drv.wait_cycles(6)

        dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=1)
        await drv.wait_cycles(EDGE_OFFSET_CLKS)
        if edge_val is not None:
            dut.uio_in.value = edge_val
        await drv.wait_cycles(16)

        dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
        status = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status & STAT_CAP_OVF) == 0, f"Unexpected cap_ovf in 2-way collision: 0x{status:04X}"
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        assert wptr == 2, f"Expected CAP_WPTR=2 for 2-way collision, got {wptr}"
        return [decode_record(w) for w in await drv.rd_cap(2)]

    # 1. Core0 CAP + Core1 CAP
    r_c0_c1 = await run_2way(CTRL_CORE0_EN | CTRL_CORE1_EN, edge_val=None)
    assert r_c0_c1[0]["type"] == 1 and r_c0_c1[0]["payload"] == 0xA0 and r_c0_c1[0]["dt_raw"] > 0
    assert r_c0_c1[1]["type"] == 1 and r_c0_c1[1]["payload"] == 0xB1 and r_c0_c1[1]["dt_raw"] == 0, (
        f"Core0+Core1 2-way collision failed: {r_c0_c1}"
    )

    # 2. Core0 CAP + Edge
    r_c0_ed = await run_2way(CTRL_CORE0_EN, edge_val=0x96)
    assert r_c0_ed[0]["type"] == 1 and r_c0_ed[0]["payload"] == 0xA0 and r_c0_ed[0]["dt_raw"] > 0
    assert r_c0_ed[1]["type"] == 0 and r_c0_ed[1]["payload"] == 0x96 and r_c0_ed[1]["dt_raw"] == 0, (
        f"Core0+Edge 2-way collision failed: {r_c0_ed}"
    )

    # 3. Core1 CAP + Edge
    r_c1_ed = await run_2way(CTRL_CORE1_EN, edge_val=0x69)
    assert r_c1_ed[0]["type"] == 1 and r_c1_ed[0]["payload"] == 0xB1 and r_c1_ed[0]["dt_raw"] > 0
    assert r_c1_ed[1]["type"] == 0 and r_c1_ed[1]["payload"] == 0x69 and r_c1_ed[1]["dt_raw"] == 0, (
        f"Core1+Edge 2-way collision failed: {r_c1_ed}"
    )


@cocotb.test()
async def test_sniffer_post_collision_timestamp_continuity(dut):
    """Verify wall-clock `t_cycles` spacing across consecutive 3-way collisions (Section 6)."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0x00)

    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0000)
    await drv.wr_csr(CSR_C1_CLKDIV, 2)
    await drv.wr_csr(CSR_C1_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C1_PIN_CFG2, 0x0000)

    # CAP (1 tick = 2 clks) + NOP [2] (3 ticks = 6 clks) -> 2nd CAP fires exactly 8 sys clks later.
    await drv.wr_prog(0, assemble("CAP 0x10\nNOP [2]\nCAP 0x20\nhalt:\nJMP halt"))
    await drv.wr_prog(1, assemble("CAP 0x11\nNOP [2]\nCAP 0x21\nhalt:\nJMP halt"))

    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    dut.uio_in.value = 0x00
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(
        CSR_GLOBAL_CTRL,
        CTRL_EXT_TRIG_EN | CTRL_CAP_EN | CTRL_CORE0_EN | CTRL_CORE1_EN,
    )
    await drv.wait_cycles(6)

    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=1)
    await drv.wait_cycles(4)
    dut.uio_in.value = 0x55  # 1st 3-way collision at cycle T
    await drv.wait_cycles(8)
    dut.uio_in.value = 0xAA  # 2nd 3-way collision at cycle T+8 (+8 sys clks)
    await drv.wait_cycles(20)

    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    status = await drv.rd_csr(CSR_GLOBAL_STATUS)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr == 6, f"Expected CAP_WPTR=6 for two 3-way collisions, got {wptr}"
    assert (status & STAT_CAP_OVF) == 0, f"Expected cap_ovf=0 across drained bursts: 0x{status:04X}"
    burst_words = await drv.rd_cap(6)
    burst_evs = decode_capture(burst_words, prescaler=1)
    exp_seq = [(1, 0x10), (1, 0x11), (0, 0x55), (1, 0x20), (1, 0x21), (0, 0xAA)]
    for i, ((et, ep), ev) in enumerate(zip(exp_seq, burst_evs)):
        assert ev["type"] == et and ev["payload"] == ep, f"Burst[{i}] mismatch: {ev}"
    assert burst_evs[1]["dt_raw"] == 0 and burst_evs[2]["dt_raw"] == 0
    assert burst_evs[4]["dt_raw"] == 0 and burst_evs[5]["dt_raw"] == 0

    # Per Section 6: winner on cycle T resets dt to 0; losers drain on T+1 and T+2 with dt_sat=0.
    # Therefore an event at cycle T+8 must record dt_raw=8 so reconstructed t_cycles increases by 8.
    got_delta = burst_evs[3]["t_cycles"] - burst_evs[0]["t_cycles"]
    assert got_delta == 8, (
        f"Post-collision timestamp drift: 2nd 3-way collision occurred 8 clk cycles after 1st, "
        f"expected reconstructed delta t_cycles=8 (dt_raw=8), got delta={got_delta} "
        f"(dt_raw={burst_evs[3]['dt_raw']})"
    )


@cocotb.test()
async def test_sniffer_pending_latch_overflow(dut):
    """Verify sticky `cap_ovf` & `CAP_ALERT` when Edge re-fires on T+1 while its latch is occupied."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0x00)

    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)
    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0000)
    await drv.wr_csr(CSR_C1_CLKDIV, 2)
    await drv.wr_csr(CSR_C1_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C1_PIN_CFG2, 0x0000)

    await drv.wr_prog(0, assemble("CAP 0xD0\nhalt:\nJMP halt"))
    await drv.wr_prog(1, assemble("CAP 0xD1\nhalt:\nJMP halt"))

    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(
        CSR_GLOBAL_CTRL,
        CTRL_EXT_TRIG_EN | CTRL_CAP_EN | CTRL_CORE0_EN | CTRL_CORE1_EN,
    )
    await drv.wait_cycles(6)

    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=1)
    await drv.wait_cycles(4)
    dut.uio_in.value = 0x0F  # Edge 1 at cycle T (latched in Priority-2 pending latch)
    await drv.wait_cycles(1)
    dut.uio_in.value = 0xF0  # Edge 2 at cycle T+1 while Priority-1 drains & Priority-2 is occupied!
    await drv.wait_cycles(16)

    uo_alert = (int(dut.uo_out.value) & UO_CAP_ALERT) != 0
    status = await drv.rd_csr(CSR_GLOBAL_STATUS)
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    wptr = await drv.rd_csr(CSR_CAP_WPTR)

    assert (status & STAT_CAP_FULL) == 0 and wptr < 256, (
        f"Expected cap_full=0 (wptr={wptr}), got status=0x{status:04X}"
    )
    assert (status & STAT_CAP_OVF) != 0, (
        f"Expected sticky cap_ovf=1 when Edge fired on T+1 while Edge pending latch was occupied "
        f"(Section 6), got GLOBAL_STATUS=0x{status:04X}, wptr={wptr}"
    )
    assert uo_alert, (
        f"Expected CAP_ALERT (uo_out[3]) == 1 when cap_ovf==1 (Section 3: High when cap_full OR cap_ovf), "
        f"got uo_out=0x{int(dut.uo_out.value):02X}"
    )

    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wait_cycles(4)
    status_clr = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (status_clr & STAT_CAP_OVF) == 0, f"cap_clr failed to clear cap_ovf: 0x{status_clr:04X}"
    assert (int(dut.uo_out.value) & UO_CAP_ALERT) == 0, "cap_clr failed to clear CAP_ALERT (uo_out[3])"


@cocotb.test()
async def test_sniffer_wrap_gate_no_idle_flood_and_saturation(dut):
    """Verify `cap_wptr > 0` wrap gate prevents pre-trigger `0xFF` flood, and `cap_wrap_en=0` saturates."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0xFF)
    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)

    # 1. With cap_en=1, cap_wrap_en=1, prescaler=/1, and cap_wptr==0, wait 600 cycles (>4*127).
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(600)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr_idle = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr_idle == 0, (
        f"Pre-event idle flooded Capture SRAM while cap_wptr==0 and cap_wrap_en==1: "
        f"expected CAP_WPTR=0, got {wptr_idle}"
    )

    # 2. 400 idle cycles while cap_wptr==0 -> Edge 1 -> 300 idle cycles while cap_wptr>0 -> Edge 2:
    #    Verify ZERO wrap markers precede Edge 1, and TAG=0xFF wrap markers ARE emitted after Edge 1.
    dut.uio_in.value = 0xFF
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)

    await drv.wait_cycles(400)  # cap_wptr == 0 -> no wraps
    dut.uio_in.value = 0x01     # first event -> cap_wptr becomes 1
    await drv.wait_cycles(300)  # cap_wptr > 0  -> emits TAG=0xFF wrap markers
    dut.uio_in.value = 0x02
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    raw_evs = decode_capture(await drv.rd_cap(wptr), prescaler=1, fold_wraps=False)
    assert raw_evs[0]["kind"] == "edge" and raw_evs[0]["payload"] == 0x01, (
        f"Record 0 must be first real event (0x01) with zero preceding wraps, got {raw_evs[0]}"
    )
    assert raw_evs[0]["dt_raw"] == 127, (
        f"Expected saturated dt_raw=127 on Record 0 after 400 pre-trigger cycles, got {raw_evs[0]}"
    )
    assert raw_evs[1]["kind"] == "wrap" and raw_evs[1]["payload"] == 0xFF and raw_evs[1]["type"] == 1
    assert raw_evs[2]["kind"] == "wrap" and raw_evs[2]["payload"] == 0xFF and raw_evs[2]["type"] == 1
    assert raw_evs[3]["kind"] == "edge" and raw_evs[3]["payload"] == 0x02

    # 3. With cap_wrap_en=0, a 300-cycle gap after Edge 1 emits ZERO wrap markers and saturates at 127.
    dut.uio_in.value = 0x00
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(10)
    dut.uio_in.value = 0x11
    await drv.wait_cycles(300)
    dut.uio_in.value = 0x22
    await drv.wait_cycles(10)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr_nowrap = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr_nowrap == 2, f"Expected CAP_WPTR=2 with cap_wrap_en=0, got {wptr_nowrap}"
    ev_nowrap = decode_capture(await drv.rd_cap(2), prescaler=1, fold_wraps=False)
    assert ev_nowrap[1]["kind"] == "edge" and ev_nowrap[1]["payload"] == 0x22
    assert ev_nowrap[1]["dt_raw"] == 127 and ev_nowrap[1]["saturated"] is True, (
        f"Expected 7-bit delta counter saturation at 127 when cap_wrap_en=0, got {ev_nowrap[1]}"
    )


@cocotb.test()
async def test_sniffer_wrap_exact_timestamp_reconstruction(dut):
    """Verify `TAG=0xFF` wrap intervals reconstruct exact `dt_cycles`/`t_cycles` via `decode_capture`."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0xFF)
    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)

    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(12)

    dut.uio_in.value = 0x01
    await drv.wait_cycles(300)  # > 2*127 ticks: exact delta = 300 cycles
    dut.uio_in.value = 0x02
    await drv.wait_cycles(128)  # > 1*127 ticks: exact delta = 128 cycles (1 wrap of 127 + dt_raw=1)
    dut.uio_in.value = 0x03
    await drv.wait_cycles(50)   # < 127 ticks:   exact delta =  50 cycles
    dut.uio_in.value = 0x04
    await drv.wait_cycles(10)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    raw_words = await drv.rd_cap(wptr)
    raw_events = decode_capture(raw_words, prescaler=1, fold_wraps=False)
    folded = decode_capture(raw_words, prescaler=1, fold_wraps=True)
    dut._log.info(f"Wrap reconstruction raw={raw_events}")
    dut._log.info(f"Wrap reconstruction folded={folded}")

    assert len(folded) == 4 and [ev["payload"] for ev in folded] == [0x01, 0x02, 0x03, 0x04]

    mismatches = []
    exp_intervals = [(1, 300, 2), (2, 128, 1), (3, 50, 0)]
    for idx, exp_cyc, exp_wraps in exp_intervals:
        got_cyc = folded[idx]["dt_cycles"]
        got_wraps = folded[idx]["wraps_folded"]
        if got_cyc != exp_cyc or got_wraps != exp_wraps:
            mismatches.append(
                f"event[{idx}] (actual gap={exp_cyc} clks): expected dt_cycles={exp_cyc} "
                f"(wraps_folded={exp_wraps}), got dt_cycles={got_cyc} (wraps_folded={got_wraps}, "
                f"dt_raw={folded[idx]['dt_raw']})"
            )

    exp_total = 300 + 128 + 50
    got_total = folded[3]["t_cycles"] - folded[0]["t_cycles"]
    if got_total != exp_total:
        mismatches.append(f"cumulative t_cycles: expected {exp_total}, got {got_total}")

    assert not mismatches, "TAG=0xFF wrap decode_capture timestamp mismatch:\n  " + "\n  ".join(mismatches)


async def _run_prescaler_case(dut, code: int) -> None:
    """Shared verification helper for a single `CAP_CTRL[9:8]` prescaler code (`0..3`)."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0x00)
    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)

    div = prescaler_from_code(code)
    tick_deltas = [1, 5, 37, 100]

    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=code, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(12)

    cur_val = 0x01
    dut.uio_in.value = cur_val
    expected_payloads = [cur_val]

    for step_idx, ticks in enumerate(tick_deltas, start=1):
        await drv.wait_cycles(ticks * div)
        cur_val = step_idx + 1
        dut.uio_in.value = cur_val
        expected_payloads.append(cur_val)

    await drv.wait_cycles(10)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr == len(expected_payloads), (
        f"Prescaler code={code} (/{div}): expected CAP_WPTR={len(expected_payloads)}, got {wptr}"
    )

    words = await drv.rd_cap(wptr)
    events = decode_capture(words, prescaler=div)
    dut._log.info(
        f"Prescaler code={code} (/{div}) dt_raw={[e['dt_raw'] for e in events[1:]]}, "
        f"dt_cycles={[e['dt_cycles'] for e in events[1:]]}"
    )

    assert [e["payload"] for e in events] == expected_payloads
    mismatches = []
    for idx, exp_ticks in enumerate(tick_deltas, start=1):
        exp_cycles = exp_ticks * div
        got_raw = events[idx]["dt_raw"]
        got_cycles = events[idx]["dt_cycles"]
        if got_raw != exp_ticks or got_cycles != exp_cycles:
            mismatches.append(
                f"event[{idx}] (interval={exp_cycles} clks = {exp_ticks}*{div}): "
                f"expected dt_raw={exp_ticks} (dt_cycles={exp_cycles}), "
                f"got dt_raw={got_raw} (dt_cycles={got_cycles})"
            )

    assert not mismatches, (
        f"Prescaler code={code} (/{div}) timestamp mismatches:\n  " + "\n  ".join(mismatches)
    )


@cocotb.test()
async def test_sniffer_prescaler_div1(dut):
    """Verify `CAP_CTRL[9:8] == 0` (`/1` prescaler, 16.7 ns/tick) exact `dt_raw`/`dt_cycles`."""
    await _run_prescaler_case(dut, code=0)


@cocotb.test()
async def test_sniffer_prescaler_div8(dut):
    """Verify `CAP_CTRL[9:8] == 1` (`/8` prescaler, 133 ns/tick) exact `dt_raw`/`dt_cycles`."""
    await _run_prescaler_case(dut, code=1)


@cocotb.test()
async def test_sniffer_prescaler_div64(dut):
    """Verify `CAP_CTRL[9:8] == 2` (`/64` prescaler, 1.07 us/tick) exact `dt_raw`/`dt_cycles`."""
    await _run_prescaler_case(dut, code=2)


@cocotb.test()
async def test_sniffer_prescaler_div512(dut):
    """Verify `CAP_CTRL[9:8] == 3` (`/512` prescaler, 8.53 us/tick) exact `dt_raw`/`dt_cycles`."""
    await _run_prescaler_case(dut, code=3)


@cocotb.test()
async def test_sniffer_full_ovf_alert_and_cap_clr(dut):
    """Verify linear stop-when-full at 256 (`cap_full`, `cap_ovf`, `CAP_ALERT`) and `cap_clr` reset."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv, initial_uio=0xFF)
    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)

    await drv.wr_csr(CSR_C0_CLKDIV, 2)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0000)
    await drv.wr_prog(0, assemble("CAP 0x99\nhalt:\nJMP halt"))

    # 1. Linear stop-when-full mode (`cap_wrap_en = 0`):
    dut.uio_in.value = 0xFF
    await drv.wait_cycles(10)
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(6)

    for i in range(255):
        dut.uio_in.value = i
        await drv.wait_cycles(3)

    await drv.wait_cycles(6)
    assert (int(dut.uo_out.value) & UO_CAP_ALERT) == 0, (
        f"CAP_ALERT (uo_out[3]) asserted prematurely at 255 records: uo_out=0x{int(dut.uo_out.value):02X}"
    )
    wptr_255 = await drv.rd_csr(CSR_CAP_WPTR)
    stat_255 = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert wptr_255 == 255, f"Expected CAP_WPTR=255 after 255 edges, got {wptr_255}"
    assert (stat_255 & (STAT_CAP_FULL | STAT_CAP_OVF)) == 0, (
        f"Expected cap_full=0, cap_ovf=0 at 255 records, got GLOBAL_STATUS=0x{stat_255:04X}"
    )

    # Write 256th record (index 255, payload 0xFF) -> fills SRAM to capacity (CAP_WPTR=256)
    dut.uio_in.value = 0xFF
    await drv.wait_cycles(8)

    assert (int(dut.uo_out.value) & UO_CAP_ALERT) != 0, (
        f"Expected CAP_ALERT (uo_out[3]) == 1 when cap_full==1 at 256 records, "
        f"got uo_out=0x{int(dut.uo_out.value):02X}"
    )
    wptr_256 = await drv.rd_csr(CSR_CAP_WPTR)
    stat_256 = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert wptr_256 == 256, f"Expected CAP_WPTR=256 when full, got {wptr_256}"
    assert (stat_256 & STAT_CAP_FULL) != 0, f"Expected cap_full=1 at 256 records: 0x{stat_256:04X}"
    assert (stat_256 & STAT_CAP_OVF) == 0, (
        f"Expected cap_ovf=0 at exact 256th record (before 257th overflow event), "
        f"got GLOBAL_STATUS=0x{stat_256:04X}"
    )

    # Trigger 257th (bus edge) and 258th (Core 0 CAP 0x99) events -> must set cap_ovf without overwriting!
    dut.uio_in.value = 0x55
    await drv.wait_cycles(6)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN | CTRL_CORE0_EN)
    await drv.wait_cycles(16)

    assert (int(dut.uo_out.value) & UO_CAP_ALERT) != 0, "Expected CAP_ALERT==1 during full+ovf"
    wptr_ovf = await drv.rd_csr(CSR_CAP_WPTR)
    stat_ovf = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert wptr_ovf == 256, f"CAP_WPTR must halt at 256 on overflow, got {wptr_ovf}"
    assert (stat_ovf & STAT_CAP_FULL) != 0 and (stat_ovf & STAT_CAP_OVF) != 0, (
        f"Expected both cap_full=1 and cap_ovf=1 after 257th+ events, got 0x{stat_ovf:04X}"
    )

    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    all_256 = await drv.rd_cap(256, start_addr=0)
    for idx, word in enumerate(all_256):
        rec = decode_record(word)
        assert rec["type"] == 0 and rec["payload"] == idx, (
            f"SRAM[{idx}] corrupted or overwritten after full/ovf: expected edge payload 0x{idx:02X}, "
            f"got {rec}"
        )

    tail_8 = await drv.rd_cap(8, start_addr=248)
    assert tail_8 == all_256[248:256], (
        f"RD_CAP start_addr=248 mismatch: expected {[hex(x) for x in all_256[248:256]]}, "
        f"got {[hex(x) for x in tail_8]}"
    )

    # 2. Verify cap_clr self-clearing reset behavior on CAP_WPTR, cap_full, cap_ovf, and CAP_ALERT
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_SW_RST_CORES | CTRL_CAP_CLR)
    await drv.wait_cycles(6)

    ctrl_rb = await drv.rd_csr(CSR_GLOBAL_CTRL)
    wptr_clr = await drv.rd_csr(CSR_CAP_WPTR)
    stat_clr = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (ctrl_rb & (CTRL_SW_RST_CORES | CTRL_CAP_CLR)) == 0, (
        f"Expected cap_clr/sw_rst_cores to self-clear in GLOBAL_CTRL, got 0x{ctrl_rb:04X}"
    )
    assert wptr_clr == 0, f"Expected CAP_WPTR=0 after cap_clr, got {wptr_clr}"
    assert (stat_clr & (STAT_CAP_FULL | STAT_CAP_OVF)) == 0, (
        f"Expected cap_full=0 and cap_ovf=0 after cap_clr, got 0x{stat_clr:04X}"
    )
    assert (int(dut.uo_out.value) & UO_CAP_ALERT) == 0, (
        f"Expected CAP_ALERT (uo_out[3]) == 0 after cap_clr, got uo_out=0x{int(dut.uo_out.value):02X}"
    )

    # 3. Verify `cap_wrap_en = 1` (timestamp wrap enable in v1.2.2 spec, NOT circular SRAM ring mode)
    #    still stops linearly at CAP_WPTR == 256 without overwriting SRAM[0] and asserts cap_full/cap_ovf.
    dut.uio_in.value = 0xFF
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=1))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(6)

    for i in range(256):
        dut.uio_in.value = i
        await drv.wait_cycles(3)

    await drv.wait_cycles(5)
    assert (int(dut.uo_out.value) & UO_CAP_ALERT) != 0, (
        "Expected CAP_ALERT==1 at 256 records with cap_wrap_en=1"
    )
    dut.uio_in.value = 0xAA
    await drv.wait_cycles(6)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    wptr_w1 = await drv.rd_csr(CSR_CAP_WPTR)
    stat_w1 = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert wptr_w1 == 256, f"Expected CAP_WPTR=256 with cap_wrap_en=1, got {wptr_w1}"
    assert (stat_w1 & STAT_CAP_FULL) != 0 and (stat_w1 & STAT_CAP_OVF) != 0, (
        f"Expected cap_full=1, cap_ovf=1 after 257 edges with cap_wrap_en=1, got 0x{stat_w1:04X}"
    )
    first_two = await drv.rd_cap(2, start_addr=0)
    assert decode_record(first_two[0])["payload"] == 0x00
    assert decode_record(first_two[1])["payload"] == 0x01

    # Final post-cap_clr fresh capture sanity check
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_CLR)
    dut.uio_in.value = 0x10
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_CAP_CTRL, make_cap_ctrl(mask=0xFF, presc_code=0, wrap_en=0))
    await drv.wr_csr(CSR_GLOBAL_CTRL, CTRL_CAP_EN)
    await drv.wait_cycles(6)
    dut.uio_in.value = 0xE7
    await drv.wait_cycles(8)
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    assert await drv.rd_csr(CSR_CAP_WPTR) == 1
    fresh_rec = decode_record((await drv.rd_cap(1))[0])
    assert fresh_rec["type"] == 0 and fresh_rec["payload"] == 0xE7
