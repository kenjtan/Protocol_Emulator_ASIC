# SPDX-License-Identifier: Apache-2.0
# Smoke test exercising all 7 SisterHostDriver methods + sw.assembler + sw.log_analyzer
# against tt_um_sister via a 4-instruction Core 0 loopback body (PULL, MOV ISR, OSR, PUSH, CAP 0x42).

import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

import cocotb
from cocotb.clock import Clock

from sw.assembler import assemble
from sw.host_driver import (
    CSR_C0_CLKDIV,
    CSR_C0_PIN_CFG1,
    CSR_C0_PIN_CFG2,
    CSR_CAP_CTRL,
    CSR_CAP_WPTR,
    CSR_GLOBAL_CTRL,
    CSR_GLOBAL_STATUS,
    CSR_PIN_OWNER,
    SisterHostDriver,
    pack_ui,
)
from sw.log_analyzer import decode_capture


async def reset_dut(dut, drv: SisterHostDriver) -> None:
    clock = Clock(dut.clk, 16666, unit="ps")  # ~60 MHz
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await drv.wait_cycles(10)
    dut.rst_n.value = 1
    await drv.wait_cycles(5)


@cocotb.test()
async def test_driver_smoke(dut):
    """Exercise wr_csr, rd_csr, wr_prog, rd_prog, push_tx, pop_rx, rd_cap via Core 0 loopback."""
    drv = SisterHostDriver(dut)
    await reset_dut(dut, drv)

    # 1. rd_csr: verify reset default GLOBAL_STATUS (c0_rx_empty=1, c1_rx_empty=1 -> 0x000A)
    status_rst = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert status_rst == 0x000A, f"Expected reset GLOBAL_STATUS=0x000A, got 0x{status_rst:04X}"

    # 2. Assemble 4-instruction Core 0 loopback body + JMP back-edge so Core 0 stalls
    #    cleanly on blocking PULL once TX FIFO drains (never executing uninitialized SRAM).
    asm_src = """
    loop:
        PULL
        MOV ISR, OSR
        PUSH
        CAP 0x42
        JMP loop
    """
    prog = assemble(asm_src)
    assert prog == [0xA040, 0xC083, 0xA0C0, 0xE042, 0x001C], (
        f"Unexpected assembled words: {[hex(w) for w in prog]}"
    )

    # 3. wr_prog + rd_prog: load Core 0 Program SRAM and verify burst readback
    await drv.wr_prog(0, prog, start_addr=0x00)
    readback = await drv.rd_prog(0, len(prog), start_addr=0x00)
    assert readback == prog, (
        f"rd_prog mismatch: expected {[hex(w) for w in prog]}, got {[hex(w) for w in readback]}"
    )

    # 4. wr_csr + rd_csr: configure Core 0 and Passive Sniffer
    await drv.wr_csr(CSR_PIN_OWNER, 0x0000)
    await drv.wr_csr(CSR_C0_CLKDIV, 0x0002)
    await drv.wr_csr(CSR_C0_PIN_CFG1, 0x0000)
    await drv.wr_csr(CSR_C0_PIN_CFG2, 0x0000)
    await drv.wr_csr(CSR_CAP_CTRL, 0x0000)  # cap_mask=0, prescaler=/1, wrap_en=0

    assert await drv.rd_csr(CSR_C0_CLKDIV) == 0x0002
    assert await drv.rd_csr(CSR_CAP_CTRL) == 0x0000

    # Reset cores and clear capture state before preloading TX FIFO
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr

    # 5. push_tx: preload 2 test words into Core 0 TX FIFO (preserved across core0_en 0->1)
    tx_words = [0xA55A, 0x1234]
    await drv.push_tx(0, tx_words)

    # Start Core 0 and Sniffer simultaneously
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0005)  # core0_en | cap_en

    # Allow Core 0 to loop both words through PULL -> MOV ISR, OSR -> PUSH -> CAP 0x42 -> JMP loop
    await drv.wait_cycles(40)

    # Confirm Core 0 RX FIFO is non-empty (GLOBAL_STATUS[1] c0_rx_empty == 0)
    status_run = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (status_run & 0x0002) == 0, (
        f"Expected c0_rx_empty=0 after loopback, got GLOBAL_STATUS=0x{status_run:04X}"
    )

    # 6. pop_rx: burst-pop both words from Core 0 RX FIFO and verify exact loopback match
    rx_words = await drv.pop_rx(0, len(tx_words))
    assert rx_words == tx_words, (
        f"RX loopback mismatch: expected {[hex(w) for w in tx_words]}, got {[hex(w) for w in rx_words]}"
    )

    # Verify RX FIFO is now empty again (no extra word popped on CS_N deassert)
    status_after_pop = await drv.rd_csr(CSR_GLOBAL_STATUS)
    assert (status_after_pop & 0x0002) != 0, (
        f"Expected c0_rx_empty=1 after popping all words, got GLOBAL_STATUS=0x{status_after_pop:04X}"
    )

    # Stop Core 0 and Sniffer so Capture SRAM returns to Host SPI ownership
    await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)

    # 7. rd_cap: read Capture SRAM and decode with sw.log_analyzer
    wptr = await drv.rd_csr(CSR_CAP_WPTR)
    assert wptr == len(tx_words), f"Expected CAP_WPTR={len(tx_words)}, got {wptr}"

    raw_cap = await drv.rd_cap(wptr, start_addr=0x00)
    events = decode_capture(raw_cap, prescaler=1)
    assert len(events) == len(tx_words), f"Expected {len(tx_words)} decoded events, got {len(events)}"

    for i, ev in enumerate(events):
        dut._log.info(f"CAP event {i}: {ev}")
        assert ev["kind"] == "cap", f"Expected kind='cap', got {ev['kind']}"
        assert ev["type"] == 1
        assert ev["payload"] == 0x42, f"Expected TAG=0x42, got 0x{ev['payload']:02X}"
        assert ev["t_cycles"] > 0

    assert events[1]["t_cycles"] > events[0]["t_cycles"], (
        f"Expected strictly increasing timestamps: {events}"
    )

    dut._log.info(
        "PASS: test_driver_smoke exercised all 7 SisterHostDriver methods "
        "(wr_csr, rd_csr, wr_prog, rd_prog, push_tx, pop_rx, rd_cap)"
    )
