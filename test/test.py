# SPDX-License-Identifier: Apache-2.0
# Stage 1 Smoke Tests for SISTER v1.2.1 ASIC (tt_um_sister)

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

# Host SPI Commands
CMD_WR_CSR   = 0x01
CMD_RD_CSR   = 0x02
CMD_WR_PROG0 = 0x10
CMD_WR_PROG1 = 0x11
CMD_RD_PROG0 = 0x12
CMD_RD_PROG1 = 0x13
CMD_RD_CAP   = 0x20
CMD_PUSH_TX0 = 0x30
CMD_PUSH_TX1 = 0x31
CMD_POP_RX0  = 0x40
CMD_POP_RX1  = 0x41

# CSR Addresses
CSR_GLOBAL_CTRL   = 0x00
CSR_GLOBAL_STATUS = 0x01
CSR_PIN_OWNER     = 0x02
CSR_IRQ_CTRL      = 0x03
CSR_C0_CLKDIV     = 0x10
CSR_C0_TIMEOUT    = 0x11
CSR_C0_PIN_CFG1   = 0x12
CSR_C0_PIN_CFG2   = 0x13
CSR_C0_DBG        = 0x14
CSR_C1_CLKDIV     = 0x20
CSR_CAP_CTRL      = 0x30
CSR_CAP_WPTR      = 0x31

# ui_in bit positions
BIT_SCLK = 0
BIT_MOSI = 1
BIT_CS_N = 2
BIT_TRIG = 3


def pack_ui(sclk=0, mosi=0, cs_n=1, trig=0):
    return ((sclk & 1) << BIT_SCLK) | ((mosi & 1) << BIT_MOSI) | \
           ((cs_n & 1) << BIT_CS_N) | ((trig & 1) << BIT_TRIG)


async def spi_xfer(dut, tx_bytes, half_period_clks=6):
    """Perform a Mode-0 (CPOL=0, CPHA=0) MSB-first SPI transfer."""
    rx_bytes = []

    # Assert CS_N low with SCLK low
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=0)
    await ClockCycles(dut.clk, 4)

    for b in tx_bytes:
        rx = 0
        for bit_idx in range(7, -1, -1):
            mosi = (b >> bit_idx) & 1
            dut.ui_in.value = pack_ui(sclk=0, mosi=mosi, cs_n=0)
            await ClockCycles(dut.clk, half_period_clks)

            # Sample MISO at rising edge of SCLK (Mode 0)
            miso = int(dut.uo_out.value) & 1
            rx = (rx << 1) | miso

            dut.ui_in.value = pack_ui(sclk=1, mosi=mosi, cs_n=0)
            await ClockCycles(dut.clk, half_period_clks)

        rx_bytes.append(rx)

    # Return SCLK low, then deassert CS_N high
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=0)
    await ClockCycles(dut.clk, 4)
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1)
    await ClockCycles(dut.clk, 4)
    return rx_bytes


async def wr_csr(dut, addr, val):
    await spi_xfer(dut, [CMD_WR_CSR, addr & 0xFF, (val >> 8) & 0xFF, val & 0xFF])


async def rd_csr(dut, addr):
    rx = await spi_xfer(dut, [CMD_RD_CSR, addr & 0xFF, 0x00, 0x00, 0x00])
    return (rx[3] << 8) | rx[4]


async def wr_prog(dut, cmd, start_addr, words):
    payload = [cmd, start_addr & 0xFF]
    for w in words:
        payload.append((w >> 8) & 0xFF)
        payload.append(w & 0xFF)
    await spi_xfer(dut, payload)


async def rd_mem(dut, cmd, start_addr, count):
    payload = [cmd, start_addr & 0xFF, 0x00] + [0x00] * (2 * count)
    rx = await spi_xfer(dut, payload)
    words = []
    for i in range(count):
        hi = rx[3 + 2 * i]
        lo = rx[4 + 2 * i]
        words.append((hi << 8) | lo)
    return words


async def reset_dut(dut):
    clock = Clock(dut.clk, 16666, unit="ps")  # ~60 MHz
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


@cocotb.test()
async def test_stage1_reset_and_csr_roundtrip(dut):
    """Verify reset defaults (GLOBAL_STATUS=0x000A) and WR_CSR/RD_CSR round-trip."""
    await reset_dut(dut)

    # 1. Reset default readbacks
    status = await rd_csr(dut, CSR_GLOBAL_STATUS)
    assert status == 0x000A, f"Expected GLOBAL_STATUS=0x000A after reset, got 0x{status:04X}"

    clkdiv0 = await rd_csr(dut, CSR_C0_CLKDIV)
    assert clkdiv0 == 0x0002, f"Expected C0_CLKDIV=0x0002 after reset, got 0x{clkdiv0:04X}"

    to0 = await rd_csr(dut, CSR_C0_TIMEOUT)
    assert to0 == 0xFFFF, f"Expected C0_TIMEOUT=0xFFFF after reset, got 0x{to0:04X}"

    wptr = await rd_csr(dut, CSR_CAP_WPTR)
    assert wptr == 0x0000, f"Expected CAP_WPTR=0 after reset, got {wptr}"

    # 2. WR_CSR + RD_CSR round-trip & CLKDIV >= 2 clamp
    await wr_csr(dut, CSR_PIN_OWNER, 0x5A01)
    assert await rd_csr(dut, CSR_PIN_OWNER) == 0x5A01

    await wr_csr(dut, CSR_C0_TIMEOUT, 0x1234)
    assert await rd_csr(dut, CSR_C0_TIMEOUT) == 0x1234

    await wr_csr(dut, CSR_C0_CLKDIV, 0x0000)
    assert await rd_csr(dut, CSR_C0_CLKDIV) == 0x0002, "CLKDIV=0 must clamp to 2"

    await wr_csr(dut, CSR_C0_CLKDIV, 0x0001)
    assert await rd_csr(dut, CSR_C0_CLKDIV) == 0x0002, "CLKDIV=1 must clamp to 2"

    await wr_csr(dut, CSR_C0_CLKDIV, 0x0006)
    assert await rd_csr(dut, CSR_C0_CLKDIV) == 0x0006

    await wr_csr(dut, CSR_C0_PIN_CFG1, 0x3456)
    assert await rd_csr(dut, CSR_C0_PIN_CFG1) == 0x3456

    await wr_csr(dut, CSR_C0_PIN_CFG2, 0x05A3)
    assert await rd_csr(dut, CSR_C0_PIN_CFG2) == 0x05A3

    dut._log.info("PASS: Reset defaults and WR_CSR/RD_CSR round-trip verified")


@cocotb.test()
async def test_stage1_prog_sram_rw(dut):
    """Verify WR_PROG0 (0x10) + RD_PROG0 (0x12) burst SRAM write/readback."""
    await reset_dut(dut)

    pattern = [0xA55A, 0x1234, 0xCAFE, 0xBEEF, 0x00FF, 0xFF00]
    await wr_prog(dut, CMD_WR_PROG0, 0x00, pattern)
    readback = await rd_mem(dut, CMD_RD_PROG0, 0x00, len(pattern))
    assert readback == pattern, f"PROG0 mismatch: expected {[hex(x) for x in pattern]}, got {[hex(x) for x in readback]}"

    # Also test non-zero start address and Prog SRAM 1
    pattern1 = [0x3141, 0x5926, 0x5358]
    await wr_prog(dut, CMD_WR_PROG1, 0x10, pattern1)
    readback1 = await rd_mem(dut, CMD_RD_PROG1, 0x10, len(pattern1))
    assert readback1 == pattern1, f"PROG1 mismatch: expected {[hex(x) for x in pattern1]}, got {[hex(x) for x in readback1]}"

    dut._log.info("PASS: WR_PROG0/RD_PROG0 and WR_PROG1/RD_PROG1 SRAM burst readback verified")


@cocotb.test()
async def test_stage1_core0_set_pins_and_cap(dut):
    """Run a tiny Core 0 program (SET PINDIRS, SET PINS, CAP 0x42) and read back via RD_CAP (0x20)."""
    await reset_dut(dut)

    # Assemble 4 instructions (ISA v1.2.1):
    #   0x00: SET PINDIRS, 1  -> OP=011, SIDE=0, DELAY=0, DST=001, IMM5=1 -> 0x6021
    #   0x01: SET PINS, 1     -> OP=011, SIDE=0, DELAY=0, DST=000, IMM5=1 -> 0x6001
    #   0x02: CAP 0x42        -> OP=111, SIDE=0, DELAY=0, TAG=0x42        -> 0xE042
    #   0x03: JMP ALWAYS, 0   -> OP=000, SIDE=0, DELAY=0, COND=000, REL=0 -> 0x0000 (halt loop)
    prog = [0x6021, 0x6001, 0xE042, 0x0000]
    await wr_prog(dut, CMD_WR_PROG0, 0x00, prog)

    # Configure Core 0 & Sniffer
    await wr_csr(dut, CSR_PIN_OWNER, 0x0001)   # Core 0 owns uio[0]
    await wr_csr(dut, CSR_C0_CLKDIV, 0x0002)   # 30 MHz core tick
    await wr_csr(dut, CSR_C0_PIN_CFG1, 0x0000) # set_base=0, out_base=0
    await wr_csr(dut, CSR_C0_PIN_CFG2, 0x0000) # set_w=1, out_od=0, pc_start=0
    await wr_csr(dut, CSR_CAP_CTRL, 0x0000)    # cap_mask=0, prescaler=/1, wrap_en=0

    # Clear core & sniffer state, then start Core 0 + Sniffer simultaneously
    await wr_csr(dut, CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
    await wr_csr(dut, CSR_GLOBAL_CTRL, 0x0005)  # core0_en | cap_en

    # Let Core 0 execute SET PINDIRS, SET PINS, CAP 0x42, and enter JMP 0
    await ClockCycles(dut.clk, 25)

    # Verify uio[0] is driven high and CORE0_ACTIVE (uo_out[1]) is high
    uo = int(dut.uo_out.value)
    uio_oe = int(dut.uio_oe.value)
    uio_out = int(dut.uio_out.value)
    assert (uo & 0x02) != 0, f"Expected CORE0_ACTIVE=1 in uo_out=0x{uo:02X}"
    assert uio_oe == 0x01, f"Expected uio_oe=0x01, got 0x{uio_oe:02X}"
    assert uio_out == 0x01, f"Expected uio_out=0x01, got 0x{uio_out:02X}"

    # Verify Core 0 PC halted at 0x03
    dbg = await rd_csr(dut, CSR_C0_DBG)
    assert (dbg & 0xFF) == 0x03, f"Expected Core 0 PC=0x03, got 0x{dbg & 0xFF:02X}"

    # Stop Core 0 and Sniffer so Capture SRAM returns to Host SPI ownership
    await wr_csr(dut, CSR_GLOBAL_CTRL, 0x0000)

    # Check CAP_WPTR == 1 and read back Capture SRAM[0] via RD_CAP (0x20)
    wptr = await rd_csr(dut, CSR_CAP_WPTR)
    assert wptr == 1, f"Expected CAP_WPTR=1, got {wptr}"

    cap_words = await rd_mem(dut, CMD_RD_CAP, 0x00, 1)
    ev = cap_words[0]
    ev_type = (ev >> 15) & 1
    ev_dt   = (ev >> 8) & 0x7F
    ev_tag  = ev & 0xFF
    dut._log.info(f"Captured event 0: raw=0x{ev:04X} (type={ev_type}, dt={ev_dt}, tag=0x{ev_tag:02X})")

    assert ev_type == 1, f"Expected CAP event type=1, got {ev_type}"
    assert ev_tag == 0x42, f"Expected CAP tag=0x42, got 0x{ev_tag:02X}"
    assert 1 <= ev_dt <= 20, f"Unexpected delta-t={ev_dt}"

    dut._log.info("PASS: Core 0 SET PINS + CAP 0x42 + RD_CAP end-to-end verified")
