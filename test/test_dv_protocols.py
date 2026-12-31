# SPDX-License-Identifier: Apache-2.0
"""Blind Design Verification (DV) Protocol & Fault-Injection Suite for SISTER v1.2.2.

Verifies `tt_um_sister` strictly against `docs/architecture.md` v1.2.2 across:
  (a) Dual-core full-duplex UART (on-chip loopback + simultaneous bidirectional external
      traffic) and deterministic bad stop-bit framing fault injection & recovery.
  (b) 12-bit SPI Mode 0 Master (CPOL=0, CPHA=0, MSB-first full-duplex against simulated
      cocotb SPI slave) and early `CS_N` runt-frame fault injection & detection.
  (c) Open-drain I2C Master (`out_od=1`, `side_pindir=1`) with continuous cycle-by-cycle
      `!(uio_oe[k] & uio_out[k])` zero push-pull high contention assertion, normal
      address + data + ACK/NACK transfers, legal clock stretching, and hung-slave
      clock-stretching `WAIT_TO` timeout logged via `CAP` into Capture SRAM.
  (d) Closed-loop `JMP X != Y` live header-match responder driving real-time in-frame
      ACK on matching headers and withholding/dropping ACK + tagging `CAP` on mismatches.
  (e) Dallas/Maxim Overdrive 1-Wire Master (`onewire_master.sister`) verifying Reset +
      Presence detection, Write-Byte & Read-Byte time slots, and missing-presence fault.
"""

import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from sw.assembler import assemble_file
from sw.host_driver import (
    CSR_C0_CLKDIV,
    CSR_C0_DBG,
    CSR_C0_PIN_CFG1,
    CSR_C0_PIN_CFG2,
    CSR_C0_TIMEOUT,
    CSR_C1_CLKDIV,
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

PROGRAMS_DIR = pathlib.Path(__file__).resolve().parents[1] / "sw" / "programs"

OUT_W_CODE = {1: 0, 2: 1, 4: 2, 8: 3}
SET_W_CODE = {1: 0, 2: 1, 4: 2, 5: 3}


def pack_pin_cfg1(
    out_base: int = 0,
    set_base: int = 0,
    side_base: int = 0,
    in_base: int = 0,
    jmp_pin: int = 0,
) -> int:
    """Pack `CORE_PIN_CFG1` CSR (`0x12` / `0x22`) per Section 7."""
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
    """Pack `CORE_PIN_CFG2` CSR (`0x13` / `0x23`) per Sections 5 & 7."""
    return (
        (shift_dir & 0x1)
        | ((side_en & 0x1) << 1)
        | ((side_pindir & 0x1) << 2)
        | ((out_od & 0x1) << 3)
        | (SET_W_CODE[set_w] << 4)
        | (OUT_W_CODE[out_w] << 6)
        | ((pc_start & 0xFF) << 8)
    )


def pack_pin_owner(owners: dict[int, int]) -> int:
    """Pack `PIN_OWNER` (`0x02`): 2-bit owner per `uio[k]` (`0`=Hi-Z, `1`=Core0, `2`=Core1)."""
    val = 0
    for pin, owner in owners.items():
        assert 0 <= pin <= 7 and 0 <= owner <= 3
        val |= (owner & 0x3) << (2 * pin)
    return val


class BusResolver:
    """Cycle-accurate `uio[7:0]` wire resolver bridging `uio_out`/`uio_oe`, external
    protocol responders, and configurable open-drain pull-ups back into `dut.uio_in`.

    Also enforces continuous cycle-by-cycle open-drain non-contention assertions
    `!(uio_oe[k] & uio_out[k])` on all pins masked in `od_check_mask`.
    """

    def __init__(
        self,
        dut,
        pullup_mask: int = 0x00,
        od_check_mask: int = 0x00,
    ) -> None:
        self.dut = dut
        self.pullup_mask = pullup_mask & 0xFF
        self.od_check_mask = od_check_mask & 0xFF
        self.ext_oe = 0x00
        self.ext_out = 0x00
        self.bus_val = self.pullup_mask
        self.running = True
        self.cycle = 0
        self.od_checked_cycles = 0
        self.od_violations: list[tuple[int, int, int, int]] = []
        self.push_pull_conflicts: list[tuple[int, int, int, int]] = []

    def set_ext_push_pull(self, pin: int, level: int | None) -> None:
        """Drive `pin` actively (`level` in `{0, 1}`) or release Hi-Z (`level=None`)."""
        bit = 1 << pin
        if level is None:
            self.ext_oe &= ~bit
            self.ext_out &= ~bit
        else:
            self.ext_oe |= bit
            if level & 1:
                self.ext_out |= bit
            else:
                self.ext_out &= ~bit
        self.resolve_now(check_od=False)

    def set_ext_open_drain(self, pin: int, pull_low: bool) -> None:
        """Open-drain external slave drive: `pull_low=True` drives 0; `False` releases Hi-Z."""
        bit = 1 << pin
        self.ext_out &= ~bit  # Open-drain never drives push-pull high
        if pull_low:
            self.ext_oe |= bit
        else:
            self.ext_oe &= ~bit
        self.resolve_now(check_od=False)

    def get_pin(self, pin: int) -> int:
        return (self.bus_val >> pin) & 1

    def resolve_now(self, check_od: bool = False) -> int:
        rst_hi = False
        try:
            rst_hi = int(self.dut.rst_n.value) == 1
        except ValueError:
            rst_hi = False

        if self.dut.uio_oe.value.is_resolvable and self.dut.uio_out.value.is_resolvable:
            dut_oe = int(self.dut.uio_oe.value) & 0xFF
            dut_out = int(self.dut.uio_out.value) & 0xFF
        else:
            assert not (check_od and rst_hi), (
                f"Cycle {self.cycle}: unresolvable X/Z on uio_oe ({self.dut.uio_oe.value}) "
                f"or uio_out ({self.dut.uio_out.value}) while rst_n==1"
            )
            dut_oe = 0
            dut_out = 0

        if check_od and rst_hi and self.od_check_mask:
            self.od_checked_cycles += 1
            bad_mask = dut_oe & dut_out & self.od_check_mask
            if bad_mask:
                for k in range(8):
                    if (bad_mask >> k) & 1:
                        self.od_violations.append((self.cycle, k, dut_oe, dut_out))
                raise AssertionError(
                    f"Open-drain push-pull HIGH contention violation at cycle {self.cycle}: "
                    f"uio_oe=0x{dut_oe:02X}, uio_out=0x{dut_out:02X}, "
                    f"od_check_mask=0x{self.od_check_mask:02X}"
                )

        resolved = 0
        for k in range(8):
            d_oe = (dut_oe >> k) & 1
            d_out = (dut_out >> k) & 1
            e_oe = (self.ext_oe >> k) & 1
            e_out = (self.ext_out >> k) & 1
            pull = (self.pullup_mask >> k) & 1

            if check_od and rst_hi and d_oe and e_oe and (d_out != e_out):
                self.push_pull_conflicts.append((self.cycle, k, d_out, e_out))

            if (d_oe and d_out == 0) or (e_oe and e_out == 0):
                bit_val = 0
            elif (d_oe and d_out == 1) or (e_oe and e_out == 1):
                bit_val = 1
            else:
                bit_val = pull

            resolved |= bit_val << k

        self.bus_val = resolved
        self.dut.uio_in.value = resolved
        return resolved

    async def run(self) -> None:
        self.resolve_now(check_od=False)
        while self.running:
            await RisingEdge(self.dut.clk)
            await Timer(1, unit="ns")
            if not self.running:
                break
            self.cycle += 1
            self.resolve_now(check_od=True)

    def stop(self) -> None:
        self.running = False


async def setup_test(
    dut,
    pullup_mask: int = 0x00,
    od_check_mask: int = 0x00,
) -> tuple[SisterHostDriver, BusResolver]:
    """Start 60 MHz clock, reset DUT, and launch background `BusResolver`."""
    clock = Clock(dut.clk, 16666, unit="ps")  # ~60 MHz (16.666 ns)
    cocotb.start_soon(clock.start())

    drv = SisterHostDriver(dut)
    dut.ena.value = 1
    dut.ui_in.value = pack_ui(sclk=0, mosi=0, cs_n=1, trig=0)
    dut.uio_in.value = pullup_mask & 0xFF
    dut.rst_n.value = 0

    bus = BusResolver(dut, pullup_mask=pullup_mask, od_check_mask=od_check_mask)
    cocotb.start_soon(bus.run())

    await drv.wait_cycles(10)
    dut.rst_n.value = 1
    await drv.wait_cycles(6)
    return drv, bus


# ==============================================================================
# Test 0: Verify all `.sister` files in `sw/programs/` assemble & load cleanly
# ==============================================================================


@cocotb.test()
async def test_programs_assemble_and_sram_roundtrip(dut):
    """Assemble every `.sister` file in `sw/programs/` via `assemble_file()` and verify Prog SRAM R/W."""
    drv, bus = await setup_test(dut)
    try:
        expected_files = [
            "uart_tx.sister",
            "uart_tx_fault.sister",
            "uart_rx.sister",
            "spi_master_12b.sister",
            "spi_early_cs_fault.sister",
            "spi_cs_monitor.sister",
            "i2c_master.sister",
            "header_match_ack.sister",
            "onewire_master.sister",
        ]
        found_files = sorted(p.name for p in PROGRAMS_DIR.glob("*.sister"))
        for req in expected_files:
            assert req in found_files, f"Missing required program sw/programs/{req}"

        for idx, fname in enumerate(found_files):
            path = PROGRAMS_DIR / fname
            words = assemble_file(path)
            assert 1 <= len(words) <= 256, f"{fname}: invalid length {len(words)}"
            core = idx & 1
            await drv.wr_prog(core, words, start_addr=0)
            rb = await drv.rd_prog(core, len(words), start_addr=0)
            assert rb == words, (
                f"{fname} SRAM readback mismatch on Core {core}: "
                f"expected {[hex(w) for w in words]}, got {[hex(w) for w in rb]}"
            )
            dut._log.info(f"Verified sw/programs/{fname}: {len(words)} words -> Core {core} SRAM OK")
    finally:
        bus.stop()


# ==============================================================================
# Scenario (a): Dual-Core Full-Duplex UART + Bad Stop-Bit Framing Fault Injection
# ==============================================================================


async def cocotb_uart_tx(bus: BusResolver, pin: int, payload: list[int], bit_clks: int) -> None:
    """External 8N1 UART transmitter driving `pin` via `BusResolver`."""
    bus.set_ext_push_pull(pin, 1)
    await ClockCycles(bus.dut.clk, bit_clks * 2)
    for byte in payload:
        # Start bit (0)
        bus.set_ext_push_pull(pin, 0)
        await ClockCycles(bus.dut.clk, bit_clks)
        # 8 data bits LSB-first
        for i in range(8):
            bus.set_ext_push_pull(pin, (byte >> i) & 1)
            await ClockCycles(bus.dut.clk, bit_clks)
        # Stop bit (1) + 1 bit inter-frame mark
        bus.set_ext_push_pull(pin, 1)
        await ClockCycles(bus.dut.clk, bit_clks * 2)


async def cocotb_uart_rx(
    bus: BusResolver,
    pin: int,
    count: int,
    bit_clks: int,
    timeout_clks: int = 30000,
) -> list[int]:
    """External 8N1 UART receiver sampling `pin` at bit centers via `BusResolver`."""
    rx_bytes: list[int] = []
    elapsed = 0
    for _ in range(count):
        # Wait for start bit falling edge (0)
        while bus.get_pin(pin) != 0:
            await FallingEdge(bus.dut.clk)
            elapsed += 1
            if elapsed > timeout_clks:
                raise AssertionError(
                    f"cocotb_uart_rx timeout waiting for start bit (got {len(rx_bytes)}/{count})"
                )
        # Advance 1.5 bit times to center of D0
        for _ in range(bit_clks + (bit_clks // 2)):
            await FallingEdge(bus.dut.clk)
        val = 0
        for bit_idx in range(8):
            val |= bus.get_pin(pin) << bit_idx
            for _ in range(bit_clks):
                await FallingEdge(bus.dut.clk)
        # Verify stop bit == 1 at center of Stop bit
        stop_bit = bus.get_pin(pin)
        assert stop_bit == 1, f"Expected UART TX stop bit == 1 on uio[{pin}], got {stop_bit}"
        rx_bytes.append(val)
    return rx_bytes


@cocotb.test()
async def test_uart_dual_core_loopback_and_full_duplex(dut):
    """Scenario (a1): Dual-core UART Core 0 TX -> Core 1 RX wire loopback AND simultaneous external full-duplex."""
    # Pull-ups on uio[0] and uio[1] hold UART lines idle-high (mark=1) before drivers enable
    drv, bus = await setup_test(dut, pullup_mask=0x03)
    try:
        prog_tx = assemble_file(PROGRAMS_DIR / "uart_tx.sister")
        prog_rx = assemble_file(PROGRAMS_DIR / "uart_rx.sister")

        await drv.wr_prog(0, prog_tx)
        await drv.wr_prog(1, prog_rx)

        clkdiv = 6  # 6 sys-clks/tick * 8 ticks/bit = 48 sys-clks/bit (1.25 Mbps @ 60 MHz)
        bit_clks = clkdiv * 8

        # --- Phase 1: Core 0 TX (driving uio[1]) -> Core 1 RX (sampling uio[1]) ---
        await drv.wr_csr(CSR_PIN_OWNER, pack_pin_owner({1: 1}))  # Core 0 drives uio[1]
        await drv.wr_csr(CSR_C0_CLKDIV, clkdiv)
        await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=1, set_base=1))
        await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=1, out_w=1, set_w=1))

        await drv.wr_csr(CSR_C1_CLKDIV, clkdiv)
        await drv.wr_csr(CSR_C1_PIN_CFG1, pack_pin_cfg1(in_base=1, jmp_pin=1))
        await drv.wr_csr(CSR_C1_PIN_CFG2, pack_pin_cfg2(shift_dir=1))

        # Capture edges on uio[1] + Core 0 CAP 0x10 tags
        await drv.wr_csr(CSR_CAP_CTRL, 0x0002)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
        await drv.wait_cycles(6)

        loop_tx = [0x55, 0xA3, 0x00, 0xFF]
        await drv.push_tx(0, loop_tx)

        # Start Core 0 + Core 1 + Sniffer simultaneously
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0007)
        await drv.wait_cycles(bit_clks * 13 * len(loop_tx) + 200)

        status = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status & 0x0100) == 0, f"Unexpected framing error IRQ[0] in status=0x{status:04X}"
        assert (status & 0x0008) == 0, f"Expected Core 1 RX FIFO non-empty, status=0x{status:04X}"

        rx_loop = await drv.pop_rx(1, len(loop_tx))
        assert rx_loop == loop_tx, f"Core0->Core1 UART loopback mismatch: expected {loop_tx}, got {rx_loop}"

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        cap_events = decode_capture(await drv.rd_cap(wptr), prescaler=1)
        tx_tags = [e for e in cap_events if e["kind"] == "cap" and e["payload"] == 0x10]
        edge_evs = [e for e in cap_events if e["kind"] == "edge"]
        assert len(tx_tags) == len(loop_tx), f"Expected {len(loop_tx)} CAP 0x10 tags, got {len(tx_tags)}"
        assert len(edge_evs) >= 10, f"Expected UART edge records on uio[1], got {len(edge_evs)}"

        # --- Phase 2: Simultaneous Full-Duplex (Core 0 TX on uio[0], Ext TX -> Core 1 RX on uio[1]) ---
        await drv.wr_csr(CSR_PIN_OWNER, pack_pin_owner({0: 1}))  # Core 0 drives uio[0]; uio[1] Hi-Z input
        await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=0, set_base=0))
        bus.set_ext_push_pull(1, 1)  # External UART peer idles mark=1 on uio[1]
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
        await drv.wait_cycles(8)

        c0_outbound = [0xC7, 0x69, 0x1E, 0xB4]
        ext_inbound = [0x3C, 0x96, 0xE1, 0x4B]
        await drv.push_tx(0, c0_outbound)

        # Arm external UART RX monitor on uio[0] before starting cores
        ext_rx_task = cocotb.start_soon(cocotb_uart_rx(bus, pin=0, count=len(c0_outbound), bit_clks=bit_clks))

        # Enable Core 0 + Core 1 simultaneously, then immediately launch external UART TX on uio[1]
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0003)
        ext_tx_task = cocotb.start_soon(cocotb_uart_tx(bus, pin=1, payload=ext_inbound, bit_clks=bit_clks))

        observed_outbound = await ext_rx_task
        await ext_tx_task
        await drv.wait_cycles(bit_clks * 2)

        observed_inbound = await drv.pop_rx(1, len(ext_inbound))
        status_fd = await drv.rd_csr(CSR_GLOBAL_STATUS)

        assert observed_outbound == c0_outbound, (
            f"Full-duplex outbound Core 0 TX mismatch: expected {c0_outbound}, got {observed_outbound}"
        )
        assert observed_inbound == ext_inbound, (
            f"Full-duplex inbound Core 1 RX mismatch: expected {ext_inbound}, got {observed_inbound}"
        )
        assert (status_fd & 0x0100) == 0, f"Unexpected framing fault IRQ[0] in full-duplex: 0x{status_fd:04X}"
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
    finally:
        bus.stop()


@cocotb.test()
async def test_uart_bad_stop_bit_fault_injection_and_recovery(dut):
    """Scenario (a2): Deterministic bad stop-bit framing fault injection (`CAP 0xE0`) & RX detection (`CAP 0xF1`, `IRQ[0]`)."""
    drv, bus = await setup_test(dut, pullup_mask=0x03)
    try:
        prog_tx_fault = assemble_file(PROGRAMS_DIR / "uart_tx_fault.sister")
        prog_rx = assemble_file(PROGRAMS_DIR / "uart_rx.sister")

        await drv.wr_prog(0, prog_tx_fault)
        await drv.wr_prog(1, prog_rx)

        clkdiv = 6
        bit_clks = clkdiv * 8

        await drv.wr_csr(CSR_PIN_OWNER, pack_pin_owner({1: 1}))
        await drv.wr_csr(CSR_C0_CLKDIV, clkdiv)
        await drv.wr_csr(CSR_C0_PIN_CFG1, pack_pin_cfg1(out_base=1, set_base=1))
        await drv.wr_csr(CSR_C0_PIN_CFG2, pack_pin_cfg2(shift_dir=1, out_w=1, set_w=1))

        await drv.wr_csr(CSR_C1_CLKDIV, clkdiv)
        await drv.wr_csr(CSR_C1_PIN_CFG1, pack_pin_cfg1(in_base=1, jmp_pin=1))
        await drv.wr_csr(CSR_C1_PIN_CFG2, pack_pin_cfg2(shift_dir=1))

        await drv.wr_csr(CSR_CAP_CTRL, 0x0000)  # Capture software CAP tags cleanly
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
        await drv.wait_cycles(6)

        # Frame 0: 0x5A (good stop=1 -> 0x035A)
        # Frame 1: 0xDE (bad  stop=0 -> 0x00DE -> framing error!)
        # Frame 2: 0xC3 (good stop=1 -> 0x03C3 -> clean post-fault recovery!)
        await drv.push_tx(0, [0x035A, 0x00DE, 0x03C3])

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0007)  # core0_en | core1_en | cap_en
        await drv.wait_cycles(bit_clks * 45)

        status = await drv.rd_csr(CSR_GLOBAL_STATUS)
        uo = int(dut.uo_out.value)
        assert (status & 0x0100) != 0, (
            f"Expected IRQ[0] (GLOBAL_STATUS[8]) set on bad stop-bit fault, got 0x{status:04X}"
        )
        assert (uo & 0x40) != 0, (
            f"Expected uo_out[6] (IRQ_DBG[0]) high on bad stop-bit fault, got uo_out=0x{uo:02X}"
        )

        # Only the 2 valid bytes [0x5A, 0xC3] should have been pushed to Core 1 RX FIFO
        rx_valid = await drv.pop_rx(1, 2)
        assert rx_valid == [0x005A, 0x00C3], (
            f"Expected valid bytes [0x5A, 0xC3] with bad-stop 0xDE dropped, got {[hex(x) for x in rx_valid]}"
        )
        status_after = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status_after & 0x0008) != 0, (
            f"Expected Core 1 RX FIFO empty after popping 2 valid frames, got status=0x{status_after:04X}"
        )

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        events = decode_capture(await drv.rd_cap(wptr), prescaler=1)
        tags = [ev["payload"] for ev in events if ev["kind"] == "cap"]
        assert 0xE0 in tags, f"Missing Core 0 fault-injected CAP 0xE0 in tags {[hex(t) for t in tags]}"
        assert 0xF1 in tags, f"Missing Core 1 framing-error CAP 0xF1 in tags {[hex(t) for t in tags]}"
    finally:
        bus.stop()


# ==============================================================================
# Scenario (b): 12-Bit SPI Mode 0 Master + Early CS_N Fault Injection/Detection
# ==============================================================================


class SimSPISlave12b:
    """Simulated 12-bit SPI Mode 0 (CPOL=0, CPHA=0, MSB-first) Slave Responder.

    Pins: MOSI=uio[0], SCLK=uio[1], CS_N=uio[2], MISO=uio[3].
    """

    def __init__(self, bus: BusResolver, tx_queue: list[int]) -> None:
        self.bus = bus
        self.tx_queue = list(tx_queue)
        self.rx_words: list[int] = []
        self.runt_frames: list[tuple[int, int]] = []
        self.cpol_violations: list[str] = []
        self.running = True

    async def run(self) -> None:
        self.bus.set_ext_push_pull(3, None)
        prev_cs_n = self.bus.get_pin(2)
        prev_sclk = self.bus.get_pin(1)
        active = False
        cur_tx = 0
        cur_rx = 0
        bit_cnt = 0

        while self.running:
            await FallingEdge(self.bus.dut.clk)
            if not self.running:
                break
            cs_n = self.bus.get_pin(2)
            sclk = self.bus.get_pin(1)
            mosi = self.bus.get_pin(0)

            # CS_N falling edge -> begin 12-bit Mode 0 frame
            if prev_cs_n == 1 and cs_n == 0:
                if sclk != 0:
                    self.cpol_violations.append(f"CS_N asserted while SCLK={sclk}")
                active = True
                cur_tx = self.tx_queue.pop(0) if self.tx_queue else 0x000
                cur_rx = 0
                bit_cnt = 0
                # CPHA=0: drive MSB (bit 11) immediately on CS_N falling edge
                self.bus.set_ext_push_pull(3, (cur_tx >> 11) & 1)

            elif prev_cs_n == 0 and cs_n == 1:
                if sclk != 0:
                    self.cpol_violations.append(f"CS_N deasserted while SCLK={sclk}")
                self.bus.set_ext_push_pull(3, None)
                if active:
                    if bit_cnt == 12:
                        self.rx_words.append(cur_rx & 0xFFF)
                    else:
                        self.runt_frames.append((bit_cnt, cur_rx))
                active = False

            elif active and cs_n == 0:
                # Mode 0: sample MOSI on SCLK rising edge (0 -> 1)
                if prev_sclk == 0 and sclk == 1:
                    cur_rx = ((cur_rx << 1) | mosi) & 0xFFF
                    bit_cnt += 1
                # Mode 0: shift next MISO bit out on SCLK falling edge (1 -> 0)
                elif prev_sclk == 1 and sclk == 0:
                    if bit_cnt < 12:
                        next_bit = (cur_tx >> (11 - bit_cnt)) & 1
                        self.bus.set_ext_push_pull(3, next_bit)

            prev_cs_n = cs_n
            prev_sclk = sclk

    def stop(self) -> None:
        self.running = False
        self.bus.set_ext_push_pull(3, None)


@cocotb.test()
async def test_spi_12bit_mode0_full_duplex(dut):
    """Scenario (b1): 12-bit SPI Mode 0 (CPOL=0, CPHA=0, MSB-first) full-duplex transfer + Core 1 frame monitor."""
    # Pull-up on CS_N (uio[2]) keeps CS_N idle-high before Core 0 sets PINDIRS
    drv, bus = await setup_test(dut, pullup_mask=(1 << 2))
    master_tx12 = [0xA5C, 0x001, 0xFFF, 0x693]
    slave_tx12 = [0x5A3, 0x801, 0xC3E, 0x96C]
    spi_slave = SimSPISlave12b(bus, tx_queue=slave_tx12)
    cocotb.start_soon(spi_slave.run())

    try:
        prog_master = assemble_file(PROGRAMS_DIR / "spi_master_12b.sister")
        prog_mon = assemble_file(PROGRAMS_DIR / "spi_cs_monitor.sister")
        await drv.wr_prog(0, prog_master)
        await drv.wr_prog(1, prog_mon)

        # Core 0 owns MOSI(0), SCLK(1), CS_N(2); MISO(3) is Hi-Z input
        await drv.wr_csr(CSR_PIN_OWNER, pack_pin_owner({0: 1, 1: 1, 2: 1}))
        await drv.wr_csr(CSR_C0_CLKDIV, 16)  # 16 clks/tick -> 64 clks/SCLK (~937.5 kHz)
        await drv.wr_csr(
            CSR_C0_PIN_CFG1,
            pack_pin_cfg1(out_base=0, set_base=1, side_base=1, in_base=3),
        )
        await drv.wr_csr(
            CSR_C0_PIN_CFG2,
            pack_pin_cfg2(shift_dir=0, side_en=1, side_pindir=0, out_w=1, set_w=2),
        )

        # Core 1 monitors CS_N (uio[2]) and SCLK (uio[1]) at 30 MHz (CLKDIV=2)
        await drv.wr_csr(CSR_C1_CLKDIV, 2)
        await drv.wr_csr(CSR_C1_TIMEOUT, 96)  # 96 Core1 ticks = 192 sys-clks (> 64-clk SCLK period)
        await drv.wr_csr(CSR_C1_PIN_CFG1, pack_pin_cfg1(in_base=1, jmp_pin=2))
        await drv.wr_csr(CSR_C1_PIN_CFG2, pack_pin_cfg2(shift_dir=0))

        await drv.wr_csr(CSR_CAP_CTRL, 0x0000)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
        await drv.wait_cycles(8)

        # Left-align 12-bit words into OSR[15:4] for MSB-first shift_dir=0
        await drv.push_tx(0, [(w & 0xFFF) << 4 for w in master_tx12])

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0007)  # core0_en | core1_en | cap_en
        await drv.wait_cycles(4800)

        assert not spi_slave.cpol_violations, f"SPI Mode 0 CPOL violations: {spi_slave.cpol_violations}"
        assert not spi_slave.runt_frames, f"Unexpected runt SPI frames: {spi_slave.runt_frames}"
        assert spi_slave.rx_words == master_tx12, (
            f"SPI Slave MOSI mismatch: expected {[hex(w) for w in master_tx12]}, "
            f"got {[hex(w) for w in spi_slave.rx_words]}"
        )

        master_rx12 = await drv.pop_rx(0, len(slave_tx12))
        assert master_rx12 == slave_tx12, (
            f"SPI Master MISO mismatch: expected {[hex(w) for w in slave_tx12]}, "
            f"got {[hex(w) for w in master_rx12]}"
        )

        status = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status & 0x0200) == 0, f"Unexpected early-CS_N fault IRQ[1] on valid frames: 0x{status:04X}"

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        tags = [e["payload"] for e in decode_capture(await drv.rd_cap(wptr)) if e["kind"] == "cap"]
        assert tags.count(0x20) == 4, f"Expected 4 Core 0 SPI complete tags (0x20), got {[hex(t) for t in tags]}"
        assert tags.count(0x2C) == 4, f"Expected 4 Core 1 valid-12b tags (0x2C), got {[hex(t) for t in tags]}"
    finally:
        spi_slave.stop()
        bus.stop()


@cocotb.test()
async def test_spi_12bit_early_cs_fault_injection_and_detection(dut):
    """Scenario (b2): Early `CS_N` deassertion fault injection (7/12 bits) + Slave & Core 1 detection."""
    drv, bus = await setup_test(dut, pullup_mask=(1 << 2))
    spi_slave = SimSPISlave12b(bus, tx_queue=[0xCAFE & 0xFFF])
    cocotb.start_soon(spi_slave.run())

    try:
        prog_fault = assemble_file(PROGRAMS_DIR / "spi_early_cs_fault.sister")
        prog_mon = assemble_file(PROGRAMS_DIR / "spi_cs_monitor.sister")
        await drv.wr_prog(0, prog_fault)
        await drv.wr_prog(1, prog_mon)

        await drv.wr_csr(CSR_PIN_OWNER, pack_pin_owner({0: 1, 1: 1, 2: 1}))
        await drv.wr_csr(CSR_C0_CLKDIV, 16)
        await drv.wr_csr(
            CSR_C0_PIN_CFG1,
            pack_pin_cfg1(out_base=0, set_base=1, side_base=1, in_base=3),
        )
        await drv.wr_csr(
            CSR_C0_PIN_CFG2,
            pack_pin_cfg2(shift_dir=0, side_en=1, side_pindir=0, out_w=1, set_w=2),
        )

        await drv.wr_csr(CSR_C1_CLKDIV, 2)
        await drv.wr_csr(CSR_C1_TIMEOUT, 96)
        await drv.wr_csr(CSR_C1_PIN_CFG1, pack_pin_cfg1(in_base=1, jmp_pin=2))
        await drv.wr_csr(CSR_C1_PIN_CFG2, pack_pin_cfg2(shift_dir=0))

        await drv.wr_csr(CSR_CAP_CTRL, 0x0000)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
        await drv.wait_cycles(8)

        # Push 0xB75 << 4; top 7 bits are (0xB75 >> 5) = 0b1011011 = 0x5B
        await drv.push_tx(0, [0xB75 << 4])
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0007)
        await drv.wait_cycles(1500)

        assert len(spi_slave.rx_words) == 0, f"Expected 0 complete 12-bit frames, got {spi_slave.rx_words}"
        assert len(spi_slave.runt_frames) == 1, f"Expected 1 runt SPI frame, got {spi_slave.runt_frames}"
        runt_bits, runt_val = spi_slave.runt_frames[0]
        assert runt_bits == 7, f"Expected early CS_N after 7 bits, got {runt_bits} bits"
        assert runt_val == (0xB75 >> 5), f"Expected 7-bit prefix 0x{0xB75 >> 5:02X}, got 0x{runt_val:02X}"

        status = await drv.rd_csr(CSR_GLOBAL_STATUS)
        uo = int(dut.uo_out.value)
        assert (status & 0x0200) != 0, f"Expected Core 1 early-CS_N fault IRQ[1] set, status=0x{status:04X}"
        assert (uo & 0x80) != 0, f"Expected uo_out[7] (IRQ_DBG[1]) high, got uo_out=0x{uo:02X}"

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        events = decode_capture(await drv.rd_cap(wptr))
        tags = [e["payload"] for e in events if e["kind"] == "cap"]
        assert tags == [0xB1, 0xEE], (
            f"Expected causal CAP sequence [0xB1 (injected), 0xEE (detected)], got {[hex(t) for t in tags]}"
        )
    finally:
        spi_slave.stop()
        bus.stop()


# ==============================================================================
# Scenario (c): Open-Drain I2C Master + Continuous OD Assertion + Stretch Timeout
# ==============================================================================


class SimOpenDrainI2CSlave:
    """Simulated Open-Drain I2C Slave on `SDA=uio[0]`, `SCL=uio[1]`.

    Supports address matching, ACK/NACK generation, configurable legal clock
    stretching, and hung-slave clock-stretch fault injection. Never drives push-pull high.
    """

    def __init__(self, bus: BusResolver, slave_addr7: int = 0x52) -> None:
        self.bus = bus
        self.slave_addr7 = slave_addr7 & 0x7F
        self.stretch_clks = 0
        self.hang_scl = False
        self.transactions: list[tuple[int, int, int]] = []  # (addr7, rw, data)
        self.running = True

    async def _hold_scl_stretch(self, clks: int, forever: bool = False) -> None:
        self.bus.set_ext_open_drain(1, True)
        if forever:
            while self.running and self.hang_scl:
                await FallingEdge(self.bus.dut.clk)
        else:
            for _ in range(clks):
                if not self.running:
                    break
                await FallingEdge(self.bus.dut.clk)
        self.bus.set_ext_open_drain(1, False)

    async def run(self) -> None:
        self.bus.set_ext_open_drain(0, False)
        self.bus.set_ext_open_drain(1, False)

        prev_sda = self.bus.get_pin(0)
        prev_scl = self.bus.get_pin(1)
        state = "IDLE"
        cur_byte = 0
        bit_idx = 0
        addr_matched = False
        cur_addr7 = 0
        cur_rw = 0
        byte_num = 0
        driving_ack = False

        while self.running:
            await FallingEdge(self.bus.dut.clk)
            if not self.running:
                break

            sda = self.bus.get_pin(0)
            scl = self.bus.get_pin(1)

            # Detect START condition: SDA 1->0 while SCL==1
            if scl == 1 and prev_sda == 1 and sda == 0:
                state = "SHIFT_BYTE"
                cur_byte = 0
                bit_idx = 0
                byte_num = 0
                addr_matched = False
                driving_ack = False
                self.bus.set_ext_open_drain(0, False)
                prev_sda, prev_scl = sda, scl
                continue

            # Detect STOP condition: SDA 0->1 while SCL==1
            if scl == 1 and prev_sda == 0 and sda == 1:
                self.bus.set_ext_open_drain(0, False)
                state = "IDLE"
                driving_ack = False
                prev_sda, prev_scl = sda, scl
                continue

            if state == "SHIFT_BYTE":
                if prev_scl == 0 and scl == 1:
                    cur_byte = ((cur_byte << 1) | sda) & 0xFF
                    bit_idx += 1
                elif prev_scl == 1 and scl == 0 and bit_idx == 8:
                    if byte_num == 0:
                        cur_addr7 = (cur_byte >> 1) & 0x7F
                        cur_rw = cur_byte & 1
                        addr_matched = cur_addr7 == self.slave_addr7
                    else:
                        if addr_matched:
                            self.transactions.append((cur_addr7, cur_rw, cur_byte))

                    # Optional clock stretching before 9th ACK clock!
                    if addr_matched and self.hang_scl:
                        await self._hold_scl_stretch(0, forever=True)
                        if not self.running:
                            break
                        state = "IDLE"
                        prev_sda = self.bus.get_pin(0)
                        prev_scl = self.bus.get_pin(1)
                        continue

                    if addr_matched and self.stretch_clks > 0:
                        # Hold SCL low for legal stretch window, assert ACK on SDA while SCL is still 0,
                        # then release SCL so SDA is already stable 0 on the 9th SCL rising edge.
                        self.bus.set_ext_open_drain(1, True)
                        for _ in range(max(1, self.stretch_clks - 4)):
                            if not self.running:
                                break
                            await FallingEdge(self.bus.dut.clk)
                        self.bus.set_ext_open_drain(0, True)
                        for _ in range(4):
                            if not self.running:
                                break
                            await FallingEdge(self.bus.dut.clk)
                        self.bus.set_ext_open_drain(1, False)
                        driving_ack = True
                        state = "ACK_CLK"
                        prev_sda = self.bus.get_pin(0)
                        prev_scl = self.bus.get_pin(1)
                        continue

                    driving_ack = addr_matched
                    self.bus.set_ext_open_drain(0, driving_ack)
                    state = "ACK_CLK"

            elif state == "ACK_CLK":
                # Wait for 9th SCL pulse falling edge (1 -> 0) to release ACK on SDA
                if prev_scl == 1 and scl == 0:
                    self.bus.set_ext_open_drain(0, False)
                    driving_ack = False
                    byte_num += 1
                    cur_byte = 0
                    bit_idx = 0
                    state = "SHIFT_BYTE" if byte_num < 2 else "WAIT_STOP"

            prev_sda = self.bus.get_pin(0)
            prev_scl = self.bus.get_pin(1)

    def stop(self) -> None:
        self.hang_scl = False
        self.running = False
        self.bus.set_ext_open_drain(0, False)
        self.bus.set_ext_open_drain(1, False)


@cocotb.test()
async def test_i2c_open_drain_normal_and_clock_stretch_timeout(dut):
    """Scenario (c): Open-drain I2C Master + continuous `!(uio_oe & uio_out)` assertion + `WAIT_TO` timeout."""
    # Pull-ups AND continuous cycle-by-cycle open-drain check on SDA (uio[0]) and SCL (uio[1])!
    drv, bus = await setup_test(dut, pullup_mask=0x03, od_check_mask=0x03)
    i2c_slave = SimOpenDrainI2CSlave(bus, slave_addr7=0x52)
    cocotb.start_soon(i2c_slave.run())

    try:
        prog_i2c = assemble_file(PROGRAMS_DIR / "i2c_master.sister")
        await drv.wr_prog(0, prog_i2c)

        await drv.wr_csr(CSR_PIN_OWNER, pack_pin_owner({0: 1, 1: 1}))
        await drv.wr_csr(CSR_C0_CLKDIV, 10)  # 10 sys-clks/tick
        await drv.wr_csr(CSR_C0_TIMEOUT, 45)  # 45 ticks = 450 sys-clks stretch watchdog
        await drv.wr_csr(
            CSR_C0_PIN_CFG1,
            pack_pin_cfg1(out_base=0, set_base=0, side_base=1, in_base=0),
        )
        await drv.wr_csr(
            CSR_C0_PIN_CFG2,
            pack_pin_cfg2(
                shift_dir=0,
                side_en=1,
                side_pindir=1,
                out_od=1,
                set_w=1,
                out_w=1,
            ),
        )
        await drv.wr_csr(CSR_CAP_CTRL, 0x0000)  # Log CAP tags cleanly
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
        await drv.wait_cycles(8)

        # --- Phase 1: Normal write w/ legal 120-clk stretch (12 ticks < 45) + NACKed address ---
        i2c_slave.stretch_clks = 120
        tx1 = ((0x52 << 1) | 0) << 8 | 0x9B  # 0xA49B -> ACK, ACK (0x0000)
        tx2 = ((0x33 << 1) | 0) << 8 | 0x42  # 0x6642 -> NACK, NACK (0x0003)
        await drv.push_tx(0, [tx1, tx2])

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0005)  # core0_en | cap_en
        await drv.wait_cycles(4500)

        assert i2c_slave.transactions == [(0x52, 0, 0x9B)], (
            f"Expected slave to record [(0x52, 0, 0x9B)], got {i2c_slave.transactions}"
        )
        ack_words = await drv.pop_rx(0, 2)
        assert ack_words == [0x0000, 0x0003], (
            f"Expected I2C ACK/NACK words [0x0000, 0x0003], got {[hex(w) for w in ack_words]}"
        )
        status_p1 = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status_p1 & 0x0440) == 0, (
            f"Expected zero timeout/IRQ[2] after legal stretch, got GLOBAL_STATUS=0x{status_p1:04X}"
        )

        # --- Phase 2: Hung Slave Clock-Stretching WAIT_TO Timeout ---
        i2c_slave.stretch_clks = 0
        i2c_slave.hang_scl = True
        tx_hang = ((0x52 << 1) | 0) << 8 | 0x3C  # 0xA43C
        await drv.push_tx(0, [tx_hang])
        await drv.wait_cycles(2500)

        status_to = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status_to & 0x0040) != 0, (
            f"Expected Core 0 timeout flag (GLOBAL_STATUS[6]) set after hung SCL, got 0x{status_to:04X}"
        )
        assert (status_to & 0x0400) != 0, (
            f"Expected IRQ[2] (GLOBAL_STATUS[10]) set on stretch timeout, got 0x{status_to:04X}"
        )

        # Release hung slave SCL, clear IRQ[2], and verify Core 0 immediately recovers on next frame!
        i2c_slave.hang_scl = False
        await drv.wait_cycles(20)
        await drv.wr_csr(CSR_IRQ_CTRL, 0x0040)  # W1C IRQ[2]

        tx_rec = ((0x52 << 1) | 0) << 8 | 0x7E  # 0xA47E
        await drv.push_tx(0, [tx_rec])
        await drv.wait_cycles(2500)

        assert i2c_slave.transactions == [(0x52, 0, 0x9B), (0x52, 0, 0x7E)], (
            f"Expected post-timeout recovery write (0x52, 0, 0x7E), got {i2c_slave.transactions}"
        )
        rec_ack = await drv.pop_rx(0, 1)
        assert rec_ack == [0x0000], f"Expected ACK 0x0000 on recovery write, got {rec_ack}"

        # Per Section 5, normal WAIT_TO match clears timeout_flag <= 0!
        status_rec = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status_rec & 0x0040) == 0, (
            f"Expected Core 0 timeout_flag cleared to 0 after normal WAIT_TO match, got 0x{status_rec:04X}"
        )

        # Stop Sniffer & decode Capture SRAM
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        events = decode_capture(await drv.rd_cap(wptr), prescaler=1)
        cap_tags = [e["payload"] for e in events if e["kind"] == "cap"]
        assert cap_tags == [0x30, 0x30, 0xE4, 0x30], (
            f"Expected I2C CAP tags [0x30, 0x30, 0xE4 (timeout), 0x30 (recovery)], "
            f"got {[hex(t) for t in cap_tags]}"
        )

        # Final proof of continuous cycle-by-cycle zero push-pull high contention
        assert bus.od_checked_cycles > 5000, f"Expected >5000 checked cycles, got {bus.od_checked_cycles}"
        assert len(bus.od_violations) == 0, f"Open-drain contention violations: {bus.od_violations}"
        dut._log.info(
            f"Verified {bus.od_checked_cycles} continuous cycles with ZERO !(uio_oe & uio_out) violations"
        )
    finally:
        i2c_slave.stop()
        bus.stop()


# ==============================================================================
# Scenario (d): Closed-Loop `JMP X != Y` Live Header-Match ACK-Drop
# ==============================================================================


async def ext_send_2wire_header_frame(
    bus: BusResolver,
    header_byte: int,
    half_clks: int = 30,
) -> int:
    """Drive START + 8-bit header + 9th-clock ACK sample + STOP on open-drain `SDA=0, SCL=1`.

    `half_clks=30` -> 60 sys-clks/bit = 1.0 MHz Fast-Mode Plus wire rate!
    Returns the sampled 9th-clock wire bit (`0` = responder drove ACK, `1` = ACK dropped/NACK).
    """
    # Ensure bus idle (SDA=1, SCL=1)
    bus.set_ext_open_drain(0, False)
    bus.set_ext_open_drain(1, False)
    await ClockCycles(bus.dut.clk, half_clks)

    # START condition: SDA 1->0 while SCL=1, then SCL 1->0
    bus.set_ext_open_drain(0, True)
    await ClockCycles(bus.dut.clk, half_clks)
    bus.set_ext_open_drain(1, True)
    await ClockCycles(bus.dut.clk, half_clks)

    # 8 header bits MSB-first
    for bit_idx in range(7, -1, -1):
        bit = (header_byte >> bit_idx) & 1
        bus.set_ext_open_drain(0, bit == 0)
        await ClockCycles(bus.dut.clk, half_clks)
        bus.set_ext_open_drain(1, False)  # SCL rising edge
        await ClockCycles(bus.dut.clk, half_clks)
        bus.set_ext_open_drain(1, True)   # SCL falling edge

    # 9th clock: release SDA so SISTER Core 0 can conditionally drive in-frame ACK!
    bus.set_ext_open_drain(0, False)
    await ClockCycles(bus.dut.clk, half_clks)

    bus.set_ext_open_drain(1, False)  # 9th SCL rising edge
    await ClockCycles(bus.dut.clk, half_clks // 2)
    ack_wire = bus.get_pin(0)         # Sample live ACK (0) vs dropped ACK (1) on wire!
    await ClockCycles(bus.dut.clk, half_clks - (half_clks // 2))

    bus.set_ext_open_drain(1, True)   # 9th SCL falling edge
    await ClockCycles(bus.dut.clk, half_clks)

    # STOP condition: pull SDA=0 while SCL=0, release SCL=1, then release SDA=1
    bus.set_ext_open_drain(0, True)
    await ClockCycles(bus.dut.clk, half_clks)
    bus.set_ext_open_drain(1, False)
    await ClockCycles(bus.dut.clk, half_clks)
    bus.set_ext_open_drain(0, False)
    await ClockCycles(bus.dut.clk, half_clks)

    return ack_wire


@cocotb.test()
async def test_closed_loop_jmp_x_ne_y_live_header_ack_drop(dut):
    """Scenario (d): Closed-loop `JMP X != Y` real-time header filter driving or dropping 9th-clock ACK."""
    drv, bus = await setup_test(dut, pullup_mask=0x03, od_check_mask=0x01)
    try:
        prog_hdr = assemble_file(PROGRAMS_DIR / "header_match_ack.sister")
        await drv.wr_prog(0, prog_hdr)

        await drv.wr_csr(CSR_PIN_OWNER, pack_pin_owner({0: 1}))  # Core 0 open-drain on SDA (uio[0])
        await drv.wr_csr(CSR_C0_CLKDIV, 2)  # Max 30 MHz tick rate for ~117 ns closed-loop reaction!
        await drv.wr_csr(
            CSR_C0_PIN_CFG1,
            pack_pin_cfg1(out_base=0, set_base=0, in_base=0),
        )
        await drv.wr_csr(
            CSR_C0_PIN_CFG2,
            pack_pin_cfg2(shift_dir=0, out_od=1, out_w=1, set_w=1),
        )
        await drv.wr_csr(CSR_CAP_CTRL, 0x0000)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
        await drv.wait_cycles(8)

        target_header = 0xA6
        await drv.push_tx(0, [target_header])
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0005)  # core0_en | cap_en
        await drv.wait_cycles(30)  # Let Core 0 PULL target_header into Y and arm at frame_wait

        test_headers = [
            (0xA6, 0),  # Exact match -> real-time in-frame ACK driven (SDA == 0)
            (0xA7, 1),  # 1-bit LSB mismatch -> ACK dropped/withheld (SDA == 1) + CAP 0xD0
            (0x26, 1),  # 1-bit MSB mismatch -> ACK dropped/withheld (SDA == 1) + CAP 0xD0
            (0x59, 1),  # Full bitwise inverse -> ACK dropped/withheld (SDA == 1) + CAP 0xD0
            (0xA6, 0),  # Exact match again -> real-time in-frame ACK driven (SDA == 0)
        ]

        observed_acks: list[int] = []
        for hdr, _ in test_headers:
            ack_bit = await ext_send_2wire_header_frame(bus, hdr, half_clks=30)
            observed_acks.append(ack_bit)

        expected_acks = [exp for _, exp in test_headers]
        assert observed_acks == expected_acks, (
            f"Live 9th-clock wire ACK mismatch: expected {expected_acks} (0=ACK,1=DROP), got {observed_acks}"
        )

        # Only the 2 matching 0xA6 frames should be pushed into Core 0 RX FIFO
        matched_rx = await drv.pop_rx(0, 2)
        assert matched_rx == [0x00A6, 0x00A6], (
            f"Expected matched headers [0x00A6, 0x00A6] in RX FIFO, got {[hex(w) for w in matched_rx]}"
        )
        status = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status & 0x0002) != 0, f"Expected Core 0 RX FIFO empty after 2 pops, got 0x{status:04X}"

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        events = decode_capture(await drv.rd_cap(wptr), prescaler=1)
        tags = [e["payload"] for e in events if e["kind"] == "cap"]
        assert tags == [0xA1, 0xD0, 0xD0, 0xD0, 0xA1], (
            f"Expected CAP tags [0xA1, 0xD0, 0xD0, 0xD0, 0xA1], got {[hex(t) for t in tags]}"
        )
        assert len(bus.od_violations) == 0
    finally:
        bus.stop()


# ==============================================================================
# Scenario (e): Bonus Protocol — Dallas/Maxim Overdrive 1-Wire Master + Slave
# ==============================================================================


class SimOverdriveOneWireSlave:
    """Simulated Dallas/Maxim Overdrive 1-Wire Slave on open-drain `DQ=uio[0]`.

    At 60 MHz `clk` (`16.666 ns`/cycle):
      - Reset pulse threshold : >= 1800 clks (>= 30 us; master drives 48.0 us = 2880 clks)
      - Presence response     : wait 180 clks (3.0 us), pull DQ=0 for 960 clks (16.0 us)
      - Write slot decode     : low pulse < 180 clks (< 3.0 us) -> '1', >= 180 clks -> '0'
      - Read slot response    : for '0', hold DQ=0 for 240 clks (4.0 us) from falling edge
    """

    def __init__(self, bus: BusResolver, rom_responses: dict[int, int]) -> None:
        self.bus = bus
        self.rom_responses = dict(rom_responses)
        self.present = True
        self.rx_commands: list[int] = []
        self.running = True

    async def _wait_clks(self, n: int) -> None:
        for _ in range(n):
            if not self.running:
                return
            await FallingEdge(self.bus.dut.clk)

    async def run(self) -> None:
        self.bus.set_ext_open_drain(0, False)
        while self.running:
            # Wait for DQ falling edge
            while self.running and self.bus.get_pin(0) == 1:
                await FallingEdge(self.bus.dut.clk)
            if not self.running:
                break

            # Measure low duration until Master releases DQ (only Master is pulling low right now)
            low_clks = 0
            while self.running and self.bus.get_pin(0) == 0:
                await FallingEdge(self.bus.dut.clk)
                low_clks += 1
            if not self.running:
                break

            if low_clks < 1800:
                continue  # Ignore non-reset pulses when waiting for Reset

            if not self.present:
                continue  # Disconnected slave: emit no Presence pulse!

            # Emit Overdrive Presence pulse: wait 3.0 us (180 clks), pull low 16.0 us (960 clks)
            await self._wait_clks(180)
            self.bus.set_ext_open_drain(0, True)
            await self._wait_clks(960)
            self.bus.set_ext_open_drain(0, False)

            # Receive 8 Write-Bit time slots (LSB-first)
            cmd = 0
            aborted_by_reset = False
            for bit_idx in range(8):
                while self.running and self.bus.get_pin(0) == 1:
                    await FallingEdge(self.bus.dut.clk)
                slot_low = 0
                while self.running and self.bus.get_pin(0) == 0:
                    await FallingEdge(self.bus.dut.clk)
                    slot_low += 1
                if slot_low >= 1800:
                    aborted_by_reset = True
                    break
                bit_val = 1 if slot_low < 180 else 0
                cmd |= bit_val << bit_idx

            if aborted_by_reset or not self.running:
                continue

            self.rx_commands.append(cmd)
            resp = self.rom_responses.get(cmd, 0xFF)

            # Serve 8 Read-Bit time slots (LSB-first)
            for bit_idx in range(8):
                while self.running and self.bus.get_pin(0) == 1:
                    await FallingEdge(self.bus.dut.clk)
                if not self.running:
                    break
                bit_val = (resp >> bit_idx) & 1
                if bit_val == 0:
                    # Hold DQ=0 for 4.0 us (240 clks) from slot initiation falling edge
                    self.bus.set_ext_open_drain(0, True)
                    await self._wait_clks(240)
                    self.bus.set_ext_open_drain(0, False)
                # Wait for DQ to return high at end of read slot before arming for next falling edge
                while self.running and self.bus.get_pin(0) == 0:
                    await FallingEdge(self.bus.dut.clk)

    def stop(self) -> None:
        self.running = False
        self.bus.set_ext_open_drain(0, False)


@cocotb.test()
async def test_bonus_dallas_onewire_master_presence_rw_and_fault(dut):
    """Scenario (e): Dallas Overdrive 1-Wire Master Reset/Presence + Write/Read slots + missing-slave fault."""
    drv, bus = await setup_test(dut, pullup_mask=0x01, od_check_mask=0x01)
    ow_slave = SimOverdriveOneWireSlave(bus, rom_responses={0x33: 0xA5, 0xBE: 0x5C})
    cocotb.start_soon(ow_slave.run())

    try:
        prog_ow = assemble_file(PROGRAMS_DIR / "onewire_master.sister")
        await drv.wr_prog(0, prog_ow)

        await drv.wr_csr(CSR_PIN_OWNER, pack_pin_owner({0: 1}))
        await drv.wr_csr(CSR_C0_CLKDIV, 6)  # 6 clks/tick = 100 ns/tick Overdrive 1-Wire
        await drv.wr_csr(
            CSR_C0_PIN_CFG1,
            pack_pin_cfg1(out_base=0, set_base=0, in_base=0, jmp_pin=0),
        )
        await drv.wr_csr(
            CSR_C0_PIN_CFG2,
            pack_pin_cfg2(shift_dir=1, out_od=1, out_w=1, set_w=1),
        )
        await drv.wr_csr(CSR_CAP_CTRL, 0x0000)
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0018)  # sw_rst_cores | cap_clr
        await drv.wait_cycles(8)

        # --- Sub-scenario 1: Slave present -> 2 back-to-back 1-Wire commands (0x33, 0xBE) ---
        await drv.push_tx(0, [0x0033, 0x00BE])
        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0005)  # core0_en | cap_en
        await drv.wait_cycles(32000)

        assert ow_slave.rx_commands == [0x33, 0xBE], (
            f"1-Wire Slave command decode mismatch: expected [0x33, 0xBE], got {[hex(c) for c in ow_slave.rx_commands]}"
        )
        ow_rx = await drv.pop_rx(0, 2)
        assert ow_rx == [0x00A5, 0x005C], (
            f"1-Wire Master readback mismatch: expected [0x00A5, 0x005C], got {[hex(w) for w in ow_rx]}"
        )
        status_ok = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status_ok & 0x0800) == 0, f"Unexpected missing-presence IRQ[3]: 0x{status_ok:04X}"

        # --- Sub-scenario 2: Disconnect 1-Wire slave -> verify missing-presence detection ---
        ow_slave.present = False
        await drv.push_tx(0, [0x0033])
        await drv.wait_cycles(8000)

        status_fault = await drv.rd_csr(CSR_GLOBAL_STATUS)
        assert (status_fault & 0x0800) != 0, (
            f"Expected IRQ[3] (GLOBAL_STATUS[11]) set when 1-Wire slave disconnected, got 0x{status_fault:04X}"
        )
        assert (status_fault & 0x0002) != 0, (
            f"Expected Core 0 RX FIFO to remain empty on missing presence, got 0x{status_fault:04X}"
        )

        await drv.wr_csr(CSR_GLOBAL_CTRL, 0x0000)
        wptr = await drv.rd_csr(CSR_CAP_WPTR)
        events = decode_capture(await drv.rd_cap(wptr), prescaler=1)
        tags = [e["payload"] for e in events if e["kind"] == "cap"]
        assert tags == [0x10, 0x11, 0x10, 0x11, 0x1E], (
            f"Expected 1-Wire CAP tags [0x10, 0x11, 0x10, 0x11, 0x1E], got {[hex(t) for t in tags]}"
        )
        assert len(bus.od_violations) == 0, f"1-Wire open-drain contention violations: {bus.od_violations}"
    finally:
        ow_slave.stop()
        bus.stop()
