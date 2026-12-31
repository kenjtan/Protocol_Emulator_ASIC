# SPDX-License-Identifier: Apache-2.0
"""SISTER v1.2.2 Host SPI Driver (`SisterHostDriver`).

Implements the Mode-0 (CPOL=0, CPHA=0), MSB-first Host SPI command protocol
specified in `docs/architecture.md` Section 7 for cocotb testbenches targeting
`tt_um_sister`.
"""

from __future__ import annotations

from typing import Any, Sequence

try:
    from cocotb.triggers import ClockCycles
except ImportError:  # pragma: no cover - allows importing constants outside cocotb
    ClockCycles = None  # type: ignore[assignment]

# Host SPI Commands (Section 7)
CMD_WR_CSR = 0x01
CMD_RD_CSR = 0x02
CMD_WR_PROG0 = 0x10
CMD_WR_PROG1 = 0x11
CMD_RD_PROG0 = 0x12
CMD_RD_PROG1 = 0x13
CMD_RD_CAP = 0x20
CMD_PUSH_TX0 = 0x30
CMD_PUSH_TX1 = 0x31
CMD_POP_RX0 = 0x40
CMD_POP_RX1 = 0x41

# 16-Bit CSR Addresses (Section 7)
CSR_GLOBAL_CTRL = 0x00
CSR_GLOBAL_STATUS = 0x01
CSR_PIN_OWNER = 0x02
CSR_IRQ_CTRL = 0x03

CSR_C0_CLKDIV = 0x10
CSR_C0_TIMEOUT = 0x11
CSR_C0_PIN_CFG1 = 0x12
CSR_C0_PIN_CFG2 = 0x13
CSR_C0_DBG = 0x14

CSR_C1_CLKDIV = 0x20
CSR_C1_TIMEOUT = 0x21
CSR_C1_PIN_CFG1 = 0x22
CSR_C1_PIN_CFG2 = 0x23
CSR_C1_DBG = 0x24

CSR_CAP_CTRL = 0x30
CSR_CAP_WPTR = 0x31

# ui_in bit positions (Section 3)
BIT_SCLK = 0
BIT_MOSI = 1
BIT_CS_N = 2
BIT_TRIG = 3


def pack_ui(sclk: int = 0, mosi: int = 0, cs_n: int = 1, trig: int = 0, aux_in: int = 0) -> int:
    """Pack `ui_in[7:0]` signals."""
    return (
        ((sclk & 1) << BIT_SCLK)
        | ((mosi & 1) << BIT_MOSI)
        | ((cs_n & 1) << BIT_CS_N)
        | ((trig & 1) << BIT_TRIG)
        | ((aux_in & 0x0F) << 4)
    )


class SisterHostDriver:
    """Async cocotb Mode-0 Host SPI driver for `tt_um_sister`.

    Defaults match `test/test.py` at 60 MHz system clock:
    - ``half_period_clks = 6`` -> 12 sys-clks/bit = 5.0 MHz SCLK (<= 5 MHz).
    - ``cs_margin_clks = 4`` -> >= 4 sys-clks CS_N setup, hold, and inter-frame idle.
    """

    def __init__(
        self,
        dut: Any,
        half_period_clks: int = 6,
        cs_margin_clks: int = 4,
    ) -> None:
        if half_period_clks < 6:
            raise ValueError(
                f"half_period_clks must be >= 6 (<= 5 MHz SPI at 60 MHz sys_clk), got {half_period_clks}"
            )
        if cs_margin_clks < 4:
            raise ValueError(
                f"cs_margin_clks must be >= 4 sys-clks for 2-FF CS_N sync margin, got {cs_margin_clks}"
            )
        self.dut = dut
        self.half_period_clks = half_period_clks
        self.cs_margin_clks = cs_margin_clks

    def _upper_ui_bits(self) -> int:
        """Preserve `ui_in[7:3]` (EXT_TRIG / AUX_IN) if currently resolved, else 0."""
        try:
            return int(self.dut.ui_in.value) & 0xF8
        except ValueError:
            return 0

    def _drive_spi(self, sclk: int, mosi: int, cs_n: int, upper: int) -> None:
        low = ((sclk & 1) << BIT_SCLK) | ((mosi & 1) << BIT_MOSI) | ((cs_n & 1) << BIT_CS_N)
        self.dut.ui_in.value = upper | low

    @staticmethod
    def _validate_core(core: int) -> int:
        if core not in (0, 1):
            raise ValueError(f"core must be 0 or 1, got {core}")
        return core

    @staticmethod
    def _validate_u8(val: int, name: str) -> int:
        if not (0 <= val <= 0xFF):
            raise ValueError(f"{name} must be in 0..255, got {val}")
        return val

    @staticmethod
    def _validate_u16(val: int, name: str) -> int:
        if not (0 <= val <= 0xFFFF):
            raise ValueError(f"{name} must be in 0..0xFFFF, got {val}")
        return val

    async def wait_cycles(self, n: int) -> None:
        """Wait `n` rising edges of `dut.clk`."""
        if n < 0:
            raise ValueError(f"n must be >= 0, got {n}")
        if n == 0:
            return
        if ClockCycles is None:  # pragma: no cover
            raise RuntimeError("cocotb is required to call wait_cycles()")
        await ClockCycles(self.dut.clk, n)

    async def spi_xfer(self, tx_bytes: Sequence[int]) -> list[int]:
        """Perform a Mode-0 (CPOL=0, CPHA=0), MSB-first SPI frame."""
        if ClockCycles is None:  # pragma: no cover
            raise RuntimeError("cocotb is required to call spi_xfer()")

        rx_bytes: list[int] = []
        upper = self._upper_ui_bits()

        # Assert CS_N low with SCLK low and hold for CS_N setup margin.
        self._drive_spi(sclk=0, mosi=0, cs_n=0, upper=upper)
        await ClockCycles(self.dut.clk, self.cs_margin_clks)

        for byte in tx_bytes:
            b = byte & 0xFF
            rx = 0
            for bit_idx in range(7, -1, -1):
                mosi = (b >> bit_idx) & 1
                upper = self._upper_ui_bits()
                self._drive_spi(sclk=0, mosi=mosi, cs_n=0, upper=upper)
                await ClockCycles(self.dut.clk, self.half_period_clks)

                # Sample MISO (uo_out[0]) at SCLK rising edge (Mode 0).
                miso = int(self.dut.uo_out.value) & 1
                rx = (rx << 1) | miso

                upper = self._upper_ui_bits()
                self._drive_spi(sclk=1, mosi=mosi, cs_n=0, upper=upper)
                await ClockCycles(self.dut.clk, self.half_period_clks)

            rx_bytes.append(rx)

        # Return SCLK low, hold CS_N margin, deassert CS_N high, hold idle margin.
        upper = self._upper_ui_bits()
        self._drive_spi(sclk=0, mosi=0, cs_n=0, upper=upper)
        await ClockCycles(self.dut.clk, self.cs_margin_clks)

        upper = self._upper_ui_bits()
        self._drive_spi(sclk=0, mosi=0, cs_n=1, upper=upper)
        await ClockCycles(self.dut.clk, self.cs_margin_clks)

        return rx_bytes

    async def wr_csr(self, addr: int, val: int) -> None:
        """Write 16-bit value `val` to CSR `addr` (`WR_CSR`, 0x01)."""
        addr = self._validate_u8(addr, "addr")
        val = self._validate_u16(val, "val")
        await self.spi_xfer([CMD_WR_CSR, addr, (val >> 8) & 0xFF, val & 0xFF])

    async def rd_csr(self, addr: int) -> int:
        """Read 16-bit value from CSR `addr` (`RD_CSR`, 0x02)."""
        addr = self._validate_u8(addr, "addr")
        rx = await self.spi_xfer([CMD_RD_CSR, addr, 0x00, 0x00, 0x00])
        return (rx[3] << 8) | rx[4]

    async def wr_prog(self, core: int, words: Sequence[int], start_addr: int = 0) -> None:
        """Burst-write 16-bit instruction `words` into Core 0/1 Program SRAM (`WR_PROG0`/`1`)."""
        core = self._validate_core(core)
        start_addr = self._validate_u8(start_addr, "start_addr")
        if not words:
            return
        cmd = CMD_WR_PROG0 if core == 0 else CMD_WR_PROG1
        payload = [cmd, start_addr]
        for w in words:
            w = self._validate_u16(w, "word")
            payload.append((w >> 8) & 0xFF)
            payload.append(w & 0xFF)
        await self.spi_xfer(payload)

    async def rd_prog(self, core: int, count: int, start_addr: int = 0) -> list[int]:
        """Burst-read `count` 16-bit words from Core 0/1 Program SRAM (`RD_PROG0`/`1`)."""
        core = self._validate_core(core)
        start_addr = self._validate_u8(start_addr, "start_addr")
        if count < 0:
            raise ValueError(f"count must be >= 0, got {count}")
        if count == 0:
            return []
        cmd = CMD_RD_PROG0 if core == 0 else CMD_RD_PROG1
        payload = [cmd, start_addr, 0x00] + [0x00] * (2 * count)
        rx = await self.spi_xfer(payload)
        return [(rx[3 + 2 * i] << 8) | rx[4 + 2 * i] for i in range(count)]

    async def rd_cap(self, count: int, start_addr: int = 0) -> list[int]:
        """Burst-read `count` 16-bit records from Capture SRAM (`RD_CAP`, 0x20)."""
        start_addr = self._validate_u8(start_addr, "start_addr")
        if count < 0:
            raise ValueError(f"count must be >= 0, got {count}")
        if count == 0:
            return []
        payload = [CMD_RD_CAP, start_addr, 0x00] + [0x00] * (2 * count)
        rx = await self.spi_xfer(payload)
        return [(rx[3 + 2 * i] << 8) | rx[4 + 2 * i] for i in range(count)]

    async def push_tx(self, core: int, words: int | Sequence[int]) -> None:
        """Push one or more 16-bit words to Core 0/1 TX FIFO (`PUSH_TX0`/`1`)."""
        core = self._validate_core(core)
        word_list = [words] if isinstance(words, int) else list(words)
        if not word_list:
            return
        cmd = CMD_PUSH_TX0 if core == 0 else CMD_PUSH_TX1
        payload = [cmd]
        for w in word_list:
            w = self._validate_u16(w, "word")
            payload.append((w >> 8) & 0xFF)
            payload.append(w & 0xFF)
        await self.spi_xfer(payload)

    async def pop_rx(self, core: int, count: int = 1) -> list[int]:
        """Burst-pop `count` 16-bit words from Core 0/1 RX FIFO (`POP_RX0`/`1`)."""
        core = self._validate_core(core)
        if count < 0:
            raise ValueError(f"count must be >= 0, got {count}")
        if count == 0:
            return []
        cmd = CMD_POP_RX0 if core == 0 else CMD_POP_RX1
        # Wire format: [CMD] [DUMMY] [HI_OUT] [LO_OUT] ...
        payload = [cmd, 0x00] + [0x00] * (2 * count)
        rx = await self.spi_xfer(payload)
        return [(rx[2 + 2 * i] << 8) | rx[3 + 2 * i] for i in range(count)]
