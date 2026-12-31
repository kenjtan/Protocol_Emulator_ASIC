# SISTER v1.2.2 Python Toolchain (`sw/`)

Host-side toolchain for assembling `.sister` microcode, driving `tt_um_sister` over Mode-0 Host SPI in cocotb, and decoding 16-bit Capture SRAM dumps.

---

## Importing `sw` from `test/*.py`

Add this exact 2-line repo-root `sys.path` header at the top of any `test/*.py` testbench before importing from `sw`:

```python
import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
```

Example:

```python
import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from sw.assembler import assemble
from sw.host_driver import SisterHostDriver, CSR_GLOBAL_CTRL, CSR_CAP_WPTR
from sw.log_analyzer import decode_capture
```

---

## `.sister` Assembly Syntax (`sw/assembler.py`)

Each instruction encodes to one 16-bit word: `{OP[2:0], SIDE, DELAY[3:0], OPERAND[7:0]}`.

- **Comments:** `;`, `#`, or `//` to end of line (`;` is canonical).
- **Case:** Mnemonics, register/condition names, and modifiers are case-insensitive; label names are case-sensitive (`[A-Za-z_][A-Za-z0-9_]*`).
- **Labels:** `label:` on its own line or preceding an instruction (`loop: PULL`). Duplicate labels raise `ValueError`.
- **Optional Suffix Modifiers (all opcodes):**
  - `SIDE <0|1>` (or `SIDE=<0|1>`) sets bit `[12]` (default `0`).
  - `[<0..15>]` sets 4-bit post-execution `DELAY` in bits `[11:8]` (default `0`; total ticks = `1 + DELAY`).
  - Both may appear in either order at the end of an instruction, e.g. `OUT PINS, 1 SIDE 1 [3]` or `SET PINS, 0 [2] SIDE 0`.
- **Program Capacity:** Maximum 256 instructions (`256×16` Program SRAM).
- **Integer Literals:** Decimal (`42`, `-4`, `+3`), hex (`0x42`), binary (`0b1010`), or octal (`0o7`).

### All 8 Opcodes

| `OP` | Mnemonic | Syntax | Canonical Example | Encoding / Notes |
| :--- | :--- | :--- | :--- | :--- |
| `000` | **`JMP`** | `JMP <target>` or `JMP <COND>, <target>` | `JMP X--, loop` | `COND`: `ALWAYS` (`000`), `X--` (`001`), `Y--` (`010`), `X!=Y` / `X != Y` (`011`), `PIN==1` / `PIN` (`100`), `PIN==0` / `!PIN` (`101`), `TIMEOUT` (`110`), `OSR_EMPTY` (`111`). `<target>` is either a label (`REL5 = target_pc - instr_pc`) or a signed integer relative offset (`-16..+15`). |
| `001` | **`OUT`** | `OUT <DST>, <N>` | `OUT PINS, 1 SIDE 1 [3]` | `DST`: `PINS`, `PINDIRS`, `X`, `Y`, `NULL`. Shift width `N` must be in `{1, 2, 4, 8}` (`SH_CODE` `00..11`). |
| `010` | **`IN`** | `IN <SRC>, <N>` | `IN PINS, 1` | `SRC`: `PINS`, `X`, `Y`, `ZERO`. Shift width `N` must be in `{1, 2, 4, 8}` (`SH_CODE` `00..11`). |
| `011` | **`SET`** | `SET <DST>, <IMM5>` | `SET PINDIRS, 1` | `DST`: `PINS`, `PINDIRS`, `X`, `Y`, `IRQ_SET`, `IRQ_CLR`. `IMM5` in `0..31`. |
| `100` | **`WAIT_TO`** | `WAIT_TO <POL>, <PIN\|IRQ>, <IDX> [, <TO_EN>]` | `WAIT_TO 1, PIN, 0` | `POL` in `{0, 1}`. `PIN` index in `0..7`; `IRQ` index in `0..3`. Optional `<TO_EN>` is `1`/`TIMEOUT` or `0`/`NOTIMEOUT` (defaults to `1` for `WAIT_TO`; alias `WAIT <POL>, <PIN\|IRQ>, <IDX>` defaults `TO_EN=0`). Space-separated form (`WAIT_TO 1 PIN 0`) is also accepted. |
| `101` | **`FIFO`** | `PULL [BLOCK\|NOBLOCK]` / `PUSH [BLOCK\|NOBLOCK]` (or `FIFO PULL\|PUSH [BLOCK\|NOBLOCK]`) | `PULL` | `PULL` (`DIR=0`) and `PUSH` (`DIR=1`) default to `BLOCK` (`BLK=1`). Use `NOBLOCK` for `BLK=0`. |
| `110` | **`MOV`** | `MOV <DST>, [<MOD>]<SRC>` | `MOV ISR, OSR` | `DST`/`SRC`: `PINS`, `X`, `Y`, `OSR`, `ISR`, `NULL`. `MOD`: copy (none, `00`), invert (`~SRC` / `!SRC` / `INV(SRC)`, `01`), 16-bit bit-reverse (`::SRC` / `REV(SRC)`, `10`). Convenience alias `NOP` encodes `MOV Y, Y` (`0xC042`). |
| `111` | **`CAP`** | `CAP <TAG>` | `CAP 0x42` | `TAG` in `0..255` (`0xFF` is reserved by the hardware sniffer for timestamp wrap markers). |

### Signed `JMP` Offsets, Labels, `SIDE`, and `[DELAY]` Example

```sister
loop:
    PULL                  ; DIR=0, BLK=1 -> 0xA040
    MOV ISR, OSR          ; DST=ISR, SRC=OSR -> 0xC083
    PUSH SIDE 1 [2]       ; DIR=1, BLK=1, SIDE=1, DELAY=2 -> 0xB2C0
    CAP 0x42              ; TAG=0x42 -> 0xE042
    JMP loop              ; label: REL5 = 0 - 4 = -4 -> 0x001C
    JMP TIMEOUT, -1       ; signed relative offset (-16..+15) -> 0x00DF
```

### Validation (`ValueError`)

`assemble()` raises `ValueError` for:
- `JMP` relative offset `REL5` outside `-16..+15` (whether from a label or signed integer literal)
- Undefined or duplicate labels
- `OUT` / `IN` shift width not in `{1, 2, 4, 8}`
- `SET` `IMM5` outside `0..31`
- `DELAY` outside `0..15` or `SIDE` not in `{0, 1}`
- `CAP` `TAG` outside `0..255`
- `WAIT_TO` `POL` not in `{0, 1}`, `PIN` index outside `0..7`, or `IRQ` index outside `0..3`
- Unknown mnemonics, operands, or programs exceeding 256 instructions

---

## Python API Reference

### 1. `sw/assembler.py`

```python
def assemble(src: str) -> list[int]
def assemble_with_labels(src: str) -> tuple[list[int], dict[str, int]]
def assemble_file(path: str | pathlib.Path) -> list[int]
```

**CLI:**

```bash
python -m sw.assembler program.sister [-o out.hex] [--format hex|mem|py|bin]
```

- `hex` (default): one `0xXXXX` word per line
- `mem`: one `XXXX` hex word per line (Verilog `$readmemh`)
- `py`: Python list literal `[0xXXXX, ...]`
- `bin`: raw big-endian 16-bit binary stream

---

### 2. `sw/host_driver.py`

Mode-0 (CPOL=0, CPHA=0), MSB-first Host SPI driver for cocotb testbenches targeting `tt_um_sister`. Preserves `ui_in[7:3]` (`EXT_TRIG` / `AUX_IN`) across SPI frames.

**Timing Defaults (at 60 MHz `clk`):**
- `half_period_clks = 6` (12 sys-clks/bit = 5.0 MHz SCLK; enforces `>= 6`, i.e. `<= 5 MHz`)
- `cs_margin_clks = 4` (enforces `>= 4` sys-clks for `CS_N` assert setup, deassert hold, and inter-frame idle)

```python
class SisterHostDriver:
    def __init__(self, dut: Any, half_period_clks: int = 6, cs_margin_clks: int = 4) -> None
    async def wait_cycles(self, n: int) -> None
    async def spi_xfer(self, tx_bytes: Sequence[int]) -> list[int]
    async def wr_csr(self, addr: int, val: int) -> None
    async def rd_csr(self, addr: int) -> int
    async def wr_prog(self, core: int, words: Sequence[int], start_addr: int = 0) -> None
    async def rd_prog(self, core: int, count: int, start_addr: int = 0) -> list[int]
    async def rd_cap(self, count: int, start_addr: int = 0) -> list[int]
    async def push_tx(self, core: int, words: int | Sequence[int]) -> None
    async def pop_rx(self, core: int, count: int = 1) -> list[int]
```

**Exported Constants & Helper:**
- Commands: `CMD_WR_CSR` (`0x01`), `CMD_RD_CSR` (`0x02`), `CMD_WR_PROG0` (`0x10`), `CMD_WR_PROG1` (`0x11`), `CMD_RD_PROG0` (`0x12`), `CMD_RD_PROG1` (`0x13`), `CMD_RD_CAP` (`0x20`), `CMD_PUSH_TX0` (`0x30`), `CMD_PUSH_TX1` (`0x31`), `CMD_POP_RX0` (`0x40`), `CMD_POP_RX1` (`0x41`).
- CSRs: `CSR_GLOBAL_CTRL` (`0x00`), `CSR_GLOBAL_STATUS` (`0x01`), `CSR_PIN_OWNER` (`0x02`), `CSR_IRQ_CTRL` (`0x03`), `CSR_C0_CLKDIV`..`CSR_C0_DBG` (`0x10`..`0x14`), `CSR_C1_CLKDIV`..`CSR_C1_DBG` (`0x20`..`0x24`), `CSR_CAP_CTRL` (`0x30`), `CSR_CAP_WPTR` (`0x31`).
- Pin helper: `pack_ui(sclk=0, mosi=0, cs_n=1, trig=0, aux_in=0) -> int`.

---

### 3. `sw/log_analyzer.py`

Decodes 16-bit Capture SRAM records (`{1b type, 7b dt_sat, 8b payload}`).

```python
PRESCALER_DIVS: dict[int, int] = {0: 1, 1: 8, 2: 64, 3: 512}
PRESCALER_CODES: dict[int, int] = {1: 0, 8: 1, 64: 2, 512: 3}

def prescaler_from_code(code: int) -> int
def decode_record(word: int) -> dict[str, Any]
def decode_capture(
    words: Sequence[int],
    prescaler: int = 1,
    clk_hz: float = 60_000_000.0,
    fold_wraps: bool = True,
) -> list[dict[str, Any]]
def format_timeline(events: Sequence[dict[str, Any]]) -> str
```

**Parameters & Prescaler Units:**
- `prescaler` takes the **divisor** in `{1, 8, 64, 512}` (not the 2-bit CSR code; call `prescaler_from_code(code)` to convert `CAP_CTRL[9:8]` values `0..3`). Passing any other value raises `ValueError`.
- `clk_hz` defaults to `60_000_000.0` (60 MHz).

**`TAG=0xFF` Wrap Handling (`fold_wraps`):**
- **Default (`fold_wraps=True`):** `type == 1` and `payload == 0xFF` wrap markers are **folded** (not emitted as separate items). Each folded wrap's 7-bit `dt_raw` value is accumulated into the following non-wrap event's `dt_ticks`, `dt_cycles`, `t_ticks`, `t_cycles`, `t_ns`, and increments its `wraps_folded` count. Any trailing wraps after the last non-wrap event are not emitted.
- **Raw mode (`fold_wraps=False`):** `TAG=0xFF` records are **emitted** with `kind == "wrap"` and `wraps_folded == 0`.

**`decode_capture()` Return Schema (`list[dict[str, Any]]`):**

Each dictionary in the returned list has the following exact keys and units:

| Key | Type | Units / Meaning |
| :--- | :--- | :--- |
| `index` | `int` | 0-based index of this record in the input `words` sequence |
| `raw` | `int` | Raw 16-bit Capture SRAM word (`0x0000..0xFFFF`) |
| `type` | `int` | Record bit `[15]`: `0` = bus edge snapshot, `1` = `CAP` tag (or wrap) |
| `kind` | `str` | `"edge"`, `"cap"`, or `"wrap"` (`"wrap"` only emitted when `fold_wraps=False`) |
| `payload` | `int` | 8-bit payload (`uio_in[7:0]` for `"edge"`, 8-bit `TAG` for `"cap"`, `0xFF` for `"wrap"`) |
| `dt_raw` | `int` | Raw 7-bit `dt_sat` field `[14:8]` from this record (`0..127` prescaled ticks) |
| `dt_ticks` | `int` | Delta since previous emitted event in **prescaled ticks** (includes folded wraps) |
| `dt_cycles` | `int` | Delta since previous emitted event in **system clock cycles** (`dt_ticks * prescaler`) |
| `t_ticks` | `int` | Cumulative timestamp from capture start in **prescaled ticks** |
| `t_cycles` | `int` | Cumulative timestamp from capture start in **system clock cycles** (`t_ticks * prescaler`) |
| `t_ns` | `float` | Cumulative timestamp from capture start in **nanoseconds** (`t_cycles * 1e9 / clk_hz`) |
| `saturated` | `bool` | `True` if `kind != "wrap"` and `dt_raw == 127` (7-bit delta counter saturated) |
| `wraps_folded` | `int` | Number of `TAG=0xFF` wrap records folded directly ahead of this event (`0` if `fold_wraps=False`) |

**`decode_record(word)` Return Schema (`dict[str, Any]`):**
Returns `{"raw": int, "type": int, "kind": str, "dt_raw": int, "payload": int}`.

**CLI:**

```bash
python -m sw.log_analyzer dump.hex [-p 1|8|64|512] [--clk-hz 60000000] [--keep-wraps] [--json]
```
