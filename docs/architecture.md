# SISTER v1.2.2 — Architecture & RTL Specification

**SISTER** (*Serial Interface Stress-Testing and Emulation Runner*) is an open-source, reprogrammable digital ASIC for post-silicon validation, serial protocol emulation, nanosecond-accurate fault injection, and simultaneous timestamped event capture.

* **Competition:** Jane Street Protocol Emulator ASIC Competition (Submission Deadline: January 18, 2027)
* **Target Process & Shuttle:** IHP 130nm `SG13CMOS5L` via Tiny Tapeout (March 2027 shuttle)
* **Die Budget:** `8×4` tiles (32 tiles, \~202 µm × 155 µm per tile, \~1.0 mm² nominal)
* **Clocking:** Strictly single-clock synchronous design (**60 MHz** target from Tiny Tapeout RP2350 demo board; **48–50 MHz** STA fallback; `rst_n` is the sole chip-wide asynchronous reset)
* **Spec Status:** **v1.2.2 — Blind-DV Frozen Spec** — Basic SystemVerilog `.sv` (`logic`, `always_ff`, `always_comb`; no `package`/`import`/`struct`/`enum`) + `sister_defs.vh` + `sram_bb.v` for clean `iverilog -g2012`, Yosys, and LibreLane compatibility

---

## 1. Design Philosophy & Capabilities

Rather than hardcoding separate fixed-function UART, SPI, and I2C peripherals, SISTER implements **two identical, cycle-accurate programmable Active Cores** alongside a **dedicated 60 MHz Passive Sniffer**, backed by **three identical `256×16` IHP SRAM macros**.

### Core Capabilities

1. **Reprogrammable Protocol Emulation (Standard & Non-Standard):** Supports UART (full-duplex, arbitrary baud and 5–9+ bit frames), SPI Modes 0–3 (arbitrary word widths such as 12-bit/24-bit ADC frames or 3-wire half-duplex), I2C (100/400 kHz–1 MHz open-drain master or slave), plus post-silicon custom protocols (1-Wire, PS/2, SMBus, proprietary handshakes) via reloadable microcode.
2. **Deterministic Fault Injection:** Reuses the Active Cores with modified microcode to inject corrupted UART stop bits, off-spec baud drift, shortened `CS_N` setup/hold windows, runt SPI clocks, missing I2C ACKs, stuck-low lines, and extended clock-stretching timeouts.
3. **Closed-Loop Real-Time Reaction:** Hardware `JMP X != Y` pattern matching lets an Active Core sample live header bits, compare them in \~50–80 ns, and conditionally flip a subsequent bit or drop an exact ACK (in Responder, Man-in-the-Middle, or Open-Drain I2C topologies).
4. **Simultaneous 60 MHz Timestamped Capture:** The Passive Sniffer records masked bus edge transitions and explicit `CAP` event tags into dedicated Capture SRAM without stalling either Active Core. Offline Python host software reconstructs waveforms and decodes protocols.

### How SISTER Differs from RP2040 PIO

While inspired by RP2040 PIO's cycle-accurate execution model, SISTER adds hardware primitives purpose-built for silicon validation:

| Feature | RP2040 PIO | SISTER v1.2.2 ASIC |
| :--- | :--- | :--- |
| **Program Storage** | 32 instructions shared across 4 state machines | **256 instructions per core** (2× dedicated `256×16` SRAM macros) |
| **Hang Protection** | None (`WAIT` stalls indefinitely on hung DUT) | **Hardware `WAIT_TO`** with `CORE_TIMEOUT` CSR and `JMP TIMEOUT` |
| **Parallel Sniffer** | None (requires burning SM + DMA + RAM) | **Dedicated 60 MHz Passive Sniffer + `256×16` Capture SRAM** |
| **Fault Event Tagging** | None | **Native `CAP` opcode** stamps `{type, Δt, TAG}` at the fault cycle |
| **Open-Drain & Ownership** | Manual software pin-direction discipline | **Hardware `PIN_OWNER` mux + `out_od`/`side_pindir` open-drain logic** |

---

## 2. Top-Level Architecture & Dataflow

### System Topology

`Laptop (Python Assembler & Log Analyzer)` ↔ USB ↔ `RP2350 Host (Tiny Tapeout Demo Board)` ↔ Mode-0 SPI (4 pins) ↔ **`SISTER ASIC` (`tt_um_sister`, 8×4 tiles, 60 MHz)** ↔ Unified `uio[7:0]` DUT Bus (+ external Pmods for I2C pull-ups/transceivers) ↔ `DUT / Target`.

### Five Hardware Arbitration & Routing Rules

1. **Single-Port SRAM Ownership Mux (Zero Contention):**
   * `Prog SRAM 0`: Owned by Host SPI (`WR_PROG0` / `RD_PROG0`) when `core_run[0] == 0`; owned by `u_core0` (read-only) when `core_run[0] == 1`.
   * `Prog SRAM 1`: Owned by Host SPI (`WR_PROG1` / `RD_PROG1`) when `core_run[1] == 0`; owned by `u_core1` (read-only) when `core_run[1] == 1`.
   * `Capture SRAM`: Owned by `u_sniffer` (write-only) when `cap_run == 1`; owned by Host SPI (`RD_CAP`) when `cap_run == 0`.
2. **Start & External Trigger Gate:**
   * `core_run[i] = core_en[i] & (~ext_trig_en | trig_fired)` (and `cap_run = cap_en & (~ext_trig_en | trig_fired)`).
   * When `ext_trig_en == 1`, `core_en`/`cap_en` arm the engines; the rising edge of 2-FF-synced `EXT_TRIG` (`ui_in[3]`) latches `trig_fired <= 1`, releasing all armed engines on the exact same clock edge. `trig_fired` clears on `sw_rst_cores` or writing `ext_trig_en = 0`.
3. **Contention-Free Pin Router (`sister_pin_router`):**
   * Each bidirectional pin `uio[k]` (`k = 0..7`) has a 2-bit `PIN_OWNER` field (`00`=Disabled/Hi-Z, `01`=Core 0, `10`=Core 1, `11`=Reserved/Hi-Z). Core 0 and Core 1 can never short-circuit the same pin.
   * All `uo_out[7:0]`, `uio_out[7:0]`, and `uio_oe[7:0]` outputs are **registered** at the top level (`tt_um_sister`) to protect 60 MHz timing closure.
4. **Single-Clock Input Synchronization:**
   * `SPI_SCLK`, `SPI_MOSI`, `SPI_CS_N`, `EXT_TRIG`, and `uio_in[7:0]` all pass through **2-stage flip-flop synchronizers** into the 60 MHz `clk` domain. `SPI_SCLK` is **never** used as a clock, `rst_n` is the only asynchronous reset, and the `SPI_CS_N` 2-FF synchronizer resets to `1'b1`.
5. **Documented Performance Envelope:**
   * Input sync (2–3 cycles = 33–50 ns) + registered output (1 cycle = 16.7 ns) yields \~50–67 ns closed-loop reaction time.
   * **Core Tick Rate:** Max **30 MHz** (`CLKDIV >= 2` enforced in hardware).
   * **UART:** 300 baud to multi-Mbps (full-duplex across Core 0 + Core 1).
   * **I2C:** 100 kHz, 400 kHz, and 1 MHz Fast-Mode Plus (open-drain with external pull-ups).
   * **SPI Master:** Up to **15 MHz** (1 half-period per 30 MHz core tick).
   * **SPI Slave:** Up to **\~5–7 MHz** (bounded by 2-FF input sync + registered output round-trip).
   * **Host SPI Loader:** Up to **\~5–6 MHz** (<1 ms to load all 512 bytes of a Program SRAM).

---

## 3. 24-Pin Allocation & Physical Floorplan Constraints

### Tiny Tapeout Pinout

| Physical Pins | Signal Name | Direction | Description |
| :--- | :--- | :--- | :--- |
| `ui_in[0]` | `SPI_SCLK` | Input (2-FF synced) | Host SPI clock (oversampled/edge-detected at 60 MHz) |
| `ui_in[1]` | `SPI_MOSI` | Input (2-FF synced) | Host SPI data in |
| `ui_in[2]` | `SPI_CS_N` | Input (2-FF synced, resets `1`) | Host SPI active-low chip select (`1` synchronously resets byte FSM) |
| `ui_in[3]` | `EXT_TRIG` | Input (2-FF synced) | Optional external hardware start trigger (rising edge) |
| `ui_in[7:4]` | `AUX_IN[3:0]` | Input | Reserved / spare inputs |
| `uo_out[0]` | `SPI_MISO` | Output (registered) | Host SPI data out |
| `uo_out[1]` | `CORE0_ACTIVE` | Output (registered) | High when Core 0 is in `PREFETCH` or `RUN` |
| `uo_out[2]` | `CORE1_ACTIVE` | Output (registered) | High when Core 1 is in `PREFETCH` or `RUN` |
| `uo_out[3]` | `CAP_ALERT` | Output (registered) | High when `cap_full OR cap_ovf` |
| `uo_out[4]` | `C0_RX_VALID` | Output (registered) | High when Core 0 RX FIFO is non-empty |
| `uo_out[5]` | `C1_RX_VALID` | Output (registered) | High when Core 1 RX FIFO is non-empty |
| `uo_out[7:6]` | `IRQ_DBG[1:0]` | Output (registered) | Live mirror of shared `IRQ[1:0]` sync flags |
| `uio[7:0]` | `DUT_IO[7:0]` | Bidir (2-FF in / reg out) | Unified 8-bit DUT protocol bus (Cores + Sniffer) |

### IHP `SG13CMOS5L` SRAM Macro Rules (`RM_IHPSG13_1P_256x16_c2_bm_bist`)

* **Macro count & footprint:** 3 identical instances (`u_sram_p0`, `u_sram_p1`, `u_sram_cap`), each `236.8 µm × 118.78 µm`.
* **Floorplan:** Place all 3 macros along **one edge** (bottom or left) with orientation `N` or `FS` (pins facing standard-cell logic), aligned to `x = 3.36 + n × 11.24 µm` for Tiny Tapeout's `ExtendPowerStripes` PDN plugin, leaving **≥40–60 µm routing channels** between macros and one contiguous standard-cell sea.
* **Mandatory pin tie-offs:**
  * `A_BM = 16'hFFFF` (active-high write bit-mask; `0` silently disables writes!)
  * `A_DLY = 1'b1` (required by Tiny Tapeout CMOS5L SRAM example)
  * All `A_BIST_*` inputs tied to `0` (`A_BIST_EN = 1'b0`, etc.)
  * Drive all SRAM address, data, and control inputs from **registers** to meet timing and transition limits.
* **Blackbox vs. Simulation:** Guard `src/sram_bb.v` with `` `ifndef SIM `` so Yosys/LibreLane sees the `(* blackbox *)` declaration while `iverilog`/`cocotb` compiles `test/sram_model/` with `-DSIM -DFUNCTIONAL`.

---

## 4. Active Core Microarchitecture (`sister_core`)

Two identical instances (`u_core0`, `u_core1`) are instantiated in `tt_um_sister`.

### Registered-Address Fetch & Startup FSM (`IDLE → PREFETCH → RUN`)

To guarantee 100% registered SRAM inputs (`A_ADDR` driven directly by the `PC` flip-flop) with zero combinational setup paths into the SRAM macro:

* **Direct SRAM Execution (No Extra `IR` FF):** `u_core` drives `sram_addr = PC` (registered) and decodes directly from SRAM `A_DOUT` (the SRAM's internal output latch acts as the instruction register, keeping total fetch latency at **exactly 1 system clock**).
* **Mandatory `CLKDIV >= 2` Floor:** Any CSR value `CORE_CLKDIV < 2` is clamped to `2` in hardware (max **30 MHz** core tick rate). When `PC` updates (`PC <= PC + 1` or `PC <= branch_target`) on `tick_en` at cycle $T$, the registered `PC` drives `sram_addr` on cycle $T+1$, and the new instruction `MEM[PC]` is guaranteed valid on `A_DOUT` before the next `tick_en` (at cycle $T+2$ or later).
* **Zero-Jitter Branching:** Because `CLKDIV >= 2` always provides at least 1 full system clock between `PC` update and the next `tick_en`, **every sequential step and every taken `JMP` completes with zero extra `CLKDIV` ticks and zero branch jitter**.
* **Startup & Reset Semantics:**
  * **`IDLE`:** `PC <= pc_start`, `div_cnt <= 16'd0`, `delay_cnt <= 4'd0`, `timeout_flag <= 1'b0`.
  * **`PREFETCH` (1 system clock):** On rising edge of `core_run` (or `sw_rst_cores` while running), `PC` holds `pc_start` with SRAM read enabled (`A_MEN = 1`, `A_WEN = 0`) for 1 system clock (60 MHz) so `MEM[pc_start]` appears on `A_DOUT` before `RUN` begins. Both cores enter `PREFETCH` on the same clock edge, preserving exact dual-core phase lock.
  * **`RUN`:** Executes on every `tick_en` pulse from `CLKDIV` (starting immediately on the first cycle of `RUN`).
  * **`sw_rst_cores` vs. `core_en`:** Pulsing `GLOBAL_CTRL[3]` (`sw_rst_cores`) resets Core 0/1 architectural registers (`PC`, `X`, `Y`, `OSR`, `ISR`, `timeout_flag`), flushes all TX/RX FIFOs, clears per-core pin router outputs/directions, clears `trig_fired`, and clears shared `IRQ[3:0]`. Toggling `core_en` `0 → 1` *without* `sw_rst_cores` preserves preloaded TX FIFO entries while still starting cleanly via `IDLE → PREFETCH → RUN`.

### Internal Core State

* `PC[7:0]`: 8-bit Program Counter (`0..255`, drives `sram_addr` directly).
* `X[15:0]`, `Y[15:0]`: 16-bit scratch, loop counter, and pattern-match registers.
* `OSR[15:0]` + `osr_cnt[4:0]`: Output Shift Register + remaining-bit counter (reset to `16` on `PULL` or `MOV OSR, src`).
* `ISR[15:0]` + `isr_cnt[4:0]`: Input Shift Register + shifted-bit counter (reset to `0` on `PUSH` or `MOV ISR, src`).
* `u_tx_fifo`, `u_rx_fifo`: Parameterized **4-deep × 16-bit** flip-flop FIFOs (`sister_fifo.sv`, 256 FFs total across both cores).
* `timeout_cnt[15:0]` + `timeout_flag`: Hardware watchdog for `WAIT_TO`.

---

## 5. SISTER ISA v1.2.2 Complete Specification

### Uniform 16-Bit Instruction Format

Every instruction is 16 bits wide:

* **`[15:13]` `OP` (3b):** Opcode (`000`–`111`).
* **`[12]` `SIDE` (1b):** Drives the core's virtual `SIDE-SET` pin (`side_base`) when `side_en == 1`. Applies on every **instruction evaluation tick** (including `WAIT_TO`/`FIFO` stall ticks, **not** during post-execution `DELAY` ticks) and takes precedence over `OUT`/`SET`/`MOV` if `side_base` overlaps `out_base`/`set_base`. If `side_pindir == 1`, `SIDE` controls `uio_oe` with `uio_out = 0` (`SIDE=0` pulls low, `SIDE=1` releases Hi-Z for open-drain I2C `SCL`).
* **`[11:8]` `DELAY` (4b):** Post-execution stall of `0..15` extra `CLKDIV` ticks (`total duration = 1 + DELAY` ticks).
* **`[7:0]` `OPERAND` (8b):** Opcode-specific payload.

### Opcode Bitfield Table

| `OP` | Mnemonic | `OPERAND[7:0]` Layout | Exact Semantics |
| :--- | :--- | :--- | :--- |
| `000` | **`JMP`** | `[7:5]` `COND` (3b)<br>`[4:0]` `REL5` (5b signed `-16..+15`) | If `COND` is true, `PC <= PC + {{3{REL5[4]}}, REL5}` (zero-jitter under `CLKDIV >= 2`).<br>`COND`: `000` `ALWAYS`, `001` `X--` (jump if `X!=0`, unconditionally post-dec `X <= X - 1`), `010` `Y--` (jump if `Y!=0`, post-dec `Y <= Y - 1`), `011` `X != Y`, `100` `PIN==1` (`uio_in[jmp_pin]`), `101` `PIN==0`, `110` `TIMEOUT` (`timeout_flag==1`), `111` `OSR_EMPTY` (`osr_cnt==0`). |
| `001` | **`OUT`** | `[7:5]` `DST` (3b)<br>`[4:2]` `000`<br>`[1:0]` `SH_CODE` (2b) | Shifts `N` bits (`SH_CODE`: `00=1`, `01=2`, `10=4`, `11=8`) out of `OSR` into `DST`: `000` `PINS`, `001` `PINDIRS`, `010` `X`, `011` `Y`, `100` `NULL`. Decrements `osr_cnt` by `N` (saturating at `0`). See shift alignment rules below. |
| `010` | **`IN`** | `[7:5]` `SRC` (3b)<br>`[4:2]` `000`<br>`[1:0]` `SH_CODE` (2b) | Shifts `N` bits (`00=1`, `01=2`, `10=4`, `11=8`) into `ISR` from `SRC`: `000` `PINS` (`uio_in[7:0]` rotated right by `in_base`), `001` `X`, `010` `Y`, `011` `ZERO`. Increments `isr_cnt` by `N` (saturating at `16`). See shift alignment rules below. |
| `011` | **`SET`** | `[7:5]` `DST` (3b)<br>`[4:0]` `IMM5` (5b: `0..31`) | Writes `IMM5` to `DST`: `000` `PINS` (`set_base`, width `set_w`), `001` `PINDIRS`, `010` `X` (zero-extended), `011` `Y` (zero-extended), `100` `IRQ_SET` (sets shared `IRQ[IMM5[1:0]] <= 1`), `101` `IRQ_CLR` (clears shared `IRQ[IMM5[1:0]] <= 0`). |
| `100` | **`WAIT_TO`** | `[7]` `POL` · `[6]` `SRC` · `[5]` `TO_EN`<br>`[4:3]` `00` · `[2:0]` `IDX` | Stalls until target equals `POL` (`SRC=0`: `uio_in[IDX]`; `SRC=1`: shared `IRQ[IDX[1:0]]`). If `TO_EN == 1`, stalls **exactly `CORE_TIMEOUT` `CLKDIV` ticks** (`timeout_cnt >= CORE_TIMEOUT`) before aborting, setting `timeout_flag <= 1`, and advancing `PC`. On normal match, clears `timeout_flag <= 0`. |
| `101` | **`FIFO`** | `[7]` `DIR` · `[6]` `BLK`<br>`[5:0]` `000000` | `DIR=0` (`PULL`): pops TX FIFO → `OSR`, `osr_cnt <= 16` (if empty: stalls when `BLK=1`, else loads `X` → `OSR`). `DIR=1` (`PUSH`): pushes `ISR` → RX FIFO, clears `ISR <= 0`, `isr_cnt <= 0` (if full: stalls when `BLK=1`, else drops). |
| `110` | **`MOV`** | `[7:5]` `DST` · `[4:3]` `MOD`<br>`[2:0]` `SRC` | Copies `SRC` → `DST` (`000=PINS`, `001=X`, `010=Y`, `011=OSR`, `100=ISR`, `101=NULL(0)`). `MOD`: `00` copy, `01` bitwise invert (`~SRC`), `10` 16-bit reverse. `MOV PINS, SRC` writes `SRC[7:0]` starting at `out_base` (masked to `out_w`, respecting `out_od`); `MOV DST, PINS` reads `uio_in[7:0]` rotated right by `in_base` (zero-extended to 16 bits). `MOV OSR, src` resets `osr_cnt <= 16`; `MOV ISR, src` resets `isr_cnt <= 0`. |
| `111` | **`CAP`** | `[7:0]` `TAG` (8b) | Registers a 1-cycle event pulse `{TAG[7:0]}` to `sister_sniffer` (`type=1`, **+1 system clock** pipeline latency from execute tick to capture timestamp). Never stalls the core. |

### Exact `OUT` / `IN` Shift Direction & Alignment Rules

* **`shift_dir = 0` (MSB-first — SPI / I2C):**
  * `OUT`: extracts top `N` bits `val = OSR[15:16-N]` and shifts `OSR <= OSR << N`.
  * `IN`: shifts `ISR <= {ISR[15-N:0], in_bits[N-1:0]}` (so 8 shifted bits land right-aligned in `ISR[7:0]`).
* **`shift_dir = 1` (LSB-first — UART):**
  * `OUT`: extracts bottom `N` bits `val = OSR[N-1:0]` and shifts `OSR <= OSR >> N`.
  * `IN`: shifts `ISR <= {in_bits[N-1:0], ISR[15:N]}` (so 8 shifted UART bits land in `ISR[15:8]`).
* **Destination / Source Alignment (`PINS`, `X`, `Y`):**
  * `OUT PINS`: `OSR` always shifts `N` bits (`osr_cnt` decrements by `N`), while the pin router masks physical pin writes to `out_w` bits starting at `out_base` (taking `val[out_w-1:0]`).
  * `OUT X` / `OUT Y`: always zero-extends the shifted `N` bits into `X[N-1:0]` / `Y[N-1:0]`.
  * `IN X` / `IN Y`: always reads `X[N-1:0]` / `Y[N-1:0]`.

### Open-Drain & Width Encodings (`CORE_PIN_CFG2`)

* **`out_w [7:6]`:** `00 = 1 pin`, `01 = 2 pins`, `10 = 4 pins`, `11 = 8 pins` (matches `OUT` shift widths).
* **`set_w [5:4]`:** `00 = 1 pin`, `01 = 2 pins`, `10 = 4 pins`, `11 = 5 pins` (matches `IMM5[4:0]`).
* **`out_od [3]`:** When `1`, forces `uio_out = 0` and maps logical data bit `d` to `uio_oe = ~d` (`d=0` pulls low, `d=1` releases Hi-Z) for all pins driven by `OUT PINS`, `SET PINS`, or `MOV PINS`.
* **`side_pindir [2]`:** When `1`, forces `uio_out[side_base] = 0` and maps `SIDE` bit `s` to `uio_oe[side_base] = ~s` (`SIDE=0` pulls low, `SIDE=1` releases Hi-Z).

---

## 6. Passive Sniffer & Capture Engine (`sister_sniffer`)

The Passive Sniffer runs continuously at **60 MHz** when `cap_run == 1` and writes directly into the dedicated `256×16` Capture SRAM (`u_sram_cap`) at 1 event per clock cycle.

### 16-Bit Capture Record Format (256 Events Capacity)

| Bits | Field | Meaning |
| :--- | :--- | :--- |
| `[15]` | `type` | `0` = Bus edge snapshot (`uio_in[7:0]`), `1` = Software `CAP` tag or timestamp wrap (`0xFF`) |
| `[14:8]` | `Δt_sat` | 7-bit prescaled cycles since the previous logged event (`0..127`, saturates at `127`) |
| `[7:0]` | `payload` | If `type == 0`: synced `uio_in[7:0]`. If `type == 1`: 8-bit `TAG` (`0xFF` reserved for wrap marker) |

### 3-Way Pending-Latch Arbiter (No Skid FIFO)

To handle simultaneous events without dropping 1-cycle `CAP` pulses or wasting FIFO area:

* Each of the 3 capture sources has a **1-deep pending latch** (`valid + 8-bit payload`):
  1. **Priority 0 (Highest):** `Core 0 CAP` (`type = 1`)
  2. **Priority 1:** `Core 1 CAP` (`type = 1`)
  3. **Priority 2:** `Edge / Wrap` (`uio_in ^ uio_prev` masked by `cap_mask[7:0]`, `type = 0`; or `TAG = 0xFF` wrap when `cap_wrap_en == 1 && cap_wptr > 0`, `type = 1`)
* **Collision handling:** If multiple sources fire on cycle $T$, the highest-priority source writes to Capture SRAM with the current `Δt_sat` (and resets `Δt` to `0`). The latched loser(s) drain on cycles $T+1$ (and $T+2$) with `Δt_sat = 0`.
* **Overflow (`cap_ovf`):** Sticky status bit set only if a source fires while its own 1-deep pending latch is already occupied, or when `cap_wptr == 256` (`cap_full`).
* **Prescaler (`cap_prescaler [9:8]`):** `00 = /1` (16.7 ns/tick), `01 = /8` (133 ns), `10 = /64` (1.07 µs), `11 = /512` (8.53 µs). `cap_wrap_en` defaults to `0` at reset and is always gated by `cap_wptr > 0` so pre-trigger idle never fills SRAM.

---

## 7. Host SPI Command Protocol & 16-Bit CSR Map

### Host SPI Protocol (Mode 0: CPOL=0, CPHA=0, MSB-First)

* Rising/falling edges of 2-FF-synced `SPI_SCLK` are detected in the 60 MHz `clk` domain.
* Deasserting `spi_cs_n_sync == 1` **synchronously** resets the byte/command FSM on `posedge clk` (`rst_n` remains the sole asynchronous reset in the chip).
* All read commands include **1 `[DUMMY]` byte** to guarantee ample SRAM/CSR turnaround time.
* **RX FIFO Burst Pop Rule (`POP_RX0` / `POP_RX1`):** Load `rx_dout` into the SPI TX shift register and assert `rx_pop` on the **first `SPI_SCLK` rising edge of `[HI_OUT]`** (after `[DUMMY]` or the previous `[LO_OUT]` finishes). When `SPI_CS_N` goes high after `[LO_OUT]`, no extra word is popped.

| `CMD` | Mnemonic | Byte Sequence (`SPI_CS_N == 0`) | Access Guard |
| :--- | :--- | :--- | :--- |
| `0x01` | `WR_CSR` | `[0x01] [ADDR] [HI] [LO]` | Always |
| `0x02` | `RD_CSR` | `[0x02] [ADDR] [DUMMY] [HI_OUT] [LO_OUT]` | Always |
| `0x10` | `WR_PROG0` | `[0x10] [START_ADDR] [HI] [LO] ...` (auto-inc) | `core_run[0] == 0` |
| `0x11` | `WR_PROG1` | `[0x11] [START_ADDR] [HI] [LO] ...` (auto-inc) | `core_run[1] == 0` |
| `0x12` | `RD_PROG0` | `[0x12] [START_ADDR] [DUMMY] [HI_OUT] [LO_OUT] ...` | `core_run[0] == 0` |
| `0x13` | `RD_PROG1` | `[0x13] [START_ADDR] [DUMMY] [HI_OUT] [LO_OUT] ...` | `core_run[1] == 0` |
| `0x20` | `RD_CAP` | `[0x20] [START_ADDR] [DUMMY] [HI_OUT] [LO_OUT] ...` | `cap_run == 0` |
| `0x30` | `PUSH_TX0` | `[0x30] [HI] [LO] ...` (burst push to Core 0 TX FIFO) | Always |
| `0x31` | `PUSH_TX1` | `[0x31] [HI] [LO] ...` (burst push to Core 1 TX FIFO) | Always |
| `0x40` | `POP_RX0` | `[0x40] [DUMMY] [HI_OUT] [LO_OUT] ...` (pop on 1st edge of `HI_OUT`) | Always |
| `0x41` | `POP_RX1` | `[0x41] [DUMMY] [HI_OUT] [LO_OUT] ...` (pop on 1st edge of `HI_OUT`) | Always |

### 16-Bit CSR Register Map (`0x00–0x31`)

| Addr | Register | Access | Reset | Bitfields (`[15:0]`) |
| :--- | :--- | :--- | :--- | :--- |
| `0x00` | `GLOBAL_CTRL` | R/W | `0x0000` | `[0]` `core0_en`, `[1]` `core1_en`, `[2]` `cap_en`, `[3]` `sw_rst_cores` (self-clearing pulse), `[4]` `cap_clr` (self-clearing pulse), `[5]` `ext_trig_en` |
| `0x01` | `GLOBAL_STATUS` | RO | `0x000A` | `[0]` `c0_tx_full`, `[1]` `c0_rx_empty`, `[2]` `c1_tx_full`, `[3]` `c1_rx_empty`, `[4]` `cap_full`, `[5]` `cap_ovf`, `[7:6]` `timeout[1:0]`, `[11:8]` `irq[3:0]`, `[12]` `trig_fired` |
| `0x02` | `PIN_OWNER` | R/W | `0x0000` | 8× 2-bit owners for `uio[7:0]` (`[1:0]`=`uio[0]` ... `[15:14]`=`uio[7]`: `00`=Hi-Z, `01`=Core 0, `10`=Core 1) |
| `0x03` | `IRQ_CTRL` | R/W1S/C | `0x0000` | Write: `[3:0]` W1S `IRQ[3:0]`, `[7:4]` W1C `IRQ[3:0]` (set wins on same-cycle collision: `(irq & ~clr) \| set`). Read: `{12'b0, irq[3:0]}` |
| `0x10` | `C0_CLKDIV` | R/W | `0x0002` | `[15:0]` Core 0 clock-enable divider (values `< 2` clamped to `2` in hardware; max 30 MHz tick) |
| `0x11` | `C0_TIMEOUT` | R/W | `0xFFFF` | `[15:0]` Core 0 `WAIT_TO` timeout limit (in `CLKDIV` ticks) |
| `0x12` | `C0_PIN_CFG1` | R/W | `0x0000` | `[2:0]` `out_base`, `[5:3]` `set_base`, `[8:6]` `side_base`, `[11:9]` `in_base`, `[14:12]` `jmp_pin` |
| `0x13` | `C0_PIN_CFG2` | R/W | `0x0000` | `[0]` `shift_dir`, `[1]` `side_en`, `[2]` `side_pindir`, `[3]` `out_od`, `[5:4]` `set_w` (`1/2/4/5`), `[7:6]` `out_w` (`1/2/4/8`), `[15:8]` `pc_start` |
| `0x14` | `C0_DBG` | RO | `0x0000` | `[7:0]` live `PC`, `[15:8]` live `X[7:0]` |
| `0x20`–`0x24` | `C1_*` | — | — | Identical layout to `C0_*` (`0x10`–`0x14`) for Core 1 |
| `0x30` | `CAP_CTRL` | R/W | `0x0000` | `[7:0]` `cap_mask[7:0]`, `[9:8]` `cap_prescaler` (`/1, /8, /64, /512`), `[10]` `cap_wrap_en` (default `0`, gated by `cap_wptr > 0`) |
| `0x31` | `CAP_WPTR` | RO | `0x0000` | `[8:0]` captured 16-bit event count (`0..256`) |

---

## 8. RTL Module Hierarchy & Repository Structure

### Basic SystemVerilog Module Tree (`src/`)

```text
tt_um_sister (src/tt_um_sister.sv)          # Tiny Tapeout top wrapper, 2-FF syncs, output regs, 3× SRAMs
├── u_spi      : sister_spi_slave           # Oversampled Mode-0 SPI command/burst FSM (sync CS_N reset)
├── u_csr      : sister_csr                 # 16-bit CSR file (0x00–0x31), trig_fired, IRQ[3:0]
├── u_sram_p0  : RM_IHPSG13_1P_256x16_...   # Program SRAM 0 (A_BM=16'hFFFF, A_DLY=1'b1, BIST=0)
├── u_sram_p1  : RM_IHPSG13_1P_256x16_...   # Program SRAM 1
├── u_sram_cap : RM_IHPSG13_1P_256x16_...   # Capture SRAM
├── u_core0    : sister_core                # Active Engine 0 (IDLE→PREFETCH→RUN, CLKDIV>=2, ISA v1.2.2)
│   ├── u_tx_fifo : sister_fifo             # 4 × 16b FF FIFO
│   └── u_rx_fifo : sister_fifo             # 4 × 16b FF FIFO
├── u_core1    : sister_core                # Active Engine 1 (identical instance)
│   ├── u_tx_fifo : sister_fifo             # 4 × 16b FF FIFO
│   └── u_rx_fifo : sister_fifo             # 4 × 16b FF FIFO
├── u_router   : sister_pin_router          # PIN_OWNER mux, base/width routing, out_od/side_pindir
└── u_sniffer  : sister_sniffer             # Prescaler, 3× 1-deep latches, 3-way arbiter, SRAM writer
```

### Repository Layout

```text
Protocol_Emulator_ASIC/
├── info.yaml                      # 8x4 tiles, language: SystemVerilog, top_module: tt_um_sister
├── librelane_plugin_sram_pdn.py   # ExtendPowerStripes plugin (from ttihp-cmos5l-sram-example)
├── odb_stripes.py                 # Power column alignment helper
├── docs/
│   ├── architecture.md            # This frozen SISTER v1.2.2 specification
│   └── verification_and_ai.md     # Verification methodology & AI usage write-up
├── src/
│   ├── config.json                # 3× SRAM macro placements + PDN config
│   ├── pdn_cfg.tcl                # Custom PDN stripes matching 11.24 µm column pitch
│   ├── sram_bb.v                  # `ifndef SIM blackbox for RM_IHPSG13_1P_256x16_c2_bm_bist
│   ├── sister_defs.vh             # Verilog-2001 `define opcodes, CSR addrs, SPI commands
│   ├── tt_um_sister.sv            # Top-level module
│   ├── sister_spi_slave.sv        # Host SPI FSM
│   ├── sister_csr.sv              # CSR bank + EXT_TRIG latch + IRQ flags
│   ├── sister_fifo.sv             # Parameterized 4×16b FF FIFO
│   ├── sister_core.sv             # PIO-style Active Core (instantiated 2×)
│   ├── sister_pin_router.sv       # Unified uio[7:0] ownership + open-drain mux
│   └── sister_sniffer.sv          # Passive Sniffer + 3× 1-deep latches + 3-way arbiter
├── sw/
│   ├── assembler.py               # .sister assembly → 16-bit machine code (enforces REL5 ±15)
│   ├── host_driver.py             # SPI command/burst driver (cocotb + RP2350 board)
│   ├── log_analyzer.py            # 16-bit Capture SRAM decoder & waveform reconstructor
│   └── programs/                  # UART, SPI (0–3 + 12b), I2C + clock-stretch/MITM, PS/2 or 1-Wire
└── test/
    ├── Makefile                   # cocotb RTL + GLS runner (-g2012 -DSIM -DFUNCTIONAL)
    ├── tb.v                       # Testbench wrapper (PLUSARGS=+NO_DUMP skips tb.fst dump)
    ├── sram_model/                # IHP behavioral SRAM models for simulation
    ├── test.py                    # Stage 1 smoke tests
    ├── test_dv_spi_csr.py         # Blind DV: SPI, RD_PROG0/1, CSR, EXT_TRIG, POP_RX
    ├── test_dv_core_isa.py        # Blind DV: ISA v1.2.2, PREFETCH, CLKDIV>=2, JMP X!=Y, WAIT_TO
    ├── test_dv_sniffer.py         # Blind DV: 3× pending latches, arbiter, Δt wrap, cap_wptr > 0
    └── test_dv_protocols.py       # Blind DV: UART, SPI, I2C, fault-injection & custom protocol
```