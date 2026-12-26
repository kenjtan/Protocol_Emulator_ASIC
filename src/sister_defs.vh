/*
 * SISTER v1.2.1 — Shared Constants & Bitfield Definitions (Verilog-2001)
 * Single source of truth: docs/architecture.md (v1.2.1)
 */

`ifndef SISTER_DEFS_VH
`define SISTER_DEFS_VH

// ---------------------------------------------------------------------------
// ISA v1.2.1 Opcodes (instr[15:13])
// ---------------------------------------------------------------------------
`define OP_JMP          3'b000
`define OP_OUT          3'b001
`define OP_IN           3'b010
`define OP_SET          3'b011
`define OP_WAIT_TO      3'b100
`define OP_FIFO         3'b101
`define OP_MOV          3'b110
`define OP_CAP          3'b111

// ---------------------------------------------------------------------------
// JMP Conditions (operand[7:5])
// ---------------------------------------------------------------------------
`define JMP_ALWAYS      3'b000
`define JMP_X_DEC       3'b001
`define JMP_Y_DEC       3'b010
`define JMP_X_NEQ_Y     3'b011
`define JMP_PIN_HIGH    3'b100
`define JMP_PIN_LOW     3'b101
`define JMP_TIMEOUT     3'b110
`define JMP_OSR_EMPTY   3'b111

// ---------------------------------------------------------------------------
// OUT Destinations (operand[7:5])
// ---------------------------------------------------------------------------
`define OUT_DST_PINS    3'b000
`define OUT_DST_PINDIRS 3'b001
`define OUT_DST_X       3'b010
`define OUT_DST_Y       3'b011
`define OUT_DST_NULL    3'b100

// ---------------------------------------------------------------------------
// IN Sources (operand[7:5])
// ---------------------------------------------------------------------------
`define IN_SRC_PINS     3'b000
`define IN_SRC_X        3'b001
`define IN_SRC_Y        3'b010
`define IN_SRC_ZERO     3'b011

// ---------------------------------------------------------------------------
// SET Destinations (operand[7:5])
// ---------------------------------------------------------------------------
`define SET_DST_PINS    3'b000
`define SET_DST_PINDIRS 3'b001
`define SET_DST_X       3'b010
`define SET_DST_Y       3'b011
`define SET_DST_IRQ_SET 3'b100
`define SET_DST_IRQ_CLR 3'b101

// ---------------------------------------------------------------------------
// MOV Targets (DST = operand[7:5], SRC = operand[2:0]) & Modifiers ([4:3])
// ---------------------------------------------------------------------------
`define MOV_PINS        3'b000
`define MOV_X           3'b001
`define MOV_Y           3'b010
`define MOV_OSR         3'b011
`define MOV_ISR         3'b100
`define MOV_NULL        3'b101

`define MOV_MOD_NONE    2'b00
`define MOV_MOD_INV     2'b01
`define MOV_MOD_REV     2'b10

// ---------------------------------------------------------------------------
// Host SPI Commands (Mode 0, MSB-first)
// ---------------------------------------------------------------------------
`define SPI_CMD_WR_CSR   8'h01
`define SPI_CMD_RD_CSR   8'h02
`define SPI_CMD_WR_PROG0 8'h10
`define SPI_CMD_WR_PROG1 8'h11
`define SPI_CMD_RD_PROG0 8'h12
`define SPI_CMD_RD_PROG1 8'h13
`define SPI_CMD_RD_CAP   8'h20
`define SPI_CMD_PUSH_TX0 8'h30
`define SPI_CMD_PUSH_TX1 8'h31
`define SPI_CMD_POP_RX0  8'h40
`define SPI_CMD_POP_RX1  8'h41

// ---------------------------------------------------------------------------
// 16-Bit CSR Addresses (0x00 - 0x31)
// ---------------------------------------------------------------------------
`define CSR_GLOBAL_CTRL   8'h00
`define CSR_GLOBAL_STATUS 8'h01
`define CSR_PIN_OWNER     8'h02
`define CSR_IRQ_CTRL      8'h03

`define CSR_C0_CLKDIV     8'h10
`define CSR_C0_TIMEOUT    8'h11
`define CSR_C0_PIN_CFG1   8'h12
`define CSR_C0_PIN_CFG2   8'h13
`define CSR_C0_DBG        8'h14

`define CSR_C1_CLKDIV     8'h20
`define CSR_C1_TIMEOUT    8'h21
`define CSR_C1_PIN_CFG1   8'h22
`define CSR_C1_PIN_CFG2   8'h23
`define CSR_C1_DBG        8'h24

`define CSR_CAP_CTRL      8'h30
`define CSR_CAP_WPTR      8'h31

// ---------------------------------------------------------------------------
// Sniffer Constants
// ---------------------------------------------------------------------------
`define CAP_TAG_WRAP      8'hFF

`endif
