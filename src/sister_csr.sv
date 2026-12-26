/*
 * SISTER v1.2.1 — 16-Bit CSR Bank (0x00 - 0x31)
 * - CLKDIV >= 2 hardware clamp on both cores
 * - ext_trig_en latched trig_fired on rising edge of 2-FF synced EXT_TRIG
 * - Shared 4-bit IRQ[3:0] with host W1S/W1C and Core 0/1 SET/CLR pulses
 * - Self-clearing 1-cycle pulses for sw_rst_cores and cap_clr
 */

`timescale 1ns / 1ps
`default_nettype none
`include "sister_defs.vh"

module sister_csr (
    input  logic        clk,
    input  logic        rst_n,

    // Host SPI CSR bus
    input  logic        csr_wr_en,
    input  logic [7:0]  csr_addr,
    input  logic [15:0] csr_wdata,
    output logic [15:0] csr_rdata,

    // 2-FF synced external start trigger
    input  logic        ext_trig_sync,

    // Live status inputs
    input  logic        c0_tx_full,
    input  logic        c0_rx_empty,
    input  logic        c1_tx_full,
    input  logic        c1_rx_empty,
    input  logic        cap_full,
    input  logic        cap_ovf,
    input  logic        c0_timeout,
    input  logic        c1_timeout,
    input  logic [7:0]  c0_pc,
    input  logic [7:0]  c0_x_lo,
    input  logic [7:0]  c1_pc,
    input  logic [7:0]  c1_x_lo,
    input  logic [8:0]  cap_wptr,

    // Core IRQ set/clear pulses
    input  logic [3:0]  c0_irq_set,
    input  logic [3:0]  c0_irq_clr,
    input  logic [3:0]  c1_irq_set,
    input  logic [3:0]  c1_irq_clr,

    // Global control outputs
    output logic        core0_run,
    output logic        core1_run,
    output logic        cap_run,
    output logic        sw_rst_cores,
    output logic        cap_clr,
    output logic [15:0] pin_owner,
    output logic [3:0]  irq,

    // Core 0 configuration
    output logic [15:0] c0_clkdiv,
    output logic [15:0] c0_timeout_lim,
    output logic [14:0] c0_pin_cfg1,
    output logic [15:0] c0_pin_cfg2,

    // Core 1 configuration
    output logic [15:0] c1_clkdiv,
    output logic [15:0] c1_timeout_lim,
    output logic [14:0] c1_pin_cfg1,
    output logic [15:0] c1_pin_cfg2,

    // Sniffer configuration
    output logic [7:0]  cap_mask,
    output logic [1:0]  cap_prescaler,
    output logic        cap_wrap_en
);

    // GLOBAL_CTRL persistent bits
    logic core0_en;
    logic core1_en;
    logic cap_en;
    logic ext_trig_en;

    // External trigger rising-edge detector and latch
    logic ext_trig_d;
    logic trig_fired;
    logic ext_trig_rise;

    assign ext_trig_rise = ext_trig_sync && !ext_trig_d;

    // Gated engine run enables
    logic trig_gate;
    assign trig_gate = (~ext_trig_en) | trig_fired;
    assign core0_run = core0_en & trig_gate;
    assign core1_run = core1_en & trig_gate;
    assign cap_run   = cap_en   & trig_gate;

    // Helper decoded host write strobes
    logic        wr_global_ctrl;
    logic        wr_irq_ctrl;
    logic        host_sw_rst;
    logic [3:0]  irq_set_all;
    logic [3:0]  irq_clr_all;
    logic [15:0] clkdiv_clamped;

    assign wr_global_ctrl = csr_wr_en && (csr_addr == `CSR_GLOBAL_CTRL);
    assign wr_irq_ctrl    = csr_wr_en && (csr_addr == `CSR_IRQ_CTRL);
    assign host_sw_rst    = wr_global_ctrl && csr_wdata[3];
    assign irq_set_all    = (wr_irq_ctrl ? csr_wdata[3:0] : 4'b0000) | c0_irq_set | c1_irq_set;
    assign irq_clr_all    = (wr_irq_ctrl ? csr_wdata[7:4] : 4'b0000) | c0_irq_clr | c1_irq_clr;
    assign clkdiv_clamped = (csr_wdata < 16'd2) ? 16'd2 : csr_wdata;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            core0_en       <= 1'b0;
            core1_en       <= 1'b0;
            cap_en         <= 1'b0;
            ext_trig_en    <= 1'b0;
            sw_rst_cores   <= 1'b0;
            cap_clr        <= 1'b0;
            ext_trig_d     <= 1'b0;
            trig_fired     <= 1'b0;
            pin_owner      <= 16'h0000;
            irq            <= 4'b0000;

            c0_clkdiv      <= 16'h0002;
            c0_timeout_lim <= 16'hFFFF;
            c0_pin_cfg1    <= 15'h0000;
            c0_pin_cfg2    <= 16'h0000;

            c1_clkdiv      <= 16'h0002;
            c1_timeout_lim <= 16'hFFFF;
            c1_pin_cfg1    <= 15'h0000;
            c1_pin_cfg2    <= 16'h0000;

            cap_mask       <= 8'h00;
            cap_prescaler  <= 2'b00;
            cap_wrap_en    <= 1'b0;
        end else begin
            // Track EXT_TRIG for rising edge
            ext_trig_d <= ext_trig_sync;

            // Default: self-clearing pulses return to 0
            sw_rst_cores <= 1'b0;
            cap_clr      <= 1'b0;

            // trig_fired latch: clears on sw_rst_cores or writing ext_trig_en=0
            if (host_sw_rst || (wr_global_ctrl && !csr_wdata[5])) begin
                trig_fired <= 1'b0;
            end else if (ext_trig_en && ext_trig_rise) begin
                trig_fired <= 1'b1;
            end

            // Shared 4-bit IRQ flags
            if (host_sw_rst) begin
                irq <= 4'b0000;
            end else begin
                irq <= (irq & ~irq_clr_all) | irq_set_all;
            end

            // CSR writes
            if (csr_wr_en) begin
                case (csr_addr)
                    `CSR_GLOBAL_CTRL: begin
                        core0_en     <= csr_wdata[0];
                        core1_en     <= csr_wdata[1];
                        cap_en       <= csr_wdata[2];
                        sw_rst_cores <= csr_wdata[3];
                        cap_clr      <= csr_wdata[4];
                        ext_trig_en  <= csr_wdata[5];
                    end
                    `CSR_PIN_OWNER: begin
                        pin_owner <= csr_wdata;
                    end
                    `CSR_C0_CLKDIV: begin
                        c0_clkdiv <= clkdiv_clamped;
                    end
                    `CSR_C0_TIMEOUT: begin
                        c0_timeout_lim <= csr_wdata;
                    end
                    `CSR_C0_PIN_CFG1: begin
                        c0_pin_cfg1 <= csr_wdata[14:0];
                    end
                    `CSR_C0_PIN_CFG2: begin
                        c0_pin_cfg2 <= csr_wdata;
                    end
                    `CSR_C1_CLKDIV: begin
                        c1_clkdiv <= clkdiv_clamped;
                    end
                    `CSR_C1_TIMEOUT: begin
                        c1_timeout_lim <= csr_wdata;
                    end
                    `CSR_C1_PIN_CFG1: begin
                        c1_pin_cfg1 <= csr_wdata[14:0];
                    end
                    `CSR_C1_PIN_CFG2: begin
                        c1_pin_cfg2 <= csr_wdata;
                    end
                    `CSR_CAP_CTRL: begin
                        cap_mask      <= csr_wdata[7:0];
                        cap_prescaler <= csr_wdata[9:8];
                        cap_wrap_en   <= csr_wdata[10];
                    end
                    default: begin
                        // Read-only or reserved addresses ignored
                    end
                endcase
            end
        end
    end

    // Combinational CSR read mux
    always_comb begin
        case (csr_addr)
            `CSR_GLOBAL_CTRL: begin
                csr_rdata = {10'b0, ext_trig_en, 2'b00, cap_en, core1_en, core0_en};
            end
            `CSR_GLOBAL_STATUS: begin
                csr_rdata = {3'b000, trig_fired, irq, c1_timeout, c0_timeout,
                             cap_ovf, cap_full, c1_rx_empty, c1_tx_full,
                             c0_rx_empty, c0_tx_full};
            end
            `CSR_PIN_OWNER: begin
                csr_rdata = pin_owner;
            end
            `CSR_IRQ_CTRL: begin
                csr_rdata = {12'b0, irq};
            end
            `CSR_C0_CLKDIV: begin
                csr_rdata = c0_clkdiv;
            end
            `CSR_C0_TIMEOUT: begin
                csr_rdata = c0_timeout_lim;
            end
            `CSR_C0_PIN_CFG1: begin
                csr_rdata = {1'b0, c0_pin_cfg1};
            end
            `CSR_C0_PIN_CFG2: begin
                csr_rdata = c0_pin_cfg2;
            end
            `CSR_C0_DBG: begin
                csr_rdata = {c0_x_lo, c0_pc};
            end
            `CSR_C1_CLKDIV: begin
                csr_rdata = c1_clkdiv;
            end
            `CSR_C1_TIMEOUT: begin
                csr_rdata = c1_timeout_lim;
            end
            `CSR_C1_PIN_CFG1: begin
                csr_rdata = {1'b0, c1_pin_cfg1};
            end
            `CSR_C1_PIN_CFG2: begin
                csr_rdata = c1_pin_cfg2;
            end
            `CSR_C1_DBG: begin
                csr_rdata = {c1_x_lo, c1_pc};
            end
            `CSR_CAP_CTRL: begin
                csr_rdata = {5'b0, cap_wrap_en, cap_prescaler, cap_mask};
            end
            `CSR_CAP_WPTR: begin
                csr_rdata = {7'b0, cap_wptr};
            end
            default: begin
                csr_rdata = 16'h0000;
            end
        endcase
    end

endmodule

`default_nettype wire
