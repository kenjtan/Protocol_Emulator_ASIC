/*
 * SISTER v1.2.1 — Tiny Tapeout Top-Level Wrapper (tt_um_sister)
 * - 2-FF input synchronizers on SPI_SCLK, SPI_MOSI, SPI_CS_N, EXT_TRIG, uio_in[7:0]
 * - Registered top-level outputs uo_out[7:0], uio_out[7:0], uio_oe[7:0]
 * - 3x RM_IHPSG13_1P_256x16_c2_bm_bist SRAM macros (A_BM=16'hFFFF, A_DLY=1'b1, BIST=0)
 * - Strictly single-clock synchronous design with sole async reset rst_n
 */

`timescale 1ns / 1ps
`default_nettype none
`include "sister_defs.vh"

module tt_um_sister (
    input  logic [7:0] ui_in,    // Dedicated inputs
    output logic [7:0] uo_out,   // Dedicated outputs
    input  logic [7:0] uio_in,   // IOs: Input path
    output logic [7:0] uio_out,  // IOs: Output path
    output logic [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  logic       ena,      // Always 1 when design is powered
    input  logic       clk,      // 60 MHz system clock
    input  logic       rst_n     // Active-low asynchronous reset
);

    // Tie off unused inputs cleanly
    logic _unused;
    assign _unused = &{ena, ui_in[7:4], 1'b0};

    // -----------------------------------------------------------------------
    // 2-Stage Flip-Flop Input Synchronizers (60 MHz clk domain)
    // -----------------------------------------------------------------------
    logic       sclk_ff1, sclk_ff2;
    logic       mosi_ff1, mosi_ff2;
    logic       cs_n_ff1, cs_n_ff2;
    logic       trig_ff1, trig_ff2;
    logic [7:0] uio_ff1,  uio_ff2;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sclk_ff1 <= 1'b0;
            sclk_ff2 <= 1'b0;
            mosi_ff1 <= 1'b0;
            mosi_ff2 <= 1'b0;
            cs_n_ff1 <= 1'b1;  // Active-low CS_N resets high
            cs_n_ff2 <= 1'b1;
            trig_ff1 <= 1'b0;
            trig_ff2 <= 1'b0;
            uio_ff1  <= 8'h00;
            uio_ff2  <= 8'h00;
        end else begin
            sclk_ff1 <= ui_in[0];
            sclk_ff2 <= sclk_ff1;
            mosi_ff1 <= ui_in[1];
            mosi_ff2 <= mosi_ff1;
            cs_n_ff1 <= ui_in[2];
            cs_n_ff2 <= cs_n_ff1;
            trig_ff1 <= ui_in[3];
            trig_ff2 <= trig_ff1;
            uio_ff1  <= uio_in;
            uio_ff2  <= uio_ff1;
        end
    end

    logic       spi_sclk_sync;
    logic       spi_mosi_sync;
    logic       spi_cs_n_sync;
    logic       ext_trig_sync;
    logic [7:0] uio_in_sync;

    assign spi_sclk_sync = sclk_ff2;
    assign spi_mosi_sync = mosi_ff2;
    assign spi_cs_n_sync = cs_n_ff2;
    assign ext_trig_sync = trig_ff2;
    assign uio_in_sync   = uio_ff2;

    // -----------------------------------------------------------------------
    // Internal Interconnect Signals
    // -----------------------------------------------------------------------
    logic        spi_miso;

    // CSR bus
    logic        csr_wr_en;
    logic [7:0]  csr_addr;
    logic [15:0] csr_wdata;
    logic [15:0] csr_rdata;

    // Global control & status
    logic        core0_run;
    logic        core1_run;
    logic        cap_run;
    logic        sw_rst_cores;
    logic        cap_clr;
    logic [15:0] pin_owner;
    logic [3:0]  irq;

    // Core 0 / Core 1 CSR configs
    logic [15:0] c0_clkdiv, c0_timeout_lim, c0_pin_cfg2;
    logic [14:0] c0_pin_cfg1;
    logic [15:0] c1_clkdiv, c1_timeout_lim, c1_pin_cfg2;
    logic [14:0] c1_pin_cfg1;

    // Sniffer CSR configs & status
    logic [7:0]  cap_mask;
    logic [1:0]  cap_prescaler;
    logic        cap_wrap_en;
    logic [8:0]  cap_wptr;
    logic        cap_full;
    logic        cap_ovf;

    // Core 0 signals
    logic [7:0]  c0_pc;
    logic        c0_sram_en;
    logic        c0_active;
    logic        c0_timeout;
    logic [7:0]  c0_dbg_pc, c0_dbg_x_lo;
    logic        c0_tx_full, c0_rx_empty;
    logic [15:0] c0_rx_dout;
    logic [3:0]  c0_irq_set, c0_irq_clr;
    logic        c0_cap_valid;
    logic [7:0]  c0_cap_tag;
    logic        c0_wr_out_en, c0_wr_out_dir_en, c0_wr_set_en, c0_wr_set_dir_en, c0_wr_side_en, c0_wr_side_val;
    logic [7:0]  c0_wr_out_data;
    logic [4:0]  c0_wr_set_data;

    // Core 1 signals
    logic [7:0]  c1_pc;
    logic        c1_sram_en;
    logic        c1_active;
    logic        c1_timeout;
    logic [7:0]  c1_dbg_pc, c1_dbg_x_lo;
    logic        c1_tx_full, c1_rx_empty;
    logic [15:0] c1_rx_dout;
    logic [3:0]  c1_irq_set, c1_irq_clr;
    logic        c1_cap_valid;
    logic [7:0]  c1_cap_tag;
    logic        c1_wr_out_en, c1_wr_out_dir_en, c1_wr_set_en, c1_wr_set_dir_en, c1_wr_side_en, c1_wr_side_val;
    logic [7:0]  c1_wr_out_data;
    logic [4:0]  c1_wr_set_data;

    // SPI FIFO & SRAM interface
    logic [7:0]  spi_sram_addr;
    logic [15:0] spi_sram_din;
    logic        spi_p0_wen, spi_p0_ren;
    logic        spi_p1_wen, spi_p1_ren;
    logic        spi_cap_ren;
    logic        spi_tx0_push, spi_tx1_push;
    logic [15:0] spi_tx_wdata;
    logic        spi_rx0_pop, spi_rx1_pop;

    // Sniffer SRAM interface
    logic        snif_sram_wen;
    logic [7:0]  snif_sram_addr;
    logic [15:0] snif_sram_din;

    // SRAM data outputs
    logic [15:0] p0_dout;
    logic [15:0] p1_dout;
    logic [15:0] cap_dout;

    // Pin router next outputs
    logic [7:0]  next_uio_out;
    logic [7:0]  next_uio_oe;

    // -----------------------------------------------------------------------
    // Single-Port SRAM Ownership Muxes (all inputs driven from registers)
    // -----------------------------------------------------------------------
    // Prog SRAM 0: Core 0 when core0_run==1, Host SPI when core0_run==0
    logic        p0_men;
    logic        p0_wen;
    logic        p0_ren;
    logic [7:0]  p0_addr;
    logic [15:0] p0_din;

    assign p0_men  = core0_run ? c0_sram_en : (spi_p0_wen || spi_p0_ren);
    assign p0_wen  = core0_run ? 1'b0       : spi_p0_wen;
    assign p0_ren  = core0_run ? c0_sram_en : spi_p0_ren;
    assign p0_addr = core0_run ? c0_pc      : spi_sram_addr;
    assign p0_din  = core0_run ? 16'h0000   : spi_sram_din;

    // Prog SRAM 1: Core 1 when core1_run==1, Host SPI when core1_run==0
    logic        p1_men;
    logic        p1_wen;
    logic        p1_ren;
    logic [7:0]  p1_addr;
    logic [15:0] p1_din;

    assign p1_men  = core1_run ? c1_sram_en : (spi_p1_wen || spi_p1_ren);
    assign p1_wen  = core1_run ? 1'b0       : spi_p1_wen;
    assign p1_ren  = core1_run ? c1_sram_en : spi_p1_ren;
    assign p1_addr = core1_run ? c1_pc      : spi_sram_addr;
    assign p1_din  = core1_run ? 16'h0000   : spi_sram_din;

    // Capture SRAM: Sniffer when cap_run==1, Host SPI when cap_run==0
    logic        cap_men;
    logic        cap_wen;
    logic        cap_ren;
    logic [7:0]  cap_addr;
    logic [15:0] cap_din;

    assign cap_men  = cap_run ? snif_sram_wen  : spi_cap_ren;
    assign cap_wen  = cap_run ? snif_sram_wen  : 1'b0;
    assign cap_ren  = cap_run ? 1'b0           : spi_cap_ren;
    assign cap_addr = cap_run ? snif_sram_addr : spi_sram_addr;
    assign cap_din  = cap_run ? snif_sram_din  : 16'h0000;

    // -----------------------------------------------------------------------
    // Submodule Instantiations
    // -----------------------------------------------------------------------
    sister_spi_slave u_spi (
        .clk           (clk),
        .rst_n         (rst_n),
        .spi_sclk_sync (spi_sclk_sync),
        .spi_mosi_sync (spi_mosi_sync),
        .spi_cs_n_sync (spi_cs_n_sync),
        .spi_miso      (spi_miso),
        .core0_run     (core0_run),
        .core1_run     (core1_run),
        .cap_run       (cap_run),
        .csr_wr_en     (csr_wr_en),
        .csr_addr      (csr_addr),
        .csr_wdata     (csr_wdata),
        .csr_rdata     (csr_rdata),
        .sram_addr     (spi_sram_addr),
        .sram_din      (spi_sram_din),
        .p0_wen        (spi_p0_wen),
        .p0_ren        (spi_p0_ren),
        .p1_wen        (spi_p1_wen),
        .p1_ren        (spi_p1_ren),
        .cap_ren       (spi_cap_ren),
        .p0_dout       (p0_dout),
        .p1_dout       (p1_dout),
        .cap_dout      (cap_dout),
        .tx0_push      (spi_tx0_push),
        .tx1_push      (spi_tx1_push),
        .tx_wdata      (spi_tx_wdata),
        .rx0_pop       (spi_rx0_pop),
        .rx1_pop       (spi_rx1_pop),
        .rx0_dout      (c0_rx_dout),
        .rx0_empty     (c0_rx_empty),
        .rx1_dout      (c1_rx_dout),
        .rx1_empty     (c1_rx_empty)
    );

    sister_csr u_csr (
        .clk            (clk),
        .rst_n          (rst_n),
        .csr_wr_en      (csr_wr_en),
        .csr_addr       (csr_addr),
        .csr_wdata      (csr_wdata),
        .csr_rdata      (csr_rdata),
        .ext_trig_sync  (ext_trig_sync),
        .c0_tx_full     (c0_tx_full),
        .c0_rx_empty    (c0_rx_empty),
        .c1_tx_full     (c1_tx_full),
        .c1_rx_empty    (c1_rx_empty),
        .cap_full       (cap_full),
        .cap_ovf        (cap_ovf),
        .c0_timeout     (c0_timeout),
        .c1_timeout     (c1_timeout),
        .c0_pc          (c0_dbg_pc),
        .c0_x_lo        (c0_dbg_x_lo),
        .c1_pc          (c1_dbg_pc),
        .c1_x_lo        (c1_dbg_x_lo),
        .cap_wptr       (cap_wptr),
        .c0_irq_set     (c0_irq_set),
        .c0_irq_clr     (c0_irq_clr),
        .c1_irq_set     (c1_irq_set),
        .c1_irq_clr     (c1_irq_clr),
        .core0_run      (core0_run),
        .core1_run      (core1_run),
        .cap_run        (cap_run),
        .sw_rst_cores   (sw_rst_cores),
        .cap_clr        (cap_clr),
        .pin_owner      (pin_owner),
        .irq            (irq),
        .c0_clkdiv      (c0_clkdiv),
        .c0_timeout_lim (c0_timeout_lim),
        .c0_pin_cfg1    (c0_pin_cfg1),
        .c0_pin_cfg2    (c0_pin_cfg2),
        .c1_clkdiv      (c1_clkdiv),
        .c1_timeout_lim (c1_timeout_lim),
        .c1_pin_cfg1    (c1_pin_cfg1),
        .c1_pin_cfg2    (c1_pin_cfg2),
        .cap_mask       (cap_mask),
        .cap_prescaler  (cap_prescaler),
        .cap_wrap_en    (cap_wrap_en)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist u_sram_p0 (
        .A_CLK       (clk),
        .A_MEN       (p0_men),
        .A_WEN       (p0_wen),
        .A_REN       (p0_ren),
        .A_ADDR      (p0_addr),
        .A_DIN       (p0_din),
        .A_DLY       (1'b1),
        .A_DOUT      (p0_dout),
        .A_BM        (16'hFFFF),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (8'h00),
        .A_BIST_DIN  (16'h0000),
        .A_BIST_BM   (16'h0000)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist u_sram_p1 (
        .A_CLK       (clk),
        .A_MEN       (p1_men),
        .A_WEN       (p1_wen),
        .A_REN       (p1_ren),
        .A_ADDR      (p1_addr),
        .A_DIN       (p1_din),
        .A_DLY       (1'b1),
        .A_DOUT      (p1_dout),
        .A_BM        (16'hFFFF),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (8'h00),
        .A_BIST_DIN  (16'h0000),
        .A_BIST_BM   (16'h0000)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist u_sram_cap (
        .A_CLK       (clk),
        .A_MEN       (cap_men),
        .A_WEN       (cap_wen),
        .A_REN       (cap_ren),
        .A_ADDR      (cap_addr),
        .A_DIN       (cap_din),
        .A_DLY       (1'b1),
        .A_DOUT      (cap_dout),
        .A_BM        (16'hFFFF),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (8'h00),
        .A_BIST_DIN  (16'h0000),
        .A_BIST_BM   (16'h0000)
    );

    sister_core u_core0 (
        .clk               (clk),
        .rst_n             (rst_n),
        .core_run          (core0_run),
        .sw_rst_cores      (sw_rst_cores),
        .clkdiv            (c0_clkdiv),
        .timeout_lim       (c0_timeout_lim),
        .pin_cfg1          (c0_pin_cfg1),
        .pin_cfg2          (c0_pin_cfg2),
        .sram_addr         (c0_pc),
        .sram_en           (c0_sram_en),
        .sram_dout         (p0_dout),
        .uio_in_sync       (uio_in_sync),
        .pin_wr_out_en     (c0_wr_out_en),
        .pin_wr_out_dir_en (c0_wr_out_dir_en),
        .pin_wr_out_data   (c0_wr_out_data),
        .pin_wr_set_en     (c0_wr_set_en),
        .pin_wr_set_dir_en (c0_wr_set_dir_en),
        .pin_wr_set_data   (c0_wr_set_data),
        .pin_wr_side_en    (c0_wr_side_en),
        .pin_wr_side_val   (c0_wr_side_val),
        .irq_in            (irq),
        .irq_set_o         (c0_irq_set),
        .irq_clr_o         (c0_irq_clr),
        .cap_valid_o       (c0_cap_valid),
        .cap_tag_o         (c0_cap_tag),
        .host_tx_push      (spi_tx0_push),
        .host_tx_din       (spi_tx_wdata),
        .tx_full           (c0_tx_full),
        .host_rx_pop       (spi_rx0_pop),
        .rx_dout           (c0_rx_dout),
        .rx_empty          (c0_rx_empty),
        .active            (c0_active),
        .timeout_flag      (c0_timeout),
        .dbg_pc            (c0_dbg_pc),
        .dbg_x_lo          (c0_dbg_x_lo)
    );

    sister_core u_core1 (
        .clk               (clk),
        .rst_n             (rst_n),
        .core_run          (core1_run),
        .sw_rst_cores      (sw_rst_cores),
        .clkdiv            (c1_clkdiv),
        .timeout_lim       (c1_timeout_lim),
        .pin_cfg1          (c1_pin_cfg1),
        .pin_cfg2          (c1_pin_cfg2),
        .sram_addr         (c1_pc),
        .sram_en           (c1_sram_en),
        .sram_dout         (p1_dout),
        .uio_in_sync       (uio_in_sync),
        .pin_wr_out_en     (c1_wr_out_en),
        .pin_wr_out_dir_en (c1_wr_out_dir_en),
        .pin_wr_out_data   (c1_wr_out_data),
        .pin_wr_set_en     (c1_wr_set_en),
        .pin_wr_set_dir_en (c1_wr_set_dir_en),
        .pin_wr_set_data   (c1_wr_set_data),
        .pin_wr_side_en    (c1_wr_side_en),
        .pin_wr_side_val   (c1_wr_side_val),
        .irq_in            (irq),
        .irq_set_o         (c1_irq_set),
        .irq_clr_o         (c1_irq_clr),
        .cap_valid_o       (c1_cap_valid),
        .cap_tag_o         (c1_cap_tag),
        .host_tx_push      (spi_tx1_push),
        .host_tx_din       (spi_tx_wdata),
        .tx_full           (c1_tx_full),
        .host_rx_pop       (spi_rx1_pop),
        .rx_dout           (c1_rx_dout),
        .rx_empty          (c1_rx_empty),
        .active            (c1_active),
        .timeout_flag      (c1_timeout),
        .dbg_pc            (c1_dbg_pc),
        .dbg_x_lo          (c1_dbg_x_lo)
    );

    sister_pin_router u_router (
        .clk              (clk),
        .rst_n            (rst_n),
        .sw_rst_cores     (sw_rst_cores),
        .pin_owner        (pin_owner),
        .c0_pin_cfg1      (c0_pin_cfg1),
        .c0_pin_cfg2      (c0_pin_cfg2),
        .c0_wr_out_en     (c0_wr_out_en),
        .c0_wr_out_dir_en (c0_wr_out_dir_en),
        .c0_wr_out_data   (c0_wr_out_data),
        .c0_wr_set_en     (c0_wr_set_en),
        .c0_wr_set_dir_en (c0_wr_set_dir_en),
        .c0_wr_set_data   (c0_wr_set_data),
        .c0_wr_side_en    (c0_wr_side_en),
        .c0_wr_side_val   (c0_wr_side_val),
        .c1_pin_cfg1      (c1_pin_cfg1),
        .c1_pin_cfg2      (c1_pin_cfg2),
        .c1_wr_out_en     (c1_wr_out_en),
        .c1_wr_out_dir_en (c1_wr_out_dir_en),
        .c1_wr_out_data   (c1_wr_out_data),
        .c1_wr_set_en     (c1_wr_set_en),
        .c1_wr_set_dir_en (c1_wr_set_dir_en),
        .c1_wr_set_data   (c1_wr_set_data),
        .c1_wr_side_en    (c1_wr_side_en),
        .c1_wr_side_val   (c1_wr_side_val),
        .next_uio_out     (next_uio_out),
        .next_uio_oe      (next_uio_oe)
    );

    sister_sniffer u_sniffer (
        .clk           (clk),
        .rst_n         (rst_n),
        .cap_run       (cap_run),
        .cap_clr       (cap_clr),
        .cap_mask      (cap_mask),
        .cap_prescaler (cap_prescaler),
        .cap_wrap_en   (cap_wrap_en),
        .uio_in_sync   (uio_in_sync),
        .c0_cap_valid  (c0_cap_valid),
        .c0_cap_tag    (c0_cap_tag),
        .c1_cap_valid  (c1_cap_valid),
        .c1_cap_tag    (c1_cap_tag),
        .sram_wen      (snif_sram_wen),
        .sram_addr     (snif_sram_addr),
        .sram_din      (snif_sram_din),
        .cap_wptr      (cap_wptr),
        .cap_full      (cap_full),
        .cap_ovf       (cap_ovf)
    );

    // -----------------------------------------------------------------------
    // Registered Top-Level Outputs
    // -----------------------------------------------------------------------
    logic [7:0] uo_out_r;
    logic [7:0] uio_out_r;
    logic [7:0] uio_oe_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uo_out_r  <= 8'h00;
            uio_out_r <= 8'h00;
            uio_oe_r  <= 8'h00;
        end else begin
            uo_out_r[0]   <= spi_miso;
            uo_out_r[1]   <= c0_active;
            uo_out_r[2]   <= c1_active;
            uo_out_r[3]   <= cap_full | cap_ovf;
            uo_out_r[4]   <= ~c0_rx_empty;
            uo_out_r[5]   <= ~c1_rx_empty;
            uo_out_r[7:6] <= irq[1:0];
            uio_out_r     <= next_uio_out;
            uio_oe_r      <= next_uio_oe;
        end
    end

    assign uo_out  = uo_out_r;
    assign uio_out = uio_out_r;
    assign uio_oe  = uio_oe_r;

endmodule

`default_nettype wire
