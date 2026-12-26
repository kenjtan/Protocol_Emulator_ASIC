/*
 * SISTER v1.2.1 — Contention-Free Pin Router & Open-Drain Logic
 * - Per-core 8-bit pin output / output-enable state
 * - Independent out_base, set_base, side_base with out_w (1/2/4/8) & set_w (1/2/4/5)
 * - Hardware open-drain inversion for out_od and side_pindir
 * - 2-bit per-pin PIN_OWNER mux (00=Hi-Z, 01=Core 0, 10=Core 1, 11=Reserved/Hi-Z)
 * - Outputs next_uio_out / next_uio_oe for top-level registration in tt_um_sister
 */

`timescale 1ns / 1ps
`default_nettype none

module sister_pin_router (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        sw_rst_cores,

    // Global pin ownership CSR
    input  logic [15:0] pin_owner,

    // Core 0 pin configuration & write strobes
    input  logic [14:0] c0_pin_cfg1,
    input  logic [15:0] c0_pin_cfg2,
    input  logic        c0_wr_out_en,
    input  logic        c0_wr_out_dir_en,
    input  logic [7:0]  c0_wr_out_data,
    input  logic        c0_wr_set_en,
    input  logic        c0_wr_set_dir_en,
    input  logic [4:0]  c0_wr_set_data,
    input  logic        c0_wr_side_en,
    input  logic        c0_wr_side_val,

    // Core 1 pin configuration & write strobes
    input  logic [14:0] c1_pin_cfg1,
    input  logic [15:0] c1_pin_cfg2,
    input  logic        c1_wr_out_en,
    input  logic        c1_wr_out_dir_en,
    input  logic [7:0]  c1_wr_out_data,
    input  logic        c1_wr_set_en,
    input  logic        c1_wr_set_dir_en,
    input  logic [4:0]  c1_wr_set_data,
    input  logic        c1_wr_side_en,
    input  logic        c1_wr_side_val,

    // Combinational next values to be registered in tt_um_sister
    output logic [7:0]  next_uio_out,
    output logic [7:0]  next_uio_oe
);

    // Core 0 & Core 1 pin state registers
    logic [7:0] c0_out, c0_oe;
    logic [7:0] c1_out, c1_oe;
    logic [7:0] c0_out_n, c0_oe_n;
    logic [7:0] c1_out_n, c1_oe_n;

    // Decode width helper functions
    function automatic logic [7:0] out_w_mask(input logic [1:0] w);
        case (w)
            2'b00:   out_w_mask = 8'h01;
            2'b01:   out_w_mask = 8'h03;
            2'b10:   out_w_mask = 8'h0F;
            default: out_w_mask = 8'hFF;
        endcase
    endfunction

    function automatic logic [7:0] set_w_mask(input logic [1:0] w);
        case (w)
            2'b00:   set_w_mask = 8'h01;
            2'b01:   set_w_mask = 8'h03;
            2'b10:   set_w_mask = 8'h0F;
            default: set_w_mask = 8'h1F;
        endcase
    endfunction

    // 8-bit circular rotate left by shift[2:0]
    function automatic logic [7:0] rotl8(input logic [7:0] val, input logic [2:0] sh);
        logic [15:0] dbl;
        dbl   = {val, val} << sh;
        rotl8 = dbl[15:8];
    endfunction

    // Core 0 decoded fields
    logic [2:0] c0_out_base;
    logic [2:0] c0_set_base;
    logic [2:0] c0_side_base;
    logic       c0_side_pindir;
    logic       c0_out_od;
    logic [1:0] c0_set_w;
    logic [1:0] c0_out_w;

    assign c0_out_base    = c0_pin_cfg1[2:0];
    assign c0_set_base    = c0_pin_cfg1[5:3];
    assign c0_side_base   = c0_pin_cfg1[8:6];
    assign c0_side_pindir = c0_pin_cfg2[2];
    assign c0_out_od      = c0_pin_cfg2[3];
    assign c0_set_w       = c0_pin_cfg2[5:4];
    assign c0_out_w       = c0_pin_cfg2[7:6];

    // Core 1 decoded fields
    logic [2:0] c1_out_base;
    logic [2:0] c1_set_base;
    logic [2:0] c1_side_base;
    logic       c1_side_pindir;
    logic       c1_out_od;
    logic [1:0] c1_set_w;
    logic [1:0] c1_out_w;

    assign c1_out_base    = c1_pin_cfg1[2:0];
    assign c1_set_base    = c1_pin_cfg1[5:3];
    assign c1_side_base   = c1_pin_cfg1[8:6];
    assign c1_side_pindir = c1_pin_cfg2[2];
    assign c1_out_od      = c1_pin_cfg2[3];
    assign c1_set_w       = c1_pin_cfg2[5:4];
    assign c1_out_w       = c1_pin_cfg2[7:6];

    // Rotated masks & data for Core 0
    logic [7:0] c0_out_m;
    logic [7:0] c0_out_d;
    logic [7:0] c0_set_m;
    logic [7:0] c0_set_d;
    logic [7:0] c0_sid_m;

    assign c0_out_m = rotl8(out_w_mask(c0_out_w), c0_out_base);
    assign c0_out_d = rotl8(c0_wr_out_data, c0_out_base);
    assign c0_set_m = rotl8(set_w_mask(c0_set_w), c0_set_base);
    assign c0_set_d = rotl8({3'b000, c0_wr_set_data}, c0_set_base);
    assign c0_sid_m = 8'h01 << c0_side_base;

    // Rotated masks & data for Core 1
    logic [7:0] c1_out_m;
    logic [7:0] c1_out_d;
    logic [7:0] c1_set_m;
    logic [7:0] c1_set_d;
    logic [7:0] c1_sid_m;

    assign c1_out_m = rotl8(out_w_mask(c1_out_w), c1_out_base);
    assign c1_out_d = rotl8(c1_wr_out_data, c1_out_base);
    assign c1_set_m = rotl8(set_w_mask(c1_set_w), c1_set_base);
    assign c1_set_d = rotl8({3'b000, c1_wr_set_data}, c1_set_base);
    assign c1_sid_m = 8'h01 << c1_side_base;

    integer k;

    // Next-state computation for Core 0, Core 1, and PIN_OWNER mux
    always_comb begin
        if (sw_rst_cores) begin
            c0_out_n = 8'h00;
            c0_oe_n  = 8'h00;
            c1_out_n = 8'h00;
            c1_oe_n  = 8'h00;
        end else begin
            c0_out_n = c0_out;
            c0_oe_n  = c0_oe;
            c1_out_n = c1_out;
            c1_oe_n  = c1_oe;

            for (k = 0; k < 8; k = k + 1) begin
                // --- Core 0 ---
                if (c0_wr_out_en && c0_out_m[k]) begin
                    if (c0_out_od) begin
                        c0_out_n[k] = 1'b0;
                        c0_oe_n[k]  = ~c0_out_d[k];
                    end else begin
                        c0_out_n[k] = c0_out_d[k];
                    end
                end
                if (c0_wr_out_dir_en && c0_out_m[k]) begin
                    c0_oe_n[k] = c0_out_d[k];
                end
                if (c0_wr_set_en && c0_set_m[k]) begin
                    if (c0_out_od) begin
                        c0_out_n[k] = 1'b0;
                        c0_oe_n[k]  = ~c0_set_d[k];
                    end else begin
                        c0_out_n[k] = c0_set_d[k];
                    end
                end
                if (c0_wr_set_dir_en && c0_set_m[k]) begin
                    c0_oe_n[k] = c0_set_d[k];
                end
                if (c0_wr_side_en && c0_sid_m[k]) begin
                    if (c0_side_pindir) begin
                        c0_out_n[k] = 1'b0;
                        c0_oe_n[k]  = ~c0_wr_side_val;
                    end else begin
                        c0_out_n[k] = c0_wr_side_val;
                    end
                end

                // --- Core 1 ---
                if (c1_wr_out_en && c1_out_m[k]) begin
                    if (c1_out_od) begin
                        c1_out_n[k] = 1'b0;
                        c1_oe_n[k]  = ~c1_out_d[k];
                    end else begin
                        c1_out_n[k] = c1_out_d[k];
                    end
                end
                if (c1_wr_out_dir_en && c1_out_m[k]) begin
                    c1_oe_n[k] = c1_out_d[k];
                end
                if (c1_wr_set_en && c1_set_m[k]) begin
                    if (c1_out_od) begin
                        c1_out_n[k] = 1'b0;
                        c1_oe_n[k]  = ~c1_set_d[k];
                    end else begin
                        c1_out_n[k] = c1_set_d[k];
                    end
                end
                if (c1_wr_set_dir_en && c1_set_m[k]) begin
                    c1_oe_n[k] = c1_set_d[k];
                end
                if (c1_wr_side_en && c1_sid_m[k]) begin
                    if (c1_side_pindir) begin
                        c1_out_n[k] = 1'b0;
                        c1_oe_n[k]  = ~c1_wr_side_val;
                    end else begin
                        c1_out_n[k] = c1_wr_side_val;
                    end
                end
            end
        end

        // 2-bit per-pin PIN_OWNER mux (00=Hi-Z, 01=Core 0, 10=Core 1, 11=Hi-Z)
        for (k = 0; k < 8; k = k + 1) begin
            case (pin_owner[2*k +: 2])
                2'b01: begin
                    next_uio_out[k] = c0_out_n[k];
                    next_uio_oe[k]  = c0_oe_n[k];
                end
                2'b10: begin
                    next_uio_out[k] = c1_out_n[k];
                    next_uio_oe[k]  = c1_oe_n[k];
                end
                default: begin
                    next_uio_out[k] = 1'b0;
                    next_uio_oe[k]  = 1'b0;
                end
            endcase
        end
    end

    // Register per-core pin state
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            c0_out <= 8'h00;
            c0_oe  <= 8'h00;
            c1_out <= 8'h00;
            c1_oe  <= 8'h00;
        end else begin
            c0_out <= c0_out_n;
            c0_oe  <= c0_oe_n;
            c1_out <= c1_out_n;
            c1_oe  <= c1_oe_n;
        end
    end

endmodule

`default_nettype wire
