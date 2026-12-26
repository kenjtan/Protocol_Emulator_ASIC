/*
 * SISTER v1.2.1 — Passive Sniffer & Capture Engine (60 MHz)
 * - 3x 1-deep input pending latches -> 3-way priority arbiter (NO skid FIFO)
 *   Priority 0: Core 0 CAP (type=1)
 *   Priority 1: Core 1 CAP (type=1)
 *   Priority 2: Masked bus edge (type=0) / Timestamp wrap 0xFF (type=1)
 * - Prescaler: /1, /8, /64, /512 -> 7-bit saturating delta-t (0..127)
 * - cap_wrap_en defaults to 0 and is gated by cap_wptr > 0
 * - All Capture SRAM write ports are registered outputs
 */

`timescale 1ns / 1ps
`default_nettype none
`include "sister_defs.vh"

module sister_sniffer (
    input  logic        clk,
    input  logic        rst_n,

    // Control & configuration from CSR
    input  logic        cap_run,
    input  logic        cap_clr,
    input  logic [7:0]  cap_mask,
    input  logic [1:0]  cap_prescaler,
    input  logic        cap_wrap_en,

    // Capture sources
    input  logic [7:0]  uio_in_sync,
    input  logic        c0_cap_valid,
    input  logic [7:0]  c0_cap_tag,
    input  logic        c1_cap_valid,
    input  logic [7:0]  c1_cap_tag,

    // Registered Capture SRAM write interface
    output logic        sram_wen,
    output logic [7:0]  sram_addr,
    output logic [15:0] sram_din,

    // Status outputs to CSR
    output logic [8:0]  cap_wptr,
    output logic        cap_full,
    output logic        cap_ovf
);

    // Prescaler & 7-bit saturating delta-t
    logic [8:0] presc_cnt;
    logic [6:0] dt_cnt;
    logic [7:0] uio_prev;

    // 3x 1-deep pending latches (Source 0: Core0 CAP, Source 1: Core1 CAP, Source 2: Edge/Wrap)
    logic       p0_vld;
    logic [7:0] p0_pay;

    logic       p1_vld;
    logic [7:0] p1_pay;

    logic       p2_vld;
    logic       p2_type;
    logic [7:0] p2_pay;

    assign cap_full = cap_wptr[8];  // cap_wptr == 9'd256

    // Prescaler tick comparison
    logic presc_tick;
    always_comb begin
        case (cap_prescaler)
            2'b00:   presc_tick = 1'b1;
            2'b01:   presc_tick = (presc_cnt == 9'd7);
            2'b10:   presc_tick = (presc_cnt == 9'd63);
            default: presc_tick = (presc_cnt == 9'd511);
        endcase
    end

    // Source 2 incoming event detection (edge has priority over wrap on same cycle)
    logic       edge_ev;
    logic       wrap_ev;
    logic       s2_in_v;
    logic       s2_in_t;
    logic [7:0] s2_in_p;

    assign edge_ev = |((uio_in_sync ^ uio_prev) & cap_mask);
    assign wrap_ev = cap_wrap_en && (cap_wptr != 9'd0) && (dt_cnt == 7'd127) && presc_tick;
    assign s2_in_v = edge_ev || wrap_ev;
    assign s2_in_t = edge_ev ? 1'b0 : 1'b1;
    assign s2_in_p = edge_ev ? uio_in_sync : `CAP_TAG_WRAP;

    // Candidate availability (pending latch takes precedence over new arrival)
    logic       cand0_v;
    logic [7:0] cand0_p;
    logic       cand1_v;
    logic [7:0] cand1_p;
    logic       cand2_v;
    logic       cand2_t;
    logic [7:0] cand2_p;

    assign cand0_v = p0_vld || c0_cap_valid;
    assign cand0_p = p0_vld ? p0_pay : c0_cap_tag;

    assign cand1_v = p1_vld || c1_cap_valid;
    assign cand1_p = p1_vld ? p1_pay : c1_cap_tag;

    assign cand2_v = p2_vld || s2_in_v;
    assign cand2_t = p2_vld ? p2_type : s2_in_t;
    assign cand2_p = p2_vld ? p2_pay  : s2_in_p;

    // 3-way fixed-priority arbiter: Core0 CAP > Core1 CAP > Edge/Wrap
    logic       gnt0;
    logic       gnt1;
    logic       gnt2;
    logic       arb_fire;
    logic       win_type;
    logic [7:0] win_pay;

    assign gnt0     = cand0_v;
    assign gnt1     = !cand0_v && cand1_v;
    assign gnt2     = !cand0_v && !cand1_v && cand2_v;
    assign arb_fire = cand0_v || cand1_v || cand2_v;

    assign win_type = gnt0 ? 1'b1 : (gnt1 ? 1'b1 : cand2_t);
    assign win_pay  = gnt0 ? cand0_p : (gnt1 ? cand1_p : cand2_p);

    // Overflow occurs if a source arrives while its own 1-deep latch is occupied and it did not win
    logic ovf_s0;
    logic ovf_s1;
    logic ovf_s2;
    logic latch_ovf;

    assign ovf_s0    = !gnt0 && c0_cap_valid && p0_vld;
    assign ovf_s1    = !gnt1 && c1_cap_valid && p1_vld;
    assign ovf_s2    = !gnt2 && s2_in_v      && p2_vld;
    assign latch_ovf = ovf_s0 || ovf_s1 || ovf_s2;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sram_wen  <= 1'b0;
            sram_addr <= 8'h00;
            sram_din  <= 16'h0000;
            cap_wptr  <= 9'd0;
            cap_ovf   <= 1'b0;
            presc_cnt <= 9'd0;
            dt_cnt    <= 7'd0;
            uio_prev  <= 8'h00;
            p0_vld    <= 1'b0;
            p0_pay    <= 8'h00;
            p1_vld    <= 1'b0;
            p1_pay    <= 8'h00;
            p2_vld    <= 1'b0;
            p2_type   <= 1'b0;
            p2_pay    <= 8'h00;
        end else if (cap_clr) begin
            sram_wen  <= 1'b0;
            cap_wptr  <= 9'd0;
            cap_ovf   <= 1'b0;
            presc_cnt <= 9'd0;
            dt_cnt    <= 7'd0;
            uio_prev  <= uio_in_sync;
            p0_vld    <= 1'b0;
            p1_vld    <= 1'b0;
            p2_vld    <= 1'b0;
        end else if (!cap_run) begin
            sram_wen  <= 1'b0;
            presc_cnt <= 9'd0;
            dt_cnt    <= 7'd0;
            uio_prev  <= uio_in_sync;
            p0_vld    <= 1'b0;
            p1_vld    <= 1'b0;
            p2_vld    <= 1'b0;
        end else begin
            uio_prev <= uio_in_sync;

            // Update pending latch 0 (Core 0 CAP)
            if (gnt0) begin
                if (p0_vld && c0_cap_valid) begin
                    p0_vld <= 1'b1;
                    p0_pay <= c0_cap_tag;
                end else begin
                    p0_vld <= 1'b0;
                end
            end else if (c0_cap_valid && !p0_vld) begin
                p0_vld <= 1'b1;
                p0_pay <= c0_cap_tag;
            end

            // Update pending latch 1 (Core 1 CAP)
            if (gnt1) begin
                if (p1_vld && c1_cap_valid) begin
                    p1_vld <= 1'b1;
                    p1_pay <= c1_cap_tag;
                end else begin
                    p1_vld <= 1'b0;
                end
            end else if (c1_cap_valid && !p1_vld) begin
                p1_vld <= 1'b1;
                p1_pay <= c1_cap_tag;
            end

            // Update pending latch 2 (Edge / Wrap)
            if (gnt2) begin
                if (p2_vld && s2_in_v) begin
                    p2_vld  <= 1'b1;
                    p2_type <= s2_in_t;
                    p2_pay  <= s2_in_p;
                end else begin
                    p2_vld  <= 1'b0;
                end
            end else if (s2_in_v && !p2_vld) begin
                p2_vld  <= 1'b1;
                p2_type <= s2_in_t;
                p2_pay  <= s2_in_p;
            end

            // Capture SRAM write & delta-t update
            if (arb_fire) begin
                presc_cnt <= 9'd0;
                dt_cnt    <= 7'd0;
                if (!cap_full) begin
                    sram_wen  <= 1'b1;
                    sram_addr <= cap_wptr[7:0];
                    sram_din  <= {win_type, dt_cnt, win_pay};
                    cap_wptr  <= cap_wptr + 9'd1;
                end else begin
                    sram_wen  <= 1'b0;
                    cap_ovf   <= 1'b1;
                end
            end else begin
                sram_wen <= 1'b0;
                if (presc_tick) begin
                    presc_cnt <= 9'd0;
                    if (dt_cnt < 7'd127) begin
                        dt_cnt <= dt_cnt + 7'd1;
                    end
                end else begin
                    presc_cnt <= presc_cnt + 9'd1;
                end
            end

            if (latch_ovf) begin
                cap_ovf <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
