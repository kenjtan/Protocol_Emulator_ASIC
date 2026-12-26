/*
 * SISTER v1.2.1 — Active Protocol Core (ISA v1.2.1)
 * - Startup FSM: IDLE -> PREFETCH (1 sys clk) -> RUN
 * - Registered PC drives Program SRAM A_ADDR directly; executes from SRAM A_DOUT
 * - Hardware CLKDIV >= 2 guarantees zero-jitter sequential & branch execution
 * - Instantiates 4x16b TX FIFO and 4x16b RX FIFO
 */

`timescale 1ns / 1ps
`default_nettype none
`include "sister_defs.vh"

module sister_core (
    input  logic        clk,
    input  logic        rst_n,

    // Control & configuration from CSR
    input  logic        core_run,
    input  logic        sw_rst_cores,
    input  logic [15:0] clkdiv,
    input  logic [15:0] timeout_lim,
    input  logic [14:0] pin_cfg1,
    input  logic [15:0] pin_cfg2,

    // Program SRAM interface (read-only when core_run == 1)
    output logic [7:0]  sram_addr,
    output logic        sram_en,
    input  logic [15:0] sram_dout,

    // 2-FF synced DUT pin inputs
    input  logic [7:0]  uio_in_sync,

    // Pin router write strobes (combinational on execution tick)
    output logic        pin_wr_out_en,
    output logic        pin_wr_out_dir_en,
    output logic [7:0]  pin_wr_out_data,
    output logic        pin_wr_set_en,
    output logic        pin_wr_set_dir_en,
    output logic [4:0]  pin_wr_set_data,
    output logic        pin_wr_side_en,
    output logic        pin_wr_side_val,

    // Shared IRQ interface
    input  logic [3:0]  irq_in,
    output logic [3:0]  irq_set_o,
    output logic [3:0]  irq_clr_o,

    // Sniffer CAP event pulse (1-cycle registered)
    output logic        cap_valid_o,
    output logic [7:0]  cap_tag_o,

    // Host SPI FIFO ports
    input  logic        host_tx_push,
    input  logic [15:0] host_tx_din,
    output logic        tx_full,
    input  logic        host_rx_pop,
    output logic [15:0] rx_dout,
    output logic        rx_empty,

    // Live status & debug
    output logic        active,
    output logic        timeout_flag,
    output logic [7:0]  dbg_pc,
    output logic [7:0]  dbg_x_lo
);

    // Core startup FSM states
    localparam logic [1:0] ST_IDLE     = 2'd0;
    localparam logic [1:0] ST_PREFETCH = 2'd1;
    localparam logic [1:0] ST_RUN      = 2'd2;

    // Decode CSR pin_cfg1 / pin_cfg2 fields
    logic [2:0] in_base;
    logic [2:0] jmp_pin;
    logic       shift_dir;
    logic       side_en;
    logic [7:0] pc_start;

    assign in_base   = pin_cfg1[11:9];
    assign jmp_pin   = pin_cfg1[14:12];
    assign shift_dir = pin_cfg2[0];
    assign side_en   = pin_cfg2[1];
    assign pc_start  = pin_cfg2[15:8];

    // Hardware floor: CLKDIV >= 2
    logic [15:0] clkdiv_eff;
    assign clkdiv_eff = (clkdiv < 16'd2) ? 16'd2 : clkdiv;

    // Core architectural state
    logic [1:0]  state;
    logic [7:0]  pc;
    logic [15:0] div_cnt;
    logic [3:0]  delay_cnt;
    logic [15:0] reg_x;
    logic [15:0] reg_y;
    logic [15:0] osr;
    logic [4:0]  osr_cnt;
    logic [15:0] isr;
    logic [4:0]  isr_cnt;
    logic [15:0] timeout_cnt;

    // Registered PC drives Program SRAM directly; active in PREFETCH and RUN
    assign active    = (state != ST_IDLE);
    assign sram_en   = (state != ST_IDLE);
    assign sram_addr = pc;
    assign dbg_pc    = pc;
    assign dbg_x_lo  = reg_x[7:0];

    // Internal FIFO signals
    logic [15:0] tx_dout;
    logic        tx_empty;
    logic        rx_full;
    logic        core_tx_pop;
    logic        core_rx_push;

    sister_fifo #(
        .DATA_W (16),
        .ADDR_W (2)
    ) u_tx_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .flush (sw_rst_cores),
        .push  (host_tx_push),
        .din   (host_tx_din),
        .pop   (core_tx_pop),
        .dout  (tx_dout),
        .full  (tx_full),
        .empty (tx_empty)
    );

    sister_fifo #(
        .DATA_W (16),
        .ADDR_W (2)
    ) u_rx_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .flush (sw_rst_cores),
        .push  (core_rx_push),
        .din   (isr),
        .pop   (host_rx_pop),
        .dout  (rx_dout),
        .full  (rx_full),
        .empty (rx_empty)
    );

    // -----------------------------------------------------------------------
    // Instruction decode directly from SRAM A_DOUT
    // -----------------------------------------------------------------------
    logic [15:0] instr;
    logic [2:0]  op;
    logic        side_bit;
    logic [3:0]  delay_v;
    logic [7:0]  operand;

    assign instr    = sram_dout;
    assign op       = instr[15:13];
    assign side_bit = instr[12];
    assign delay_v  = instr[11:8];
    assign operand  = instr[7:0];

    // Common subfields
    logic [2:0]  sub_hi;
    logic [4:0]  imm5;
    logic [1:0]  sh_code;
    logic [1:0]  mov_mod;
    logic [2:0]  mov_src;

    assign sub_hi  = operand[7:5];
    assign imm5    = operand[4:0];
    assign sh_code = operand[1:0];
    assign mov_mod = operand[4:3];
    assign mov_src = operand[2:0];

    // Execution strobe: first cycle of RUN and every CLKDIV cycles thereafter
    logic tick_en;
    logic exec_en;
    assign tick_en = core_run && !sw_rst_cores && (state == ST_RUN) && (div_cnt == 16'd0);
    assign exec_en = tick_en && (delay_cnt == 4'd0);

    // Rotated input pins (uio_in_sync rotated right by in_base)
    logic [15:0] pins_dbl;
    logic [15:0] pins_sh;
    logic [7:0]  pins_rot;

    assign pins_dbl = {uio_in_sync, uio_in_sync};
    assign pins_sh  = pins_dbl >> in_base;
    assign pins_rot = pins_sh[7:0];

    // Shift width N (1, 2, 4, 8)
    logic [4:0] shift_n;
    always_comb begin
        case (sh_code)
            2'b00:   shift_n = 5'd1;
            2'b01:   shift_n = 5'd2;
            2'b10:   shift_n = 5'd4;
            default: shift_n = 5'd8;
        endcase
    end

    // OUT shift extraction & next OSR (pre-sliced outside always_comb for clean iverilog -g2012)
    logic [7:0]  out_msb_1, out_msb_2, out_msb_4, out_msb_8;
    logic [15:0] osr_msb_1, osr_msb_2, osr_msb_4, osr_msb_8;
    logic [7:0]  out_lsb_1, out_lsb_2, out_lsb_4, out_lsb_8;
    logic [15:0] osr_lsb_1, osr_lsb_2, osr_lsb_4, osr_lsb_8;

    assign out_msb_1 = {7'b0, osr[15]};
    assign osr_msb_1 = {osr[14:0], 1'b0};
    assign out_msb_2 = {6'b0, osr[15:14]};
    assign osr_msb_2 = {osr[13:0], 2'b0};
    assign out_msb_4 = {4'b0, osr[15:12]};
    assign osr_msb_4 = {osr[11:0], 4'b0};
    assign out_msb_8 = osr[15:8];
    assign osr_msb_8 = {osr[7:0], 8'b0};

    assign out_lsb_1 = {7'b0, osr[0]};
    assign osr_lsb_1 = {1'b0, osr[15:1]};
    assign out_lsb_2 = {6'b0, osr[1:0]};
    assign osr_lsb_2 = {2'b0, osr[15:2]};
    assign out_lsb_4 = {4'b0, osr[3:0]};
    assign osr_lsb_4 = {4'b0, osr[15:4]};
    assign out_lsb_8 = osr[7:0];
    assign osr_lsb_8 = {8'b0, osr[15:8]};

    logic [7:0]  out_val;
    logic [15:0] osr_shifted;
    always_comb begin
        if (!shift_dir) begin
            // MSB-first (shift left)
            case (sh_code)
                2'b00: begin
                    out_val     = out_msb_1;
                    osr_shifted = osr_msb_1;
                end
                2'b01: begin
                    out_val     = out_msb_2;
                    osr_shifted = osr_msb_2;
                end
                2'b10: begin
                    out_val     = out_msb_4;
                    osr_shifted = osr_msb_4;
                end
                default: begin
                    out_val     = out_msb_8;
                    osr_shifted = osr_msb_8;
                end
            endcase
        end else begin
            // LSB-first (shift right)
            case (sh_code)
                2'b00: begin
                    out_val     = out_lsb_1;
                    osr_shifted = osr_lsb_1;
                end
                2'b01: begin
                    out_val     = out_lsb_2;
                    osr_shifted = osr_lsb_2;
                end
                2'b10: begin
                    out_val     = out_lsb_4;
                    osr_shifted = osr_lsb_4;
                end
                default: begin
                    out_val     = out_lsb_8;
                    osr_shifted = osr_lsb_8;
                end
            endcase
        end
    end

    // IN source & next ISR (pre-sliced outside always_comb for clean iverilog -g2012)
    logic [7:0]  reg_x_lo;
    logic [7:0]  reg_y_lo;
    logic [7:0]  in_src_val;
    logic [15:0] isr_msb_1, isr_msb_2, isr_msb_4, isr_msb_8;
    logic [15:0] isr_lsb_1, isr_lsb_2, isr_lsb_4, isr_lsb_8;
    logic [15:0] isr_shifted;

    assign reg_x_lo = reg_x[7:0];
    assign reg_y_lo = reg_y[7:0];

    always_comb begin
        case (sub_hi)
            `IN_SRC_PINS: in_src_val = pins_rot;
            `IN_SRC_X:    in_src_val = reg_x_lo;
            `IN_SRC_Y:    in_src_val = reg_y_lo;
            `IN_SRC_ZERO: in_src_val = 8'h00;
            default:      in_src_val = 8'h00;
        endcase
    end

    assign isr_msb_1 = {isr[14:0], in_src_val[0]};
    assign isr_msb_2 = {isr[13:0], in_src_val[1:0]};
    assign isr_msb_4 = {isr[11:0], in_src_val[3:0]};
    assign isr_msb_8 = {isr[7:0],  in_src_val[7:0]};

    assign isr_lsb_1 = {in_src_val[0],   isr[15:1]};
    assign isr_lsb_2 = {in_src_val[1:0], isr[15:2]};
    assign isr_lsb_4 = {in_src_val[3:0], isr[15:4]};
    assign isr_lsb_8 = {in_src_val[7:0], isr[15:8]};

    always_comb begin
        if (!shift_dir) begin
            // MSB-first (shift left into ISR)
            case (sh_code)
                2'b00:   isr_shifted = isr_msb_1;
                2'b01:   isr_shifted = isr_msb_2;
                2'b10:   isr_shifted = isr_msb_4;
                default: isr_shifted = isr_msb_8;
            endcase
        end else begin
            // LSB-first (shift right into ISR)
            case (sh_code)
                2'b00:   isr_shifted = isr_lsb_1;
                2'b01:   isr_shifted = isr_lsb_2;
                2'b10:   isr_shifted = isr_lsb_4;
                default: isr_shifted = isr_lsb_8;
            endcase
        end
    end

    // MOV source & modifier
    logic [15:0] mov_raw;
    logic [15:0] mov_val;
    logic [15:0] mov_rev;

    assign mov_rev = {
        mov_raw[0],  mov_raw[1],  mov_raw[2],  mov_raw[3],
        mov_raw[4],  mov_raw[5],  mov_raw[6],  mov_raw[7],
        mov_raw[8],  mov_raw[9],  mov_raw[10], mov_raw[11],
        mov_raw[12], mov_raw[13], mov_raw[14], mov_raw[15]
    };

    always_comb begin
        case (mov_src)
            `MOV_PINS: mov_raw = {8'h00, pins_rot};
            `MOV_X:    mov_raw = reg_x;
            `MOV_Y:    mov_raw = reg_y;
            `MOV_OSR:  mov_raw = osr;
            `MOV_ISR:  mov_raw = isr;
            `MOV_NULL: mov_raw = 16'h0000;
            default:   mov_raw = 16'h0000;
        endcase

        case (mov_mod)
            `MOV_MOD_NONE: mov_val = mov_raw;
            `MOV_MOD_INV:  mov_val = ~mov_raw;
            `MOV_MOD_REV:  mov_val = mov_rev;
            default:       mov_val = mov_raw;
        endcase
    end

    // JMP condition evaluation
    logic jmp_taken;
    always_comb begin
        case (sub_hi)
            `JMP_ALWAYS:    jmp_taken = 1'b1;
            `JMP_X_DEC:     jmp_taken = (reg_x != 16'd0);
            `JMP_Y_DEC:     jmp_taken = (reg_y != 16'd0);
            `JMP_X_NEQ_Y:   jmp_taken = (reg_x != reg_y);
            `JMP_PIN_HIGH:  jmp_taken = (uio_in_sync[jmp_pin] == 1'b1);
            `JMP_PIN_LOW:   jmp_taken = (uio_in_sync[jmp_pin] == 1'b0);
            `JMP_TIMEOUT:   jmp_taken = timeout_flag;
            `JMP_OSR_EMPTY: jmp_taken = (osr_cnt == 5'd0);
            default:        jmp_taken = 1'b0;
        endcase
    end

    logic [7:0] pc_branch;
    assign pc_branch = pc + {{3{imm5[4]}}, imm5};

    // WAIT_TO evaluation
    logic       wait_pol;
    logic       wait_src;
    logic       wait_to_en;
    logic [2:0] wait_idx;
    logic       wait_bit;
    logic       wait_match;
    logic       wait_to_hit;

    assign wait_pol    = operand[7];
    assign wait_src    = operand[6];
    assign wait_to_en  = operand[5];
    assign wait_idx    = operand[2:0];
    assign wait_bit    = wait_src ? irq_in[wait_idx[1:0]] : uio_in_sync[wait_idx];
    assign wait_match  = (wait_bit == wait_pol);
    assign wait_to_hit = wait_to_en && (timeout_cnt >= timeout_lim);

    // FIFO fields
    logic fifo_dir;
    logic fifo_blk;
    assign fifo_dir = operand[7];
    assign fifo_blk = operand[6];

    // Combinational FIFO pop/push strobes
    always_comb begin
        core_tx_pop  = 1'b0;
        core_rx_push = 1'b0;
        if (exec_en && (op == `OP_FIFO)) begin
            if (!fifo_dir && !tx_empty) begin
                core_tx_pop = 1'b1;
            end else if (fifo_dir && !rx_full) begin
                core_rx_push = 1'b1;
            end
        end
    end

    // Combinational Pin Router write strobes
    logic is_out_pins;
    logic is_mov_pins;
    assign is_out_pins = exec_en && (op == `OP_OUT) && (sub_hi == `OUT_DST_PINS);
    assign is_mov_pins = exec_en && (op == `OP_MOV) && (sub_hi == `MOV_PINS);

    assign pin_wr_out_en     = is_out_pins || is_mov_pins;
    assign pin_wr_out_dir_en = exec_en && (op == `OP_OUT) && (sub_hi == `OUT_DST_PINDIRS);
    assign pin_wr_out_data   = is_mov_pins ? mov_val[7:0] : out_val;

    assign pin_wr_set_en     = exec_en && (op == `OP_SET) && (sub_hi == `SET_DST_PINS);
    assign pin_wr_set_dir_en = exec_en && (op == `OP_SET) && (sub_hi == `SET_DST_PINDIRS);
    assign pin_wr_set_data   = imm5;

    assign pin_wr_side_en    = exec_en && side_en;
    assign pin_wr_side_val   = side_bit;

    // Combinational IRQ set/clear pulses
    logic is_irq_set;
    logic is_irq_clr;
    assign is_irq_set = exec_en && (op == `OP_SET) && (sub_hi == `SET_DST_IRQ_SET);
    assign is_irq_clr = exec_en && (op == `OP_SET) && (sub_hi == `SET_DST_IRQ_CLR);
    assign irq_set_o  = is_irq_set ? (4'b0001 << imm5[1:0]) : 4'b0000;
    assign irq_clr_o  = is_irq_clr ? (4'b0001 << imm5[1:0]) : 4'b0000;

    // Next saturating counters for OSR/ISR
    logic [4:0] osr_cnt_next;
    logic [5:0] isr_cnt_sum;
    logic [4:0] isr_cnt_next;

    assign osr_cnt_next = (osr_cnt > shift_n) ? (osr_cnt - shift_n) : 5'd0;
    assign isr_cnt_sum  = {1'b0, isr_cnt} + {1'b0, shift_n};
    assign isr_cnt_next = (isr_cnt_sum >= 6'd16) ? 5'd16 : isr_cnt_sum[4:0];

    // -----------------------------------------------------------------------
    // Sequential Core Execution & Startup FSM
    // -----------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            pc           <= 8'h00;
            div_cnt      <= 16'd0;
            delay_cnt    <= 4'd0;
            reg_x        <= 16'd0;
            reg_y        <= 16'd0;
            osr          <= 16'd0;
            osr_cnt      <= 5'd0;
            isr          <= 16'd0;
            isr_cnt      <= 5'd0;
            timeout_cnt  <= 16'd0;
            timeout_flag <= 1'b0;
            cap_valid_o  <= 1'b0;
            cap_tag_o    <= 8'h00;
        end else begin
            // Default: 1-cycle CAP pulse
            cap_valid_o <= 1'b0;

            if (sw_rst_cores) begin
                state        <= core_run ? ST_PREFETCH : ST_IDLE;
                pc           <= pc_start;
                div_cnt      <= 16'd0;
                delay_cnt    <= 4'd0;
                reg_x        <= 16'd0;
                reg_y        <= 16'd0;
                osr          <= 16'd0;
                osr_cnt      <= 5'd0;
                isr          <= 16'd0;
                isr_cnt      <= 5'd0;
                timeout_cnt  <= 16'd0;
                timeout_flag <= 1'b0;
            end else if (!core_run) begin
                state        <= ST_IDLE;
                pc           <= pc_start;
                div_cnt      <= 16'd0;
                delay_cnt    <= 4'd0;
                timeout_cnt  <= 16'd0;
                timeout_flag <= 1'b0;
            end else begin
                case (state)
                    ST_IDLE: begin
                        state        <= ST_PREFETCH;
                        pc           <= pc_start;
                        div_cnt      <= 16'd0;
                        delay_cnt    <= 4'd0;
                        timeout_cnt  <= 16'd0;
                        timeout_flag <= 1'b0;
                    end

                    ST_PREFETCH: begin
                        // 1 system clock prefetch so MEM[pc_start] appears on A_DOUT
                        state   <= ST_RUN;
                        div_cnt <= 16'd0;
                    end

                    ST_RUN: begin
                        // CLKDIV divider counter
                        if (div_cnt == 16'd0) begin
                            div_cnt <= clkdiv_eff - 16'd1;
                        end else begin
                            div_cnt <= div_cnt - 16'd1;
                        end

                        if (div_cnt == 16'd0) begin
                            if (delay_cnt != 4'd0) begin
                                delay_cnt <= delay_cnt - 4'd1;
                            end else begin
                                case (op)
                                    `OP_JMP: begin
                                        if (sub_hi == `JMP_X_DEC) begin
                                            reg_x <= reg_x - 16'd1;
                                        end else if (sub_hi == `JMP_Y_DEC) begin
                                            reg_y <= reg_y - 16'd1;
                                        end
                                        pc        <= jmp_taken ? pc_branch : (pc + 8'd1);
                                        delay_cnt <= delay_v;
                                    end

                                    `OP_OUT: begin
                                        osr     <= osr_shifted;
                                        osr_cnt <= osr_cnt_next;
                                        if (sub_hi == `OUT_DST_X) begin
                                            reg_x <= {8'h00, out_val};
                                        end else if (sub_hi == `OUT_DST_Y) begin
                                            reg_y <= {8'h00, out_val};
                                        end
                                        pc        <= pc + 8'd1;
                                        delay_cnt <= delay_v;
                                    end

                                    `OP_IN: begin
                                        isr       <= isr_shifted;
                                        isr_cnt   <= isr_cnt_next;
                                        pc        <= pc + 8'd1;
                                        delay_cnt <= delay_v;
                                    end

                                    `OP_SET: begin
                                        if (sub_hi == `SET_DST_X) begin
                                            reg_x <= {11'd0, imm5};
                                        end else if (sub_hi == `SET_DST_Y) begin
                                            reg_y <= {11'd0, imm5};
                                        end
                                        pc        <= pc + 8'd1;
                                        delay_cnt <= delay_v;
                                    end

                                    `OP_WAIT_TO: begin
                                        if (wait_match) begin
                                            timeout_flag <= 1'b0;
                                            timeout_cnt  <= 16'd0;
                                            pc           <= pc + 8'd1;
                                            delay_cnt    <= delay_v;
                                        end else if (wait_to_hit) begin
                                            timeout_flag <= 1'b1;
                                            timeout_cnt  <= 16'd0;
                                            pc           <= pc + 8'd1;
                                            delay_cnt    <= delay_v;
                                        end else begin
                                            // Stall on current instruction
                                            if (wait_to_en) begin
                                                timeout_cnt <= timeout_cnt + 16'd1;
                                            end else begin
                                                timeout_cnt <= 16'd0;
                                            end
                                        end
                                    end

                                    `OP_FIFO: begin
                                        if (!fifo_dir) begin
                                            // PULL: TX FIFO -> OSR
                                            if (!tx_empty) begin
                                                osr       <= tx_dout;
                                                osr_cnt   <= 5'd16;
                                                pc        <= pc + 8'd1;
                                                delay_cnt <= delay_v;
                                            end else if (!fifo_blk) begin
                                                osr       <= reg_x;
                                                osr_cnt   <= 5'd16;
                                                pc        <= pc + 8'd1;
                                                delay_cnt <= delay_v;
                                            end
                                        end else begin
                                            // PUSH: ISR -> RX FIFO
                                            if (!rx_full || !fifo_blk) begin
                                                isr       <= 16'd0;
                                                isr_cnt   <= 5'd0;
                                                pc        <= pc + 8'd1;
                                                delay_cnt <= delay_v;
                                            end
                                        end
                                    end

                                    `OP_MOV: begin
                                        case (sub_hi)
                                            `MOV_X:   reg_x <= mov_val;
                                            `MOV_Y:   reg_y <= mov_val;
                                            `MOV_OSR: begin
                                                osr     <= mov_val;
                                                osr_cnt <= 5'd16;
                                            end
                                            `MOV_ISR: begin
                                                isr     <= mov_val;
                                                isr_cnt <= 5'd0;
                                            end
                                            default: begin
                                                // MOV_PINS handled by pin router, MOV_NULL is no-op
                                            end
                                        endcase
                                        pc        <= pc + 8'd1;
                                        delay_cnt <= delay_v;
                                    end

                                    `OP_CAP: begin
                                        cap_valid_o <= 1'b1;
                                        cap_tag_o   <= operand;
                                        pc          <= pc + 8'd1;
                                        delay_cnt   <= delay_v;
                                    end

                                    default: begin
                                        pc <= pc + 8'd1;
                                    end
                                endcase
                            end
                        end
                    end

                    default: begin
                        state <= ST_IDLE;
                    end
                endcase
            end
        end
    end

endmodule

`default_nettype wire
