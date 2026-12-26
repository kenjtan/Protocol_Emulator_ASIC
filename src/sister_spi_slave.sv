/*
 * SISTER v1.2.1 — Oversampled Mode-0 Host SPI Slave
 * - Operates entirely in the 60 MHz clk domain on 2-FF synced SPI_* inputs
 * - Synchronous FSM reset when spi_cs_n_sync == 1'b1 (rst_n is sole async reset)
 * - 1 [DUMMY] byte on all read commands
 * - Supports WR_CSR, RD_CSR, WR_PROG0/1, RD_PROG0/1, RD_CAP, PUSH_TX0/1, POP_RX0/1
 * - POP_RX0/1 loads rx_dout and asserts rx_pop on the 1st SCLK rising edge of [HI_OUT]
 */

`timescale 1ns / 1ps
`default_nettype none
`include "sister_defs.vh"

module sister_spi_slave (
    input  logic        clk,
    input  logic        rst_n,

    // 2-FF synchronized SPI pins
    input  logic        spi_sclk_sync,
    input  logic        spi_mosi_sync,
    input  logic        spi_cs_n_sync,
    output logic        spi_miso,

    // Access guard status
    input  logic        core0_run,
    input  logic        core1_run,
    input  logic        cap_run,

    // CSR bus
    output logic        csr_wr_en,
    output logic [7:0]  csr_addr,
    output logic [15:0] csr_wdata,
    input  logic [15:0] csr_rdata,

    // Registered SRAM control outputs (shared addr/din, separate enables)
    output logic [7:0]  sram_addr,
    output logic [15:0] sram_din,
    output logic        p0_wen,
    output logic        p0_ren,
    output logic        p1_wen,
    output logic        p1_ren,
    output logic        cap_ren,
    input  logic [15:0] p0_dout,
    input  logic [15:0] p1_dout,
    input  logic [15:0] cap_dout,

    // Core TX/RX FIFO interfaces
    output logic        tx0_push,
    output logic        tx1_push,
    output logic [15:0] tx_wdata,
    output logic        rx0_pop,
    output logic        rx1_pop,
    input  logic [15:0] rx0_dout,
    input  logic        rx0_empty,
    input  logic [15:0] rx1_dout,
    input  logic        rx1_empty
);

    // FSM states
    localparam logic [3:0] ST_CMD    = 4'd0;
    localparam logic [3:0] ST_ADDR   = 4'd1;
    localparam logic [3:0] ST_DUMMY  = 4'd2;
    localparam logic [3:0] ST_WR_HI  = 4'd3;
    localparam logic [3:0] ST_WR_LO  = 4'd4;
    localparam logic [3:0] ST_RD_HI  = 4'd5;
    localparam logic [3:0] ST_RD_LO  = 4'd6;
    localparam logic [3:0] ST_POP_HI = 4'd7;
    localparam logic [3:0] ST_POP_LO = 4'd8;
    localparam logic [3:0] ST_DONE   = 4'd9;

    // Edge detector on 2-FF synced SCLK
    logic sclk_d;
    logic sclk_rise;
    logic sclk_fall;

    assign sclk_rise =  spi_sclk_sync && !sclk_d;
    assign sclk_fall = !spi_sclk_sync &&  sclk_d;

    // Byte shifter & FSM state
    logic [3:0]  state;
    logic [2:0]  bit_cnt;
    logic [7:0]  rx_shift;
    logic [7:0]  cmd;
    logic [7:0]  cur_addr;
    logic [7:0]  wr_hi;
    logic [7:0]  tx_shift;
    logic [7:0]  rd_lo;
    logic [15:0] rd_word;
    logic        miso_reg;

    // 2-stage read pipeline for registered-input SRAM readback
    // rd_pipe == 2'b01: SRAM is clocking the read on this posedge
    // rd_pipe == 2'b10: SRAM A_DOUT is valid on this posedge -> latch into rd_word
    logic [1:0]  rd_pipe;
    logic [1:0]  rd_src;  // 2'd0=P0, 2'd1=P1, 2'd2=CAP
    logic        rd_blocked;

    logic [7:0]  rx_byte_next;
    assign rx_byte_next = {rx_shift[6:0], spi_mosi_sync};

    // Active RX FIFO selection for POP_RX0 / POP_RX1
    logic        pop_sel_1;
    logic        rx_sel_emp;
    logic [15:0] rx_sel_data;

    assign pop_sel_1   = (cmd == `SPI_CMD_POP_RX1);
    assign rx_sel_emp  = pop_sel_1 ? rx1_empty : rx0_empty;
    assign rx_sel_data = rx_sel_emp ? 16'h0000 : (pop_sel_1 ? rx1_dout : rx0_dout);

    assign spi_miso = miso_reg;

    // Always track SCLK history so CS_N assertion never creates a false edge
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sclk_d <= 1'b0;
        end else begin
            sclk_d <= spi_sclk_sync;
        end
    end

    // Main SPI command & burst FSM (synchronous reset when spi_cs_n_sync == 1'b1)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_CMD;
            bit_cnt    <= 3'd0;
            rx_shift   <= 8'h00;
            cmd        <= 8'h00;
            cur_addr   <= 8'h00;
            wr_hi      <= 8'h00;
            tx_shift   <= 8'h00;
            rd_lo      <= 8'h00;
            rd_word    <= 16'h0000;
            miso_reg   <= 1'b0;
            rd_pipe    <= 2'b00;
            rd_src     <= 2'd0;
            rd_blocked <= 1'b0;

            csr_wr_en  <= 1'b0;
            csr_addr   <= 8'h00;
            csr_wdata  <= 16'h0000;

            sram_addr  <= 8'h00;
            sram_din   <= 16'h0000;
            p0_wen     <= 1'b0;
            p0_ren     <= 1'b0;
            p1_wen     <= 1'b0;
            p1_ren     <= 1'b0;
            cap_ren    <= 1'b0;

            tx0_push   <= 1'b0;
            tx1_push   <= 1'b0;
            tx_wdata   <= 16'h0000;
            rx0_pop    <= 1'b0;
            rx1_pop    <= 1'b0;
        end else if (spi_cs_n_sync) begin
            // Synchronous reset on CS_N deassertion
            state      <= ST_CMD;
            bit_cnt    <= 3'd0;
            rx_shift   <= 8'h00;
            cmd        <= 8'h00;
            cur_addr   <= 8'h00;
            wr_hi      <= 8'h00;
            tx_shift   <= 8'h00;
            rd_lo      <= 8'h00;
            rd_word    <= 16'h0000;
            miso_reg   <= 1'b0;
            rd_pipe    <= 2'b00;
            rd_src     <= 2'd0;
            rd_blocked <= 1'b0;

            csr_wr_en  <= 1'b0;
            p0_wen     <= 1'b0;
            p0_ren     <= 1'b0;
            p1_wen     <= 1'b0;
            p1_ren     <= 1'b0;
            cap_ren    <= 1'b0;
            tx0_push   <= 1'b0;
            tx1_push   <= 1'b0;
            rx0_pop    <= 1'b0;
            rx1_pop    <= 1'b0;
        end else begin
            // Default: clear 1-cycle strobes
            csr_wr_en <= 1'b0;
            p0_wen    <= 1'b0;
            p0_ren    <= 1'b0;
            p1_wen    <= 1'b0;
            p1_ren    <= 1'b0;
            cap_ren   <= 1'b0;
            tx0_push  <= 1'b0;
            tx1_push  <= 1'b0;
            rx0_pop   <= 1'b0;
            rx1_pop   <= 1'b0;

            // Advance SRAM read capture pipeline
            if (rd_pipe == 2'b01) begin
                rd_pipe <= 2'b10;
            end else if (rd_pipe == 2'b10) begin
                rd_pipe <= 2'b00;
                if (rd_blocked) begin
                    rd_word <= 16'h0000;
                end else begin
                    case (rd_src)
                        2'd0:    rd_word <= p0_dout;
                        2'd1:    rd_word <= p1_dout;
                        2'd2:    rd_word <= cap_dout;
                        default: rd_word <= 16'h0000;
                    endcase
                end
            end

            // Mode 0: Sample MOSI on SCLK rising edge
            if (sclk_rise) begin
                rx_shift <= rx_byte_next;

                // POP_RX0 / POP_RX1 burst pop rule:
                // Load rx_dout and assert rx_pop on the 1st SCLK rising edge of [HI_OUT]
                if ((state == ST_POP_HI) && (bit_cnt == 3'd0)) begin
                    rd_lo    <= rx_sel_data[7:0];
                    tx_shift <= {rx_sel_data[14:8], 1'b0};
                    if (!rx_sel_emp) begin
                        if (pop_sel_1) begin
                            rx1_pop <= 1'b1;
                        end else begin
                            rx0_pop <= 1'b1;
                        end
                    end
                end

                if (bit_cnt == 3'd7) begin
                    bit_cnt <= 3'd0;
                    case (state)
                        ST_CMD: begin
                            cmd <= rx_byte_next;
                            case (rx_byte_next)
                                `SPI_CMD_WR_CSR,
                                `SPI_CMD_RD_CSR,
                                `SPI_CMD_WR_PROG0,
                                `SPI_CMD_WR_PROG1,
                                `SPI_CMD_RD_PROG0,
                                `SPI_CMD_RD_PROG1,
                                `SPI_CMD_RD_CAP: begin
                                    state <= ST_ADDR;
                                end
                                `SPI_CMD_PUSH_TX0,
                                `SPI_CMD_PUSH_TX1: begin
                                    state <= ST_WR_HI;
                                end
                                `SPI_CMD_POP_RX0,
                                `SPI_CMD_POP_RX1: begin
                                    state <= ST_DUMMY;
                                end
                                default: begin
                                    state <= ST_DONE;
                                end
                            endcase
                        end

                        ST_ADDR: begin
                            cur_addr <= rx_byte_next;
                            csr_addr <= rx_byte_next;
                            case (cmd)
                                `SPI_CMD_WR_CSR,
                                `SPI_CMD_WR_PROG0,
                                `SPI_CMD_WR_PROG1: begin
                                    state <= ST_WR_HI;
                                end
                                `SPI_CMD_RD_CSR: begin
                                    state <= ST_DUMMY;
                                end
                                `SPI_CMD_RD_PROG0: begin
                                    sram_addr  <= rx_byte_next;
                                    p0_ren     <= !core0_run;
                                    rd_src     <= 2'd0;
                                    rd_blocked <= core0_run;
                                    rd_pipe    <= 2'b01;
                                    state      <= ST_DUMMY;
                                end
                                `SPI_CMD_RD_PROG1: begin
                                    sram_addr  <= rx_byte_next;
                                    p1_ren     <= !core1_run;
                                    rd_src     <= 2'd1;
                                    rd_blocked <= core1_run;
                                    rd_pipe    <= 2'b01;
                                    state      <= ST_DUMMY;
                                end
                                `SPI_CMD_RD_CAP: begin
                                    sram_addr  <= rx_byte_next;
                                    cap_ren    <= !cap_run;
                                    rd_src     <= 2'd2;
                                    rd_blocked <= cap_run;
                                    rd_pipe    <= 2'b01;
                                    state      <= ST_DUMMY;
                                end
                                default: begin
                                    state <= ST_DONE;
                                end
                            endcase
                        end

                        ST_DUMMY: begin
                            if (cmd == `SPI_CMD_RD_CSR) begin
                                tx_shift <= csr_rdata[15:8];
                                rd_lo    <= csr_rdata[7:0];
                                state    <= ST_RD_HI;
                            end else if ((cmd == `SPI_CMD_POP_RX0) || (cmd == `SPI_CMD_POP_RX1)) begin
                                state <= ST_POP_HI;
                            end else begin
                                // SRAM read completed during [DUMMY] byte
                                tx_shift <= rd_word[15:8];
                                rd_lo    <= rd_word[7:0];
                                state    <= ST_RD_HI;
                            end
                        end

                        ST_WR_HI: begin
                            wr_hi <= rx_byte_next;
                            state <= ST_WR_LO;
                        end

                        ST_WR_LO: begin
                            case (cmd)
                                `SPI_CMD_WR_CSR: begin
                                    csr_addr  <= cur_addr;
                                    csr_wdata <= {wr_hi, rx_byte_next};
                                    csr_wr_en <= 1'b1;
                                    state     <= ST_DONE;
                                end
                                `SPI_CMD_WR_PROG0: begin
                                    sram_addr <= cur_addr;
                                    sram_din  <= {wr_hi, rx_byte_next};
                                    p0_wen    <= !core0_run;
                                    cur_addr  <= cur_addr + 8'd1;
                                    state     <= ST_WR_HI;
                                end
                                `SPI_CMD_WR_PROG1: begin
                                    sram_addr <= cur_addr;
                                    sram_din  <= {wr_hi, rx_byte_next};
                                    p1_wen    <= !core1_run;
                                    cur_addr  <= cur_addr + 8'd1;
                                    state     <= ST_WR_HI;
                                end
                                `SPI_CMD_PUSH_TX0: begin
                                    tx_wdata <= {wr_hi, rx_byte_next};
                                    tx0_push <= 1'b1;
                                    state    <= ST_WR_HI;
                                end
                                `SPI_CMD_PUSH_TX1: begin
                                    tx_wdata <= {wr_hi, rx_byte_next};
                                    tx1_push <= 1'b1;
                                    state    <= ST_WR_HI;
                                end
                                default: begin
                                    state <= ST_DONE;
                                end
                            endcase
                        end

                        ST_RD_HI: begin
                            tx_shift <= rd_lo;
                            state    <= ST_RD_LO;
                            // Prefetch next SRAM word during [LO_OUT] for burst reads
                            if (cmd == `SPI_CMD_RD_PROG0) begin
                                cur_addr   <= cur_addr + 8'd1;
                                sram_addr  <= cur_addr + 8'd1;
                                p0_ren     <= !core0_run;
                                rd_src     <= 2'd0;
                                rd_blocked <= core0_run;
                                rd_pipe    <= 2'b01;
                            end else if (cmd == `SPI_CMD_RD_PROG1) begin
                                cur_addr   <= cur_addr + 8'd1;
                                sram_addr  <= cur_addr + 8'd1;
                                p1_ren     <= !core1_run;
                                rd_src     <= 2'd1;
                                rd_blocked <= core1_run;
                                rd_pipe    <= 2'b01;
                            end else if (cmd == `SPI_CMD_RD_CAP) begin
                                cur_addr   <= cur_addr + 8'd1;
                                sram_addr  <= cur_addr + 8'd1;
                                cap_ren    <= !cap_run;
                                rd_src     <= 2'd2;
                                rd_blocked <= cap_run;
                                rd_pipe    <= 2'b01;
                            end
                        end

                        ST_RD_LO: begin
                            if (cmd == `SPI_CMD_RD_CSR) begin
                                tx_shift <= 8'h00;
                                state    <= ST_DONE;
                            end else begin
                                tx_shift <= rd_word[15:8];
                                rd_lo    <= rd_word[7:0];
                                state    <= ST_RD_HI;
                            end
                        end

                        ST_POP_HI: begin
                            tx_shift <= rd_lo;
                            state    <= ST_POP_LO;
                        end

                        ST_POP_LO: begin
                            state <= ST_POP_HI;
                        end

                        default: begin
                            state <= ST_DONE;
                        end
                    endcase
                end else begin
                    bit_cnt <= bit_cnt + 3'd1;
                end
            end

            // Mode 0: Launch next MISO bit on SCLK falling edge
            if (sclk_fall) begin
                if ((state == ST_POP_HI) && (bit_cnt == 3'd0)) begin
                    // Present MSB of current RX FIFO head without popping yet
                    miso_reg <= rx_sel_data[15];
                end else if ((state == ST_RD_HI) || (state == ST_RD_LO) ||
                             (state == ST_POP_HI) || (state == ST_POP_LO)) begin
                    miso_reg <= tx_shift[7];
                    tx_shift <= {tx_shift[6:0], 1'b0};
                end else begin
                    miso_reg <= 1'b0;
                end
            end
        end
    end

endmodule

`default_nettype wire
