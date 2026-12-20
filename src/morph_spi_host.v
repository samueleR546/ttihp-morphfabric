/*
 * Copyright (c) 2026 Samuele Ravetta
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host SPI Slave (Mode 0: CPOL=0, CPHA=0, MSB-first) on uio[7:4]:
 *   uio[7] = SCLK (input), uio[6] = MISO (tri-state when CS_n=1),
 *   uio[5] = MOSI (input), uio[4] = CS_n (active-low input).
 *
 * 2-FF CDC synchronizers bring all SPI inputs cleanly into the single clk
 * domain. A 22-state non-wrapping byte-phase FSM implements commands 0x01..0x08.
 */

`ifndef MORPH_SPI_HOST_V
`define MORPH_SPI_HOST_V

`default_nettype none

module morph_spi_host (
    input  wire        clk,
    input  wire        rst_n,

    // Raw Host SPI pins (uio[7], uio[5], uio[4])
    input  wire        spi_sclk_in,
    input  wire        spi_mosi_in,
    input  wire        spi_cs_n_in,
    output wire        spi_miso_out,
    output wire        spi_miso_oe,

    // Status & readback inputs
    input  wire [7:0]  status_byte,
    input  wire [15:0] spi_sram_rd_buf,
    input  wire        rx_fifo_empty,
    input  wire [15:0] rx_fifo_head,
    input  wire [31:0] crc_final,

    // Combinational single-cycle request outputs (same-edge capture)
    output wire        spi_sram_wr_req,
    output wire        spi_sram_rd_req,
    output wire [7:0]  spi_req_addr,
    output wire [15:0] spi_req_wdata,
    output wire        spi_load_run_req,
    output wire [1:0]  spi_load_run_ctx,
    output wire        spi_tx_push,
    output wire [15:0] spi_tx_push_data,
    output wire        spi_rx_pop,
    output wire        spi_ctrl_req,
    output wire [7:0]  spi_ctrl_val
);

    // Non-wrapping byte-phase FSM states (SPEC / golden_model 1:1)
    localparam [4:0] ST_CMD       = 5'd0;
    localparam [4:0] ST_W_ADDR    = 5'd1;
    localparam [4:0] ST_W_HI      = 5'd2;
    localparam [4:0] ST_W_LO      = 5'd3;
    localparam [4:0] ST_R_ADDR    = 5'd4;
    localparam [4:0] ST_R_DUMMY   = 5'd5;
    localparam [4:0] ST_R_HI      = 5'd6;
    localparam [4:0] ST_R_LO      = 5'd7;
    localparam [4:0] ST_LOAD_CTX  = 5'd8;
    localparam [4:0] ST_TX_HI     = 5'd9;
    localparam [4:0] ST_TX_LO     = 5'd10;
    localparam [4:0] ST_RX_DUMMY  = 5'd11;
    localparam [4:0] ST_RX_HI     = 5'd12;
    localparam [4:0] ST_RX_LO     = 5'd13;
    localparam [4:0] ST_STATUS    = 5'd14;
    localparam [4:0] ST_CTRL      = 5'd15;
    localparam [4:0] ST_CRC_DUMMY = 5'd16;
    localparam [4:0] ST_CRC3      = 5'd17;
    localparam [4:0] ST_CRC2      = 5'd18;
    localparam [4:0] ST_CRC1      = 5'd19;
    localparam [4:0] ST_CRC0      = 5'd20;
    localparam [4:0] ST_IDLE_WAIT = 5'd21;

    // Host SPI command opcodes
    localparam [7:0] CMD_WRITE_SRAM   = 8'h01;
    localparam [7:0] CMD_READ_SRAM    = 8'h02;
    localparam [7:0] CMD_LOAD_AND_RUN = 8'h03;
    localparam [7:0] CMD_PUSH_TX_FIFO = 8'h04;
    localparam [7:0] CMD_POP_RX_FIFO  = 8'h05;
    localparam [7:0] CMD_READ_STATUS  = 8'h06;
    localparam [7:0] CMD_WRITE_CTRL   = 8'h07;
    localparam [7:0] CMD_READ_CRC32   = 8'h08;

    // 2-FF CDC synchronizers & SCLK edge detector
    reg spi_csn_ff1, spi_csn_ff2;
    reg spi_mosi_ff1, spi_mosi_ff2;
    reg spi_sclk_ff1, spi_sclk_ff2, spi_sclk_d;

    // FSM & shift registers
    reg [4:0]  spi_state;
    reg [2:0]  spi_bit_cnt;
    reg [6:0]  spi_rx_shift;
    reg [7:0]  spi_tx_shift;
    reg [7:0]  spi_addr;
    reg [7:0]  spi_hi_byte;
    reg [7:0]  spi_lo_buf;
    reg        spi_pop_valid;
    reg [23:0] spi_crc_snap;

    wire sclk_rise =  spi_sclk_ff2 & ~spi_sclk_d;
    wire sclk_fall = ~spi_sclk_ff2 &  spi_sclk_d;

    wire [7:0] next_byte = {spi_rx_shift, spi_mosi_ff2};
    wire       byte_done = (~spi_csn_ff2) & sclk_rise & (spi_bit_cnt == 3'd7);

    // MISO outputs
    assign spi_miso_oe  = ~spi_cs_n_in;
    assign spi_miso_out = spi_csn_ff2 ? 1'b0 : spi_tx_shift[7];

    // Combinational single-cycle requests decoded on the 8th rising edge
    assign spi_sram_wr_req  = byte_done & (spi_state == ST_W_LO);
    assign spi_sram_rd_req  = byte_done & ((spi_state == ST_R_ADDR) | (spi_state == ST_R_HI));
    assign spi_req_addr     = (spi_state == ST_R_ADDR) ? next_byte :
                              ((spi_state == ST_R_HI)  ? (spi_addr + 8'd1) : spi_addr);
    assign spi_req_wdata    = {spi_hi_byte, next_byte};
    assign spi_load_run_req = byte_done & (spi_state == ST_LOAD_CTX);
    assign spi_load_run_ctx = next_byte[1:0];
    assign spi_tx_push      = byte_done & (spi_state == ST_TX_LO);
    assign spi_tx_push_data = {spi_hi_byte, next_byte};
    assign spi_rx_pop       = byte_done & (spi_state == ST_RX_HI) & spi_pop_valid;
    assign spi_ctrl_req     = byte_done & (spi_state == ST_CTRL);
    assign spi_ctrl_val     = next_byte;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spi_csn_ff1   <= 1'b1;
            spi_csn_ff2   <= 1'b1;
            spi_mosi_ff1  <= 1'b0;
            spi_mosi_ff2  <= 1'b0;
            spi_sclk_ff1  <= 1'b0;
            spi_sclk_ff2  <= 1'b0;
            spi_sclk_d    <= 1'b0;
            spi_state     <= ST_CMD;
            spi_bit_cnt   <= 3'd0;
            spi_rx_shift  <= 7'd0;
            spi_tx_shift  <= 8'd0;
            spi_addr      <= 8'd0;
            spi_hi_byte   <= 8'd0;
            spi_lo_buf    <= 8'd0;
            spi_pop_valid <= 1'b0;
            spi_crc_snap  <= 24'd0;
        end else begin
            // Always update CDC synchronizers
            spi_csn_ff1  <= spi_cs_n_in;
            spi_csn_ff2  <= spi_csn_ff1;
            spi_mosi_ff1 <= spi_mosi_in;
            spi_mosi_ff2 <= spi_mosi_ff1;
            spi_sclk_ff1 <= spi_sclk_in;
            spi_sclk_ff2 <= spi_sclk_ff1;
            spi_sclk_d   <= spi_sclk_ff2;

            if (spi_csn_ff2) begin
                spi_state     <= ST_CMD;
                spi_bit_cnt   <= 3'd0;
                spi_rx_shift  <= 7'd0;
                spi_tx_shift  <= 8'd0;
                spi_pop_valid <= 1'b0;
            end else begin
                if (sclk_rise) begin
                    spi_rx_shift <= next_byte[6:0];
                    if (spi_bit_cnt == 3'd7) begin
                        spi_bit_cnt <= 3'd0;
                        case (spi_state)
                            ST_CMD: begin
                                case (next_byte)
                                    CMD_WRITE_SRAM:   spi_state <= ST_W_ADDR;
                                    CMD_READ_SRAM:    spi_state <= ST_R_ADDR;
                                    CMD_LOAD_AND_RUN: spi_state <= ST_LOAD_CTX;
                                    CMD_PUSH_TX_FIFO: spi_state <= ST_TX_HI;
                                    CMD_POP_RX_FIFO:  spi_state <= ST_RX_DUMMY;
                                    CMD_READ_STATUS:  spi_state <= ST_STATUS;
                                    CMD_WRITE_CTRL:   spi_state <= ST_CTRL;
                                    CMD_READ_CRC32:   spi_state <= ST_CRC_DUMMY;
                                    default:          spi_state <= ST_IDLE_WAIT;
                                endcase
                            end
                            ST_W_ADDR: begin
                                spi_addr  <= next_byte;
                                spi_state <= ST_W_HI;
                            end
                            ST_W_HI: begin
                                spi_hi_byte <= next_byte;
                                spi_state   <= ST_W_LO;
                            end
                            ST_W_LO: begin
                                spi_addr  <= spi_addr + 8'd1;
                                spi_state <= ST_W_HI;
                            end
                            ST_R_ADDR: begin
                                spi_addr  <= next_byte;
                                spi_state <= ST_R_DUMMY;
                            end
                            ST_R_DUMMY: begin
                                spi_state <= ST_R_HI;
                            end
                            ST_R_HI: begin
                                spi_addr  <= spi_addr + 8'd1;
                                spi_state <= ST_R_LO;
                            end
                            ST_R_LO: begin
                                spi_state <= ST_R_HI;
                            end
                            ST_LOAD_CTX: begin
                                spi_state <= ST_IDLE_WAIT;
                            end
                            ST_TX_HI: begin
                                spi_hi_byte <= next_byte;
                                spi_state   <= ST_TX_LO;
                            end
                            ST_TX_LO: begin
                                spi_state <= ST_TX_HI;
                            end
                            ST_RX_DUMMY: begin
                                spi_state <= ST_RX_HI;
                            end
                            ST_RX_HI: begin
                                if (spi_pop_valid)
                                    spi_pop_valid <= 1'b0;
                                spi_state <= ST_RX_LO;
                            end
                            ST_RX_LO: begin
                                spi_state <= ST_RX_HI;
                            end
                            ST_STATUS: begin
                                spi_state <= ST_IDLE_WAIT;
                            end
                            ST_CTRL: begin
                                spi_state <= ST_IDLE_WAIT;
                            end
                            ST_CRC_DUMMY: begin
                                spi_state <= ST_CRC3;
                            end
                            ST_CRC3: begin
                                spi_state <= ST_CRC2;
                            end
                            ST_CRC2: begin
                                spi_state <= ST_CRC1;
                            end
                            ST_CRC1: begin
                                spi_state <= ST_CRC0;
                            end
                            ST_CRC0: begin
                                spi_state <= ST_IDLE_WAIT;
                            end
                            default: begin
                                spi_state <= ST_IDLE_WAIT;
                            end
                        endcase
                    end else begin
                        spi_bit_cnt <= spi_bit_cnt + 3'd1;
                    end
                end else if (sclk_fall) begin
                    if (spi_bit_cnt == 3'd0) begin
                        case (spi_state)
                            ST_STATUS: begin
                                spi_tx_shift <= status_byte;
                            end
                            ST_R_HI: begin
                                spi_tx_shift <= spi_sram_rd_buf[15:8];
                                spi_lo_buf   <= spi_sram_rd_buf[7:0];
                            end
                            ST_R_LO: begin
                                spi_tx_shift <= spi_lo_buf;
                            end
                            ST_RX_HI: begin
                                if (!rx_fifo_empty) begin
                                    spi_tx_shift  <= rx_fifo_head[15:8];
                                    spi_lo_buf    <= rx_fifo_head[7:0];
                                    spi_pop_valid <= 1'b1;
                                end else begin
                                    spi_tx_shift  <= 8'd0;
                                    spi_lo_buf    <= 8'd0;
                                    spi_pop_valid <= 1'b0;
                                end
                            end
                            ST_RX_LO: begin
                                spi_tx_shift <= spi_lo_buf;
                            end
                            ST_CRC3: begin
                                spi_crc_snap <= crc_final[23:0];
                                spi_tx_shift <= crc_final[31:24];
                            end
                            ST_CRC2: begin
                                spi_tx_shift <= spi_crc_snap[23:16];
                            end
                            ST_CRC1: begin
                                spi_tx_shift <= spi_crc_snap[15:8];
                            end
                            ST_CRC0: begin
                                spi_tx_shift <= spi_crc_snap[7:0];
                            end
                            default: begin
                                spi_tx_shift <= 8'd0;
                            end
                        endcase
                    end else begin
                        spi_tx_shift <= {spi_tx_shift[6:0], 1'b0};
                    end
                end
            end
        end
    end

endmodule

`default_nettype wire

`endif
