/*
 * Copyright (c) 2026 Samuele Ravetta
 * SPDX-License-Identifier: Apache-2.0
 *
 * Hard Protocol Perimeter (W[58..63]):
 *   - 2-FF input pin synchronizers with optional sync_bypass[1:0]
 *   - Dual PRET timers (16-bit period + 4-bit prescaler) with DPLL edge sync
 *     and 1-cycle hardware safety watchdog on PRET1
 *   - Dual 1..16-bit TX/RX serial shifters (MSB/LSB, auto/manual FIFO, deferred
 *     rx_hold_word latch) + 8x16 TX/RX FIFOs + consecutive-1s bit-stuffer
 *   - Programmable 1..32-bit CRC/LFSR engine (IEEE 802.3 CRC-32 & CRC-32C)
 */

`ifndef MORPH_PERIPH_V
`define MORPH_PERIPH_V

`default_nettype none

module morph_periph (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ctrl_soft_rst,
    input  wire        ctrl_fifo_clr,
    input  wire        ctrl_wd_clr,
    input  wire        running,
    input  wire [1:0]  morph_clr_crc,

    // Raw protocol inputs
    input  wire [7:0]  ui_in,
    input  wire [3:0]  uio_in_proto,

    // Active perimeter config W[58..63] + standby W[63]
    input  wire [15:0] w58,
    input  wire [15:0] w59,
    input  wire [15:0] w60,
    input  wire [15:0] w61,
    input  wire [15:0] w62,
    input  wire [11:0] w63,
    input  wire [5:0]  standby_w63,

    // Fabric trigger inputs
    input  wire        trig_tx_shift_en,
    input  wire        trig_rx_shift_en,
    input  wire        trig_rx_sample_bit,
    input  wire        trig_crc_step_en,
    input  wire        trig_pret0_sync,
    input  wire        trig_pret1_sync,
    input  wire        trig_fifo_evt,

    // Host SPI FIFO interface
    input  wire        spi_tx_push,
    input  wire [15:0] spi_tx_push_data,
    input  wire        spi_rx_pop,
    output wire [15:0] rx_fifo_head,

    // Synchronized inputs & flags to Fabric / SPI / Top
    output wire [7:0]  ui_in_sync,
    output wire [3:0]  uio_in_sync,
    output wire        pret0_hit,
    output wire        pret1_hit,
    output wire        pret0_half,
    output reg         watchdog_fault,
    output wire        wd_halt_req,
    output wire        wd_safe_morph,
    output wire        tx_bit_out,
    output wire        tx_fifo_empty,
    output wire        tx_fifo_full,
    output wire        rx_fifo_empty,
    output reg         rx_word_done,
    output wire        stuff_hit,
    output wire        crc_match,
    output wire [31:0] crc_final
);

    // ------------------------------------------------------------------
    // 0. Constant Lookup Functions (eliminate dynamic barrel shifters)
    // ------------------------------------------------------------------
    function [14:0] presc_mask15;
        input [3:0] ps;
        begin
            case (ps)
                4'd0:    presc_mask15 = 15'h0000;
                4'd1:    presc_mask15 = 15'h0001;
                4'd2:    presc_mask15 = 15'h0003;
                4'd3:    presc_mask15 = 15'h0007;
                4'd4:    presc_mask15 = 15'h000F;
                4'd5:    presc_mask15 = 15'h001F;
                4'd6:    presc_mask15 = 15'h003F;
                4'd7:    presc_mask15 = 15'h007F;
                4'd8:    presc_mask15 = 15'h00FF;
                4'd9:    presc_mask15 = 15'h01FF;
                4'd10:   presc_mask15 = 15'h03FF;
                4'd11:   presc_mask15 = 15'h07FF;
                4'd12:   presc_mask15 = 15'h0FFF;
                4'd13:   presc_mask15 = 15'h1FFF;
                4'd14:   presc_mask15 = 15'h3FFF;
                default: presc_mask15 = 15'h7FFF;
            endcase
        end
    endfunction

    function [15:0] len_mask16;
        input [3:0] len_m1;
        begin
            case (len_m1)
                4'd0:    len_mask16 = 16'h0001;
                4'd1:    len_mask16 = 16'h0003;
                4'd2:    len_mask16 = 16'h0007;
                4'd3:    len_mask16 = 16'h000F;
                4'd4:    len_mask16 = 16'h001F;
                4'd5:    len_mask16 = 16'h003F;
                4'd6:    len_mask16 = 16'h007F;
                4'd7:    len_mask16 = 16'h00FF;
                4'd8:    len_mask16 = 16'h01FF;
                4'd9:    len_mask16 = 16'h03FF;
                4'd10:   len_mask16 = 16'h07FF;
                4'd11:   len_mask16 = 16'h0FFF;
                4'd12:   len_mask16 = 16'h1FFF;
                4'd13:   len_mask16 = 16'h3FFF;
                4'd14:   len_mask16 = 16'h7FFF;
                default: len_mask16 = 16'hFFFF;
            endcase
        end
    endfunction

    function [15:0] len_onehot16;
        input [3:0] len_m1;
        begin
            case (len_m1)
                4'd0:    len_onehot16 = 16'h0001;
                4'd1:    len_onehot16 = 16'h0002;
                4'd2:    len_onehot16 = 16'h0004;
                4'd3:    len_onehot16 = 16'h0008;
                4'd4:    len_onehot16 = 16'h0010;
                4'd5:    len_onehot16 = 16'h0020;
                4'd6:    len_onehot16 = 16'h0040;
                4'd7:    len_onehot16 = 16'h0080;
                4'd8:    len_onehot16 = 16'h0100;
                4'd9:    len_onehot16 = 16'h0200;
                4'd10:   len_onehot16 = 16'h0400;
                4'd11:   len_onehot16 = 16'h0800;
                4'd12:   len_onehot16 = 16'h1000;
                4'd13:   len_onehot16 = 16'h2000;
                4'd14:   len_onehot16 = 16'h4000;
                default: len_onehot16 = 16'h8000;
            endcase
        end
    endfunction

    function [31:0] crc_mask32;
        input [4:0] w;
        begin
            case (w)
                5'd0:    crc_mask32 = 32'h00000001;
                5'd1:    crc_mask32 = 32'h00000003;
                5'd2:    crc_mask32 = 32'h00000007;
                5'd3:    crc_mask32 = 32'h0000000F;
                5'd4:    crc_mask32 = 32'h0000001F;
                5'd5:    crc_mask32 = 32'h0000003F;
                5'd6:    crc_mask32 = 32'h0000007F;
                5'd7:    crc_mask32 = 32'h000000FF;
                5'd8:    crc_mask32 = 32'h000001FF;
                5'd9:    crc_mask32 = 32'h000003FF;
                5'd10:   crc_mask32 = 32'h000007FF;
                5'd11:   crc_mask32 = 32'h00000FFF;
                5'd12:   crc_mask32 = 32'h00001FFF;
                5'd13:   crc_mask32 = 32'h00003FFF;
                5'd14:   crc_mask32 = 32'h00007FFF;
                5'd15:   crc_mask32 = 32'h0000FFFF;
                5'd16:   crc_mask32 = 32'h0001FFFF;
                5'd17:   crc_mask32 = 32'h0003FFFF;
                5'd18:   crc_mask32 = 32'h0007FFFF;
                5'd19:   crc_mask32 = 32'h000FFFFF;
                5'd20:   crc_mask32 = 32'h001FFFFF;
                5'd21:   crc_mask32 = 32'h003FFFFF;
                5'd22:   crc_mask32 = 32'h007FFFFF;
                5'd23:   crc_mask32 = 32'h00FFFFFF;
                5'd24:   crc_mask32 = 32'h01FFFFFF;
                5'd25:   crc_mask32 = 32'h03FFFFFF;
                5'd26:   crc_mask32 = 32'h07FFFFFF;
                5'd27:   crc_mask32 = 32'h0FFFFFFF;
                5'd28:   crc_mask32 = 32'h1FFFFFFF;
                5'd29:   crc_mask32 = 32'h3FFFFFFF;
                5'd30:   crc_mask32 = 32'h7FFFFFFF;
                default: crc_mask32 = 32'hFFFFFFFF;
            endcase
        end
    endfunction

    function [31:0] shift_poly_rev;
        input [31:0] pr;
        input [4:0]  w;
        begin
            case (w)
                5'd0:    shift_poly_rev = {31'd0, pr[31]};
                5'd1:    shift_poly_rev = {30'd0, pr[31:30]};
                5'd2:    shift_poly_rev = {29'd0, pr[31:29]};
                5'd3:    shift_poly_rev = {28'd0, pr[31:28]};
                5'd4:    shift_poly_rev = {27'd0, pr[31:27]};
                5'd5:    shift_poly_rev = {26'd0, pr[31:26]};
                5'd6:    shift_poly_rev = {25'd0, pr[31:25]};
                5'd7:    shift_poly_rev = {24'd0, pr[31:24]};
                5'd8:    shift_poly_rev = {23'd0, pr[31:23]};
                5'd9:    shift_poly_rev = {22'd0, pr[31:22]};
                5'd10:   shift_poly_rev = {21'd0, pr[31:21]};
                5'd11:   shift_poly_rev = {20'd0, pr[31:20]};
                5'd12:   shift_poly_rev = {19'd0, pr[31:19]};
                5'd13:   shift_poly_rev = {18'd0, pr[31:18]};
                5'd14:   shift_poly_rev = {17'd0, pr[31:17]};
                5'd15:   shift_poly_rev = {16'd0, pr[31:16]};
                5'd16:   shift_poly_rev = {15'd0, pr[31:15]};
                5'd17:   shift_poly_rev = {14'd0, pr[31:14]};
                5'd18:   shift_poly_rev = {13'd0, pr[31:13]};
                5'd19:   shift_poly_rev = {12'd0, pr[31:12]};
                5'd20:   shift_poly_rev = {11'd0, pr[31:11]};
                5'd21:   shift_poly_rev = {10'd0, pr[31:10]};
                5'd22:   shift_poly_rev = {9'd0,  pr[31:9]};
                5'd23:   shift_poly_rev = {8'd0,  pr[31:8]};
                5'd24:   shift_poly_rev = {7'd0,  pr[31:7]};
                5'd25:   shift_poly_rev = {6'd0,  pr[31:6]};
                5'd26:   shift_poly_rev = {5'd0,  pr[31:5]};
                5'd27:   shift_poly_rev = {4'd0,  pr[31:4]};
                5'd28:   shift_poly_rev = {3'd0,  pr[31:3]};
                5'd29:   shift_poly_rev = {2'd0,  pr[31:2]};
                5'd30:   shift_poly_rev = {1'd0,  pr[31:1]};
                default: shift_poly_rev = pr;
            endcase
        end
    endfunction

    // ------------------------------------------------------------------
    // 1. Decode Configuration Words W[58..63]
    // ------------------------------------------------------------------
    wire [15:0] pret0_period = w58;
    wire [3:0]  p0_prescale  = w59[3:0];
    wire [1:0]  p0_mode      = w59[5:4];
    wire [1:0]  p0_edge_src  = w59[7:6];
    wire [3:0]  p1_prescale  = w59[11:8];
    wire [1:0]  p1_mode      = w59[13:12];
    wire [1:0]  p1_wd_action = w59[15:14];
    wire [15:0] pret1_period = w60;

    wire [3:0]  tx_len_m1    = w61[3:0];
    wire [3:0]  rx_len_m1    = w61[7:4];
    wire        tx_lsb       = w61[8];
    wire        rx_lsb       = w61[9];
    wire        tx_auto      = w61[10];
    wire        rx_auto      = w61[11];
    wire        stuff_en     = w61[12];
    wire [2:0]  stuff_thresh = w61[15:13];

    wire [4:0]  crc_width    = w63[4:0];
    wire        init_1       = w63[5];
    wire        xor_out      = w63[6];
    wire        reflect      = w63[7];
    wire        src_tx       = w63[8];
    wire        lfsr_mode    = w63[9];
    wire [1:0]  sync_bypass  = w63[11:10];

    wire [4:0]  sb_crc_width = standby_w63[4:0];
    wire        sb_init_1    = standby_w63[5];

    // ------------------------------------------------------------------
    // 2. 2-FF Input Synchronizers & Edge History
    // ------------------------------------------------------------------
    reg [7:0] ui_ff1, ui_ff2;
    reg [3:0] uio_ff1, uio_ff2;
    reg       prev_ui0, prev_uio0;

    assign ui_in_sync  = sync_bypass[0] ? ui_in        : ui_ff2;
    assign uio_in_sync = sync_bypass[1] ? uio_in_proto : uio_ff2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ui_ff1    <= 8'd0;
            ui_ff2    <= 8'd0;
            uio_ff1   <= 4'd0;
            uio_ff2   <= 4'd0;
            prev_ui0  <= 1'b0;
            prev_uio0 <= 1'b0;
        end else begin
            ui_ff1    <= ui_in;
            ui_ff2    <= ui_ff1;
            uio_ff1   <= uio_in_proto;
            uio_ff2   <= uio_ff1;
            prev_ui0  <= ui_in_sync[0];
            prev_uio0 <= uio_in_sync[0];
        end
    end

    // ------------------------------------------------------------------
    // 3. PRET0 & PRET1 Timers (Flags depend ONLY on FFs -> 0 SCCs)
    // ------------------------------------------------------------------
    reg [14:0] pret0_presc_cnt;
    reg [15:0] pret0_cnt;
    reg        pret0_armed;

    reg [14:0] pret1_presc_cnt;
    reg [15:0] pret1_cnt;
    reg        pret1_armed;

    wire [14:0] p0_presc_limit = presc_mask15(p0_prescale);
    wire        p0_presc_tick  = (pret0_presc_cnt == p0_presc_limit);
    wire        p0_run_gate    = running & (p0_mode != 2'b00) & ((p0_mode != 2'b10) | pret0_armed);

    assign pret0_hit  = p0_run_gate & p0_presc_tick & (pret0_cnt == pret0_period);
    assign pret0_half = (p0_mode != 2'b00) & ((p0_mode != 2'b10) | pret0_armed) &
                        ({pret0_cnt, 1'b1} > {1'b0, pret0_period});

    wire [14:0] p1_presc_limit = presc_mask15(p1_prescale);
    wire        p1_presc_tick  = (pret1_presc_cnt == p1_presc_limit);
    wire        p1_run_gate    = running & (p1_mode != 2'b00) & ((p1_mode != 2'b10) | pret1_armed);

    assign pret1_hit = p1_run_gate & p1_presc_tick & (pret1_cnt == pret1_period);

    // DPLL edge detector for PRET0 Mode 3
    wire dpll_edge = (p0_edge_src == 2'b00) ? (ui_in_sync[0] != prev_ui0) :
                     ((p0_edge_src == 2'b01) ? (prev_ui0 & ~ui_in_sync[0]) :
                     ((p0_edge_src == 2'b10) ? (uio_in_sync[0] != prev_uio0) :
                                               (prev_uio0 & ~uio_in_sync[0])));

    // Watchdog expiry signals (PRET1 Mode 3, 1-cycle clamp)
    wire wd_expire = (~ctrl_soft_rst) & (~ctrl_wd_clr) & running &
                     (p1_mode == 2'b11) & (~trig_pret1_sync) &
                     p1_presc_tick & (pret1_cnt == pret1_period);

    assign wd_halt_req   = wd_expire & (p1_wd_action == 2'b10);
    assign wd_safe_morph = wd_expire & (p1_wd_action == 2'b11);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pret0_presc_cnt <= 15'd0;
            pret0_cnt       <= 16'd0;
            pret0_armed     <= 1'b0;
            pret1_presc_cnt <= 15'd0;
            pret1_cnt       <= 16'd0;
            pret1_armed     <= 1'b0;
            watchdog_fault  <= 1'b0;
        end else if (ctrl_soft_rst) begin
            pret0_presc_cnt <= 15'd0;
            pret0_cnt       <= 16'd0;
            pret0_armed     <= 1'b0;
            pret1_presc_cnt <= 15'd0;
            pret1_cnt       <= 16'd0;
            pret1_armed     <= 1'b0;
            watchdog_fault  <= 1'b0;
        end else begin
            // Watchdog fault latch & PRET1 update
            if (ctrl_wd_clr) begin
                watchdog_fault  <= 1'b0;
                pret1_presc_cnt <= 15'd0;
                pret1_cnt       <= 16'd0;
                pret1_armed     <= 1'b0;
            end else if (p1_mode == 2'b00) begin
                pret1_presc_cnt <= 15'd0;
                pret1_cnt       <= 16'd0;
                pret1_armed     <= 1'b0;
            end else if (running) begin
                case (p1_mode)
                    2'b01: begin // Periodic
                        if (trig_pret1_sync) begin
                            pret1_presc_cnt <= 15'd0;
                            pret1_cnt       <= 16'd0;
                        end else if (p1_presc_tick) begin
                            pret1_presc_cnt <= 15'd0;
                            pret1_cnt       <= (pret1_cnt == pret1_period) ? 16'd0 : (pret1_cnt + 16'd1);
                        end else begin
                            pret1_presc_cnt <= pret1_presc_cnt + 15'd1;
                        end
                    end
                    2'b10: begin // One-shot / Deadline
                        if (!pret1_armed) begin
                            if (trig_pret1_sync) begin
                                pret1_armed     <= 1'b1;
                                pret1_presc_cnt <= 15'd0;
                                pret1_cnt       <= 16'd0;
                            end
                        end else begin
                            if (p1_presc_tick) begin
                                pret1_presc_cnt <= 15'd0;
                                if (pret1_cnt == pret1_period) begin
                                    pret1_cnt   <= 16'd0;
                                    pret1_armed <= 1'b0;
                                end else begin
                                    pret1_cnt <= pret1_cnt + 16'd1;
                                end
                            end else begin
                                pret1_presc_cnt <= pret1_presc_cnt + 15'd1;
                            end
                        end
                    end
                    2'b11: begin // Hardware Watchdog
                        if (trig_pret1_sync) begin
                            pret1_presc_cnt <= 15'd0;
                            pret1_cnt       <= 16'd0;
                        end else if (p1_presc_tick) begin
                            pret1_presc_cnt <= 15'd0;
                            if (pret1_cnt == pret1_period) begin
                                pret1_cnt <= 16'd0;
                                if (p1_wd_action != 2'b00)
                                    watchdog_fault <= 1'b1;
                            end else begin
                                pret1_cnt <= pret1_cnt + 16'd1;
                            end
                        end else begin
                            pret1_presc_cnt <= pret1_presc_cnt + 15'd1;
                        end
                    end
                    default: ;
                endcase
            end

            // PRET0 update
            if (p0_mode == 2'b00) begin
                pret0_presc_cnt <= 15'd0;
                pret0_cnt       <= 16'd0;
                pret0_armed     <= 1'b0;
            end else if (running) begin
                case (p0_mode)
                    2'b01: begin // Periodic
                        if (trig_pret0_sync) begin
                            pret0_presc_cnt <= 15'd0;
                            pret0_cnt       <= 16'd0;
                        end else if (p0_presc_tick) begin
                            pret0_presc_cnt <= 15'd0;
                            pret0_cnt       <= (pret0_cnt == pret0_period) ? 16'd0 : (pret0_cnt + 16'd1);
                        end else begin
                            pret0_presc_cnt <= pret0_presc_cnt + 15'd1;
                        end
                    end
                    2'b10: begin // One-shot / Deadline
                        if (!pret0_armed) begin
                            if (trig_pret0_sync) begin
                                pret0_armed     <= 1'b1;
                                pret0_presc_cnt <= 15'd0;
                                pret0_cnt       <= 16'd0;
                            end
                        end else begin
                            if (p0_presc_tick) begin
                                pret0_presc_cnt <= 15'd0;
                                if (pret0_cnt == pret0_period) begin
                                    pret0_cnt   <= 16'd0;
                                    pret0_armed <= 1'b0;
                                end else begin
                                    pret0_cnt <= pret0_cnt + 16'd1;
                                end
                            end else begin
                                pret0_presc_cnt <= pret0_presc_cnt + 15'd1;
                            end
                        end
                    end
                    2'b11: begin // DPLL Edge-Synced Periodic
                        if (dpll_edge || trig_pret0_sync) begin
                            pret0_presc_cnt <= 15'd0;
                            pret0_cnt       <= 16'd0;
                        end else if (p0_presc_tick) begin
                            pret0_presc_cnt <= 15'd0;
                            pret0_cnt       <= (pret0_cnt == pret0_period) ? 16'd0 : (pret0_cnt + 16'd1);
                        end else begin
                            pret0_presc_cnt <= pret0_presc_cnt + 15'd1;
                        end
                    end
                    default: ;
                endcase
            end
        end
    end

    // ------------------------------------------------------------------
    // 4. Dual 8x16 FIFOs, 1..16-bit Shifters & Bit-Stuffer/Destuffer
    // ------------------------------------------------------------------
    reg [15:0] tx_fifo [0:7];
    reg [2:0]  tx_wptr, tx_rptr;
    reg [3:0]  tx_cnt;

    reg [15:0] rx_fifo [0:7];
    reg [2:0]  rx_wptr, rx_rptr;
    reg [3:0]  rx_cnt;

    reg [15:0] tx_shifter;
    reg [3:0]  tx_bit_cnt;
    reg        tx_loaded;
    reg [2:0]  tx_ones_cnt;

    reg [15:0] rx_shifter;
    reg [3:0]  rx_bit_cnt;
    reg [2:0]  rx_ones_cnt;
    reg [15:0] rx_hold_word;
    reg        rx_hold_valid;

    assign tx_fifo_empty = (tx_cnt == 4'd0);
    assign tx_fifo_full  = (tx_cnt == 4'd8);
    assign rx_fifo_empty = (rx_cnt == 4'd0);
    assign rx_fifo_head  = rx_fifo_empty ? 16'd0 : rx_fifo[rx_rptr];

    // Combinational TX/stuffing flags (functions of FFs & active cfg only)
    wire tx_raw_bit   = tx_loaded ? (tx_lsb ? tx_shifter[0] : tx_shifter[tx_len_m1]) : 1'b0;
    wire tx_stuff_now = stuff_en & (tx_ones_cnt == stuff_thresh);
    wire rx_stuff_now = stuff_en & (rx_ones_cnt == stuff_thresh);

    assign stuff_hit  = tx_stuff_now | rx_stuff_now;
    assign tx_bit_out = tx_stuff_now ? 1'b0 : tx_raw_bit;

    // Masked RX word insertion (pre-decoded mask & MSB position)
    wire [15:0] rx_mask      = len_mask16(rx_len_m1);
    wire [15:0] rx_msb_pos   = len_onehot16(rx_len_m1);
    wire [15:0] rx_next_lsb  = ({1'b0, rx_shifter[15:1]} | (trig_rx_sample_bit ? rx_msb_pos : 16'd0)) & rx_mask;
    wire [15:0] rx_next_msb  = {rx_shifter[14:0], trig_rx_sample_bit} & rx_mask;
    wire [15:0] rx_next_word = rx_lsb ? rx_next_lsb : rx_next_msb;

    // TX pop & RX push control
    wire tx_pop = running & (~ctrl_fifo_clr) & (~ctrl_soft_rst) &
                  (tx_auto | trig_fifo_evt) & (~tx_fifo_empty) &
                  ((~tx_loaded) | (trig_tx_shift_en & (~tx_stuff_now) & (tx_bit_cnt == tx_len_m1)));

    wire rx_completed = running & (~ctrl_fifo_clr) & (~ctrl_soft_rst) &
                        trig_rx_shift_en & (~rx_stuff_now) & (rx_bit_cnt == rx_len_m1);

    wire rx_push_imm  = rx_completed & (rx_auto | trig_fifo_evt);
    wire rx_push_hold = running & (~ctrl_fifo_clr) & (~ctrl_soft_rst) &
                        (~rx_completed) & (~rx_auto) & trig_fifo_evt & rx_hold_valid;
    wire rx_push      = rx_push_imm | rx_push_hold;
    wire [15:0] rx_push_data = rx_push_imm ? rx_next_word : rx_hold_word;

    wire tx_do_push = (~ctrl_fifo_clr) & (~ctrl_soft_rst) & spi_tx_push & ((tx_cnt < 4'd8) | tx_pop);
    wire rx_do_push = rx_push & ((rx_cnt < 4'd8) | spi_rx_pop);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_wptr       <= 3'd0;
            tx_rptr       <= 3'd0;
            tx_cnt        <= 4'd0;
            rx_wptr       <= 3'd0;
            rx_rptr       <= 3'd0;
            rx_cnt        <= 4'd0;
            tx_shifter    <= 16'd0;
            tx_bit_cnt    <= 4'd0;
            tx_loaded     <= 1'b0;
            tx_ones_cnt   <= 3'd0;
            rx_shifter    <= 16'd0;
            rx_bit_cnt    <= 4'd0;
            rx_word_done  <= 1'b0;
            rx_ones_cnt   <= 3'd0;
            rx_hold_word  <= 16'd0;
            rx_hold_valid <= 1'b0;
            tx_fifo[0]    <= 16'd0;
            tx_fifo[1]    <= 16'd0;
            tx_fifo[2]    <= 16'd0;
            tx_fifo[3]    <= 16'd0;
            tx_fifo[4]    <= 16'd0;
            tx_fifo[5]    <= 16'd0;
            tx_fifo[6]    <= 16'd0;
            tx_fifo[7]    <= 16'd0;
            rx_fifo[0]    <= 16'd0;
            rx_fifo[1]    <= 16'd0;
            rx_fifo[2]    <= 16'd0;
            rx_fifo[3]    <= 16'd0;
            rx_fifo[4]    <= 16'd0;
            rx_fifo[5]    <= 16'd0;
            rx_fifo[6]    <= 16'd0;
            rx_fifo[7]    <= 16'd0;
        end else if (ctrl_soft_rst || ctrl_fifo_clr) begin
            tx_wptr       <= 3'd0;
            tx_rptr       <= 3'd0;
            tx_cnt        <= 4'd0;
            rx_wptr       <= 3'd0;
            rx_rptr       <= 3'd0;
            rx_cnt        <= 4'd0;
            tx_shifter    <= 16'd0;
            tx_bit_cnt    <= 4'd0;
            tx_loaded     <= 1'b0;
            tx_ones_cnt   <= 3'd0;
            rx_shifter    <= 16'd0;
            rx_bit_cnt    <= 4'd0;
            rx_word_done  <= 1'b0;
            rx_ones_cnt   <= 3'd0;
            rx_hold_word  <= 16'd0;
            rx_hold_valid <= 1'b0;
        end else begin
            rx_word_done <= 1'b0;

            if (running) begin
                // TX shifter & bit-stuffer
                if (!tx_loaded) begin
                    if ((tx_auto || trig_fifo_evt) && !tx_fifo_empty) begin
                        tx_shifter  <= tx_fifo[tx_rptr];
                        tx_loaded   <= 1'b1;
                        tx_bit_cnt  <= 4'd0;
                        tx_ones_cnt <= 3'd0;
                    end
                end else if (trig_tx_shift_en) begin
                    if (tx_stuff_now) begin
                        tx_ones_cnt <= 3'd0;
                    end else begin
                        if (stuff_en && tx_raw_bit)
                            tx_ones_cnt <= tx_ones_cnt + 3'd1;
                        else
                            tx_ones_cnt <= 3'd0;

                        if (tx_bit_cnt == tx_len_m1) begin
                            if ((tx_auto || trig_fifo_evt) && !tx_fifo_empty) begin
                                tx_shifter <= tx_fifo[tx_rptr];
                                tx_loaded  <= 1'b1;
                                tx_bit_cnt <= 4'd0;
                            end else begin
                                tx_loaded  <= 1'b0;
                                tx_bit_cnt <= 4'd0;
                            end
                        end else begin
                            tx_shifter <= tx_lsb ? {1'b0, tx_shifter[15:1]} : {tx_shifter[14:0], 1'b0};
                            tx_bit_cnt <= tx_bit_cnt + 4'd1;
                        end
                    end
                end

                // RX shifter, bit-destuffer & deferred hold latch
                if (trig_rx_shift_en) begin
                    if (rx_stuff_now) begin
                        rx_ones_cnt <= 3'd0;
                    end else begin
                        if (stuff_en && trig_rx_sample_bit)
                            rx_ones_cnt <= rx_ones_cnt + 3'd1;
                        else
                            rx_ones_cnt <= 3'd0;

                        rx_shifter <= rx_next_word;
                        if (rx_bit_cnt == rx_len_m1) begin
                            rx_word_done <= 1'b1;
                            rx_bit_cnt   <= 4'd0;
                        end else begin
                            rx_bit_cnt <= rx_bit_cnt + 4'd1;
                        end
                    end
                end

                if (rx_completed) begin
                    if (rx_auto || trig_fifo_evt) begin
                        rx_hold_valid <= 1'b0;
                    end else begin
                        rx_hold_word  <= rx_next_word;
                        rx_hold_valid <= 1'b1;
                    end
                end else if (rx_push_hold) begin
                    rx_hold_valid <= 1'b0;
                end
            end

            // TX FIFO simultaneous push/pop
            if (tx_do_push) begin
                tx_fifo[tx_wptr] <= spi_tx_push_data;
                tx_wptr          <= tx_wptr + 3'd1;
            end
            if (tx_pop)
                tx_rptr <= tx_rptr + 3'd1;
            case ({tx_do_push, tx_pop})
                2'b10:   tx_cnt <= tx_cnt + 4'd1;
                2'b01:   tx_cnt <= tx_cnt - 4'd1;
                default: ;
            endcase

            // RX FIFO simultaneous push/pop
            if (rx_do_push) begin
                rx_fifo[rx_wptr] <= rx_push_data;
                rx_wptr          <= rx_wptr + 3'd1;
            end
            if (spi_rx_pop)
                rx_rptr <= rx_rptr + 3'd1;
            case ({rx_do_push, spi_rx_pop})
                2'b10:   rx_cnt <= rx_cnt + 4'd1;
                2'b01:   rx_cnt <= rx_cnt - 4'd1;
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // 5. Programmable 1..32-bit CRC / LFSR Engine (W[62..63])
    // ------------------------------------------------------------------
    reg [31:0] crc_reg;

    wire is_crc32_std = (crc_width == 5'd31) & ((w62 == 16'h1DB7) | (w62 == 16'h0000));
    wire is_crc32c    = (crc_width == 5'd31) & (w62 == 16'h6F41);
    wire [31:0] poly_eff = is_crc32_std ? 32'h04C11DB7 :
                           (is_crc32c   ? 32'h1EDC6F41 : {16'h0000, w62});

    wire [31:0] width_mask = crc_mask32(crc_width);
    wire [31:0] sb_mask    = crc_mask32(sb_crc_width);

    // Bit-reversed polynomial over (crc_width + 1) bits for reflect==1
    wire [31:0] poly_rev_full;
    genvar b;
    generate
        for (b = 0; b < 32; b = b + 1) begin : g_poly_rev
            assign poly_rev_full[b] = poly_eff[31 - b];
        end
    endgenerate
    wire [31:0] poly_rev = shift_poly_rev(poly_rev_full, crc_width);

    // Late-arrival factored next-CRC: precompute data=0 and data=1 candidates
    wire        crc_top_bit = crc_reg[crc_width];
    wire [31:0] next_msb_d0 = ({crc_reg[30:0], 1'b0} ^ (crc_top_bit ? poly_eff : 32'd0)) & width_mask;
    wire [31:0] next_msb_d1 = ({crc_reg[30:0], 1'b0} ^ ((~crc_top_bit) ? poly_eff : 32'd0)) & width_mask;
    wire [31:0] next_lsb_d0 = ({1'b0, crc_reg[31:1]} ^ (crc_reg[0] ? poly_rev : 32'd0)) & width_mask;
    wire [31:0] next_lsb_d1 = ({1'b0, crc_reg[31:1]} ^ ((~crc_reg[0]) ? poly_rev : 32'd0)) & width_mask;
    wire [31:0] next_crc_d0 = reflect ? next_lsb_d0 : next_msb_d0;
    wire [31:0] next_crc_d1 = reflect ? next_lsb_d1 : next_msb_d1;

    wire        crc_data_bit = (~lfsr_mode) & (src_tx ? tx_bit_out : trig_rx_sample_bit);
    wire [31:0] next_crc     = crc_data_bit ? next_crc_d1 : next_crc_d0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            crc_reg[15:0] <= 16'd0;
        else if (ctrl_soft_rst || ctrl_fifo_clr)
            crc_reg[15:0] <= init_1 ? width_mask[15:0] : 16'd0;
        else if (morph_clr_crc[0])
            crc_reg[15:0] <= sb_init_1 ? sb_mask[15:0] : 16'd0;
        else if (running && trig_crc_step_en)
            crc_reg[15:0] <= next_crc[15:0];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            crc_reg[31:16] <= 16'd0;
        else if (ctrl_soft_rst || ctrl_fifo_clr)
            crc_reg[31:16] <= init_1 ? width_mask[31:16] : 16'd0;
        else if (morph_clr_crc[1])
            crc_reg[31:16] <= sb_init_1 ? sb_mask[31:16] : 16'd0;
        else if (running && trig_crc_step_en)
            crc_reg[31:16] <= next_crc[31:16];
    end

    assign crc_final = (crc_reg ^ {32{xor_out}}) & width_mask;

    wire [31:0] masked_crc = crc_reg & width_mask;
    assign crc_match = (!xor_out) ? (masked_crc == 32'd0) :
                       (reflect ? (
                           ((crc_width == 5'd31) && ((w62 == 16'h1DB7) || (w62 == 16'h0000))) ? (masked_crc == 32'hDEBB20E3) :
                           (((crc_width == 5'd31) && (w62 == 16'h6F41)) ? (masked_crc == 32'hB798B438) :
                           (((crc_width == 5'd15) && (w62 == 16'h8005)) ? (masked_crc == 32'h0000B001) :
                           (((crc_width == 5'd15) && (w62 == 16'h1021)) ? (masked_crc == 32'h0000F0B8) :
                           (((crc_width == 5'd4)  && (w62 == 16'h0005)) ? (masked_crc == 32'h00000006) :
                                                                          (masked_crc == 32'd0)))))
                       ) : (masked_crc == 32'd0));

endmodule

`default_nettype wire

`endif
