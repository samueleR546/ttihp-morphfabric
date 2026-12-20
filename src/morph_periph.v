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
    input  wire        morph_fired,
    input  wire        preserve_state,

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

    wire [15:0] p0_presc_limit = (16'd1 << p0_prescale) - 16'd1;
    wire        p0_presc_tick  = ({1'b0, pret0_presc_cnt} == p0_presc_limit);
    wire        p0_run_gate    = running & (p0_mode != 2'b00) & ((p0_mode != 2'b10) | pret0_armed);
    wire [16:0] p0_half_thresh = ({1'b0, pret0_period} + 17'd1) >> 1;

    assign pret0_hit  = p0_run_gate & p0_presc_tick & (pret0_cnt == pret0_period);
    assign pret0_half = (p0_mode != 2'b00) & ((p0_mode != 2'b10) | pret0_armed) &
                        ({1'b0, pret0_cnt} >= p0_half_thresh);

    wire [15:0] p1_presc_limit = (16'd1 << p1_prescale) - 16'd1;
    wire        p1_presc_tick  = ({1'b0, pret1_presc_cnt} == p1_presc_limit);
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

    // Masked RX word insertion
    wire [15:0] rx_mask      = 16'hFFFF >> (4'd15 - rx_len_m1);
    wire [15:0] rx_next_lsb  = ((rx_shifter >> 1) | ({15'd0, trig_rx_sample_bit} << rx_len_m1)) & rx_mask;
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

    wire [31:0] width_mask = 32'hFFFFFFFF >> (5'd31 - crc_width);
    wire [31:0] sb_mask    = 32'hFFFFFFFF >> (5'd31 - sb_crc_width);

    // Bit-reversed polynomial over (crc_width + 1) bits for reflect==1
    wire [31:0] poly_rev_full;
    genvar b;
    generate
        for (b = 0; b < 32; b = b + 1) begin : g_poly_rev
            assign poly_rev_full[b] = poly_eff[31 - b];
        end
    endgenerate
    wire [31:0] poly_rev = poly_rev_full >> (5'd31 - crc_width);

    wire        crc_data_bit = lfsr_mode ? 1'b0 : (src_tx ? tx_bit_out : trig_rx_sample_bit);
    wire        fb_msb       = crc_reg[crc_width] ^ crc_data_bit;
    wire        fb_lsb       = crc_reg[0] ^ crc_data_bit;
    wire [31:0] next_msb     = ({crc_reg[30:0], 1'b0} ^ (fb_msb ? poly_eff : 32'd0)) & width_mask;
    wire [31:0] next_lsb     = ({1'b0, crc_reg[31:1]} ^ (fb_lsb ? poly_rev : 32'd0)) & width_mask;
    wire [31:0] next_crc     = reflect ? next_lsb : next_msb;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            crc_reg <= 32'd0;
        else if (ctrl_soft_rst || ctrl_fifo_clr)
            crc_reg <= init_1 ? width_mask : 32'd0;
        else if (morph_fired && !preserve_state)
            crc_reg <= sb_init_1 ? sb_mask : 32'd0;
        else if (running && trig_crc_step_en)
            crc_reg <= next_crc;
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
