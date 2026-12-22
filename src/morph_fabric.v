/*
 * Copyright (c) 2026 Samuele Ravetta
 * SPDX-License-Identifier: Apache-2.0
 *
 * Stratified 24-LUT4 Strictly Acyclic DAG Micro-eFPGA Fabric (W[0..56], xor_src, preserve_state).
 *   - Level 0: 12 LUT4 with full 32:1 crossbar on GBUS[31:0].
 *   - Level 1: 12 LUT4 with full 16:1 crossbar on MBUS[15:0], programmable XOR,
 *              resettable flip-flop l1_q[11:0], and selectable FF/bypass mux.
 *   - Strict DAG guarantee: GBUS[23:12] reads exclusively from registered l1_q[11:0].
 */

`ifndef MORPH_FABRIC_V
`define MORPH_FABRIC_V

`default_nettype none

module morph_fabric (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         ctrl_soft_rst,
    input  wire         running,
    input  wire         morph_clr_l1,
    input  wire         watchdog_fault,

    // Active fabric configuration words W[0..56] + W[57][7]
    input  wire [911:0] cfg_fabric,
    input  wire [3:0]   cfg_mreq_sel_b,
    input  wire [11:0]  cfg_l1_ff_en_trig,
    input  wire [3:0]   cfg_p1_sync_sel_a,
    input  wire [3:0]   cfg_p1_sync_sel_b,
    input  wire [3:0]   cfg_p0_sync_sel_a,
    input  wire [3:0]   cfg_p0_sync_sel_b,
    input  wire         xor_src,

    // Peripheral status & replicated synchronized pin inputs
    input  wire [7:0]   ui_in_sync_a,
    input  wire [7:0]   ui_in_sync_b,
    input  wire [3:0]   uio_in_sync_a,
    input  wire [3:0]   uio_in_sync_b,
    input  wire [1:0]   uio_in_sync_mb,
    input  wire         pret0_hit,
    input  wire         pret1_hit,
    input  wire         pret0_half,
    input  wire         tx_bit_out,
    input  wire         tx_fifo_empty,
    input  wire         rx_word_done,
    input  wire         stuff_hit,
    input  wire         crc_match,

    // Debug visibility
    output wire [11:0]  l0_out_bus,
    output reg  [11:0]  l1_q,

    // Protocol pin outputs & OE (gated by running and watchdog_fault)
    output wire [1:0]   uo_proto_out,
    output wire [3:0]   uio_proto_out,
    output wire [3:0]   uio_proto_oe,
    output wire [3:0]   dbg_uio_out,
    output wire [3:0]   dbg_uio_oe,

    // 8 peripheral triggers (gated off when !running)
    output wire         trig_tx_shift_en,
    output wire         trig_rx_shift_en,
    output wire         trig_rx_sample_bit,
    output wire         trig_crc_step_en,
    output wire         trig_pret0_sync_a,
    output wire         trig_pret0_sync_b,
    output wire         trig_pret1_sync_a,
    output wire         trig_pret1_sync_b,
    output wire         trig_morph_req_a,
    output wire         trig_morph_req_b,
    output wire         trig_fifo_evt
);

    // Unpack configuration slices
    wire [191:0] l0_lut_tt = cfg_fabric[0*16  +: 192]; // W[0..11]
    wire [191:0] l1_lut_tt = cfg_fabric[12*16 +: 192]; // W[12..23]
    wire [239:0] l0_xbar   = cfg_fabric[24*16 +: 240]; // W[24..38]
    wire [191:0] l1_xbar   = cfg_fabric[39*16 +: 192]; // W[39..50]
    wire [15:0]  w51       = cfg_fabric[51*16 +: 16];
    wire [15:0]  w52       = cfg_fabric[52*16 +: 16];
    wire [15:0]  w53       = cfg_fabric[53*16 +: 16];
    wire [15:0]  w54       = cfg_fabric[54*16 +: 16];
    wire [15:0]  w55       = cfg_fabric[55*16 +: 16];
    wire [15:0]  w56       = cfg_fabric[56*16 +: 16];

    wire [11:0]  l1_ff_en  = w51[11:0];
    wire [11:0]  l1_xor_en = {w52[7:0], w51[15:12]};
    wire         _unused_w56 = &{w56[7:0], 1'b0};

    // Split GBUS[31:0] views to halve input sync fanout; feedback strictly from l1_q
    wire [31:0] gbus_a = {
        crc_match, stuff_hit, rx_word_done, tx_fifo_empty,
        tx_bit_out, pret0_half, pret1_hit, pret0_hit,
        l1_q[11:0], uio_in_sync_a[3:0], ui_in_sync_a[7:0]
    };
    wire [31:0] gbus_b = {
        crc_match, stuff_hit, rx_word_done, tx_fifo_empty,
        tx_bit_out, pret0_half, pret1_hit, pret0_hit,
        l1_q[11:0], uio_in_sync_b[3:0], ui_in_sync_b[7:0]
    };

    // Level 0: 12 x LUT4 with full 32:1 crossbar on gbus_a (0..5) and gbus_b (6..11)
    wire [11:0] l0_out;
    genvar k;
    generate
        for (k = 0; k < 12; k = k + 1) begin : g_l0
            wire [4:0]  s0 = l0_xbar[(k * 20 + 0)  +: 5];
            wire [4:0]  s1 = l0_xbar[(k * 20 + 5)  +: 5];
            wire [4:0]  s2 = l0_xbar[(k * 20 + 10) +: 5];
            wire [4:0]  s3 = l0_xbar[(k * 20 + 15) +: 5];
            wire [15:0] tt = l0_lut_tt[k * 16 +: 16];
            if (k < 6) begin : g_l0_a
                assign l0_out[k] = tt[{gbus_a[s3], gbus_a[s2], gbus_a[s1], gbus_a[s0]}];
            end else begin : g_l0_b
                assign l0_out[k] = tt[{gbus_b[s3], gbus_b[s2], gbus_b[s1], gbus_b[s0]}];
            end
        end
    endgenerate
    assign l0_out_bus = l0_out;

    // MBUS[15:0]
    wire [15:0] mbus = {tx_bit_out, pret0_hit, uio_in_sync_mb[1:0], l0_out[11:0]};

    // Level 1: 12 x LUT4 with full 16:1 crossbar on MBUS, XOR, FF, split bypass muxes
    wire [11:0] l1_post_xor;
    wire [11:0] l1_out_io;
    wire [11:0] l1_out_trig;
    generate
        for (k = 0; k < 12; k = k + 1) begin : g_l1
            wire [3:0]  s0      = l1_xbar[(k * 16 + 0)  +: 4];
            wire [3:0]  s1      = l1_xbar[(k * 16 + 4)  +: 4];
            wire [3:0]  s2      = l1_xbar[(k * 16 + 8)  +: 4];
            wire [3:0]  s3      = l1_xbar[(k * 16 + 12) +: 4];
            wire [15:0] tt      = l1_lut_tt[k * 16 +: 16];
            wire        lut_out = tt[{mbus[s3], mbus[s2], mbus[s1], mbus[s0]}];
            wire        xor_in  = xor_src ? l0_out[k ^ 1] : pret0_half;
            assign l1_post_xor[k] = l1_xor_en[k] ? (lut_out ^ xor_in) : lut_out;
            assign l1_out_io[k]   = l1_ff_en[k]          ? l1_q[k] : l1_post_xor[k];
            assign l1_out_trig[k] = cfg_l1_ff_en_trig[k] ? l1_q[k] : l1_post_xor[k];
        end
    endgenerate

    // Single resettable flip-flop bank for l1_q[11:0]
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            l1_q <= 12'd0;
        else if (ctrl_soft_rst || morph_clr_l1)
            l1_q <= 12'd0;
        else if (running)
            l1_q <= l1_post_xor;
    end

    // Split OBUS[15:0] views to keep l1_out fanout <= 11
    wire [15:0] obus_io   = {pret0_half, tx_bit_out, 1'b1, 1'b0, l1_out_io[11:0]};
    wire [15:0] obus_trig = {pret0_half, tx_bit_out, 1'b1, 1'b0, l1_out_trig[11:0]};

    // Output crossbar (gated by running and watchdog_fault)
    wire [3:0] raw_uio_oe = {
        obus_io[w54[15:12]], obus_io[w54[11:8]], obus_io[w54[7:4]], obus_io[w54[3:0]]
    };

    assign uo_proto_out = running ? {obus_io[w52[15:12]], obus_io[w52[11:8]]} : 2'b00;
    assign uio_proto_out = running ? {
        obus_io[w53[15:12]], obus_io[w53[11:8]], obus_io[w53[7:4]], obus_io[w53[3:0]]
    } : 4'b0000;
    assign uio_proto_oe = (running && !watchdog_fault) ? raw_uio_oe : 4'b0000;

    // Debug copies tap final protocol outputs to keep l1_out fanout low
    assign dbg_uio_out = uio_proto_out;
    assign dbg_uio_oe  = uio_proto_oe;

    // Peripheral triggers (gated off when !running; unmergeable PRET0/1 sync selectors)
    assign trig_tx_shift_en   = running & obus_trig[w55[3:0]];
    assign trig_rx_shift_en   = running & obus_trig[w55[7:4]];
    assign trig_rx_sample_bit = running & obus_trig[w55[11:8]];
    assign trig_crc_step_en   = running & obus_trig[w55[15:12]];
    assign trig_pret0_sync_a  = running & obus_trig[cfg_p0_sync_sel_a];
    assign trig_pret0_sync_b  = running & obus_trig[cfg_p0_sync_sel_b];
    assign trig_pret1_sync_a  = running & obus_trig[cfg_p1_sync_sel_a];
    assign trig_pret1_sync_b  = running & obus_trig[cfg_p1_sync_sel_b];
    assign trig_morph_req_a   = running & obus_trig[w56[11:8]];
    assign trig_morph_req_b   = running & obus_trig[cfg_mreq_sel_b];
    assign trig_fifo_evt      = running & obus_trig[w56[15:12]];

endmodule

`default_nettype wire

`endif
