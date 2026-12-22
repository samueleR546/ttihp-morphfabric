/*
 * Copyright (c) 2026 Samuele Ravetta
 * SPDX-License-Identifier: Apache-2.0
 *
 * MorphFabric Top-Level Tiny Tapeout Module (ihp-sg13cmos5l, 8x4 tiles).
 *
 * Integrates:
 *   - Host SPI Slave (uio[7:4], commands 0x01..0x08)
 *   - Registered SRAM arbiter + dual 1,024-bit shadow banks + 66-cycle DMA
 *   - Hard foundry SRAM macro RM_IHPSG13_1P_256x16_c2_bm_bist (instance "sram")
 *   - 24-LUT4 2-level strictly acyclic DAG micro-eFPGA fabric
 *   - Hard protocol perimeter (2x PRET + watchdog, 2x shifters/FIFOs, CRC/LFSR)
 */

`default_nettype none

`ifdef SIM
`include "morph_spi_host.v"
`include "morph_dma_pingpong.v"
`include "morph_fabric.v"
`include "morph_periph.v"
`endif

module tt_um_morphfabric (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (1 = output, 0 = input)
    input  wire       ena,      // Always 1 when the design is powered
    input  wire       clk,      // System clock (50-60 MHz)
    input  wire       rst_n     // Active-low reset
);

    wire _unused = &{ena, uio_in[6], active_cfg[927:920], active_cfg[918:912], standby_w63[15:6], 1'b0};

    // Host SPI <-> DMA / Periph wires
    wire        spi_miso_out, spi_miso_oe;
    wire        spi_sram_wr_req, spi_sram_rd_req;
    wire [7:0]  spi_req_addr;
    wire [15:0] spi_req_wdata, spi_sram_rd_buf;
    wire        spi_load_run_req;
    wire [1:0]  spi_load_run_ctx;
    wire        spi_tx_push, spi_rx_pop;
    wire [15:0] spi_tx_push_data, rx_fifo_head;
    wire        spi_ctrl_req;
    wire [7:0]  spi_ctrl_val;

    // Decoded 0x07 control pulses & status
    wire        ctrl_soft_rst, ctrl_fifo_clr, ctrl_wd_clr;
    wire        bank_sel, running, dma_busy, morph_pending;
    wire        morph_clr_fab;
    wire [1:0]  morph_clr_crc;
    wire [1:0]  active_ctx;
    wire        watchdog_fault, wd_halt_req, wd_safe_morph;

    // Registered SRAM macro interface
    wire        sram_men_q, sram_wen_q, sram_ren_q;
    wire [7:0]  sram_addr_q;
    wire [15:0] sram_din_q, sram_bm_q, sram_dout;

    // Active 1,024-bit context & standby W[63]
    wire [1023:0] active_cfg;
    wire [15:0]   standby_w63;

    wire [15:0] w58 = active_cfg[58*16 +: 16];
    wire [15:0] w59 = active_cfg[59*16 +: 16];
    wire [15:0] w60 = active_cfg[60*16 +: 16];
    wire [15:0] w61 = active_cfg[61*16 +: 16];
    wire [15:0] w62 = active_cfg[62*16 +: 16];
    wire [15:0] w63 = active_cfg[63*16 +: 16];

    wire xor_src        = active_cfg[57*16 + 7];
    wire [3:0]  cfg_mreq_sel_b;
    wire [4:0]  cfg_sync_bypass_rep;
    wire [11:0] cfg_l1_ff_en_trig;
    wire [3:0]  cfg_p1_sync_sel_a, cfg_p1_sync_sel_b;
    wire [3:0]  cfg_p0_sync_sel_a, cfg_p0_sync_sel_b;

    // Fabric <-> Perimeter wires
    wire [7:0]  ui_in_sync, ui_in_sync_a, ui_in_sync_b;
    wire [3:0]  uio_in_sync, uio_in_sync_a, uio_in_sync_b;
    wire [1:0]  uio_in_sync_mb;
    wire [11:0] l0_out_bus, l1_q;
    wire        pret0_hit, pret1_hit, pret0_half;
    wire        tx_bit_out, tx_fifo_empty, tx_fifo_full, rx_fifo_empty;
    wire        rx_word_done, stuff_hit, crc_match;
    wire [31:0] crc_final;

    wire        trig_tx_shift_en, trig_rx_shift_en, trig_rx_sample_bit, trig_crc_step_en;
    wire        trig_pret0_sync_a, trig_pret0_sync_b, trig_pret1_sync_a, trig_pret1_sync_b;
    wire        trig_morph_req_a, trig_morph_req_b, trig_fifo_evt;

    wire [1:0]  uo_proto_out;
    wire [3:0]  uio_proto_out, uio_proto_oe;
    wire [3:0]  dbg_uio_out, dbg_uio_oe;

    wire [7:0]  status_byte = {
        watchdog_fault, dma_busy, rx_fifo_empty, tx_fifo_full,
        bank_sel, active_ctx, running
    };

    // 1. Host SPI Slave (uio[7:4])
    morph_spi_host u_spi_host (
        .clk              (clk),
        .rst_n            (rst_n),
        .spi_sclk_in      (uio_in[7]),
        .spi_mosi_in      (uio_in[5]),
        .spi_cs_n_in      (uio_in[4]),
        .spi_miso_out     (spi_miso_out),
        .spi_miso_oe      (spi_miso_oe),
        .status_byte      (status_byte),
        .spi_sram_rd_buf  (spi_sram_rd_buf),
        .rx_fifo_empty    (rx_fifo_empty),
        .rx_fifo_head     (rx_fifo_head),
        .crc_final        (crc_final),
        .spi_sram_wr_req  (spi_sram_wr_req),
        .spi_sram_rd_req  (spi_sram_rd_req),
        .spi_req_addr     (spi_req_addr),
        .spi_req_wdata    (spi_req_wdata),
        .spi_load_run_req (spi_load_run_req),
        .spi_load_run_ctx (spi_load_run_ctx),
        .spi_tx_push      (spi_tx_push),
        .spi_tx_push_data (spi_tx_push_data),
        .spi_rx_pop       (spi_rx_pop),
        .spi_ctrl_req     (spi_ctrl_req),
        .spi_ctrl_val     (spi_ctrl_val)
    );

    // 2. SRAM Arbiter, Dual Shadow Banks & 66-Cycle DMA Ping-Pong Controller
    morph_dma_pingpong u_dma_pingpong (
        .clk              (clk),
        .rst_n            (rst_n),
        .spi_sram_wr_req  (spi_sram_wr_req),
        .spi_sram_rd_req  (spi_sram_rd_req),
        .spi_req_addr     (spi_req_addr),
        .spi_req_wdata    (spi_req_wdata),
        .spi_load_run_req (spi_load_run_req),
        .spi_load_run_ctx (spi_load_run_ctx),
        .spi_ctrl_req     (spi_ctrl_req),
        .spi_ctrl_val     (spi_ctrl_val),
        .trig_morph_req_a    (trig_morph_req_a),
        .trig_morph_req_b    (trig_morph_req_b),
        .cfg_mreq_sel_b      (cfg_mreq_sel_b),
        .cfg_sync_bypass_rep (cfg_sync_bypass_rep),
        .cfg_l1_ff_en_trig   (cfg_l1_ff_en_trig),
        .cfg_p1_sync_sel_a   (cfg_p1_sync_sel_a),
        .cfg_p1_sync_sel_b   (cfg_p1_sync_sel_b),
        .cfg_p0_sync_sel_a   (cfg_p0_sync_sel_a),
        .cfg_p0_sync_sel_b   (cfg_p0_sync_sel_b),
        .pret0_hit           (pret0_hit),
        .rx_word_done     (rx_word_done),
        .wd_halt_req      (wd_halt_req),
        .wd_safe_morph    (wd_safe_morph),
        .sram_men_q       (sram_men_q),
        .sram_wen_q       (sram_wen_q),
        .sram_ren_q       (sram_ren_q),
        .sram_addr_q      (sram_addr_q),
        .sram_din_q       (sram_din_q),
        .sram_bm_q        (sram_bm_q),
        .sram_dout        (sram_dout),
        .spi_sram_rd_buf  (spi_sram_rd_buf),
        .ctrl_soft_rst    (ctrl_soft_rst),
        .ctrl_fifo_clr    (ctrl_fifo_clr),
        .ctrl_wd_clr      (ctrl_wd_clr),
        .active_cfg       (active_cfg),
        .standby_w63      (standby_w63),
        .bank_sel         (bank_sel),
        .active_ctx       (active_ctx),
        .running          (running),
        .dma_busy         (dma_busy),
        .morph_pending    (morph_pending),
        .morph_clr_fab    (morph_clr_fab),
        .morph_clr_crc    (morph_clr_crc)
    );

    // 3. Hard IHP SG13CMOS5L SRAM Macro (top-level instance name "sram")
    RM_IHPSG13_1P_256x16_c2_bm_bist sram (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (sram_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );

    // 4. Stratified 24-LUT4 Acyclic DAG Micro-eFPGA Fabric
    morph_fabric u_fabric (
        .clk                (clk),
        .rst_n              (rst_n),
        .ctrl_soft_rst      (ctrl_soft_rst),
        .running            (running),
        .morph_clr_l1       (morph_clr_fab),
        .watchdog_fault     (watchdog_fault),
        .cfg_fabric         (active_cfg[911:0]),
        .cfg_mreq_sel_b     (cfg_mreq_sel_b),
        .cfg_l1_ff_en_trig  (cfg_l1_ff_en_trig),
        .cfg_p1_sync_sel_a  (cfg_p1_sync_sel_a),
        .cfg_p1_sync_sel_b  (cfg_p1_sync_sel_b),
        .cfg_p0_sync_sel_a  (cfg_p0_sync_sel_a),
        .cfg_p0_sync_sel_b  (cfg_p0_sync_sel_b),
        .xor_src            (xor_src),
        .ui_in_sync_a       (ui_in_sync_a),
        .ui_in_sync_b       (ui_in_sync_b),
        .uio_in_sync_a      (uio_in_sync_a),
        .uio_in_sync_b      (uio_in_sync_b),
        .uio_in_sync_mb     (uio_in_sync_mb),
        .pret0_hit          (pret0_hit),
        .pret1_hit          (pret1_hit),
        .pret0_half         (pret0_half),
        .tx_bit_out         (tx_bit_out),
        .tx_fifo_empty      (tx_fifo_empty),
        .rx_word_done       (rx_word_done),
        .stuff_hit          (stuff_hit),
        .crc_match          (crc_match),
        .l0_out_bus         (l0_out_bus),
        .l1_q               (l1_q),
        .uo_proto_out       (uo_proto_out),
        .uio_proto_out      (uio_proto_out),
        .uio_proto_oe       (uio_proto_oe),
        .dbg_uio_out        (dbg_uio_out),
        .dbg_uio_oe         (dbg_uio_oe),
        .trig_tx_shift_en   (trig_tx_shift_en),
        .trig_rx_shift_en   (trig_rx_shift_en),
        .trig_rx_sample_bit (trig_rx_sample_bit),
        .trig_crc_step_en   (trig_crc_step_en),
        .trig_pret0_sync_a  (trig_pret0_sync_a),
        .trig_pret0_sync_b  (trig_pret0_sync_b),
        .trig_pret1_sync_a  (trig_pret1_sync_a),
        .trig_pret1_sync_b  (trig_pret1_sync_b),
        .trig_morph_req_a   (trig_morph_req_a),
        .trig_morph_req_b   (trig_morph_req_b),
        .trig_fifo_evt      (trig_fifo_evt)
    );

    // 5. Hard Protocol Perimeter (PRET, Watchdog, Shifters, FIFOs, CRC/LFSR)
    morph_periph u_periph (
        .clk                (clk),
        .rst_n              (rst_n),
        .ctrl_soft_rst      (ctrl_soft_rst),
        .ctrl_fifo_clr      (ctrl_fifo_clr),
        .ctrl_wd_clr        (ctrl_wd_clr),
        .running            (running),
        .morph_clr_crc      (morph_clr_crc),
        .ui_in              (ui_in),
        .uio_in_proto       (uio_in[3:0]),
        .w58                (w58),
        .w59                (w59),
        .w60                (w60),
        .w61                (w61),
        .w62                (w62),
        .w63                (w63[11:0]),
        .cfg_sync_bypass_rep(cfg_sync_bypass_rep),
        .standby_w63        (standby_w63[5:0]),
        .trig_tx_shift_en   (trig_tx_shift_en),
        .trig_rx_shift_en   (trig_rx_shift_en),
        .trig_rx_sample_bit (trig_rx_sample_bit),
        .trig_crc_step_en   (trig_crc_step_en),
        .trig_pret0_sync_a  (trig_pret0_sync_a),
        .trig_pret0_sync_b  (trig_pret0_sync_b),
        .trig_pret1_sync_a  (trig_pret1_sync_a),
        .trig_pret1_sync_b  (trig_pret1_sync_b),
        .trig_fifo_evt      (trig_fifo_evt),
        .spi_tx_push        (spi_tx_push),
        .spi_tx_push_data   (spi_tx_push_data),
        .spi_rx_pop         (spi_rx_pop),
        .rx_fifo_head       (rx_fifo_head),
        .ui_in_sync         (ui_in_sync),
        .uio_in_sync        (uio_in_sync),
        .ui_in_sync_a       (ui_in_sync_a),
        .ui_in_sync_b       (ui_in_sync_b),
        .uio_in_sync_a      (uio_in_sync_a),
        .uio_in_sync_b      (uio_in_sync_b),
        .uio_in_sync_mb     (uio_in_sync_mb),
        .pret0_hit          (pret0_hit),
        .pret1_hit          (pret1_hit),
        .pret0_half         (pret0_half),
        .watchdog_fault     (watchdog_fault),
        .wd_halt_req        (wd_halt_req),
        .wd_safe_morph      (wd_safe_morph),
        .tx_bit_out         (tx_bit_out),
        .tx_fifo_empty      (tx_fifo_empty),
        .tx_fifo_full       (tx_fifo_full),
        .rx_fifo_empty      (rx_fifo_empty),
        .rx_word_done       (rx_word_done),
        .stuff_hit          (stuff_hit),
        .crc_match          (crc_match),
        .crc_final          (crc_final)
    );

    // 6. Debug Nibble Mux (W[63][15:12]) -> uo_out[7:4]
    // Isolate all 14 early/L0 cases behind a keep barrier -> 1 fast mux after dbg_uio_oe/out
    wire [3:0] dbg_sel = w63[15:12];
    reg  [3:0] dbg_base_r;
    always @(*) begin
        case (dbg_sel)
            4'h0:    dbg_base_r = {bank_sel, active_ctx, dma_busy};
            4'h1:    dbg_base_r = {pret1_hit, pret0_hit, pret0_half, running};
            4'h2:    dbg_base_r = {tx_fifo_empty, tx_fifo_full, rx_fifo_empty, rx_word_done};
            4'h3:    dbg_base_r = {crc_match, stuff_hit, tx_bit_out, morph_pending};
            4'h4:    dbg_base_r = l1_q[3:0];
            4'h5:    dbg_base_r = l1_q[7:4];
            4'h6:    dbg_base_r = l1_q[11:8];
            4'h7:    dbg_base_r = l0_out_bus[3:0];
            4'h8:    dbg_base_r = l0_out_bus[7:4];
            4'h9:    dbg_base_r = l0_out_bus[11:8];
            4'hC:    dbg_base_r = ui_in_sync[3:0];
            4'hD:    dbg_base_r = ui_in_sync[7:4];
            4'hE:    dbg_base_r = uio_in_sync[3:0];
            default: dbg_base_r = 4'b0000;
        endcase
    end
    (* keep = "true" *) wire [3:0] dbg_base_nibble = dbg_base_r;

    wire dbg_is_oe   = (dbg_sel == 4'hA);
    wire dbg_is_out  = (dbg_sel == 4'hB);
    wire dbg_is_base = ~(dbg_is_oe | dbg_is_out);

    wire [3:0] debug_nibble =
        ({4{dbg_is_base}} & dbg_base_nibble) |
        ({4{dbg_is_oe}}   & dbg_uio_oe)      |
        ({4{dbg_is_out}}  & dbg_uio_out);

    // Top-level Tiny Tapeout pin routing
    assign uo_out[1:0]  = uo_proto_out;
    assign uo_out[2]    = ~rx_fifo_empty; // host_irq
    assign uo_out[3]    = watchdog_fault;
    assign uo_out[7:4]  = debug_nibble;

    assign uio_out[3:0] = uio_proto_out;
    assign uio_oe[3:0]  = uio_proto_oe;
    assign uio_out[4]   = 1'b0;           // CS_n input
    assign uio_oe[4]    = 1'b0;
    assign uio_out[5]   = 1'b0;           // MOSI input
    assign uio_oe[5]    = 1'b0;
    assign uio_out[6]   = spi_miso_out;   // MISO output when CS_n=0
    assign uio_oe[6]    = spi_miso_oe;
    assign uio_out[7]   = 1'b0;           // SCLK input
    assign uio_oe[7]    = 1'b0;

endmodule

`default_nettype wire
