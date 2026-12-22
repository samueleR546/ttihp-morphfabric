/*
 * Copyright (c) 2026 Samuele Ravetta
 * SPDX-License-Identifier: Apache-2.0
 *
 * SRAM Arbiter, Registered Macro Interface, Dual 1,024-bit Shadow Banks,
 * 66-Cycle Background DMA Prefetcher, and 1-Cycle Atomic Ping-Pong Switcher.
 *
 * The foundry macro RM_IHPSG13_1P_256x16_c2_bm_bist is instantiated directly
 * at top level in tt_um_morphfabric.v (instance name "sram") to preserve the
 * frozen src/config.json macro placement and PDN strap bindings.
 */

`ifndef MORPH_DMA_PINGPONG_V
`define MORPH_DMA_PINGPONG_V

`default_nettype none

module morph_dma_pingpong (
    input  wire          clk,
    input  wire          rst_n,

    // Host SPI command & SRAM request interface
    input  wire          spi_sram_wr_req,
    input  wire          spi_sram_rd_req,
    input  wire [7:0]    spi_req_addr,
    input  wire [15:0]   spi_req_wdata,
    input  wire          spi_load_run_req,
    input  wire [1:0]    spi_load_run_ctx,
    input  wire          spi_ctrl_req,
    input  wire [7:0]    spi_ctrl_val,

    // Fabric / peripheral morph & watchdog events
    input  wire          trig_morph_req_a,
    input  wire          trig_morph_req_b,
    output wire [3:0]    cfg_mreq_sel_b,
    output wire [4:0]    cfg_sync_bypass_rep,
    output wire [11:0]   cfg_l1_ff_en_trig,
    output wire [3:0]    cfg_p1_sync_sel_a,
    output wire [3:0]    cfg_p1_sync_sel_b,
    output wire [3:0]    cfg_p0_sync_sel_a,
    output wire [3:0]    cfg_p0_sync_sel_b,
    input  wire          pret0_hit,
    input  wire          rx_word_done,
    input  wire          wd_halt_req,
    input  wire          wd_safe_morph,

    // Registered SRAM macro control outputs & data input
    output reg           sram_men_q,
    output reg           sram_wen_q,
    output reg           sram_ren_q,
    output reg  [7:0]    sram_addr_q,
    output reg  [15:0]   sram_din_q,
    output reg  [15:0]   sram_bm_q,
    input  wire [15:0]   sram_dout,

    // Host SPI SRAM read capture buffer
    output reg  [15:0]   spi_sram_rd_buf,

    // Decoded 0x07 control pulses
    output wire          ctrl_soft_rst,
    output wire          ctrl_fifo_clr,
    output wire          ctrl_wd_clr,

    // Active configuration & status outputs
    output wire [1023:0] active_cfg,
    output wire [15:0]   standby_w63,
    output reg           bank_sel,
    output reg  [1:0]    active_ctx,
    output reg           running,
    output reg           dma_busy,
    output reg           morph_pending,
    output wire          morph_clr_fab,
    output wire [1:0]    morph_clr_crc
);

    // Dual 1,024-bit shadow configuration banks (deterministic reset to 0)
    reg [1023:0] bank_a;
    reg [1023:0] bank_b;

    // Synthesis-preserved physical shadow-select replicas (low fanout)
    (* keep = "true" *) reg [63:0] bank_sel_cfg;
    (* keep = "true" *) reg [3:0]  bank_sel_wr;
    (* keep = "true" *) reg [12:0] bank_sel_mfire;
    (* keep = "true" *) reg [7:0]  bank_sel_aux;

    // Context tracking & DMA pipeline state
    reg [1:0] standby_ctx;
    reg       just_morphed;
    reg       dma_req_active;
    reg [1:0] dma_target_ctx;
    reg [5:0] dma_idx;
    reg       dma_auto_run;
    reg       dma_pipe_v0;
    reg       dma_pipe_v1;
    reg [5:0] dma_pipe_idx0;
    reg [5:0] dma_pipe_idx1;
    reg       spi_rd_pipe0;
    reg       spi_rd_pipe1;
    reg [7:0] tm_cnt;
    reg       prev_morph_req;

    // Active & standby configuration views (per-word replicated select: fanout 16)
    genvar gw;
    generate
        for (gw = 0; gw < 64; gw = gw + 1) begin : g_active_cfg_mux
            assign active_cfg[16*gw +: 16] = bank_sel_cfg[gw] ? bank_b[16*gw +: 16] : bank_a[16*gw +: 16];
        end
    endgenerate
    assign standby_w63 = bank_sel_cfg[63] ? bank_a[63*16 +: 16] : bank_b[63*16 +: 16];
    assign cfg_mreq_sel_b = bank_sel_mfire[0] ? bank_b[56*16 + 8 +: 4] : bank_a[56*16 + 8 +: 4];

    // Per-consumer unmergeable config slices driven by bank_sel_aux[0..7]
    assign cfg_sync_bypass_rep[1:0] = bank_sel_aux[0] ? bank_b[63*16 + 10 +: 2] : bank_a[63*16 + 10 +: 2];
    assign cfg_sync_bypass_rep[3:2] = bank_sel_aux[1] ? bank_b[63*16 + 10 +: 2] : bank_a[63*16 + 10 +: 2];
    assign cfg_sync_bypass_rep[4]   = bank_sel_aux[2] ? bank_b[63*16 + 11]      : bank_a[63*16 + 11];
    assign cfg_l1_ff_en_trig        = bank_sel_aux[3] ? bank_b[51*16 +: 12]     : bank_a[51*16 +: 12];
    assign cfg_p1_sync_sel_a        = bank_sel_aux[4] ? bank_b[56*16 + 4 +: 4]  : bank_a[56*16 + 4 +: 4];
    assign cfg_p1_sync_sel_b        = bank_sel_aux[5] ? bank_b[56*16 + 4 +: 4]  : bank_a[56*16 + 4 +: 4];
    assign cfg_p0_sync_sel_a        = bank_sel_aux[6] ? bank_b[56*16 + 0 +: 4]  : bank_a[56*16 + 0 +: 4];
    assign cfg_p0_sync_sel_b        = bank_sel_aux[7] ? bank_b[56*16 + 0 +: 4]  : bank_a[56*16 + 0 +: 4];

    // Extract W[57] Morph Control from active bank
    wire [15:0] w57           = active_cfg[57*16 +: 16];
    wire [1:0]  next_ctx      = w57[1:0];
    wire        auto_prefetch = w57[2];
    wire        tm_mode_en    = w57[3];
    wire [1:0]  morph_cond    = w57[5:4];
    wire [7:0]  tm_period     = w57[15:8];
    wire        _unused_w57   = &{w57[7:6], 1'b0};

    // Decode 0x07 CTRL command fields
    wire       ctrl_run_we        = spi_ctrl_req;
    wire       ctrl_run_en        = spi_ctrl_val[0];
    assign     ctrl_soft_rst      = spi_ctrl_req & spi_ctrl_val[1];
    assign     ctrl_fifo_clr      = spi_ctrl_req & spi_ctrl_val[2];
    assign     ctrl_wd_clr        = spi_ctrl_req & spi_ctrl_val[3];
    wire       ctrl_force_morph   = spi_ctrl_req & spi_ctrl_val[4];
    wire       ctrl_prefetch_trig = spi_ctrl_req & spi_ctrl_val[5];
    wire [1:0] ctrl_prefetch_ctx  = spi_ctrl_val[7:6];

    // Morph condition evaluation (factored early FF-only terms)
    wire morph_early_hit  = tm_mode_en ? (running & (tm_cnt == tm_period)) :
                            ((morph_cond == 2'b10) ? (running & pret0_hit) :
                            ((morph_cond == 2'b11) ? (running & rx_word_done) : 1'b0));
    wire morph_early_trig = ctrl_force_morph | morph_pending | wd_safe_morph | morph_early_hit;
    wire morph_req_gate   = (~tm_mode_en) & (morph_cond == 2'b01) & running & (~prev_morph_req);
    wire any_morph_trig   = morph_early_trig | (morph_req_gate & trig_morph_req_a);

    wire morph_can_fire   = (~ctrl_soft_rst) & (~dma_busy);
    wire morph_fire_base  = morph_can_fire & morph_early_trig;
    wire morph_fire_req   = morph_can_fire & morph_req_gate;
    wire morph_fired      = morph_fire_base | (morph_fire_req & trig_morph_req_a);

    // 13 structurally distinct, unmergeable morph_fired / morph_clr branches
    // parameterized by physical bank_sel_mfire[g] replicas (max fanout <= 17 FFs)
    wire [9:0] morph_fired_grp;
    wire [2:0] morph_clr_grp;

    genvar gm;
    generate
        for (gm = 0; gm < 13; gm = gm + 1) begin : g_mfire
            wire       trig_req_g   = (gm < 6) ? trig_morph_req_a : trig_morph_req_b;
            wire [2:0] w57_sel_g    = bank_sel_mfire[gm] ? bank_b[57*16 + 3 +: 3] : bank_a[57*16 + 3 +: 3];
            wire       tm_mode_g    = w57_sel_g[0];
            wire [1:0] morph_cond_g = w57_sel_g[2:1];

            wire early_hit_g  = tm_mode_g ? (running & (tm_cnt == tm_period)) :
                                ((morph_cond_g == 2'b10) ? (running & pret0_hit) :
                                ((morph_cond_g == 2'b11) ? (running & rx_word_done) : 1'b0));
            wire early_trig_g = ctrl_force_morph | morph_pending | wd_safe_morph | early_hit_g;
            wire req_gate_g   = (~tm_mode_g) & (morph_cond_g == 2'b01) & running & (~prev_morph_req);
            wire fire_base_g  = morph_can_fire & early_trig_g;
            wire fire_req_g   = morph_can_fire & req_gate_g;

            if (gm < 10) begin : g_fire_grp
                assign morph_fired_grp[gm] = fire_base_g | (fire_req_g & trig_req_g);
            end else begin : g_clr_grp
                wire preserve_g = bank_sel_mfire[gm] ? bank_b[57*16 + 6] : bank_a[57*16 + 6];
                wire clr_base_g = (~preserve_g) & fire_base_g;
                wire clr_req_g  = (~preserve_g) & fire_req_g;
                assign morph_clr_grp[gm - 10] = clr_base_g | (clr_req_g & trig_req_g);
            end
        end
    endgenerate

    assign morph_clr_fab = morph_clr_grp[0];
    assign morph_clr_crc = morph_clr_grp[2:1];

    // Replicated shadow-select registers (8 FFs per morph_fired_grp[0..7])
    genvar gc;
    generate
        for (gc = 0; gc < 8; gc = gc + 1) begin : g_bank_sel_cfg_grp
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)
                    bank_sel_cfg[8*gc +: 8] <= 8'd0;
                else if (morph_fired_grp[gc])
                    bank_sel_cfg[8*gc +: 8] <= ~bank_sel_cfg[8*gc +: 8];
            end
        end
    endgenerate

    // Write-select & morph-fire replica registers (17 FFs on morph_fired_grp[8])
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bank_sel_wr    <= 4'd0;
            bank_sel_mfire <= 13'd0;
        end else if (morph_fired_grp[8]) begin
            bank_sel_wr    <= ~bank_sel_wr;
            bank_sel_mfire <= ~bank_sel_mfire;
        end
    end

    // Auxiliary consumer shadow-select replicas (8 FFs on morph_fired_grp[9])
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            bank_sel_aux <= 8'd0;
        else if (morph_fired_grp[9])
            bank_sel_aux <= ~bank_sel_aux;
    end

    // Factored one-hot write enable for standby shadow bank capture
    wire [63:0] dma_wr_oh = (64'd1 << dma_pipe_idx1);

    integer wi;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bank_a <= 1024'd0;
            bank_b <= 1024'd0;
        end else if (dma_pipe_v1) begin
            for (wi = 0; wi < 64; wi = wi + 1) begin
                if (dma_wr_oh[wi]) begin
                    if (bank_sel_wr[wi >> 4])
                        bank_a[16*wi +: 16] <= sram_dout;
                    else
                        bank_b[16*wi +: 16] <= sram_dout;
                end
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bank_sel        <= 1'b0;
            active_ctx      <= 2'd0;
            standby_ctx     <= 2'd0;
            running         <= 1'b0;
            dma_busy        <= 1'b0;
            morph_pending   <= 1'b0;
            just_morphed    <= 1'b0;
            dma_req_active  <= 1'b0;
            dma_target_ctx  <= 2'd0;
            dma_idx         <= 6'd0;
            dma_auto_run    <= 1'b0;
            dma_pipe_v0     <= 1'b0;
            dma_pipe_v1     <= 1'b0;
            dma_pipe_idx0   <= 6'd0;
            dma_pipe_idx1   <= 6'd0;
            sram_men_q      <= 1'b0;
            sram_wen_q      <= 1'b0;
            sram_ren_q      <= 1'b0;
            sram_addr_q     <= 8'd0;
            sram_din_q      <= 16'd0;
            sram_bm_q       <= 16'd0;
            spi_rd_pipe0    <= 1'b0;
            spi_rd_pipe1    <= 1'b0;
            spi_sram_rd_buf <= 16'd0;
            tm_cnt          <= 8'd0;
            prev_morph_req  <= 1'b0;
        end else begin
            // Default single-cycle signals
            just_morphed   <= 1'b0;
            prev_morph_req <= trig_morph_req_a;

            // 2-stage SRAM read pipeline advance
            dma_pipe_v1   <= dma_pipe_v0;
            dma_pipe_idx1 <= dma_pipe_idx0;
            spi_rd_pipe1  <= spi_rd_pipe0;

            if (spi_rd_pipe1)
                spi_sram_rd_buf <= sram_dout;

            // Strict Host SPI priority arbiter over registered SRAM port
            if (spi_sram_wr_req) begin
                sram_men_q   <= 1'b1;
                sram_wen_q   <= 1'b1;
                sram_ren_q   <= 1'b0;
                sram_addr_q  <= spi_req_addr;
                sram_din_q   <= spi_req_wdata;
                sram_bm_q    <= 16'hFFFF;
                spi_rd_pipe0 <= 1'b0;
                dma_pipe_v0  <= 1'b0;
            end else if (spi_sram_rd_req) begin
                sram_men_q   <= 1'b1;
                sram_wen_q   <= 1'b0;
                sram_ren_q   <= 1'b1;
                sram_addr_q  <= spi_req_addr;
                spi_rd_pipe0 <= 1'b1;
                dma_pipe_v0  <= 1'b0;
            end else if (dma_req_active) begin
                sram_men_q    <= 1'b1;
                sram_wen_q    <= 1'b0;
                sram_ren_q    <= 1'b1;
                sram_addr_q   <= {dma_target_ctx, dma_idx};
                spi_rd_pipe0  <= 1'b0;
                dma_pipe_v0   <= 1'b1;
                dma_pipe_idx0 <= dma_idx;
                if (dma_idx == 6'd63)
                    dma_req_active <= 1'b0;
                else
                    dma_idx <= dma_idx + 6'd1;
            end else begin
                sram_men_q   <= 1'b0;
                sram_wen_q   <= 1'b0;
                sram_ren_q   <= 1'b0;
                spi_rd_pipe0 <= 1'b0;
                dma_pipe_v0  <= 1'b0;
            end

            // Complete 66-cycle DMA after word 63 has been captured into standby bank
            if (dma_busy && !dma_req_active && !dma_pipe_v0 && dma_pipe_v1) begin
                dma_busy    <= 1'b0;
                standby_ctx <= dma_target_ctx;
            end

            // Start new DMA prefetch when idle
            if (!dma_busy) begin
                if (spi_load_run_req) begin
                    dma_busy       <= 1'b1;
                    dma_req_active <= 1'b1;
                    dma_idx        <= 6'd0;
                    dma_target_ctx <= spi_load_run_ctx;
                    dma_auto_run   <= 1'b1;
                    morph_pending  <= 1'b1;
                end else if (ctrl_prefetch_trig) begin
                    dma_busy       <= 1'b1;
                    dma_req_active <= 1'b1;
                    dma_idx        <= 6'd0;
                    dma_target_ctx <= ctrl_prefetch_ctx;
                end else if (just_morphed && auto_prefetch) begin
                    dma_busy       <= 1'b1;
                    dma_req_active <= 1'b1;
                    dma_idx        <= 6'd0;
                    dma_target_ctx <= next_ctx;
                end
            end

            // Running, Trimberger timer, and 1-cycle atomic morphing
            if (ctrl_soft_rst) begin
                running       <= 1'b0;
                tm_cnt        <= 8'd0;
                morph_pending <= 1'b0;
                just_morphed  <= 1'b0;
                dma_auto_run  <= 1'b0;
            end else begin
                if (morph_fired && dma_auto_run)
                    running <= 1'b1;
                else if (wd_halt_req)
                    running <= 1'b0;
                else if (ctrl_run_we)
                    running <= ctrl_run_en;

                if (!tm_mode_en || morph_fired)
                    tm_cnt <= 8'd0;
                else if (running)
                    tm_cnt <= (tm_cnt == tm_period) ? 8'd0 : (tm_cnt + 8'd1);

                if (any_morph_trig && dma_busy) begin
                    morph_pending <= 1'b1;
                end else if (morph_fired) begin
                    bank_sel      <= ~bank_sel;
                    active_ctx    <= standby_ctx;
                    standby_ctx   <= active_ctx;
                    morph_pending <= 1'b0;
                    just_morphed  <= 1'b1;
                    if (dma_auto_run)
                        dma_auto_run <= 1'b0;
                end
            end
        end
    end

endmodule

`default_nettype wire

`endif
