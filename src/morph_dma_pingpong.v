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
    input  wire          trig_morph_req,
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
    output wire          morph_fired
);

    // Dual 1,024-bit shadow configuration banks (deterministic reset to 0)
    reg [1023:0] bank_a;
    reg [1023:0] bank_b;

    // Synthesis-preserved physical shadow-select replicas (low fanout)
    (* keep = "true" *) reg [63:0] bank_sel_cfg;
    (* keep = "true" *) reg [3:0]  bank_sel_wr;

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

    // Morph condition evaluation
    wire morph_req_rise = running & trig_morph_req & ~prev_morph_req;
    wire morph_cond_hit = tm_mode_en ? (running & (tm_cnt == tm_period)) :
                          ((morph_cond == 2'b01) ? morph_req_rise :
                          ((morph_cond == 2'b10) ? (running & pret0_hit) :
                          ((morph_cond == 2'b11) ? (running & rx_word_done) : 1'b0)));

    wire any_morph_trig = ctrl_force_morph | morph_pending | morph_cond_hit | wd_safe_morph;
    assign morph_fired  = (~ctrl_soft_rst) & any_morph_trig & (~dma_busy);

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
            bank_sel_cfg    <= 64'd0;
            bank_sel_wr     <= 4'd0;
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
            prev_morph_req <= trig_morph_req;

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
                    bank_sel_cfg  <= ~bank_sel_cfg;
                    bank_sel_wr   <= ~bank_sel_wr;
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
