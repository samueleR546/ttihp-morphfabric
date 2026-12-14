/*
 * Copyright (c) 2026 Samuele Ravetta
 * SPDX-License-Identifier: Apache-2.0
 *
 * MorphFabric Gate 0 SRAM Smoke-Test Top-Level Wrapper.
 * Instantiates the hard IHP RM_IHPSG13_1P_256x16_c2_bm_bist macro with
 * registered functional inputs, deterministic async active-low reset, and
 * clean byte-wise read/write verification across all four context regions.
 */

`default_nettype none

module tt_um_morphfabric (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  reg [1:0]  cmd_q;
  reg        rd_en_q;
  reg        byte_sel_q;
  reg [7:0]  uio_in_q;

  reg [7:0]  addr_reg;
  reg [7:0]  wdata_lo_reg;

  reg        sram_men_q;
  reg        sram_wen_q;
  reg        sram_ren_q;
  reg [7:0]  sram_addr_q;
  reg [15:0] sram_din_q;
  reg [15:0] sram_bm_q;

  reg        rd_valid_q;
  reg [15:0] rdata_q;
  reg [7:0]  uo_out_q;

  wire [15:0] sram_dout;

  RM_IHPSG13_1P_256x16_c2_bm_bist sram (
      .A_CLK       (clk),
      .A_MEN       (sram_men_q),
      .A_WEN       (sram_wen_q),
      .A_REN       (sram_ren_q),
      .A_ADDR      (sram_addr_q),
      .A_DIN       (sram_din_q),
      .A_DLY       (1'b1),
      .A_DOUT      (sram_dout),
      .A_BM        (sram_bm_q),
      .A_BIST_CLK  (1'b0),
      .A_BIST_EN   (1'b0),
      .A_BIST_MEN  (1'b0),
      .A_BIST_WEN  (1'b0),
      .A_BIST_REN  (1'b0),
      .A_BIST_ADDR (8'd0),
      .A_BIST_DIN  (16'd0),
      .A_BIST_BM   (16'd0)
  );

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cmd_q        <= 2'b00;
      rd_en_q      <= 1'b0;
      byte_sel_q   <= 1'b0;
      uio_in_q     <= 8'h00;
      addr_reg     <= 8'h00;
      wdata_lo_reg <= 8'h00;
      sram_men_q   <= 1'b0;
      sram_wen_q   <= 1'b0;
      sram_ren_q   <= 1'b0;
      sram_addr_q  <= 8'h00;
      sram_din_q   <= 16'h0000;
      sram_bm_q    <= 16'h0000;
      rd_valid_q   <= 1'b0;
      rdata_q      <= 16'h0000;
      uo_out_q     <= 8'h00;
    end else begin
      cmd_q      <= ui_in[7:6];
      rd_en_q    <= ui_in[1];
      byte_sel_q <= ui_in[0];
      uio_in_q   <= uio_in;

      rd_valid_q <= (sram_men_q && sram_ren_q && !sram_wen_q);
      if (rd_valid_q) begin
        rdata_q <= sram_dout;
      end
      uo_out_q <= (byte_sel_q ? rdata_q[15:8] : rdata_q[7:0]);

      case (cmd_q)
        2'b01: begin
          addr_reg   <= uio_in_q;
          sram_men_q <= 1'b0;
          sram_wen_q <= 1'b0;
          sram_ren_q <= 1'b0;
          sram_bm_q  <= 16'h0000;
        end
        2'b10: begin
          wdata_lo_reg <= uio_in_q;
          sram_men_q   <= 1'b0;
          sram_wen_q   <= 1'b0;
          sram_ren_q   <= 1'b0;
          sram_bm_q    <= 16'h0000;
        end
        2'b11: begin
          sram_men_q  <= 1'b1;
          sram_wen_q  <= 1'b1;
          sram_ren_q  <= 1'b0;
          sram_addr_q <= addr_reg;
          sram_din_q  <= {uio_in_q, wdata_lo_reg};
          sram_bm_q   <= 16'hFFFF;
        end
        default: begin
          if (rd_en_q) begin
            sram_men_q  <= 1'b1;
            sram_wen_q  <= 1'b0;
            sram_ren_q  <= 1'b1;
            sram_addr_q <= addr_reg;
            sram_din_q  <= 16'd0;
            sram_bm_q   <= 16'h0000;
          end else begin
            sram_men_q <= 1'b0;
            sram_wen_q <= 1'b0;
            sram_ren_q <= 1'b0;
            sram_bm_q  <= 16'h0000;
          end
        end
      endcase
    end
  end

  assign uo_out  = uo_out_q;
  assign uio_out = 8'h00;
  assign uio_oe  = 8'h00;

  wire _unused = &{ena, ui_in[5:2], 1'b0};

endmodule
