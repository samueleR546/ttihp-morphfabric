// MorphFabric Protocol Example 2: USB Low-Speed (1.5 Mbps) Phase 1 — NRZI Payload, Bit-Stuffing & CRC
// Works with MorphFabric hard bit-stuffer (stuff_en=1, stuff_thresh=6) and CRC-5/CRC-16 engine.
// Hardware PRET0 DPLL edge sync is configured via W[59] p0_edge_src=2 (uio_in_sync[0] / D+).
module usb_ls_payload (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in,         // ui_in[0]: tx_mode_en, ui_in[1]: rx_mode_en
    input  wire [3:0] uio_in,        // uio_in[0]: D+, uio_in[1]: D-
    input  wire       pret0_hit,
    input  wire       pret1_hit,
    input  wire       pret0_half,
    input  wire       tx_bit_out,
    input  wire       tx_fifo_empty,
    input  wire       rx_word_done,
    input  wire       stuff_hit,
    input  wire       crc_match,
    output wire [1:0] uo_out,        // uo_out[0]: pkt_crc_ok, uo_out[1]: nrzi_tx_state
    output wire [3:0] uio_out,       // uio_out[0]: D+, uio_out[1]: D-
    output wire [3:0] uio_oe,        // uio_oe[1:0]: TX output enable
    output wire       tx_shift_en,
    output wire       rx_shift_en,
    output wire       rx_sample_bit,
    output wire       crc_step_en,
    output wire       morph_req
);
  reg nrzi_tx_q;
  reg prev_rx_dp_q;
  reg eop_seen_q;

  wire tx_en     = ui_in[0] & ~tx_fifo_empty & ~pret1_hit;
  wire rx_en     = ui_in[1] & ~ui_in[0];
  wire rx_is_se0 = ~uio_in[0] & ~uio_in[1];

  // Stuffed zero always flips NRZI; unstuffed 0 flips NRZI; 1 holds NRZI
  wire nrzi_toggle = stuff_hit | ~tx_bit_out;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      nrzi_tx_q    <= 1'b0;
      prev_rx_dp_q <= 1'b0;
      eop_seen_q   <= 1'b0;
    end else begin
      if (tx_en && pret0_hit && nrzi_toggle) begin
        nrzi_tx_q <= ~nrzi_tx_q;
      end

      if (rx_en && pret0_half) begin
        prev_rx_dp_q <= uio_in[0];
      end

      if (pret1_hit) begin
        eop_seen_q <= 1'b0;
      end else if (rx_en && rx_is_se0 && pret0_half) begin
        eop_seen_q <= 1'b1;
      end
    end
  end

  assign uio_out[0]    = nrzi_tx_q;
  assign uio_out[1]    = ~nrzi_tx_q;
  assign uio_out[2]    = 1'b0;
  assign uio_out[3]    = 1'b0;

  assign uio_oe[0]     = tx_en;
  assign uio_oe[1]     = tx_en;
  assign uio_oe[2]     = 1'b0;
  assign uio_oe[3]     = 1'b0;

  // Pause TX/RX/CRC advancement during stuffed bit cycles (stuff_hit == 1)
  assign tx_shift_en   = tx_en & pret0_hit & ~stuff_hit;
  assign rx_shift_en   = rx_en & pret0_half & ~stuff_hit;
  assign rx_sample_bit = ~(uio_in[0] ^ prev_rx_dp_q);  // NRZI decode: no edge = 1, edge = 0
  assign crc_step_en   = (tx_en & pret0_hit & ~stuff_hit) | (rx_en & pret0_half & ~stuff_hit);
  assign morph_req     = eop_seen_q | (tx_fifo_empty & pret0_hit);

  assign uo_out[0]     = rx_word_done & crc_match;
  assign uo_out[1]     = nrzi_tx_q;

endmodule
