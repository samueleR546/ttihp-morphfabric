// MorphFabric Protocol Example 3: SPI Master Phase (Mode 0 / Mode 2 selectable via ui_in[1] CPOL)
// Demonstrates 0-LUT OBUS pass-through on MOSI (tx_bit_out -> OBUS[14]) and tri-stated MISO (OBUS[12]).
module spi_master_phase (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in,         // ui_in[0]: xfer_en, ui_in[1]: cpol
    input  wire [3:0] uio_in,        // uio_in[2]: SPI_MISO
    input  wire       pret0_hit,
    input  wire       pret1_hit,
    input  wire       pret0_half,
    input  wire       tx_bit_out,
    input  wire       tx_fifo_empty,
    input  wire       rx_word_done,
    input  wire       crc_match,
    output wire [1:0] uo_out,        // uo_out[0]: cs_n_mon, uo_out[1]: rx_crc_ok
    output wire [3:0] uio_out,       // [0]: CS_n, [1]: MOSI, [2]: unused, [3]: SCLK
    output wire [3:0] uio_oe,        // [0,1,3]: output, [2]: input (0)
    output wire       tx_shift_en,
    output wire       rx_shift_en,
    output wire       rx_sample_bit,
    output wire       crc_step_en,
    output wire       morph_req,
    output wire       fifo_evt
);
  reg cs_active_q;
  reg done_pulse_q;

  wire start_req = ui_in[0] & ~tx_fifo_empty;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cs_active_q  <= 1'b0;
      done_pulse_q <= 1'b0;
    end else begin
      if (pret1_hit || (cs_active_q && tx_fifo_empty && pret0_hit)) begin
        cs_active_q  <= 1'b0;
        done_pulse_q <= 1'b1;
      end else begin
        done_pulse_q <= 1'b0;
        if (!cs_active_q && start_req) begin
          cs_active_q <= 1'b1;
        end
      end
    end
  end

  wire oe_safe = cs_active_q & ~pret1_hit;

  assign uio_out[0]    = ~cs_active_q;                // CS_n (active low)
  assign uio_out[1]    = tx_bit_out;                  // Direct OBUS[14] (0 LUTs!)
  assign uio_out[2]    = 1'b0;                        // Direct OBUS[12] (0 LUTs!)
  assign uio_out[3]    = ui_in[1] ^ (cs_active_q & pret0_half);  // SCLK with CPOL

  assign uio_oe[0]     = oe_safe;
  assign uio_oe[1]     = oe_safe;
  assign uio_oe[2]     = 1'b0;                        // MISO stays input (OBUS[12]=0)
  assign uio_oe[3]     = oe_safe;

  assign tx_shift_en   = cs_active_q & pret0_hit;
  assign rx_shift_en   = cs_active_q & pret0_hit;
  assign rx_sample_bit = uio_in[2];                   // MISO input
  assign crc_step_en   = cs_active_q & pret0_hit;
  assign morph_req     = done_pulse_q;
  assign fifo_evt      = rx_word_done;

  assign uo_out[0]     = ~cs_active_q;
  assign uo_out[1]     = rx_word_done & crc_match;

endmodule
