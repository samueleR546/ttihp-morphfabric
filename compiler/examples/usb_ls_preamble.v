// MorphFabric Protocol Example 1: USB Low-Speed (1.5 Mbps) Phase 0 — Preamble / SYNC & EOP
// Target clock: 60 MHz, PRET0 period = 39 (40 cycles = 666.7 ns/bit -> 1.5 Mbps),
// PRET1 configured as 1-cycle bus turnaround / safety watchdog.
module usb_ls_preamble (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in,         // ui_in[0]: host_tx_go, ui_in[1]: rx_dp_mon, ui_in[2]: rx_dm_mon
    input  wire [3:0] uio_in,        // uio_in[0]: D+, uio_in[1]: D-
    input  wire       pret0_hit,
    input  wire       pret1_hit,
    input  wire       pret0_half,
    input  wire       tx_bit_out,
    input  wire       tx_fifo_empty,
    output wire [1:0] uo_out,        // uo_out[0]: tx_active, uo_out[1]: sync_detected
    output wire [3:0] uio_out,       // uio_out[0]: D+, uio_out[1]: D-
    output wire [3:0] uio_oe,        // uio_oe[1:0]: differential driver enable (gated by watchdog)
    output wire       tx_shift_en,
    output wire       pret0_sync,
    output wire       morph_req,
    output wire       fifo_evt
);
  reg tx_active_q;
  reg nrzi_dp_q;
  reg prev_dp_q;
  reg sync_seen_q;

  // Detect SE0 (D+ == 0 && D- == 0) or incoming K-state (D+ == 1 && D- == 0)
  wire rx_is_k   = uio_in[0] & ~uio_in[1];
  wire rx_is_se0 = ~uio_in[0] & ~uio_in[1];
  wire start_tx  = ui_in[0] & ~tx_fifo_empty;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_active_q <= 1'b0;
      nrzi_dp_q   <= 1'b0;  // USB LS idle J: D+ = 0, D- = 1
      prev_dp_q   <= 1'b0;
      sync_seen_q <= 1'b0;
    end else begin
      prev_dp_q <= uio_in[0];

      // Activate TX preamble when host triggers and FIFO has SYNC word
      if (pret1_hit || (tx_active_q && tx_fifo_empty && pret0_hit)) begin
        tx_active_q <= 1'b0;
      end else if (!tx_active_q && start_tx) begin
        tx_active_q <= 1'b1;
      end

      // NRZI encoding for SYNC preamble: 0 toggles line, 1 holds line
      if (!tx_active_q) begin
        nrzi_dp_q <= 1'b0;
      end else if (pret0_hit && !tx_bit_out) begin
        nrzi_dp_q <= ~nrzi_dp_q;
      end

      // Incoming SYNC K-edge latch (clears on SE0 EOP)
      if (rx_is_se0) begin
        sync_seen_q <= 1'b0;
      end else if (!tx_active_q && rx_is_k && pret0_half) begin
        sync_seen_q <= 1'b1;
      end
    end
  end

  // Differential drivers: when idle, force J (D+=0, D-=1) and tri-state if watchdog fires
  wire drv_en = tx_active_q & ~pret1_hit;

  assign uio_out[0]  = tx_active_q & nrzi_dp_q;
  assign uio_out[1]  = ~(tx_active_q & nrzi_dp_q);
  assign uio_out[2]  = 1'b0;
  assign uio_out[3]  = 1'b0;

  assign uio_oe[0]   = drv_en;
  assign uio_oe[1]   = drv_en;
  assign uio_oe[2]   = 1'b0;
  assign uio_oe[3]   = 1'b0;

  assign tx_shift_en = tx_active_q & pret0_hit;
  assign pret0_sync  = uio_in[0] ^ prev_dp_q;  // DPLL edge re-sync pulse
  assign morph_req   = sync_seen_q | (tx_active_q & tx_fifo_empty & pret0_hit);
  assign fifo_evt    = sync_seen_q;

  assign uo_out[0]   = tx_active_q;
  assign uo_out[1]   = sync_seen_q;

endmodule
