// MorphFabric Example 1B: Programmable UART Receiver (Context 1)
// Showcases MorphFabric's hard perimeter together in ONE 1,024-bit context:
//   - PRET1 (one-shot, W[60] = half_bit - 1) finds exact 50% center of START bit.
//   - PRET0 (periodic, W[58] = full_bit - 1) samples D0..D7, PARITY, STOP at bit center.
//   - Hard RX shifter `rx_word_done` (GBUS[29]) acts as 0-FF bit counter.
//   - Hard 1-bit CRC engine (W[62]=1, W[63]=0) computes running parity!
//     (Cleared to 0 at mid-START by feeding ~crc_match; checked on STOP via crc_match!)
// Supports 8N1 / 8E1 / 8O1 via ui_in[2:1] and programmable baud via W[58]/W[60].
// Pinout: ui_in[0] = UART_RX, ui_in[1] = parity_en, ui_in[2] = parity_odd, uo_out[1] = rx_err
module uart_rx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in_sync,
    input  wire       pret0_hit,
    input  wire       pret1_hit,
    input  wire       rx_word_done,
    input  wire       crc_match,
    output wire       uo_out1,
    output wire       rx_shift_en,
    output wire       rx_sample_bit,
    output wire       crc_step_en,
    output wire       pret0_sync,
    output wire       pret1_sync,
    output wire       fifo_evt
);
    // State invariant (busy==0 => sub==2'b00):
    //   busy=0, sub=00 : IDLE   (arm PRET1 on rx_in==0)
    //   busy=1, sub=00 : START  (on pret1_hit, clear CRC-1, sync PRET0, enter DATA)
    //   busy=1, sub=01 : DATA   (shift 8 bits + step CRC-1 on pret0_hit)
    //   busy=1, sub=11 : PARITY (step CRC-1 on pret0_hit)
    //   busy=1, sub=10 : STOP   (validate stop & parity via crc_match; push via fifo_evt)
    reg       busy;
    reg [1:0] sub;
    reg       err;

    wire rx_in      = ui_in_sync[0];
    wire parity_en  = ui_in_sync[1];
    wire parity_odd = ui_in_sync[2];

    wire is_data   = ~sub[1] & sub[0];
    wire is_parity = sub[1] & sub[0];
    wire is_stop   = sub[1] & ~sub[0];

    // PRET1 is one-shot (p1_mode=2) armed only by ~busy & ~rx_in -> pret1_hit fires ONLY at mid-START!
    wire stop_hit   = is_stop & pret0_hit;
    wire frame_ok   = rx_in & (~parity_en | (crc_match ^ parity_odd));

    assign rx_sample_bit = pret1_hit ? ~crc_match : rx_in;
    assign rx_shift_en   = is_data & pret0_hit;
    assign crc_step_en   = pret1_hit | (sub[0] & pret0_hit);
    assign pret0_sync    = pret1_hit;
    assign pret1_sync    = ~busy & ~rx_in;
    assign fifo_evt      = stop_hit & frame_ok;
    assign uo_out1       = err;

    // Strict depth-2 next-state equations (only 4 FFs!)
    wire busy_next = busy ? ~stop_hit : ~rx_in;
    wire sub1_next = rx_word_done | (sub[1] & (~pret0_hit | sub[0]));
    wire s0_dp     = is_data & (~rx_word_done | parity_en);
    wire sub0_next = s0_dp | pret1_hit | (is_parity & ~pret0_hit);
    wire err_next  = stop_hit ? ~frame_ok : (err & ~pret1_hit);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0;
            sub  <= 2'b00;
            err  <= 1'b0;
        end else begin
            busy <= busy_next;
            sub  <= {sub1_next, sub0_next};
            err  <= err_next;
        end
    end
endmodule
