// MorphFabric Example 1A: Programmable UART Transmitter (Context 0)
// Supports 8N1 / 8E1 / 8O1 via ui_in[2:1] and programmable baud via W[58]/W[59].
// Uses tx_auto=1 + tx_req FF so RX FIFO is NEVER polluted on multi-byte bursts!
// Uses hard RX shifter's `rx_word_done` (rx_len_m1=7, rx_auto=0) as a 0-FF bit counter.
// Pinout: uo_out[0] = UART_TX, uo_out[1] = tx_busy
//         ui_in[1] = parity_en, ui_in[2] = parity_odd
// State invariant (busy==0 => sub==2'b00):
//   busy=0, sub=00  : IDLE   (tx=1, busy=0)
//   busy=1, sub=00  : START  (tx=0, busy=1)
//   busy=1, sub=01  : DATA   (tx=tx_bit_out, busy=1)
//   busy=1, sub=11  : PARITY (tx=par ^ parity_odd, busy=1)
//   busy=1, sub=10  : STOP   (tx=1, busy=1)
module uart_tx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in_sync,
    input  wire       pret0_hit,
    input  wire       tx_bit_out,
    input  wire       tx_fifo_empty,
    input  wire       rx_word_done,
    output wire       uo_out0,
    output wire       uo_out1,
    output wire       tx_shift_en,
    output wire       rx_shift_en
);
    reg       busy;
    reg [1:0] sub;
    reg       par;
    reg       tx_req;

    wire parity_en  = ui_in_sync[1];
    wire parity_odd = ui_in_sync[2];

    // Exploits invariant (busy==0 => sub==00) so every decode is <= 2-3 inputs!
    wire is_start  = busy & ~sub[1] & ~sub[0];
    wire is_data   = ~sub[1] & sub[0];
    wire is_parity = sub[1] & sub[0];
    wire is_stop   = sub[1] & ~sub[0];

    assign tx_shift_en = is_data & pret0_hit;
    assign rx_shift_en = is_data & pret0_hit;

    // Parity bit XORed at output so `par` stays an ultra-clean 4-input L1 cone
    wire par_out_hi = is_parity & (par ^ parity_odd);
    assign uo_out0  = is_start ? 1'b0 : (is_data ? tx_bit_out : (is_parity ? par_out_hi : 1'b1));
    assign uo_out1  = busy;

    // Strict depth-2 next-state equations (every L0 term <= 4 inputs, every L1 term <= 4 inputs):
    wire busy_tick = busy ? ~is_stop : tx_req;
    wire busy_next = pret0_hit ? busy_tick : busy;

    wire s1_go     = is_data & rx_word_done;
    wire sub1_next = s1_go | (sub[1] & (~pret0_hit | sub[0]));

    wire s0_dp     = is_data & (~rx_word_done | parity_en);
    wire sub0_next = s0_dp | (pret0_hit ? is_start : is_parity);

    wire tx_xor_en = is_data & tx_bit_out;
    wire par_next  = sub[0] & (par ^ (tx_xor_en & pret0_hit));

    wire tx_req_next = ~tx_fifo_empty | (tx_req & (busy | ~pret0_hit));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy   <= 1'b0;
            sub    <= 2'b00;
            par    <= 1'b0;
            tx_req <= 1'b0;
        end else begin
            busy   <= busy_next;
            sub    <= {sub1_next, sub0_next};
            par    <= par_next;
            tx_req <= tx_req_next;
        end
    end
endmodule
