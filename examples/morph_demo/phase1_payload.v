// MorphFabric Example 4B: Phase-Morphing Demo — Phase 1 Payload + CRC (Context 1)
// Atomically takes over from Context 0 in 1 clock cycle keeping uio_oe[1:0] == 2'b11
// (zero glitch!), sets phase marker uio_out[1] = 1, preserves l1_q[0] on uo_out[0],
// and streams TX FIFO payload on uio_out[0] while stepping CRC-16.
module phase1_payload (
    input  wire [11:0] l1_q,
    input  wire        pret0_hit,
    input  wire        tx_bit_out,
    output wire        uo_out0,
    output wire        uo_out1,
    output wire [3:0]  uio_out,
    output wire [3:0]  uio_oe,
    output wire        tx_shift_en,
    output wire        crc_step_en
);
    assign uio_out[0]  = tx_bit_out; // Direct OBUS[14] zero-LUT payload stream
    assign uio_out[1]  = 1'b1;       // Phase 1 indicator (0 -> 1 on exact morph cycle)
    assign uio_out[2]  = 1'b0;
    assign uio_out[3]  = 1'b0;
    assign uio_oe      = 4'b0011;    // Matches Phase 0 continuously -> zero glitch!
    assign uo_out0     = l1_q[0];    // Exposes preserved state bit from Context 0
    assign uo_out1     = 1'b1;       // Phase 1 indicator
    assign tx_shift_en = pret0_hit;
    assign crc_step_en = pret0_hit;
endmodule
