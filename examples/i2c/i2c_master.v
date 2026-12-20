// MorphFabric Example 3: I2C Master (Context 0)
// Pinout: uio[0] = SCL (open-drain), uio[1] = SDA (open-drain)
// Open-drain invariant: uio_out[1:0] == 2'b00 ALWAYS; only uio_oe[1:0] modulates!
// Uses hard RX shifter's `rx_word_done` (rx_len_m1=8) to count 9 bits (8 data + ACK/NACK).
// Slave clock stretching: when SCL is released high and bus_scl==0, pret0_sync freezes PRET0!
module i2c_master (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [3:0] uio_in_sync,
    input  wire       pret0_hit,
    input  wire       tx_bit_out,
    input  wire       tx_fifo_empty,
    input  wire       rx_word_done,
    output wire [3:0] uio_out,
    output wire [3:0] uio_oe,
    output wire       tx_shift_en,
    output wire       rx_shift_en,
    output wire       rx_sample_bit,
    output wire       pret0_sync,
    output wire       fifo_evt
);
    // st: 2'd0 = IDLE, 2'd1 = START, 2'd2 = DATA (9 bits), 2'd3 = STOP
    (* fsm_encoding = "none" *) reg [1:0] st;
    reg ph;

    wire bus_scl = uio_in_sync[0];
    wire bus_sda = uio_in_sync[1];

    wire is_idle  = (st == 2'd0);
    wire is_start = (st == 2'd1);
    wire is_data  = (st == 2'd2);
    wire is_stop  = (st == 2'd3);

    wire scl_low_drv = (is_start & ph) | (is_data & ~ph) | (is_stop & ~ph);
    wire sda_low_drv = is_start | is_stop | (is_data & ~tx_bit_out);

    // Pause PRET0 whenever SCL is released high and slave stretches SCL low
    wire scl_stretch = st[1] & ph & ~bus_scl;
    wire start_evt   = is_idle & ~tx_fifo_empty & pret0_hit;
    wire word_next   = is_data & rx_word_done & ~tx_fifo_empty;

    assign uio_out = 4'b0000; // Strict open-drain invariant!
    assign uio_oe  = {2'b00, sda_low_drv, scl_low_drv};

    assign pret0_sync    = scl_stretch;
    assign rx_sample_bit = bus_sda;
    assign rx_shift_en   = is_data & ph & pret0_hit;
    assign tx_shift_en   = is_data & ph & pret0_hit;
    assign fifo_evt      = start_evt | word_next;

    // Precompute next-state on pret0_hit (MBUS[14] gives free depth-1 mux in L1!)
    reg [1:0] st_tick;
    always @(*) begin
        case (st)
            2'd0: st_tick = tx_fifo_empty ? 2'd0 : 2'd1;
            2'd1: st_tick = ph ? 2'd2 : 2'd1;
            2'd2: st_tick = 2'd2;
            default: st_tick = ph ? 2'd0 : 2'd3;
        endcase
    end

    wire ph_tick = is_idle ? 1'b0 : ~ph;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= 2'd0;
            ph <= 1'b0;
        end else if (is_data && rx_word_done) begin
            st <= tx_fifo_empty ? 2'd3 : 2'd2;
            ph <= 1'b0;
        end else if (pret0_hit) begin
            st <= st_tick;
            ph <= ph_tick;
        end
    end
endmodule
