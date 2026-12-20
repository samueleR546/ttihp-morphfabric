// MorphFabric Example 2A: SPI Master (Context 0, Modes 0-3)
// Pinout (TT SPI Pmod): uio[0]=CS_n, uio[1]=MOSI, uio[2]=MISO, uio[3]=SCK
// Runtime mode: ui_in[0]=CPOL, ui_in[1]=CPHA
// Uses hard RX shifter's `rx_word_done` (GBUS[29], rx_len_m1=7) + shared `phase_flag`:
//   - CPHA=0: phase_flag acts as done_arm (set on rx_word_done, stops on trailing edge)
//   - CPHA=1: phase_flag acts as lead_seen (set on 1st lead_tick, gives full half-SCK MOSI hold!)
module spi_master (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in_sync,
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
    reg active;
    reg sck_ph;
    reg phase_flag;

    wire cpol = ui_in_sync[0];
    wire cpha = ui_in_sync[1];
    wire miso = uio_in_sync[2];

    wire start_evt  = ~active & ~tx_fifo_empty;
    wire active_hit = active & pret0_hit;
    wire lead_tick  = active_hit & ~sck_ph;
    wire trail_tick = active_hit &  sck_ph;

    // Share one cpha-lead flag across active/phase_flag/tx_shift_en to fit <= 12 L0
    wire cpha_lead_en = active_hit & ~sck_ph & cpha;
    assign fifo_evt      = start_evt;
    assign pret0_sync    = start_evt;
    assign tx_shift_en   = (cpha_lead_en & phase_flag) | (trail_tick & ~cpha) | (cpha & rx_word_done);
    assign rx_shift_en   = active_hit & (cpha ^ ~sck_ph);
    assign rx_sample_bit = miso;

    assign uio_out[0] = ~active;                         // CS_n
    assign uio_out[1] = tx_bit_out;                      // MOSI (direct OBUS[14], 0 LUTs!)
    assign uio_out[2] = 1'b0;                            // MISO (input)
    assign uio_out[3] = active ? (sck_ph ^ cpol) : cpol; // SCK

    assign uio_oe = 4'b1011; // Drive SCK, MOSI, CS_n; MISO is input

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active     <= 1'b0;
            sck_ph     <= 1'b0;
            phase_flag <= 1'b0;
        end else if (~active) begin
            active     <= ~tx_fifo_empty;
            sck_ph     <= 1'b0;
            phase_flag <= 1'b0;
        end else if (cpha && rx_word_done) begin
            active     <= 1'b0;
            sck_ph     <= 1'b0;
            phase_flag <= 1'b0;
        end else begin
            if (~cpha && rx_word_done)
                phase_flag <= 1'b1;
            else if (cpha && lead_tick)
                phase_flag <= 1'b1;

            if (pret0_hit) begin
                if (~sck_ph) begin
                    sck_ph <= 1'b1;
                end else begin
                    sck_ph <= 1'b0;
                    if (~cpha && phase_flag) begin
                        active     <= 1'b0;
                        phase_flag <= 1'b0;
                    end
                end
            end
        end
    end
endmodule
