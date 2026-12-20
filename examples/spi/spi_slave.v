// MorphFabric Example 2B: SPI Slave (Context 1, Modes 0-3, tri-state MISO)
// Pinout (TT SPI Pmod): uio[0]=CS_n, uio[1]=MOSI, uio[2]=MISO, uio[3]=SCK
// Runtime mode: ui_in[0]=CPOL, ui_in[1]=CPHA
module spi_slave (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in_sync,
    input  wire [3:0] uio_in_sync,
    input  wire       tx_bit_out,
    output wire [3:0] uio_out,
    output wire [3:0] uio_oe,
    output wire       tx_shift_en,
    output wire       rx_shift_en,
    output wire       rx_sample_bit
);
    reg prev_sck;
    reg lead_seen;

    wire cpol = ui_in_sync[0];
    wire cpha = ui_in_sync[1];
    wire csn  = uio_in_sync[0];
    wire mosi = uio_in_sync[1];
    wire sck  = uio_in_sync[3];

    wire sck_rise = ~csn &  sck & ~prev_sck;
    wire sck_fall = ~csn & ~sck &  prev_sck;

    wire lead_edge  = cpol ? sck_fall : sck_rise;
    wire trail_edge = cpol ? sck_rise : sck_fall;

    assign rx_sample_bit = mosi;
    assign rx_shift_en   = cpha ? trail_edge : lead_edge;
    assign tx_shift_en   = cpha ? (lead_edge & lead_seen) : trail_edge;

    assign uio_out[0] = 1'b0;
    assign uio_out[1] = 1'b0;
    assign uio_out[2] = tx_bit_out; // MISO (direct OBUS[14] when mapped)
    assign uio_out[3] = 1'b0;

    assign uio_oe[0] = 1'b0;
    assign uio_oe[1] = 1'b0;
    assign uio_oe[2] = ~csn;        // True tri-state MISO when CS_n == 1
    assign uio_oe[3] = 1'b0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev_sck  <= 1'b0;
            lead_seen <= 1'b0;
        end else begin
            prev_sck <= sck;
            if (csn) begin
                lead_seen <= 1'b0;
            end else if (lead_edge) begin
                lead_seen <= 1'b1;
            end
        end
    end
endmodule
