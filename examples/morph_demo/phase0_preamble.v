// MorphFabric Example 4A: Phase-Morphing Demo — Phase 0 Preamble (Context 0)
// Drives continuous uio_oe[1:0] = 2'b11, toggles preamble on uio_out[0],
// sets phase marker uio_out[1] = 0, and triggers morph_req -> Context 1
// (either after 8 toggles or immediately on ui_in[0] for dma_busy deferral test).
module phase0_preamble (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in_sync,
    input  wire       pret0_hit,
    output wire       uo_out0,
    output wire       uo_out1,
    output wire [3:0] uio_out,
    output wire [3:0] uio_oe,
    output wire       morph_req
);
    reg [2:0] cnt;

    assign uio_out[0] = cnt[0];     // Preamble toggle 0,1,0,1,...
    assign uio_out[1] = 1'b0;       // Phase 0 indicator
    assign uio_out[2] = 1'b0;
    assign uio_out[3] = 1'b0;
    assign uio_oe     = 4'b0011;    // Keep uio_oe[1:0] continuously high
    assign uo_out0    = cnt[0];     // Mirror preserved l1_q[0] externally
    assign uo_out1    = 1'b0;       // Phase 0 indicator
    assign morph_req  = ui_in_sync[0] | (cnt == 3'd7);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt <= 3'd0;
        end else if (pret0_hit) begin
            cnt <= cnt + 3'd1;
        end
    end
endmodule
