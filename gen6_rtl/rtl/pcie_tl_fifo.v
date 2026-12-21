// =============================================================================
// pcie_tl_fifo.v - synchronous FIFO for {last, DW} TLP words
// =============================================================================
`default_nettype none

module pcie_tl_fifo #(
    parameter integer W  = 33,
    parameter integer AW = 10            // depth = 2**AW
) (
    input  wire         clk,
    input  wire         rst,
    input  wire         in_valid,
    input  wire [W-1:0] in_data,
    output wire         in_ready,
    output wire         out_valid,
    output wire [W-1:0] out_data,
    input  wire         out_ready,
    output reg          overflow          // sticky: in_valid while full
);
    reg [W-1:0] mem [0:(1<<AW)-1];
    reg [AW:0]  wp, rp;

    wire full  = (wp[AW] != rp[AW]) && (wp[AW-1:0] == rp[AW-1:0]);
    wire empty = (wp == rp);

    assign in_ready  = !full;
    assign out_valid = !empty;
    assign out_data  = mem[rp[AW-1:0]];

    always @(posedge clk) begin
        if (rst) begin
            wp <= 0;
            rp <= 0;
            overflow <= 1'b0;
        end else begin
            if (in_valid && !full) begin
                mem[wp[AW-1:0]] <= in_data;
                wp <= wp + 1'b1;
            end
            if (in_valid && full)
                overflow <= 1'b1;
            if (out_ready && !empty)
                rp <= rp + 1'b1;
        end
    end
endmodule

`default_nettype wire
