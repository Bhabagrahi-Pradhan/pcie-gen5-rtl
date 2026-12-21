// =============================================================================
// pcie_tl_ep_ram.v - single-port RAM, 32-bit words, byte enables,
// registered read (1 clock latency). Byte k of a word = bits [8k+7:8k].
// =============================================================================
`default_nettype none

module pcie_tl_ep_ram #(
    parameter integer AW = 10            // word address bits (size = 4 * 2**AW bytes)
) (
    input  wire          clk,
    input  wire [AW-1:0] addr,
    input  wire          we,
    input  wire [3:0]    be,
    input  wire [31:0]   wdata,
    input  wire          re,
    output reg  [31:0]   rdata
);
    reg [31:0] mem [0:(1<<AW)-1];

    integer i;
    initial begin
        for (i = 0; i < (1<<AW); i = i + 1)
            mem[i] = 32'h0;
        rdata = 32'h0;
    end

    always @(posedge clk) begin
        if (we) begin
            if (be[0]) mem[addr][7:0]   <= wdata[7:0];
            if (be[1]) mem[addr][15:8]  <= wdata[15:8];
            if (be[2]) mem[addr][23:16] <= wdata[23:16];
            if (be[3]) mem[addr][31:24] <= wdata[31:24];
        end
        if (re)
            rdata <= mem[addr];
    end
endmodule

`default_nettype wire
