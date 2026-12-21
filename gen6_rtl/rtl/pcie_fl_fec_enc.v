// =============================================================================
// pcie_fl_fec_enc.v - Gen6 Flit FEC encoder: 6 ECC bytes over flit bytes 0..249
//
//   data[1999:0] (flit bytes 0..249) ─► 3 x (84 B -> check + parity) ─► ecc[47:0]
//
// What it does (spec 6.0 / 6.1 4.2.3.4.4, Appendix J.2 / J.3)
//   * Three interleaved groups: flit byte i (i < 250) is group i % 3, offset
//     i / 3. Groups 1 and 2 have only 83 bytes; their byte 83 is 00h.
//   * Per group, over GF(2^8) with x^8+x^4+x^3+x^2+1: check byte
//     B84 = sum of Bi * a^(84-i) (bit b of Bi weighs a^(84-i+b)) and parity
//     byte B85 = XOR of B0..B83.
//   * ecc[8*k +: 8] = flit byte 250 + k: ECC1[0], ECC2[0], ECC0[0] (check
//     bytes of groups 1, 2, 0), ECC1[1], ECC2[1], ECC0[1] (parity bytes).
//
// Simplifications / limits
//   * Combinational (D8).
// =============================================================================
`default_nettype none

module pcie_fl_fec_enc (
    input  wire [1999:0] data,
    output wire [47:0]   ecc
);

`include "pcie_fl_tab.vh"

    // {parity, check} of one 84-byte group (byte 0 in [7:0])
    function [15:0] grp_enc;
        input [671:0] g;
        integer i, b;
        reg [7:0] c, p;
        begin
            c = 8'd0; p = 8'd0;
            for (i = 0; i < 84; i = i + 1) begin
                p = p ^ g[8*i +: 8];
                for (b = 0; b < 8; b = b + 1)
                    if (g[8*i + b]) c = c ^ fl_alpha(84 - i + b);
            end
            grp_enc = {p, c};
        end
    endfunction

    reg [671:0] g0, g1, g2;
    integer i;
    always @(*) begin
        g0 = 672'd0; g1 = 672'd0; g2 = 672'd0;
        for (i = 0; i < 83; i = i + 1) begin
            g0[8*i +: 8] = data[8*(3*i)     +: 8];
            g1[8*i +: 8] = data[8*(3*i + 1) +: 8];
            g2[8*i +: 8] = data[8*(3*i + 2) +: 8];
        end
        g0[8*83 +: 8] = data[8*249 +: 8];
    end

    wire [15:0] e0 = grp_enc(g0);
    wire [15:0] e1 = grp_enc(g1);
    wire [15:0] e2 = grp_enc(g2);

    assign ecc = {e0[15:8], e2[15:8], e1[15:8], e0[7:0], e2[7:0], e1[7:0]};

endmodule

`default_nettype wire
