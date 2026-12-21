// =============================================================================
// pcie_fl_fec_dec.v - Gen6 Flit FEC decoder: correct one byte per ECC group
//
//   flit[2047:0] ─► 3 x (syndromes, log table, column) ─► data[1999:0] corrected
//                                                        err_single / err_unc / synd
//
// What it does (spec 6.1 4.2.3.4.4, Figure 4-40, Appendix J.4 / J.5)
//   * Splits the flit into the three groups as the encoder does, with the
//     received ECC bytes as B84 (check) and B85 (parity).
//   * Synd_Parity = parity of B0..B83 XOR B85, Synd_Check = check of
//     B0..B83 XOR B84.
//       both 0            no error
//       only parity != 0  error in B85 (nothing to correct in the data)
//       only check != 0   error in B84
//       both != 0         column = 84 - ((log(check) - log(parity)) mod 255);
//                         a column >= 84 (9-bit wrap) is an uncorrectable
//                         error, else B[column] ^= Synd_Parity
//   * data = corrected flit bytes 0..249 (the CRC bytes are corrected too).
//     More than one bad byte in a group can be "corrected" wrongly; the CRC
//     check after this block decides whether the flit is valid.
//   * err_single[n] / err_unc[n] per group n; synd[16*n +: 16] =
//     {Synd_Check, Synd_Parity} of group n (for the Flit Logging registers).
//
// Simplifications / limits
//   * Combinational (D8).
// =============================================================================
`default_nettype none

module pcie_fl_fec_dec (
    input  wire [2047:0] flit,
    output reg  [1999:0] data,
    output reg  [2:0]    err_single,
    output reg  [2:0]    err_unc,
    output reg  [47:0]   synd
);

`include "pcie_fl_tab.vh"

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

    reg [671:0] g [0:2];
    reg [7:0]   rc [0:2], rp [0:2];
    reg [15:0]  e;
    reg [7:0]   sc, sp, lc, lp, diff;
    reg [8:0]   col;
    integer     n, i;

    always @(*) begin
        for (n = 0; n < 3; n = n + 1) begin
            g[n] = 672'd0;
            for (i = 0; i < 83; i = i + 1)
                g[n][8*i +: 8] = flit[8*(3*i + n) +: 8];
        end
        g[0][8*83 +: 8] = flit[8*249 +: 8];
        rc[0] = flit[8*252 +: 8]; rp[0] = flit[8*255 +: 8];
        rc[1] = flit[8*250 +: 8]; rp[1] = flit[8*253 +: 8];
        rc[2] = flit[8*251 +: 8]; rp[2] = flit[8*254 +: 8];

        data = flit[1999:0];
        err_single = 3'b000; err_unc = 3'b000; synd = 48'd0;
        for (n = 0; n < 3; n = n + 1) begin
            e  = grp_enc(g[n]);
            sc = e[7:0]  ^ rc[n];
            sp = e[15:8] ^ rp[n];
            synd[16*n +: 16] = {sc, sp};
            if (sc != 8'd0 || sp != 8'd0) begin
                if (sc == 8'd0 || sp == 8'd0)
                    err_single[n] = 1'b1;          // ECC byte itself
                else begin
                    lc = fl_log(sc); lp = fl_log(sp);
                    diff = (lc >= lp) ? lc - lp : 8'd255 - lp + lc;
                    col  = 9'd84 - {1'b0, diff};
                    if (col >= 9'd84)
                        err_unc[n] = 1'b1;
                    else begin
                        // groups 1 and 2: column 83 is the 00h pad byte, which
                        // is not in the flit (single error as in Appendix J,
                        // nothing to correct; the CRC decides)
                        err_single[n] = 1'b1;
                        if (3*col + n < 250)
                            data[8*(3*col + n) +: 8] = data[8*(3*col + n) +: 8] ^ sp;
                    end
                end
            end
        end
    end

endmodule

`default_nettype wire
