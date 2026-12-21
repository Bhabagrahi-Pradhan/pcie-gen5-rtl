// =============================================================================
// tb_pcie_fl_crc_fec.v - self-checking test for pcie_fl_crc, pcie_fl_fec_enc
//                        and pcie_fl_fec_dec (Gen6 step G5)
//
// Vectors come from scripts/gen_flit_vectors.py, whose CRC matches the
// generator matrix of spec 6.0 Appendix K and whose FEC follows Appendix J.
//   1. every vector: CRC of bytes 0..241 = bytes 242..249, FEC of bytes
//      0..249 = bytes 250..255 (all-0s, all-1s and random flits)
//   2. clean flit through the decoder: no error, data unchanged
//   3. one bad byte in each ECC group: all three corrected, CRC passes
//   4. two bad bytes in one group: the CRC result after correction matches
//      the model (the flit must not be accepted as valid)
//   5. sweep: every one of the 256 byte positions of a flit corrupted in
//      turn: corrected, the right group flagged, CRC passes
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_pcie_fl_crc_fec;

`include "vectors/pcie_fl_vectors.vh"

    reg  [2047:0] flit;
    wire [63:0]   crc;
    wire [47:0]   ecc;
    wire [1999:0] dec;
    wire [2:0]    e_s, e_u;
    wire [47:0]   synd;
    wire [63:0]   crc_d;

    pcie_fl_crc     u_crc  (.data(flit[1935:0]), .crc(crc));
    pcie_fl_fec_enc u_enc  (.data(flit[1999:0]), .ecc(ecc));
    pcie_fl_fec_dec u_dec  (.flit(flit), .data(dec), .err_single(e_s), .err_unc(e_u), .synd(synd));
    pcie_fl_crc     u_crc2 (.data(dec[1935:0]), .crc(crc_d));
    wire crc_ok = (crc_d == dec[1999:1936]);

    integer errs = 0, v, p, k1 = 0, k2 = 0;
    reg [7:0] m;

    task fail;
        input [8*60-1:0] msg;
        begin
            errs = errs + 1;
            if (errs < 20) $display("ERROR: %0s (vector %0d, pos %0d)", msg, v, p);
        end
    endtask

    initial begin
        p = -1;
        for (v = 0; v < N_VEC; v = v + 1) begin
            // 1 + 2
            flit = vec_flit[v]; #1;
            if (crc !== flit[2047-48-:64]) fail("CRC bytes");
            if (ecc !== flit[2047:2000])   fail("ECC bytes");
            if (e_s !== 3'b000 || e_u !== 3'b000 || synd !== 48'd0) fail("clean flit flagged");
            if (dec !== flit[1999:0] || !crc_ok) fail("clean flit changed");
            // 3 + 4
            flit = vec_bad[v]; #1;
            if (vec_kind[v] == 1) begin
                k1 = k1 + 1;
                if (e_u !== 3'b000) fail("correctable flagged uncorrectable");
                if (dec !== vec_flit[v][1999:0] || !crc_ok) fail("not corrected");
            end else if (vec_kind[v] == 2) begin
                k2 = k2 + 1;
                if (crc_ok !== (vec_ok[v] != 0)) fail("CRC result after double error");
                if (crc_ok) fail("double error accepted");
            end
        end
        // 5
        v = 2;
        for (p = 0; p < 256; p = p + 1) begin
            m = 8'h01 << (p % 8);
            if (p % 3 == 1) m = 8'hA5;
            flit = vec_flit[v];
            flit[8*p +: 8] = flit[8*p +: 8] ^ m;
            #1;
            if (dec !== vec_flit[v][1999:0] || !crc_ok) fail("sweep: not corrected");
            if (e_u !== 3'b000) fail("sweep: uncorrectable");
            if (e_s !== (3'b001 << ((p < 250) ? p % 3 : (p - 249) % 3))) fail("sweep: wrong group");
        end
        $display("vectors %0d (single-byte cases %0d, double-byte cases %0d), sweep 256 positions",
                 N_VEC, k1, k2);
        if (errs == 0) $display("TB PASSED");
        else           $display("TB FAILED: %0d errors", errs);
        $finish;
    end

endmodule

`default_nettype wire
