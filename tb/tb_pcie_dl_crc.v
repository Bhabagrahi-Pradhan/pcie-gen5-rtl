// =============================================================================
// tb_pcie_dl_crc.v - self-checking test of pcie_dl_crc16 and pcie_dl_crc32
//
// Vectors come from scripts/gen_crc_vectors.py (spec-literal reference,
// cross-checked against zlib CRC-32 and a reflected CRC-16).
//   * DLLP CRC: 16 DLLPs (Ack, Nak, InitFC, UpdateFC, PM, Feature, random)
//   * LCRC: 16 TLPs with sequence numbers, each fed two ways:
//       a) seq as a 2-byte group, then one DW per clock (DL TX alignment)
//       b) the same bytes repacked into 4-byte groups with a 2-byte tail
//       c) the same bytes in 3-byte groups (in_nbytes = 3)
//       d) the same bytes one byte per clock (in_nbytes = 1)
//     and checked on crc_field_next (last clock) and crc_field (one later)
//   * maximum-size TLP: 4-DW header + 1024 DW payload + ECRC (1029 DW)
//   * back-to-back: packet B's in_init on the clock right after A's last
//     group; A's field must still be on crc_field during that clock
//   * single-bit errors: every single bit flipped in a CfgRd0 (seq + TLP)
//     and in an Ack DLLP must change the CRC field
// Prints "TB PASSED" or "TB FAILED: n errors".
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_pcie_dl_crc;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    integer errors = 0;

    // ---- CRC16 ----
    reg  [31:0] dllp;
    wire [15:0] crc16;
    pcie_dl_crc16 u_crc16 (.dllp(dllp), .crc_field(crc16));

    task check16;
        input [31:0] d;
        input [15:0] exp;
        begin
            dllp = d; #1;
            if (crc16 !== exp) begin
                errors = errors + 1;
                $display("ERROR crc16 dllp=%h got %h expected %h", d, crc16, exp);
            end
        end
    endtask

    // ---- CRC32 ----
    reg         v = 0, init = 0;
    reg  [31:0] din = 0;
    reg  [2:0]  nb = 0;
    wire [31:0] lcrc, lcrc_next;
    pcie_dl_crc32 u_crc32 (
        .clk(clk), .rst(rst), .in_valid(v), .in_init(init), .in_data(din),
        .in_nbytes(nb), .crc_field(lcrc), .crc_field_next(lcrc_next)
    );

    reg [31:0] tlp  [0:1031];
    reg [31:0] tlp2 [0:63];
    reg [7:0]  bytes [0:4131];
    integer    n, i, k, nbytes;

    task feed;
        input        first;
        input [31:0] d;
        input [2:0]  cnt;
        input        last;
        input [31:0] exp;
        input integer mode;
        begin
            v = 1; init = first; din = d; nb = cnt; #1;
            if (last && lcrc_next !== exp) begin
                errors = errors + 1;
                $display("ERROR lcrc mode %0d crc_field_next %h expected %h", mode, lcrc_next, exp);
            end
            @(posedge clk); #1;
            v = 0; init = 0;
            if (last && lcrc !== exp) begin
                errors = errors + 1;
                $display("ERROR lcrc mode %0d crc_field %h expected %h", mode, lcrc, exp);
            end
        end
    endtask

    task check32;
        input [11:0] seq;
        input integer ndw;
        input [31:0] exp;
        begin
            // a) 2-byte seq group, then DWs
            feed(1'b1, {4'b0000, seq, 16'h0}, 3'd2, 1'b0, exp, 0);
            for (i = 0; i < ndw; i = i + 1)
                feed(1'b0, tlp[i], 3'd4, i == ndw - 1, exp, 0);
            // b) same bytes repacked into 4-byte groups, 2-byte tail
            nbytes = 2 + 4 * ndw;
            bytes[0] = {4'b0000, seq[11:8]};
            bytes[1] = seq[7:0];
            for (i = 0; i < ndw; i = i + 1) begin
                bytes[2 + 4*i] = tlp[i][31:24];
                bytes[3 + 4*i] = tlp[i][23:16];
                bytes[4 + 4*i] = tlp[i][15:8];
                bytes[5 + 4*i] = tlp[i][7:0];
            end
            for (k = 0; k < nbytes; k = k + 4)
                feed(k == 0,
                     {bytes[k], (k+1 < nbytes) ? bytes[k+1] : 8'h0,
                      (k+2 < nbytes) ? bytes[k+2] : 8'h0, (k+3 < nbytes) ? bytes[k+3] : 8'h0},
                     (nbytes - k >= 4) ? 3'd4 : (nbytes - k),
                     k + 4 >= nbytes, exp, 1);
            // c) 3-byte groups
            for (k = 0; k < nbytes; k = k + 3)
                feed(k == 0,
                     {bytes[k], (k+1 < nbytes) ? bytes[k+1] : 8'h0,
                      (k+2 < nbytes) ? bytes[k+2] : 8'h0, 8'h0},
                     (nbytes - k >= 3) ? 3'd3 : (nbytes - k),
                     k + 3 >= nbytes, exp, 2);
            // d) one byte per clock
            for (k = 0; k < nbytes; k = k + 1)
                feed(k == 0, {bytes[k], 24'h0}, 3'd1, k + 1 >= nbytes, exp, 3);
        end
    endtask

    // back-to-back: A (tlp) then B (tlp2), in_valid never drops
    task check_b2b;
        input [11:0] sa;
        input integer na;
        input [31:0] ea;
        input [11:0] sb;
        input integer nb2;
        input [31:0] eb;
        begin
            v = 1; init = 1; din = {4'b0000, sa, 16'h0}; nb = 3'd2;
            @(posedge clk); #1; init = 0;
            for (i = 0; i < na; i = i + 1) begin
                din = tlp[i]; nb = 3'd4; #1;
                if (i == na - 1 && lcrc_next !== ea) begin
                    errors = errors + 1;
                    $display("ERROR b2b A crc_field_next %h expected %h", lcrc_next, ea);
                end
                @(posedge clk); #1;
            end
            // B's first group with in_init: crc_field still shows A
            init = 1; din = {4'b0000, sb, 16'h0}; nb = 3'd2; #1;
            if (lcrc !== ea) begin
                errors = errors + 1;
                $display("ERROR b2b A crc_field %h expected %h", lcrc, ea);
            end
            @(posedge clk); #1; init = 0;
            for (i = 0; i < nb2; i = i + 1) begin
                din = tlp2[i]; nb = 3'd4; #1;
                if (i == nb2 - 1 && lcrc_next !== eb) begin
                    errors = errors + 1;
                    $display("ERROR b2b B crc_field_next %h expected %h", lcrc_next, eb);
                end
                @(posedge clk); #1;
            end
            v = 0;
            if (lcrc !== eb) begin
                errors = errors + 1;
                $display("ERROR b2b B crc_field %h expected %h", lcrc, eb);
            end
        end
    endtask

    // flip each bit of seq + TLP once: the LCRC must differ from exp
    integer fb, nflip;
    task check_flips;
        input [11:0] seq;
        input integer ndw;
        input [31:0] exp;
        reg   [31:0] d;
        begin
            nflip = 0;
            for (fb = 0; fb < 16 + 32 * ndw; fb = fb + 1) begin
                d = {4'b0000, seq, 16'h0};
                if (fb < 16) d[31 - fb] = ~d[31 - fb];
                v = 1; init = 1; din = d; nb = 3'd2;
                @(posedge clk); #1; init = 0;
                for (i = 0; i < ndw; i = i + 1) begin
                    d = tlp[i];
                    if (fb >= 16 + 32 * i && fb < 16 + 32 * (i + 1))
                        d[31 - (fb - 16 - 32 * i)] = ~d[31 - (fb - 16 - 32 * i)];
                    din = d; nb = 3'd4; #1;
                    if (i == ndw - 1 && lcrc_next === exp) begin
                        errors = errors + 1;
                        $display("ERROR flip of bit %0d not detected", fb);
                    end
                    @(posedge clk); #1;
                end
                v = 0;
                nflip = nflip + 1;
            end
            if (nflip != 16 + 32 * ndw) errors = errors + 1;
        end
    endtask

    task check_flips16;
        input [31:0] d;
        input [15:0] exp;
        begin
            for (fb = 0; fb < 32; fb = fb + 1) begin
                dllp = d ^ (32'h1 << fb); #1;
                if (crc16 === exp) begin
                    errors = errors + 1;
                    $display("ERROR crc16 flip of bit %0d not detected", fb);
                end
            end
        end
    endtask

    initial begin
        repeat (2) @(posedge clk); #1;
        rst = 0;
`include "vectors/pcie_dl_crc_vectors.vh"
        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end
endmodule

`default_nettype wire
