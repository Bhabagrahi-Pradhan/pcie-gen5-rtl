// =============================================================================
// tb_pcie_pl_os.v - self-checking test for pcie_pl_os_tx and pcie_pl_os_rx
//
// The generator drives the parser directly (one lane). Every symbol sent is
// also compared with the spec tables.
//
// Checks
//   1. 8b/10b (2.5 GT/s): TS1, TS2 (with PAD link/lane), EQ TS1, EIOS, SKP,
//      FTS bytes and K flags (Tables 4-6, 4-7, 4-10, 8b/10b SKP, FTS);
//      parser fields and os_ok
//   2. 5.0 GT/s EIEOS (Table 4-12)
//   3. 128b/130b at 8, 16 and 32 GT/s: TS1 (parity), TS2, 128b/130b EQ TS2, EIOS, EIEOS
//      patterns (Tables 4-13 to 4-15), SKP (Table 4-22, AAh / 99h), FTS
//      (Table 4-17), SDS (Tables 4-18 / 4-19); sync header 01b and
//      block_start on byte 0 only
//   4. back-to-back ordered sets with start held high
//   5. parser rejects: bad TS identifier, bad TS1 parity, bad EIEOS
//      pattern (os_ok = 0); unknown OS block byte and short SKP (os_bad);
//      8b/10b SKP with 1 and 5 SKP symbols
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_pl_os;

    reg clk = 0, rst = 1;
    always #2 clk = ~clk;

    // generator controls
    reg        start = 0;
    reg [2:0]  kind = 0, rate = 0;
    reg [7:0]  link_num = 0, lane_num = 0, n_fts = 0, rate_id = 0, train_ctl = 0;
    reg        link_pad = 0, lane_pad = 0, ts_eq = 0;
    reg [7:0]  eq6 = 0, eq7 = 0, eq8 = 0;
    reg [6:0]  eq9 = 0;
    reg [22:0] lfsr = 0;
    reg        after_data = 0, dpar = 0;
    wire       busy, can_start, done;
    wire [7:0] g_data;
    wire       g_k, g_v, g_bs;
    wire [1:0] g_sh;

    pcie_pl_os_tx u_tx (
        .clk(clk), .rst(rst), .start(start), .kind(kind), .rate(rate),
        .link_num(link_num), .link_pad(link_pad), .lane_num(lane_num), .lane_pad(lane_pad),
        .n_fts(n_fts), .rate_id(rate_id), .train_ctl(train_ctl), .ts_eq(ts_eq),
        .eq_sym6(eq6), .eq_sym7(eq7), .eq_sym8(eq8), .eq_sym9(eq9), .ts1b_form(2'd0),
        .skp_lfsr(lfsr), .skp_after_data(after_data), .skp_data_parity(dpar), .skp_ctl(1'b0),
        .busy(busy), .can_start(can_start), .done(done),
        .tx_data(g_data), .tx_datak(g_k), .tx_valid(g_v), .tx_block_start(g_bs),
        .tx_sync_hdr(g_sh)
    );

    // parser input: from the generator, or forced by the tb (inj = 1)
    reg        inj = 0, i_v = 0, i_k = 0, i_bs = 0;
    reg [7:0]  i_d = 0;
    reg [1:0]  i_sh = 0;
    wire       p_v  = inj ? i_v  : g_v;
    wire [7:0] p_d  = inj ? i_d  : g_data;
    wire       p_k  = inj ? i_k  : g_k;
    wire       p_bs = inj ? i_bs : g_bs;
    wire [1:0] p_sh = inj ? i_sh : g_sh;

    wire        os_valid, os_ok, os_bad, os_lpad, os_npad, os_ts_eq;
    wire [2:0]  os_kind, os_skp_len;
    wire [7:0]  os_link, os_lane, os_nfts, os_rid, os_ctl, os6, os7, os8, os9;
    wire [23:0] os_tail;

    pcie_pl_os_rx u_rx (
        .clk(clk), .rst(rst), .rate(rate),
        .rx_valid(p_v), .rx_data(p_d), .rx_datak(p_k), .rx_block_start(p_bs),
        .rx_sync_hdr(p_sh),
        .os_valid(os_valid), .os_kind(os_kind), .os_ok(os_ok), .os_bad(os_bad),
        .os_link(os_link), .os_link_pad(os_lpad), .os_lane(os_lane), .os_lane_pad(os_npad),
        .os_n_fts(os_nfts), .os_rate_id(os_rid), .os_train_ctl(os_ctl), .os_ts_eq(os_ts_eq),
        .os_sym6(os6), .os_sym7(os7), .os_sym8(os8), .os_sym9(os9),
        .os_skp_len(os_skp_len), .os_skp_tail(os_tail), .os_skp_ctl()
    );

    integer errors = 0;
    task fail(input [8*56-1:0] msg);
        begin errors = errors + 1; $display("ERROR: %0s at %0t", msg, $time); end
    endtask
    task tick; begin @(posedge clk); #1; end endtask

    // ---- capture of generated symbols ----
    reg [7:0] cap_d [0:63];
    reg       cap_k [0:63];
    reg       cap_bs [0:63];
    reg [1:0] cap_sh [0:63];
    integer   ncap = 0;
    always @(posedge clk) if (g_v) begin
        cap_d[ncap] = g_data; cap_k[ncap] = g_k; cap_bs[ncap] = g_bs; cap_sh[ncap] = g_sh;
        ncap = ncap + 1;
    end

    // ---- last parsed ordered set ----
    integer nos = 0, nbad = 0;
    always @(posedge clk) begin
        if (os_valid) nos = nos + 1;
        if (os_bad)   nbad = nbad + 1;
    end

    // send one ordered set and wait for the parser
    task send(input [2:0] kd);
        begin
            ncap = 0;
            kind = kd; start = 1; tick; start = 0;
            while (busy) tick;
            repeat (3) tick;
        end
    endtask

    // expect symbol i
    task exp_sym(input integer i, input [7:0] d, input k);
        begin
            if (cap_d[i] !== d || cap_k[i] !== k) begin
                fail("symbol mismatch");
                $display("  symbol %0d got %h/%b exp %h/%b", i, cap_d[i], cap_k[i], d, k);
            end
        end
    endtask

    task exp_len(input integer n);
        begin if (ncap != n) begin fail("ordered set length"); $display("  got %0d exp %0d", ncap, n); end end
    endtask

    task exp_os(input [2:0] kd, input ok);
        begin
            if (os_kind !== kd || os_ok !== ok) begin
                fail("parser kind / ok");
                $display("  got kind %0d ok %b exp %0d %b", os_kind, os_ok, kd, ok);
            end
        end
    endtask

    // check the 128b/130b block framing of the captured set
    task exp_block;
        integer i;
        begin
            if (cap_bs[0] !== 1'b1 || cap_sh[0] !== `PCIE_SH_OS) fail("block_start / sync header on byte 0");
            for (i = 1; i < ncap; i = i + 1)
                if (cap_bs[i] !== 1'b0) fail("block_start after byte 0");
        end
    endtask

    // drive raw symbols into the parser
    task raw(input [7:0] d, input k, input bs, input [1:0] sh);
        begin i_v = 1; i_d = d; i_k = k; i_bs = bs; i_sh = sh; tick; i_v = 0; i_bs = 0; end
    endtask

    integer i, n0, r;
    reg [7:0] e;
    initial begin
        repeat (3) tick;
        rst = 0; tick;

        // =============== 1. 8b/10b at 2.5 GT/s ===============
        rate = `PCIE_RATE_2G5;
        link_num = 8'd3; lane_num = 8'd1; n_fts = 8'd40; rate_id = 8'h3E; train_ctl = 8'h00;
        n0 = nos;
        send(`PCIE_OS_TS1);
        exp_len(16);
        exp_sym(0, `PCIE_K_COM, 1); exp_sym(1, 8'd3, 0); exp_sym(2, 8'd1, 0); exp_sym(3, 8'd40, 0);
        exp_sym(4, 8'h3E, 0); exp_sym(5, 8'h00, 0);
        for (i = 6; i < 16; i = i + 1) exp_sym(i, `PCIE_D_TS1, 0);
        if (nos != n0 + 1) fail("TS1 not parsed once");
        exp_os(`PCIE_OS_TS1, 1);
        if (os_link != 3 || os_lane != 1 || os_nfts != 40 || os_rid != 8'h3E || os_lpad || os_npad || os_ts_eq)
            fail("TS1 fields");

        link_pad = 1; lane_pad = 1; train_ctl = 8'h01;
        send(`PCIE_OS_TS2);
        exp_sym(1, `PCIE_K_PAD, 1); exp_sym(2, `PCIE_K_PAD, 1);
        for (i = 6; i < 16; i = i + 1) exp_sym(i, `PCIE_D_TS2, 0);
        exp_os(`PCIE_OS_TS2, 1);
        if (!os_lpad || !os_npad || os_ctl != 8'h01) fail("TS2 PAD / training control");
        link_pad = 0; lane_pad = 0; train_ctl = 0;

        ts_eq = 1; eq6 = 8'hA5;                  // EQ TS1: preset 4, hint 5, bit 7
        send(`PCIE_OS_TS1);
        exp_sym(6, 8'hA5, 0); exp_sym(7, `PCIE_D_TS1, 0);
        exp_os(`PCIE_OS_TS1, 1);
        if (!os_ts_eq || os6 != 8'hA5) fail("EQ TS1 fields");
        ts_eq = 0;

        send(`PCIE_OS_EIOS);
        exp_len(4);
        exp_sym(0, `PCIE_K_COM, 1); exp_sym(1, `PCIE_K_IDL, 1); exp_sym(2, `PCIE_K_IDL, 1); exp_sym(3, `PCIE_K_IDL, 1);
        exp_os(`PCIE_OS_EIOS, 1);

        send(`PCIE_OS_FTS);
        exp_len(4);
        exp_sym(0, `PCIE_K_COM, 1); for (i = 1; i < 4; i = i + 1) exp_sym(i, `PCIE_K_FTS, 1);
        exp_os(`PCIE_OS_FTS, 1);

        n0 = nos;
        send(`PCIE_OS_SKP);
        exp_len(4);
        exp_sym(0, `PCIE_K_COM, 1); for (i = 1; i < 4; i = i + 1) exp_sym(i, `PCIE_K_SKP, 1);
        // an 8b/10b SKP is reported at the next symbol
        send(`PCIE_OS_EIOS);
        if (nos != n0 + 2) fail("SKP + EIOS not both parsed");

        // =============== 2. EIEOS at 5.0 GT/s ===============
        rate = `PCIE_RATE_5G;
        send(`PCIE_OS_EIEOS);
        exp_len(16);
        exp_sym(0, `PCIE_K_COM, 1);
        for (i = 1; i < 15; i = i + 1) exp_sym(i, `PCIE_K_EIE, 1);
        exp_sym(15, `PCIE_D_TS1, 0);
        exp_os(`PCIE_OS_EIEOS, 1);

        // =============== 3. 128b/130b ===============
        for (r = 2; r <= 4; r = r + 1) begin
            rate = r;
            link_num = 8'd0; lane_num = 8'd0; n_fts = 8'd80; rate_id = 8'h3E; train_ctl = 8'h00;
            eq6 = 8'h21; eq7 = 8'h0A; eq8 = 8'h30; eq9 = 7'h05;
            send(`PCIE_OS_TS1);
            exp_len(16); exp_block;
            exp_sym(0, `PCIE_OS128_TS1, 0); exp_sym(3, 8'd80, 0);
            exp_sym(6, 8'h21, 0); exp_sym(7, 8'h0A, 0); exp_sym(8, 8'h30, 0);
            exp_sym(9, {^{8'h21, 8'h0A, 8'h30, 7'h05}, 7'h05}, 0);
            for (i = 10; i < 16; i = i + 1) exp_sym(i, `PCIE_D_TS1, 0);
            exp_os(`PCIE_OS_TS1, 1);
            if (os6 != 8'h21 || os7 != 8'h0A || os8 != 8'h30 || os9[6:0] != 7'h05) fail("128b TS1 EQ fields");

            link_pad = 1;
            send(`PCIE_OS_TS2);
            exp_block;
            exp_sym(0, `PCIE_OS128_TS2, 0); exp_sym(1, `PCIE_OS128_PAD, 0);
            for (i = 7; i < 16; i = i + 1) exp_sym(i, `PCIE_D_TS2, 0);
            exp_os(`PCIE_OS_TS2, 1);
            if (!os_lpad) fail("128b TS2 PAD link");
            link_pad = 0;

            ts_eq = 1; eq7 = 8'hB0;                  // 128b/130b EQ TS2: preset 6 in symbol 7
            send(`PCIE_OS_TS2);
            exp_sym(7, 8'hB0, 0);
            for (i = 8; i < 16; i = i + 1) exp_sym(i, `PCIE_D_TS2, 0);
            exp_os(`PCIE_OS_TS2, 1);
            if (!os_ts_eq || os7 != 8'hB0) fail("128b EQ TS2 fields");
            ts_eq = 0;

            send(`PCIE_OS_EIOS);
            exp_len(16); exp_block;
            for (i = 0; i < 16; i = i + 1) exp_sym(i, 8'h66, 0);
            exp_os(`PCIE_OS_EIOS, 1);

            send(`PCIE_OS_EIEOS);
            exp_len(16); exp_block;
            for (i = 0; i < 16; i = i + 1) begin
                e = (r == 2) ? ((i % 2) ? 8'hFF : 8'h00) :
                    (r == 3) ? (((i / 2) % 2) ? 8'hFF : 8'h00) :
                               (((i / 4) % 2) ? 8'hFF : 8'h00);
                exp_sym(i, e, 0);
            end
            exp_os(`PCIE_OS_EIEOS, 1);

            lfsr = 23'h5A_1234; after_data = 0;
            send(`PCIE_OS_SKP);
            exp_len(16); exp_block;
            for (i = 0; i < 12; i = i + 1) exp_sym(i, (r == 4) ? 8'h99 : 8'hAA, 0);
            exp_sym(12, 8'hE1, 0);
            exp_sym(13, {~lfsr[22], lfsr[22:16]}, 0);
            exp_sym(14, lfsr[15:8], 0); exp_sym(15, lfsr[7:0], 0);
            exp_os(`PCIE_OS_SKP, 1);
            if (os_tail != {~lfsr[22], lfsr[22:16], lfsr[15:0]}) fail("SKP LFSR bytes");
            after_data = 1; dpar = 1; lfsr = 23'h00_00FF;
            send(`PCIE_OS_SKP);
            exp_sym(13, 8'h80, 0);
            after_data = 0; dpar = 0;

            send(`PCIE_OS_FTS);
            exp_len(16); exp_block;
            exp_sym(0, 8'h55, 0); exp_sym(1, 8'h47, 0); exp_sym(2, 8'h4E, 0); exp_sym(3, 8'hC7, 0);
            exp_sym(4, 8'hCC, 0); exp_sym(5, 8'hC6, 0); exp_sym(6, 8'hC9, 0); exp_sym(7, 8'h25, 0);
            exp_sym(8, 8'h6E, 0); exp_sym(9, 8'hEC, 0); exp_sym(10, 8'h88, 0); exp_sym(11, 8'h7F, 0);
            exp_sym(12, 8'h80, 0); exp_sym(13, 8'h8D, 0); exp_sym(14, 8'h8B, 0); exp_sym(15, 8'h8E, 0);
            exp_os(`PCIE_OS_FTS, 1);

            send(`PCIE_OS_SDS);
            exp_len(16); exp_block;
            exp_sym(0, 8'hE1, 0);
            for (i = 1; i < 16; i = i + 1) exp_sym(i, (r == 4) ? 8'h87 : 8'h55, 0);
            exp_os(`PCIE_OS_SDS, 1);
        end

        // =============== 4. back to back ===============
        rate = `PCIE_RATE_8G;
        n0 = nos; ncap = 0;
        kind = `PCIE_OS_TS1; start = 1;
        repeat (3) begin tick; while (!can_start) tick; end
        // start is taken on the clocks where can_start was high; drop it
        // as the third set starts
        start = 0;
        while (busy) tick;
        repeat (3) tick;
        if (ncap % 16 != 0 || ncap < 48) fail("back-to-back sets not contiguous");
        for (i = 0; i < ncap; i = i + 1)
            if ((i % 16 == 0) != cap_bs[i]) fail("back-to-back block_start");
        if (nos - n0 != ncap / 16) fail("back-to-back sets not all parsed");

        // =============== 5. parser rejects ===============
        inj = 1;
        // 8b/10b TS1 with a wrong identifier in symbol 12
        rate = `PCIE_RATE_2G5;
        raw(`PCIE_K_COM, 1, 0, 0);
        for (i = 1; i < 16; i = i + 1) raw((i == 12) ? 8'h4B : (i < 6 ? 8'd0 : `PCIE_D_TS1), 0, 0, 0);
        tick; exp_os(`PCIE_OS_TS1, 0);
        // SKP with 1 and with 5 SKP symbols
        n0 = nos;
        raw(`PCIE_K_COM, 1, 0, 0); raw(`PCIE_K_SKP, 1, 0, 0); raw(`PCIE_D_TS1, 0, 0, 0);
        tick;
        if (nos != n0 + 1 || os_kind != `PCIE_OS_SKP || os_skp_len != 1) fail("1-SKP ordered set");
        raw(`PCIE_K_COM, 1, 0, 0); for (i = 0; i < 5; i = i + 1) raw(`PCIE_K_SKP, 1, 0, 0);
        tick;
        if (nos != n0 + 2 || os_skp_len != 5) fail("5-SKP ordered set");
        // 128b/130b TS1 with a bad parity bit
        rate = `PCIE_RATE_8G;
        raw(8'h1E, 0, 1, `PCIE_SH_OS);
        for (i = 1; i < 16; i = i + 1) raw((i == 9) ? 8'h80 : (i < 9 ? 8'h00 : `PCIE_D_TS1), 0, 0, 0);
        tick; exp_os(`PCIE_OS_TS1, 0);
        // EIEOS with a wrong pattern byte
        raw(8'h00, 0, 1, `PCIE_SH_OS);
        for (i = 1; i < 16; i = i + 1) raw((i == 7) ? 8'h00 : ((i % 2) ? 8'hFF : 8'h00), 0, 0, 0);
        tick; exp_os(`PCIE_OS_EIEOS, 0);
        // unknown ordered set block
        n0 = nbad;
        raw(8'h3C, 0, 1, `PCIE_SH_OS);
        tick;
        if (nbad != n0 + 1) fail("unknown OS block not flagged");
        // SKP with SKP_END at a wrong place (symbol 5)
        n0 = nos;
        raw(8'hAA, 0, 1, `PCIE_SH_OS);
        for (i = 1; i < 5; i = i + 1) raw(8'hAA, 0, 0, 0);
        raw(8'hE1, 0, 0, 0); raw(8'h11, 0, 0, 0); raw(8'h22, 0, 0, 0); raw(8'h33, 0, 0, 0);
        tick;
        if (nos != n0 + 1) fail("misplaced SKP_END not reported");
        else exp_os(`PCIE_OS_SKP, 0);
        // 8-symbol SKP (N = 1) is legal on receive
        raw(8'hAA, 0, 1, `PCIE_SH_OS);
        for (i = 1; i < 4; i = i + 1) raw(8'hAA, 0, 0, 0);
        raw(8'hE1, 0, 0, 0); raw(8'h11, 0, 0, 0); raw(8'h22, 0, 0, 0); raw(8'h33, 0, 0, 0);
        tick;
        exp_os(`PCIE_OS_SKP, 1);
        if (os_tail != 24'h112233) fail("8-symbol SKP tail");
        // a Data Block is ignored
        n0 = nos;
        raw(8'h1E, 0, 1, `PCIE_SH_DATA);
        for (i = 1; i < 16; i = i + 1) raw(8'h4A, 0, 0, 0);
        tick;
        if (nos != n0) fail("data block parsed as an ordered set");
        inj = 0;

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #200000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule
`default_nettype wire
