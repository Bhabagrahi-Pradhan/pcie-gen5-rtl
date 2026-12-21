// =============================================================================
// tb_pcie_fl_tx.v - self-checking test for pcie_fl_tx (Gen6 step G6)
//
// One unit per link width (x1, x4, x8, x16). Each unit sends random Flit
// Mode TLPs (MRd/MWr 32b and 64b, CplD, Cpl, with OHC and trailers) and
// checks every flit that comes out, decoded independently of the RTL:
//   * words: fo_sof only on word 0, no gap inside a flit, and no gap between
//     flits after the first one (the PL needs flits back to back)
//   * FEC decode reports no error and the CRC of bytes 0-241 matches
//   * DLP0/1/2-5: Flit Usage, Prior Flit was Payload, Type of DLLP Payload,
//     Replay Command and Sequence Number as driven at fin, DLLP payload
//   * IDLE flits all 0; NOP flits have no TLP; Payload flits have one
//   * TLP bytes: walking the flit with the Table 2-5 size decode, every TLP
//     equals the next one sent (byte exact, across flits), NOP DWs run to a
//     4DW boundary or the end, at most 8 TLPs per flit half
//   * replayed flits (rpl_sel) carry exactly the stored TLP bytes
//   * at the end every TLP sent has been seen
// Phases: IDLE flits, traffic, tlp_hold (TLPs pile up, then many short
// TLPs per half), bursts of short TLPs, DLLP payloads, replays.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_fl_tx_unit #(parameter integer N = 4, parameter integer SEED = 1) (
    input  wire clk,
    input  wire rst,
    output reg  done,
    output reg [31:0] errs
);
`include "pcie_fl_tlp.vh"

    localparam integer NW  = (N >= 4) ? N / 4 : 1;
    localparam integer WPF = 64 / NW;

    reg         tlp_valid = 0, tlp_last = 0, tlp_hold = 0, idle_mode = 1;
    reg  [31:0] tlp_data = 0;
    wire        tlp_ready;
    reg  [1:0]  dlp_cmd = 0;
    reg  [9:0]  dlp_seq = 0;
    reg         dllp_valid = 0, dllp_opt = 0;
    reg  [31:0] dllp_data = 0;
    wire        dllp_take;
    reg         rpl_sel = 0;
    reg  [1887:0] rpl_bytes = 0;
    wire        fin;
    wire [1:0]  fin_kind;
    wire [1887:0] fin_bytes;
    wire        fo_valid, fo_sof;
    wire [32*NW-1:0] fo_data;
    reg         fo_ready = 0;

    pcie_fl_tx #(.NUM_LANES(N), .IB_AW(11)) dut (
        .clk(clk), .rst(rst),
        .tlp_valid(tlp_valid), .tlp_data(tlp_data), .tlp_last(tlp_last),
        .tlp_ready(tlp_ready), .tlp_hold(tlp_hold),
        .idle_mode(idle_mode), .flush(1'b0), .dlp_cmd(dlp_cmd), .dlp_seq(dlp_seq),
        .dllp_valid(dllp_valid), .dllp_opt(dllp_opt), .dllp_data(dllp_data),
        .dllp_take(dllp_take), .rpl_sel(rpl_sel), .rpl_bytes(rpl_bytes), .nop_force(1'b0),
        .fin(fin), .fin_kind(fin_kind), .fin_bytes(fin_bytes),
        .fo_valid(fo_valid), .fo_data(fo_data), .fo_sof(fo_sof), .fo_ready(fo_ready));

    // ------------------------------------------------- independent checker
    reg  [2047:0] cf;                       // flit being collected
    reg  [1999:0] dec_d;
    wire [1999:0] dec_o;
    wire [2:0]    dec_s, dec_u;
    wire [47:0]   dec_syn;
    wire [63:0]   chk_crc;
    pcie_fl_fec_dec u_dec (.flit(cf), .data(dec_o), .err_single(dec_s), .err_unc(dec_u), .synd(dec_syn));
    pcie_fl_crc     u_crc (.data(cf[1935:0]), .crc(chk_crc));

    // expected TLP DWs in send order (TL order)
    reg  [31:0] exp_mem [0:65535];
    integer     exp_wr = 0, exp_rd = 0, sent_tlps = 0, seen_tlps = 0;
    // fin records, popped at each flit
    reg  [1:0]  q_kind [0:15];
    reg  [11:0] q_dlp  [0:15];             // {cmd, seq}
    reg  [32:0] q_dllp [0:15];             // {valid&opt ... } see below
    reg         q_dv   [0:15];
    reg  [1887:0] q_rb [0:15];
    integer     q_w = 0, q_r = 0;
    // replay store: TLP bytes of the last new Payload Flit
    reg  [1887:0] last_pay;
    reg           have_pay = 0;

    integer widx = 0, nflits = 0, nidle = 0, nnop = 0, npay = 0, nrpl = 0;
    integer nhalf8 = 0, ncross = 0, gap_ok = 0;
    reg     started = 0, prior = 0, chk_pend = 0;
    integer rem = 0;                       // DWs left in current TLP
    reg     mid_prefixless;
    integer cov_dllp = 0;

    task err;
        input [8*64-1:0] m;
        begin
            errs = errs + 1;
            if (errs < 12) $display("ERROR x%0d: %0s at %0t", N, m, $time);
        end
    endtask

    function [31:0] le;
        input [31:0] x;
        le = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    // check one complete flit
    task check_flit;
        integer k, h, cnt, nop_run;
        reg [31:0] d;
        reg [7:0]  dlp0, dlp1;
        reg [31:0] dp;
        reg [1:0]  kind;
        reg        any;
        begin
            nflits = nflits + 1;
            if (q_r == q_w) err("flit without fin");
            kind = q_kind[q_r[3:0]];
            if (dec_s !== 0 || dec_u !== 0) err("FEC reports an error");
            if (chk_crc !== cf[1999:1936]) err("CRC mismatch");
            dlp0 = cf[8*236 +: 8];  dlp1 = cf[8*237 +: 8];
            dp   = {cf[8*238 +: 8], cf[8*239 +: 8], cf[8*240 +: 8], cf[8*241 +: 8]};
            if (kind == 2'd0) begin
                nidle = nidle + 1;
                if (cf !== 2048'd0) err("IDLE flit not all 0");
                prior = 1'b0;
            end else begin
                if (dlp0[3:0] !== q_dlp[q_r[3:0]][11:8] || dlp1 !== q_dlp[q_r[3:0]][7:0])
                    err("Replay Command / Sequence Number");
                if (dlp0[5] !== prior) err("Prior Flit was Payload");
                if (dlp0[7:6] !== ((kind >= 2) ? 2'b01 : 2'b00)) err("Flit Usage");
                if (q_dv[q_r[3:0]]) begin
                    cov_dllp = cov_dllp + 1;
                    if (dp !== q_dllp[q_r[3:0]][31:0] || dlp0[4] !== q_dllp[q_r[3:0]][32])
                        err("DLLP payload");
                end else if (dp !== 0 || dlp0[4] !== 1'b0) err("NOP2 expected in DLP2-5");
                prior = (kind >= 2);
                if (kind == 2'd3) begin
                    nrpl = nrpl + 1;
                    if (cf[1887:0] !== q_rb[q_r[3:0]]) err("replayed TLP bytes");
                end else begin
                    // walk the TLP bytes
                    any = 0;  h = 0;  cnt = (rem > 0) ? 1 : 0;  nop_run = 0;
                    if (rem > 0) ncross = ncross + 1;
                    for (k = 0; k < 59; k = k + 1) begin
                        if (k == 32) begin
                            if (cnt == 8) nhalf8 = nhalf8 + 1;
                            cnt = (rem > 0) ? 1 : 0;
                        end
                        d = le(cf[32*k +: 32]);
                        if (rem > 0) begin
                            any = 1;  nop_run = 0;
                            if (d !== exp_mem[exp_rd[15:0]]) err("TLP DW mismatch");
                            exp_rd = exp_rd + 1;  rem = rem - 1;
                            if (rem == 0) seen_tlps = seen_tlps + 1;
                        end else if (d == 32'd0) begin
                            nop_run = 1;
                        end else begin
                            if (nop_run && (k % 4) != 0 && k != 32) err("NOP not run to 4DW boundary");
                            nop_run = 0;  any = 1;  cnt = cnt + 1;
                            if (cnt > 8) err("more than 8 TLPs in a flit half");
                            if (exp_rd >= exp_wr) err("TLP that was not sent");
                            rem = fm_tlp_dws(d);
                            if (d !== exp_mem[exp_rd[15:0]]) err("TLP DW0 mismatch");
                            exp_rd = exp_rd + 1;  rem = rem - 1;
                            if (rem == 0) seen_tlps = seen_tlps + 1;
                        end
                    end
                    if (cnt == 8) nhalf8 = nhalf8 + 1;
                    if (any !== (kind == 2'd2)) err("Flit Usage does not match content");
                    if (kind == 2'd2) begin npay = npay + 1; last_pay = cf[1887:0]; have_pay = 1; end
                    else nnop = nnop + 1;
                end
            end
            q_r = q_r + 1;
        end
    endtask

    // fin records
    always @(posedge clk) if (!rst && fin) begin
        q_kind[q_w[3:0]] = fin_kind;
        q_dlp [q_w[3:0]] = {dlp_cmd, dlp_seq};
        q_dv  [q_w[3:0]] = (fin_kind != 0) && dllp_valid;
        q_dllp[q_w[3:0]] = {dllp_opt, dllp_data};
        q_rb  [q_w[3:0]] = rpl_bytes;
        q_w = q_w + 1;
        if ((fin_kind != 0) !== dllp_take && dllp_valid) err("dllp_take");
    end

    // word collector
    always @(posedge clk) if (!rst) begin
        if (fo_valid && fo_ready) begin
            if (fo_sof !== (widx == 0)) err("fo_sof");
            cf[32*NW*widx +: 32*NW] = fo_data;
            widx = widx + 1;
            started = 1;
            if (widx == WPF) begin widx = 0; chk_pend = 1; end
        end else if (fo_ready && started && !fo_valid) err("gap in the flit stream");
    end
    always @(negedge clk) if (chk_pend) begin chk_pend = 0; check_flit; end

    // link pacing: x1/x2 take a word every 4/N clocks
    integer ph = 0;
    always @(posedge clk) begin
        ph = (ph + 1) % ((N >= 4) ? 1 : 4 / N);
        fo_ready <= !rst && (ph == 0);
    end

    // ------------------------------------------------------------ stimulus
    integer seed = SEED, i, t, n, l;
    reg [31:0] w;

    task send_tlp;
        input integer kind;               // 0 random, 1 short (3DW MRd)
        reg [7:0] ty;  reg [4:0] ohc;  reg [2:0] ts;  reg [9:0] len;
        integer k;
        begin
            ohc = 0;  ts = 0;  len = 1 + ($random(seed) & 15);
            if (kind == 1) ty = 8'h03;
            else case ($random(seed) & 7)
                0: ty = 8'h03;                           // MRd 32b
                1: ty = 8'h20;                           // MRd 64b
                2: ty = 8'h40;                           // MWr 32b
                3: ty = 8'h60;                           // MWr 64b
                4: ty = 8'h4A;                           // CplD
                5: ty = 8'h0A;                           // Cpl
                6: begin ty = 8'h40; len = 10'd0 + 40 + ($random(seed) & 63); end
                default: ty = 8'h60;
            endcase
            if (kind == 0) begin
                ohc = $random(seed) & 5'b11111;
                ts  = (($random(seed) & 3) == 0) ? 3'b001 : 3'b000;
            end
            w = {ty, 3'd0, ohc, ts, 3'd0, len};
            n = fm_tlp_dws(w);
            for (k = 0; k < n; k = k + 1) begin
                if (k > 0) w = $random(seed);
                exp_mem[exp_wr[15:0]] = w;  exp_wr = exp_wr + 1;
                @(negedge clk);
                while (!tlp_ready) begin tlp_valid = 0; @(negedge clk); end
                tlp_valid = 1;  tlp_data = w;  tlp_last = (k == n - 1);
            end
            @(negedge clk);
            tlp_valid = 0;  tlp_last = 0;
            sent_tlps = sent_tlps + 1;
        end
    endtask

    // retry-side model: sequence numbers, commands, DLLP offers, replays
    always @(posedge clk) if (!rst) begin
        if (fin) begin
            if (fin_kind == 2'd2) dlp_seq <= (dlp_seq == 10'd1023) ? 10'd1 : dlp_seq + 10'd1;
            dlp_cmd <= $random(seed) & 3;
            if (dllp_take) dllp_valid <= 0;
            rpl_sel <= 0;
        end
    end

    initial begin
        errs = 0;  done = 0;
        @(negedge rst);
        // two flit times of IDLE (a flit is 64 words; x1/x2 take a word per 4/N clocks)
        repeat (2 * 64 * ((N >= 4) ? 1 : 4 / N) * NW / NW + 2 * WPF + 50) @(posedge clk);
        if (nidle < 1) err("no IDLE flits in IDLE phase");
        idle_mode = 0;
        // traffic
        for (i = 0; i < 120; i = i + 1) begin
            send_tlp(0);
            if (($random(seed) & 7) == 0) repeat ($random(seed) & 255) @(posedge clk);
            if (($random(seed) & 15) == 0 && !dllp_valid) begin
                dllp_valid <= 1;  dllp_opt <= $random(seed);  dllp_data <= $random(seed) | 32'h1;
            end
            if (($random(seed) & 31) == 0 && have_pay && !rpl_sel) begin
                rpl_bytes <= last_pay;  rpl_sel <= 1;
            end
        end
        // two forced replays (coverage does not depend on the random draw)
        for (i = 0; i < 2; i = i + 1) begin
            wait (have_pay && !rpl_sel);
            @(negedge clk);  rpl_bytes = last_pay;  rpl_sel = 1;
            wait (!rpl_sel);
            send_tlp(0);
        end
        // hold: TLPs pile up, then short TLPs fill flit halves
        tlp_hold = 1;
        for (i = 0; i < 40; i = i + 1) send_tlp(1);
        repeat (50) @(posedge clk);
        tlp_hold = 0;
        for (i = 0; i < 60; i = i + 1) send_tlp(($random(seed) & 1));
        // drain
        t = 0;
        while (seen_tlps != sent_tlps && t < 400000) begin @(posedge clk); t = t + 1; end
        repeat (4 * WPF * ((N >= 4) ? 1 : 4 / N)) @(posedge clk);
        if (seen_tlps != sent_tlps) begin
            $display("x%0d: sent %0d TLPs, seen %0d", N, sent_tlps, seen_tlps);
            err("not every TLP came out");
        end
        if (npay < 10 || nnop < 2 || nrpl < 1 || ncross < 5 || cov_dllp < 2)
            err("coverage: payload / NOP / replay / crossing / DLLP");
        if (N == 1 && nhalf8 < 1) err("coverage: flit half with 8 TLPs");
        $display("x%0d: flits %0d (IDLE %0d NOP %0d payload %0d replay %0d), TLPs %0d, crossing %0d, halves with 8 TLPs %0d, DLLPs %0d",
                 N, nflits, nidle, nnop, npay, nrpl, seen_tlps, ncross, nhalf8, cov_dllp);
        done = 1;
    end
endmodule

module tb_pcie_fl_tx;
    reg clk = 0, rst = 1;
    always #2 clk = ~clk;
    wire d1, d4, d8, d16;
    wire [31:0] e1, e4, e8, e16;
    tb_fl_tx_unit #(.N(1),  .SEED(11)) u1  (.clk(clk), .rst(rst), .done(d1),  .errs(e1));
    tb_fl_tx_unit #(.N(4),  .SEED(23)) u4  (.clk(clk), .rst(rst), .done(d4),  .errs(e4));
    tb_fl_tx_unit #(.N(8),  .SEED(37)) u8  (.clk(clk), .rst(rst), .done(d8),  .errs(e8));
    tb_fl_tx_unit #(.N(16), .SEED(41)) u16 (.clk(clk), .rst(rst), .done(d16), .errs(e16));
    initial begin
        repeat (5) @(posedge clk);
        rst = 0;
        wait (d1 && d4 && d8 && d16);
        if (e1 + e4 + e8 + e16 == 0) $display("TB PASSED");
        else $display("TB FAILED: %0d errors", e1 + e4 + e8 + e16);
        $finish;
    end
    initial begin #20000000; $display("TB FAILED: timeout"); $finish; end
endmodule

`default_nettype wire
