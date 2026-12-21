// =============================================================================
// tb_pcie_fl_retry.v - self-checking test for pcie_fl_retry (Gen6 step G8)
//
// Two flit stacks (pcie_fl_tx + pcie_fl_rx + pcie_fl_retry), A and B, joined
// by a link model with latency and error injection, one unit per width
// (x2, x4, x16):
//   * IDLE Flit Handshake: both send IDLE Flits; L0 after both RX saw two
//     valid IDLE Flits; traffic starts in the Sequence Number Handshake and
//     both sides must be in the Normal Flit Exchange Phase at the end
//   * random TLPs both ways; flits hit by an uncorrectable error (any kind,
//     Payload included) or by correctable errors; Naks, Standard Replays,
//     Replay Timeouts (short TO_LIMIT), Nak withdrawal for NOP Flits
//   * a one-way blackout (flits vanish without errors): Replay Timeout
//   * link drops: the flits in flight are lost, both sides go through
//     Recovery.Idle (IDLE Flit Handshake) and back to L0; err_rollover and
//     err_hs_timeout also start such a Recovery
//   * every TLP arrives exactly once, in order, byte exact; no Data Link
//     Protocol Error; retry buffers drain at the end
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_fl_retry_unit #(parameter integer N = 4, parameter integer SEED = 1) (
    input  wire clk,
    input  wire rst,
    output reg  done,
    output reg [31:0] errs
);
`include "pcie_fl_tlp.vh"

    localparam integer NW  = (N >= 4) ? N / 4 : 1;
    localparam integer WPF = 64 / NW;
    localparam integer LAT = 24;                  // link latency in clocks

    reg  phy_l0 = 0, phy_idle = 0, link_on = 0, flush = 0;
    integer seed = SEED;

    // -------------------------------------------------------- one side
    // index 0 = A, 1 = B
    reg          tv   [0:1];
    reg  [31:0]  td   [0:1];
    reg          tl   [0:1];
    wire         trdy [0:1];
    wire         fo_v [0:1], fo_s [0:1];
    wire [32*NW-1:0] fo_d [0:1];
    reg          fo_r = 0;
    wire         fi_v [0:1], fi_s [0:1];
    wire [32*NW-1:0] fi_d [0:1];
    wire         rx_v [0:1], rx_l [0:1];
    wire [31:0]  rx_d [0:1];
    wire         ovf  [0:1], rx_idle_ok [0:1], normal [0:1];
    wire         e_proto [0:1], e_to [0:1], e_roll [0:1], e_hs [0:1];
    wire [2:0]   rnum [0:1];

    genvar s;
    generate for (s = 0; s < 2; s = s + 1) begin : side
        wire        idle_mode, tlp_hold, nop_force, rpl_sel, fin, deliver;
        wire [1:0]  dlp_cmd, fin_kind;
        wire [9:0]  dlp_seq;
        wire [1887:0] rpl_bytes, fin_bytes;
        wire        dllp_take;
        wire        rpt_valid, rpt_ok, rpt_corr, rpt_idle, rpt_prior, rpt_dtype;
        wire [1:0]  rpt_usage, rpt_cmd;
        wire [9:0]  rpt_seq;
        wire [31:0] rpt_dllp;
        wire [9:0]  next_tx, ackd, next_exp;

        pcie_fl_tx #(.NUM_LANES(N), .IB_AW(11)) tx (
            .clk(clk), .rst(rst),
            .tlp_valid(tv[s]), .tlp_data(td[s]), .tlp_last(tl[s]), .tlp_ready(trdy[s]),
            .tlp_hold(tlp_hold), .idle_mode(idle_mode), .flush(flush),
            .dlp_cmd(dlp_cmd), .dlp_seq(dlp_seq),
            .dllp_valid(1'b0), .dllp_opt(1'b0), .dllp_data(32'd0), .dllp_take(dllp_take),
            .rpl_sel(rpl_sel), .rpl_bytes(rpl_bytes), .nop_force(nop_force),
            .fin(fin), .fin_kind(fin_kind), .fin_bytes(fin_bytes),
            .fo_valid(fo_v[s]), .fo_data(fo_d[s]), .fo_sof(fo_s[s]), .fo_ready(fo_r && link_on));

        pcie_fl_rx #(.NUM_LANES(N), .FF_AW(3)) rx (
            .clk(clk), .rst(rst),
            .fi_valid(fi_v[s]), .fi_data(fi_d[s]), .fi_sof(fi_s[s]),
            .rpt_valid(rpt_valid), .rpt_ok(rpt_ok), .rpt_corr(rpt_corr), .rpt_idle(rpt_idle),
            .rpt_usage(rpt_usage), .rpt_prior(rpt_prior), .rpt_dtype(rpt_dtype),
            .rpt_cmd(rpt_cmd), .rpt_seq(rpt_seq), .rpt_dllp(rpt_dllp), .deliver(deliver),
            .rx_valid(rx_v[s]), .rx_data(rx_d[s]), .rx_last(rx_l[s]), .rx_ready(1'b1),
            .err_ovf(ovf[s]), .flush(flush));

        pcie_fl_retry #(.RB_AW(4), .TO_LIMIT(64), .NIW_FLITS(8)) rt (
            .clk(clk), .rst(rst), .dl_inactive(1'b0),
            .phy_idle(phy_idle), .phy_l0(phy_l0), .rate64(s == 1),
            .idle_mode(idle_mode), .tlp_hold(tlp_hold), .nop_force(nop_force),
            .dlp_cmd(dlp_cmd), .dlp_seq(dlp_seq), .rpl_sel(rpl_sel), .rpl_bytes(rpl_bytes),
            .fin(fin), .fin_kind(fin_kind), .fin_bytes(fin_bytes),
            .rpt_valid(rpt_valid), .rpt_ok(rpt_ok), .rpt_idle(rpt_idle), .rpt_usage(rpt_usage),
            .rpt_prior(rpt_prior), .rpt_cmd(rpt_cmd), .rpt_seq(rpt_seq), .deliver(deliver),
            .rx_idle_ok(rx_idle_ok[s]), .normal(normal[s]),
            .next_tx(next_tx), .ackd(ackd), .next_exp(next_exp), .replay_num(rnum[s]),
            .err_proto(e_proto[s]), .err_timeout(e_to[s]), .err_rollover(e_roll[s]),
            .err_hs_timeout(e_hs[s]));
    end endgenerate

    task err;
        input [8*96-1:0] m;
        begin
            errs = errs + 1;
            if (errs < 12) $display("ERROR x%0d: %0s at %0t", N, m, $time);
        end
    endtask

    // ------------------------------------------------------- link model
    // words go through a LAT-clock delay line; per flit an error pattern
    reg  [2047:0] em [0:1];
    integer       wi [0:1];
    integer       k;
    integer       n_unc = 0, n_cor = 0;
    integer       inj_rate = 10;                   // 1 in inj_rate flits uncorrectable

    task new_mask;
        input integer x;
        integer p0, g;
        begin
            em[x] = 2048'd0;
            case (($random(seed) & 32'h7fffffff) % inj_rate)
                0: begin                         // two bad bytes, one group
                    g  = ($random(seed) & 32'h7fffffff) % 3;
                    p0 = 3 * (($random(seed) & 32'h7fffffff) % 40) + g;
                    em[x][8*p0 +: 8] = 8'h5A;
                    em[x][8*(p0 + 9) +: 8] = 8'hC3;
                    n_unc = n_unc + 1;
                end
                1, 2: begin                      // one bad byte
                    p0 = ($random(seed) & 32'h7fffffff) % 256;
                    em[x][8*p0 +: 8] = 8'h81;
                    n_cor = n_cor + 1;
                end
                default: ;
            endcase
        end
    endtask

    reg           blk [0:1];
    initial begin wi[0] = 0; wi[1] = 0; em[0] = 0; em[1] = 0; blk[0] = 0; blk[1] = 0; end

    // one delay line per direction, constant indices only (Icarus does not
    // index generate-driven net arrays reliably with a variable)
    genvar q;
    generate for (q = 0; q < 2; q = q + 1) begin : link
        reg  [32*NW+1:0] line [0:LAT-1];
        integer dd;
        wire src_v = (q == 0) ? fo_v[0] : fo_v[1];
        wire src_s = (q == 0) ? fo_s[0] : fo_s[1];
        wire [32*NW-1:0] src_d = (q == 0) ? fo_d[0] : fo_d[1];
        always @(posedge clk) begin
            for (dd = LAT - 1; dd > 0; dd = dd - 1) line[dd] <= line[dd - 1];
            if (src_v && fo_r && link_on) begin
                if (wi[q] == 0) new_mask(q);
                // blackout: words vanish (no error seen, no Nak: only a Replay Timeout helps)
                line[0] <= blk[q] ? {(32*NW+2){1'b0}} : {1'b1, src_s, src_d ^ em[q][32*NW*wi[q] +: 32*NW]};
                wi[q] = (wi[q] == WPF - 1) ? 0 : wi[q] + 1;
            end else
                line[0] <= 0;
            if (flush) begin
                for (dd = 0; dd < LAT; dd = dd + 1) line[dd] <= 0;
                wi[q] = 0;
            end
        end
    end endgenerate
    // A -> B and B -> A
    assign fi_v[1] = link[0].line[LAT-1][32*NW+1];
    assign fi_s[1] = link[0].line[LAT-1][32*NW];
    assign fi_d[1] = link[0].line[LAT-1][32*NW-1:0];
    assign fi_v[0] = link[1].line[LAT-1][32*NW+1];
    assign fi_s[0] = link[1].line[LAT-1][32*NW];
    assign fi_d[0] = link[1].line[LAT-1][32*NW-1:0];

    integer ph = 0;
    always @(posedge clk) begin
        ph = (ph + 1) % ((N >= 4) ? 1 : 4 / N);
        fo_r <= !rst && (ph == 0);
    end

    // ------------------------------------------------------ TLP checking
    reg  [31:0] exp_mem [0:1][0:32767];
    reg         exp_lst [0:1][0:32767];
    integer     ew [0:1], er [0:1], sent [0:1], seen [0:1];
    initial begin ew[0]=0; ew[1]=0; er[0]=0; er[1]=0; sent[0]=0; sent[1]=0; seen[0]=0; seen[1]=0; end

    // TLPs sent by side x arrive at side 1-x (constant indices per side)
    generate for (q = 0; q < 2; q = q + 1) begin : chk
        localparam integer X = 1 - q;                 // sender
        wire          v = (q == 0) ? rx_v[0] : rx_v[1];
        wire          l = (q == 0) ? rx_l[0] : rx_l[1];
        wire [31:0]   dv = (q == 0) ? rx_d[0] : rx_d[1];
        wire          o = (q == 0) ? ovf[0] : ovf[1];
        wire          pe = (q == 0) ? e_proto[0] : e_proto[1];
        always @(posedge clk) if (!rst) begin
            if (v) begin
                if (er[X] >= ew[X]) err("TLP DW that was not sent");
                else begin
                    if (dv !== exp_mem[X][er[X] % 32768]) err("TLP DW mismatch (loss, duplicate or order)");
                    if (l !== exp_lst[X][er[X] % 32768]) err("rx_last");
                    if (l) seen[X] = seen[X] + 1;
                    er[X] = er[X] + 1;
                end
            end
            if (o)  err("flit FIFO overflow");
            if (pe) err("Data Link Protocol Error");
        end
    end endgenerate

    // ------------------------------------------------------- recovery
    integer n_rec = 0, n_to = 0, n_roll = 0, n_hs = 0;
    reg     rec_req = 0;
    always @(posedge clk) if (!rst) begin
        if (e_to[0] || e_to[1]) n_to = n_to + 1;
        if (e_roll[0] || e_roll[1]) begin n_roll = n_roll + 1; rec_req = 1; end
        if (e_hs[0] || e_hs[1]) begin n_hs = n_hs + 1; rec_req = 1; end
    end

    task recovery;
        begin
            n_rec = n_rec + 1;
            @(negedge clk);  phy_l0 = 0;  link_on = 0;  flush = 1;
            @(negedge clk);  flush = 0;
            repeat (100) @(negedge clk);            // Recovery.RcvrLock / RcvrCfg (ordered sets)
            phy_idle = 1;  link_on = 1;              // Recovery.Idle: IDLE Flits
            wait (rx_idle_ok[0] && rx_idle_ok[1]);
            repeat (2 * WPF * ((N >= 4) ? 1 : 4 / N)) @(negedge clk);
            phy_idle = 0;  phy_l0 = 1;
            rec_req = 0;
        end
    endtask

    // --------------------------------------------------------- stimulus
    // one sender per side, each with its own regs (inline, not a task: VCS
    // rejects a task inside a generate loop, and a static task is shared)
    reg     go = 0;
    integer t, drops = 0;
    initial begin tv[0] = 0; tv[1] = 0; tl[0] = 0; tl[1] = 0; td[0] = 0; td[1] = 0; end

    generate for (q = 0; q < 2; q = q + 1) begin : snd
        integer sseed = SEED * 7 + q, i;
        // sender regs (one copy per side; was a task, which VCS rejects in a generate loop)
            reg [7:0] ty;  reg [4:0] ohc;  reg [9:0] len;
            reg [31:0] w;
            integer j, n;
        initial begin
            @(posedge go);
            for (i = 0; i < 120; i = i + 1) begin
                begin : send_tlp
                    len = 1 + ($random(sseed) & 15);
                    case ($random(sseed) & 3)
                        0: ty = 8'h03;  1: ty = 8'h40;  2: ty = 8'h4A;
                        default: begin ty = 8'h60; len = 20 + ($random(sseed) & 31); end
                    endcase
                    ohc = $random(sseed) & 5'b00111;
                    w = {ty, 3'd0, ohc, 3'd0, 3'd0, len};
                    n = fm_tlp_dws(w);
                    for (j = 0; j < n; j = j + 1) begin
                        if (j > 0) w = $random(sseed);
                        exp_mem[q][ew[q] % 32768] = w;  exp_lst[q][ew[q] % 32768] = (j == n - 1);
                        ew[q] = ew[q] + 1;
                        @(negedge clk);
                        while (!trdy[q]) begin tv[q] = 0; @(negedge clk); end
                        tv[q] = 1;  td[q] = w;  tl[q] = (j == n - 1);
                    end
                    @(negedge clk);
                    tv[q] = 0;  tl[q] = 0;
                    sent[q] = sent[q] + 1;
                end
                if (($random(sseed) & 3) == 0) repeat ($random(sseed) & 127) @(negedge clk);
            end
        end
    end endgenerate

    initial begin
        errs = 0;  done = 0;
        @(negedge rst);
        // Configuration.Idle: IDLE Flit Handshake
        repeat (10) @(negedge clk);
        phy_idle = 1;  link_on = 1;
        wait (rx_idle_ok[0] && rx_idle_ok[1]);
        repeat (2 * WPF * ((N >= 4) ? 1 : 4 / N)) @(negedge clk);
        phy_idle = 0;  phy_l0 = 1;
        // traffic starts in the Sequence Number Handshake (as DL_Init / DL_Active
        // traffic would): a Nak scheduled there is only cleared by a Payload Flit
        go = 1;
        // traffic with errors; two link drops; recoveries on request
        t = 0;
        while ((seen[0] != 120 || seen[1] != 120) && t < 3000000) begin
            @(negedge clk);  t = t + 1;
            if (rec_req) recovery;
            // link drops part way through the traffic
            if (drops == 0 && seen[0] >= 40) begin drops = 1; recovery; end
            if (drops == 1 && seen[1] >= 80) begin drops = 2; recovery; end
            if (drops == 2 && seen[0] >= 90 && phy_l0) begin             // B -> A blackout
                drops = 3;  blk[1] = 1;
                repeat (150 * WPF * ((N >= 4) ? 1 : 4 / N)) @(negedge clk);
                blk[1] = 0;
            end
            if (seen[0] >= 110 && seen[1] >= 110) inj_rate = 1000000;   // quiet end, buffers drain
        end
        repeat (40 * WPF * ((N >= 4) ? 1 : 4 / N)) @(negedge clk);
        if (seen[0] != sent[0] || seen[1] != sent[1]) begin
            $display("x%0d: A->B sent %0d seen %0d, B->A sent %0d seen %0d", N, sent[0], seen[0], sent[1], seen[1]);
            err("not every TLP arrived");
        end
        if (side[0].rt.rb_cnt != 0 || side[1].rt.rb_cnt != 0) err("retry buffer not drained");
        if (!(normal[0] && normal[1])) err("Normal Flit Exchange Phase not reached");
        if (n_unc < 5 || n_rec < 2 || n_to < 1) err("coverage: uncorrectable flits / recoveries / replay timeout");
        $display("x%0d: TLPs %0d/%0d, uncorrectable %0d, corrected %0d, recoveries %0d (rollover %0d, handshake %0d), replay timeouts %0d",
                 N, seen[0], seen[1], n_unc, n_cor, n_rec, n_roll, n_hs, n_to);
        done = 1;
    end
endmodule

module tb_pcie_fl_retry;
    reg clk = 0, rst = 1;
    always #2 clk = ~clk;
    wire d2, d4, d16;
    wire [31:0] e2, e4, e16;
    tb_fl_retry_unit #(.N(2),  .SEED(3))  u2  (.clk(clk), .rst(rst), .done(d2),  .errs(e2));
    tb_fl_retry_unit #(.N(4),  .SEED(19)) u4  (.clk(clk), .rst(rst), .done(d4),  .errs(e4));
    tb_fl_retry_unit #(.N(16), .SEED(43)) u16 (.clk(clk), .rst(rst), .done(d16), .errs(e16));
    initial begin
        repeat (5) @(posedge clk);
        rst = 0;
        wait (d2 && d4 && d16);
        if (e2 + e4 + e16 == 0) $display("TB PASSED");
        else $display("TB FAILED: %0d errors", e2 + e4 + e16);
        $finish;
    end
    initial begin #40000000; $display("TB FAILED: timeout"); $finish; end
endmodule

`default_nettype wire
