// =============================================================================
// tb_pcie_fl_rx.v - self-checking test for pcie_fl_rx (Gen6 step G7)
//
// pcie_fl_tx -> word path with error injection -> pcie_fl_rx, one unit per
// link width (x1, x4, x8, x16):
//   * random Flit Mode TLPs (with OHC, trailers, Local TLP Prefixes); every
//     TLP must come out of the RX byte exact and in order, rx_last on the
//     last DW only (a prefix belongs to the TLP after it)
//   * error injection per flit: none; one bad byte in 1, 2 or 3 ECC groups
//     (corrected: report valid + corrected, TLPs delivered); two bad bytes
//     in one group of a NOP or IDLE flit (report invalid; no TLP lost)
//   * report fields equal what the TX sent: Flit Usage, Prior Flit was
//     Payload, Replay Command, Sequence Number, DLLP payload, IDLE
//   * deliver = valid Payload Flit; rx_ready stalls at random; no overflow
// Retry (replaying flits lost to uncorrectable errors) is step G8.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_fl_rx_unit #(parameter integer N = 4, parameter integer SEED = 1) (
    input  wire clk,
    input  wire rst,
    output reg  done,
    output reg [31:0] errs
);
`include "pcie_fl_tlp.vh"

    localparam integer NW  = (N >= 4) ? N / 4 : 1;
    localparam integer WPF = 64 / NW;

    reg         tlp_valid = 0, tlp_last = 0, idle_mode = 1;
    reg  [31:0] tlp_data = 0;
    wire        tlp_ready;
    reg  [1:0]  dlp_cmd = 0;
    reg  [9:0]  dlp_seq = 0;
    reg         dllp_valid = 0, dllp_opt = 0;
    reg  [31:0] dllp_data = 0;
    wire        dllp_take, fin;
    wire [1:0]  fin_kind;
    wire [1887:0] fin_bytes;
    wire        fo_valid, fo_sof;
    wire [32*NW-1:0] fo_data;
    reg         fo_ready = 0;

    pcie_fl_tx #(.NUM_LANES(N), .IB_AW(11)) tx (
        .clk(clk), .rst(rst),
        .tlp_valid(tlp_valid), .tlp_data(tlp_data), .tlp_last(tlp_last),
        .tlp_ready(tlp_ready), .tlp_hold(1'b0),
        .idle_mode(idle_mode), .flush(1'b0), .dlp_cmd(dlp_cmd), .dlp_seq(dlp_seq),
        .dllp_valid(dllp_valid), .dllp_opt(dllp_opt), .dllp_data(dllp_data),
        .dllp_take(dllp_take), .rpl_sel(1'b0), .rpl_bytes(1888'd0), .nop_force(1'b0),
        .fin(fin), .fin_kind(fin_kind), .fin_bytes(fin_bytes),
        .fo_valid(fo_valid), .fo_data(fo_data), .fo_sof(fo_sof), .fo_ready(fo_ready));

    // error injection on the word path
    reg  [2047:0] emask;
    integer       widx = 0;
    wire [32*NW-1:0] fi_data = fo_data ^ emask[32*NW*widx +: 32*NW];
    wire          fi_valid = fo_valid && fo_ready;

    wire        rpt_valid, rpt_ok, rpt_corr, rpt_idle, rpt_prior, rpt_dtype;
    wire [1:0]  rpt_usage, rpt_cmd;
    wire [9:0]  rpt_seq;
    wire [31:0] rpt_dllp;
    wire        rx_valid, rx_last, err_ovf;
    wire [31:0] rx_data;
    reg         rx_ready = 1;
    wire        deliver = rpt_ok && (rpt_usage == 2'b01);

    pcie_fl_rx #(.NUM_LANES(N), .FF_AW(3)) rx (
        .clk(clk), .rst(rst),
        .fi_valid(fi_valid), .fi_data(fi_data), .fi_sof(fo_sof),
        .rpt_valid(rpt_valid), .rpt_ok(rpt_ok), .rpt_corr(rpt_corr), .rpt_idle(rpt_idle),
        .rpt_usage(rpt_usage), .rpt_prior(rpt_prior), .rpt_dtype(rpt_dtype),
        .rpt_cmd(rpt_cmd), .rpt_seq(rpt_seq), .rpt_dllp(rpt_dllp), .deliver(deliver),
        .rx_valid(rx_valid), .rx_data(rx_data), .rx_last(rx_last), .rx_ready(rx_ready),
        .err_ovf(err_ovf), .flush(1'b0));

    task err;
        input [8*96-1:0] m;
        begin
            errs = errs + 1;
            if (errs < 12) $display("ERROR x%0d: %0s at %0t", N, m, $time);
        end
    endtask

    // ------------------------------------------------ expected flit reports
    reg  [1:0]  q_kind [0:63];
    reg  [11:0] q_dlp  [0:63];
    reg         q_dv   [0:63];
    reg  [32:0] q_dllp [0:63];
    reg  [1:0]  q_inj  [0:63];              // 0 none, 1 correctable, 2 uncorrectable
    reg         q_prior[0:63];
    integer     q_w = 0, q_s = 0, q_r = 0;
    reg         prior = 0;
    integer     seed = SEED;
    integer     n_corr = 0, n_unc = 0, n_rpt = 0, n_idle = 0, n_pay = 0, n_dllp = 0, n_pfx = 0;

    always @(posedge clk) if (!rst && fin) begin
        q_kind[q_w % 64] = fin_kind;
        q_dlp [q_w % 64] = {dlp_cmd, dlp_seq};
        q_dv  [q_w % 64] = (fin_kind != 0) && dllp_valid;
        q_dllp[q_w % 64] = {dllp_opt & dllp_valid, dllp_data};
        q_prior[q_w % 64] = prior;
        prior = (fin_kind >= 2);
        q_w = q_w + 1;
        dlp_seq <= dlp_seq + 10'd1;
        dlp_cmd <= $random(seed);
        if (dllp_take) dllp_valid <= 0;
    end

    // choose the error pattern when a flit starts on the word path
    task pick_mask;
        integer g, gs, b, p0, p1, nb;
        reg [1:0] kind;
        begin
            emask = 2048'd0;
            kind  = q_kind[q_s % 64];
            q_inj[q_s % 64] = 0;
            // the second flit (IDLE) always gets an uncorrectable error
            case ((q_s == 1) ? 4 : ($random(seed) & 7))
                1, 2, 3: begin                     // 1..3 groups, one byte each
                    nb = 1 + ($random(seed) & 1) + ((($random(seed) & 3) == 0) ? 1 : 0);
                    gs = $random(seed) & 1;
                    for (g = 0; g < nb; g = g + 1) begin
                        p0 = 3 * (($random(seed) & 32'h7fffffff) % 84) + ((g + gs) % 3);
                        if (p0 > 255) p0 = p0 - 3;
                        b  = 1 + (($random(seed) & 32'h7fffffff) % 255);
                        emask[8*p0 +: 8] = b;
                    end
                    q_inj[q_s % 64] = 1;
                end
                4: if (kind <= 2'd1) begin         // two bytes, one group, no TLPs at risk
                    g  = ($random(seed) & 32'h7fffffff) % 3;
                    p0 = 3 * (($random(seed) & 32'h7fffffff) % 40) + g;
                    p1 = p0 + 3 * (1 + (($random(seed) & 32'h7fffffff) % 40));
                    emask[8*p0 +: 8] = 1 + (($random(seed) & 32'h7fffffff) % 255);
                    emask[8*p1 +: 8] = 1 + (($random(seed) & 32'h7fffffff) % 255);
                    q_inj[q_s % 64] = 2;
                end
                default: ;
            endcase
            q_s = q_s + 1;
        end
    endtask

    // the mask for the next flit is set up between flits (negedge after the
    // last word, or before the first flit)
    reg mask_due = 1;
    always @(posedge clk) if (!rst && fo_valid && fo_ready) begin
        if (widx == WPF - 1) begin widx = 0; mask_due = 1; end
        else widx = widx + 1;
    end
    always @(negedge clk) if (!rst) begin
        if (mask_due && fo_valid && widx == 0) begin pick_mask; mask_due = 0; end
    end

    // ------------------------------------------------------- report check
    always @(negedge clk) if (!rst && rpt_valid) begin
        n_rpt = n_rpt + 1;
        if (q_r >= q_s) err("report without a flit");
        case (q_inj[q_r % 64])
            0: if (!rpt_ok || rpt_corr) err("clean flit: not valid or flagged corrected");
            1: begin n_corr = n_corr + 1; if (!rpt_ok || !rpt_corr) err("correctable flit not corrected"); end
            2: begin n_unc  = n_unc + 1;  if (rpt_ok) err("uncorrectable flit reported valid"); end
        endcase
        if (q_inj[q_r % 64] != 2) begin
            if (q_kind[q_r % 64] == 0) begin
                n_idle = n_idle + 1;
                if (!rpt_idle) err("IDLE flit not reported IDLE");
            end else begin
                if (rpt_idle && rpt_seq != 0) err("rpt_idle");
                if (rpt_usage !== ((q_kind[q_r % 64] >= 2) ? 2'b01 : 2'b00)) err("Flit Usage");
                if (rpt_prior !== q_prior[q_r % 64]) err("Prior Flit was Payload");
                if ({rpt_cmd, rpt_seq} !== q_dlp[q_r % 64]) err("Replay Command / Sequence Number");
                if (q_dv[q_r % 64]) begin
                    n_dllp = n_dllp + 1;
                    if (rpt_dllp !== q_dllp[q_r % 64][31:0] || rpt_dtype !== q_dllp[q_r % 64][32]) err("DLLP payload");
                end else if (rpt_dllp !== 32'd0) err("NOP2 expected");
                if (q_kind[q_r % 64] == 2) n_pay = n_pay + 1;
            end
        end
        q_r = q_r + 1;
    end

    // ------------------------------------------------------------ TLP check
    reg  [31:0] exp_mem  [0:65535];
    reg         exp_last [0:65535];
    integer     exp_wr = 0, exp_rd = 0, sent = 0, seen = 0;

    always @(posedge clk) if (!rst) begin
        if (rx_valid && rx_ready) begin
            if (exp_rd >= exp_wr) err("TLP DW that was not sent");
            else begin
                if (rx_data !== exp_mem[exp_rd % 65536]) err("TLP DW mismatch");
                if (rx_last !== exp_last[exp_rd % 65536]) err("rx_last");
                if (rx_last) seen = seen + 1;
                exp_rd = exp_rd + 1;
            end
        end
        if (err_ovf) err("flit FIFO overflow");
        rx_ready <= (($random(seed) & 7) != 0);
    end

    // link pacing
    integer ph = 0;
    always @(posedge clk) begin
        ph = (ph + 1) % ((N >= 4) ? 1 : 4 / N);
        fo_ready <= !rst && (ph == 0);
    end

    // ------------------------------------------------------------ stimulus
    integer i, t, n;
    reg [31:0] w;

    task send_tlp;
        reg [7:0] ty;  reg [4:0] ohc;  reg [2:0] ts;  reg [9:0] len;
        integer k, np;
        begin
            np = (($random(seed) & 7) == 0) ? 1 + ($random(seed) & 1) : 0;
            for (k = 0; k < np; k = k + 1) begin       // Local TLP Prefixes
                w = $random(seed);
                w = {8'h8E, w[23:0]};
                exp_mem[exp_wr % 65536] = w;  exp_last[exp_wr % 65536] = 0;  exp_wr = exp_wr + 1;
                put(w, 0);
                n_pfx = n_pfx + 1;
            end
            len = 1 + ($random(seed) & 15);
            case ($random(seed) & 7)
                0: ty = 8'h03;  1: ty = 8'h20;  2: ty = 8'h40;  3: ty = 8'h60;
                4: ty = 8'h4A;  5: ty = 8'h0A;
                6: begin ty = 8'h40; len = 40 + ($random(seed) & 63); end
                default: ty = 8'h70;                          // MsgD
            endcase
            ohc = $random(seed);
            ts  = (($random(seed) & 3) == 0) ? 3'b001 : 3'b000;
            w = {ty, 3'd0, ohc, ts, 3'd0, len};
            n = fm_tlp_dws(w);
            for (k = 0; k < n; k = k + 1) begin
                if (k > 0) w = $random(seed);
                exp_mem[exp_wr % 65536] = w;  exp_last[exp_wr % 65536] = (k == n - 1);
                exp_wr = exp_wr + 1;
                put(w, k == n - 1);
            end
            @(negedge clk);
            tlp_valid = 0;  tlp_last = 0;
            sent = sent + 1;
        end
    endtask

    task put;
        input [31:0] d;
        input        l;
        begin
            @(negedge clk);
            while (!tlp_ready) begin tlp_valid = 0; @(negedge clk); end
            tlp_valid = 1;  tlp_data = d;  tlp_last = l;
        end
    endtask

    initial begin
        errs = 0;  done = 0;
        @(negedge rst);
        repeat (3 * WPF * ((N >= 4) ? 1 : 4 / N) + 50) @(posedge clk);
        idle_mode = 0;
        for (i = 0; i < 150; i = i + 1) begin
            send_tlp;
            if (($random(seed) & 7) == 0) repeat ($random(seed) & 255) @(posedge clk);
            if (($random(seed) & 15) == 0 && !dllp_valid) begin
                dllp_valid <= 1;  dllp_opt <= $random(seed);
                // bit 29 clear: a Flit_Marker never carries the Reserved Flit_Status 11b
                dllp_data <= ($random(seed) | 32'h1) & ~32'h2000_0000;
            end
        end
        t = 0;
        while (seen != sent && t < 400000) begin @(posedge clk); t = t + 1; end
        repeat (4 * WPF * ((N >= 4) ? 1 : 4 / N)) @(posedge clk);
        if (seen != sent) begin
            $display("x%0d: sent %0d TLPs, seen %0d", N, sent, seen);
            err("not every TLP came out");
        end
        if (n_corr < 5 || n_unc < 1 || n_idle < 1 || n_pay < 10 || n_dllp < 2 || n_pfx < 3)
            err("coverage: corrected / uncorrectable / IDLE / payload / DLLP / prefix");
        $display("x%0d: reports %0d (IDLE %0d payload %0d corrected %0d uncorrectable %0d), TLPs %0d, prefixes %0d, DLLPs %0d",
                 N, n_rpt, n_idle, n_pay, n_corr, n_unc, seen, n_pfx, n_dllp);
        done = 1;
    end
endmodule

module tb_pcie_fl_rx;
    reg clk = 0, rst = 1;
    always #2 clk = ~clk;
    wire d1, d4, d8, d16;
    wire [31:0] e1, e4, e8, e16;
    tb_fl_rx_unit #(.N(1),  .SEED(5))  u1  (.clk(clk), .rst(rst), .done(d1),  .errs(e1));
    tb_fl_rx_unit #(.N(4),  .SEED(17)) u4  (.clk(clk), .rst(rst), .done(d4),  .errs(e4));
    tb_fl_rx_unit #(.N(8),  .SEED(29)) u8  (.clk(clk), .rst(rst), .done(d8),  .errs(e8));
    tb_fl_rx_unit #(.N(16), .SEED(31)) u16 (.clk(clk), .rst(rst), .done(d16), .errs(e16));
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
