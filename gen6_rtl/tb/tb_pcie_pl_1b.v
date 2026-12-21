// =============================================================================
// tb_pcie_pl_1b.v - self-checking test of the 64.0 GT/s (1b/1b) Physical
//                   Layer path: pcie_pl_tx -> lanes -> pcie_pl_rx (Gen6 G12)
//
// One link per width (x1, x4, x16), one direction, rate fixed at 64.0 GT/s,
// Flit Mode, ordered sets requested by the test (no LTSSM: the LTSSM at
// 64.0 GT/s is tested in tb_pcie_pl_flit, step G13). The lanes carry bytes only: block_start and
// sync header are not passed, so the receiver must find the blocks itself.
// Every lane has its own delay (skew); a byte-error injector can XOR chosen
// bytes of the next ordered set that starts with a given byte, on every
// lane; a slip control repeats one byte on all lanes.
//
// Flits: 256 bytes, bytes 0-3 = flit number (from 1), the rest a function of
// the number, so the checker can tell every flit apart and check it whole.
// The PL may add IDLE Flits (all zero) which the checker skips.
//
// Checks, per width
//   A. EIEOS (alignment), 16 x TS1, EIEOS, 16 x TS2, scheduled SKPs: every
//      TS1 / TS2 after alignment os_ok with link, lane and EQ fields right;
//      no unknown ordered set.
//   B. Bit errors outside a Data Stream: TS1 with a broken Symbol 0, TS1
//      with a broken Symbol 3 (first half bad, second half used), EIEOS and
//      EIOS with 3 broken bytes in each 8-byte chunk, SKP with 3 broken
//      bytes in its first chunk: all still received and os_ok.
//   C. SDS sequence + Control SKP, Flit Mode Data Stream for 48 flits with
//      ordered set slots every 4 flits (FLIT_OS_INT 2): every flit arrives
//      in order and unchanged; a slot SKP with 3 broken bytes in its first
//      chunk, one in SKP_END and one Port Parity copy flipped: no framing
//      error, no parity error; then a slot SKP with three Port Parity
//      copies flipped: a parity mismatch on every lane.
//   D. End of the stream: TS1 request -> EIEOS in the slot, SKP, TS1s.
//   E. Second stream, first SDS block with one broken set: the stream still
//      starts; then a slot SKP with only 4 good bytes in its first chunk:
//      framing error, stream stops; stream ended with EIEOS, TS1s again.
//   F. Third stream after it: clean, flits in order (one gap allowed for
//      the flits lost in E).
//   G. A byte slip on all lanes while TS1s are sent: blocks are lost until
//      the next EIEOS realigns the receiver, then TS1s are good again.
//   H. (G13) TS1 with Equalization Bytes 0-3 in Symbols 1-4 (Recovery form),
//      and TS0 in the Phase 1, Phase 2 (preset request) and Phase 3
//      (coefficients) layouts, half scrambled: the received EQ fields
//      (128b/130b layout, symbols 6-9) are checked; a TS0 with its first half
//      broken is still received from the second half.
//   No framing / parity / deskew error and no unknown ordered set except
//   where a step expects one; no TX underrun.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_pl_1b;
    reg clk = 1'b0;
    always #1 clk = ~clk;

    wire d1, d4, d16;
    wire [31:0] e1, e4, e16;

    tb_p1b_link #(.N(1),  .SKEW(64'h0),                .SEED(5))  u_x1  (.clk(clk), .done(d1),  .errs(e1));
    tb_p1b_link #(.N(4),  .SKEW(64'h3061),             .SEED(9))  u_x4  (.clk(clk), .done(d4),  .errs(e4));
    tb_p1b_link #(.N(16), .SKEW(64'h3425150534214505), .SEED(13)) u_x16 (.clk(clk), .done(d16), .errs(e16));

    initial begin
        wait (d1 && d4 && d16);
        #20;
        $display("errors: x1 %0d, x4 %0d, x16 %0d", e1, e4, e16);
        if (e1 + e4 + e16 == 0) $display("TB PASSED");
        else                    $display("TB FAILED");
        $finish;
    end

    initial begin
        #4000000;
        $display("ERROR: timeout");
        $display("TB FAILED");
        $finish;
    end
endmodule

module tb_p1b_link #(
    parameter N    = 1,
    parameter [63:0] SKEW = 64'h0,         // 4 bits of delay per lane (0-5, the RX deskews up to 6), lane 0 in [3:0]
    parameter SEED = 1
) (
    input  wire        clk,
    output reg         done,
    output reg  [31:0] errs
);
    localparam NW  = (N >= 4) ? N / 4 : 1;
    localparam WB  = 4 * NW;               // bytes per flit word
    localparam WPF = 256 / WB;             // words per flit
    localparam FOI = 2;                    // FLIT_OS_INT: 1b/1b slot every 4 flits

    reg         rst = 1'b1;
    reg  [2:0]  rate = `PCIE_RATE_64G;
    reg  [1:0]  tx_mode = `PCIE_TXM_EI;
    reg         lfsr_init = 1'b0, realign = 1'b0;
    reg         os_req = 1'b0;
    reg  [2:0]  os_kind = `PCIE_OS_TS1;
    reg         os_skp_ctl = 1'b0;
    // EQ fields (128b/130b layout) and 1b/1b TS form; x6-x9 = fields expected back
    reg  [7:0]  q6 = 8'h00, q7 = 8'h00, q8 = 8'h12;
    reg  [6:0]  q9 = 7'h05;
    reg  [1:0]  form = 2'd0;
    reg  [7:0]  x6 = 8'h00, x7 = 8'h00, x8 = 8'h00, x9 = 8'h00;
    wire        os_ack, skp_sent, data_active, tx_os_busy, tx_idle_sym, flit_fill, underrun;

    reg  [8*N-1:0] lane_num;
    reg  [3*N-1:0] lane_seed;
    integer li;
    initial for (li = 0; li < N; li = li + 1) begin
        lane_num[8*li +: 8] = li;
        lane_seed[3*li +: 3] = li % 8;
    end

    // ---------------- flit source ----------------
    reg         src_en = 1'b0;
    reg  [31:0] fid = 32'd1;               // number of the flit being sent
    reg  [5:0]  wi = 6'd0;                 // its next word
    wire        fo_ready;

    function [7:0] fbyte;
        input [31:0] id;
        input [7:0]  b;
        reg   [31:0] h;
        begin
            if (b < 8'd4) fbyte = id[8*b +: 8];
            else begin
                h = id * 32'h9E3779B1 + b * 32'h85EBCA77 + SEED;
                fbyte = h[23:16] ^ h[7:0];
            end
        end
    endfunction

    reg [32*NW-1:0] fo_data;
    integer fj;
    always @(*) begin
        for (fj = 0; fj < WB; fj = fj + 1)
            fo_data[8*fj +: 8] = fbyte(fid, wi * WB + fj);
    end

    always @(posedge clk) begin
        if (fo_ready) begin
            if (wi == WPF - 1) begin wi <= 6'd0; fid <= fid + 32'd1; end
            else wi <= wi + 6'd1;
        end
    end

    // ---------------- TX ----------------
    wire [8*N-1:0] t_d;
    wire [N-1:0]   t_k, t_v, t_bs, t_ei;
    wire [2*N-1:0] t_sh;

    pcie_pl_tx #(.NUM_LANES(N), .SKP_INT_128B(24), .FLIT_OS_INT(FOI)) u_tx (
        .clk(clk), .rst(rst),
        .rate(rate), .tx_mode(tx_mode), .scr_dis(1'b0), .lane_seed(lane_seed),
        .lfsr_init(lfsr_init), .skp_en(1'b1), .flush(1'b0), .flit_mode(1'b1),
        .os_req(os_req), .os_kind(os_kind), .os_skp_ctl(os_skp_ctl),
        .link_num(8'h2A), .link_pad(1'b0), .lane_num(lane_num), .lane_pad(1'b0),
        .n_fts(8'd0), .rate_id(8'h57), .train_ctl(8'h00), .ts_eq(1'b0),
        .eq_sym6({N{q6}}), .eq_sym7({N{q7}}), .eq_sym8({N{q8}}), .eq_sym9({N{q9}}), .ts1b_form(form),
        .os_ack(os_ack), .skp_sent(skp_sent), .data_active(data_active),
        .tx_os_busy(tx_os_busy), .tx_idle_sym(tx_idle_sym),
        .dl2pl_valid(1'b0), .dl2pl_data(32'd0), .dl2pl_keep(4'd0), .dl2pl_last(1'b0),
        .dl2pl_is_dllp(1'b0), .dl2pl_ready(),
        .fo_valid(src_en), .fo_data(fo_data), .fo_sof(wi == 6'd0), .fo_ready(fo_ready),
        .flit_fill(flit_fill),
        .lane_tx_data(t_d), .lane_tx_datak(t_k), .lane_tx_valid(t_v),
        .lane_tx_block_start(t_bs), .lane_tx_sync_hdr(t_sh), .lane_tx_elec_idle(t_ei),
        .err_underrun(underrun));

    // ---------------- byte-error injector (all lanes, TX side) ----------------
    reg         inj_arm = 1'b0;
    reg  [7:0]  inj_first;                 // first byte of the ordered set to hit
    reg  [63:0] inj_mask;                  // bytes 0..63 of it to change
    reg  [7:0]  inj_x;                     // XOR value
    reg         inj_on = 1'b0;
    reg  [5:0]  inj_cnt = 6'd0;
    reg         inj_done = 1'b0;           // pulse: an injection started
    wire        inj_hit = inj_arm && t_v[0] && t_bs[0] && t_sh[1:0] == `PCIE_SH_OS && t_d[7:0] == inj_first;
    wire [5:0]  inj_pos = inj_hit ? 6'd0 : inj_cnt;
    wire        inj_now = (inj_hit || inj_on) && inj_mask[inj_pos];

    always @(posedge clk) begin
        inj_done <= 1'b0;
        if (inj_hit) begin
            inj_arm <= 1'b0; inj_on <= 1'b1; inj_cnt <= 6'd1; inj_done <= 1'b1;
        end else if (inj_on && t_v[0]) begin
            if (inj_cnt == 6'd63) inj_on <= 1'b0;
            inj_cnt <= inj_cnt + 6'd1;
        end
    end

    // ---------------- channel: per-lane delay, slip ----------------
    reg  [3:0]     slip = 4'd0;
    wire [8*N-1:0] r_d;
    wire [N-1:0]   r_v;
    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_ch
            localparam integer DLY = (SKEW >> (4 * g)) & 7;
            reg [8:0] sr [0:31];
            integer   k;
            initial for (k = 0; k < 32; k = k + 1) sr[k] = 9'd0;
            always @(posedge clk) begin
                for (k = 31; k > 0; k = k - 1) sr[k] <= sr[k-1];
                sr[0] <= {t_v[g], t_d[8*g +: 8] ^ (inj_now ? inj_x : 8'h00)};
            end
            wire [8:0] o = sr[DLY + slip];
            assign r_v[g] = o[8];
            assign r_d[8*g +: 8] = o[7:0];
        end
    endgenerate

    // ---------------- RX ----------------
    wire [N-1:0]     os_valid, os_ok, os_bad, os_link_pad, os_lane_pad, os_ts_eq;
    wire [3*N-1:0]   os_kind_r;
    wire [8*N-1:0]   os_link, os_lane, os_s6, os_s7, os_s8, os_s9;
    wire [7:0]       os_nfts, os_rid, os_tctl;
    wire             fi_valid, fi_sof;
    wire [32*NW-1:0] fi_data;
    wire             aligned, ds_active, framing_err, rx_err, deskew_err, rx_sym, rx_idle;
    wire [N-1:0]     parity_err;

    pcie_pl_rx #(.NUM_LANES(N), .FLIT_OS_INT(FOI)) u_rx (
        .clk(clk), .rst(rst),
        .rate(rate), .scr_dis(1'b0), .lane_seed(lane_seed), .lfsr_init(lfsr_init),
        .realign(realign), .dsk_skp(1'b0), .flit_mode(1'b1),
        .lane_rx_data(r_d), .lane_rx_datak({N{1'b0}}), .lane_rx_valid(r_v),
        .lane_rx_block_start({N{1'b0}}), .lane_rx_sync_hdr({2*N{1'b0}}),
        .os_valid(os_valid), .os_kind(os_kind_r), .os_ok(os_ok), .os_bad(os_bad),
        .os_link(os_link), .os_link_pad(os_link_pad), .os_lane(os_lane), .os_lane_pad(os_lane_pad),
        .os_n_fts(os_nfts), .os_rate_id(os_rid), .os_train_ctl(os_tctl),
        .os_ts_eq(os_ts_eq), .os_sym6(os_s6), .os_sym7(os_s7), .os_sym8(os_s8), .os_sym9(os_s9),
        .pl2dl_valid(), .pl2dl_data(), .pl2dl_keep(), .pl2dl_last(), .pl2dl_is_dllp(),
        .pl2dl_err(), .pl2dl_nullified(),
        .fi_valid(fi_valid), .fi_data(fi_data), .fi_sof(fi_sof),
        .aligned(aligned), .ds_active(ds_active), .framing_err(framing_err), .rx_err(rx_err),
        .deskew_err(deskew_err), .parity_err(parity_err), .rx_sym(rx_sym), .rx_idle(rx_idle));

    // ---------------- ordered set monitor ----------------
    reg         allow_bad = 1'b0;          // unknown / broken ordered sets expected now
    reg         allow_fe  = 1'b0;          // a framing error expected now
    reg         allow_par = 1'b0;          // a data parity mismatch expected now
    integer     n_par = 0;
    integer     n_ts1, n_ts2, n_eie, n_eios, n_skp, n_sds, n_bad, n_fe, n_ts_bad, n_ts0 = 0, n_eqf = 0;
    integer     m;
    initial begin
        n_ts1 = 0; n_ts2 = 0; n_eie = 0; n_eios = 0; n_skp = 0; n_sds = 0; n_bad = 0;
        n_fe = 0; n_ts_bad = 0; errs = 0;
    end

    always @(posedge clk) if (!rst) begin
        for (m = 0; m < N; m = m + 1) begin
            if (os_bad[m]) begin
                n_bad = n_bad + 1;
                if (!allow_bad) begin
                    errs = errs + 1;
                    $display("ERROR: x%0d lane %0d unknown ordered set at %0t", N, m, $time);
                end
            end
            if (os_valid[m]) begin
                if (os_kind_r[3*m +: 3] == `PCIE_OS_TS0 ||
                    (form != 2'd0 && os_kind_r[3*m +: 3] == `PCIE_OS_TS1)) begin
                    // Recovery-form TS1 / TS0: the EQ fields
                    if (!os_ok[m] || os_s6[8*m +: 8] != x6 || os_s7[8*m +: 8] != x7 ||
                        os_s8[8*m +: 8] != x8 || os_s9[8*m +: 8] != x9 ||
                        (os_kind_r[3*m +: 3] == `PCIE_OS_TS1 && m == 0 && os_rid != 8'h57)) begin
                        n_eqf = n_eqf + 1;
                        if (!allow_bad) begin
                            errs = errs + 1;
                            $display("ERROR: x%0d lane %0d kind %0d ok %b EQ %h %h %h %h, expected %h %h %h %h at %0t",
                                     N, m, os_kind_r[3*m +: 3], os_ok[m], os_s6[8*m +: 8], os_s7[8*m +: 8],
                                     os_s8[8*m +: 8], os_s9[8*m +: 8], x6, x7, x8, x9, $time);
                        end
                    end
                end else if (os_kind_r[3*m +: 3] == `PCIE_OS_TS1 || os_kind_r[3*m +: 3] == `PCIE_OS_TS2) begin
                    if (!os_ok[m] || os_link[8*m +: 8] != 8'h2A || os_lane[8*m +: 8] != m ||
                        os_link_pad[m] || os_lane_pad[m] || (m == 0 && (os_rid != 8'h57 || os_tctl != 8'h00))) begin
                        n_ts_bad = n_ts_bad + 1;
                        if (!allow_bad) begin
                            errs = errs + 1;
                            $display("ERROR: x%0d lane %0d TS ok %b link %h lane %h s8 %h s9 %h at %0t", N, m,
                                     os_ok[m], os_link[8*m +: 8], os_lane[8*m +: 8], os_s8[8*m +: 8],
                                     os_s9[8*m +: 8], $time);
                        end
                    end
                end else if (!os_ok[m] && !allow_bad) begin
                    errs = errs + 1;
                    $display("ERROR: x%0d lane %0d ordered set kind %0d not ok at %0t", N, m,
                             os_kind_r[3*m +: 3], $time);
                end
            end
        end
        // lane 0 counts
        if (os_valid[0] && os_ok[0]) begin
            case (os_kind_r[2:0])
            `PCIE_OS_TS1:   n_ts1  = n_ts1 + 1;
            `PCIE_OS_TS2:   n_ts2  = n_ts2 + 1;
            `PCIE_OS_EIEOS: n_eie  = n_eie + 1;
            `PCIE_OS_EIOS:  n_eios = n_eios + 1;
            `PCIE_OS_SKP:   n_skp  = n_skp + 1;
            `PCIE_OS_SDS:   n_sds  = n_sds + 1;
            `PCIE_OS_TS0:   n_ts0  = n_ts0 + 1;
            default: ;
            endcase
        end
        if (framing_err) begin
            n_fe = n_fe + 1;
            if (!allow_fe) begin
                errs = errs + 1;
                $display("ERROR: x%0d framing error at %0t", N, $time);
            end
        end
        if (|parity_err) begin
            n_par = n_par + 1;
            if (!allow_par || parity_err != {N{1'b1}}) begin
                errs = errs + 1;
                $display("ERROR: x%0d data parity mismatch %b at %0t", N, parity_err, $time);
            end
        end
        if (deskew_err) begin
            errs = errs + 1;
            $display("ERROR: x%0d deskew error at %0t", N, $time);
        end
        if (underrun) begin
            errs = errs + 1;
            $display("ERROR: x%0d TX underrun at %0t", N, $time);
        end
    end

    // ---------------- flit checker ----------------
    reg  [7:0]  fbuf [0:255];
    integer     fn = 0;                    // bytes collected
    integer     n_good = 0, n_idle = 0, n_gap = 0;
    reg  [31:0] last_id = 32'd0;
    reg         allow_gap = 1'b0;
    integer     q, nz, bad_b;
    reg  [31:0] rid;

    always @(posedge clk) if (!rst && fi_valid) begin
        if (fi_sof) fn = 0;
        for (q = 0; q < WB; q = q + 1) begin
            if (fn < 256) fbuf[fn] = fi_data[8*q +: 8];
            fn = fn + 1;
        end
        if (fn == 256) begin
            nz = 0;
            for (q = 0; q < 256; q = q + 1) if (fbuf[q] != 8'h00) nz = nz + 1;
            if (nz == 0) n_idle = n_idle + 1;
            else begin
                rid = {fbuf[3], fbuf[2], fbuf[1], fbuf[0]};
                bad_b = 0;
                for (q = 4; q < 256; q = q + 1) if (fbuf[q] != fbyte(rid, q)) bad_b = bad_b + 1;
                if (bad_b != 0) begin
                    errs = errs + 1;
                    $display("ERROR: x%0d flit %0d: %0d bytes wrong at %0t", N, rid, bad_b, $time);
                end else if (rid != last_id + 32'd1) begin
                    if (allow_gap && rid > last_id) n_gap = n_gap + 1;
                    else begin
                        errs = errs + 1;
                        $display("ERROR: x%0d flit %0d after %0d at %0t", N, rid, last_id, $time);
                    end
                end
                if (bad_b == 0) begin last_id = rid; n_good = n_good + 1; end
            end
            fn = 0;
        end
    end

    // ---------------- sequence helpers ----------------
    task send;
        input [2:0] kd;
        input       ctl;
        begin
            os_kind = kd; os_skp_ctl = ctl; os_req = 1'b1;
            @(posedge clk);
            while (!os_ack) @(posedge clk);
            os_req = 1'b0;
        end
    endtask

    task sendn;
        input [2:0] kd;
        input integer n;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) send(kd, 1'b0);
        end
    endtask

    task arm;
        input [7:0]  first;
        input [63:0] mask;
        input [7:0]  x;
        begin
            inj_first = first; inj_mask = mask; inj_x = x; inj_arm = 1'b1;
        end
    endtask

    task wait_inj;                         // until the armed injection has started
        integer t;
        begin
            t = 0;
            while (inj_arm && t < 400000) begin @(posedge clk); t = t + 1; end
            if (inj_arm) begin
                errs = errs + 1; inj_arm = 1'b0;
                $display("ERROR: x%0d injection never matched (first byte %h)", N, inj_first);
            end
        end
    endtask

    task wait_flits;                       // until n more good flits arrived
        input integer n;
        integer t, n0;
        begin
            n0 = n_good; t = 0;
            while (n_good < n0 + n && t < 400000) begin @(posedge clk); t = t + 1; end
            if (n_good < n0 + n) begin
                errs = errs + 1;
                $display("ERROR: x%0d only %0d of %0d flits arrived", N, n_good - n0, n);
            end
        end
    endtask

    task start_stream;                     // SDS sequence, Control SKP, Data Stream
        begin
            send(`PCIE_OS_SDS, 1'b0);
            send(`PCIE_OS_SKP, 1'b1);
            tx_mode = `PCIE_TXM_DATA;
            src_en = 1'b1;
        end
    endtask

    task end_stream;                       // Recovery-like: TS1 request ends the stream with EIEOS
        integer t;
        begin
            tx_mode = `PCIE_TXM_OS;
            send(`PCIE_OS_TS1, 1'b0);
            src_en = 1'b0;
            sendn(`PCIE_OS_TS1, 7);
            t = 0;
            while (ds_active && t < 1000) begin @(posedge clk); t = t + 1; end
            if (ds_active) begin
                errs = errs + 1;
                $display("ERROR: x%0d Data Stream still active after the EIEOS", N);
            end
        end
    endtask

    task expect_ge;
        input integer got, want;
        input [8*40-1:0] what;
        begin
            if (got < want) begin
                errs = errs + 1;
                $display("ERROR: x%0d %0s: %0d, expected at least %0d", N, what, got, want);
            end
        end
    endtask

    // ---------------- the sequence ----------------
    integer a_ts1, a_ts2, a_eie, a_eios, a_skp, a_fe, a_sds, a_bad, t0;
    initial begin
        done = 1'b0;
        repeat (10) @(posedge clk);
        rst = 1'b0;
        @(posedge clk);
        lfsr_init = 1'b1; realign = 1'b1;
        @(posedge clk);
        lfsr_init = 1'b0; realign = 1'b0;
        tx_mode = `PCIE_TXM_OS;

        // ---- A: alignment and training sets ----
        send(`PCIE_OS_EIEOS, 1'b0);
        sendn(`PCIE_OS_TS1, 16);
        send(`PCIE_OS_EIEOS, 1'b0);
        sendn(`PCIE_OS_TS2, 16);
        repeat (200) @(posedge clk);
        expect_ge(n_ts1, 14, "A: TS1 received");
        expect_ge(n_ts2, 16, "A: TS2 received");
        expect_ge(n_eie, 1, "A: EIEOS received");
        expect_ge(n_skp, 1, "A: SKP received");
        if (!aligned) begin errs = errs + 1; $display("ERROR: x%0d lanes not deskewed", N); end

        // ---- B: bit errors outside a Data Stream ----
        a_ts1 = n_ts1; a_eie = n_eie; a_eios = n_eios; a_skp = n_skp;
        arm(`PCIE_OS1B_TS1, 64'h1, 8'h40);              // Symbol 0
        sendn(`PCIE_OS_TS1, 2);
        wait_inj;
        arm(`PCIE_OS1B_TS1, 64'h8, 8'h21);              // Symbol 3: first half bad
        sendn(`PCIE_OS_TS1, 2);
        wait_inj;
        sendn(`PCIE_OS_TS1, 2);
        arm(8'h00, 64'h0E0E, 8'h18);                    // EIEOS bytes 1-3, 9-11
        send(`PCIE_OS_EIEOS, 1'b0);
        wait_inj;
        sendn(`PCIE_OS_TS1, 2);
        arm(`PCIE_OS1B_EIOS0, 64'h0E0E, 8'h33);         // EIOS bytes 1-3, 9-11
        send(`PCIE_OS_EIOS, 1'b0);
        wait_inj;
        arm(`PCIE_OS1B_SKP0, 64'h0B, 8'h81);            // SKP bytes 0, 1, 3 (Symbol 8 still SKP)
        t0 = 0;
        while (inj_arm && t0 < 20000) begin
            send(`PCIE_OS_TS1, 1'b0); t0 = t0 + 1;
        end
        wait_inj;
        sendn(`PCIE_OS_TS1, 4);
        repeat (200) @(posedge clk);
        expect_ge(n_ts1 - a_ts1, 12, "B: TS1 with errors");
        expect_ge(n_eie - a_eie, 1, "B: EIEOS with errors");
        expect_ge(n_eios - a_eios, 1, "B: EIOS with errors");
        expect_ge(n_skp - a_skp, 1, "B: SKP with errors");

        // ---- C: Data Stream ----
        a_sds = n_sds; a_skp = n_skp;
        start_stream;
        wait_flits(16);
        if (!ds_active) begin errs = errs + 1; $display("ERROR: x%0d no Data Stream", N); end
        // slot SKP: 3 bad bytes in chunk 0, one in SKP_END, Port Parity copy 0 flipped
        arm(`PCIE_OS1B_SKP0, 64'h0000_0001_0200_0016, 8'h02);
        wait_inj;
        wait_flits(16);
        // slot SKP with three of the four Port Parity copies flipped: mismatch on every lane
        allow_par = 1'b1; a_fe = n_par;
        arm(`PCIE_OS1B_SKP0, 64'h0000_0025_0000_0000, 8'h22);
        wait_inj;
        wait_flits(8);
        allow_par = 1'b0;
        expect_ge(n_par - a_fe, 1, "C: parity mismatch seen");
        wait_flits(8);
        expect_ge(n_sds - a_sds, 2, "C: SDS blocks");
        expect_ge(n_skp - a_skp, 8, "C: SKP in the stream");

        // ---- D: end of the stream ----
        a_eie = n_eie; a_ts1 = n_ts1;
        end_stream;
        repeat (300) @(posedge clk);
        expect_ge(n_eie - a_eie, 1, "D: EIEOS at stream end");
        expect_ge(n_ts1 - a_ts1, 6, "D: TS1 after the stream");

        // ---- E: SDS with a broken set; framing error at a slot ----
        a_fe = n_fe; a_sds = n_sds;
        arm(`PCIE_OS1B_SDS, 64'h10, 8'h44);              // first SDS block, set 1
        start_stream;
        wait_inj;
        wait_flits(8);
        expect_ge(n_sds - a_sds, 2, "E: SDS blocks");
        allow_fe = 1'b1; allow_bad = 1'b1; allow_gap = 1'b1;
        arm(`PCIE_OS1B_SKP0, 64'h0F, 8'h5A);             // only 4 of 8 bytes left
        wait_inj;
        t0 = 0;
        while (n_fe == a_fe && t0 < 2000) begin @(posedge clk); t0 = t0 + 1; end
        expect_ge(n_fe - a_fe, 1, "E: framing error");
        repeat (50) @(posedge clk);
        if (ds_active) begin errs = errs + 1; $display("ERROR: x%0d stream kept after framing error", N); end
        a_ts1 = n_ts1;
        end_stream;
        repeat (300) @(posedge clk);
        allow_fe = 1'b0; allow_bad = 1'b0;
        sendn(`PCIE_OS_TS1, 4);
        repeat (200) @(posedge clk);
        expect_ge(n_ts1 - a_ts1, 6, "E: TS1 after recovery");

        // ---- F: clean stream again ----
        start_stream;
        wait_flits(24);
        allow_gap = 1'b0;
        wait_flits(8);
        end_stream;
        repeat (200) @(posedge clk);

        // ---- G: byte slip, realign on EIEOS ----
        allow_bad = 1'b1;
        sendn(`PCIE_OS_TS1, 2);
        slip = slip + 4'd1;
        sendn(`PCIE_OS_TS1, 6);
        a_bad = n_bad + n_ts_bad;
        send(`PCIE_OS_EIEOS, 1'b0);
        sendn(`PCIE_OS_TS1, 2);
        repeat (100) @(posedge clk);
        allow_bad = 1'b0;
        a_ts1 = n_ts1;
        sendn(`PCIE_OS_TS1, 8);
        repeat (200) @(posedge clk);
        expect_ge(a_bad, 1, "G: blocks lost by the slip");
        expect_ge(n_ts1 - a_ts1, 8, "G: TS1 after realign");

        // ---- H: Recovery-form TS1 and TS0 (G13) ----
        // TS1, Equalization Bytes 0-3: Use Preset, P4, Reset EIEOS, EC 10b; pre 5, cursor 44, Reject, post 7
        form = 2'd2;
        q6 = 8'hA6; q7 = 8'h05; q8 = 8'h2C; q9 = 7'h47;
        x6 = 8'hA6; x7 = 8'h05; x8 = 8'h2C; x9 = 8'h47;
        a_ts1 = n_ts1;
        sendn(`PCIE_OS_TS1, 4);
        repeat (100) @(posedge clk);
        expect_ge(n_ts1 - a_ts1, 4, "H: Recovery-form TS1");
        // TS0 Phase 1: P7, EC 01b, FS 24, LF 8
        q6 = 8'h39; q7 = 8'h18; q8 = 8'h08; q9 = 7'h05;
        x6 = 8'h39; x7 = 8'h18; x8 = 8'h08; x9 = 8'h00;
        a_ts1 = n_ts0;
        sendn(`PCIE_OS_TS0, 4);
        repeat (100) @(posedge clk);
        expect_ge(n_ts0 - a_ts1, 4, "H: TS0 Phase 1");
        // TS0 Phase 2 preset request: Use Preset, P9, Reset EIEOS, EC 10b, pre 3, post 5 (no cursor)
        q6 = 8'hCE; q7 = 8'h03; q8 = 8'h14; q9 = 7'h05;
        x6 = 8'hCE; x7 = 8'h03; x8 = 8'h00; x9 = 8'h05;
        a_ts1 = n_ts0;
        sendn(`PCIE_OS_TS0, 4);
        repeat (100) @(posedge clk);
        expect_ge(n_ts0 - a_ts1, 4, "H: TS0 Phase 2");
        // TS0 Phase 3 coefficients: EC 11b, pre 4, cursor 35, post 17 (preset field reads Fh)
        q6 = 8'h03; q7 = 8'h04; q8 = 8'h23; q9 = 7'h11;
        x6 = 8'h7B; x7 = 8'h04; x8 = 8'h23; x9 = 8'h11;
        a_ts1 = n_ts0;
        sendn(`PCIE_OS_TS0, 4);
        // one odd bit of Symbol 3 broken: the first half fails its parity, the second is used
        arm(8'h33, 64'h8, 8'h80);
        send(`PCIE_OS_TS0, 1'b0);
        wait_inj;
        sendn(`PCIE_OS_TS0, 2);
        repeat (100) @(posedge clk);
        expect_ge(n_ts0 - a_ts1, 7, "H: TS0 Phase 3 (one with a broken first half)");
        form = 2'd0;

        $display("x%0d: flits %0d (gaps %0d, IDLE %0d); lane 0: TS1 %0d TS2 %0d TS0 %0d EIEOS %0d EIOS %0d SKP %0d SDS %0d; EQ field mismatches %0d, unknown %0d, framing errors %0d, parity mismatches %0d; errors %0d",
                 N, n_good, n_gap, n_idle, n_ts1, n_ts2, n_ts0, n_eie, n_eios, n_skp, n_sds, n_eqf, n_bad + n_ts_bad, n_fe, n_par, errs);
        done = 1'b1;
    end
endmodule
`default_nettype wire
