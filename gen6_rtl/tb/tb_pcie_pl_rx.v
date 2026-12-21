// =============================================================================
// tb_pcie_pl_rx.v - self-checking test for pcie_pl_rx
//
// pcie_pl_tx (verified in step 3) drives a lane channel that adds a different
// delay (skew) on every lane, and pcie_pl_rx receives it. The DL beats out of
// the RX must equal the beats put into the TX. Four copies: x1; x4 with
// lane skews 0 / 3 / 1 / 5 Symbol Times; x8 and x16 (Gen6 step G2) with
// skews of 0 to 5 Symbol Times. At x8 / x16 several packets share a Symbol
// Time, so PAD (8b/10b) and IDL-after-packet (128b/130b) are exercised.
//
// Phases, each at 2.5, 8.0, 16.0 and 32.0 GT/s
//   1. TS1 x2 (each lane reports its own Lane number), SDS at 128b/130b,
//      Data Stream with random TLPs and DLLPs and SKPs: every beat equal,
//      no error, deskew locked, Data Parity matches at every SKP
//   2. error injection:
//      8b/10b    a D symbol inside a TLP turned into a K symbol: rx_err, the
//                TLP is closed with pl2dl_err, traffic continues
//      128b/130b a bit flipped in a TLP byte: that packet differs, and the
//                next SKP reports parity_err on Lane 0
//      128b/130b a bit flipped in an IDL Token: framing_err, the Data Stream
//                stops; after EIEOS, TS1 and SDS it runs again
//      128b/130b a Length bit flipped in an STP Token: Frame CRC / Frame
//                Parity framing_err, the TLP is dropped, restart as above
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_pl_rx;

    reg clk = 0;
    always #2 clk = ~clk;

    wire        done1, done4, done8, done16;
    wire [31:0] err1, err4, err8, err16;

    tb_pcie_pl_rx_unit #(.N(1),  .SKEW(64'h0)) u_x1 (.clk(clk), .done(done1), .errs(err1));
    tb_pcie_pl_rx_unit #(.N(4),  .SKEW(64'h5130)) u_x4 (.clk(clk), .done(done4), .errs(err4));
    tb_pcie_pl_rx_unit #(.N(8),  .SKEW(64'h50425130)) u_x8 (.clk(clk), .done(done8), .errs(err8));
    tb_pcie_pl_rx_unit #(.N(16), .SKEW(64'h4535240150425130)) u_x16 (.clk(clk), .done(done16), .errs(err16));

    initial begin
        wait (done1 && done4 && done8 && done16);
        #20;
        $display("x1 errors %0d, x4 errors %0d, x8 errors %0d, x16 errors %0d", err1, err4, err8, err16);
        if (err1 + err4 + err8 + err16 == 0) $display("TB PASSED");
        else                        $display("TB FAILED: %0d errors", err1 + err4 + err8 + err16);
        $finish;
    end

    initial begin
        #6000000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule

// -----------------------------------------------------------------------------
module tb_pcie_pl_rx_unit #(
    parameter N    = 1,
    parameter [63:0] SKEW = 64'h0     // 4 bits of delay per lane, lane 0 in [3:0]
) (
    input  wire        clk,
    output reg         done,
    output reg  [31:0] errs
);
    reg rst = 1;

    initial errs = 0;
    task fail;
        input [8*64-1:0] msg;
        begin
            errs = errs + 1;
            if (errs < 20) $display("ERROR x%0d: %0s at %0t", N, msg, $time);
        end
    endtask

    // ---------------- TX ----------------
    reg  [2:0]  rate = `PCIE_RATE_2G5;
    reg  [1:0]  tx_mode = `PCIE_TXM_EI;
    reg         lfsr_init = 0, skp_en = 0, realign = 0;
    reg         os_req = 0;
    reg  [2:0]  os_kind = 0;
    reg         dv = 0, dlast = 0, ddllp = 0;
    reg  [31:0] dd = 0;
    reg  [3:0]  dk = 0;
    wire        dready, os_ack, skp_sent, data_active, underrun;
    wire [8*N-1:0] t_d;
    wire [N-1:0]   t_k, t_v, t_bs, t_ei;
    wire [2*N-1:0] t_sh;

    reg [3*N-1:0] seeds;
    reg [8*N-1:0] lnums;
    integer li;
    initial for (li = 0; li < N; li = li + 1) begin
        seeds[3*li +: 3] = li;
        lnums[8*li +: 8] = li;
    end

    pcie_pl_tx #(.NUM_LANES(N), .PB_AW(6), .SKP_INT_8B(150), .SKP_INT_128B(12)) tx (
        .clk(clk), .rst(rst),
        .rate(rate), .tx_mode(tx_mode), .scr_dis(1'b0), .lane_seed(seeds),
        .lfsr_init(lfsr_init), .skp_en(skp_en), .flush(1'b0), .flit_mode(1'b0),
        .fo_valid(1'b0), .fo_data({((N >= 4) ? N / 4 : 1){32'h0}}), .fo_sof(1'b0), .fo_ready(), .flit_fill(),
        .os_req(os_req), .os_kind(os_kind), .os_skp_ctl(1'b0), .link_num(8'h00), .link_pad(1'b0),
        .lane_num(lnums), .lane_pad(1'b0), .n_fts(8'h20), .rate_id(8'h1E),
        .train_ctl(8'h00), .ts_eq(1'b0), .eq_sym6({N{8'h00}}), .eq_sym7({N{8'h00}}),
        .eq_sym8({N{8'h00}}), .eq_sym9({N{7'h00}}), .ts1b_form(2'd0),
        .os_ack(os_ack), .skp_sent(skp_sent), .data_active(data_active),
        .dl2pl_valid(dv), .dl2pl_data(dd), .dl2pl_keep(dk), .dl2pl_last(dlast),
        .dl2pl_is_dllp(ddllp), .dl2pl_ready(dready),
        .lane_tx_data(t_d), .lane_tx_datak(t_k), .lane_tx_valid(t_v),
        .lane_tx_block_start(t_bs), .lane_tx_sync_hdr(t_sh), .lane_tx_elec_idle(t_ei),
        .err_underrun(underrun));

    // ---------------- channel: injection + per-lane skew ----------------
    reg         inj_k = 0, inj_flip = 0;     // armed by the stimulus
    reg         inj_now = 0;
    reg         tb_inj_idl = 0, idl_now = 0;
    reg         tb_inj_tok = 0, tok_q1 = 0, tok_now = 0;
    integer     n_inj = 0;
    reg  [12:0] ch_in [0:3];                 // {v, sh, bs, k, data}
    wire [8*N-1:0] c_d;
    wire [N-1:0]   c_k, c_v, c_bs;
    wire [2*N-1:0] c_sh;

    // inject on the clock after the TX word stage shows a TLP word that is
    // neither the STP / sequence word nor the last two
    always @(posedge clk)
        inj_now <= (inj_k || inj_flip) && tx.fw_v && tx.ph == 2'd0 && tx.fw_s0_mid &&
                   !tx.g_lane[0].o_v;

    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_ch
            localparam integer DLY = (SKEW >> (4 * g)) & 15;
            reg  [12:0] sr [0:15];
            reg  [12:0] in_e;
            integer s;
            always @(*) begin
                in_e = {t_v[g], t_sh[2*g +: 2], t_bs[g], t_k[g], t_d[8*g +: 8]};
                if (g == 0 && inj_now && t_v[0]) begin
                    if (inj_k)    in_e[8:0] = {1'b1, `PCIE_K_FTS};
                    if (inj_flip) in_e[0]   = ~in_e[0];
                end
                if (g == 0 && idl_now && t_v[0]) in_e[0] = ~in_e[0];
                if (g == 0 && tok_now && t_v[0]) in_e[4] = ~in_e[4];     // STP Length[0]
            end
            always @(posedge clk) begin
                sr[0] <= in_e;
                for (s = 1; s < 16; s = s + 1) sr[s] <= sr[s-1];
            end
            wire [12:0] o_e = (DLY == 0) ? in_e : sr[(DLY == 0) ? 0 : DLY - 1];
            assign c_v[g]          = o_e[12];
            assign c_sh[2*g +: 2]  = o_e[11:10];
            assign c_bs[g]         = o_e[9];
            assign c_k[g]          = o_e[8];
            assign c_d[8*g +: 8]   = o_e[7:0];
        end
    endgenerate

    always @(posedge clk) if (inj_now && t_v[0]) begin
        n_inj = n_inj + 1;
        inj_k <= 1'b0; inj_flip <= 1'b0;
    end

    // ---------------- RX (DUT) ----------------
    wire [N-1:0]   o_valid, o_ok, o_bad, o_lpad, o_kpad;
    wire [3*N-1:0] o_kind;
    wire [8*N-1:0] o_link, o_lane;
    wire           r_v, r_last, r_dllp, r_err, r_null;
    wire [31:0]    r_d;
    wire [3:0]     r_keep;
    wire           aligned, ds_active, framing_err, rx_err, deskew_err;
    wire [N-1:0]   parity_err;

    pcie_pl_rx #(.NUM_LANES(N)) dut (
        .clk(clk), .rst(rst), .rate(rate), .scr_dis(1'b0), .lane_seed(seeds),
        .lfsr_init(lfsr_init), .realign(realign), .dsk_skp(1'b0), .flit_mode(1'b0),
        .fi_valid(), .fi_data(), .fi_sof(),
        .lane_rx_data(c_d), .lane_rx_datak(c_k), .lane_rx_valid(c_v),
        .lane_rx_block_start(c_bs), .lane_rx_sync_hdr(c_sh),
        .os_valid(o_valid), .os_kind(o_kind), .os_ok(o_ok), .os_bad(o_bad),
        .os_link(o_link), .os_link_pad(o_kpad), .os_lane(o_lane), .os_lane_pad(o_lpad),
        .os_n_fts(), .os_rate_id(), .os_train_ctl(), .os_ts_eq(),
        .os_sym6(), .os_sym7(), .os_sym8(), .os_sym9(),
        .pl2dl_valid(r_v), .pl2dl_data(r_d), .pl2dl_keep(r_keep), .pl2dl_last(r_last),
        .pl2dl_is_dllp(r_dllp), .pl2dl_err(r_err), .pl2dl_nullified(r_null),
        .aligned(aligned), .ds_active(ds_active), .framing_err(framing_err),
        .rx_err(rx_err), .deskew_err(deskew_err), .parity_err(parity_err));

    // ---------------- expected beats ----------------
    reg  [37:0] eb [0:32767];               // {dllp, last, keep, data}
    integer     e_pk [0:2047];              // first beat of each packet
    integer     n_eb = 0, n_ep = 0, rp_pk = 0;
    reg  [37:0] rb [0:1023];
    integer     n_rb = 0;
    integer     n_bad_pkt = 0, n_mis_pkt = 0, n_ok_pkt = 0;
    integer     n_rx_err = 0, n_fe = 0, n_par = 0, n_dsk = 0, n_ts1 = 0;
    integer     j3, base, cnt;
    reg         same;

    always @(posedge clk) if (!rst) begin
        if (rx_err) n_rx_err = n_rx_err + 1;
        if (framing_err) n_fe = n_fe + 1;
        if (parity_err[0]) n_par = n_par + 1;
        if (|parity_err[N-1:0] & ~1) fail("parity_err on a clean lane");
        if (deskew_err) n_dsk = n_dsk + 1;
        if (underrun) fail("TX underrun");
        if (dut.bf_ovf) fail("RX beat FIFO overflow");
        for (j3 = 0; j3 < N; j3 = j3 + 1)
            if (o_valid[j3] && o_kind[3*j3 +: 3] == `PCIE_OS_TS1) begin
                if (!o_ok[j3] || o_lane[8*j3 +: 8] !== j3) fail("TS1 Lane number");
                if (j3 == 0) n_ts1 = n_ts1 + 1;
            end
        if (r_v) begin
            if (r_null) fail("unexpected nullified TLP");
            rb[n_rb] = {r_dllp, r_last, r_keep, r_d};
            n_rb = n_rb + 1;
            if (r_last) begin
                if (rp_pk >= n_ep) fail("packet not sent");
                else if (r_err) begin
                    n_bad_pkt = n_bad_pkt + 1;     // closed by the PL as bad
                    rp_pk = rp_pk + 1;
                end else begin
                    base = e_pk[rp_pk];
                    cnt  = ((rp_pk + 1 < n_ep) ? e_pk[rp_pk + 1] : n_eb) - base;
                    same = (cnt == n_rb);
                    for (j3 = 0; j3 < n_rb && same; j3 = j3 + 1)
                        if (rb[j3] !== eb[base + j3]) same = 0;
                    if (same) n_ok_pkt = n_ok_pkt + 1;
                    else      n_mis_pkt = n_mis_pkt + 1;
                    rp_pk = rp_pk + 1;
                end
                n_rb = 0;
            end
        end
    end

    // ---------------- DL driver ----------------
    reg [11:0] seq_ctr = 12'h3F8;

    task beat;
        input [31:0] d; input [3:0] k; input l; input dl;
        reg r;
        begin
            eb[n_eb] = {dl, l, k, d}; n_eb = n_eb + 1;
            r = 0;
            while (!r) begin
                @(negedge clk);
                dv = 1; dd = d; dk = k; dlast = l; ddllp = dl;
                r = dready;
                @(posedge clk);
            end
            @(negedge clk);
            dv = 0;
        end
    endtask

    task send_tlp;
        input integer ndw;
        integer j;
        begin
            e_pk[n_ep] = n_eb; n_ep = n_ep + 1;
            beat({4'h0, seq_ctr, 16'h0}, 4'b1100, 1'b0, 1'b0);
            for (j = 0; j < ndw; j = j + 1)
                beat($random, 4'b1111, j == ndw - 1, 1'b0);
            seq_ctr = seq_ctr + 12'd1;
        end
    endtask

    task send_dllp;
        reg [15:0] c;
        begin
            c = $random;
            e_pk[n_ep] = n_eb; n_ep = n_ep + 1;
            beat($random, 4'b1111, 1'b0, 1'b1);
            beat({c, 16'h0}, 4'b1100, 1'b1, 1'b1);
        end
    endtask

    task traffic;
        input integer npk;
        integer j;
        begin
            for (j = 0; j < npk; j = j + 1) begin
                if ($random % 3 == 0) send_dllp;
                else send_tlp(4 + ({$random} % 16));   // >= 3 header DWs + LCRC
                if ($random % 4 == 0) repeat ({$random} % 30) @(negedge clk);
            end
            j = 0;
            while (rp_pk < n_ep && j < 20000) begin @(posedge clk); j = j + 1; end
            if (rp_pk != n_ep) fail("packets missing");
        end
    endtask

    task req_os;
        input [2:0] kd;
        begin
            @(negedge clk); os_req = 1; os_kind = kd;
            @(posedge clk);
            while (!os_ack) @(posedge clk);
            @(negedge clk); os_req = 0;
        end
    endtask

    // start a Data Stream: TS1 x2 (+ SDS), DATA mode
    task start_ds;
        input [2:0] r;
        begin
            tx_mode = `PCIE_TXM_OS; skp_en = 1;
            req_os(`PCIE_OS_TS1);
            req_os(`PCIE_OS_TS1);
            if (r >= `PCIE_RATE_8G) req_os(`PCIE_OS_SDS);
            @(negedge clk); tx_mode = `PCIE_TXM_DATA;
            repeat (40) @(negedge clk);
            if (!aligned) fail("not deskewed");
        end
    endtask

    task stop_ds;
        input [2:0] r;
        begin
            req_os((r >= `PCIE_RATE_8G) ? `PCIE_OS_EIEOS : `PCIE_OS_EIOS);
            @(negedge clk); tx_mode = `PCIE_TXM_OS;
            repeat (40) @(negedge clk);
        end
    endtask

    task phase;
        input [2:0] r;
        integer lim, fe0, par0, bad0, mis0, re0, ts0;
        begin
            @(negedge clk);
            tx_mode = `PCIE_TXM_EI; skp_en = 0;
            lim = 0;
            while (lim < 8) begin @(negedge clk); lim = (|t_v || |c_v) ? 0 : lim + 1; end
            rate = r; lfsr_init = 1; realign = 1;
            @(negedge clk); lfsr_init = 0; realign = 0;
            ts0 = n_ts1;
            start_ds(r);
            if (n_ts1 - ts0 < 2) fail("TS1 not reported");

            // ---- 1. clean traffic ----
            fe0 = n_fe; par0 = n_par; bad0 = n_bad_pkt; mis0 = n_mis_pkt; re0 = n_rx_err;
            traffic(40);
            repeat (300) @(negedge clk);           // let SKPs with parity pass
            if (n_fe != fe0 || n_par != par0 || n_bad_pkt != bad0 || n_mis_pkt != mis0 ||
                n_rx_err != re0 || n_dsk != 0)
                fail("errors on clean traffic");
            if (r >= `PCIE_RATE_8G && !ds_active) fail("Data Stream not active");

            // ---- 2. error injection ----
            if (r < `PCIE_RATE_8G) begin
                inj_k = 1;
                traffic(12);
                if (n_inj == 0) fail("8b injection did not happen");
                if (n_rx_err == re0) fail("no rx_err for K symbol in TLP");
                if (n_bad_pkt != bad0 + 1) fail("bad TLP not closed with pl2dl_err");
                if (n_mis_pkt != mis0) fail("packet mismatch after 8b error");
            end else begin
                inj_flip = 1;
                traffic(12);
                repeat (400) @(negedge clk);
                if (n_inj == 0) fail("flip injection did not happen");
                if (n_mis_pkt != mis0 + 1) fail("flipped packet not seen");
                // 8.0 GT/s: every SKP resets the parity, so one report; 16.0 GT/s and
                // up: only a Control SKP resets it, so a Standard SKP before it may
                // report the same error again
                if (r == `PCIE_RATE_8G ? (n_par != par0 + 1) : (n_par < par0 + 1 || n_par > par0 + 2))
                    fail("parity_err count");
                if (n_fe != fe0) fail("framing error on payload flip");
                // flip an IDL: framing error, stream stops
                fe0 = n_fe;
                @(negedge clk); tb_inj_idl = 1'b1;
                lim = 0;
                while (n_fe == fe0 && lim < 400) begin @(negedge clk); lim = lim + 1; end
                tb_inj_idl = 1'b0;
                if (n_fe != fe0 + 1) fail("no framing error for bad IDL");
                repeat (4) @(negedge clk);
                if (ds_active) fail("Data Stream still active after framing error");
                stop_ds(r);
                start_ds(r);
                if (!ds_active) fail("Data Stream not restarted by SDS");
                traffic(10);
                if (n_mis_pkt != mis0 + 1) fail("packets wrong after restart");
                // corrupt an STP Token (Length bit): Frame CRC / Parity error
                fe0 = n_fe;
                tb_inj_tok = 1'b1;
                send_tlp(6);
                lim = 0;
                while (n_fe == fe0 && lim < 400) begin @(negedge clk); lim = lim + 1; end
                if (n_fe != fe0 + 1) fail("no framing error for bad STP Token");
                repeat (40) @(negedge clk);
                if (ds_active) fail("Data Stream still active after bad STP Token");
                rp_pk = n_ep;                     // that TLP is lost
                n_rb = 0;
                stop_ds(r);
                start_ds(r);
                traffic(6);
                if (n_mis_pkt != mis0 + 1) fail("packets wrong after STP restart");
            end
            stop_ds(r);
            $display("x%0d rate %0d: %0d packets ok, %0d closed bad, %0d differ, rx_err %0d, framing %0d, parity %0d",
                     N, r, n_ok_pkt, n_bad_pkt, n_mis_pkt, n_rx_err, n_fe, n_par);
        end
    endtask

    // IDL flip: armed by the stimulus, fires on an idle word
    // STP Token flip: the word stage loads the first word of a packet (its
    // token) at this edge; its byte 0 leaves the scrambler two clocks later
    always @(posedge clk) begin
        tok_q1  <= tb_inj_tok && tx.load && tx.n_s0_tok && rate >= `PCIE_RATE_8G;
        tok_now <= tok_q1;
        if (tok_now) tb_inj_tok <= 1'b0;
    end
    always @(posedge clk) begin
        idl_now <= tb_inj_idl && tx.fw_v && tx.ph == 2'd0 && !tx.in_pkt &&
                   tx.fw_idl && !tx.g_lane[0].o_v &&
                   tx.bc != 4'd0 && rate >= `PCIE_RATE_8G;
    end

    initial begin
        done = 0;
        repeat (4) @(posedge clk);
        @(negedge clk) rst = 0;
        repeat (4) @(negedge clk);
        phase(`PCIE_RATE_2G5);
        phase(`PCIE_RATE_8G);
        phase(`PCIE_RATE_16G);
        phase(`PCIE_RATE_32G);
        if (n_ts1 < 8) fail("TS1 count");
        done = 1;
    end

endmodule

`default_nettype wire
