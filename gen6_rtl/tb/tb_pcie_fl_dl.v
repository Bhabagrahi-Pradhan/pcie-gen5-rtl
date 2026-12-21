// =============================================================================
// tb_pcie_fl_dl.v - self-checking test for pcie_fl_dl (Gen6 step G9)
//
// Two Flit Mode DL stacks, A and B, joined by a link model with latency and
// error injection (as tb_pcie_fl_retry), one unit per width (x2, x4, x16).
// A TL model on each side: a sender behind pcie_tl_fc_gate (fc_lim_* /
// fc_inf from its DL) and a sink with random back-pressure that releases
// the credits of each TLP some time after taking it (fc_rel_*).
//   * bring-up: Configuration.Idle (IDLE Flit Handshake), L0; DL_Feature
//     (Data Link Feature DLLPs in DLP 2..5), DL_Init with six InitFC1 /
//     InitFC2 per set (Dedicated [Zero] + Shared), DL_Active. Then one link
//     down / up cycle: DL_Inactive, everything re-initialized.
//   * small, different credits each side (A scale 01b, B scale 10b, A has
//     infinite Completion credits): the gates must block, UpdateFC and
//     Optimized_Update_FC DLLPs must free them, even with DLLPs lost in
//     uncorrectable flits (periodic UpdateFC)
//   * flit errors, two Recoveries (flits in flight lost)
//   * checks: every TLP once, in order, byte exact; no Receiver Overflow,
//     no FCPE, no Data Link Protocol Error; both CREDIT_LIMITs equal the
//     partner's CREDITS_ALLOCATED at the end; Scaled FC active, Remote
//     Feature valid; coverage of blocking, UpdateFC, Optimized_Update_FC
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_fl_dl_unit #(parameter integer N = 4, parameter integer SEED = 1) (
    input  wire clk,
    input  wire rst,
    output reg  done,
    output reg [31:0] errs
);
`include "pcie_fl_tlp.vh"

    localparam integer NW  = (N >= 4) ? N / 4 : 1;
    localparam integer WPF = 64 / NW;
    localparam integer LAT = 24;
    localparam integer PACE = (N >= 4) ? 1 : 4 / N;     // clocks per word

    reg  link_up = 0, phy_l0 = 0, phy_idle = 0, hold = 0, link_on = 0, flush = 0;
    integer seed = SEED;

    wire         fo_v [0:1], fo_s [0:1];
    wire [32*NW-1:0] fo_d [0:1];
    reg          fo_r = 0;
    wire         fi_v [0:1], fi_s [0:1];
    wire [32*NW-1:0] fi_d [0:1];

    task err;
        input [8*96-1:0] m;
        begin
            errs = errs + 1;
            if (errs < 12) $display("ERROR x%0d: %0s at %0t", N, m, $time);
        end
    endtask

    // ------------------------------------------------------ TLP checking
    reg  [31:0] exp_mem [0:1][0:32767];
    reg         exp_lst [0:1][0:32767];
    integer     ew [0:1], er [0:1], sent [0:1], seen [0:1];
    integer     n_blk [0:1], n_upd [0:1], n_ofc [0:1], n_init [0:1];
    initial begin
        ew[0]=0; ew[1]=0; er[0]=0; er[1]=0; sent[0]=0; sent[1]=0; seen[0]=0; seen[1]=0;
        n_blk[0]=0; n_blk[1]=0; n_upd[0]=0; n_upd[1]=0; n_ofc[0]=0; n_ofc[1]=0; n_init[0]=0; n_init[1]=0;
    end
    reg go = 0;

    // -------------------------------------------------------- one side
    genvar s;
    generate for (s = 0; s < 2; s = s + 1) begin : side
        localparam integer X = 1 - s;               // the partner (sender of what we receive)
        reg          tv = 0, tl = 0;
        reg  [31:0]  td = 0;
        wire         trdy, rv, rl, dl_up, rx_idle_ok, normal, retrain;
        reg          rr = 0;
        wire [31:0]  rd;
        wire [11:0]  lph, lnph, lcplh;
        wire [15:0]  lpd, lnpd, lcpld;
        wire [5:0]   linf;
        wire [1:0]   lhs, lds;
        reg          rel_v = 0;
        reg  [1:0]   rel_t = 0;
        reg  [8:0]   rel_d = 0;
        wire         e_proto, e_to, e_roll, e_hs, e_ovf, e_fcpe, e_sd, e_fifo;
        wire         scaled, rfv, merged;
        wire [22:0]  rfeat;
        wire [1:0]   dls;

        pcie_fl_dl #(
            .NUM_LANES(N), .IB_AW(11), .FF_AW(3), .RB_AW(4), .TO_LIMIT(64), .NIW_FLITS(8),
            .FEAT_TX_INTERVAL(600),
            .ADV_PH  (s == 0 ? 6  : 8),  .ADV_PD  (s == 0 ? 20 : 64),
            .ADV_NPH (s == 0 ? 3  : 4),  .ADV_NPD (s == 0 ? 4  : 8),
            .ADV_CPLH(s == 0 ? 0  : 8),  .ADV_CPLD(s == 0 ? 0  : 64),
            .ADV_HDR_SCALE(s == 0 ? 2'b01 : 2'b10), .ADV_DATA_SCALE(s == 0 ? 2'b01 : 2'b10),
            .INIT_TX_INTERVAL(400), .UPD_INTERVAL(1500)
        ) dut (
            .clk(clk), .rst(rst),
            .tl2dl_valid(tv), .tl2dl_data(td), .tl2dl_last(tl), .tl2dl_ready(trdy),
            .dl2tl_valid(rv), .dl2tl_data(rd), .dl2tl_last(rl), .dl2tl_ready(rr),
            .dl_up(dl_up),
            .fc_lim_ph(lph), .fc_lim_pd(lpd), .fc_lim_nph(lnph), .fc_lim_npd(lnpd),
            .fc_lim_cplh(lcplh), .fc_lim_cpld(lcpld), .fc_inf(linf),
            .fc_hdr_scale(lhs), .fc_data_scale(lds),
            .fc_rel_valid(rel_v), .fc_rel_type(rel_t), .fc_rel_data(rel_d),
            .fo_valid(fo_v[s]), .fo_data(fo_d[s]), .fo_sof(fo_s[s]), .fo_ready(fo_r && link_on),
            .fi_valid(fi_v[s]), .fi_data(fi_d[s]), .fi_sof(fi_s[s]),
            .pl_link_up(link_up), .pl_timer_hold(hold), .pl_link_l0(phy_l0),
            .phy_idle(phy_idle), .rate64(s == 1), .pl_flush(flush),
            .rx_idle_ok(rx_idle_ok), .retrain_req(retrain),
            .link_disable(1'b0), .feat_ex_en(1'b1), .local_feat(23'd0), .sd_block(1'b0),
            .dl_state(dls), .remote_feat(rfeat), .remote_feat_valid(rfv),
            .scaled_fc_active(scaled), .fc_merged(merged), .normal(normal),
            .next_tx(), .ackd(), .next_exp(), .replay_num(),
            .err_dl_proto(e_proto), .err_replay_timeout(e_to), .err_replay_rollover(e_roll),
            .err_hs_timeout(e_hs), .err_rx_overflow(e_ovf), .err_fcpe(e_fcpe),
            .err_surprise_down(e_sd), .err_rx_fifo(e_fifo),
            .rx_pm(), .rx_pm_type(), .rx_vendor(), .rx_lm(), .rx_vendor_data());

        // ---- TX gate (TL) ----
        reg         req = 0;
        reg  [1:0]  req_t = 0;
        reg  [10:0] req_len = 0;
        wire        grant;
        pcie_tl_fc_gate gate (
            .clk(clk), .rst(rst), .dl_up(dl_up),
            .fc_lim_ph(lph), .fc_lim_pd(lpd), .fc_lim_nph(lnph), .fc_lim_npd(lnpd),
            .fc_lim_cplh(lcplh), .fc_lim_cpld(lcpld), .fc_inf(linf),
            .fc_hdr_scale(lhs), .fc_data_scale(lds),
            .req(req), .req_type(req_t), .req_len_dw(req_len), .grant(grant));

        // ---- checks on what this side receives (sent by X) ----
        reg  [31:0] first_dw;
        reg         at_sop = 1;
        reg  [1:0]  q_t [0:255];
        reg  [8:0]  q_d [0:255];
        integer     qw = 0, qr = 0, rel_wait = 0;
        integer     rseed = SEED * 13 + s;
        reg  [1:0]  fst_q = 0;
        always @(posedge clk) if (!rst) begin
            if (rv && rr) begin
                if (er[X] >= ew[X]) err("TLP DW that was not sent");
                else begin
                    if (rd !== exp_mem[X][er[X] % 32768]) err("TLP DW mismatch (loss, duplicate or order)");
                    if (rl !== exp_lst[X][er[X] % 32768]) err("dl2tl_last");
                    er[X] = er[X] + 1;
                end
                if (at_sop) first_dw = rd;
                at_sop = rl;
                if (rl) begin
                    seen[X] = seen[X] + 1;
                    // credits of this TLP go back later
                    q_t[qw % 256] = fm_fc_type(first_dw[31:24]);
                    q_d[qw % 256] = fm_hdr_base(first_dw[31:24]) >> 3 ?
                                    ((((first_dw[9:0] == 0) ? 1024 : first_dw[9:0]) + 3) >> 2) : 0;
                    qw = qw + 1;
                end
            end
            rr <= ($random(rseed) & 3) != 0;
            // release one TLP's credits now and then
            rel_v <= 1'b0;
            if (rel_wait > 0) rel_wait = rel_wait - 1;
            else if (qr < qw) begin
                rel_v <= 1'b1;  rel_t <= q_t[qr % 256];  rel_d <= q_d[qr % 256];
                qr = qr + 1;
                rel_wait = $random(rseed) & 63;
            end
            if (e_proto) err("Data Link Protocol Error");
            if (e_ovf)   err("Receiver Overflow");
            if (e_fcpe)  err("Flow Control Protocol Error");
            if (e_fifo)  err("flit RX FIFO overflow");
            if (e_sd)    err("Surprise Down");
            if (merged)  err("fc_merged");
            if (req && !grant) n_blk[s] = n_blk[s] + 1;
            if (dut.d_fc && dut.d_fc_kind == `PCIE_FCK_UPDATE) n_upd[s] = n_upd[s] + 1;
            if (dut.d_ofc) n_ofc[s] = n_ofc[s] + 1;
            // FC_INIT1 -> FC_INIT2 (FI1: all six InitFC values recorded)
            if (dut.u_fc.st == 2'd2 && fst_q == 2'd1) n_init[s] = n_init[s] + 1;
            fst_q <= dut.u_fc.st;
        end

        // ---- sender: one per side, inline (VCS rejects a task in a generate loop) ----
        integer sseed = SEED * 7 + s, i;
        reg [31:0] wb [0:1100];
        // sender regs (one copy per side; was a task, which VCS rejects in a generate loop)
            reg [7:0] ty;  reg [4:0] ohc;  reg [9:0] len;
            reg [31:0] w;  reg [3:0] hb;
            integer j, n;
        initial begin
            @(posedge go);
            for (i = 0; i < 100; i = i + 1) begin
                begin : send_tlp
                    len = 1 + ($random(sseed) & 15);
                    case ($random(sseed) & 3)
                        0: ty = 8'h03;  1: ty = 8'h40;  2: ty = 8'h4A;
                        default: begin ty = 8'h60; len = 20 + ($random(sseed) & 31); end
                    endcase
                    ohc = $random(sseed) & 5'b00111;
                    w = {ty, 3'd0, ohc, 3'd0, 3'd0, len};
                    n = fm_tlp_dws(w);
                    hb = fm_hdr_base(ty);
                    wb[0] = w;
                    for (j = 1; j < n; j = j + 1) wb[j] = $random(sseed);
                    // Transmitter Gate
                    @(negedge clk);
                    req = 1;  req_t = fm_fc_type(ty);  req_len = hb[3] ? len : 11'd0;
                    #0.1;                              // let grant follow req (combinational)
                    while (!grant) @(negedge clk);
                    @(negedge clk);                    // consumed at the posedge in between
                    req = 0;
                    for (j = 0; j < n; j = j + 1) begin
                        exp_mem[s][ew[s] % 32768] = wb[j];  exp_lst[s][ew[s] % 32768] = (j == n - 1);
                        ew[s] = ew[s] + 1;
                        if (j > 0) @(negedge clk);
                        while (!trdy) begin tv = 0; @(negedge clk); end
                        tv = 1;  td = wb[j];  tl = (j == n - 1);
                    end
                    @(negedge clk);
                    tv = 0;  tl = 0;
                    sent[s] = sent[s] + 1;
                end
                if (($random(sseed) & 7) == 0) repeat ($random(sseed) & 127) @(negedge clk);
            end
        end
    end endgenerate

    // ------------------------------------------------------- link model
    reg  [2047:0] em [0:1];
    integer       wi [0:1];
    integer       n_unc = 0, n_cor = 0;
    integer       inj_rate = 12;
    task new_mask;
        input integer x;
        integer p0, g;
        begin
            em[x] = 2048'd0;
            case (($random(seed) & 32'h7fffffff) % inj_rate)
                0: begin
                    g  = ($random(seed) & 32'h7fffffff) % 3;
                    p0 = 3 * (($random(seed) & 32'h7fffffff) % 40) + g;
                    em[x][8*p0 +: 8] = 8'h5A;
                    em[x][8*(p0 + 9) +: 8] = 8'hC3;
                    n_unc = n_unc + 1;
                end
                1, 2: begin
                    p0 = ($random(seed) & 32'h7fffffff) % 256;
                    em[x][8*p0 +: 8] = 8'h81;
                    n_cor = n_cor + 1;
                end
                default: ;
            endcase
        end
    endtask
    initial begin wi[0] = 0; wi[1] = 0; em[0] = 0; em[1] = 0; end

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
                line[0] <= {1'b1, src_s, src_d ^ em[q][32*NW*wi[q] +: 32*NW]};
                wi[q] = (wi[q] == WPF - 1) ? 0 : wi[q] + 1;
            end else
                line[0] <= 0;
            if (flush) begin
                for (dd = 0; dd < LAT; dd = dd + 1) line[dd] <= 0;
                wi[q] = 0;
            end
        end
    end endgenerate
    assign fi_v[1] = link[0].line[LAT-1][32*NW+1];
    assign fi_s[1] = link[0].line[LAT-1][32*NW];
    assign fi_d[1] = link[0].line[LAT-1][32*NW-1:0];
    assign fi_v[0] = link[1].line[LAT-1][32*NW+1];
    assign fi_s[0] = link[1].line[LAT-1][32*NW];
    assign fi_d[0] = link[1].line[LAT-1][32*NW-1:0];

    integer ph = 0;
    always @(posedge clk) begin
        ph = (ph + 1) % PACE;
        fo_r <= !rst && (ph == 0);
    end


    // ------------------------------------------------------- LTSSM model
    integer n_rec = 0;
    task to_l0;                                   // Configuration.Idle / Recovery.Idle -> L0
        begin
            phy_idle = 1;  link_on = 1;
            wait (side[0].rx_idle_ok && side[1].rx_idle_ok);
            repeat (2 * WPF * PACE) @(negedge clk);
            phy_idle = 0;  phy_l0 = 1;  hold = 0;
        end
    endtask
    task recovery;
        begin
            n_rec = n_rec + 1;
            @(negedge clk);  phy_l0 = 0;  hold = 1;  link_on = 0;  flush = 1;
            @(negedge clk);  flush = 0;
            repeat (100) @(negedge clk);
            to_l0;
        end
    endtask
    task wait_up;
        integer t;
        begin
            t = 0;
            while (!(side[0].dl_up && side[1].dl_up) && t < 400000) begin @(negedge clk); t = t + 1; end
            if (t >= 400000) err("DL_Active not reached");
            repeat (20) @(negedge clk);           // DL_Up comes with FC_INIT2: let the counters settle
        end
    endtask

    // ------------------------------------------------- credit consistency
    // CREDIT_LIMIT of side x == CREDITS_ALLOCATED of its partner in units of
    // the partner's scale (B 10b: 4 credits, A 01b: 1), modulo its field size
    task chk_credits;
        input integer x;
        integer k, hm, dm;
        begin
            for (k = 0; k < 3; k = k + 1) begin
                hm = (x == 0) ? 12'h3FC : 12'h0FF;        // partner B scale 10b, A 01b
                dm = (x == 0) ? 16'h3FFC : 16'h0FFF;
                if (!(x == 0 ? side[0].dut.u_fc.inf_h[k] : side[1].dut.u_fc.inf_h[k])) begin
                    if ((((x == 0) ? side[0].dut.u_fc.lim_h[k] : side[1].dut.u_fc.lim_h[k]) & hm) !==
                        (((x == 0) ? side[1].dut.u_fc.alloc_h[k] : side[0].dut.u_fc.alloc_h[k]) & hm))
                        err("final header CREDIT_LIMIT != partner CREDITS_ALLOCATED");
                end
                if (!(x == 0 ? side[0].dut.u_fc.inf_d[k] : side[1].dut.u_fc.inf_d[k])) begin
                    if ((((x == 0) ? side[0].dut.u_fc.lim_d[k] : side[1].dut.u_fc.lim_d[k]) & dm) !==
                        (((x == 0) ? side[1].dut.u_fc.alloc_d[k] : side[0].dut.u_fc.alloc_d[k]) & dm))
                        err("final data CREDIT_LIMIT != partner CREDITS_ALLOCATED");
                end
            end
        end
    endtask

    // --------------------------------------------------------- stimulus
    integer t, drops = 0;
    initial begin
        errs = 0;  done = 0;
        @(negedge rst);
        repeat (10) @(negedge clk);
        // LinkUp, Configuration.Idle, L0; DL bring-up
        link_up = 1;  hold = 1;
        to_l0;
        wait_up;
        if (n_init[0] != 1 || n_init[1] != 1) begin
            $display("x%0d: FC_INIT1 -> FC_INIT2 count %0d/%0d", N, n_init[0], n_init[1]);
            err("FC_INIT1 -> FC_INIT2 (first bring-up)");
        end
        // link down / up: DL_Inactive, FC init again
        repeat (200) @(negedge clk);
        @(negedge clk);  link_up = 0;  phy_l0 = 0;  link_on = 0;  flush = 1;
        @(negedge clk);  flush = 0;
        repeat (50) @(negedge clk);
        if (side[0].dl_up || side[1].dl_up || side[0].dls != `PCIE_DL_INACTIVE) err("DL_Inactive on link down");
        link_up = 1;  hold = 1;
        to_l0;
        wait_up;
        if (n_init[0] != 2 || n_init[1] != 2) err("FC re-init after link down");
        if (!side[0].scaled || !side[1].scaled || !side[0].rfv || !side[1].rfv ||
            !side[0].rfeat[0] || !side[1].rfeat[0])
            err("Data Link Feature exchange / Scaled FC");
        if (side[0].dut.u_fc.ded_seen != 3'b111 || side[1].dut.u_fc.ded_seen != 3'b111)
            err("Dedicated InitFC1 values not seen");
        if (!side[1].linf[4] || !side[1].linf[5] || side[0].linf != 6'd0)
            err("infinite credits ([Infinite.3]) decode");
        go = 1;
        t = 0;
        while ((seen[0] != 100 || seen[1] != 100) && t < 4000000) begin
            @(negedge clk);  t = t + 1;
            if (side[0].retrain || side[1].retrain) recovery;
            if (drops == 0 && seen[0] >= 30) begin drops = 1; recovery; end
            if (drops == 1 && seen[1] >= 60) begin drops = 2; recovery; end
            if (seen[0] >= 90 && seen[1] >= 90) inj_rate = 1000000;
        end
        repeat (3000) @(negedge clk);               // periodic UpdateFCs bring the limits up to date
        if (seen[0] != sent[0] || seen[1] != sent[1]) begin
            $display("x%0d: A->B sent %0d seen %0d, B->A sent %0d seen %0d", N, sent[0], seen[0], sent[1], seen[1]);
            err("not every TLP arrived");
        end
        chk_credits(0);
        chk_credits(1);
        if (!(side[0].normal && side[1].normal)) err("Normal Flit Exchange Phase not reached");
        if (!(side[0].dl_up && side[1].dl_up)) err("DL not up at the end");
        if (n_blk[0] == 0 || n_blk[1] == 0) err("coverage: the Transmitter Gate never blocked");
        if (n_upd[0] == 0 || n_upd[1] == 0) err("coverage: no UpdateFC received");
        if (n_ofc[0] == 0 || n_ofc[1] == 0) err("coverage: no Optimized_Update_FC received");
        if (n_unc < 5 || n_rec < 2) err("coverage: uncorrectable flits / recoveries");
        $display("x%0d: TLPs %0d/%0d, gate blocked %0d/%0d clocks, UpdateFC rx %0d/%0d, Optimized_Update_FC rx %0d/%0d, uncorrectable %0d, corrected %0d, recoveries %0d",
                 N, seen[0], seen[1], n_blk[0], n_blk[1], n_upd[0], n_upd[1], n_ofc[0], n_ofc[1], n_unc, n_cor, n_rec);
        done = 1;
    end
endmodule

module tb_pcie_fl_dl;
    reg clk = 0, rst = 1;
    always #2 clk = ~clk;
    wire d2, d4, d16;
    wire [31:0] e2, e4, e16;
    tb_fl_dl_unit #(.N(2),  .SEED(5))  u2  (.clk(clk), .rst(rst), .done(d2),  .errs(e2));
    tb_fl_dl_unit #(.N(4),  .SEED(23)) u4  (.clk(clk), .rst(rst), .done(d4),  .errs(e4));
    tb_fl_dl_unit #(.N(16), .SEED(47)) u16 (.clk(clk), .rst(rst), .done(d16), .errs(e16));
    initial begin
        repeat (5) @(posedge clk);
        rst = 0;
        wait (d2 && d4 && d16);
        if (e2 + e4 + e16 == 0) $display("TB PASSED");
        else $display("TB FAILED: %0d errors", e2 + e4 + e16);
        $finish;
    end
    initial begin #60000000; $display("TB FAILED: timeout"); $finish; end
endmodule

`default_nettype wire
