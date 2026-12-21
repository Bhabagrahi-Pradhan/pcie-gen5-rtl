// =============================================================================
// tb_pcie_pl_flit.v - Flit Mode Data Stream end to end (Gen6 steps G11, G13)
//
//   TL A ─► gate ─► pcie_fl_dl A ─fo/fi─ pcie_pl_top A (DSP) ═ lanes ═ pcie_pl_top B (USP) ─fo/fi─ pcie_fl_dl B ◄─ gate ◄─ TL B
//
// Two ports with FLIT_SUPPORT = 1: Flit Mode is negotiated in Configuration
// (G4), the PL carries flits (G11) and the flit DL (G9) runs on top. The
// lane channel delays each Lane differently. Each PL has a receiver
// evaluation model for equalization. One copy per width x1, x2, x4, x8, x16.
//
// Checks
//   1. reset release: both LTSSMs train to L0 at 2.5 GT/s through
//      Configuration.Idle with the IDLE Flit exchange, flit_mode_active,
//      both flit DLs reach DL_Active (InitFC / Feature DLLPs in flits)
//   2. random TLPs both ways at 2.5 GT/s
//   3. TLPs both ways while the Link changes speed to 5.0, 8.0 (with
//      equalization), 16.0, 32.0 and 64.0 GT/s (G13: 64.0 GT/s advertised
//      once 32.0 GT/s is equalized, 128b/130b EQ TS2 at 32.0 GT/s, 1b/1b,
//      equalization with TS0 / TS1 per Table 4-51, eight IDLE Flits sent):
//      Recovery.Idle sends SDS, Control SKP and IDLE Flits; equalization
//      status all ones for the four rates
//   4. Retrain at 64.0 GT/s with TLPs in flight
//   5. every TLP arrives once, in order, byte exact; no Receiver Overflow,
//      FCPE, Data Link Protocol Error, REPLAY_NUM rollover, flit RX FIFO
//      overflow, PL TX underrun
//   6. lane checks on the A -> B direction (Lane 0, after the scrambler):
//      8b/10b: every run of data Symbols between ordered sets is a whole
//      number of flits (256 / N Symbols); 128b/130b: every run of Data
//      Blocks between Ordered Set Blocks is exactly the Table 4-21 interval
//      (flits x 16 / N Blocks), twice that at 64.0 GT/s (1b/1b, 4.2.3.2);
//      SKP slots seen at every 128b/130b and 1b/1b rate
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_pl_flit;

    reg clk = 0;
    always #2 clk = ~clk;

    wire        d1, d2, d4, d8, d16;
    wire [31:0] e1, e2, e4, e8, e16;

    tb_plf_link #(.N(1),  .SKEW(64'h0),                .SEED(11)) u_x1  (.clk(clk), .done(d1),  .errs(e1));
    tb_plf_link #(.N(2),  .SKEW(64'h20),               .SEED(17)) u_x2  (.clk(clk), .done(d2),  .errs(e2));
    tb_plf_link #(.N(4),  .SKEW(64'h5130),             .SEED(31)) u_x4  (.clk(clk), .done(d4),  .errs(e4));
    tb_plf_link #(.N(8),  .SKEW(64'h50425130),         .SEED(47)) u_x8  (.clk(clk), .done(d8),  .errs(e8));
    tb_plf_link #(.N(16), .SKEW(64'h4535240150425130), .SEED(59)) u_x16 (.clk(clk), .done(d16), .errs(e16));

    initial begin
        wait (d1 && d2 && d4 && d8 && d16);
        #20;
        $display("errors: x1 %0d, x2 %0d, x4 %0d, x8 %0d, x16 %0d", e1, e2, e4, e8, e16);
        if (e1 + e2 + e4 + e8 + e16 == 0) $display("TB PASSED");
        else $display("TB FAILED: %0d errors", e1 + e2 + e4 + e8 + e16);
        $finish;
    end

    initial begin
        #80000000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule

// ---------------------------------------------------------------------------
// one Link: side 0 = Downstream Port (A), side 1 = Upstream Port (B)
// ---------------------------------------------------------------------------
module tb_plf_link #(
    parameter integer N = 4,
    parameter [63:0] SKEW = 64'h0,         // 4 bits of delay per lane, lane 0 in [3:0]
    parameter integer SEED = 1
) (
    input  wire        clk,
    output reg         done,
    output reg  [31:0] errs
);
`include "pcie_fl_tlp.vh"

    localparam integer NW  = (N >= 4) ? N / 4 : 1;
    localparam integer OSI = (N == 16) ? 374 : (N == 8) ? 187 : (N == 4) ? 93 : (N == 2) ? 46 : 23;

    reg rst = 1;
    reg a_retrain = 0, a_spd = 0;
    reg [2:0] a_tgt = `PCIE_RATE_2G5;
    integer seed = SEED;

    task err;
        input [8*96-1:0] m;
        begin
            errs = errs + 1;
            if (errs < 20) $display("ERROR x%0d: %0s at %0t", N, m, $time);
        end
    endtask

    // lanes: t_*[s] is what side s transmits, r_*[s] what it receives
    wire [8*N-1:0] t_d  [0:1];
    wire [N-1:0]   t_k  [0:1], t_v [0:1], t_bs [0:1], t_ei [0:1];
    wire [2*N-1:0] t_sh [0:1];
    wire [8*N-1:0] r_d  [0:1];
    wire [N-1:0]   r_k  [0:1], r_v [0:1], r_bs [0:1], r_ei [0:1];
    wire [2*N-1:0] r_sh [0:1];

    // ------------------------------------------------------ TLP checking
    reg  [31:0] exp_mem [0:1][0:16383];
    reg         exp_lst [0:1][0:16383];
    integer     ew [0:1], er [0:1], sent [0:1], seen [0:1], to_send [0:1];
    initial begin
        ew[0]=0; ew[1]=0; er[0]=0; er[1]=0; sent[0]=0; sent[1]=0; seen[0]=0; seen[1]=0;
        to_send[0]=0; to_send[1]=0; errs = 0; done = 0;
    end

    genvar s;
    generate for (s = 0; s < 2; s = s + 1) begin : side
        localparam integer X = 1 - s;
        // ---- TL <-> flit DL ----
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
        wire [1:0]   dls;
        // ---- flit DL <-> PL ----
        wire             fo_v, fo_s, fo_r, fi_v, fi_s;
        wire [32*NW-1:0] fo_d, fi_d;
        wire             lup, hold, l0, pidle, pflush, ffill, underrun, framing;

        pcie_fl_dl #(
            // flit RX FIFO (2^FF_AW flits) >= the header credits advertised
            // (16 + 8 + 16): a flit may carry a single TLP (architecture D13)
            .NUM_LANES(N), .IB_AW(11), .FF_AW(6), .RB_AW(5), .TO_LIMIT(400), .NIW_FLITS(16),
            .FEAT_TX_INTERVAL(600),
            .ADV_PH(16), .ADV_PD(128), .ADV_NPH(8), .ADV_NPD(8), .ADV_CPLH(16), .ADV_CPLD(128),
            .ADV_HDR_SCALE(2'b01), .ADV_DATA_SCALE(2'b01),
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
            .fo_valid(fo_v), .fo_data(fo_d), .fo_sof(fo_s), .fo_ready(fo_r),
            .fi_valid(fi_v), .fi_data(fi_d), .fi_sof(fi_s),
            .pl_link_up(lup), .pl_timer_hold(hold), .pl_link_l0(l0),
            .phy_idle(pidle), .rate64(1'b0), .pl_flush(pflush),
            .rx_idle_ok(rx_idle_ok), .retrain_req(retrain),
            .link_disable(1'b0), .feat_ex_en(1'b1), .local_feat(23'd0), .sd_block(1'b0),
            .dl_state(dls), .remote_feat(), .remote_feat_valid(),
            .scaled_fc_active(), .fc_merged(), .normal(normal),
            .next_tx(), .ackd(), .next_exp(), .replay_num(),
            .err_dl_proto(e_proto), .err_replay_timeout(e_to), .err_replay_rollover(e_roll),
            .err_hs_timeout(e_hs), .err_rx_overflow(e_ovf), .err_fcpe(e_fcpe),
            .err_surprise_down(e_sd), .err_rx_fifo(e_fifo),
            .rx_pm(), .rx_pm_type(), .rx_vendor(), .rx_lm(), .rx_vendor_data());

        // receiver evaluation model: figure of merit = 10 * preset + 5
        wire [4*N-1:0] ev_p;
        wire           ev_start;
        reg            ev_done = 0;
        reg  [8*N-1:0] ev_fom = 0;
        integer el;
        always @(posedge clk) begin
            ev_done <= 1'b0;
            if (ev_start) begin
                repeat (10) @(posedge clk);
                for (el = 0; el < N; el = el + 1) ev_fom[8*el +: 8] <= 10 * ev_p[4*el +: 4] + 5;
                ev_done <= 1'b1;
            end
        end

        pcie_pl_top #(
            .PORT_TYPE(s == 0 ? `PCIE_PORT_RP : `PCIE_PORT_EP), .NUM_LANES(N),
            .MAX_RATE(`PCIE_RATE_64G), .FLIT_SUPPORT(1),
            .N_FTS(8'd40), .LINK_NUM(8'd5), .MS_CYC(2000), .L0S_EN(1), .TX_IDLE_MIN(32)
        ) pl (
            .clk(clk), .rst(rst),
            .dir_retrain(s == 0 ? a_retrain : 1'b0), .dir_disable(1'b0), .dir_hot_reset(1'b0),
            .scr_dis_req(1'b0), .flit_dis(1'b0),
            .target_rate(s == 0 ? a_tgt : `PCIE_RATE_64G), .dir_speed_change(s == 0 ? a_spd : 1'b0),
            .dir_l0s(1'b0), .dir_l1(1'b0), .dir_l2(1'b0), .dir_eq(1'b0),
            .eq_ctl_8g({N{16'h3424}}), .eq_ctl_16g({N{8'h65}}), .eq_ctl_32g({N{8'h65}}), .eq_ctl_64g({N{8'h65}}),
            .dl2pl_valid(1'b0), .dl2pl_data(32'h0), .dl2pl_keep(4'h0), .dl2pl_last(1'b0),
            .dl2pl_is_dllp(1'b0), .dl2pl_ready(),
            .pl2dl_valid(), .pl2dl_data(), .pl2dl_keep(), .pl2dl_last(),
            .pl2dl_is_dllp(), .pl2dl_err(), .pl2dl_nullified(),
            .pl_link_up(lup), .pl_timer_hold(hold), .pl_link_l0(l0), .dl_retrain(retrain),
            .fo_valid(fo_v), .fo_data(fo_d), .fo_sof(fo_s), .fo_ready(fo_r),
            .fi_valid(fi_v), .fi_data(fi_d), .fi_sof(fi_s),
            .pl_phy_idle(pidle), .pl_flush(pflush), .flit_fill(ffill),
            .rx_detected({N{1'b1}}), .rx_elec_idle(r_ei[s]),
            .lane_tx_data(t_d[s]), .lane_tx_datak(t_k[s]), .lane_tx_valid(t_v[s]),
            .lane_tx_block_start(t_bs[s]), .lane_tx_sync_hdr(t_sh[s]), .lane_tx_elec_idle(t_ei[s]),
            .lane_rx_data(r_d[s]), .lane_rx_datak(r_k[s]), .lane_rx_valid(r_v[s]),
            .lane_rx_block_start(r_bs[s]), .lane_rx_sync_hdr(r_sh[s]),
            .eq_eval_start(ev_start), .eq_eval_preset(ev_p), .eq_eval_done(ev_done), .eq_eval_fom(ev_fom),
            .tx_preset(), .tx_coef(),
            .ltssm_state(), .rate(), .link_width(), .partner_n_fts(), .partner_rate_id(),
            .flit_mode_active(), .scr_dis(),
            .hot_reset(), .link_disabled(), .tx_in_l0s(), .rx_in_l0s(), .eq_status(), .rx_aligned(),
            .err_rx(), .err_framing(framing), .err_deskew(), .err_parity(), .err_tx_underrun(underrun));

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

        // ---- checks on what this side receives (sent by X), credit release ----
        reg  [31:0] first_dw;
        reg         at_sop = 1;
        reg  [1:0]  q_t [0:255];
        reg  [8:0]  q_d [0:255];
        integer     qw = 0, qr = 0, rel_wait = 0;
        integer     rseed = SEED * 13 + s;
        integer     n_fill = 0, n_fe = 0, n_to = 0;
        always @(posedge clk) if (!rst) begin
            if (rv && rr) begin
                if (er[X] >= ew[X]) err("TLP DW that was not sent");
                else begin
                    if (rd !== exp_mem[X][er[X] % 16384]) err("TLP DW mismatch (loss, duplicate or order)");
                    if (rl !== exp_lst[X][er[X] % 16384]) err("dl2tl_last");
                    er[X] = er[X] + 1;
                end
                if (at_sop) first_dw = rd;
                at_sop = rl;
                if (rl) begin
                    seen[X] = seen[X] + 1;
                    q_t[qw % 256] = fm_fc_type(first_dw[31:24]);
                    q_d[qw % 256] = fm_hdr_base(first_dw[31:24]) >> 3 ?
                                    ((((first_dw[9:0] == 0) ? 1024 : first_dw[9:0]) + 3) >> 2) : 0;
                    qw = qw + 1;
                end
            end
            rr <= ($random(rseed) & 3) != 0;
            rel_v <= 1'b0;
            if (rel_wait > 0) rel_wait = rel_wait - 1;
            else if (qr < qw) begin
                rel_v <= 1'b1;  rel_t <= q_t[qr % 256];  rel_d <= q_d[qr % 256];
                qr = qr + 1;
                rel_wait = $random(rseed) & 15;
            end
            if (e_proto)  err("Data Link Protocol Error");
            if (e_ovf)    err("Receiver Overflow");
            if (e_fcpe)   err("Flow Control Protocol Error");
            if (e_fifo)   err("flit RX FIFO overflow");
            if (e_roll)   err("REPLAY_NUM rollover");
            if (e_sd)     err("Surprise Down");
            if (underrun) err("PL TX underrun (flit ran dry)");
            if (ffill && l0) n_fill = n_fill + 1;
            if (framing)  n_fe = n_fe + 1;
            if (e_to)     n_to = n_to + 1;
        end

        // ---- sender (inline: VCS rejects a task in a generate loop) ----
        integer sseed = SEED * 7 + s;
        reg [31:0] wb [0:1100];
        reg [7:0] ty;  reg [4:0] ohc;  reg [9:0] len;
        reg [31:0] w;  reg [3:0] hb;
        integer j, n;
        initial begin
            forever begin
                @(negedge clk);
                if (to_send[s] > 0 && dl_up) begin : send_tlp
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
                    req = 1;  req_t = fm_fc_type(ty);  req_len = hb[3] ? len : 11'd0;
                    #0.1;
                    while (!grant) @(negedge clk);
                    @(negedge clk);
                    req = 0;
                    for (j = 0; j < n; j = j + 1) begin
                        exp_mem[s][ew[s] % 16384] = wb[j];  exp_lst[s][ew[s] % 16384] = (j == n - 1);
                        ew[s] = ew[s] + 1;
                        if (j > 0) @(negedge clk);
                        while (!trdy) begin tv = 0; @(negedge clk); end
                        tv = 1;  td = wb[j];  tl = (j == n - 1);
                    end
                    @(negedge clk);
                    tv = 0;  tl = 0;
                    sent[s] = sent[s] + 1;
                    to_send[s] = to_send[s] - 1;
                    if (($random(sseed) & 7) == 0) repeat ($random(sseed) & 63) @(negedge clk);
                end
            end
        end
    end endgenerate

    // ---------------- channel, both directions, per-lane skew ----------------
    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_ch
            localparam integer DLY = (SKEW >> (4 * g)) & 15;
            reg  [13:0] sab [0:15];
            reg  [13:0] sba [0:15];
            integer k;
            wire [13:0] ia = {t_ei[0][g], t_v[0][g], t_sh[0][2*g +: 2], t_bs[0][g], t_k[0][g], t_d[0][8*g +: 8]};
            wire [13:0] ib = {t_ei[1][g], t_v[1][g], t_sh[1][2*g +: 2], t_bs[1][g], t_k[1][g], t_d[1][8*g +: 8]};
            always @(posedge clk) begin
                sab[0] <= ia; sba[0] <= ib;
                for (k = 1; k < 16; k = k + 1) begin sab[k] <= sab[k-1]; sba[k] <= sba[k-1]; end
            end
            wire [13:0] oab = (DLY == 0) ? ia : sab[(DLY == 0) ? 0 : DLY - 1];
            wire [13:0] oba = (DLY == 0) ? ib : sba[(DLY == 0) ? 0 : DLY - 1];
            assign r_ei[1][g] = rst ? 1'b1 : oab[13];
            assign r_v[1][g]  = !rst && oab[12] && !oab[13];
            assign r_sh[1][2*g +: 2] = oab[11:10];
            assign r_bs[1][g] = oab[9];
            assign r_k[1][g]  = oab[8];
            assign r_d[1][8*g +: 8] = oab[7:0];
            assign r_ei[0][g] = rst ? 1'b1 : oba[13];
            assign r_v[0][g]  = !rst && oba[12] && !oba[13];
            assign r_sh[0][2*g +: 2] = oba[11:10];
            assign r_bs[0][g] = oba[9];
            assign r_k[0][g]  = oba[8];
            assign r_d[0][8*g +: 8] = oba[7:0];
        end
    endgenerate

    wire [5:0] sa = side[0].pl.ltssm_state, sb = side[1].pl.ltssm_state;
    wire [2:0] ra = side[0].pl.rate;

    // ---------------- 64.0 GT/s equalization coverage (Lane 0, both receivers) ----------------
    // TS0 received (Phases 0-2 / start of 3), TS1 with EC 10b / 11b received (after the switch)
    integer n_t0 [0:1];
    integer n_t1eq [0:1];
    initial begin n_t0[0] = 0; n_t0[1] = 0; n_t1eq[0] = 0; n_t1eq[1] = 0; end
    always @(posedge clk) begin
        if (side[0].pl.o_valid[0] && side[0].pl.o_ok[0] && ra == `PCIE_RATE_64G) begin
            if (side[0].pl.o_kind[2:0] == `PCIE_OS_TS0) n_t0[0] = n_t0[0] + 1;
            if (side[0].pl.o_kind[2:0] == `PCIE_OS_TS1 && side[0].pl.o_y6[1]) n_t1eq[0] = n_t1eq[0] + 1;
        end
        if (side[1].pl.o_valid[0] && side[1].pl.o_ok[0] && ra == `PCIE_RATE_64G) begin
            if (side[1].pl.o_kind[2:0] == `PCIE_OS_TS0) n_t0[1] = n_t0[1] + 1;
            if (side[1].pl.o_kind[2:0] == `PCIE_OS_TS1 && side[1].pl.o_y6[1]) n_t1eq[1] = n_t1eq[1] + 1;
        end
    end

    // ---------------- lane checks, A -> B, Lane 0 at the transmitter ----------------
    // 8b/10b: data Symbols between ordered sets come in whole flits.
    // 128b/130b: Data Blocks between Ordered Set Blocks = OSI flits.
    integer run = 0, n_runs8 = 0, n_bad8 = 0, n_runs128 = 0, n_bad128 = 0, os8 = 0;
    reg     in_os128 = 1, os8f = 0, sync8 = 0;
    reg [5:0] slots = 0;                        // a SKP slot seen at rate 8 / 16 / 32 / 64
    wire [31:0] run_exp = ((ra == `PCIE_RATE_64G) ? 2 : 1) * OSI * 16 / N;
    wire  v0 = t_v[0][0], k0 = t_k[0][0], bs0 = t_bs[0][0];
    wire [7:0] d0 = t_d[0][7:0];
    wire [1:0] sh0 = t_sh[0][1:0];
    always @(posedge clk) begin
        if (rst || t_ei[0][0] || !side[0].pl.flit_mode_active) begin
            run = 0; os8 = 0; os8f = 0; sync8 = 0; in_os128 = 1;
        end else if (v0 && ra < `PCIE_RATE_8G) begin
            // ordered set: COM, then SKP / EIOS 3 more Symbols, TS / EIEOS 15 more
            if (os8 > 0) os8 = os8 - 1;
            else if (os8f) begin
                os8f = 0;
                os8 = (k0 && (d0 == `PCIE_K_SKP || d0 == `PCIE_K_IDL)) ? 2 : 14;
            end else if (k0 && d0 == `PCIE_K_COM) begin
                if (run != 0 && sync8) begin
                    n_runs8 = n_runs8 + 1;
                    if (run % (256 / N) != 0) begin
                        n_bad8 = n_bad8 + 1;
                        err("8b/10b: ordered set inside a flit");
                        $display("  x%0d: run of %0d Symbols", N, run);
                    end
                end
                run = 0;
                os8f = 1;
                sync8 = 1;                     // counting starts at the first COM seen
            end else
                run = run + 1;
        end else if (v0 && bs0) begin
            if (sh0 == `PCIE_SH_DATA) begin
                if (in_os128) run = 0;
                in_os128 = 0;
                run = run + 1;
            end else begin
                if (!in_os128 && run > 0) begin
                    n_runs128 = n_runs128 + 1;
                    if (run != run_exp) begin
                        n_bad128 = n_bad128 + 1;
                        err("128b/130b / 1b/1b: Data Blocks between ordered sets != Table 4-21 interval");
                        $display("  x%0d: run of %0d Data Blocks at rate %0d, expected %0d", N, run, ra, run_exp);
                    end
                    slots[ra] = 1'b1;
                end
                in_os128 = 1;
                run = 0;
            end
        end
    end

    // ---------------- sequence ----------------
    task wait_active;
        input integer lim;
        integer t;
        begin
            t = 0;
            while (!(side[0].dl_up && side[1].dl_up) && t < lim) begin @(posedge clk); t = t + 1; end
            if (t >= lim) err("DL_Active not reached");
            repeat (20) @(posedge clk);
        end
    endtask

    task wait_l0_rate;
        input [2:0] r;
        input integer lim;
        integer t;
        begin
            t = 0;
            while (!(sa == `PCIE_LTSSM_L0 && sb == `PCIE_LTSSM_L0 && ra == r) && t < lim) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= lim) begin
                err("link did not reach L0 at the rate");
                $display("  x%0d: states %0d %0d rate %0d", N, sa, sb, ra);
            end
        end
    endtask

    task add_traffic;
        input integer n;
        begin
            to_send[0] = to_send[0] + n;
            to_send[1] = to_send[1] + n;
        end
    endtask

    task wait_traffic;
        input integer lim;
        integer t;
        begin
            t = 0;
            while ((to_send[0] > 0 || to_send[1] > 0 || seen[0] != sent[0] || seen[1] != sent[1] ||
                    er[0] != ew[0] || er[1] != ew[1]) && t < lim) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= lim) begin
                err("traffic did not complete");
                $display("  x%0d: A sent %0d B saw %0d (left %0d); B sent %0d A saw %0d (left %0d)", N,
                         sent[0], seen[0], to_send[0], sent[1], seen[1], to_send[1]);
            end
        end
    endtask

    task speed_up;
        input [2:0] r;
        begin
            a_tgt = r;
            @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
            repeat (20) @(posedge clk);
            wait_l0_rate(r, 600000);
            $display("x%0d: L0 at rate %0d at %0t", N, r, $time);
        end
    endtask

    reg [31:0] vis_a = 0, vis_b = 0;
    always @(posedge clk) begin vis_a <= vis_a | (32'd1 << sa); vis_b <= vis_b | (32'd1 << sb); end

    initial begin
        repeat (10) @(posedge clk);
        rst = 0;

        // ---- 1. train in Flit Mode, DL_Active ----
        wait_active(400000);
        if (!side[0].pl.flit_mode_active || !side[1].pl.flit_mode_active) err("Flit Mode not negotiated");
        if (sa != `PCIE_LTSSM_L0 || ra != `PCIE_RATE_2G5) err("not L0 at 2.5 GT/s");
        if (!vis_a[`PCIE_LTSSM_CFG_IDLE] || !vis_b[`PCIE_LTSSM_CFG_IDLE]) err("Configuration.Idle not visited");
        $display("x%0d: Flit Mode DL_Active at %0t", N, $time);

        // ---- 2. TLPs at 2.5 GT/s ----
        add_traffic(40);
        wait_traffic(400000);

        // ---- 3. TLPs while changing speed ----
        add_traffic(150);
        speed_up(`PCIE_RATE_5G);
        speed_up(`PCIE_RATE_8G);
        speed_up(`PCIE_RATE_16G);
        speed_up(`PCIE_RATE_32G);
        wait_traffic(600000);
        if (side[0].pl.eq_status != 16'h0FFF || side[1].pl.eq_status != 16'h0FFF) err("equalization status");
        // let a few ordered set slots pass at 32.0 GT/s
        add_traffic(60);
        repeat (OSI * 16 * 3) @(posedge clk);
        speed_up(`PCIE_RATE_64G);
        wait_traffic(600000);
        if (side[0].pl.eq_status != 16'hFFFF || side[1].pl.eq_status != 16'hFFFF) err("equalization status at 64.0 GT/s");
        if (side[0].pl.partner_rate_id[5:1] != 5'b10111 || side[1].pl.partner_rate_id[5:1] != 5'b10111)
            err("64.0 GT/s not advertised (1 0111b)");

        // ---- 4. retrain at 64.0 GT/s with TLPs in flight ----
        add_traffic(80);
        repeat (300) @(posedge clk);
        @(posedge clk) a_retrain <= 1; @(posedge clk) a_retrain <= 0;
        repeat (20) @(posedge clk);
        wait_l0_rate(`PCIE_RATE_64G, 400000);
        wait_traffic(600000);
        // let a few ordered set slots pass at 64.0 GT/s
        add_traffic(60);
        wait_traffic(600000);
        repeat (OSI * 16 * 6) @(posedge clk);

        // ---- 5. / 6. ----
        if (!side[0].dl_up || !side[1].dl_up) err("DL not up at the end");
        if (n_runs8 == 0) err("coverage: no 8b/10b flit runs checked");
        if (slots[`PCIE_RATE_8G] == 0 || slots[`PCIE_RATE_16G] == 0 || slots[`PCIE_RATE_32G] == 0 ||
            slots[`PCIE_RATE_64G] == 0)
            err("coverage: no SKP slot seen at a 128b/130b / 1b/1b rate");
        if (n_t0[0] == 0 || n_t0[1] == 0) err("coverage: no TS0 received at 64.0 GT/s");
        if (n_t1eq[0] == 0 || n_t1eq[1] == 0) err("coverage: no TS1 with EC 10b / 11b received at 64.0 GT/s");
        $display("x%0d: 64.0 GT/s EQ: TS0 received A %0d B %0d; TS1 EC 1xb received A %0d B %0d",
                 N, n_t0[0], n_t0[1], n_t1eq[0], n_t1eq[1]);
        $display("x%0d: TLPs A->B %0d B->A %0d; 8b/10b runs %0d, 128b/130b runs %0d; PL IDLE Flits in L0 %0d/%0d; framing errors %0d/%0d; replay timeouts %0d/%0d",
                 N, seen[0], seen[1], n_runs8, n_runs128, side[0].n_fill, side[1].n_fill,
                 side[0].n_fe, side[1].n_fe, side[0].n_to, side[1].n_to);
        done = 1;
    end

endmodule

`default_nettype wire
