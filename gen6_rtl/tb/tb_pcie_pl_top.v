// =============================================================================
// tb_pcie_pl_top.v - Data Link Layer + Physical Layer end to end: two ports,
//                    each pcie_dl_top + pcie_pl_top, joined by a lane channel
//
//   TL src A ─► DL A ─► PL A (Downstream Port) ═ lanes ═ PL B (Upstream Port) ─► DL B ─► TL sink B
//   TL sink A ◄─ DL A ◄─ PL A ◄══════════════ lanes ═════════════ PL B ◄─ DL B ◄─ TL src B
//
// Each TL source sends MWr (P), MRd (NP) and CplD (Cpl) TLPs through a
// pcie_tl_fc_gate driven by its DL's fc_lim_*; each TL sink checks every
// word against the peer's sent order and releases the credits. The lane
// channel delays each Lane differently (x4: 0 / 3 / 1 / 5 Symbol Times).
// Each PL has a receiver evaluation model for equalization (figure of
// merit grows with the preset number, so P10 is chosen).
// Two copies: x1 and x4.
//
// Checks
//   1. reset release: LTSSM trains to L0, both DLs reach DL_Active
//   2. 40 TLPs each way at 2.5 GT/s: all delivered intact, in order, once
//   3. 120 TLPs each way while the Link changes speed with equalization to
//      8.0, 16.0 and 32.0 GT/s: all delivered; the Link ends at 32.0 GT/s
//      with equalization complete at every rate and P10 on every Lane
//   4. Retrain at 32.0 GT/s with 60 TLPs each way in flight: all delivered
//   5. Hot Reset from the Downstream Port: both DLs go DL_Inactive; after
//      release the Link trains again (2.5 GT/s), DL_Active, 20 TLPs each way
//   6. no Data Link Protocol Error, Receiver Overflow, FCPE, RX buffer full,
//      REPLAY_NUM rollover or TX underrun anywhere
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_pl_top;

    reg clk = 0;
    always #2 clk = ~clk;

    wire        done1, done4, done8, done16;
    wire [31:0] err1, err4, err8, err16;

    tb_pltop_link #(.N(1), .SKEW(16'h0000), .S0(11)) u_x1 (.clk(clk), .done(done1), .errs(err1));
    tb_pltop_link #(.N(4), .SKEW(16'h5130), .S0(31)) u_x4 (.clk(clk), .done(done4), .errs(err4));
    tb_pltop_link #(.N(8), .SKEW(64'h50425130), .S0(47)) u_x8 (.clk(clk), .done(done8), .errs(err8));
    tb_pltop_link #(.N(16), .SKEW(64'h4535240150425130), .S0(59)) u_x16 (.clk(clk), .done(done16), .errs(err16));

    initial begin
        wait (done1 && done4 && done8 && done16);
        #20;
        $display("x1 errors %0d, x4 errors %0d, x8 errors %0d, x16 errors %0d", err1, err4, err8, err16);
        if (err1 + err4 + err8 + err16 == 0) $display("TB PASSED");
        else                        $display("TB FAILED: %0d errors", err1 + err4 + err8 + err16);
        $finish;
    end

    initial begin
        #40000000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule

// ---------------------------------------------------------------------------
// TL traffic source + sink for one port (same as in tb_pcie_dl_top)
// ---------------------------------------------------------------------------
module tb_pltop_tl_port #(
    parameter [7:0] SIDE = 8'hA0,
    parameter SEED = 1
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        rand_ready,
    // to the local DL
    output reg         tl2dl_valid,
    output reg  [31:0] tl2dl_data,
    output reg         tl2dl_last,
    input  wire        tl2dl_ready,
    input  wire        dl2tl_valid,
    input  wire [31:0] dl2tl_data,
    input  wire        dl2tl_last,
    output reg         dl2tl_ready,
    input  wire        dl_up,
    input  wire [11:0] fc_lim_ph,
    input  wire [15:0] fc_lim_pd,
    input  wire [11:0] fc_lim_nph,
    input  wire [15:0] fc_lim_npd,
    input  wire [11:0] fc_lim_cplh,
    input  wire [15:0] fc_lim_cpld,
    input  wire [5:0]  fc_inf,
    input  wire [1:0]  fc_hdr_scale,
    input  wire [1:0]  fc_data_scale,
    output reg         fc_rel_valid,
    output reg  [1:0]  fc_rel_type,
    output reg  [8:0]  fc_rel_data
);
    integer seed = SEED;

    // ---------------- source ----------------
    integer to_send = 0;            // TLPs still to generate
    integer sent = 0;               // TLPs granted so far
    reg     busy = 0;               // streaming a granted TLP
    reg [31:0] w [0:15];
    integer    n = 0, wi = 0;
    reg [1:0]  ty;
    reg [10:0] dlen;

    // expected-word scoreboard for the OTHER port's sink, filled here
    reg [32:0] sb [0:16383];
    integer    sb_w = 0;

    wire grant;
    pcie_tl_fc_gate u_gate (
        .clk(clk), .rst(rst), .dl_up(dl_up),
        .fc_lim_ph(fc_lim_ph), .fc_lim_pd(fc_lim_pd), .fc_lim_nph(fc_lim_nph),
        .fc_lim_npd(fc_lim_npd), .fc_lim_cplh(fc_lim_cplh), .fc_lim_cpld(fc_lim_cpld),
        .fc_inf(fc_inf), .fc_hdr_scale(fc_hdr_scale), .fc_data_scale(fc_data_scale),
        .req(n > 0 && !busy), .req_type(ty), .req_len_dw(dlen), .grant(grant)
    );

    task make_tlp;      // builds the next TLP into w[0..n-1]
        integer k, len, r;
        begin
            r = $unsigned($random(seed)) % 3;
            len = 1 + $unsigned($random(seed)) % 8;
            if (r == 0) begin          // MWr 32-bit
                ty = `PCIE_FC_P;   dlen = len; w[0] = 32'h4000_0000 | len;
            end else if (r == 1) begin // MRd 32-bit
                ty = `PCIE_FC_NP;  dlen = 0;   w[0] = 32'h0000_0000 | len; len = 0;
            end else begin             // CplD
                ty = `PCIE_FC_CPL; dlen = len; w[0] = 32'h4A00_0000 | len;
            end
            w[1] = {SIDE, 8'h00, sent[15:0]};
            w[2] = $random(seed);
            for (k = 0; k < len; k = k + 1) w[3 + k] = {sent[15:0], 8'h00, k[7:0]};
            n = 3 + len;
        end
    endtask

    always @(posedge clk) begin
        if (rst || !dl_up) begin
            busy = 0; wi = 0;
            if (n > 0 && !busy) ;      // keep the pending TLP; it is re-gated
        end else begin
            if (tl2dl_valid && tl2dl_ready) begin
                wi = wi + 1;
                if (tl2dl_last) begin busy = 0; n = 0; wi = 0; end
            end
            if (n == 0 && to_send > 0) begin
                make_tlp;
                to_send = to_send - 1;
            end
            if (grant) begin
                busy = 1; wi = 0;
                for (wi = 0; wi < n; wi = wi + 1) begin
                    sb[sb_w] = {wi == n - 1, w[wi]};
                    sb_w = sb_w + 1;
                end
                wi = 0;
                sent = sent + 1;
            end
        end
    end
    always @* begin
        tl2dl_valid = busy && dl_up;
        tl2dl_data  = w[wi];
        tl2dl_last  = (wi == n - 1);
    end

    // ---------------- sink ----------------
    integer    rx_words = 0, rx_tlps = 0, rx_err = 0;
    reg [31:0] rx_dw0;
    reg        rx_first = 1;
    // expected words come from the peer port's sb[] (bound in the tb)
    always @(posedge clk) begin
        fc_rel_valid <= 1'b0;
        dl2tl_ready  <= rand_ready ? (($random(seed) & 3) != 0) : 1'b1;
        if (dl2tl_valid && dl2tl_ready) begin
            if (rx_first) rx_dw0 = dl2tl_data;
            rx_first = dl2tl_last;
            rx_words = rx_words + 1;
            if (dl2tl_last) begin
                rx_tlps = rx_tlps + 1;
                fc_rel_valid <= 1'b1;
                fc_rel_type  <= (rx_dw0[28:24] == 5'b01010) ? `PCIE_FC_CPL :
                                (rx_dw0[30])                 ? `PCIE_FC_P   : `PCIE_FC_NP;
                fc_rel_data  <= rx_dw0[30] ? ((rx_dw0[9:0] + 10'd3) >> 2) : 9'd0;
            end
        end
    end
endmodule

// ---------------------------------------------------------------------------
// one port: DL + PL + receiver evaluation model
// ---------------------------------------------------------------------------
module tb_pltop_port #(
    parameter N  = 1,
    parameter PT = `PCIE_PORT_EP,
    parameter [7:0] SIDE = 8'hA0,
    parameter SEED = 1
) (
    input  wire            clk,
    input  wire            rst,
    input  wire            dir_retrain,
    input  wire            dir_hot_reset,
    input  wire [2:0]      target_rate,
    input  wire            dir_speed_change,
    input  wire [N-1:0]    rx_elec_idle,
    output wire [8*N-1:0]  t_d,
    output wire [N-1:0]    t_k, t_v, t_bs, t_ei,
    output wire [2*N-1:0]  t_sh,
    input  wire [8*N-1:0]  r_d,
    input  wire [N-1:0]    r_k, r_v, r_bs,
    input  wire [2*N-1:0]  r_sh,
    output wire [9:0]      errs     // {underrun, buf_full, sd, fcpe, ovf, roll, tmo, proto, bad_dllp, bad_tlp}
);
    // TL <-> DL
    wire        tv, tlst, tr, rv, rl, rr, up, relv;
    wire [31:0] td, rd;
    wire [11:0] lph, lnph, lcplh;
    wire [15:0] lpd, lnpd, lcpld;
    wire [5:0]  inf;
    wire [1:0]  hs, ds, relt;
    wire [8:0]  reld;
    // DL <-> PL
    wire        dv, dlst, dk, dr, pv, plast, pk, pe, pn, lup, hold, l0, rtr;
    wire [31:0] dd, pd;
    wire [3:0]  dkp, pkp;
    wire [1:0]  dl_state;

    tb_pltop_tl_port #(.SIDE(SIDE), .SEED(SEED)) tl (
        .clk(clk), .rst(rst), .rand_ready(1'b0),
        .tl2dl_valid(tv), .tl2dl_data(td), .tl2dl_last(tlst), .tl2dl_ready(tr),
        .dl2tl_valid(rv), .dl2tl_data(rd), .dl2tl_last(rl), .dl2tl_ready(rr),
        .dl_up(up), .fc_lim_ph(lph), .fc_lim_pd(lpd), .fc_lim_nph(lnph),
        .fc_lim_npd(lnpd), .fc_lim_cplh(lcplh), .fc_lim_cpld(lcpld),
        .fc_inf(inf), .fc_hdr_scale(hs), .fc_data_scale(ds),
        .fc_rel_valid(relv), .fc_rel_type(relt), .fc_rel_data(reld)
    );

    pcie_dl_top #(
        .FEAT_TX_INTERVAL(64), .ADV_PH(8), .ADV_PD(32), .ADV_NPH(8), .ADV_NPD(8),
        .ADV_CPLH(8), .ADV_CPLD(32), .ADV_HDR_SCALE(2'b01), .ADV_DATA_SCALE(2'b01),
        .INIT_TX_INTERVAL(64), .UPD_INTERVAL(300), .RB_AW(9), .MAX_TLP_DW(11),
        .TAB_AW(5), .REPLAY_LIMIT(3000), .RXB_AW(9), .ACK_LIMIT(32)
    ) dl (
        .clk(clk), .rst(rst),
        .tl2dl_valid(tv), .tl2dl_data(td), .tl2dl_last(tlst), .tl2dl_ready(tr),
        .dl2tl_valid(rv), .dl2tl_data(rd), .dl2tl_last(rl), .dl2tl_ready(rr),
        .dl_up(up), .fc_lim_ph(lph), .fc_lim_pd(lpd), .fc_lim_nph(lnph),
        .fc_lim_npd(lnpd), .fc_lim_cplh(lcplh), .fc_lim_cpld(lcpld),
        .fc_inf(inf), .fc_hdr_scale(hs), .fc_data_scale(ds),
        .fc_rel_valid(relv), .fc_rel_type(relt), .fc_rel_data(reld),
        .dl2pl_valid(dv), .dl2pl_data(dd), .dl2pl_keep(dkp), .dl2pl_last(dlst),
        .dl2pl_is_dllp(dk), .dl2pl_ready(dr),
        .pl2dl_valid(pv), .pl2dl_data(pd), .pl2dl_keep(pkp), .pl2dl_last(plast),
        .pl2dl_is_dllp(pk), .pl2dl_err(pe), .pl2dl_nullified(pn),
        .pl_link_up(lup), .pl_timer_hold(hold), .pl_link_l0(l0), .pl_retrain(rtr),
        .link_disable(1'b0), .feat_ex_en(1'b1), .local_feat(23'h000001), .sd_block(1'b0),
        .dl_state(dl_state), .remote_feat(), .remote_feat_valid(), .scaled_fc_active(),
        .next_transmit_seq(), .ackd_seq(), .next_rcv_seq(), .replay_num(),
        .err_bad_tlp(errs[0]), .err_bad_dllp(errs[1]), .err_dl_proto(errs[2]),
        .err_replay_timeout(errs[3]), .err_replay_rollover(errs[4]),
        .err_rx_overflow(errs[5]), .err_fcpe(errs[6]), .err_surprise_down(errs[7]),
        .rx_buf_full(errs[8]),
        .rx_pm(), .rx_pm_type(), .rx_vendor(), .rx_vendor_data()
    );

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
        .PORT_TYPE(PT), .NUM_LANES(N), .MAX_RATE(`PCIE_RATE_32G),
        .N_FTS(8'd40), .LINK_NUM(8'd5), .MS_CYC(2000), .L0S_EN(1), .TX_IDLE_MIN(32)
    ) pl (
        .clk(clk), .rst(rst),
        .dir_retrain(dir_retrain), .dir_disable(1'b0), .dir_hot_reset(dir_hot_reset),
        .scr_dis_req(1'b0), .flit_dis(1'b0), .target_rate(target_rate), .dir_speed_change(dir_speed_change),
        .dir_l0s(1'b0), .dir_l1(1'b0), .dir_l2(1'b0), .dir_eq(1'b0),
        .eq_ctl_8g({N{16'h3424}}), .eq_ctl_16g({N{8'h65}}), .eq_ctl_32g({N{8'h65}}), .eq_ctl_64g({N{8'h65}}),
        .dl2pl_valid(dv), .dl2pl_data(dd), .dl2pl_keep(dkp), .dl2pl_last(dlst),
        .dl2pl_is_dllp(dk), .dl2pl_ready(dr),
        .pl2dl_valid(pv), .pl2dl_data(pd), .pl2dl_keep(pkp), .pl2dl_last(plast),
        .pl2dl_is_dllp(pk), .pl2dl_err(pe), .pl2dl_nullified(pn),
        .pl_link_up(lup), .pl_timer_hold(hold), .pl_link_l0(l0), .dl_retrain(rtr),
        .fo_valid(1'b0), .fo_data({((N >= 4) ? N / 4 : 1){32'h0}}), .fo_sof(1'b0), .fo_ready(),
        .fi_valid(), .fi_data(), .fi_sof(), .pl_phy_idle(), .pl_flush(), .flit_fill(),
        .rx_detected({N{1'b1}}), .rx_elec_idle(rx_elec_idle),
        .lane_tx_data(t_d), .lane_tx_datak(t_k), .lane_tx_valid(t_v),
        .lane_tx_block_start(t_bs), .lane_tx_sync_hdr(t_sh), .lane_tx_elec_idle(t_ei),
        .lane_rx_data(r_d), .lane_rx_datak(r_k), .lane_rx_valid(r_v),
        .lane_rx_block_start(r_bs), .lane_rx_sync_hdr(r_sh),
        .eq_eval_start(ev_start), .eq_eval_preset(ev_p), .eq_eval_done(ev_done), .eq_eval_fom(ev_fom),
        .tx_preset(), .tx_coef(),
        .ltssm_state(), .rate(), .link_width(), .partner_n_fts(), .partner_rate_id(), .flit_mode_active(), .scr_dis(),
        .hot_reset(), .link_disabled(), .tx_in_l0s(), .rx_in_l0s(), .eq_status(), .rx_aligned(),
        .err_rx(), .err_framing(), .err_deskew(), .err_parity(), .err_tx_underrun(errs[9])
    );
endmodule

// ---------------------------------------------------------------------------
// one link: Downstream Port (a) <-> Upstream Port (b), with the test sequence
// ---------------------------------------------------------------------------
module tb_pltop_link #(
    parameter N    = 1,
    parameter [63:0] SKEW = 64'h0,        // 4 bits of delay per lane, lane 0 in [3:0]
    parameter S0   = 11
) (
    input  wire        clk,
    output reg         done,
    output reg  [31:0] errs
);
    reg rst = 1;
    reg a_retrain = 0, a_hr = 0, a_spd = 0;
    reg [2:0] a_tgt = `PCIE_RATE_32G;

    initial begin errs = 0; done = 0; end
    task fail;
        input [8*64-1:0] msg;
        begin
            errs = errs + 1;
            if (errs < 30) $display("ERROR x%0d: %0s at %0t", N, msg, $time);
        end
    endtask

    wire [8*N-1:0] a_td, b_td, a_rd, b_rd;
    wire [N-1:0]   a_tk, a_tv, a_tbs, a_tei, b_tk, b_tv, b_tbs, b_tei;
    wire [N-1:0]   a_rk, a_rv, a_rbs, a_rei, b_rk, b_rv, b_rbs, b_rei;
    wire [2*N-1:0] a_tsh, b_tsh, a_rsh, b_rsh;
    wire [9:0]     a_err, b_err;

    tb_pltop_port #(.N(N), .PT(`PCIE_PORT_RP), .SIDE(8'hA0), .SEED(S0)) pa (
        .clk(clk), .rst(rst), .dir_retrain(a_retrain), .dir_hot_reset(a_hr),
        .target_rate(a_tgt), .dir_speed_change(a_spd), .rx_elec_idle(a_rei),
        .t_d(a_td), .t_k(a_tk), .t_v(a_tv), .t_bs(a_tbs), .t_ei(a_tei), .t_sh(a_tsh),
        .r_d(a_rd), .r_k(a_rk), .r_v(a_rv), .r_bs(a_rbs), .r_sh(a_rsh), .errs(a_err));
    tb_pltop_port #(.N(N), .PT(`PCIE_PORT_EP), .SIDE(8'hB0), .SEED(S0 + 11)) pb (
        .clk(clk), .rst(rst), .dir_retrain(1'b0), .dir_hot_reset(1'b0),
        .target_rate(`PCIE_RATE_32G), .dir_speed_change(1'b0), .rx_elec_idle(b_rei),
        .t_d(b_td), .t_k(b_tk), .t_v(b_tv), .t_bs(b_tbs), .t_ei(b_tei), .t_sh(b_tsh),
        .r_d(b_rd), .r_k(b_rk), .r_v(b_rv), .r_bs(b_rbs), .r_sh(b_rsh), .errs(b_err));

    // ---------------- channel, both directions, per-lane skew ----------------
    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_ch
            localparam integer DLY = (SKEW >> (4 * g)) & 15;
            reg  [13:0] sab [0:15];
            reg  [13:0] sba [0:15];
            integer s;
            wire [13:0] ia = {a_tei[g], a_tv[g], a_tsh[2*g +: 2], a_tbs[g], a_tk[g], a_td[8*g +: 8]};
            wire [13:0] ib = {b_tei[g], b_tv[g], b_tsh[2*g +: 2], b_tbs[g], b_tk[g], b_td[8*g +: 8]};
            always @(posedge clk) begin
                sab[0] <= ia; sba[0] <= ib;
                for (s = 1; s < 16; s = s + 1) begin sab[s] <= sab[s-1]; sba[s] <= sba[s-1]; end
            end
            wire [13:0] oab = (DLY == 0) ? ia : sab[(DLY == 0) ? 0 : DLY - 1];
            wire [13:0] oba = (DLY == 0) ? ib : sba[(DLY == 0) ? 0 : DLY - 1];
            assign b_rei[g] = rst ? 1'b1 : oab[13];
            assign b_rv[g]  = !rst && oab[12] && !oab[13];
            assign b_rsh[2*g +: 2] = oab[11:10];
            assign b_rbs[g] = oab[9];
            assign b_rk[g]  = oab[8];
            assign b_rd[8*g +: 8] = oab[7:0];
            assign a_rei[g] = rst ? 1'b1 : oba[13];
            assign a_rv[g]  = !rst && oba[12] && !oba[13];
            assign a_rsh[2*g +: 2] = oba[11:10];
            assign a_rbs[g] = oba[9];
            assign a_rk[g]  = oba[8];
            assign a_rd[8*g +: 8] = oba[7:0];
        end
    endgenerate

    wire [1:0] a_state = pa.dl_state, b_state = pb.dl_state;
    wire [5:0] sa = pa.pl.ltssm_state, sb = pb.pl.ltssm_state;

    // ---------------- word-by-word compare at each sink ----------------
    integer a_exp = 0, b_exp = 0;
    always @(posedge clk) begin
        if (pb.rv && pb.rr) begin
            if (b_exp >= pa.tl.sb_w) fail("B got a word A never sent");
            else if ({pb.rl, pb.rd} !== pa.tl.sb[b_exp]) fail("B got a wrong word");
            b_exp = b_exp + 1;
        end
        if (pa.rv && pa.rr) begin
            if (a_exp >= pb.tl.sb_w) fail("A got a word B never sent");
            else if ({pa.rl, pa.rd} !== pb.tl.sb[a_exp]) fail("A got a wrong word");
            a_exp = a_exp + 1;
        end
    end

    // error pulse counters {underrun, buf_full, sd, fcpe, ovf, roll, tmo, proto, bad_dllp, bad_tlp}
    integer i;
    integer a_cnt [0:9];
    integer b_cnt [0:9];
    initial for (i = 0; i < 10; i = i + 1) begin a_cnt[i] = 0; b_cnt[i] = 0; end
    always @(posedge clk)
        for (i = 0; i < 10; i = i + 1) begin
            if (a_err[i]) a_cnt[i] = a_cnt[i] + 1;
            if (b_err[i]) b_cnt[i] = b_cnt[i] + 1;
        end

    task wait_active;
        input integer lim;
        integer t;
        begin
            t = 0;
            while ((a_state != `PCIE_DL_ACTIVE || b_state != `PCIE_DL_ACTIVE) && t < lim) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= lim) fail("link did not reach DL_Active");
        end
    endtask

    task wait_l0_rate;
        input [2:0] r;
        input integer lim;
        integer t;
        begin
            t = 0;
            while (!(sa == `PCIE_LTSSM_L0 && sb == `PCIE_LTSSM_L0 && pa.pl.rate == r) && t < lim) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= lim) fail("link did not reach L0 at the rate");
        end
    endtask

    task add_traffic;
        input integer n;
        begin
            pa.tl.to_send = pa.tl.to_send + n;
            pb.tl.to_send = pb.tl.to_send + n;
        end
    endtask

    task wait_traffic;
        input integer lim;
        integer t;
        begin
            t = 0;
            while ((pa.tl.to_send > 0 || pb.tl.to_send > 0 || pa.tl.n > 0 || pb.tl.n > 0 ||
                    b_exp < pa.tl.sb_w || a_exp < pb.tl.sb_w) && t < lim) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= lim) begin
                fail("traffic did not complete");
                $display("  x%0d: A sent %0d B got %0d words of %0d; B sent %0d A got %0d of %0d", N,
                         pa.tl.sent, b_exp, pa.tl.sb_w, pb.tl.sent, a_exp, pb.tl.sb_w);
            end
        end
    endtask

    task speed_up;
        input [2:0] r;
        begin
            @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
            repeat (20) @(posedge clk);
            wait_l0_rate(r, 400000);
        end
    endtask

    integer l, a0, b0;
    initial begin
        repeat (10) @(posedge clk);
        rst = 0;

        // ---- 1. train, DL_Active ----
        wait_active(300000);
        if (pa.pl.ltssm_state != `PCIE_LTSSM_L0 || pa.pl.rate != `PCIE_RATE_2G5) fail("not L0 at 2.5 GT/s");
        $display("x%0d: DL_Active at %0t", N, $time);

        // ---- 2. traffic at 2.5 GT/s ----
        add_traffic(40);
        wait_traffic(200000);
        if (pa.tl.sent != 40 || pb.tl.sent != 40) fail("not 40 TLPs each way");

        // ---- 3. traffic while changing speed with equalization ----
        add_traffic(120);
        speed_up(`PCIE_RATE_8G);
        speed_up(`PCIE_RATE_16G);
        speed_up(`PCIE_RATE_32G);
        wait_traffic(400000);
        if (pa.pl.eq_status != 12'hFFF || pb.pl.eq_status != 12'hFFF) fail("equalization status");
        for (l = 0; l < N; l = l + 1)
            if (pa.pl.tx_preset[4*l +: 4] != 4'd10 || pb.pl.tx_preset[4*l +: 4] != 4'd10)
                fail("preset after equalization");
        if (a_state != `PCIE_DL_ACTIVE || b_state != `PCIE_DL_ACTIVE) fail("DL left DL_Active");
        $display("x%0d: 32.0 GT/s with traffic at %0t", N, $time);

        // ---- 4. retrain at 32.0 GT/s with traffic in flight ----
        add_traffic(60);
        repeat (200) @(posedge clk);
        @(posedge clk) a_retrain <= 1; @(posedge clk) a_retrain <= 0;
        repeat (20) @(posedge clk);
        wait_l0_rate(`PCIE_RATE_32G, 200000);
        wait_traffic(400000);
        $display("x%0d: retrain with traffic done at %0t", N, $time);

        // ---- 5. Hot Reset: DL down, then up again ----
        a_hr = 1;
        i = 0;
        while (!(a_state == `PCIE_DL_INACTIVE && b_state == `PCIE_DL_INACTIVE) && i < 100000) begin
            @(posedge clk); i = i + 1;
        end
        if (i >= 100000) fail("DLs did not go DL_Inactive on Hot Reset");
        repeat (4000) @(posedge clk);
        a_hr = 0;
        wait_active(400000);
        if (pa.pl.rate != `PCIE_RATE_2G5) fail("not 2.5 GT/s after Hot Reset");
        a0 = pa.tl.sent; b0 = pb.tl.sent;
        add_traffic(20);
        wait_traffic(200000);
        if (pa.tl.sent != a0 + 20 || pb.tl.sent != b0 + 20) fail("traffic after Hot Reset");
        $display("x%0d: Hot Reset done at %0t", N, $time);

        // ---- 6. errors ----
        $display("x%0d: replay timeouts A %0d B %0d, bad TLP A %0d B %0d, bad DLLP A %0d B %0d", N,
                 a_cnt[3], b_cnt[3], a_cnt[0], b_cnt[0], a_cnt[1], b_cnt[1]);
        if (a_cnt[2] || b_cnt[2]) fail("Data Link Protocol Error");
        if (a_cnt[5] || b_cnt[5]) fail("Receiver Overflow");
        if (a_cnt[6] || b_cnt[6]) fail("FCPE");
        if (a_cnt[8] || b_cnt[8]) fail("RX buffer full");
        if (a_cnt[4] || b_cnt[4]) fail("REPLAY_NUM rollover");
        if (a_cnt[9] || b_cnt[9]) fail("TX underrun");

        done = 1;
    end

endmodule

`default_nettype wire
