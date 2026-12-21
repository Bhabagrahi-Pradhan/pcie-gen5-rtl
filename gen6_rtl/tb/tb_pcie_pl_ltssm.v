// =============================================================================
// tb_pcie_pl_ltssm.v - self-checking test for pcie_pl_ltssm (LTSSM parts A+B, equalization)
//
// Two ports, each pcie_pl_ltssm + pcie_pl_tx + pcie_pl_rx: a Downstream Port
// (PORT_TYPE RP) and an Upstream Port (PORT_TYPE EP), joined by a lane
// channel with a different delay per lane. Electrical Idle of one side's
// transmitter is the other side's rx_elec_idle. Four copies: x1; x4 with
// lane skews 0 / 3 / 1 / 5 Symbol Times; x8 and x16 (Gen6 step G2) with
// skews of 0 to 5 Symbol Times. MS_CYC is small (1 ms = 2000
// clocks), so timeouts happen quickly.
//
// Phases (both copies)
//   1. no receiver (rx_detected = 0): both ports stay in Detect
//   2. receiver present but the Upstream Port held in reset: the Downstream
//      Port goes Detect -> Polling.Active -> (24 ms timeout) -> Detect
//   3. release: both train to L0 at 2.5 GT/s; Link width, Link number, Lane
//      numbers, partner N_FTS and data rates checked; LinkUp = 1
//   4. data in L0 both ways: every DL beat arrives unchanged
//   5. Retrain from the Downstream Port, then from the Upstream Port:
//      L0 -> Recovery.RcvrLock -> RcvrCfg -> Recovery.Idle -> L0, LinkUp
//      stays 1, data still passes
//   6. speed change to 5.0 GT/s from the Downstream Port (Recovery.Speed),
//      then a retrain from the Upstream Port at 5.0 GT/s that must send EIEOS
//   7. speed change back to 2.5 GT/s (target rate lowered)
//   8. L0s from each side in turn: transmitter in Electrical Idle, then FTS +
//      SKP exit back to L0 with no Recovery
//   9. speed change to 5.0 GT/s from the Upstream Port, then L1 entry and exit
//      (through Recovery)
//  10. L2 entry and exit (through Detect), train to L0 again
//  11-13. speed change with equalization to 8.0, then 16.0, then 32.0 GT/s:
//      EQ TS2 presets, Phases 0-3 with a receiver evaluation model in each
//      port (best partner preset per Lane known to the model; the
//      Downstream Port rejects P7), the chosen presets and the status bits
//      checked, data at each rate
//  14. down to 5.0 GT/s and straight back to 32.0 GT/s: no equalization,
//      the kept presets are used
//  15. Perform Equalization at 32.0 GT/s (dir_eq): both ports equalize again
//  16. Hot Reset from the Downstream Port: the Upstream Port enters Hot
//      Reset (hot_reset = 1, LinkUp = 0) and stays while it is held; after
//      release both go through Detect and train to L0 again
//  17. Disable from the Downstream Port: both reach Disabled with the
//      transmitters in Electrical Idle (link_disabled); after release both
//      train to L0 again
//  18. Disable Scrambling requested by the Upstream Port (re-train with a
//      Hot Reset): both ports have scr_dis = 1 and data still passes
// Gen6 Flit Mode negotiation (step G4), checked at every link-up: x1 neither
// port supports Flit Mode, x4 only the Downstream Port, x8 both (Flit Mode
// negotiated), x16 both but Flit Mode Disable set at the Upstream Port.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_pl_ltssm;

    reg clk = 0;
    always #2 clk = ~clk;

    wire        done1, done4, done8, done16;
    wire [31:0] err1, err4, err8, err16;

    tb_ltssm_link #(.N(1), .SKEW(16'h0000)) u_x1 (.clk(clk), .done(done1), .errs(err1));
    tb_ltssm_link #(.N(4), .SKEW(16'h5130), .FS_A(1)) u_x4 (.clk(clk), .done(done4), .errs(err4));
    tb_ltssm_link #(.N(8), .SKEW(64'h50425130), .FS_A(1), .FS_B(1)) u_x8 (.clk(clk), .done(done8), .errs(err8));
    tb_ltssm_link #(.N(16), .SKEW(64'h4535240150425130), .FS_A(1), .FS_B(1), .FDIS_B(1)) u_x16 (.clk(clk), .done(done16), .errs(err16));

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

// -----------------------------------------------------------------------------
// one port: LTSSM + TX + RX (testbench wrapper; pcie_pl_top comes in step 8)
// -----------------------------------------------------------------------------
module tb_ltssm_port #(
    parameter N    = 1,
    parameter PT   = `PCIE_PORT_EP,
    parameter FS   = 0,                    // FLIT_SUPPORT (Gen6 step G4)
    parameter FDIS = 0                     // Flit Mode Disable
) (
    input  wire            clk,
    input  wire            rst,
    input  wire            dir_retrain,
    input  wire            dir_disable,
    input  wire            dir_hot_reset,
    input  wire            scr_dis_req,
    input  wire [2:0]      target_rate,
    input  wire            dir_speed_change,
    input  wire            dir_l0s,
    input  wire            dir_l1,
    input  wire            dir_l2,
    input  wire            dir_eq,
    input  wire [N-1:0]    rx_detected,
    input  wire [N-1:0]    rx_elec_idle,
    // DL side
    input  wire            dv,
    input  wire [31:0]     dd,
    input  wire [3:0]      dk,
    input  wire            dlast,
    input  wire            ddllp,
    output wire            dready,
    output wire            rv,
    output wire [31:0]     rd,
    output wire [3:0]      rk,
    output wire            rlast,
    output wire            rdllp,
    output wire            rerr,
    // lanes
    output wire [8*N-1:0]  t_d,
    output wire [N-1:0]    t_k, t_v, t_bs, t_ei,
    output wire [2*N-1:0]  t_sh,
    input  wire [8*N-1:0]  r_d,
    input  wire [N-1:0]    r_k, r_v, r_bs,
    input  wire [2*N-1:0]  r_sh
);
    wire [2:0]     rate;
    wire           scr_dis, lfsr_init, realign, dsk_skp;
    wire           fm;                       // Flit Mode negotiated (G11 data path)
    wire [3*N-1:0] seed;
    wire [1:0]     tx_mode;
    wire           os_req, os_skp_ctl, link_pad, lane_pad, skp_en, flush;
    wire [2:0]     os_kind;
    wire [7:0]     link_num, n_fts, rate_id, train_ctl;
    wire [8*N-1:0] lane_num;
    wire           os_ack, os_busy, idle_sym, skp_sent, data_active, underrun;

    wire [N-1:0]   o_valid, o_ok, o_bad, o_lpad, o_npad;
    wire [3*N-1:0] o_kind;
    wire [8*N-1:0] o_link, o_lane;
    wire [7:0]     o_nfts, o_rid, o_tctl;
    wire [8*N-1:0] o_y6, o_y7, o_y8, o_y9;
    wire [N-1:0]   o_teq;
    wire           t_teq;
    wire [8*N-1:0] t_e6, t_e7, t_e8;
    wire [7*N-1:0] t_e9;
    wire [1:0]     t_form;

    // equalization: Lane Equalization Control values, and a receiver evaluation model.
    // The best preset of the partner's Transmitter on Lane l is (3*l + 2) % 11 seen by
    // the Downstream Port and (3*l + 7) % 11 seen by the Upstream Port; the figure of
    // merit falls by 10 per preset step away from it.
    wire [16*N-1:0] ctl8;
    wire [8*N-1:0]  ctl16, ctl32;
    wire [4*N-1:0]  ev_p;
    wire            ev_start;
    reg             ev_done = 0;
    reg  [8*N-1:0]  ev_fom = 0;
    genvar gl;
    generate
        for (gl = 0; gl < N; gl = gl + 1) begin : g_eq
            // DSP Tx preset 4 / hint 2, USP Tx preset 3 / hint 1 at 8.0; 16/32: DSP 5, USP 6
            assign ctl8[16*gl +: 16] = {1'b0, 3'd1, 4'd3, 1'b0, 3'd2, 4'd4};
            assign ctl16[8*gl +: 8]  = {4'd6, 4'd5};
            assign ctl32[8*gl +: 8]  = {4'd6, 4'd5};
        end
    endgenerate
    integer el, ebest, ediff;
    always @(posedge clk) begin
        ev_done <= 1'b0;
        if (ev_start) begin
            repeat (20) @(posedge clk);
            for (el = 0; el < N; el = el + 1) begin
                ebest = (3 * el + ((PT == `PCIE_PORT_RP) ? 2 : 7)) % 11;
                ediff = ev_p[4*el +: 4] - ebest;
                if (ediff < 0) ediff = -ediff;
                ev_fom[8*el +: 8] <= 200 - 10 * ediff;
            end
            ev_done <= 1'b1;
        end
    end
    wire           aligned, ds_active, framing_err, rx_err, deskew_err, rx_sym, rx_idle, rnull;
    wire [N-1:0]   parity_err;

    pcie_pl_ltssm #(.PORT_TYPE(PT), .NUM_LANES(N), .MAX_RATE(`PCIE_RATE_32G), .FLIT_SUPPORT(FS),
                    .N_FTS(PT == `PCIE_PORT_RP ? 8'd40 : 8'd60), .LINK_NUM(8'd5),
                    .MS_CYC(2000), .L0S_EN(1), .TX_IDLE_MIN(32),
                    .EQ_TX_SUP(PT == `PCIE_PORT_RP ? 11'h77F : 11'h7FF)) lt (   // DSP: no P7
        .clk(clk), .rst(rst),
        .dir_retrain(dir_retrain), .dir_disable(dir_disable), .dir_hot_reset(dir_hot_reset),
        .scr_dis_req(scr_dis_req), .flit_dis(FDIS != 0), .target_rate(target_rate), .dir_speed_change(dir_speed_change),
        .dir_l0s(dir_l0s), .dir_l1(dir_l1), .dir_l2(dir_l2), .dir_eq(dir_eq),
        .eq_ctl_8g(ctl8), .eq_ctl_16g(ctl16), .eq_ctl_32g(ctl32), .eq_ctl_64g(ctl32),
        .eq_eval_start(ev_start), .eq_eval_preset(ev_p), .eq_eval_done(ev_done), .eq_eval_fom(ev_fom),
        .tx_preset(), .tx_coef(),
        .rx_detected(rx_detected), .rx_elec_idle(rx_elec_idle),
        .rx_os_valid(o_valid), .rx_os_kind(o_kind), .rx_os_ok(o_ok),
        .rx_os_link(o_link), .rx_os_link_pad(o_lpad), .rx_os_lane(o_lane), .rx_os_lane_pad(o_npad),
        .rx_os_n_fts(o_nfts), .rx_os_rate_id(o_rid), .rx_os_train_ctl(o_tctl),
        .rx_os_ts_eq(o_teq), .rx_os_sym6(o_y6), .rx_os_sym7(o_y7), .rx_os_sym8(o_y8), .rx_os_sym9(o_y9),
        .rx_sym(rx_sym), .rx_idle(rx_idle), .rx_framing_err(framing_err), .rx_realign(realign), .rx_dsk_skp(dsk_skp),
        .tx_mode(tx_mode), .tx_os_req(os_req), .tx_os_kind(os_kind), .tx_os_skp_ctl(os_skp_ctl),
        .tx_link_num(link_num), .tx_link_pad(link_pad), .tx_lane_num(lane_num), .tx_lane_pad(lane_pad),
        .tx_n_fts(n_fts), .tx_rate_id(rate_id), .tx_train_ctl(train_ctl),
        .tx_ts_eq(t_teq), .tx_eq_sym6(t_e6), .tx_eq_sym7(t_e7), .tx_eq_sym8(t_e8), .tx_eq_sym9(t_e9), .tx_ts1b_form(t_form),
        .tx_skp_en(skp_en), .tx_flush(flush),
        .tx_os_ack(os_ack), .tx_os_busy(os_busy), .tx_idle_sym(idle_sym),
        .rate(rate), .scr_dis(scr_dis), .lane_seed(seed), .lfsr_init(lfsr_init),
        .link_up(), .ltssm_state(), .link_width(), .partner_n_fts(), .partner_rate_id(), .flit_mode_active(fm),
        .hot_reset(), .link_disabled(), .tx_in_l0s(), .rx_in_l0s(), .eq_status());

    // Flit Mode (G11): no flit layer here, the PL sends IDLE Flits itself
    pcie_pl_tx #(.NUM_LANES(N), .PB_AW(6), .SKP_INT_8B(400)) tx (
        .clk(clk), .rst(rst),
        .rate(rate), .tx_mode(tx_mode), .scr_dis(scr_dis), .lane_seed(seed),
        .lfsr_init(lfsr_init), .skp_en(skp_en), .flush(flush), .flit_mode(fm),
        .fo_valid(1'b0), .fo_data({((N >= 4) ? N / 4 : 1){32'h0}}), .fo_sof(1'b0), .fo_ready(), .flit_fill(),
        .os_req(os_req), .os_kind(os_kind), .os_skp_ctl(os_skp_ctl), .link_num(link_num), .link_pad(link_pad),
        .lane_num(lane_num), .lane_pad(lane_pad), .n_fts(n_fts), .rate_id(rate_id),
        .train_ctl(train_ctl), .ts_eq(t_teq), .eq_sym6(t_e6), .eq_sym7(t_e7),
        .eq_sym8(t_e8), .eq_sym9(t_e9), .ts1b_form(t_form),
        .os_ack(os_ack), .skp_sent(skp_sent), .data_active(data_active),
        .tx_os_busy(os_busy), .tx_idle_sym(idle_sym),
        .dl2pl_valid(dv), .dl2pl_data(dd), .dl2pl_keep(dk), .dl2pl_last(dlast),
        .dl2pl_is_dllp(ddllp), .dl2pl_ready(dready),
        .lane_tx_data(t_d), .lane_tx_datak(t_k), .lane_tx_valid(t_v),
        .lane_tx_block_start(t_bs), .lane_tx_sync_hdr(t_sh), .lane_tx_elec_idle(t_ei),
        .err_underrun(underrun));

    pcie_pl_rx #(.NUM_LANES(N)) rx (
        .clk(clk), .rst(rst), .rate(rate), .scr_dis(scr_dis), .lane_seed(seed),
        .lfsr_init(lfsr_init), .realign(realign), .dsk_skp(dsk_skp), .flit_mode(fm),
        .fi_valid(), .fi_data(), .fi_sof(),
        .lane_rx_data(r_d), .lane_rx_datak(r_k), .lane_rx_valid(r_v),
        .lane_rx_block_start(r_bs), .lane_rx_sync_hdr(r_sh),
        .os_valid(o_valid), .os_kind(o_kind), .os_ok(o_ok), .os_bad(o_bad),
        .os_link(o_link), .os_link_pad(o_lpad), .os_lane(o_lane), .os_lane_pad(o_npad),
        .os_n_fts(o_nfts), .os_rate_id(o_rid), .os_train_ctl(o_tctl), .os_ts_eq(o_teq),
        .os_sym6(o_y6), .os_sym7(o_y7), .os_sym8(o_y8), .os_sym9(o_y9),
        .pl2dl_valid(rv), .pl2dl_data(rd), .pl2dl_keep(rk), .pl2dl_last(rlast),
        .pl2dl_is_dllp(rdllp), .pl2dl_err(rerr), .pl2dl_nullified(rnull),
        .aligned(aligned), .ds_active(ds_active), .framing_err(framing_err),
        .rx_err(rx_err), .deskew_err(deskew_err), .parity_err(parity_err),
        .rx_sym(rx_sym), .rx_idle(rx_idle));
endmodule

// -----------------------------------------------------------------------------
// one link: Downstream Port (a) <-> Upstream Port (b), with the test sequence
// -----------------------------------------------------------------------------
module tb_ltssm_link #(
    parameter N    = 1,
    parameter [63:0] SKEW = 64'h0,        // 4 bits of delay per lane, lane 0 in [3:0]
    parameter FS_A = 0, FS_B = 0,         // FLIT_SUPPORT of each port (Gen6 step G4)
    parameter FDIS_B = 0                  // Flit Mode Disable at the Upstream Port
) (
    input  wire        clk,
    output reg         done,
    output reg  [31:0] errs
);
    localparam FM = (FS_A != 0 && FS_B != 0 && FDIS_B == 0);   // Flit Mode negotiated
    reg rst_a = 1, rst_b = 1;
    reg det = 0;
    reg a_retrain = 0, b_retrain = 0, a_dis = 0, a_hr = 0, b_scr = 0;
    reg a_spd = 0, b_spd = 0, a_l0s = 0, b_l0s = 0, a_l1 = 0, b_l1 = 0, a_l2 = 0, b_l2 = 0;
    reg [2:0] a_tgt = `PCIE_RATE_5G, b_tgt = `PCIE_RATE_5G;
    reg a_eq = 0;

    initial begin errs = 0; done = 0; end
    task fail;
        input [8*64-1:0] msg;
        begin
            errs = errs + 1;
            if (errs < 30) $display("ERROR x%0d: %0s at %0t", N, msg, $time);
        end
    endtask

    // ---------------- ports ----------------
    wire [8*N-1:0] a_td, b_td, a_rd, b_rd;
    wire [N-1:0]   a_tk, a_tv, a_tbs, a_tei, b_tk, b_tv, b_tbs, b_tei;
    wire [N-1:0]   a_rk, a_rv, a_rbs, a_rei, b_rk, b_rv, b_rbs, b_rei;
    wire [2*N-1:0] a_tsh, b_tsh, a_rsh, b_rsh;

    reg            a_dv = 0, a_dlast = 0, b_dv = 0, b_dlast = 0;
    reg  [31:0]    a_dd = 0, b_dd = 0;
    reg  [3:0]     a_dk = 0, b_dk = 0;
    wire           a_drdy, b_drdy;
    wire           a_rv_, b_rv_, a_rlast, b_rlast, a_rdllp, b_rdllp, a_rerr, b_rerr;
    wire [31:0]    a_rdat, b_rdat;
    wire [3:0]     a_rkeep, b_rkeep;

    tb_ltssm_port #(.N(N), .PT(`PCIE_PORT_RP), .FS(FS_A)) pa (
        .clk(clk), .rst(rst_a), .dir_retrain(a_retrain), .dir_disable(a_dis),
        .dir_hot_reset(a_hr), .scr_dis_req(1'b0), .target_rate(a_tgt), .dir_speed_change(a_spd),
        .dir_l0s(a_l0s), .dir_l1(a_l1), .dir_l2(a_l2), .dir_eq(a_eq), .rx_detected({N{det}}), .rx_elec_idle(a_rei),
        .dv(a_dv), .dd(a_dd), .dk(a_dk), .dlast(a_dlast), .ddllp(1'b0), .dready(a_drdy),
        .rv(a_rv_), .rd(a_rdat), .rk(a_rkeep), .rlast(a_rlast), .rdllp(a_rdllp), .rerr(a_rerr),
        .t_d(a_td), .t_k(a_tk), .t_v(a_tv), .t_bs(a_tbs), .t_ei(a_tei), .t_sh(a_tsh),
        .r_d(a_rd), .r_k(a_rk), .r_v(a_rv), .r_bs(a_rbs), .r_sh(a_rsh));

    tb_ltssm_port #(.N(N), .PT(`PCIE_PORT_EP), .FS(FS_B), .FDIS(FDIS_B)) pb (
        .clk(clk), .rst(rst_b), .dir_retrain(b_retrain), .dir_disable(1'b0),
        .dir_hot_reset(1'b0), .scr_dis_req(b_scr), .target_rate(b_tgt), .dir_speed_change(b_spd),
        .dir_l0s(b_l0s), .dir_l1(b_l1), .dir_l2(b_l2), .dir_eq(1'b0), .rx_detected({N{det}}), .rx_elec_idle(b_rei),
        .dv(b_dv), .dd(b_dd), .dk(b_dk), .dlast(b_dlast), .ddllp(1'b0), .dready(b_drdy),
        .rv(b_rv_), .rd(b_rdat), .rk(b_rkeep), .rlast(b_rlast), .rdllp(b_rdllp), .rerr(b_rerr),
        .t_d(b_td), .t_k(b_tk), .t_v(b_tv), .t_bs(b_tbs), .t_ei(b_tei), .t_sh(b_tsh),
        .r_d(b_rd), .r_k(b_rk), .r_v(b_rv), .r_bs(b_rbs), .r_sh(b_rsh));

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
            // a port held in reset drives Electrical Idle
            assign b_rei[g] = rst_a ? 1'b1 : oab[13];
            assign b_rv[g]  = !rst_a && oab[12] && !oab[13];
            assign b_rsh[2*g +: 2] = oab[11:10];
            assign b_rbs[g] = oab[9];
            assign b_rk[g]  = oab[8];
            assign b_rd[8*g +: 8] = oab[7:0];
            assign a_rei[g] = rst_b ? 1'b1 : oba[13];
            assign a_rv[g]  = !rst_b && oba[12] && !oba[13];
            assign a_rsh[2*g +: 2] = oba[11:10];
            assign a_rbs[g] = oba[9];
            assign a_rk[g]  = oba[8];
            assign a_rd[8*g +: 8] = oba[7:0];
        end
    endgenerate

    // ---------------- state shortcuts ----------------
    wire [5:0] sa = pa.lt.ltssm_state, sb = pb.lt.ltssm_state;
    wire       upa = pa.lt.link_up, upb = pb.lt.link_up;

    // states visited (cleared by the sequence)
    reg [31:0] vis_a = 0, vis_b = 0;
    reg        up_b_dropped = 0;
    reg        vclr = 0;
    always @(posedge clk) begin
        vis_a <= vclr ? (32'd1 << sa) : vis_a | (32'd1 << sa);
        vis_b <= vclr ? (32'd1 << sb) : vis_b | (32'd1 << sb);
        up_b_dropped <= vclr ? !upb : up_b_dropped | !upb;
    end
    task clr_vis;
        begin
            vclr <= 1; @(posedge clk); vclr <= 0; @(posedge clk);
        end
    endtask

    // EIEOS sent by a (cleared with the visit flags), FTS received by b
    integer n_eieos_a = 0, n_fts_a = 0;
    always @(posedge clk) begin
        if (vclr) begin n_eieos_a = 0; n_fts_a = 0; end
        if (pa.tx.os_ack && pa.lt.kind_q == `PCIE_OS_EIEOS) n_eieos_a = n_eieos_a + 1;
        if (pa.tx.os_ack && pa.lt.kind_q == `PCIE_OS_FTS) n_fts_a = n_fts_a + 1;
    end

    // ---------------- data: scoreboards both ways ----------------
    reg  [36:0] qab [0:255];          // {last, keep, data} a -> b
    reg  [36:0] qba [0:255];
    integer wab = 0, rab = 0, wba = 0, rba = 0;
    integer seqn = 0;

    always @(posedge clk) begin
        if (b_rv_) begin
            if (rab >= wab) fail("a->b: unexpected beat");
            else if ({b_rlast, b_rkeep, b_rdat} != qab[rab[7:0]] || b_rerr) fail("a->b: beat differs");
            rab = rab + 1;
        end
        if (a_rv_) begin
            if (rba >= wba) fail("b->a: unexpected beat");
            else if ({a_rlast, a_rkeep, a_rdat} != qba[rba[7:0]] || a_rerr) fail("b->a: beat differs");
            rba = rba + 1;
        end
    end

    // send one TLP of nb beats from a (dir 0) or b (dir 1)
    task send_tlp;
        input dir; input integer nb;
        integer k;
        reg [36:0] e;
        begin
            for (k = 0; k < nb; k = k + 1) begin
                if (k == 0) e = {1'b0, 4'b1100, 4'h0, seqn[11:0], 16'h0};
                else        e = {(k == nb - 1), 4'b1111, $random};
                if (dir == 0) begin
                    a_dv <= 1; {a_dlast, a_dk, a_dd} <= e; qab[wab[7:0]] = e; wab = wab + 1;
                    @(posedge clk); while (!a_drdy) @(posedge clk);
                    a_dv <= 0;
                end else begin
                    b_dv <= 1; {b_dlast, b_dk, b_dd} <= e; qba[wba[7:0]] = e; wba = wba + 1;
                    @(posedge clk); while (!b_drdy) @(posedge clk);
                    b_dv <= 0;
                end
            end
            seqn = seqn + 1;
        end
    endtask

    // In Flit Mode (x8) the data path carries flits (G11) and this wrapper has
    // no flit layer: the Link just runs on IDLE Flits, no DL beats are sent.
    task traffic;
        integer t;
        begin
            if (!FM) for (t = 0; t < 3; t = t + 1) begin
                send_tlp(0, 5 + t);
                send_tlp(1, 6 + t);
            end
            repeat (2000) @(posedge clk);
            if (rab != wab) fail("a->b: beats missing");
            if (rba != wba) fail("b->a: beats missing");
        end
    endtask

    // wait until both in L0 (limit in clocks)
    task wait_l0;
        input integer lim;
        integer t;
        begin
            t = 0;
            while (!(sa == `PCIE_LTSSM_L0 && sb == `PCIE_LTSSM_L0) && t < lim) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= lim) fail("link did not reach L0");
            repeat (50) @(posedge clk);
        end
    endtask

    reg [2:0] exp_rate = `PCIE_RATE_2G5;
    task check_up;
        begin
            if (!upa || !upb) fail("LinkUp not 1 in L0");
            if (pa.lt.link_width != N || pb.lt.link_width != N) fail("link width");
            if (pa.lt.link_sel != 8'd5 || pb.lt.link_sel != 8'd5) fail("Link number");
            // N_FTS is Reserved (sent as 0) once Flit Mode is negotiated
            if (pa.lt.partner_n_fts != (FM ? 8'd0 : 8'd60) ||
                pb.lt.partner_n_fts != (FM ? 8'd0 : 8'd40)) fail("partner N_FTS");
            if (!pa.lt.partner_rate_id[1] || !pb.lt.partner_rate_id[1]) fail("partner rates");
            // Gen6 G4: Flit Mode Supported sent, and negotiated only if both send it
            if (pa.lt.tx_rate_id[0] !== (FS_A != 0) || pb.lt.tx_rate_id[0] !== (FS_B != 0 && FDIS_B == 0))
                fail("Flit Mode Supported bit in TS");
            if (pa.lt.flit_mode_active !== (FS_A != 0 && FS_B != 0 && FDIS_B == 0) ||
                pb.lt.flit_mode_active !== (FS_A != 0 && FS_B != 0 && FDIS_B == 0))
                fail("flit_mode_active");
            if (pa.lt.rate != exp_rate || pb.lt.rate != exp_rate) fail("rate");
            if (sa != `PCIE_LTSSM_L0 || sb != `PCIE_LTSSM_L0) fail("not in L0");
        end
    endtask

    // presets after equalization: the Upstream Port's Transmitter uses what the
    // Downstream Port's evaluation found best, and the reverse; the Downstream
    // Port rejects P7, so a Lane whose best preset is P7 (Lane 0, and Lane 11
    // at x16) ends on P6 (first of the two next best)
    task check_eq;
        input integer r;
        integer l;
        begin
            if (pa.lt.eq_status[4*r +: 4] != 4'hF || pb.lt.eq_status[4*r +: 4] != 4'hF) fail("equalization status");
            for (l = 0; l < N; l = l + 1) begin
                if (pb.lt.c_p[l] != (3 * l + 2) % 11) fail("USP preset after equalization");
                if (pa.lt.c_p[l] != (((3 * l + 7) % 11 == 7) ? 6 : (3 * l + 7) % 11)) fail("DSP preset after equalization");
            end
        end
    endtask

    task speed_eq;
        input [2:0] r;
        input integer ri;
        begin
            clr_vis;
            @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
            repeat (20) @(posedge clk);
            wait_l0(400000);
            exp_rate = r;
            check_up;
            if (!vis_a[`PCIE_LTSSM_RCV_EQ] || !vis_b[`PCIE_LTSSM_RCV_EQ] || up_b_dropped)
                fail("equalization path");
            check_eq(ri);
            traffic;
        end
    endtask

    integer t;
    initial begin
        repeat (10) @(posedge clk);
        rst_a = 0;

        // ---- 1. no receiver ----
        repeat (30000) @(posedge clk);
        if (vis_a & ~((32'd1 << `PCIE_LTSSM_DETECT_QUIET) | (32'd1 << `PCIE_LTSSM_DETECT_ACT)))
            fail("left Detect without a receiver");

        // ---- 2. receiver, partner in reset: Polling.Active times out ----
        det = 1; clr_vis;
        t = 0;
        while (!(vis_a[`PCIE_LTSSM_POLL_ACT] && sa == `PCIE_LTSSM_DETECT_QUIET) && t < 120000) begin
            @(posedge clk); t = t + 1;
        end
        if (t >= 120000) fail("Polling.Active did not time out to Detect");
        if (upa) fail("LinkUp with no partner");

        // ---- 3. train ----
        rst_b = 0; clr_vis;
        wait_l0(200000);
        check_up;
        if (!vis_a[`PCIE_LTSSM_POLL_CFG] || !vis_a[`PCIE_LTSSM_CFG_LN_WAIT] || !vis_a[`PCIE_LTSSM_CFG_COMPLETE] ||
            !vis_b[`PCIE_LTSSM_CFG_LW_ACC] || !vis_b[`PCIE_LTSSM_CFG_IDLE])
            fail("training path");
        $display("x%0d: link up at %0t", N, $time);

        // ---- 4. data ----
        traffic;

        // ---- 5. retrain from each side ----
        clr_vis;
        @(posedge clk) a_retrain <= 1; @(posedge clk) a_retrain <= 0;
        repeat (20) @(posedge clk);
        wait_l0(50000);
        if (!vis_a[`PCIE_LTSSM_RCV_LOCK] || !vis_a[`PCIE_LTSSM_RCV_CFG] || !vis_a[`PCIE_LTSSM_RCV_IDLE] ||
            !vis_b[`PCIE_LTSSM_RCV_LOCK] || !vis_b[`PCIE_LTSSM_RCV_IDLE])
            fail("retrain (DSP) path");
        if (vis_a[`PCIE_LTSSM_DETECT_QUIET] || vis_b[`PCIE_LTSSM_CFG_LW_START] || up_b_dropped)
            fail("retrain (DSP) dropped the link");
        check_up;
        clr_vis;
        @(posedge clk) b_retrain <= 1; @(posedge clk) b_retrain <= 0;
        repeat (20) @(posedge clk);
        wait_l0(50000);
        if (!vis_a[`PCIE_LTSSM_RCV_LOCK] || !vis_b[`PCIE_LTSSM_RCV_CFG] || up_b_dropped)
            fail("retrain (USP) path");
        check_up;
        traffic;
        $display("x%0d: retrain done at %0t", N, $time);


        // ---- 6. speed change up to 5.0 GT/s (Downstream Port) ----
        clr_vis;
        @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
        repeat (20) @(posedge clk);
        wait_l0(100000);
        exp_rate = `PCIE_RATE_5G;
        check_up;
        if (!vis_a[`PCIE_LTSSM_RCV_SPEED] || !vis_b[`PCIE_LTSSM_RCV_SPEED] || up_b_dropped)
            fail("speed change up path");
        traffic;
        // retrain at 5.0 GT/s: EIEOS before TS1, stays at 5.0
        clr_vis;
        @(posedge clk) b_retrain <= 1; @(posedge clk) b_retrain <= 0;
        repeat (20) @(posedge clk);
        wait_l0(50000);
        check_up;
        if (vis_a[`PCIE_LTSSM_RCV_SPEED] || n_eieos_a == 0) fail("retrain at 5.0 GT/s");
        $display("x%0d: 5.0 GT/s at %0t", N, $time);

        // ---- 7. speed change down to 2.5 GT/s (target lowered) ----
        clr_vis;
        a_tgt = `PCIE_RATE_2G5;
        @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
        repeat (20) @(posedge clk);
        wait_l0(100000);
        exp_rate = `PCIE_RATE_2G5;
        check_up;
        if (!vis_a[`PCIE_LTSSM_RCV_SPEED] || up_b_dropped) fail("speed change down path");
        traffic;
        a_tgt = `PCIE_RATE_5G;

        // ---- 8. L0s: each Transmitter in turn (Flit Mode: L0s Enable ignored) ----
        if (FM) begin
            a_l0s = 1;  b_l0s = 1;
            repeat (3000) @(posedge clk);
            if (pa.lt.tx_in_l0s || pb.lt.tx_in_l0s || pa.lt.rx_in_l0s || pb.lt.rx_in_l0s ||
                !pa.lt.link_up || !pb.lt.link_up)
                fail("L0s entered in Flit Mode");
            a_l0s = 0;  b_l0s = 0;
            traffic;
            $display("x%0d: L0s ignored in Flit Mode at %0t", N, $time);
        end else begin
        a_l0s = 1;
        t = 0;
        while (!(pa.lt.tx_in_l0s && pb.lt.rx_in_l0s && pa.lt.tl0s == 3'd4) && t < 20000) begin @(posedge clk); t = t + 1; end
        if (t >= 20000) fail("Tx_L0s / Rx_L0s not reached (a)");
        repeat (500) @(posedge clk);
        if (!(&a_tei)) fail("L0s: transmitter not in Electrical Idle");
        clr_vis;
        a_l0s = 0;
        t = 0;
        while ((pa.lt.tx_in_l0s || pb.lt.rx_in_l0s) && t < 20000) begin @(posedge clk); t = t + 1; end
        if (t >= 20000) fail("L0s exit (a)");
        repeat (100) @(posedge clk);
        if (vis_a[`PCIE_LTSSM_RCV_LOCK] || vis_b[`PCIE_LTSSM_RCV_LOCK] || n_fts_a < 40) fail("L0s exit went to Recovery (a)");
        traffic;
        b_l0s = 1;
        t = 0;
        while (!(pb.lt.tx_in_l0s && pa.lt.rx_in_l0s && pb.lt.tl0s == 3'd4) && t < 20000) begin @(posedge clk); t = t + 1; end
        if (t >= 20000) fail("Tx_L0s / Rx_L0s not reached (b)");
        repeat (500) @(posedge clk);
        clr_vis;
        b_l0s = 0;
        t = 0;
        while ((pb.lt.tx_in_l0s || pa.lt.rx_in_l0s) && t < 20000) begin @(posedge clk); t = t + 1; end
        repeat (100) @(posedge clk);
        if (t >= 20000 || vis_a[`PCIE_LTSSM_RCV_LOCK] || vis_b[`PCIE_LTSSM_RCV_LOCK]) fail("L0s exit (b)");
        traffic;
        $display("x%0d: L0s done at %0t", N, $time);
        end

        // ---- 9. speed change up from the Upstream Port, then L1 at 5.0 GT/s ----
        clr_vis;
        @(posedge clk) b_spd <= 1; @(posedge clk) b_spd <= 0;
        repeat (20) @(posedge clk);
        wait_l0(100000);
        exp_rate = `PCIE_RATE_5G;
        check_up;
        if (!vis_b[`PCIE_LTSSM_RCV_SPEED]) fail("speed change (USP) path");
        traffic;
        a_l1 = 1; b_l1 = 1;
        t = 0;
        while (!(sa == `PCIE_LTSSM_L1 && sb == `PCIE_LTSSM_L1) && t < 20000) begin @(posedge clk); t = t + 1; end
        if (t >= 20000) fail("L1 not reached");
        repeat (2000) @(posedge clk);
        if (sa != `PCIE_LTSSM_L1 || sb != `PCIE_LTSSM_L1 || !(&a_tei) || !(&b_tei) || !upa || !upb)
            fail("L1 not held");
        clr_vis;
        a_l1 = 0; b_l1 = 0;
        wait_l0(100000);
        check_up;
        if (!vis_a[`PCIE_LTSSM_RCV_LOCK] || !vis_b[`PCIE_LTSSM_RCV_LOCK] || up_b_dropped) fail("L1 exit path");
        traffic;
        $display("x%0d: L1 done at %0t", N, $time);

        // ---- 10. L2: Downstream Port releases, both retrain from Detect ----
        a_l2 = 1; b_l2 = 1;
        t = 0;
        while (!(sa == `PCIE_LTSSM_L2 && sb == `PCIE_LTSSM_L2) && t < 20000) begin @(posedge clk); t = t + 1; end
        if (t >= 20000) fail("L2 not reached");
        repeat (5000) @(posedge clk);
        if (sa != `PCIE_LTSSM_L2 || sb != `PCIE_LTSSM_L2) fail("L2 not held");
        clr_vis;
        b_l2 = 0;
        a_l2 = 0;
        wait_l0(200000);
        exp_rate = `PCIE_RATE_2G5;
        check_up;
        if (!vis_b[`PCIE_LTSSM_DETECT_QUIET] || !vis_a[`PCIE_LTSSM_POLL_ACT]) fail("L2 exit path");
        traffic;
        $display("x%0d: L2 done at %0t", N, $time);

        // ---- 11-13. speed change with equalization: 8.0, then 16.0, then 32.0 GT/s ----
        a_tgt = `PCIE_RATE_32G; b_tgt = `PCIE_RATE_32G;
        speed_eq(`PCIE_RATE_8G, 0);
        $display("x%0d: 8.0 GT/s equalized at %0t", N, $time);
        speed_eq(`PCIE_RATE_16G, 1);
        $display("x%0d: 16.0 GT/s equalized at %0t", N, $time);
        speed_eq(`PCIE_RATE_32G, 2);
        $display("x%0d: 32.0 GT/s equalized at %0t", N, $time);

        // ---- 14. down to 5.0 GT/s and straight back to 32.0 with the kept settings ----
        clr_vis;
        a_tgt = `PCIE_RATE_5G;
        @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
        repeat (20) @(posedge clk);
        wait_l0(400000);
        exp_rate = `PCIE_RATE_5G;
        check_up;
        traffic;
        clr_vis;
        a_tgt = `PCIE_RATE_32G;
        @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
        repeat (20) @(posedge clk);
        wait_l0(400000);
        exp_rate = `PCIE_RATE_32G;
        check_up;
        if (vis_a[`PCIE_LTSSM_RCV_EQ] || vis_b[`PCIE_LTSSM_RCV_EQ]) fail("equalized again");
        check_eq(2);
        traffic;

        // ---- 15. Perform Equalization at 32.0 GT/s (Downstream Port) ----
        clr_vis;
        @(posedge clk) a_eq <= 1; @(posedge clk) a_eq <= 0;
        repeat (20) @(posedge clk);
        wait_l0(400000);
        check_up;
        if (!vis_a[`PCIE_LTSSM_RCV_EQ] || !vis_b[`PCIE_LTSSM_RCV_EQ] || up_b_dropped) fail("equalization redo path");
        check_eq(2);
        traffic;
        $display("x%0d: equalization redo done at %0t", N, $time);
        exp_rate = `PCIE_RATE_2G5;

        // ---- 16. Hot Reset ----
        clr_vis;
        a_hr = 1;
        t = 0;
        while (!(pb.lt.hot_reset && pa.lt.hr_ack) && t < 50000) begin @(posedge clk); t = t + 1; end
        if (t >= 50000) fail("Hot Reset not reached");
        repeat (20000) @(posedge clk);                    // 10 ms held
        if (!pb.lt.hot_reset || upb || upa) fail("Hot Reset not held");
        a_hr = 0;
        clr_vis;
        t = 0;
        while (!(sa == `PCIE_LTSSM_DETECT_QUIET || sa == `PCIE_LTSSM_DETECT_ACT) && t < 1000) begin @(posedge clk); t = t + 1; end
        wait_l0(200000);
        if (!vis_b[`PCIE_LTSSM_DETECT_QUIET] && !vis_b[`PCIE_LTSSM_DETECT_ACT]) fail("USP did not go through Detect");
        check_up;
        traffic;
        $display("x%0d: hot reset done at %0t", N, $time);

        // ---- 17. Disable ----
        a_dis = 1;
        t = 0;
        while (!(pa.lt.link_disabled && pb.lt.link_disabled) && t < 50000) begin @(posedge clk); t = t + 1; end
        if (t >= 50000) fail("Disabled not reached");
        repeat (100) @(posedge clk);
        if (!(&a_tei) || !(&b_tei) || upa || upb) fail("Disabled: not in Electrical Idle / LinkUp");
        repeat (10000) @(posedge clk);
        if (!pa.lt.link_disabled || !pb.lt.link_disabled) fail("Disabled not held");
        a_dis = 0;
        wait_l0(200000);
        check_up;
        traffic;
        $display("x%0d: disable done at %0t", N, $time);

        // ---- 18. Disable Scrambling, via Hot Reset ----
        b_scr = 1;
        a_hr = 1;
        t = 0;
        while (!pb.lt.hot_reset && t < 50000) begin @(posedge clk); t = t + 1; end
        repeat (4000) @(posedge clk);
        a_hr = 0;
        repeat (100) @(posedge clk);
        wait_l0(200000);
        check_up;
        if (!pa.lt.scr_dis || !pb.lt.scr_dis) fail("scrambling not disabled");
        traffic;
        $display("x%0d: scrambling disabled, done at %0t", N, $time);

        done = 1;
    end

endmodule

`default_nettype wire
