// =============================================================================
// pcie_link.v - everything below the Transaction Layer (plan step G16)
//
//              Non-Flit TLPs (pcie_tl_ep format)
//   tl2dl_* / dl2tl_* / fc_* ──► pcie_tl_flit_hdr (pass-through in Non-Flit Mode)
//                                   │                        │
//                      flit_mode_active = 0       flit_mode_active = 1
//                                   ▼                        ▼
//                             pcie_dl_top              pcie_fl_dl
//                          dl2pl_* / pl2dl_*          fo_* / fi_*
//                                   └──────► pcie_pl_top ◄───┘ ══ lanes
//
// What it does
//   * One Port's Link stack for a Non-Flit TL: the TLP header converter
//     (G10), the Non-Flit DL (pcie_dl_top), the Flit Mode DL (pcie_fl_dl,
//     G9) and the PL (pcie_pl_top, G2-G13). pcie_top puts pcie_tl_ep on top
//     of it; a testbench can drive it directly as a Root Port model.
//   * The PL decides the mode: flit_mode_active is set in Configuration
//     while LinkUp = 0 and cleared in Detect (G4), so it only changes while
//     both DLs are DL_Inactive. It selects (architecture D27):
//       - which DL sees LinkUp (the other one stays DL_Inactive, so its
//         queues are empty and it sends nothing),
//       - which DL the PL data path talks to (dl2pl_* / pl2dl_* for
//         Non-Flit, fo_* / fi_* for Flit Mode; the unused side is gated),
//       - which DL the converter's DL side and the credit releases go to,
//         and whose dl_up / fc_lim_* the TL sees,
//       - the converter's flit_mode (pass-through when 0).
//   * dl_retrain to the LTSSM = Non-Flit REPLAY_NUM rollover or the flit
//     DL's retrain request. rate64 = the PL runs at 64.0 GT/s.
//   * Data Link Feature: Scaled Flow Control supported (local_feat bit 0);
//     the Flit Mode DL forces its own feature rules.
//
// Limits: the PL's DL side is 32 bits (one DW per clock, D13); VC0 only; no
// L0p (G14 deferred). The DL parameters below must fit the TL's RX FIFO
// (pcie_tl_ep RX_FIFO_AW) and, in Flit Mode, FF_AW must hold as many flits
// as the header credits advertised (a flit may carry a single TLP, D13).
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_link #(
    parameter PORT_TYPE    = `PCIE_PORT_EP,
    parameter NUM_LANES    = 4,
    parameter MAX_RATE     = `PCIE_RATE_64G,
    parameter FLIT_SUPPORT = 1,
    // ---- PL ----
    parameter N_FTS        = 8'd128,
    parameter LINK_NUM     = 8'd0,
    parameter MS_CYC       = 250000,      // clocks per ms (LTSSM timeouts)
    parameter L0S_EN       = 1,
    parameter TX_IDLE_MIN  = 32,
    parameter EQ_PH23      = 1,
    parameter EQ_FS        = 24,
    parameter EQ_LF        = 8,
    parameter EQ_TRY       = 11'h7FF,
    parameter EQ_TX_SUP    = 11'h7FF,
    parameter EQ_RQ_US     = 2000,
    // ---- DL, both modes ----
    parameter FEAT_TX_INTERVAL = 4096,
    parameter ADV_PH   = 16,
    parameter ADV_PD   = 128,
    parameter ADV_NPH  = 16,
    parameter ADV_NPD  = 16,
    parameter ADV_CPLH = 0,               // 0 = infinite
    parameter ADV_CPLD = 0,
    parameter INIT_TX_INTERVAL = 1024,
    parameter UPD_INTERVAL     = 4096,
    // ---- Non-Flit DL ----
    parameter NF_RB_AW       = 10,
    parameter NF_MAX_TLP_DW  = 69,
    parameter NF_REPLAY_LIMIT = 6000,
    parameter NF_RXB_AW      = 10,
    parameter NF_ACK_LIMIT   = 256,
    // ---- Flit Mode DL ----
    parameter FL_IB_AW     = 11,
    parameter FL_FF_AW     = 6,
    parameter FL_RB_AW     = 5,
    parameter FL_TO_LIMIT  = 1500,
    parameter FL_NIW_FLITS = 16
) (
    input  wire                     clk,
    input  wire                     rst,

    // ---- Transaction Layer (Non-Flit TLP format, as pcie_tl_ep) ----
    input  wire                     tl2dl_valid,
    input  wire [31:0]              tl2dl_data,
    input  wire                     tl2dl_last,
    output wire                     tl2dl_ready,
    output wire                     dl2tl_valid,
    output wire [31:0]              dl2tl_data,
    output wire                     dl2tl_last,
    input  wire                     dl2tl_ready,
    output wire                     dl_up,
    output wire [11:0]              fc_lim_ph,
    output wire [15:0]              fc_lim_pd,
    output wire [11:0]              fc_lim_nph,
    output wire [15:0]              fc_lim_npd,
    output wire [11:0]              fc_lim_cplh,
    output wire [15:0]              fc_lim_cpld,
    output wire [5:0]               fc_inf,
    output wire [1:0]               fc_hdr_scale,
    output wire [1:0]               fc_data_scale,
    input  wire                     fc_rel_valid,
    input  wire [1:0]               fc_rel_type,
    input  wire [8:0]               fc_rel_data,

    // ---- LTSSM directives (registers / upper layers) ----
    input  wire                     dir_retrain,
    input  wire                     dir_disable,
    input  wire                     dir_hot_reset,
    input  wire                     dir_speed_change,
    input  wire [2:0]               target_rate,
    input  wire                     flit_dis,
    input  wire                     scr_dis_req,
    input  wire                     dir_l0s,
    input  wire                     dir_l1,
    input  wire                     dir_l2,
    input  wire                     dir_eq,
    input  wire [16*NUM_LANES-1:0]  eq_ctl_8g,
    input  wire [8*NUM_LANES-1:0]   eq_ctl_16g,
    input  wire [8*NUM_LANES-1:0]   eq_ctl_32g,
    input  wire [8*NUM_LANES-1:0]   eq_ctl_64g,

    // ---- lanes ----
    input  wire [NUM_LANES-1:0]     rx_detected,
    input  wire [NUM_LANES-1:0]     rx_elec_idle,
    output wire [8*NUM_LANES-1:0]   lane_tx_data,
    output wire [NUM_LANES-1:0]     lane_tx_datak,
    output wire [NUM_LANES-1:0]     lane_tx_valid,
    output wire [NUM_LANES-1:0]     lane_tx_block_start,
    output wire [2*NUM_LANES-1:0]   lane_tx_sync_hdr,
    output wire [NUM_LANES-1:0]     lane_tx_elec_idle,
    input  wire [8*NUM_LANES-1:0]   lane_rx_data,
    input  wire [NUM_LANES-1:0]     lane_rx_datak,
    input  wire [NUM_LANES-1:0]     lane_rx_valid,
    input  wire [NUM_LANES-1:0]     lane_rx_block_start,
    input  wire [2*NUM_LANES-1:0]   lane_rx_sync_hdr,

    // ---- PHY equalization ----
    output wire                     eq_eval_start,
    output wire [4*NUM_LANES-1:0]   eq_eval_preset,
    input  wire                     eq_eval_done,
    input  wire [8*NUM_LANES-1:0]   eq_eval_fom,
    output wire [4*NUM_LANES-1:0]   tx_preset,
    output wire [18*NUM_LANES-1:0]  tx_coef,

    // ---- status ----
    output wire [5:0]               ltssm_state,
    output wire [2:0]               rate,
    output wire [5:0]               link_width,
    output wire                     flit_mode_active,
    output wire [15:0]              eq_status,
    output wire [7:0]               partner_rate_id,
    output wire [1:0]               dl_state,
    output wire                     hot_reset,
    output wire                     link_disabled,

    // ---- error / event pulses ----
    output wire                     err_bad_tlp,        // Non-Flit LCRC / sequence error
    output wire                     err_bad_dllp,       // Non-Flit DLLP CRC error
    output wire                     err_dl_proto,       // Data Link Protocol Error
    output wire                     err_replay_timeout,
    output wire                     err_replay_rollover,
    output wire                     err_rx_overflow,    // Receiver Overflow
    output wire                     err_fcpe,           // Flow Control Protocol Error
    output wire                     err_surprise_down,
    output wire                     err_fl_rx_fifo,     // flit RX FIFO overflow (design error)
    output wire                     err_conv_rx,        // converter dropped an RX TLP
    output wire                     err_conv_tx,        // converter dropped a TX TLP
    output wire                     err_rx,             // PL Receiver Error
    output wire                     err_framing,        // PL Framing Error
    output wire                     err_tx_underrun     // PL TX underrun (design error)
);

    localparam integer NW = (NUM_LANES >= 4) ? NUM_LANES / 4 : 1;
    wire fm = flit_mode_active;

    // ------------------------------------------------------------ converter
    wire        c_tv, c_tl, c_tr, c_rv, c_rl, c_rr;
    wire [31:0] c_td, c_rd;
    wire        c_relv;
    wire [1:0]  c_relt;
    wire [8:0]  c_reld;

    pcie_tl_flit_hdr u_conv (
        .clk(clk), .rst(rst), .flit_mode(fm),
        .tl_tx_valid(tl2dl_valid), .tl_tx_data(tl2dl_data), .tl_tx_last(tl2dl_last), .tl_tx_ready(tl2dl_ready),
        .tl_rx_valid(dl2tl_valid), .tl_rx_data(dl2tl_data), .tl_rx_last(dl2tl_last), .tl_rx_ready(dl2tl_ready),
        .dl_tx_valid(c_tv), .dl_tx_data(c_td), .dl_tx_last(c_tl), .dl_tx_ready(c_tr),
        .dl_rx_valid(c_rv), .dl_rx_data(c_rd), .dl_rx_last(c_rl), .dl_rx_ready(c_rr),
        .tl_rel_valid(fc_rel_valid), .tl_rel_type(fc_rel_type), .tl_rel_data(fc_rel_data),
        .fc_rel_valid(c_relv), .fc_rel_type(c_relt), .fc_rel_data(c_reld),
        .err_rx_blocked(err_conv_rx), .err_tx_blocked(err_conv_tx));

    // ------------------------------------------------------------ PL status
    wire pl_up, pl_hold, pl_l0, pl_idle, pl_flush;

    // ------------------------------------------------------------ Non-Flit DL
    wire        n_tr, n_rv, n_rl, n_up;
    wire [31:0] n_rd;
    wire [11:0] n_ph, n_nph, n_cplh;
    wire [15:0] n_pd, n_npd, n_cpld;
    wire [5:0]  n_inf;
    wire [1:0]  n_hs, n_ds, n_state;
    wire        n_dv, n_dl, n_dk, n_dr;
    wire [31:0] n_dd;
    wire [3:0]  n_dkeep;
    wire        p_v, p_l, p_k, p_e, p_n;
    wire [31:0] p_d;
    wire [3:0]  p_keep;
    wire        n_retrain;
    wire        n_proto, n_to, n_roll, n_ovf, n_fcpe, n_sd;

    pcie_dl_top #(
        .FEAT_SUPPORT(1), .SURPRISE_DOWN_CAP(0), .FEAT_TX_INTERVAL(FEAT_TX_INTERVAL),
        .ADV_PH(ADV_PH), .ADV_PD(ADV_PD), .ADV_NPH(ADV_NPH), .ADV_NPD(ADV_NPD),
        .ADV_CPLH(ADV_CPLH), .ADV_CPLD(ADV_CPLD), .ADV_HDR_SCALE(2'b01), .ADV_DATA_SCALE(2'b01),
        .INIT_TX_INTERVAL(INIT_TX_INTERVAL), .UPD_INTERVAL(UPD_INTERVAL),
        .RB_AW(NF_RB_AW), .MAX_TLP_DW(NF_MAX_TLP_DW), .REPLAY_LIMIT(NF_REPLAY_LIMIT),
        .RXB_AW(NF_RXB_AW), .ACK_LIMIT(NF_ACK_LIMIT)
    ) u_nf (
        .clk(clk), .rst(rst),
        .tl2dl_valid(c_tv && !fm), .tl2dl_data(c_td), .tl2dl_last(c_tl), .tl2dl_ready(n_tr),
        .dl2tl_valid(n_rv), .dl2tl_data(n_rd), .dl2tl_last(n_rl), .dl2tl_ready(c_rr && !fm),
        .dl_up(n_up),
        .fc_lim_ph(n_ph), .fc_lim_pd(n_pd), .fc_lim_nph(n_nph), .fc_lim_npd(n_npd),
        .fc_lim_cplh(n_cplh), .fc_lim_cpld(n_cpld), .fc_inf(n_inf),
        .fc_hdr_scale(n_hs), .fc_data_scale(n_ds),
        .fc_rel_valid(c_relv && !fm), .fc_rel_type(c_relt), .fc_rel_data(c_reld),
        .dl2pl_valid(n_dv), .dl2pl_data(n_dd), .dl2pl_keep(n_dkeep), .dl2pl_last(n_dl),
        .dl2pl_is_dllp(n_dk), .dl2pl_ready(n_dr && !fm),
        .pl2dl_valid(p_v && !fm), .pl2dl_data(p_d), .pl2dl_keep(p_keep), .pl2dl_last(p_l),
        .pl2dl_is_dllp(p_k), .pl2dl_err(p_e && !fm), .pl2dl_nullified(p_n),
        .pl_link_up(pl_up && !fm), .pl_timer_hold(pl_hold), .pl_link_l0(pl_l0),
        .pl_retrain(n_retrain),
        .link_disable(1'b0), .feat_ex_en(1'b1), .local_feat(23'h000001), .sd_block(1'b0),
        .dl_state(n_state), .remote_feat(), .remote_feat_valid(), .scaled_fc_active(),
        .next_transmit_seq(), .ackd_seq(), .next_rcv_seq(), .replay_num(),
        .err_bad_tlp(err_bad_tlp), .err_bad_dllp(err_bad_dllp), .err_dl_proto(n_proto),
        .err_replay_timeout(n_to), .err_replay_rollover(n_roll), .err_rx_overflow(n_ovf),
        .err_fcpe(n_fcpe), .err_surprise_down(n_sd), .rx_buf_full(),
        .rx_pm(), .rx_pm_type(), .rx_vendor(), .rx_vendor_data());

    // ------------------------------------------------------------ Flit Mode DL
    wire        f_tr, f_rv, f_rl, f_up;
    wire [31:0] f_rd;
    wire [11:0] f_ph, f_nph, f_cplh;
    wire [15:0] f_pd, f_npd, f_cpld;
    wire [5:0]  f_inf;
    wire [1:0]  f_hs, f_ds, f_state;
    wire             fo_v, fo_s, fo_r, fi_v, fi_s;
    wire [32*NW-1:0] fo_d, fi_d;
    wire        f_retrain;
    wire        f_proto, f_to, f_roll, f_ovf, f_fcpe, f_sd, f_hs_to;

    pcie_fl_dl #(
        .NUM_LANES(NUM_LANES), .IB_AW(FL_IB_AW), .FF_AW(FL_FF_AW), .RB_AW(FL_RB_AW),
        .TO_LIMIT(FL_TO_LIMIT), .NIW_FLITS(FL_NIW_FLITS),
        .SURPRISE_DOWN_CAP(0), .FEAT_TX_INTERVAL(FEAT_TX_INTERVAL),
        .ADV_PH(ADV_PH), .ADV_PD(ADV_PD), .ADV_NPH(ADV_NPH), .ADV_NPD(ADV_NPD),
        .ADV_CPLH(ADV_CPLH), .ADV_CPLD(ADV_CPLD), .ADV_HDR_SCALE(2'b01), .ADV_DATA_SCALE(2'b01),
        .INIT_TX_INTERVAL(INIT_TX_INTERVAL), .UPD_INTERVAL(UPD_INTERVAL)
    ) u_fl (
        .clk(clk), .rst(rst),
        .tl2dl_valid(c_tv && fm), .tl2dl_data(c_td), .tl2dl_last(c_tl), .tl2dl_ready(f_tr),
        .dl2tl_valid(f_rv), .dl2tl_data(f_rd), .dl2tl_last(f_rl), .dl2tl_ready(c_rr && fm),
        .dl_up(f_up),
        .fc_lim_ph(f_ph), .fc_lim_pd(f_pd), .fc_lim_nph(f_nph), .fc_lim_npd(f_npd),
        .fc_lim_cplh(f_cplh), .fc_lim_cpld(f_cpld), .fc_inf(f_inf),
        .fc_hdr_scale(f_hs), .fc_data_scale(f_ds),
        .fc_rel_valid(c_relv && fm), .fc_rel_type(c_relt), .fc_rel_data(c_reld),
        .fo_valid(fo_v), .fo_data(fo_d), .fo_sof(fo_s), .fo_ready(fo_r && fm),
        .fi_valid(fi_v && fm), .fi_data(fi_d), .fi_sof(fi_s),
        .pl_link_up(pl_up && fm), .pl_timer_hold(pl_hold), .pl_link_l0(pl_l0),
        .phy_idle(pl_idle), .rate64(rate == `PCIE_RATE_64G), .pl_flush(pl_flush),
        .rx_idle_ok(), .retrain_req(f_retrain),
        .link_disable(1'b0), .feat_ex_en(1'b1), .local_feat(23'h000001), .sd_block(1'b0),
        .dl_state(f_state), .remote_feat(), .remote_feat_valid(),
        .scaled_fc_active(), .fc_merged(), .normal(),
        .next_tx(), .ackd(), .next_exp(), .replay_num(),
        .err_dl_proto(f_proto), .err_replay_timeout(f_to), .err_replay_rollover(f_roll),
        .err_hs_timeout(f_hs_to), .err_rx_overflow(f_ovf), .err_fcpe(f_fcpe),
        .err_surprise_down(f_sd), .err_rx_fifo(err_fl_rx_fifo),
        .rx_pm(), .rx_pm_type(), .rx_vendor(), .rx_lm(), .rx_vendor_data());

    // ------------------------------------------------------------ PL
    pcie_pl_top #(
        .PORT_TYPE(PORT_TYPE), .NUM_LANES(NUM_LANES), .MAX_RATE(MAX_RATE), .FLIT_SUPPORT(FLIT_SUPPORT),
        .N_FTS(N_FTS), .LINK_NUM(LINK_NUM), .MS_CYC(MS_CYC), .L0S_EN(L0S_EN), .TX_IDLE_MIN(TX_IDLE_MIN),
        .EQ_PH23(EQ_PH23), .EQ_FS(EQ_FS), .EQ_LF(EQ_LF), .EQ_TRY(EQ_TRY), .EQ_TX_SUP(EQ_TX_SUP),
        .EQ_RQ_US(EQ_RQ_US)
    ) u_pl (
        .clk(clk), .rst(rst),
        .dir_retrain(dir_retrain), .dir_disable(dir_disable), .dir_hot_reset(dir_hot_reset),
        .scr_dis_req(scr_dis_req), .flit_dis(flit_dis),
        .target_rate(target_rate), .dir_speed_change(dir_speed_change),
        .dir_l0s(dir_l0s), .dir_l1(dir_l1), .dir_l2(dir_l2), .dir_eq(dir_eq),
        .eq_ctl_8g(eq_ctl_8g), .eq_ctl_16g(eq_ctl_16g), .eq_ctl_32g(eq_ctl_32g), .eq_ctl_64g(eq_ctl_64g),
        .dl2pl_valid(n_dv && !fm), .dl2pl_data(n_dd), .dl2pl_keep(n_dkeep), .dl2pl_last(n_dl),
        .dl2pl_is_dllp(n_dk), .dl2pl_ready(n_dr),
        .pl2dl_valid(p_v), .pl2dl_data(p_d), .pl2dl_keep(p_keep), .pl2dl_last(p_l),
        .pl2dl_is_dllp(p_k), .pl2dl_err(p_e), .pl2dl_nullified(p_n),
        .pl_link_up(pl_up), .pl_timer_hold(pl_hold), .pl_link_l0(pl_l0),
        .dl_retrain(n_retrain || f_retrain),
        .fo_valid(fo_v && fm), .fo_data(fo_d), .fo_sof(fo_s), .fo_ready(fo_r),
        .fi_valid(fi_v), .fi_data(fi_d), .fi_sof(fi_s),
        .pl_phy_idle(pl_idle), .pl_flush(pl_flush), .flit_fill(),
        .rx_detected(rx_detected), .rx_elec_idle(rx_elec_idle),
        .lane_tx_data(lane_tx_data), .lane_tx_datak(lane_tx_datak), .lane_tx_valid(lane_tx_valid),
        .lane_tx_block_start(lane_tx_block_start), .lane_tx_sync_hdr(lane_tx_sync_hdr),
        .lane_tx_elec_idle(lane_tx_elec_idle),
        .lane_rx_data(lane_rx_data), .lane_rx_datak(lane_rx_datak), .lane_rx_valid(lane_rx_valid),
        .lane_rx_block_start(lane_rx_block_start), .lane_rx_sync_hdr(lane_rx_sync_hdr),
        .eq_eval_start(eq_eval_start), .eq_eval_preset(eq_eval_preset),
        .eq_eval_done(eq_eval_done), .eq_eval_fom(eq_eval_fom),
        .tx_preset(tx_preset), .tx_coef(tx_coef),
        .ltssm_state(ltssm_state), .rate(rate), .link_width(link_width),
        .partner_n_fts(), .partner_rate_id(partner_rate_id),
        .flit_mode_active(flit_mode_active), .scr_dis(),
        .hot_reset(hot_reset), .link_disabled(link_disabled),
        .tx_in_l0s(), .rx_in_l0s(), .eq_status(eq_status), .rx_aligned(),
        .err_rx(err_rx), .err_framing(err_framing), .err_deskew(), .err_parity(),
        .err_tx_underrun(err_tx_underrun));

    // ------------------------------------------------------------ mode select
    assign c_tr     = fm ? f_tr : n_tr;
    assign c_rv     = fm ? f_rv : n_rv;
    assign c_rd     = fm ? f_rd : n_rd;
    assign c_rl     = fm ? f_rl : n_rl;
    assign dl_up        = fm ? f_up   : n_up;
    assign dl_state     = fm ? f_state : n_state;
    assign fc_lim_ph    = fm ? f_ph   : n_ph;
    assign fc_lim_pd    = fm ? f_pd   : n_pd;
    assign fc_lim_nph   = fm ? f_nph  : n_nph;
    assign fc_lim_npd   = fm ? f_npd  : n_npd;
    assign fc_lim_cplh  = fm ? f_cplh : n_cplh;
    assign fc_lim_cpld  = fm ? f_cpld : n_cpld;
    assign fc_inf       = fm ? f_inf  : n_inf;
    assign fc_hdr_scale = fm ? f_hs   : n_hs;
    assign fc_data_scale = fm ? f_ds  : n_ds;

    assign err_dl_proto        = n_proto || f_proto;
    assign err_replay_timeout  = n_to    || f_to;
    assign err_replay_rollover = n_roll  || f_roll || f_hs_to;
    assign err_rx_overflow     = n_ovf   || f_ovf;
    assign err_fcpe            = n_fcpe  || f_fcpe;
    assign err_surprise_down   = n_sd    || f_sd;

endmodule

`default_nettype wire
