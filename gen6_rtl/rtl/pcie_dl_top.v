// =============================================================================
// pcie_dl_top.v - Data Link Layer top: wires the DL blocks together
//
//            TL                                                     PL
//   tl2dl_* ───► pcie_dl_tx ◄──► pcie_dl_replay                 ┌─► dl2pl_*
//                   │  ▲ DLLP fields                             │
//                   ▼  │                                         │
//               pcie_dl_dllp (build CRC16 / check + decode) ◄──┐ │
//                   │                                          │ │
//   dl2tl_* ◄── pcie_dl_rx ◄──────────────────────────────────┴─┼── pl2dl_*
//                   │ Ack/Nak req, TLP credits                   │
//   fc_lim_*  ◄── pcie_dl_fc ◄── FC DLLPs                         │
//   dl_up     ◄── pcie_dl_cmsm ◄── pl_link_up, Feature DLLPs ─────┘
//
// What it does (spec chapter 3)
//   * pcie_dl_cmsm: DL_Inactive / DL_Feature / DL_Init / DL_Active, feature
//     exchange (scaled FC), Surprise Down
//   * pcie_dl_fc:   VC0 FC init, link partner credit limits for the TL gate,
//     own credits, UpdateFC schedule, Receiver Overflow check
//   * pcie_dl_tx + pcie_dl_replay: seq + LCRC, retry buffer, Ack/Nak
//     processing, replay, TLP / DLLP arbitration
//   * pcie_dl_rx:   LCRC / seq check, RX buffer, Ack / Nak scheduling
//   * pcie_dl_dllp: DLLP build and check (CRC16), decode
//   * TLPs pass only after FC init for VC0 is complete (tlp_en).
//   * Received PM and Vendor DLLPs are passed out (rx_pm*, rx_vendor*) for
//     the PM logic of a later step.
//
// The TL ports are the ones of pcie_tl_ep (spec 4.1). fc_hdr_scale /
// fc_data_scale are always 11b: pcie_dl_fc keeps every limit modulo the
// largest field size (see pcie_dl_fc.v).
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_dl_top #(
    parameter FEAT_SUPPORT      = 1,
    parameter SURPRISE_DOWN_CAP = 0,
    parameter FEAT_TX_INTERVAL  = 4096,
    parameter ADV_PH   = 32,
    parameter ADV_PD   = 256,
    parameter ADV_NPH  = 32,
    parameter ADV_NPD  = 32,
    parameter ADV_CPLH = 0,
    parameter ADV_CPLD = 0,
    parameter ADV_HDR_SCALE  = 2'b01,
    parameter ADV_DATA_SCALE = 2'b01,
    parameter INIT_TX_INTERVAL = 1024,
    parameter UPD_INTERVAL     = 4096,
    parameter RB_AW        = 10,
    parameter MAX_TLP_DW   = 69,
    parameter TAB_AW       = 5,
    parameter REPLAY_LIMIT = 6000,
    parameter RXB_AW       = 10,
    parameter ACK_LIMIT    = 256
) (
    input  wire        clk,
    input  wire        rst,

    // ---- Transaction Layer (spec 4.1) ----
    input  wire        tl2dl_valid,
    input  wire [31:0] tl2dl_data,
    input  wire        tl2dl_last,
    output wire        tl2dl_ready,
    output wire        dl2tl_valid,
    output wire [31:0] dl2tl_data,
    output wire        dl2tl_last,
    input  wire        dl2tl_ready,
    output wire        dl_up,
    output wire [11:0] fc_lim_ph,
    output wire [15:0] fc_lim_pd,
    output wire [11:0] fc_lim_nph,
    output wire [15:0] fc_lim_npd,
    output wire [11:0] fc_lim_cplh,
    output wire [15:0] fc_lim_cpld,
    output wire [5:0]  fc_inf,
    output wire [1:0]  fc_hdr_scale,
    output wire [1:0]  fc_data_scale,
    input  wire        fc_rel_valid,
    input  wire [1:0]  fc_rel_type,
    input  wire [8:0]  fc_rel_data,

    // ---- Physical Layer (spec 4.2) ----
    output wire        dl2pl_valid,
    output wire [31:0] dl2pl_data,
    output wire [3:0]  dl2pl_keep,
    output wire        dl2pl_last,
    output wire        dl2pl_is_dllp,
    input  wire        dl2pl_ready,
    input  wire        pl2dl_valid,
    input  wire [31:0] pl2dl_data,
    input  wire [3:0]  pl2dl_keep,
    input  wire        pl2dl_last,
    input  wire        pl2dl_is_dllp,
    input  wire        pl2dl_err,
    input  wire        pl2dl_nullified,
    input  wire        pl_link_up,
    input  wire        pl_timer_hold,      // LTSSM in Recovery / Configuration
    input  wire        pl_link_l0,         // L0 / L0s
    output wire        pl_retrain,         // pulse: REPLAY_NUM rollover

    // ---- configuration ----
    input  wire        link_disable,
    input  wire        feat_ex_en,
    input  wire [22:0] local_feat,
    input  wire        sd_block,

    // ---- status ----
    output wire [1:0]  dl_state,
    output wire [22:0] remote_feat,
    output wire        remote_feat_valid,
    output wire        scaled_fc_active,
    output wire [11:0] next_transmit_seq,
    output wire [11:0] ackd_seq,
    output wire [11:0] next_rcv_seq,
    output wire [1:0]  replay_num,

    // ---- errors (one-clock pulses) ----
    output wire        err_bad_tlp,
    output wire        err_bad_dllp,
    output wire        err_dl_proto,
    output wire        err_replay_timeout,
    output wire        err_replay_rollover,
    output wire        err_rx_overflow,
    output wire        err_fcpe,
    output wire        err_surprise_down,
    output wire        rx_buf_full,

    // ---- received PM / Vendor DLLPs ----
    output wire        rx_pm,
    output wire [2:0]  rx_pm_type,
    output wire        rx_vendor,
    output wire [23:0] rx_vendor_data
);

    // ---------------------------------------------------------------- wires
    wire        dl_inactive, fc_init_start, fc_init2, fc_done;
    wire        feat_tx_due, feat_tx_done, feat_tx_ack;
    wire [22:0] feat_tx_sup;

    // DLLP decode
    wire        d_bad, d_unsup, d_ack, d_nak, d_fc, d_feat, d_feat_ack;
    wire [11:0] d_seq, d_data_fc;
    wire [1:0]  d_fc_kind, d_fc_type, d_hdr_scale, d_data_scale;
    wire [2:0]  d_fc_vc;
    wire [7:0]  d_hdr_fc;
    wire [22:0] d_feat_sup;

    // RX path
    wire        rx_dllp_valid;
    wire [31:0] rx_dw0;
    wire [15:0] rx_crc;
    wire        rx_tlp_seen, rx_cr_valid, rx_overflow;
    wire [1:0]  rx_cr_type;
    wire [8:0]  rx_cr_data;
    wire        ack_req, nak_req, ack_sent, nak_sent;
    wire [11:0] ack_seq;

    // FC to TX
    wire        init_tx_due, init_tx_done, upd_done;
    wire [1:0]  init_tx_kind, init_tx_type, upd_done_type, adv_sel;
    wire [2:0]  upd_due;
    wire [1:0]  adv_hdr_scale, adv_data_scale;
    wire [7:0]  adv_hdr_fc;
    wire [11:0] adv_data_fc;

    // TX <-> replay
    wire        tlp_ok, wr_valid, wr_last, rp_req, rp_start, rp_valid, rp_last;
    wire        rp_first, rp_ready, rp_active, rb_empty;
    wire [31:0] wr_data, rp_data;

    // TX -> DLLP builder
    wire [2:0]  bld_kind, bld_vc, bld_pm_type;
    wire [11:0] bld_seq, bld_data_fc;
    wire [1:0]  bld_fc_kind, bld_fc_type, bld_hdr_scale, bld_data_scale;
    wire [7:0]  bld_hdr_fc;
    wire        bld_feat_ack;
    wire [22:0] bld_feat_sup;
    wire [23:0] bld_vendor;
    wire [31:0] bld_dw0;
    wire [15:0] bld_crc;

    wire        rx_mrinit = d_unsup && (rx_dw0[31:24] == 8'h01);
    assign err_bad_dllp = d_bad;

    // ---------------------------------------------------------------- DLCMSM
    pcie_dl_cmsm #(
        .FEAT_SUPPORT(FEAT_SUPPORT), .SURPRISE_DOWN_CAP(SURPRISE_DOWN_CAP),
        .FEAT_TX_INTERVAL(FEAT_TX_INTERVAL)
    ) u_cmsm (
        .clk(clk), .rst(rst),
        .pl_link_up(pl_link_up), .pl_timer_hold(pl_timer_hold),
        .link_disable(link_disable), .feat_ex_en(feat_ex_en),
        .local_feat(local_feat), .sd_block(sd_block),
        .rx_feat(d_feat), .rx_feat_ack(d_feat_ack), .rx_feat_sup(d_feat_sup),
        .rx_fc(d_fc), .rx_fc_kind(d_fc_kind), .rx_mrinit(rx_mrinit),
        .feat_tx_due(feat_tx_due), .feat_tx_done(feat_tx_done),
        .feat_tx_ack(feat_tx_ack), .feat_tx_sup(feat_tx_sup),
        .fc_init_start(fc_init_start), .fc_init2(fc_init2), .fc_done(fc_done),
        .dl_state(dl_state), .dl_inactive(dl_inactive), .dl_up(dl_up),
        .remote_feat(remote_feat), .remote_feat_valid(remote_feat_valid),
        .scaled_fc_active(scaled_fc_active), .surprise_down(err_surprise_down)
    );

    // ---------------------------------------------------------------- FC
    pcie_dl_fc #(
        .ADV_PH(ADV_PH), .ADV_PD(ADV_PD), .ADV_NPH(ADV_NPH), .ADV_NPD(ADV_NPD),
        .ADV_CPLH(ADV_CPLH), .ADV_CPLD(ADV_CPLD),
        .ADV_HDR_SCALE(ADV_HDR_SCALE), .ADV_DATA_SCALE(ADV_DATA_SCALE),
        .INIT_TX_INTERVAL(INIT_TX_INTERVAL), .UPD_INTERVAL(UPD_INTERVAL)
    ) u_fc (
        .clk(clk), .rst(rst),
        .flit_mode(1'b0), .rx_fc_ded(1'b0), .rx_ofc(1'b0), .rx_ofc_nph(8'd0), .adv_ded(1'b0), .opt_done(1'b0),
        .fc_merged(), .init_tx_ded(), .opt_due(), .ofc_data(),
        .dl_inactive(dl_inactive), .fc_init_start(fc_init_start),
        .fc_init2(fc_init2), .fc_done(fc_done), .dl_up(dl_up),
        .scaled_fc_active(scaled_fc_active),
        .pl_timer_hold(pl_timer_hold), .link_l0(pl_link_l0),
        .rx_fc(d_fc), .rx_fc_kind(d_fc_kind), .rx_fc_type(d_fc_type), .rx_fc_vc(d_fc_vc),
        .rx_hdr_scale(d_hdr_scale), .rx_hdr_fc(d_hdr_fc),
        .rx_data_scale(d_data_scale), .rx_data_fc(d_data_fc),
        .rx_tlp_seen(rx_tlp_seen),
        .fc_lim_ph(fc_lim_ph), .fc_lim_pd(fc_lim_pd), .fc_lim_nph(fc_lim_nph),
        .fc_lim_npd(fc_lim_npd), .fc_lim_cplh(fc_lim_cplh), .fc_lim_cpld(fc_lim_cpld),
        .fc_inf(fc_inf), .fc_tl_hdr_scale(fc_hdr_scale), .fc_tl_data_scale(fc_data_scale),
        .fc_rel_valid(fc_rel_valid), .fc_rel_type(fc_rel_type), .fc_rel_data(fc_rel_data),
        .rx_cr_valid(rx_cr_valid), .rx_cr_type(rx_cr_type), .rx_cr_data(rx_cr_data),
        .rx_overflow(rx_overflow),
        .init_tx_due(init_tx_due), .init_tx_kind(init_tx_kind), .init_tx_type(init_tx_type),
        .init_tx_done(init_tx_done), .upd_due(upd_due), .upd_done(upd_done),
        .upd_done_type(upd_done_type),
        .adv_sel(adv_sel), .adv_hdr_scale(adv_hdr_scale), .adv_hdr_fc(adv_hdr_fc),
        .adv_data_scale(adv_data_scale), .adv_data_fc(adv_data_fc),
        .fcpe(err_fcpe)
    );

    // ---------------------------------------------------------------- TX
    pcie_dl_tx u_tx (
        .clk(clk), .rst(rst), .dl_inactive(dl_inactive), .tlp_en(fc_done),
        .tl2dl_valid(tl2dl_valid), .tl2dl_data(tl2dl_data), .tl2dl_last(tl2dl_last),
        .tl2dl_ready(tl2dl_ready),
        .next_seq(next_transmit_seq), .tlp_ok(tlp_ok),
        .wr_valid(wr_valid), .wr_data(wr_data), .wr_last(wr_last),
        .rp_req(rp_req), .rp_start(rp_start), .rp_valid(rp_valid), .rp_data(rp_data),
        .rp_last(rp_last), .rp_first(rp_first), .rp_ready(rp_ready), .rp_active(rp_active),
        .nak_req(nak_req), .ack_req(ack_req), .ack_seq(ack_seq),
        .nak_sent(nak_sent), .ack_sent(ack_sent),
        .init_tx_due(init_tx_due), .init_tx_kind(init_tx_kind), .init_tx_type(init_tx_type),
        .init_tx_done(init_tx_done), .upd_due(upd_due), .upd_done(upd_done),
        .upd_done_type(upd_done_type), .adv_sel(adv_sel),
        .adv_hdr_scale(adv_hdr_scale), .adv_hdr_fc(adv_hdr_fc),
        .adv_data_scale(adv_data_scale), .adv_data_fc(adv_data_fc),
        .feat_tx_due(feat_tx_due), .feat_tx_ack(feat_tx_ack), .feat_tx_sup(feat_tx_sup),
        .feat_tx_done(feat_tx_done),
        .bld_kind(bld_kind), .bld_seq(bld_seq), .bld_fc_kind(bld_fc_kind),
        .bld_fc_type(bld_fc_type), .bld_vc(bld_vc), .bld_hdr_scale(bld_hdr_scale),
        .bld_hdr_fc(bld_hdr_fc), .bld_data_scale(bld_data_scale), .bld_data_fc(bld_data_fc),
        .bld_pm_type(bld_pm_type), .bld_feat_ack(bld_feat_ack), .bld_feat_sup(bld_feat_sup),
        .bld_vendor(bld_vendor), .bld_dw0(bld_dw0), .bld_crc(bld_crc),
        .dl2pl_valid(dl2pl_valid), .dl2pl_data(dl2pl_data), .dl2pl_keep(dl2pl_keep),
        .dl2pl_last(dl2pl_last), .dl2pl_is_dllp(dl2pl_is_dllp), .dl2pl_ready(dl2pl_ready)
    );

    pcie_dl_replay #(
        .RB_AW(RB_AW), .MAX_TLP_DW(MAX_TLP_DW), .TAB_AW(TAB_AW), .REPLAY_LIMIT(REPLAY_LIMIT)
    ) u_replay (
        .clk(clk), .rst(rst), .dl_inactive(dl_inactive), .pl_timer_hold(pl_timer_hold),
        .next_seq(next_transmit_seq), .tlp_ok(tlp_ok),
        .wr_valid(wr_valid), .wr_data(wr_data), .wr_last(wr_last),
        .rp_req(rp_req), .rp_start(rp_start), .rp_valid(rp_valid), .rp_data(rp_data),
        .rp_last(rp_last), .rp_first(rp_first), .rp_ready(rp_ready), .rp_active(rp_active),
        .rx_ack(d_ack), .rx_nak(d_nak), .rx_seq(d_seq),
        .ackd_seq(ackd_seq), .replay_num(replay_num), .dl_proto_err(err_dl_proto),
        .replay_timeout(err_replay_timeout), .replay_rollover(err_replay_rollover),
        .pl_retrain(pl_retrain), .rb_empty(rb_empty)
    );

    // ---------------------------------------------------------------- DLLP
    pcie_dl_dllp u_dllp (
        .clk(clk), .rst(rst), .flit_mode(1'b0), .bld_fc_ded(1'b0), .rx_opt(1'b0),
        .bld_kind(bld_kind), .bld_seq(bld_seq), .bld_fc_kind(bld_fc_kind),
        .bld_fc_type(bld_fc_type), .bld_vc(bld_vc), .bld_hdr_scale(bld_hdr_scale),
        .bld_hdr_fc(bld_hdr_fc), .bld_data_scale(bld_data_scale), .bld_data_fc(bld_data_fc),
        .bld_pm_type(bld_pm_type), .bld_feat_ack(bld_feat_ack), .bld_feat_sup(bld_feat_sup),
        .bld_vendor(bld_vendor), .bld_dw0(bld_dw0), .bld_crc(bld_crc),
        .rx_valid(rx_dllp_valid), .rx_dw0(rx_dw0), .rx_crc(rx_crc),
        .rx_bad_dllp(d_bad), .rx_unsup(d_unsup), .rx_ack(d_ack), .rx_nak(d_nak),
        .rx_seq(d_seq), .rx_fc(d_fc), .rx_fc_kind(d_fc_kind), .rx_fc_type(d_fc_type),
        .rx_fc_vc(d_fc_vc), .rx_hdr_scale(d_hdr_scale), .rx_hdr_fc(d_hdr_fc),
        .rx_data_scale(d_data_scale), .rx_data_fc(d_data_fc),
        .rx_pm(rx_pm), .rx_pm_type(rx_pm_type), .rx_feat(d_feat),
        .rx_feat_ack(d_feat_ack), .rx_feat_sup(d_feat_sup),
        .rx_vendor(rx_vendor), .rx_vendor_data(rx_vendor_data), .rx_nop(),
        .rx_fc_ded(), .rx_lm(), .rx_ofc(), .rx_ofc_nph()
    );

    // ---------------------------------------------------------------- RX
    pcie_dl_rx #(.RXB_AW(RXB_AW), .ACK_LIMIT(ACK_LIMIT)) u_rx (
        .clk(clk), .rst(rst), .dl_inactive(dl_inactive), .dl_up(dl_up),
        .pl2dl_valid(pl2dl_valid), .pl2dl_data(pl2dl_data), .pl2dl_keep(pl2dl_keep),
        .pl2dl_last(pl2dl_last), .pl2dl_is_dllp(pl2dl_is_dllp), .pl2dl_err(pl2dl_err),
        .pl2dl_nullified(pl2dl_nullified),
        .rx_dllp_valid(rx_dllp_valid), .rx_dw0(rx_dw0), .rx_crc(rx_crc),
        .dl2tl_valid(dl2tl_valid), .dl2tl_data(dl2tl_data), .dl2tl_last(dl2tl_last),
        .dl2tl_ready(dl2tl_ready),
        .rx_tlp_seen(rx_tlp_seen), .rx_cr_valid(rx_cr_valid), .rx_cr_type(rx_cr_type),
        .rx_cr_data(rx_cr_data), .rx_overflow(rx_overflow),
        .ack_req(ack_req), .nak_req(nak_req), .ack_seq(ack_seq),
        .ack_sent(ack_sent), .nak_sent(nak_sent),
        .next_rcv_seq(next_rcv_seq), .nak_scheduled(), .bad_tlp(err_bad_tlp),
        .rx_overflow_err(err_rx_overflow), .rx_buf_full(rx_buf_full)
    );

endmodule
`default_nettype wire
