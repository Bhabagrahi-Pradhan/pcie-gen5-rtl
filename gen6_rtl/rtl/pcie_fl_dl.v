// =============================================================================
// pcie_fl_dl.v - Gen6 Flit Mode Data Link Layer top (plan step G9)
//
//          TL                                                          PL
//  tl2dl_* ─(fc_done)─► pcie_fl_tx ◄── DLP arbiter ◄── pcie_dl_fc / cmsm ─► fo_*
//                          ▲  │ fin         (InitFC, Feature, UpdateFC,
//                          │  ▼              Optimized_Update_FC)
//                       pcie_fl_retry ◄── rpt_* ──┐
//                                                 │
//  dl2tl_* ◄─ RX credit check ◄─ pcie_fl_rx ◄─────┴──────────────────────── fi_*
//                                    │ DLP 2..5
//                                    └──► pcie_dl_dllp (decode) ─► fc / cmsm
//
// What it does (PCIe Base Spec 6.1, 3.2 to 3.6 for Flit Mode, 4.2.3.4.2)
//   * The DL of a Link in Flit Mode: the DLCMSM (pcie_dl_cmsm), Flow Control
//     (pcie_dl_fc, flit_mode = 1: six InitFCs, Shared credits,
//     Optimized_Update_FC) and DLLP decode (pcie_dl_dllp, flit_mode = 1) of
//     the non-flit DL, around the flit blocks pcie_fl_tx, pcie_fl_rx and
//     pcie_fl_retry. There are no Ack / Nak DLLPs, no LCRC / TLP sequence
//     numbers and no DLLP CRC: the flit carries all of that.
//   * DLP arbiter (3.6.1.1 Flit Mode column): every non-IDLE flit carries the
//     DLLP chosen here in DLP 2..5, or NOP2 (zeros) when there is none.
//     Order: InitFC set (DL_Init), Data Link Feature (DL_Feature),
//     Optimized_Update_FC and UpdateFC (taken in turn when both are due).
//     A DLLP lost with its flit is not replayed (3.6.2.3); InitFC, Feature
//     and periodic UpdateFC DLLPs repeat on their timers.
//   * Received DLP 2..5 of every valid flit is decoded once the IDLE Flit
//     Handshake is done (rx_idle_ok): FC DLLPs and Optimized_Update_FCs go
//     to pcie_dl_fc, Data Link Feature DLLPs to the DLCMSM, PM, Vendor and
//     Link Management DLLPs out (rx_pm*, rx_vendor*, rx_lm).
//   * TLPs to the TL in Flit Mode format (byte 0 in [31:24]). The credit
//     check (Receiver Overflow, 2.6.1.2) uses the FC Type and Length of
//     the first DW (pcie_fl_tlp.vh); a TLP that overflows is dropped
//     (err_rx_overflow). A good TLP sets FI2 during FC init.
//   * TLPs from the TL only after FC init of VC0 (fc_done). They must be in
//     Flit Mode format and already gated by the TL with fc_lim_* / fc_inf
//     (pcie_tl_fc_gate); the header converter is step G10.
//   * DL_Inactive (no LinkUp) holds the flit TX / RX in reset: queued and
//     partly received TLPs are discarded, as in Non-Flit Mode (3.2.1).
//
// Simplifications / limits
//   * VC0 only, Extended VC Count 0 (local_feat[4:2] forced to 0); Scaled
//     FC is forced on in local_feat[0] (required with Flit Mode, Table 3-1)
//     and FEAT_SUPPORT is 1.
//   * TLPs use Shared credits only (no Flit Mode Local TLP Prefix). See
//     pcie_dl_fc for [Merged] / [Zero] Shared credits from the partner.
//   * Local TLP Prefixes in front of a dropped TLP are passed on.
//   * No Flit_Marker (nullified / poisoned TLPs, PTM); no PM DLLP transmit
//     (no PM logic yet); Link Management DLLPs (L0p) are only passed out.
//   * pl_flush (leaving L0) drops a partly sent flit only. The RX is not
//     flushed: the PL ends every Data Stream at a flit boundary and fi_sof
//     re-aligns the collector, while the partner may still be in L0 and
//     sending whole flits that must not be cut (G11).
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_fl_dl #(
    parameter integer NUM_LANES = 4,
    parameter integer IB_AW     = 11,      // flit TX input buffer: 2^IB_AW DW
    parameter integer FF_AW     = 3,       // flit RX FIFO: 2^FF_AW flits
    parameter integer RB_AW     = 4,       // TX Retry Buffer: 2^RB_AW flits
    parameter integer TO_LIMIT  = 1500,    // Replay Timeout, flits
    parameter integer NIW_FLITS = 16,      // Nak Ignore Window, flits
    parameter SURPRISE_DOWN_CAP = 0,
    parameter FEAT_TX_INTERVAL  = 4096,
    parameter ADV_PH   = 32,
    parameter ADV_PD   = 256,
    parameter ADV_NPH  = 32,
    parameter ADV_NPD  = 32,
    parameter ADV_CPLH = 0,
    parameter ADV_CPLD = 0,
    parameter ADV_HDR_SCALE  = 2'b01,      // must be 01b, 10b or 11b in Flit Mode
    parameter ADV_DATA_SCALE = 2'b01,
    parameter INIT_TX_INTERVAL = 1024,
    parameter UPD_INTERVAL     = 4096      // periodic UpdateFC (10 us in Flit Mode)
) (
    input  wire        clk,
    input  wire        rst,

    // ---- Transaction Layer (Flit Mode TLP format) ----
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

    // ---- Physical Layer: flit words (PL word layout, byte 0 in [7:0]) ----
    output wire                       fo_valid,
    output wire [32*((NUM_LANES >= 4) ? NUM_LANES / 4 : 1)-1:0] fo_data,
    output wire                       fo_sof,
    input  wire                       fo_ready,
    input  wire                       fi_valid,
    input  wire [32*((NUM_LANES >= 4) ? NUM_LANES / 4 : 1)-1:0] fi_data,
    input  wire                       fi_sof,

    // ---- LTSSM ----
    input  wire        pl_link_up,
    input  wire        pl_timer_hold,      // Recovery / Configuration
    input  wire        pl_link_l0,
    input  wire        phy_idle,           // Configuration.Idle / Recovery.Idle
    input  wire        rate64,             // 64.0 GT/s
    input  wire        pl_flush,           // pulse: leaving L0 (drop a partly sent flit)
    output wire        rx_idle_ok,         // two valid IDLE Flits received
    output wire        retrain_req,        // pulse: REPLAY_NUM rollover or handshake timeout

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
    output wire        fc_merged,
    output wire        normal,             // Normal Flit Exchange Phase
    output wire [9:0]  next_tx,
    output wire [9:0]  ackd,
    output wire [9:0]  next_exp,
    output wire [2:0]  replay_num,

    // ---- errors (one-clock pulses) ----
    output wire        err_dl_proto,
    output wire        err_replay_timeout,
    output wire        err_replay_rollover,
    output wire        err_hs_timeout,
    output wire        err_rx_overflow,
    output wire        err_fcpe,
    output wire        err_surprise_down,
    output wire        err_rx_fifo,        // flit RX FIFO overflow (design error)

    // ---- received PM / Vendor / Link Management DLLPs ----
    output wire        rx_pm,
    output wire [2:0]  rx_pm_type,
    output wire        rx_vendor,
    output wire        rx_lm,
    output wire [23:0] rx_vendor_data      // also the Link Management contents
);
`include "pcie_fl_tlp.vh"

    // ---------------------------------------------------------------- wires
    wire        dl_inactive, fc_init_start, fc_init2, fc_done;
    wire        feat_tx_due, feat_tx_done, feat_tx_ack;
    wire [22:0] feat_tx_sup;
    wire        fl_rst = rst || dl_inactive;

    // DLLP decode
    wire        d_unsup, d_fc, d_fc_ded, d_feat, d_feat_ack, d_ofc;
    wire [11:0] d_data_fc;
    wire [1:0]  d_fc_kind, d_fc_type, d_hdr_scale, d_data_scale;
    wire [2:0]  d_fc_vc;
    wire [7:0]  d_hdr_fc, d_ofc_nph;
    wire [22:0] d_feat_sup;

    // FC
    wire        init_tx_due, init_tx_ded, init_tx_done, upd_done, opt_due, opt_done;
    wire [1:0]  init_tx_kind, init_tx_type, upd_done_type, adv_sel;
    wire [2:0]  upd_due;
    wire [1:0]  adv_hdr_scale, adv_data_scale;
    wire [7:0]  adv_hdr_fc;
    wire [11:0] adv_data_fc;
    wire [31:0] ofc_data;
    wire        rx_cr_valid, rx_overflow, rx_tlp_seen;
    wire [1:0]  rx_cr_type;
    wire [8:0]  rx_cr_data;

    // flit TX / RX / retry
    wire          idle_mode, tlp_hold, nop_force, rpl_sel, fin, deliver, dllp_take;
    wire [1:0]    dlp_cmd, fin_kind;
    wire [9:0]    dlp_seq;
    wire [1887:0] rpl_bytes, fin_bytes;
    wire          rpt_valid, rpt_ok, rpt_corr, rpt_idle, rpt_prior, rpt_dtype;
    wire [1:0]    rpt_usage, rpt_cmd;
    wire [9:0]    rpt_seq;
    wire [31:0]   rpt_dllp;
    wire          rx_v, rx_l, rx_r;
    wire [31:0]   rx_d;

    // ---------------------------------------------------------------- DLCMSM
    // Scaled FC is required with Flit Mode; one VC (Extended VC Count 0)
    wire [22:0] lfeat = {local_feat[22:5], 3'b000, local_feat[1], 1'b1};

    pcie_dl_cmsm #(
        .FEAT_SUPPORT(1), .SURPRISE_DOWN_CAP(SURPRISE_DOWN_CAP),
        .FEAT_TX_INTERVAL(FEAT_TX_INTERVAL)
    ) u_cmsm (
        .clk(clk), .rst(rst),
        .pl_link_up(pl_link_up), .pl_timer_hold(pl_timer_hold),
        .link_disable(link_disable), .feat_ex_en(feat_ex_en),
        .local_feat(lfeat), .sd_block(sd_block),
        .rx_feat(d_feat), .rx_feat_ack(d_feat_ack), .rx_feat_sup(d_feat_sup),
        .rx_fc(d_fc), .rx_fc_kind(d_fc_kind), .rx_mrinit(1'b0),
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
        .dl_inactive(dl_inactive), .fc_init_start(fc_init_start),
        .fc_init2(fc_init2), .fc_done(fc_done), .dl_up(dl_up),
        .scaled_fc_active(scaled_fc_active), .flit_mode(1'b1),
        .pl_timer_hold(pl_timer_hold), .link_l0(pl_link_l0),
        .rx_fc(d_fc), .rx_fc_kind(d_fc_kind), .rx_fc_type(d_fc_type), .rx_fc_vc(d_fc_vc),
        .rx_fc_ded(d_fc_ded),
        .rx_hdr_scale(d_hdr_scale), .rx_hdr_fc(d_hdr_fc),
        .rx_data_scale(d_data_scale), .rx_data_fc(d_data_fc),
        .rx_ofc(d_ofc), .rx_ofc_nph(d_ofc_nph),
        .rx_tlp_seen(rx_tlp_seen),
        .fc_lim_ph(fc_lim_ph), .fc_lim_pd(fc_lim_pd), .fc_lim_nph(fc_lim_nph),
        .fc_lim_npd(fc_lim_npd), .fc_lim_cplh(fc_lim_cplh), .fc_lim_cpld(fc_lim_cpld),
        .fc_inf(fc_inf), .fc_tl_hdr_scale(fc_hdr_scale), .fc_tl_data_scale(fc_data_scale),
        .fc_merged(fc_merged),
        .fc_rel_valid(fc_rel_valid), .fc_rel_type(fc_rel_type), .fc_rel_data(fc_rel_data),
        .rx_cr_valid(rx_cr_valid), .rx_cr_type(rx_cr_type), .rx_cr_data(rx_cr_data),
        .rx_overflow(rx_overflow),
        .init_tx_due(init_tx_due), .init_tx_kind(init_tx_kind), .init_tx_type(init_tx_type),
        .init_tx_ded(init_tx_ded), .init_tx_done(init_tx_done),
        .upd_due(upd_due), .upd_done(upd_done), .upd_done_type(upd_done_type),
        .opt_due(opt_due), .opt_done(opt_done), .ofc_data(ofc_data),
        .adv_sel(adv_sel), .adv_ded(init_tx_due && init_tx_ded),
        .adv_hdr_scale(adv_hdr_scale), .adv_hdr_fc(adv_hdr_fc),
        .adv_data_scale(adv_data_scale), .adv_data_fc(adv_data_fc),
        .fcpe(err_fcpe)
    );

    // ---------------------------------------------------------------- DLP arbiter
    localparam [1:0] A_INIT = 2'd0, A_FEAT = 2'd1, A_OPT = 2'd2, A_UPD = 2'd3;
    reg        last_opt;                    // Optimized_Update_FC and UpdateFC in turn
    wire       upd_any = |upd_due;
    wire [1:0] upd_t   = upd_due[0] ? `PCIE_FC_P : upd_due[1] ? `PCIE_FC_NP : `PCIE_FC_CPL;
    wire [1:0] a_sel   = init_tx_due ? A_INIT :
                         feat_tx_due ? A_FEAT :
                         (opt_due && !(upd_any && last_opt)) ? A_OPT : A_UPD;
    wire       a_valid = init_tx_due || feat_tx_due || opt_due || upd_any;

    assign adv_sel       = (a_sel == A_INIT) ? init_tx_type : upd_t;
    assign init_tx_done  = dllp_take && a_sel == A_INIT;
    assign feat_tx_done  = dllp_take && a_sel == A_FEAT;
    assign opt_done      = dllp_take && a_sel == A_OPT;
    assign upd_done      = dllp_take && a_sel == A_UPD;
    assign upd_done_type = upd_t;

    always @(posedge clk) begin
        if (fl_rst)         last_opt <= 1'b0;
        else if (dllp_take) last_opt <= (a_sel == A_OPT);
    end

    wire [31:0] bld_dw0;
    wire        d_bad, d_ack, d_nak, d_nop;
    wire [11:0] d_seq;
    pcie_dl_dllp u_dllp (
        .clk(clk), .rst(rst), .flit_mode(1'b1),
        .bld_kind((a_sel == A_FEAT) ? `PCIE_DLLP_FEATURE : `PCIE_DLLP_FC), .bld_seq(12'd0),
        .bld_fc_kind((a_sel == A_INIT) ? init_tx_kind : `PCIE_FCK_UPDATE),
        .bld_fc_type(adv_sel), .bld_vc(3'd0), .bld_fc_ded(a_sel == A_INIT && init_tx_ded),
        .bld_hdr_scale(adv_hdr_scale), .bld_hdr_fc(adv_hdr_fc),
        .bld_data_scale(adv_data_scale), .bld_data_fc(adv_data_fc),
        .bld_pm_type(3'd0), .bld_feat_ack(feat_tx_ack), .bld_feat_sup(feat_tx_sup),
        .bld_vendor(24'd0), .bld_dw0(bld_dw0), .bld_crc(),
        .rx_valid(rpt_valid && rpt_ok && rx_idle_ok), .rx_dw0(rpt_dllp), .rx_crc(16'd0),
        .rx_opt(rpt_dtype),
        .rx_bad_dllp(d_bad), .rx_unsup(d_unsup), .rx_ack(d_ack), .rx_nak(d_nak),
        .rx_seq(d_seq), .rx_fc(d_fc), .rx_fc_kind(d_fc_kind), .rx_fc_type(d_fc_type),
        .rx_fc_vc(d_fc_vc), .rx_fc_ded(d_fc_ded), .rx_hdr_scale(d_hdr_scale), .rx_hdr_fc(d_hdr_fc),
        .rx_data_scale(d_data_scale), .rx_data_fc(d_data_fc),
        .rx_pm(rx_pm), .rx_pm_type(rx_pm_type), .rx_feat(d_feat),
        .rx_feat_ack(d_feat_ack), .rx_feat_sup(d_feat_sup),
        .rx_vendor(rx_vendor), .rx_vendor_data(rx_vendor_data), .rx_nop(d_nop),
        .rx_lm(rx_lm), .rx_ofc(d_ofc), .rx_ofc_nph(d_ofc_nph)
    );

    // ---------------------------------------------------------------- flit TX
    wire tx_rdy;
    assign tl2dl_ready = tx_rdy && fc_done;

    pcie_fl_tx #(.NUM_LANES(NUM_LANES), .IB_AW(IB_AW)) u_tx (
        .clk(clk), .rst(fl_rst),
        .tlp_valid(tl2dl_valid && fc_done), .tlp_data(tl2dl_data), .tlp_last(tl2dl_last),
        .tlp_ready(tx_rdy), .tlp_hold(tlp_hold), .idle_mode(idle_mode), .flush(pl_flush),
        .dlp_cmd(dlp_cmd), .dlp_seq(dlp_seq),
        .dllp_valid(a_valid), .dllp_opt(a_sel == A_OPT),
        .dllp_data((a_sel == A_OPT) ? ofc_data : bld_dw0), .dllp_take(dllp_take),
        .rpl_sel(rpl_sel), .rpl_bytes(rpl_bytes), .nop_force(nop_force),
        .fin(fin), .fin_kind(fin_kind), .fin_bytes(fin_bytes),
        .fo_valid(fo_valid), .fo_data(fo_data), .fo_sof(fo_sof), .fo_ready(fo_ready));

    // ---------------------------------------------------------------- flit RX
    pcie_fl_rx #(.NUM_LANES(NUM_LANES), .FF_AW(FF_AW)) u_rx (
        .clk(clk), .rst(fl_rst),
        .fi_valid(fi_valid), .fi_data(fi_data), .fi_sof(fi_sof),
        .rpt_valid(rpt_valid), .rpt_ok(rpt_ok), .rpt_corr(rpt_corr), .rpt_idle(rpt_idle),
        .rpt_usage(rpt_usage), .rpt_prior(rpt_prior), .rpt_dtype(rpt_dtype),
        .rpt_cmd(rpt_cmd), .rpt_seq(rpt_seq), .rpt_dllp(rpt_dllp), .deliver(deliver),
        .rx_valid(rx_v), .rx_data(rx_d), .rx_last(rx_l), .rx_ready(rx_r),
        .err_ovf(err_rx_fifo), .flush(1'b0));

    // ---------------------------------------------------------------- retry
    wire e_roll, e_hs;
    pcie_fl_retry #(.RB_AW(RB_AW), .TO_LIMIT(TO_LIMIT), .NIW_FLITS(NIW_FLITS)) u_rt (
        .clk(clk), .rst(rst), .dl_inactive(dl_inactive),
        .phy_idle(phy_idle), .phy_l0(pl_link_l0), .rate64(rate64),
        .idle_mode(idle_mode), .tlp_hold(tlp_hold), .nop_force(nop_force),
        .dlp_cmd(dlp_cmd), .dlp_seq(dlp_seq), .rpl_sel(rpl_sel), .rpl_bytes(rpl_bytes),
        .fin(fin), .fin_kind(fin_kind), .fin_bytes(fin_bytes),
        .rpt_valid(rpt_valid), .rpt_ok(rpt_ok), .rpt_idle(rpt_idle), .rpt_usage(rpt_usage),
        .rpt_prior(rpt_prior), .rpt_cmd(rpt_cmd), .rpt_seq(rpt_seq), .deliver(deliver),
        .rx_idle_ok(rx_idle_ok), .normal(normal),
        .next_tx(next_tx), .ackd(ackd), .next_exp(next_exp), .replay_num(replay_num),
        .err_proto(err_dl_proto), .err_timeout(err_replay_timeout),
        .err_rollover(e_roll), .err_hs_timeout(e_hs));
    assign err_replay_rollover = e_roll;
    assign err_hs_timeout      = e_hs;
    assign retrain_req         = e_roll || e_hs;

    // ---------------------------------------------------------------- RX credit check
    // first DW of a TLP (Local TLP Prefixes, Type 1000_xxxx, stay "first")
    reg        sop, dropping, cr_done, ovf_q;
    wire       is_pfx  = (rx_d[31:28] == 4'b1000);
    wire [1:0] fct     = fm_fc_type(rx_d[31:24]);
    wire [3:0] hb      = fm_hdr_base(rx_d[31:24]);
    wire [10:0] len    = (rx_d[9:0] == 10'd0) ? 11'd1024 : {1'b0, rx_d[9:0]};
    wire       sop_chk = sop && !is_pfx && (fct != 2'd3);
    assign rx_cr_valid = rx_v && sop_chk && !cr_done;
    assign rx_cr_type  = fct;
    assign rx_cr_data  = hb[3] ? ((len + 11'd3) >> 2) : 9'd0;
    assign rx_tlp_seen = rx_cr_valid && !rx_overflow;
    assign err_rx_overflow = rx_cr_valid && rx_overflow;

    wire drop_now = sop_chk ? (cr_done ? ovf_q : rx_overflow) : (!sop && dropping);
    assign rx_r        = dl2tl_ready || drop_now;
    assign dl2tl_valid = rx_v && !drop_now;
    assign dl2tl_data  = rx_d;
    assign dl2tl_last  = rx_l;
    wire xfer = rx_v && rx_r;

    always @(posedge clk) begin
        if (fl_rst) begin
            sop <= 1'b1;  dropping <= 1'b0;  cr_done <= 1'b0;  ovf_q <= 1'b0;
        end else begin
            if (rx_cr_valid && !xfer) begin
                cr_done <= 1'b1;  ovf_q <= rx_overflow;
            end
            if (xfer) begin
                cr_done  <= 1'b0;
                sop      <= rx_l || (sop && is_pfx);
                dropping <= (sop && !is_pfx) ? (drop_now && !rx_l) : (dropping && !rx_l);
            end
        end
    end

endmodule
`default_nettype wire
