// =============================================================================
// pcie_top.v - full-stack Endpoint: TL + DL (Non-Flit and Flit Mode) + PL
//
//   app (MSI, BAR memory inside)                    lanes ═══ link partner
//        │                                            ║
//   pcie_tl_ep ──TLPs (Non-Flit format)──► pcie_link ═╝
//        │  ▲ config space sidebands          (pcie_tl_flit_hdr, pcie_dl_top,
//        │  │                                  pcie_fl_dl, pcie_pl_top)
//        └──┴── flit_mode_dis, target_link_speed ► / ◄ rate, width,
//                                                   flit_mode_active, eq_status
//
// Spec: PCIe Base 6.1, 1.5 (layering), 2.9.1 (DL_Down resets the TL),
// 4.2.5 / 4.2.7 (Flit Mode negotiation), 7.5.3.18 / 7.5.3.19 (Link Control,
// Link Control 2), 7.5.3.20 (Link Status 2 Flit Mode Status), 7.7.7 (Physical
// Layer 64.0 GT/s), 7.7.9 (Device 3).
//
// What it does (plan step G16, architecture D27)
//   * Upstream Port (Endpoint) of NUM_LANES Lanes up to 64.0 GT/s.
//   * Config space sidebands: Link Control Flit Mode Disable -> PL flit_dis,
//     Link Control 2 Target Link Speed (speed n) -> PL target_rate (rate n-1,
//     0 read as 2.5 GT/s); PL rate -> Current Link Speed (rate + 1), PL
//     link_width -> Negotiated Link Width, flit_mode_active -> Flit Mode
//     Status, eq_status[15:12] -> 64.0 GT/s Status.
//   * Lane Equalization Control: the 8.0 / 16.0 / 32.0 GT/s values are
//     parameters (an Upstream Port takes the presets it uses from the
//     Downstream Port's EQ TS, 4.2.4); 64.0 GT/s uses EQ64_LANE_CTL, the
//     value the config space reports.
//   * Directives an Upstream Port may still use (autonomous retrain / speed
//     change, ASPM entry) are inputs; tie them to 0 when unused.
//
// Limits: one DW per clock on the TL / DL side (D13); VC0 only; no L0p;
// Hot Reset / Link Disable can only be received (Endpoint).
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_top #(
    // ---- identity / TL ----
    parameter [15:0] VENDOR_ID        = 16'h1234,
    parameter [15:0] DEVICE_ID        = 16'h00FF,
    parameter [7:0]  REVISION_ID      = 8'h00,
    parameter [23:0] CLASS_CODE       = 24'h058000,
    parameter [15:0] SUBSYS_VENDOR_ID = 16'h1234,
    parameter [15:0] SUBSYS_ID        = 16'h0001,
    parameter integer BAR0_AW         = 12,
    parameter integer BAR1_AW         = 8,
    parameter integer BAR2_AW         = 16,
    parameter [2:0]  MPS_SUPPORTED    = 3'd2,
    parameter [2:0]  MSI_MMC          = 3'd5,
    parameter integer PAYLOAD_LE      = 0,
    parameter integer RX_FIFO_AW      = 11,
    // ---- Link ----
    parameter integer NUM_LANES       = 4,
    parameter [3:0]  MAX_LINK_SPEED   = 4'd6,    // 1..6 = 2.5 .. 64.0 GT/s
    parameter integer FLIT_SUPPORTED  = 1,       // 64.0 GT/s needs 1
    parameter [7:0]  N_FTS            = 8'd128,
    parameter integer MS_CYC          = 250000,
    parameter integer L0S_EN          = 1,
    parameter integer EQ_RQ_US        = 2000,
    parameter [15:0] EQ_CTL_8G        = 16'h3424,
    parameter [7:0]  EQ_CTL_16G       = 8'h65,
    parameter [7:0]  EQ_CTL_32G       = 8'h65,
    parameter [7:0]  EQ64_LANE_CTL    = 8'hFF,
    // ---- DL ----
    parameter integer FEAT_TX_INTERVAL = 4096,
    parameter integer ADV_PH   = 16,
    parameter integer ADV_PD   = 128,
    parameter integer ADV_NPH  = 16,
    parameter integer ADV_NPD  = 16,
    parameter integer INIT_TX_INTERVAL = 1024,
    parameter integer UPD_INTERVAL     = 4096,
    parameter integer NF_REPLAY_LIMIT  = 6000,
    parameter integer FL_TO_LIMIT      = 1500,
    parameter integer FL_FF_AW         = 6
) (
    input  wire                     clk,
    input  wire                     rst,          // Fundamental Reset (also sticky bits)

    // ---- application ----
    input  wire                     msi_req,
    input  wire [4:0]               msi_vector,
    output wire                     msi_ready,
    output wire                     msi_sent,
    output wire                     msi_fail,

    // ---- Upstream Port directives (tie to 0 when unused) ----
    input  wire                     dir_retrain,
    input  wire                     dir_speed_change,
    input  wire                     dir_l0s,
    input  wire                     dir_l1,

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
    output wire                     dl_up,
    output wire [1:0]               dl_state,
    output wire                     hot_reset,
    output wire [7:0]               bus_num,
    output wire                     mem_enable,
    output wire                     bus_master_enable,
    output wire                     msi_enable,
    output wire [2:0]               max_payload_size,

    // ---- error / event pulses ----
    output wire                     err_ur,
    output wire                     err_malformed,
    output wire                     err_poisoned,
    output wire                     err_unexp_cpl,
    output wire                     err_tl_overflow,    // TL RX FIFO (design error)
    output wire                     err_bad_tlp,
    output wire                     err_bad_dllp,
    output wire                     err_dl_proto,
    output wire                     err_replay_timeout,
    output wire                     err_replay_rollover,
    output wire                     err_rx_overflow,
    output wire                     err_fcpe,
    output wire                     err_fl_rx_fifo,
    output wire                     err_conv_rx,
    output wire                     err_conv_tx,
    output wire                     err_rx,
    output wire                     err_framing,
    output wire                     err_tx_underrun
);

    localparam [2:0] MAX_RATE = MAX_LINK_SPEED - 4'd1;

    // ------------------------------------------------------------ TL <-> link
    wire        tv, tl, tr, rv, rl, rr;
    wire [31:0] td, rd;
    wire [11:0] lph, lnph, lcplh;
    wire [15:0] lpd, lnpd, lcpld;
    wire [5:0]  linf;
    wire [1:0]  lhs, lds;
    wire        relv;
    wire [1:0]  relt;
    wire [8:0]  reld;
    wire        fm_dis;
    wire [3:0]  tgt_speed;

    pcie_tl_ep #(
        .VENDOR_ID(VENDOR_ID), .DEVICE_ID(DEVICE_ID), .REVISION_ID(REVISION_ID),
        .CLASS_CODE(CLASS_CODE), .SUBSYS_VENDOR_ID(SUBSYS_VENDOR_ID), .SUBSYS_ID(SUBSYS_ID),
        .BAR0_AW(BAR0_AW), .BAR1_AW(BAR1_AW), .BAR2_AW(BAR2_AW),
        .MPS_SUPPORTED(MPS_SUPPORTED), .MSI_MMC(MSI_MMC),
        .MAX_LINK_SPEED(MAX_LINK_SPEED), .FLIT_SUPPORTED(FLIT_SUPPORTED),
        .NUM_LANES(NUM_LANES), .PAYLOAD_LE(PAYLOAD_LE), .RX_FIFO_AW(RX_FIFO_AW)
    ) u_tl (
        .clk(clk), .rst(rst),
        .dl2tl_valid(rv), .dl2tl_data(rd), .dl2tl_last(rl), .dl2tl_ready(rr),
        .tl2dl_valid(tv), .tl2dl_data(td), .tl2dl_last(tl), .tl2dl_ready(tr),
        .dl_up(dl_up),
        .fc_lim_ph(lph), .fc_lim_pd(lpd), .fc_lim_nph(lnph), .fc_lim_npd(lnpd),
        .fc_lim_cplh(lcplh), .fc_lim_cpld(lcpld), .fc_inf(linf),
        .fc_hdr_scale(lhs), .fc_data_scale(lds),
        .msi_req(msi_req), .msi_vector(msi_vector), .msi_ready(msi_ready),
        .msi_sent(msi_sent), .msi_fail(msi_fail),
        .link_speed({1'b0, rate} + 4'd1), .link_width(link_width),
        .flit_mode_status(flit_mode_active), .eq_status_64g(eq_status[15:12]),
        .flit_mode_dis(fm_dis), .target_link_speed(tgt_speed),
        .fc_rel_valid(relv), .fc_rel_type(relt), .fc_rel_data(reld),
        .bus_num(bus_num), .mem_enable(mem_enable), .bus_master_enable(bus_master_enable),
        .msi_enable(msi_enable), .max_payload_size(max_payload_size),
        .err_ur(err_ur), .err_malformed(err_malformed), .err_poisoned(err_poisoned),
        .err_unexp_cpl(err_unexp_cpl), .dl2tl_overflow(err_tl_overflow));

    // Target Link Speed n -> rate n-1; 0 (reserved) -> 2.5 GT/s; above the
    // maximum -> the maximum (the LTSSM also limits to MAX_RATE)
    wire [2:0] tgt_rate = (tgt_speed == 4'd0) ? `PCIE_RATE_2G5 :
                          (tgt_speed > MAX_LINK_SPEED) ? MAX_RATE : (tgt_speed[2:0] - 3'd1);

    // ------------------------------------------------------------ link
    pcie_link #(
        .PORT_TYPE(`PCIE_PORT_EP), .NUM_LANES(NUM_LANES), .MAX_RATE(MAX_RATE),
        .FLIT_SUPPORT(FLIT_SUPPORTED), .N_FTS(N_FTS), .LINK_NUM(8'd0), .MS_CYC(MS_CYC),
        .L0S_EN(L0S_EN), .EQ_RQ_US(EQ_RQ_US),
        .FEAT_TX_INTERVAL(FEAT_TX_INTERVAL),
        .ADV_PH(ADV_PH), .ADV_PD(ADV_PD), .ADV_NPH(ADV_NPH), .ADV_NPD(ADV_NPD),
        .ADV_CPLH(0), .ADV_CPLD(0),
        .INIT_TX_INTERVAL(INIT_TX_INTERVAL), .UPD_INTERVAL(UPD_INTERVAL),
        .NF_REPLAY_LIMIT(NF_REPLAY_LIMIT), .FL_TO_LIMIT(FL_TO_LIMIT), .FL_FF_AW(FL_FF_AW)
    ) u_link (
        .clk(clk), .rst(rst),
        .tl2dl_valid(tv), .tl2dl_data(td), .tl2dl_last(tl), .tl2dl_ready(tr),
        .dl2tl_valid(rv), .dl2tl_data(rd), .dl2tl_last(rl), .dl2tl_ready(rr),
        .dl_up(dl_up),
        .fc_lim_ph(lph), .fc_lim_pd(lpd), .fc_lim_nph(lnph), .fc_lim_npd(lnpd),
        .fc_lim_cplh(lcplh), .fc_lim_cpld(lcpld), .fc_inf(linf),
        .fc_hdr_scale(lhs), .fc_data_scale(lds),
        .fc_rel_valid(relv), .fc_rel_type(relt), .fc_rel_data(reld),
        .dir_retrain(dir_retrain), .dir_disable(1'b0), .dir_hot_reset(1'b0),
        .dir_speed_change(dir_speed_change), .target_rate(tgt_rate),
        .flit_dis(fm_dis), .scr_dis_req(1'b0),
        .dir_l0s(dir_l0s), .dir_l1(dir_l1), .dir_l2(1'b0), .dir_eq(1'b0),
        .eq_ctl_8g({NUM_LANES{EQ_CTL_8G}}), .eq_ctl_16g({NUM_LANES{EQ_CTL_16G}}),
        .eq_ctl_32g({NUM_LANES{EQ_CTL_32G}}), .eq_ctl_64g({NUM_LANES{EQ64_LANE_CTL}}),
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
        .flit_mode_active(flit_mode_active), .eq_status(eq_status), .partner_rate_id(),
        .dl_state(dl_state), .hot_reset(hot_reset), .link_disabled(),
        .err_bad_tlp(err_bad_tlp), .err_bad_dllp(err_bad_dllp), .err_dl_proto(err_dl_proto),
        .err_replay_timeout(err_replay_timeout), .err_replay_rollover(err_replay_rollover),
        .err_rx_overflow(err_rx_overflow), .err_fcpe(err_fcpe), .err_surprise_down(),
        .err_fl_rx_fifo(err_fl_rx_fifo), .err_conv_rx(err_conv_rx), .err_conv_tx(err_conv_tx),
        .err_rx(err_rx), .err_framing(err_framing), .err_tx_underrun(err_tx_underrun));

endmodule

`default_nettype wire
