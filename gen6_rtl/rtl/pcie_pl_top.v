// =============================================================================
// pcie_pl_top.v - Physical Layer top: LTSSM + TX path + RX path
//
//   DL dl2pl_* ─► pcie_pl_tx ─► lane_tx_* ─► (PHY / channel)
//                     ▲
//   directives ─► pcie_pl_ltssm ◄── ordered sets ── pcie_pl_rx ◄─ lane_rx_*
//                     │                                 │
//   pl_link_up, pl_timer_hold, pl_link_l0 ◄─┘           └─► pl2dl_* to the DL
//
// What it does
//   * connects pcie_pl_ltssm, pcie_pl_tx and pcie_pl_rx (one clock, one
//     Symbol per Lane per clock) and brings out:
//       - the DL interface (dl2pl_* / pl2dl_*, same as pcie_dl_top),
//       - the lane interface (D2: data, datak, valid, block_start,
//         sync_hdr, elec_idle per Lane; rx_detected / rx_elec_idle in),
//       - the LTSSM directives (Retrain, Disable, Hot Reset, speed change,
//         L0s / L1 / L2, Perform Equalization) and the Lane Equalization
//         Control register values,
//       - the PHY equalization interface (receiver evaluation, Transmitter
//         preset / coefficients),
//       - status and error pulses for the registers.
//   * DL status: pl_link_up = LinkUp; pl_timer_hold = 1 in Configuration and
//     Recovery (the DL holds its replay timer, 3.6.2.1); pl_link_l0 = 1 in
//     L0 / L0s.
//   * dl_retrain (the DL's REPLAY_NUM rollover pulse) retrains the Link like
//     dir_retrain (3.6.2.1: the DL directs the PL to Recovery).
//   * NUM_LANES 1, 2, 4, 8 or 16 (x8 / x16 from Gen6 step G2; the DL side
//     stays 32 bits, so the average throughput is one DL beat per clock).
//   * Flit Mode (Gen6 step G11): once flit_mode_active is set the TX / RX
//     data path carries flits: flit words in on fo_* (from pcie_fl_dl /
//     pcie_fl_tx) and out on fi_* (to pcie_fl_dl / pcie_fl_rx), and
//     dl2pl_* / pl2dl_* are not used. pl_phy_idle = 1 in Configuration.Idle
//     and Recovery.Idle (the flit DL's IDLE Flit Handshake), pl_flush pulses
//     after L0 is left, once the TX has ended its Data Stream at a flit
//     boundary (the flit being sent is finished first; then the flit DL drops
//     what it holds of part-sent / part-received flits).
//     flit_fill pulses when the PL had to send an IDLE Flit of its own.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_top #(
    parameter PORT_TYPE    = `PCIE_PORT_EP,
    parameter NUM_LANES    = 1,
    parameter MAX_RATE     = `PCIE_RATE_32G,
    parameter FLIT_SUPPORT = 0,                  // Gen6: Flit Mode Supported in TS1/TS2
    parameter N_FTS        = 8'd128,
    parameter LINK_NUM     = 8'd0,
    parameter MS_CYC       = 250000,
    parameter L0S_EN       = 1,
    parameter TX_IDLE_MIN  = 32,
    parameter EQ_PH23      = 1,
    parameter EQ_FS        = 24,
    parameter EQ_LF        = 8,
    parameter EQ_TRY       = 11'h7FF,
    parameter EQ_TX_SUP    = 11'h7FF,
    parameter EQ_RQ_US     = 2000,
    parameter SCRAMBLE_EN  = 1,
    parameter PB_AW        = 8,
    parameter SKP_INT_8B   = 1200,
    parameter SKP_INT_128B = 372,
    parameter FLIT_OS_INT  = 0,                  // Flit Mode 128b/130b ordered set interval (0 = Table 4-21)
    parameter DSK_AW       = 3
) (
    input  wire                     clk,
    input  wire                     rst,

    // ---- directives (registers / upper layers) ----
    input  wire                     dir_retrain,
    input  wire                     dir_disable,
    input  wire                     dir_hot_reset,
    input  wire                     scr_dis_req,
    input  wire                     flit_dis,           // Flit Mode Disable
    input  wire [2:0]               target_rate,
    input  wire                     dir_speed_change,
    input  wire                     dir_l0s,
    input  wire                     dir_l1,
    input  wire                     dir_l2,
    input  wire                     dir_eq,
    input  wire [16*NUM_LANES-1:0]  eq_ctl_8g,
    input  wire [8*NUM_LANES-1:0]   eq_ctl_16g,
    input  wire [8*NUM_LANES-1:0]   eq_ctl_32g,
    input  wire [8*NUM_LANES-1:0]   eq_ctl_64g,

    // ---- DL ----
    input  wire                     dl2pl_valid,
    input  wire [31:0]              dl2pl_data,
    input  wire [3:0]               dl2pl_keep,
    input  wire                     dl2pl_last,
    input  wire                     dl2pl_is_dllp,
    output wire                     dl2pl_ready,
    output wire                     pl2dl_valid,
    output wire [31:0]              pl2dl_data,
    output wire [3:0]               pl2dl_keep,
    output wire                     pl2dl_last,
    output wire                     pl2dl_is_dllp,
    output wire                     pl2dl_err,
    output wire                     pl2dl_nullified,
    output wire                     pl_link_up,
    output wire                     pl_timer_hold,
    output wire                     pl_link_l0,
    input  wire                     dl_retrain,     // pulse from the DL (REPLAY_NUM rollover)

    // ---- flit layer (Flit Mode) ----
    input  wire                     fo_valid,
    input  wire [32*((NUM_LANES >= 4) ? NUM_LANES / 4 : 1)-1:0] fo_data,
    input  wire                     fo_sof,
    output wire                     fo_ready,
    output wire                     fi_valid,
    output wire [32*((NUM_LANES >= 4) ? NUM_LANES / 4 : 1)-1:0] fi_data,
    output wire                     fi_sof,
    output wire                     pl_phy_idle,
    output reg                      pl_flush,
    output wire                     flit_fill,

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
    output wire [7:0]               partner_n_fts,
    output wire [7:0]               partner_rate_id,
    output wire                     flit_mode_active,   // Gen6: Flit Mode negotiated
    output wire                     scr_dis,
    output wire                     hot_reset,
    output wire                     link_disabled,
    output wire                     tx_in_l0s,
    output wire                     rx_in_l0s,
    output wire [15:0]              eq_status,
    output wire                     rx_aligned,
    // ---- error pulses ----
    output wire                     err_rx,         // Receiver Error
    output wire                     err_framing,    // 128b/130b Framing Error
    output wire                     err_deskew,
    output wire [NUM_LANES-1:0]     err_parity,     // Data Parity, per Lane
    output wire                     err_tx_underrun // should never pulse
);

    localparam N = NUM_LANES;

    // LTSSM <-> TX
    wire [1:0]     tx_mode;
    wire           os_req, os_skp_ctl, link_pad, lane_pad, skp_en, flush, ts_eq;
    wire [2:0]     os_kind;
    wire [7:0]     link_num, n_fts, rate_id, train_ctl;
    wire [8*N-1:0] lane_num, e6, e7, e8;
    wire [7*N-1:0] e9;
    wire [1:0]     ts1b_form;
    wire           os_ack, os_busy, idle_sym, tx_ds;
    // LTSSM <-> RX
    wire [N-1:0]   o_valid, o_ok, o_lpad, o_npad, o_teq;
    wire [3*N-1:0] o_kind;
    wire [8*N-1:0] o_link, o_lane, o_y6, o_y7, o_y8, o_y9;
    wire [7:0]     o_nfts, o_rid, o_tctl;
    wire           rx_sym, rx_idle, realign, dsk_skp;
    // shared
    wire           lfsr_init;
    wire [3*N-1:0] seed;

    pcie_pl_ltssm #(
        .PORT_TYPE(PORT_TYPE), .NUM_LANES(N), .MAX_RATE(MAX_RATE), .FLIT_SUPPORT(FLIT_SUPPORT), .N_FTS(N_FTS),
        .LINK_NUM(LINK_NUM), .MS_CYC(MS_CYC), .L0S_EN(L0S_EN), .TX_IDLE_MIN(TX_IDLE_MIN),
        .EQ_PH23(EQ_PH23), .EQ_FS(EQ_FS), .EQ_LF(EQ_LF), .EQ_TRY(EQ_TRY),
        .EQ_TX_SUP(EQ_TX_SUP), .EQ_RQ_US(EQ_RQ_US)
    ) u_ltssm (
        .clk(clk), .rst(rst),
        .dir_retrain(dir_retrain || dl_retrain), .dir_disable(dir_disable),
        .dir_hot_reset(dir_hot_reset), .scr_dis_req(scr_dis_req), .flit_dis(flit_dis),
        .target_rate(target_rate), .dir_speed_change(dir_speed_change),
        .dir_l0s(dir_l0s), .dir_l1(dir_l1), .dir_l2(dir_l2), .dir_eq(dir_eq),
        .eq_ctl_8g(eq_ctl_8g), .eq_ctl_16g(eq_ctl_16g), .eq_ctl_32g(eq_ctl_32g), .eq_ctl_64g(eq_ctl_64g),
        .eq_eval_start(eq_eval_start), .eq_eval_preset(eq_eval_preset),
        .eq_eval_done(eq_eval_done), .eq_eval_fom(eq_eval_fom),
        .tx_preset(tx_preset), .tx_coef(tx_coef),
        .rx_detected(rx_detected), .rx_elec_idle(rx_elec_idle),
        .rx_os_valid(o_valid), .rx_os_kind(o_kind), .rx_os_ok(o_ok),
        .rx_os_link(o_link), .rx_os_link_pad(o_lpad), .rx_os_lane(o_lane), .rx_os_lane_pad(o_npad),
        .rx_os_n_fts(o_nfts), .rx_os_rate_id(o_rid), .rx_os_train_ctl(o_tctl),
        .rx_os_ts_eq(o_teq), .rx_os_sym6(o_y6), .rx_os_sym7(o_y7), .rx_os_sym8(o_y8), .rx_os_sym9(o_y9),
        .rx_sym(rx_sym), .rx_idle(rx_idle), .rx_framing_err(err_framing),
        .rx_realign(realign), .rx_dsk_skp(dsk_skp),
        .tx_mode(tx_mode), .tx_os_req(os_req), .tx_os_kind(os_kind), .tx_os_skp_ctl(os_skp_ctl),
        .tx_link_num(link_num), .tx_link_pad(link_pad), .tx_lane_num(lane_num), .tx_lane_pad(lane_pad),
        .tx_n_fts(n_fts), .tx_rate_id(rate_id), .tx_train_ctl(train_ctl),
        .tx_ts_eq(ts_eq), .tx_eq_sym6(e6), .tx_eq_sym7(e7), .tx_eq_sym8(e8), .tx_eq_sym9(e9),
        .tx_ts1b_form(ts1b_form),
        .tx_skp_en(skp_en), .tx_flush(flush),
        .tx_os_ack(os_ack), .tx_os_busy(os_busy), .tx_idle_sym(idle_sym),
        .rate(rate), .scr_dis(scr_dis), .lane_seed(seed), .lfsr_init(lfsr_init),
        .link_up(pl_link_up), .ltssm_state(ltssm_state), .link_width(link_width),
        .partner_n_fts(partner_n_fts), .partner_rate_id(partner_rate_id), .flit_mode_active(flit_mode_active),
        .hot_reset(hot_reset), .link_disabled(link_disabled),
        .tx_in_l0s(tx_in_l0s), .rx_in_l0s(rx_in_l0s), .eq_status(eq_status)
    );

    pcie_pl_tx #(
        .NUM_LANES(N), .SCRAMBLE_EN(SCRAMBLE_EN), .PB_AW(PB_AW),
        .SKP_INT_8B(SKP_INT_8B), .SKP_INT_128B(SKP_INT_128B), .FLIT_OS_INT(FLIT_OS_INT)
    ) u_tx (
        .clk(clk), .rst(rst),
        .rate(rate), .tx_mode(tx_mode), .scr_dis(scr_dis), .lane_seed(seed),
        .lfsr_init(lfsr_init), .skp_en(skp_en), .flush(flush), .flit_mode(flit_mode_active),
        .os_req(os_req), .os_kind(os_kind), .os_skp_ctl(os_skp_ctl),
        .link_num(link_num), .link_pad(link_pad), .lane_num(lane_num), .lane_pad(lane_pad),
        .n_fts(n_fts), .rate_id(rate_id), .train_ctl(train_ctl),
        .ts_eq(ts_eq), .eq_sym6(e6), .eq_sym7(e7), .eq_sym8(e8), .eq_sym9(e9), .ts1b_form(ts1b_form),
        .os_ack(os_ack), .skp_sent(), .data_active(tx_ds),
        .tx_os_busy(os_busy), .tx_idle_sym(idle_sym),
        .dl2pl_valid(dl2pl_valid), .dl2pl_data(dl2pl_data), .dl2pl_keep(dl2pl_keep),
        .dl2pl_last(dl2pl_last), .dl2pl_is_dllp(dl2pl_is_dllp), .dl2pl_ready(dl2pl_ready),
        .fo_valid(fo_valid), .fo_data(fo_data), .fo_sof(fo_sof), .fo_ready(fo_ready),
        .flit_fill(flit_fill),
        .lane_tx_data(lane_tx_data), .lane_tx_datak(lane_tx_datak), .lane_tx_valid(lane_tx_valid),
        .lane_tx_block_start(lane_tx_block_start), .lane_tx_sync_hdr(lane_tx_sync_hdr),
        .lane_tx_elec_idle(lane_tx_elec_idle),
        .err_underrun(err_tx_underrun)
    );

    pcie_pl_rx #(
        .NUM_LANES(N), .SCRAMBLE_EN(SCRAMBLE_EN), .DSK_AW(DSK_AW), .FLIT_OS_INT(FLIT_OS_INT)
    ) u_rx (
        .clk(clk), .rst(rst),
        .rate(rate), .scr_dis(scr_dis), .lane_seed(seed), .lfsr_init(lfsr_init),
        .realign(realign), .dsk_skp(dsk_skp), .flit_mode(flit_mode_active),
        .lane_rx_data(lane_rx_data), .lane_rx_datak(lane_rx_datak), .lane_rx_valid(lane_rx_valid),
        .lane_rx_block_start(lane_rx_block_start), .lane_rx_sync_hdr(lane_rx_sync_hdr),
        .os_valid(o_valid), .os_kind(o_kind), .os_ok(o_ok), .os_bad(),
        .os_link(o_link), .os_link_pad(o_lpad), .os_lane(o_lane), .os_lane_pad(o_npad),
        .os_n_fts(o_nfts), .os_rate_id(o_rid), .os_train_ctl(o_tctl),
        .os_ts_eq(o_teq), .os_sym6(o_y6), .os_sym7(o_y7), .os_sym8(o_y8), .os_sym9(o_y9),
        .pl2dl_valid(pl2dl_valid), .pl2dl_data(pl2dl_data), .pl2dl_keep(pl2dl_keep),
        .pl2dl_last(pl2dl_last), .pl2dl_is_dllp(pl2dl_is_dllp), .pl2dl_err(pl2dl_err),
        .pl2dl_nullified(pl2dl_nullified),
        .fi_valid(fi_valid), .fi_data(fi_data), .fi_sof(fi_sof),
        .aligned(rx_aligned), .ds_active(), .framing_err(err_framing),
        .rx_err(err_rx), .deskew_err(err_deskew), .parity_err(err_parity),
        .rx_sym(rx_sym), .rx_idle(rx_idle)
    );

    // ---- DL status ----
    assign pl_timer_hold = (ltssm_state >= `PCIE_LTSSM_CFG_LW_START) &&
                           (ltssm_state <= `PCIE_LTSSM_RCV_IDLE);
    assign pl_link_l0    = (ltssm_state == `PCIE_LTSSM_L0) || (ltssm_state == `PCIE_LTSSM_L0S);
    assign pl_phy_idle   = (ltssm_state == `PCIE_LTSSM_CFG_IDLE) || (ltssm_state == `PCIE_LTSSM_RCV_IDLE);

    reg l0_q, fl_pend;
    always @(posedge clk) begin
        if (rst) begin l0_q <= 1'b0; fl_pend <= 1'b0; pl_flush <= 1'b0; end
        else begin
            l0_q     <= pl_link_l0;
            pl_flush <= 1'b0;
            if (l0_q && !pl_link_l0) fl_pend <= 1'b1;
            else if (fl_pend && !tx_ds) begin fl_pend <= 1'b0; pl_flush <= 1'b1; end
        end
    end

endmodule

`default_nettype wire
