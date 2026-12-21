// =============================================================================
// pcie_dl_cmsm.v - Data Link Control and Management State Machine (DLCMSM)
//                  with the Data Link Feature Exchange
//
//   pl_link_up ─►┌──────────────┐─► dl_state / dl_up / dl_inactive
//   rx DLLPs   ─►│  DL_Inactive │─► feat_tx_due + feat_tx_ack/sup (to TX arb)
//   fc_init2   ─►│  DL_Feature  │─► fc_init_start (to pcie_dl_fc)
//   fc_done    ─►│  DL_Init     │─► remote_feat_* / scaled_fc_active (to RAL)
//                │  DL_Active   │─► surprise_down
//                └──────────────┘
//
// What it does (spec 3.2, 3.2.1, 3.3)
//   * DL_Inactive after reset and whenever Physical LinkUp = 0. While there,
//     dl_inactive = 1 so the rest of the DL clears its state (retry buffer,
//     sequence numbers, FC) and no DLLPs are sent or accepted.
//   * DL_Inactive -> DL_Feature when LinkUp = 1, the link is not disabled
//     by software, FEAT_SUPPORT = 1 and feat_ex_en = 1; otherwise
//     DL_Inactive -> DL_Init.
//   * DL_Feature: Remote Feature Supported / Valid are cleared on entry.
//     feat_tx_due asks the TX arbiter for a Data_Link_Feature DLLP
//     (Feature Supported = local_feat, Feature Ack = remote_feat_valid) at
//     once and then every FEAT_TX_INTERVAL clocks; the arbiter answers with
//     feat_tx_done. The interval timer is paused while pl_timer_hold = 1
//     (LTSSM in Recovery or Configuration). The first received Feature DLLP
//     is recorded. Exit to DL_Init on a received InitFC1, an MR-IOV MRInit,
//     or a Feature DLLP with Feature Ack = 1.
//   * DL_Init: fc_init_start = 1; pcie_dl_fc runs FC_INIT1/FC_INIT2 for VC0.
//     dl_up follows fc_init2 (DL_Down in FC_INIT1, DL_Up in FC_INIT2 and
//     after: fc_init2 || fc_done, no one-clock drop on the way to DL_Active).
//     Exit to DL_Active on fc_done.
//   * DL_Active: dl_up = 1. LinkUp = 0 -> DL_Inactive, and if
//     SURPRISE_DOWN_CAP = 1 and no blocking case (sd_block) applied during
//     this DL_Active period, a one-clock surprise_down pulse.
//   * scaled_fc_active = local_feat[0] & remote_feat[0] & remote_feat_valid
//     (Table 3-1, bit 0 = Scaled Flow Control).
//
// sd_block is the OR of the blocking cases of spec 3.2.1 (Secondary Bus
// Reset, Link Disable, PME_Turn_Off sent, hot-plug surprise / power-off,
// event above a Switch Downstream Port), worked out by the config space.
// Once seen during DL_Active it blocks the error until the next entry to
// DL_Active with sd_block = 0.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_dl_cmsm #(
    parameter FEAT_SUPPORT      = 1,      // Data Link Feature Exchange implemented
    parameter SURPRISE_DOWN_CAP = 0,      // Surprise Down Error Reporting Capable (DSP)
    parameter FEAT_TX_INTERVAL  = 4096    // clocks between Feature DLLPs (< 34 us), 1..65535
) (
    input  wire        clk,
    input  wire        rst,

    // ---- Physical Layer ----
    input  wire        pl_link_up,        // Physical LinkUp
    input  wire        pl_timer_hold,     // LTSSM in Recovery / Configuration

    // ---- configuration (RAL-visible registers) ----
    input  wire        link_disable,      // Link Control: Link Disable
    input  wire        feat_ex_en,        // Data Link Feature Exchange Enable
    input  wire [22:0] local_feat,        // Local Data Link Feature Supported
    input  wire        sd_block,          // surprise-down blocking cases (see above)

    // ---- received DLLPs (from pcie_dl_dllp, one-clock pulses) ----
    input  wire        rx_feat,
    input  wire        rx_feat_ack,
    input  wire [22:0] rx_feat_sup,
    input  wire        rx_fc,
    input  wire [1:0]  rx_fc_kind,
    input  wire        rx_mrinit,         // MR-IOV MRInit (type 0000_0001b), good CRC

    // ---- Feature DLLP transmit request ----
    output reg         feat_tx_due,       // level until feat_tx_done
    input  wire        feat_tx_done,      // pulse: Feature DLLP sent
    output wire        feat_tx_ack,       // Feature Ack bit to send
    output wire [22:0] feat_tx_sup,       // Feature Supported to send

    // ---- FC initialisation (pcie_dl_fc) ----
    output wire        fc_init_start,     // 1 while in DL_Init
    input  wire        fc_init2,          // FC_INIT2 state reached
    input  wire        fc_done,           // FC init for VC0 complete

    // ---- status ----
    output reg  [1:0]  dl_state,          // `PCIE_DL_*
    output wire        dl_inactive,       // clear DL state, discard TLPs/DLLPs
    output wire        dl_up,             // DL_Up to the TL and DL
    output reg  [22:0] remote_feat,       // Remote Data Link Feature Supported
    output reg         remote_feat_valid, // Remote ... Supported Valid
    output wire        scaled_fc_active,
    output reg         surprise_down      // pulse: Surprise Down error
);

    localparam TW = 16;                     // FEAT_TX_INTERVAL must be 1..65535

    wire st_inactive = (dl_state == `PCIE_DL_INACTIVE);
    wire st_feature  = (dl_state == `PCIE_DL_FEATURE);
    wire st_init     = (dl_state == `PCIE_DL_INIT);
    wire st_active   = (dl_state == `PCIE_DL_ACTIVE);

    assign dl_inactive      = st_inactive;
    // DL_Up from FC_INIT2 on: fc_done (FC init complete) replaces fc_init2 in
    // the last DL_Init clock, so dl_up does not drop before DL_Active
    assign dl_up            = st_active || (st_init && (fc_init2 || fc_done));
    assign fc_init_start    = st_init;
    assign feat_tx_ack      = remote_feat_valid;
    assign feat_tx_sup      = local_feat;
    assign scaled_fc_active = local_feat[0] && remote_feat[0] && remote_feat_valid;

    wire go_up     = pl_link_up && !link_disable;
    wire feat_exit = rx_mrinit ||
                     (rx_fc && rx_fc_kind == `PCIE_FCK_INIT1) ||
                     (rx_feat && rx_feat_ack);

    reg [TW-1:0] feat_timer;
    reg          sd_blocked;

    always @(posedge clk) begin
        surprise_down <= 1'b0;
        if (rst) begin
            dl_state          <= `PCIE_DL_INACTIVE;
            remote_feat       <= 23'd0;
            remote_feat_valid <= 1'b0;
            feat_tx_due       <= 1'b0;
            feat_timer        <= {TW{1'b0}};
            sd_blocked        <= 1'b0;
        end else begin
            // surprise-down blocking: latched while DL_Active
            if (sd_block)
                sd_blocked <= 1'b1;

            case (dl_state)
            `PCIE_DL_INACTIVE: begin
                remote_feat       <= 23'd0;
                remote_feat_valid <= 1'b0;
                feat_tx_due       <= 1'b0;
                if (go_up) begin
                    if (FEAT_SUPPORT != 0 && feat_ex_en) begin
                        dl_state    <= `PCIE_DL_FEATURE;
                        feat_tx_due <= 1'b1;            // first Feature DLLP at once
                        feat_timer  <= FEAT_TX_INTERVAL - 1;
                    end else begin
                        dl_state    <= `PCIE_DL_INIT;
                    end
                end
            end

            `PCIE_DL_FEATURE: begin
                if (rx_feat && !remote_feat_valid) begin
                    remote_feat       <= rx_feat_sup;
                    remote_feat_valid <= 1'b1;
                end
                // Feature DLLP repeat timer
                if (feat_tx_done)
                    feat_tx_due <= 1'b0;
                if (!pl_timer_hold) begin
                    if (feat_timer == {TW{1'b0}}) begin
                        feat_tx_due <= 1'b1;
                        feat_timer  <= FEAT_TX_INTERVAL - 1;
                    end else begin
                        feat_timer  <= feat_timer - 1'b1;
                    end
                end
                if (!pl_link_up) begin
                    dl_state    <= `PCIE_DL_INACTIVE;
                    feat_tx_due <= 1'b0;
                end else if (feat_exit) begin
                    dl_state    <= `PCIE_DL_INIT;
                    feat_tx_due <= 1'b0;
                end
            end

            `PCIE_DL_INIT: begin
                if (!pl_link_up) begin
                    dl_state <= `PCIE_DL_INACTIVE;
                end else if (fc_done) begin
                    dl_state   <= `PCIE_DL_ACTIVE;
                    sd_blocked <= sd_block;             // fresh DL_Active period
                end
            end

            default: begin  // `PCIE_DL_ACTIVE
                if (!pl_link_up) begin
                    dl_state <= `PCIE_DL_INACTIVE;
                    if (SURPRISE_DOWN_CAP != 0 && !sd_blocked && !sd_block)
                        surprise_down <= 1'b1;
                end
            end
            endcase
        end
    end

endmodule
`default_nettype wire
