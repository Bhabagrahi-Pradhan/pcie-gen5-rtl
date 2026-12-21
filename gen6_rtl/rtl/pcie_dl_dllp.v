// =============================================================================
// pcie_dl_dllp.v - Data Link Layer Packet (DLLP) builder and checker
//
//   bld_* fields ─► [ pack + CRC16 ] ─► bld_dw0 / bld_crc      (combinational)
//   rx_dw0 + rx_crc ─► [ CRC check + decode ] ─► rx_* pulses    (1 clock)
//
// What it does (spec 3.5, Table 3-3, Figures 3-5 to 3-12)
//   * builds Ack, Nak, InitFC1/InitFC2/UpdateFC (P, NP, Cpl, VC 0-7),
//     PM, Data_Link_Feature, Vendor-specific and NOP DLLPs; Reserved
//     fields are 0
//   * checks the CRC of a received DLLP (spec 3.5.2.1); a bad CRC gives
//     rx_bad_dllp (Bad DLLP, a correctable error) and nothing else
//   * decodes a good DLLP into one pulse of the matching rx_* output.
//     Reserved fields are ignored. Reserved and MR-IOV type encodings give
//     rx_unsup and are otherwise discarded (spec 3.6.2.2); NOP is discarded
//     after the CRC check (rx_nop is for debug only)
//
// DLLP layout on the 32-bit bus (byte 0 in [31:24], as the TL stream)
//   [31:24] DLLP Type
//   Ack/Nak  [11:0] AckNak_Seq_Num
//   FC       [26:24] VC ID, [23:22] HdrScale, [21:14] HdrFC,
//            [13:12] DataScale, [11:0] DataFC
//   Feature  [23] Feature Ack, [22:0] Feature Supported
//   Vendor   [23:0] vendor defined;  NOP [23:0] arbitrary
//   bld_crc / rx_crc: the 16-bit CRC field, [15:8] = byte 4
//
// FC values are the raw DLLP fields. Scaling (Table 3-4) is applied by
// pcie_dl_fc, which knows the negotiated scale.
//
// Flit Mode (flit_mode = 1, spec 6.1 3.5, 3.6.2.3, Table 3-5, 4.2.3.4.2):
//   * the DLLP is the 4 bytes of DLP 2..5; there is no CRC16 (the flit CRC
//     covers it), so rx_crc is ignored and rx_bad_dllp never fires
//   * 0000 0000 is NOP2 (discarded, rx_nop), not Ack; 0001 0000 (Nak) and
//     0000 0001 (MRInit) are Reserved (rx_unsup)
//   * FC DLLPs: byte 0 bit 3 is 1 = Dedicated, 0 = Shared credits
//     (bld_fc_ded / rx_fc_ded); in Non-Flit Mode it stays 0 / Reserved
//   * 0010 1000 is a Link Management DLLP (rx_lm, contents in
//     rx_vendor_data; for the L0p logic, not implemented)
//   * rx_opt = 1 (Type of DLLP Payload = 1b): Optimized_Update_FC when
//     bit 31 = 0 (rx_ofc, fields rx_fc_vc / rx_ofc_nph / rx_hdr_fc (PH) /
//     rx_data_fc (PD)); a Flit_Marker (bit 31 = 1) gives rx_unsup (Flit_Marker
//     is not implemented)
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_dl_dllp (
    input  wire        clk,
    input  wire        rst,
    input  wire        flit_mode,       // Flit Mode decode rules (see header)

    // ---- build (combinational) ----
    input  wire [2:0]  bld_kind,        // `PCIE_DLLP_*
    input  wire [11:0] bld_seq,         // Ack / Nak
    input  wire [1:0]  bld_fc_kind,     // `PCIE_FCK_*
    input  wire [1:0]  bld_fc_type,     // `PCIE_FC_P / _NP / _CPL
    input  wire [2:0]  bld_vc,
    input  wire        bld_fc_ded,      // Flit Mode: Dedicated (1) / Shared (0) credits
    input  wire [1:0]  bld_hdr_scale,
    input  wire [7:0]  bld_hdr_fc,
    input  wire [1:0]  bld_data_scale,
    input  wire [11:0] bld_data_fc,
    input  wire [2:0]  bld_pm_type,     // `PCIE_PM_*
    input  wire        bld_feat_ack,
    input  wire [22:0] bld_feat_sup,
    input  wire [23:0] bld_vendor,      // Vendor-specific / NOP contents
    output reg  [31:0] bld_dw0,
    output wire [15:0] bld_crc,

    // ---- check / decode ----
    input  wire        rx_valid,
    input  wire [31:0] rx_dw0,
    input  wire [15:0] rx_crc,
    input  wire        rx_opt,          // Flit Mode: Type of DLLP Payload = 1b
    output reg         rx_bad_dllp,     // pulse: CRC mismatch, DLLP discarded
    output reg         rx_unsup,        // pulse: good CRC, reserved / MR-IOV type
    output reg         rx_ack,          // pulse
    output reg         rx_nak,          // pulse
    output reg  [11:0] rx_seq,
    output reg         rx_fc,           // pulse: InitFC1 / InitFC2 / UpdateFC
    output reg  [1:0]  rx_fc_kind,
    output reg  [1:0]  rx_fc_type,
    output reg  [2:0]  rx_fc_vc,
    output reg         rx_fc_ded,       // Flit Mode: Dedicated credits
    output reg  [1:0]  rx_hdr_scale,
    output reg  [7:0]  rx_hdr_fc,
    output reg  [1:0]  rx_data_scale,
    output reg  [11:0] rx_data_fc,
    output reg         rx_pm,           // pulse
    output reg  [2:0]  rx_pm_type,
    output reg         rx_feat,         // pulse: Data_Link_Feature
    output reg         rx_feat_ack,
    output reg  [22:0] rx_feat_sup,
    output reg         rx_vendor,       // pulse
    output reg  [23:0] rx_vendor_data,
    output reg         rx_nop,          // pulse (debug only)
    output reg         rx_lm,           // pulse: Link Management (Flit Mode)
    output reg         rx_ofc,          // pulse: Optimized_Update_FC (Flit Mode)
    output reg  [7:0]  rx_ofc_nph       // its Shared NPH field (PH, PD in rx_hdr_fc / rx_data_fc)
);

    // =========================================================================
    // build
    // =========================================================================
    // FC DLLP type nibble: InitFC1 01xx, InitFC2 11xx, UpdateFC 10xx; xx = P/NP/Cpl
    wire [1:0] fck_hi = (bld_fc_kind == `PCIE_FCK_INIT1) ? 2'b01 :
                        (bld_fc_kind == `PCIE_FCK_INIT2) ? 2'b11 : 2'b10;

    always @* begin
        case (bld_kind)
            `PCIE_DLLP_ACK:     bld_dw0 = {8'h00, 12'h000, bld_seq};
            `PCIE_DLLP_NAK:     bld_dw0 = {8'h10, 12'h000, bld_seq};
            `PCIE_DLLP_FC:      bld_dw0 = {fck_hi, bld_fc_type, bld_fc_ded & flit_mode, bld_vc,
                                           bld_hdr_scale, bld_hdr_fc,
                                           bld_data_scale, bld_data_fc};
            `PCIE_DLLP_PM:      bld_dw0 = {5'b00100, bld_pm_type, 24'h000000};
            `PCIE_DLLP_FEATURE: bld_dw0 = {8'h02, bld_feat_ack, bld_feat_sup};
            `PCIE_DLLP_VENDOR:  bld_dw0 = {8'h30, bld_vendor};
            default:            bld_dw0 = {8'h31, bld_vendor};      // NOP
        endcase
    end

    pcie_dl_crc16 u_bld_crc (.dllp(bld_dw0), .crc_field(bld_crc));

    // =========================================================================
    // check / decode
    // =========================================================================
    wire [15:0] rx_crc_calc;
    pcie_dl_crc16 u_rx_crc (.dllp(rx_dw0), .crc_field(rx_crc_calc));

    wire [7:0] t       = rx_dw0[31:24];
    wire       crc_ok  = flit_mode || (rx_crc_calc == rx_crc);
    wire       t_ack   = !flit_mode && (t == 8'h00);
    wire       t_nak   = !flit_mode && (t == 8'h10);
    wire       t_nop2  =  flit_mode && (t == 8'h00);
    wire       t_lm    =  flit_mode && (t == 8'h28);
    wire       t_ofc   =  flit_mode && rx_opt && !rx_dw0[31];
    wire       t_feat  = (t == 8'h02);
    wire       t_pm    = (t == 8'h20) || (t == 8'h21) || (t == 8'h23) || (t == 8'h24);
    wire       t_vend  = (t == 8'h30);
    wire       t_nop   = (t == 8'h31);
    // FC: 0100 0vvv / 0101 / 0110 (InitFC1), 1100-1110 (InitFC2), 1000-1010 (UpdateFC)
    // xx = 11 (MR-IOV) is reserved; bit 3 = 1 is reserved in Non-Flit Mode and
    // means Dedicated credits in Flit Mode
    wire       t_fc    = (flit_mode || !t[3]) && (t[5:4] != 2'b11) &&
                         ((t[7:6] == 2'b01) || (t[7:6] == 2'b11) || (t[7:6] == 2'b10));

    always @(posedge clk) begin
        rx_bad_dllp <= 1'b0;
        rx_unsup    <= 1'b0;
        rx_ack      <= 1'b0;
        rx_nak      <= 1'b0;
        rx_fc       <= 1'b0;
        rx_pm       <= 1'b0;
        rx_feat     <= 1'b0;
        rx_vendor   <= 1'b0;
        rx_nop      <= 1'b0;
        rx_lm       <= 1'b0;
        rx_ofc      <= 1'b0;
        if (rst) begin
            rx_seq <= 12'd0;
        end else if (rx_valid) begin
            if (!crc_ok) begin
                rx_bad_dllp <= 1'b1;
            end else begin
                // fields (harmless when not used)
                rx_seq         <= rx_dw0[11:0];
                rx_fc_kind     <= (t[7:6] == 2'b01) ? `PCIE_FCK_INIT1 :
                                  (t[7:6] == 2'b11) ? `PCIE_FCK_INIT2 : `PCIE_FCK_UPDATE;
                rx_fc_type     <= t[5:4];
                rx_fc_vc       <= t_ofc ? rx_dw0[30:28] : t[2:0];
                rx_fc_ded      <= flit_mode && t[3];
                rx_ofc_nph     <= rx_dw0[27:20];
                rx_hdr_scale   <= rx_dw0[23:22];
                rx_hdr_fc      <= t_ofc ? rx_dw0[19:12] : rx_dw0[21:14];
                rx_data_scale  <= rx_dw0[13:12];
                rx_data_fc     <= rx_dw0[11:0];
                rx_pm_type     <= t[2:0];
                rx_feat_ack    <= rx_dw0[23];
                rx_feat_sup    <= rx_dw0[22:0];
                rx_vendor_data <= rx_dw0[23:0];

                if      (rx_opt) begin
                    if (t_ofc)   rx_ofc    <= 1'b1;
                    else         rx_unsup  <= 1'b1;       // Flit_Marker (not implemented)
                end
                else if (t_ack)  rx_ack    <= 1'b1;
                else if (t_nak)  rx_nak    <= 1'b1;
                else if (t_fc)   rx_fc     <= 1'b1;
                else if (t_pm)   rx_pm     <= 1'b1;
                else if (t_feat) rx_feat   <= 1'b1;
                else if (t_vend) rx_vendor <= 1'b1;
                else if (t_nop || t_nop2) rx_nop <= 1'b1;
                else if (t_lm)   rx_lm     <= 1'b1;
                else             rx_unsup  <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
