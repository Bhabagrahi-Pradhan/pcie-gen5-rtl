// =============================================================================
// pcie_dl_tx.v - Data Link Layer transmit path: TLP sequence number + LCRC,
//                replay, and TLP / DLLP arbitration towards the PL
//
//   TL tl2dl_* ─► [ seq beat | TLP DWs | LCRC ] ─┬─► dl2pl_*  (to PL framing)
//   replay rp_* ───────────────────────────────────┤      ▲
//   Nak / Ack / InitFC / UpdateFC / Feature ─► [ DLLP + CRC16 ]
//                                     └─► copy of each TLP word to pcie_dl_replay
//
// What it does (spec 3.6.2, 3.5, "Recommended Priority of Scheduled
// Transmissions")
//   * at each packet boundary picks, in this order: Nak, Ack, InitFC set
//     (pcie_dl_fc), UpdateFC (lowest type first), replay, new TLP from the
//     TL, Data_Link_Feature DLLP. A packet is always finished once started.
//   * new TLP (only when tlp_en = 1, i.e. FC init done, and the replay block
//     says tlp_ok): beat 0 = {4'b0, NEXT_TRANSMIT_SEQ, 16'h0} with keep
//     1100b, then the TL DWs passed straight through (tl2dl_ready =
//     dl2pl_ready), then the LCRC (pcie_dl_crc32 over seq + TLP). Every
//     word also goes to the retry buffer.
//   * replay: the stored words are sent as they are (keep 1100b on the
//     first word of each TLP).
//   * DLLP: the request is granted (its *_sent / *_done pulse), the fields
//     are latched, then pcie_dl_dllp builds DW0 and CRC16, sent as two
//     beats: DW0 (keep 1111b) and {CRC16, 16'h0} (keep 1100b, last).
//   * nothing is sent while dl_inactive = 1.
//
// dl2pl beat format: data[31:24] is the first byte; keep[3] marks it valid.
// dl2pl_is_dllp selects SDP (DLLP) or STP (TLP) framing in the PL.
// TLP nullification is not used (the TL never asks for it).
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_dl_tx (
    input  wire        clk,
    input  wire        rst,
    input  wire        dl_inactive,
    input  wire        tlp_en,             // FC init done for VC0

    // ---- TL transmit stream ----
    input  wire        tl2dl_valid,
    input  wire [31:0] tl2dl_data,
    input  wire        tl2dl_last,
    output wire        tl2dl_ready,

    // ---- pcie_dl_replay ----
    input  wire [11:0] next_seq,
    input  wire        tlp_ok,
    output wire        wr_valid,
    output wire [31:0] wr_data,
    output wire        wr_last,
    input  wire        rp_req,
    output wire        rp_start,
    input  wire        rp_valid,
    input  wire [31:0] rp_data,
    input  wire        rp_last,
    input  wire        rp_first,
    output wire        rp_ready,
    input  wire        rp_active,

    // ---- Ack / Nak requests (from pcie_dl_rx) ----
    input  wire        nak_req,
    input  wire        ack_req,
    input  wire [11:0] ack_seq,            // AckNak_Seq_Num (NEXT_RCV_SEQ - 1)
    output reg         nak_sent,           // pulse
    output reg         ack_sent,           // pulse

    // ---- FC DLLPs (pcie_dl_fc) ----
    input  wire        init_tx_due,
    input  wire [1:0]  init_tx_kind,
    input  wire [1:0]  init_tx_type,
    output reg         init_tx_done,
    input  wire [2:0]  upd_due,
    output reg         upd_done,
    output reg  [1:0]  upd_done_type,
    output wire [1:0]  adv_sel,
    input  wire [1:0]  adv_hdr_scale,
    input  wire [7:0]  adv_hdr_fc,
    input  wire [1:0]  adv_data_scale,
    input  wire [11:0] adv_data_fc,

    // ---- Data_Link_Feature (pcie_dl_cmsm) ----
    input  wire        feat_tx_due,
    input  wire        feat_tx_ack,
    input  wire [22:0] feat_tx_sup,
    output reg         feat_tx_done,

    // ---- DLLP builder (pcie_dl_dllp) ----
    output wire [2:0]  bld_kind,
    output wire [11:0] bld_seq,
    output wire [1:0]  bld_fc_kind,
    output wire [1:0]  bld_fc_type,
    output wire [2:0]  bld_vc,
    output wire [1:0]  bld_hdr_scale,
    output wire [7:0]  bld_hdr_fc,
    output wire [1:0]  bld_data_scale,
    output wire [11:0] bld_data_fc,
    output wire [2:0]  bld_pm_type,
    output wire        bld_feat_ack,
    output wire [22:0] bld_feat_sup,
    output wire [23:0] bld_vendor,
    input  wire [31:0] bld_dw0,
    input  wire [15:0] bld_crc,

    // ---- to the Physical Layer ----
    output reg         dl2pl_valid,
    output reg  [31:0] dl2pl_data,
    output reg  [3:0]  dl2pl_keep,
    output reg         dl2pl_last,
    output reg         dl2pl_is_dllp,
    input  wire        dl2pl_ready
);

    localparam S_IDLE = 3'd0, S_DLATCH = 3'd1, S_DLLP0 = 3'd2, S_DLLP1 = 3'd3,
               S_SEQ  = 3'd4, S_TLP    = 3'd5, S_LCRC  = 3'd6, S_REPLAY = 3'd7;
    reg [2:0]  st;

    // latched DLLP fields
    reg [2:0]  d_kind;
    reg [11:0] d_seq;
    reg [1:0]  d_fck, d_fct;
    reg        d_fack;
    reg [22:0] d_fsup;
    reg [31:0] dllp_dw;
    reg [15:0] dllp_crc;

    assign bld_kind       = d_kind;
    assign bld_seq        = d_seq;
    assign bld_fc_kind    = d_fck;
    assign bld_fc_type    = d_fct;
    assign bld_vc         = 3'd0;
    assign bld_hdr_scale  = adv_hdr_scale;
    assign bld_hdr_fc     = adv_hdr_fc;
    assign bld_data_scale = adv_data_scale;
    assign bld_data_fc    = adv_data_fc;
    assign bld_pm_type    = 3'd0;
    assign bld_feat_ack   = d_fack;
    assign bld_feat_sup   = d_fsup;
    assign bld_vendor     = 24'd0;
    assign adv_sel        = d_fct;

    // lowest pending UpdateFC type
    wire [1:0] upd_type = upd_due[0] ? `PCIE_FC_P : upd_due[1] ? `PCIE_FC_NP : `PCIE_FC_CPL;

    // ---- arbitration (S_IDLE only) ----
    wire idle     = (st == S_IDLE) && !dl_inactive;
    wire g_nak    = idle && nak_req;
    wire g_ack    = idle && !nak_req && ack_req;
    wire g_init   = idle && !nak_req && !ack_req && init_tx_due;
    wire g_upd    = idle && !nak_req && !ack_req && !init_tx_due && (upd_due != 3'b000);
    wire hi_busy  = nak_req || ack_req || init_tx_due || (upd_due != 3'b000);
    wire g_replay = idle && !hi_busy && rp_req;
    wire g_tlp    = idle && !hi_busy && !rp_req && tlp_en && tlp_ok && tl2dl_valid;
    wire g_feat   = idle && !hi_busy && !rp_req && !g_tlp && feat_tx_due;

    assign rp_start = g_replay;

    // ---- LCRC over seq + TLP ----
    wire        xfer = dl2pl_valid && dl2pl_ready;
    wire [31:0] crc_field, crc_field_next;
    pcie_dl_crc32 u_lcrc (
        .clk(clk), .rst(rst),
        .in_valid(xfer && (st == S_SEQ || st == S_TLP)),
        .in_init(st == S_SEQ),
        .in_data(dl2pl_data),
        .in_nbytes((st == S_SEQ) ? 3'd2 : 3'd4),
        .crc_field(crc_field), .crc_field_next(crc_field_next)
    );

    // ---- retry buffer copy of new TLP words ----
    assign wr_valid = xfer && (st == S_SEQ || st == S_TLP || st == S_LCRC);
    assign wr_data  = dl2pl_data;
    assign wr_last  = (st == S_LCRC);

    assign tl2dl_ready = (st == S_TLP) && dl2pl_ready;
    assign rp_ready    = (st == S_REPLAY) && dl2pl_ready;

    // ---- output mux ----
    always @* begin
        dl2pl_valid   = 1'b0;
        dl2pl_data    = 32'd0;
        dl2pl_keep    = 4'b1111;
        dl2pl_last    = 1'b0;
        dl2pl_is_dllp = 1'b0;
        case (st)
        S_DLLP0:  begin dl2pl_valid = 1'b1; dl2pl_data = dllp_dw; dl2pl_is_dllp = 1'b1; end
        S_DLLP1:  begin dl2pl_valid = 1'b1; dl2pl_data = {dllp_crc, 16'h0000};
                        dl2pl_keep = 4'b1100; dl2pl_last = 1'b1; dl2pl_is_dllp = 1'b1; end
        S_SEQ:    begin dl2pl_valid = 1'b1; dl2pl_data = {4'b0000, next_seq, 16'h0000};
                        dl2pl_keep = 4'b1100; end
        S_TLP:    begin dl2pl_valid = tl2dl_valid; dl2pl_data = tl2dl_data; end
        S_LCRC:   begin dl2pl_valid = 1'b1; dl2pl_data = crc_field; dl2pl_last = 1'b1; end
        S_REPLAY: begin dl2pl_valid = rp_valid; dl2pl_data = rp_data; dl2pl_last = rp_last;
                        dl2pl_keep = rp_first ? 4'b1100 : 4'b1111; end
        default: ;
        endcase
        if (dl_inactive) dl2pl_valid = 1'b0;
    end

    always @(posedge clk) begin
        nak_sent      <= 1'b0;
        ack_sent      <= 1'b0;
        init_tx_done  <= 1'b0;
        upd_done      <= 1'b0;
        feat_tx_done  <= 1'b0;
        if (rst || dl_inactive) begin
            st       <= S_IDLE;
            d_kind   <= `PCIE_DLLP_NOP;
            d_seq    <= 12'd0;
            d_fck    <= 2'd0;
            d_fct    <= 2'd0;
            d_fack   <= 1'b0;
            d_fsup   <= 23'd0;
            dllp_dw  <= 32'd0;
            dllp_crc <= 16'd0;
            upd_done_type <= 2'd0;
        end else begin
            case (st)
            S_IDLE: begin
                if (g_nak) begin
                    d_kind <= `PCIE_DLLP_NAK; d_seq <= ack_seq; nak_sent <= 1'b1; st <= S_DLATCH;
                end else if (g_ack) begin
                    d_kind <= `PCIE_DLLP_ACK; d_seq <= ack_seq; ack_sent <= 1'b1; st <= S_DLATCH;
                end else if (g_init) begin
                    d_kind <= `PCIE_DLLP_FC; d_fck <= init_tx_kind; d_fct <= init_tx_type;
                    init_tx_done <= 1'b1; st <= S_DLATCH;
                end else if (g_upd) begin
                    d_kind <= `PCIE_DLLP_FC; d_fck <= `PCIE_FCK_UPDATE; d_fct <= upd_type;
                    upd_done <= 1'b1; upd_done_type <= upd_type; st <= S_DLATCH;
                end else if (g_replay) begin
                    st <= S_REPLAY;
                end else if (g_tlp) begin
                    st <= S_SEQ;
                end else if (g_feat) begin
                    d_kind <= `PCIE_DLLP_FEATURE; d_fack <= feat_tx_ack; d_fsup <= feat_tx_sup;
                    feat_tx_done <= 1'b1; st <= S_DLATCH;
                end
            end
            S_DLATCH: begin
                dllp_dw  <= bld_dw0;
                dllp_crc <= bld_crc;
                st       <= S_DLLP0;
            end
            S_DLLP0:  if (dl2pl_ready) st <= S_DLLP1;
            S_DLLP1:  if (dl2pl_ready) st <= S_IDLE;
            S_SEQ:    if (dl2pl_ready) st <= S_TLP;
            S_TLP:    if (xfer && tl2dl_last) st <= S_LCRC;
            S_LCRC:   if (dl2pl_ready) st <= S_IDLE;
            default:  if (!rp_active && !rp_valid) st <= S_IDLE;   // S_REPLAY
            endcase
        end
    end

endmodule
`default_nettype wire
