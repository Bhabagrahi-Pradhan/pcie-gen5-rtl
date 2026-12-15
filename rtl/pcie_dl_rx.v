// =============================================================================
// pcie_dl_rx.v - Data Link Layer receive path: TLP LCRC and sequence check,
//                store-and-forward to the TL, Ack/Nak scheduling, DLLP
//                hand-off to pcie_dl_dllp
//
//   pl2dl_* ─┬─ DLLP ─► rx_dllp_valid / rx_dw0 / rx_crc ─► pcie_dl_dllp
//            └─ TLP  ─► [ LCRC + NEXT_RCV_SEQ check ] ─► [ RX buffer ] ─► dl2tl_*
//                               └─► ack_req / nak_req / ack_seq ─► pcie_dl_tx
//
// What it does (spec 3.6.3.1, Figure 3-19)
//   * pl2dl beat format is the dl2pl one: a TLP is {4'b0, seq, 16'h0}, the
//     TLP DWs, then the LCRC; a DLLP is DW0 then {CRC16, 16'h0}. The PL
//     cannot be stalled; pl2dl_err (Receiver Error) or pl2dl_nullified may
//     be set on any beat of a packet.
//   * TLP checks in the order of Figure 3-19: Receiver Error -> discard and
//     Nak; nullified with LCRC = NOT(calculated) -> discard silently;
//     nullified otherwise or LCRC mismatch -> Bad TLP + Nak; sequence
//     number duplicate ((NEXT_RCV_SEQ - seq) mod 4096 <= 2048) -> discard,
//     Ack scheduled at once; out of sequence -> Bad TLP + Nak; expected ->
//     forwarded, NEXT_RCV_SEQ + 1, NAK_SCHEDULED cleared. A Nak is only
//     scheduled when NAK_SCHEDULED is clear; bad_tlp is reported only then
//     (recommended in 3.6.3.1). A packet shorter than seq + 1 DW + LCRC is
//     a Bad TLP.
//   * TLP words are written to the RX buffer while they arrive and are
//     committed (visible on dl2tl_*) only when the TLP passes; otherwise
//     the write pointer is rewound. If the buffer fills during a TLP, the
//     TLP is discarded with a Nak (rx_buf_full pulse); the link partner
//     replays it.
//   * Receiver Overflow (2.6.1.2): the type and credits of a good TLP go to
//     pcie_dl_fc (rx_cr_*, from Fmt/Type/Length of TLP DW0); when it reports
//     rx_overflow the TLP is acknowledged but dropped (rx_overflow_err).
//   * Ack: ack_req when TLPs were forwarded but not acknowledged and the
//     AckNak_LATENCY_TIMER reaches ACK_LIMIT clocks, NAK_SCHEDULED clear and
//     dl_up; or at once for a duplicate TLP. ack_seq = NEXT_RCV_SEQ - 1.
//     The timer restarts on each Ack or Nak sent and is held at 0 when all
//     TLPs are acknowledged.
//   * TLPs received while dl_up = 0 (DL_Feature, FC_INIT1) are discarded
//     without an Ack (3.2.1). Everything resets while dl_inactive = 1.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_dl_rx #(
    parameter RXB_AW    = 10,     // RX buffer 2**RXB_AW DWs (must hold one max TLP)
    parameter ACK_LIMIT = 256     // Ack latency limit in clocks (Tables 3-7 to 3-9)
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        dl_inactive,
    input  wire        dl_up,

    // ---- from the Physical Layer ----
    input  wire        pl2dl_valid,
    input  wire [31:0] pl2dl_data,
    input  wire [3:0]  pl2dl_keep,
    input  wire        pl2dl_last,
    input  wire        pl2dl_is_dllp,
    input  wire        pl2dl_err,          // Receiver Error during this packet
    input  wire        pl2dl_nullified,    // TLP ended with EDB

    // ---- DLLPs to pcie_dl_dllp ----
    output reg         rx_dllp_valid,
    output reg  [31:0] rx_dw0,
    output reg  [15:0] rx_crc,

    // ---- good TLPs to the TL ----
    output reg         dl2tl_valid,
    output reg  [31:0] dl2tl_data,
    output reg         dl2tl_last,
    input  wire        dl2tl_ready,

    // ---- FC (pcie_dl_fc) ----
    output wire        rx_tlp_seen,        // pulse: good TLP (FI2)
    output wire        rx_cr_valid,
    output wire [1:0]  rx_cr_type,
    output wire [8:0]  rx_cr_data,
    input  wire        rx_overflow,

    // ---- Ack / Nak requests (to pcie_dl_tx) ----
    output reg         ack_req,
    output reg         nak_req,
    output wire [11:0] ack_seq,
    input  wire        ack_sent,
    input  wire        nak_sent,

    // ---- status / errors ----
    output reg  [11:0] next_rcv_seq,       // NEXT_RCV_SEQ
    output reg         nak_scheduled,      // NAK_SCHEDULED
    output reg         bad_tlp,            // pulse: Bad TLP error
    output reg         rx_overflow_err,    // pulse: Receiver Overflow error
    output reg         rx_buf_full         // pulse: TLP dropped, RX buffer full
);

    localparam DEPTH = (1 << RXB_AW);

    // =========================================================================
    // packet assembly
    // =========================================================================
    reg         in_pkt;
    reg  [10:0] beats;            // beats received so far in this packet
    reg         p_err, p_null, p_full;
    reg  [11:0] p_seq;
    reg  [31:0] p_hdr0;           // TLP DW0
    reg         hold_v;
    reg  [31:0] hold_d;

    wire        beat0   = pl2dl_valid && !in_pkt;
    wire        tlp_in  = pl2dl_valid && !pl2dl_is_dllp;
    wire        err_now = p_err  || (pl2dl_valid && pl2dl_err);
    wire        nul_now = p_null || (pl2dl_valid && pl2dl_nullified);

    // LCRC over seq + TLP DWs (not the LCRC beat)
    wire [31:0] crc_field, crc_field_next;
    pcie_dl_crc32 u_lcrc (
        .clk(clk), .rst(rst),
        .in_valid(tlp_in && !pl2dl_last),
        .in_init(beat0),
        .in_data(pl2dl_data),
        .in_nbytes(beat0 ? 3'd2 : 3'd4),
        .crc_field(crc_field), .crc_field_next(crc_field_next)
    );

    // =========================================================================
    // RX buffer: write / commit / read pointers
    // =========================================================================
    reg  [32:0]       ram [0:DEPTH-1];
    reg  [RXB_AW:0]   wr_ptr, cm_ptr, rd_ptr;
    wire [RXB_AW:0]   used     = wr_ptr - rd_ptr;
    wire              buf_full = (used == DEPTH);
    // hold word written when the next TLP beat arrives (last flag on the LCRC beat)
    wire              hold_wr  = tlp_in && in_pkt && hold_v && !p_full && !buf_full;

    always @(posedge clk) begin
        if (hold_wr)
            ram[wr_ptr[RXB_AW-1:0]] <= {pl2dl_last, hold_d};
    end

    // =========================================================================
    // TLP decision at the LCRC beat
    // =========================================================================
    wire        t_end    = tlp_in && pl2dl_last;               // LCRC beat (or a 1-beat runt)
    wire        t_short  = (beats < 11'd2);              // seq + >= 1 DW + LCRC
    wire        crc_good = (pl2dl_data == crc_field);
    wire        crc_inv  = (pl2dl_data == ~crc_field);
    wire        seq_eq   = (p_seq == next_rcv_seq);
    wire        seq_dup  = (((next_rcv_seq - p_seq) & 12'hFFF) <= 12'd2048);
    wire        full_now = p_full || (hold_v && buf_full);

    wire d_err     = t_end && err_now;
    wire d_null_ok = t_end && !err_now && nul_now && crc_inv;
    wire d_bad     = t_end && !err_now && !d_null_ok && (nul_now || !crc_good || t_short);
    wire d_chk     = t_end && !err_now && !nul_now && crc_good && !t_short;  // DL integrity ok
    wire d_drop_up = d_chk && !dl_up;                                         // DL_Down: discard
    wire d_dup     = d_chk && dl_up && !seq_eq && seq_dup;
    wire d_oos     = d_chk && dl_up && !seq_eq && !seq_dup;
    wire d_good    = d_chk && dl_up && seq_eq;
    wire d_full    = d_good && full_now;
    wire d_accept  = d_good && !full_now;                // NEXT_RCV_SEQ moves

    // TLP type and credits for pcie_dl_fc (Fmt/Type, Length of DW0)
    wire [2:0] fmt  = p_hdr0[31:29];
    wire [4:0] typ  = p_hdr0[28:24];
    wire [9:0] len  = p_hdr0[9:0];
    wire       is_cpl = (typ == 5'b01010) || (typ == 5'b01011);
    wire       is_p   = (typ[4:3] == 2'b10) ||                       // Msg / MsgD
                        (typ == 5'b00000 && fmt[1]);                 // MWr
    wire [10:0] len_dw = (len == 10'd0) ? 11'd1024 : {1'b0, len};
    assign rx_cr_valid = d_accept;
    assign rx_cr_type  = is_cpl ? `PCIE_FC_CPL : is_p ? `PCIE_FC_P : `PCIE_FC_NP;
    assign rx_cr_data  = fmt[1] ? ((len_dw + 11'd3) >> 2) : 9'd0;
    wire   d_fwd       = d_accept && !rx_overflow;
    assign rx_tlp_seen = d_fwd;

    // =========================================================================
    // Ack / Nak scheduling
    // =========================================================================
    reg  [11:0] nrs_prev;          // NEXT_RCV_SEQ one clock ago
    reg  [11:0] acked_nrs;         // NEXT_RCV_SEQ covered by the last Ack/Nak sent
    reg  [15:0] lat_tmr;           // AckNak_LATENCY_TIMER
    wire        unacked = (next_rcv_seq != acked_nrs);
    assign ack_seq = next_rcv_seq - 12'd1;

    wire nak_new = (d_err || d_bad || d_oos || d_full) && !nak_scheduled;

    // =========================================================================
    // main sequential logic
    // =========================================================================
    always @(posedge clk) begin
        rx_dllp_valid   <= 1'b0;
        bad_tlp         <= 1'b0;
        rx_overflow_err <= 1'b0;
        rx_buf_full     <= 1'b0;
        if (rst || dl_inactive) begin
            in_pkt        <= 1'b0;
            beats         <= 11'd0;
            p_err         <= 1'b0;
            p_null        <= 1'b0;
            p_full        <= 1'b0;
            p_seq         <= 12'd0;
            p_hdr0        <= 32'd0;
            hold_v        <= 1'b0;
            hold_d        <= 32'd0;
            wr_ptr        <= {(RXB_AW+1){1'b0}};
            cm_ptr        <= {(RXB_AW+1){1'b0}};
            next_rcv_seq  <= 12'd0;
            nrs_prev      <= 12'd0;
            acked_nrs     <= 12'd0;
            nak_scheduled <= 1'b0;
            ack_req       <= 1'b0;
            nak_req       <= 1'b0;
            lat_tmr       <= 16'd0;
            rx_dw0        <= 32'd0;
            rx_crc        <= 16'd0;
        end else begin
            nrs_prev <= next_rcv_seq;

            // ---------------- packet assembly ----------------
            if (pl2dl_valid) begin
                if (pl2dl_last) begin
                    in_pkt <= 1'b0;
                    beats  <= 11'd0;
                    p_err  <= 1'b0;
                    p_null <= 1'b0;
                    p_full <= 1'b0;
                    hold_v <= 1'b0;
                end else begin
                    in_pkt <= 1'b1;
                    beats  <= beats + 11'd1;
                    p_err  <= err_now;
                    p_null <= nul_now;
                end
                if (pl2dl_is_dllp) begin
                    if (beat0) rx_dw0 <= pl2dl_data;
                    // a DLLP is exactly two beats with no Receiver Error
                    if (pl2dl_last && in_pkt && beats == 11'd1 && !err_now) begin
                        rx_dllp_valid <= 1'b1;
                        rx_crc        <= pl2dl_data[31:16];
                    end
                end else begin
                    if (beat0) begin
                        p_seq <= pl2dl_data[27:16];
                    end else if (!pl2dl_last) begin
                        if (beats == 11'd1) p_hdr0 <= pl2dl_data;
                        hold_d <= pl2dl_data;
                        hold_v <= 1'b1;
                        if (hold_v && buf_full) p_full <= 1'b1;
                    end
                    if (hold_wr) wr_ptr <= wr_ptr + 1'b1;
                end
            end

            // ---------------- TLP decision ----------------
            if (t_end) begin
                if (d_fwd)
                    cm_ptr <= wr_ptr + (hold_wr ? 1'b1 : 1'b0);      // commit
                else
                    wr_ptr <= cm_ptr;                                 // rewind
                if (d_accept) begin
                    next_rcv_seq  <= next_rcv_seq + 12'd1;
                    nak_scheduled <= 1'b0;
                end
                if (d_accept && rx_overflow) rx_overflow_err <= 1'b1;
                if (d_full) rx_buf_full <= 1'b1;
                if ((d_bad || d_oos || d_full) && !nak_scheduled) bad_tlp <= 1'b1;
            end

            // ---------------- Ack / Nak ----------------
            if (nak_sent || ack_sent) acked_nrs <= nrs_prev;
            if (nak_sent) nak_req <= 1'b0;
            if (ack_sent) ack_req <= 1'b0;
            if (nak_new) begin
                nak_scheduled <= 1'b1;
                nak_req       <= 1'b1;
                lat_tmr       <= 16'd0;
            end
            if (d_dup) begin
                ack_req <= 1'b1;                                     // Ack at once
                lat_tmr <= 16'd0;
            end
            if (!(nak_new || d_dup)) begin
                if (!unacked && !d_accept) begin
                    lat_tmr <= 16'd0;
                end else if (dl_up && !nak_scheduled && !ack_req) begin
                    if (lat_tmr >= ACK_LIMIT - 1) begin
                        ack_req <= 1'b1;
                        lat_tmr <= 16'd0;
                    end else begin
                        lat_tmr <= lat_tmr + 16'd1;
                    end
                end
            end
        end
    end

    // =========================================================================
    // committed words to the TL (registered read)
    // =========================================================================
    wire rd_more = (rd_ptr != cm_ptr);
    wire rd_adv  = (!dl2tl_valid || dl2tl_ready) && rd_more;
    always @(posedge clk) begin
        if (rst || dl_inactive) begin
            rd_ptr      <= {(RXB_AW+1){1'b0}};
            dl2tl_valid <= 1'b0;
            dl2tl_data  <= 32'd0;
            dl2tl_last  <= 1'b0;
        end else if (rd_adv) begin
            {dl2tl_last, dl2tl_data} <= ram[rd_ptr[RXB_AW-1:0]];
            dl2tl_valid <= 1'b1;
            rd_ptr      <= rd_ptr + 1'b1;
        end else if (dl2tl_ready) begin
            dl2tl_valid <= 1'b0;
        end
    end

endmodule
`default_nettype wire
