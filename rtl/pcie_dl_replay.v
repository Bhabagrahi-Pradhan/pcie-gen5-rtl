// =============================================================================
// pcie_dl_replay.v - Data Link Layer Retry Buffer, sequence numbers,
//                    Ack/Nak processing, REPLAY_TIMER and REPLAY_NUM
//
//   pcie_dl_tx ── wr_* (seq beat, TLP DWs, LCRC as sent) ──► [ retry RAM ]
//   pcie_dl_tx ◄─ rp_* (replay stream, oldest unacked first) ─┘
//   rx Ack/Nak ──► [ ACKD_SEQ / purge / REPLAY_NUM / REPLAY_TIMER ] ──► errors,
//                                                                      retrain
//
// What it does (spec 3.6.2.1, 3.6.2.2, Figure 3-18)
//   * NEXT_TRANSMIT_SEQ (next_seq) and ACKD_SEQ. tlp_ok = 0 while the Tx SEQ
//     Stall equation (3-1) holds, the buffer has less than MAX_TLP_DW + 2
//     free words, MAX_TLPS TLPs are outstanding, or a replay is pending or
//     running.
//   * every word of a sent TLP (seq beat, TLP DWs, LCRC) is written to the
//     RAM with its last flag; wr_last ends the TLP: its end pointer is kept
//     per sequence number and NEXT_TRANSMIT_SEQ increments.
//   * Ack/Nak (Figure 3-18): a sequence number that is neither an
//     unacknowledged TLP nor ACKD_SEQ gives dl_proto_err and is discarded.
//     A newer one purges the acknowledged TLPs, loads ACKD_SEQ and resets
//     REPLAY_NUM and REPLAY_TIMER. A Nak then starts a replay (a Nak
//     received while a replay runs only purges).
//   * replay on Nak or REPLAY_TIMER expiry (replay_timeout pulse, Replay
//     Timer Timeout error): REPLAY_NUM increments; on its roll-over from 11b
//     to 00b, replay_rollover (REPLAY_NUM Rollover error) and pl_retrain
//     pulse, and the replay waits until the Physical Layer has been through
//     Recovery (pl_timer_hold seen 1 and then 0). rp_req then asks
//     pcie_dl_tx for the link; rp_start (pulse, at a packet boundary)
//     starts the rp_* stream from the oldest unacknowledged TLP to the
//     newest.
//   * REPLAY_TIMER (REPLAY_LIMIT clocks): started at the end of a sent TLP
//     if not running; restarted at the end of the first replayed TLP and on
//     an Ack that acknowledges TLPs with more still outstanding; reset and
//     held on a Nak, on expiry and with nothing outstanding; held while
//     pl_timer_hold = 1 (Recovery / Configuration).
//   * dl_inactive clears everything (buffer discarded, NEXT_TRANSMIT_SEQ =
//     000h, ACKD_SEQ = FFFh, REPLAY_NUM = 00b).
//
// RAM: 2**RB_AW words of 33 bits {last, data}, one write and one registered
// read port (maps to a simple dual-port block RAM). Default 1024 words =
// 4 KB of TLP data.
// =============================================================================
`default_nettype none

module pcie_dl_replay #(
    parameter RB_AW        = 10,      // retry buffer depth 2**RB_AW DWs (4 KB)
    parameter MAX_TLP_DW   = 69,      // largest TLP from the TL (4 hdr + 64 data + ECRC)
    parameter TAB_AW       = 5,       // up to 2**TAB_AW outstanding TLPs
    parameter REPLAY_LIMIT = 6000     // REPLAY_TIMER limit in clocks (24000-31000 symbol times)
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        dl_inactive,
    input  wire        pl_timer_hold,       // LTSSM in Recovery / Configuration

    // ---- new TLP words as sent (from pcie_dl_tx) ----
    output wire [11:0] next_seq,            // NEXT_TRANSMIT_SEQ
    output wire        tlp_ok,              // a new TLP may be started
    input  wire        wr_valid,
    input  wire [31:0] wr_data,
    input  wire        wr_last,             // LCRC word: TLP complete

    // ---- replay stream (to pcie_dl_tx) ----
    output wire        rp_req,              // replay waiting for the link
    input  wire        rp_start,            // pulse: tx starts the replay now
    output reg         rp_valid,
    output reg  [31:0] rp_data,
    output reg         rp_last,             // last word of a TLP (LCRC)
    output wire        rp_first,            // first word of a TLP (seq beat)
    input  wire        rp_ready,
    output wire        rp_active,           // replay in progress

    // ---- received Ack / Nak (from pcie_dl_dllp) ----
    input  wire        rx_ack,
    input  wire        rx_nak,
    input  wire [11:0] rx_seq,

    // ---- status / errors ----
    output reg  [11:0] ackd_seq,            // ACKD_SEQ
    output reg  [1:0]  replay_num,          // REPLAY_NUM
    output reg         dl_proto_err,        // pulse: Data Link Protocol Error
    output reg         replay_timeout,      // pulse: Replay Timer Timeout
    output reg         replay_rollover,     // pulse: REPLAY_NUM Rollover
    output reg         pl_retrain,          // pulse: ask the PL to enter Recovery
    output wire        rb_empty             // no unacknowledged TLPs
);

    localparam DEPTH = (1 << RB_AW);
    localparam TABN  = (1 << TAB_AW);

    reg  [32:0]       ram [0:DEPTH-1];
    reg  [RB_AW-1:0]  end_tab [0:TABN-1];   // end pointer per seq[TAB_AW-1:0]

    reg  [11:0]       nts;                  // NEXT_TRANSMIT_SEQ
    reg  [RB_AW:0]    wr_ptr;               // one extra bit: full / empty
    reg  [RB_AW:0]    tail_ptr;             // oldest unacknowledged word
    reg  [RB_AW:0]    rd_ptr;               // replay read pointer
    reg               pend;                 // replay initiated, not started
    reg               wait_rtr;             // waiting for retraining
    reg               rtr_seen;             // pl_timer_hold seen during the wait
    reg               active;
    reg               first_done;           // first replayed TLP has ended
    reg               rp_first_r;
    reg               tmr_run;
    reg  [31:0]       tmr;
    reg               pend_q;

    assign next_seq  = nts;
    assign rp_active = active;
    assign rp_req    = pend && pend_q && !wait_rtr && !active;   // after REPLAY_NUM is updated
    assign rp_first  = rp_first_r;

    wire [11:0]      outstanding = nts - ackd_seq - 12'd1;     // unacked TLPs
    wire [RB_AW:0]   used        = wr_ptr - tail_ptr;
    wire [RB_AW:0]   free_w      = DEPTH - used;
    assign rb_empty = (outstanding == 12'd0);

    wire seq_stall = ((nts - ackd_seq) & 12'hFFF) >= 12'd2048;  // Equation 3-1
    assign tlp_ok  = !seq_stall && (free_w >= MAX_TLP_DW + 2) &&
                     (outstanding < TABN) && !pend && !active;

    // ---- Ack / Nak checks (Figure 3-18) ----
    wire        acknak   = rx_ack || rx_nak;
    wire [11:0] d_new    = (nts - 12'd1) - rx_seq;               // >= 0 if sent
    wire [11:0] d_old    = rx_seq - ackd_seq;
    wire        seq_bad  = (d_new > 12'd2048) || (d_old >= 12'd2048);
    wire        acks_some = !seq_bad && (rx_seq != ackd_seq);
    wire [RB_AW-1:0] new_tail = end_tab[rx_seq[TAB_AW-1:0]];
    wire        all_acked = acks_some && (rx_seq == nts - 12'd1);

    // replay read side
    wire        rd_more = active && (rd_ptr != wr_ptr);
    wire        rd_adv  = (!rp_valid || rp_ready) && rd_more;

    always @(posedge clk) begin
        if (wr_valid)
            ram[wr_ptr[RB_AW-1:0]] <= {wr_last, wr_data};
        if (rd_adv)
            {rp_last, rp_data} <= ram[rd_ptr[RB_AW-1:0]];
        if (wr_valid && wr_last)
            end_tab[nts[TAB_AW-1:0]] <= wr_ptr[RB_AW-1:0] + 1'b1;
    end

    always @(posedge clk) begin
        dl_proto_err    <= 1'b0;
        replay_timeout  <= 1'b0;
        replay_rollover <= 1'b0;
        pl_retrain      <= 1'b0;
        if (rst || dl_inactive) begin
            nts        <= 12'h000;
            ackd_seq   <= 12'hFFF;
            replay_num <= 2'b00;
            wr_ptr     <= {(RB_AW+1){1'b0}};
            tail_ptr   <= {(RB_AW+1){1'b0}};
            rd_ptr     <= {(RB_AW+1){1'b0}};
            pend       <= 1'b0;
            wait_rtr   <= 1'b0;
            rtr_seen   <= 1'b0;
            active     <= 1'b0;
            first_done <= 1'b0;
            rp_valid   <= 1'b0;
            rp_first_r <= 1'b0;
            tmr_run    <= 1'b0;
            tmr        <= 32'd0;
            pend_q     <= 1'b0;
        end else begin
            pend_q <= pend;
            // ---------------- new TLP words ----------------
            if (wr_valid) begin
                wr_ptr <= wr_ptr + 1'b1;
                if (wr_last) begin
                    nts <= nts + 12'd1;
                    if (!tmr_run) begin
                        tmr_run <= 1'b1;
                        tmr     <= 32'd0;
                    end
                end
            end

            // ---------------- REPLAY_TIMER ----------------
            if (tmr_run && !pl_timer_hold) begin
                if (tmr >= REPLAY_LIMIT - 1) begin
                    tmr_run        <= 1'b0;
                    tmr            <= 32'd0;
                    replay_timeout <= 1'b1;
                    pend           <= 1'b1;     // after a running replay, if any
                end else begin
                    tmr <= tmr + 32'd1;
                end
            end

            // ---------------- replay stream ----------------
            if (rp_start && rp_req) begin
                pend       <= 1'b0;
                active     <= 1'b1;
                first_done <= 1'b0;
                rd_ptr     <= tail_ptr;
                rp_valid   <= 1'b0;
                rp_first_r <= 1'b1;
            end else if (active) begin
                if (rp_valid && rp_ready) begin
                    rp_first_r <= rp_last;
                    if (rp_last && !first_done) begin
                        first_done <= 1'b1;
                        tmr_run    <= 1'b1;     // restart at end of first TLP
                        tmr        <= 32'd0;
                    end
                end
                if (rd_adv) begin
                    rd_ptr   <= rd_ptr + 1'b1;
                    rp_valid <= 1'b1;
                end else if (rp_ready) begin
                    rp_valid <= 1'b0;
                    if (!rd_more) active <= 1'b0;   // all words sent
                end
            end

            // ---------------- retraining wait ----------------
            if (wait_rtr) begin
                if (pl_timer_hold) rtr_seen <= 1'b1;
                else if (rtr_seen) begin
                    wait_rtr <= 1'b0;
                    rtr_seen <= 1'b0;
                end
            end

            // ---------------- Ack / Nak ----------------
            if (acknak) begin
                if (seq_bad) begin
                    dl_proto_err <= 1'b1;
                end else begin
                    if (acks_some) begin
                        ackd_seq   <= rx_seq;
                        tail_ptr   <= tail_ptr + {1'b0, new_tail - tail_ptr[RB_AW-1:0]};
                        replay_num <= 2'b00;
                        tmr        <= 32'd0;
                        if (all_acked) begin
                            tmr_run <= 1'b0;        // nothing outstanding
                            pend    <= 1'b0;
                        end
                    end
                    if (rx_nak && !active && !(acks_some && all_acked)) begin
                        tmr_run <= 1'b0;            // reset and hold
                        tmr     <= 32'd0;
                        if (!pend) pend <= 1'b1;
                    end
                end
            end

            // ---------------- replay initiation: REPLAY_NUM ----------------
            // counted on the clock after pend rises (so a Nak that also
            // acknowledges TLPs first resets REPLAY_NUM, then increments it)
            if (pend && !pend_q) begin
                if (replay_num == 2'b11) begin
                    replay_rollover <= 1'b1;
                    pl_retrain      <= 1'b1;
                    wait_rtr        <= 1'b1;
                    rtr_seen        <= 1'b0;
                end
                replay_num <= replay_num + 2'd1;
            end
        end
    end

endmodule
`default_nettype wire
