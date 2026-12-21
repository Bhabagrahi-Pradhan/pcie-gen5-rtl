// =============================================================================
// pcie_fl_retry.v - Gen6 Flit Mode retry: sequence numbers, Ack/Nak, replay
//                   (plan step G8)
//
// What it does (PCIe Base Spec 6.1, 4.2.3.4.2.1 and subsections; 6.1 clarifies
// the 6.0 Ack / Nak / Discard rules, see the notes at the acknak block):
//   Phases
//   * IDLE Flit Handshake (4.2.3.4.2.1.1): entered when the LTSSM enters
//     Configuration.Idle or Recovery.Idle (rising edge of phy_idle). The TX
//     sends IDLE Flits until L0 (idle_mode = !phy_l0); the RX discards every
//     flit until two consecutive valid IDLE Flits arrive (rx_idle_ok).
//   * Sequence Number Handshake (4.2.3.4.2.1.2): three Explicit Sequence
//     Number Flits, then one Ack / Nak Flit, repeated. The port goes to
//     Normal once it has sent 3 Ack Flits with a non-zero number after
//     receiving an Explicit flit with a non-zero number, and 9 Explicit
//     flits with a non-zero number. After 256 flits (512 at 64.0 GT/s) in
//     this phase, err_hs_timeout asks the LTSSM for Recovery.
//   * Normal Flit Exchange (4.2.3.4.2.1.3): Explicit flits only around
//     replays (and in the Nak Ignore case), in groups of 3; at least 3 Nak
//     Flits in a row.
//   Transmitter
//   * Replay Command / Sequence Number for each flit (dlp_cmd / dlp_seq, read
//     by pcie_fl_tx in the clock of fin): Explicit -> 00b with NEXT_TX for a
//     new Payload Flit, NEXT_TX - 1 for a NOP Flit, the stored number for a
//     replayed one; otherwise Nak (10b) if NAK_SCHEDULED, else Ack (01b),
//     with TX_ACKNAK_FLIT_SEQ_NUM.
//   * TX Retry Buffer: TLP bytes and number of every new Payload Flit,
//     purged by received Acks / Naks (4.2.3.4.2.1.4). MAX_UNACKNOWLEDGED_FLITS
//     = min(RB_D - 1, 511); when reached, nop_force makes the TX send NOP
//     Flits.
//   * Replay scheduling (4.2.3.4.2.1.6): rule 0 (REPLAY_TIMEOUT_FLIT_COUNT
//     >= TO_LIMIT, 1500 in the spec), rule 1 (Nak N with flit N+1 stored,
//     outside the Nak Ignore Window). Replay transmit (4.2.3.4.2.1.7): starts
//     on an Explicit flit with CONSECUTIVE_TX_EXPLICIT_SEQ_NUM_FLITS = 0;
//     FLIT_REPLAY_NUM +1 at 64.0 GT/s, +2 below; at the limit (111b / 110b)
//     the rollover rule logs err_rollover and asks for Recovery.
//   * No new TLPs while REPLAY_IN_PROGRESS (tlp_hold).
//   Receiver
//   * IMPLICIT_RX_FLIT_SEQ_NUM rules and the Ack / Nak / Discard algorithm of
//     4.2.3.4.2.1.5 (Nak Schedules 0, 1, 2, Ack Schedules 0, 1, 3, Flit
//     Discards 0, 1, 2), Nak withdrawal for NOP Flits. deliver goes to
//     pcie_fl_rx in the clock of the report: the flit's TLP bytes are passed
//     on exactly when NEXT_EXPECTED_RX_FLIT_SEQ_NUM moves past it.
//
// Simplifications / limits:
//   * Standard Nak only: the receiver never schedules a Selective Nak, so it
//     has no RX Retry Buffer (Nak Schedules 3 to 7, Ack Schedule 2 unused).
//     A received Selective Nak is handled as a Standard Nak (all
//     unacknowledged flits are replayed; the partner drops duplicates).
//   * The Nak Ignore Window is NIW_FLITS transmitted flits, not a time.
//   * dl_inactive (DL_Inactive) resets every counter and the buffer.
// =============================================================================
`default_nettype none

module pcie_fl_retry #(
    parameter integer RB_AW     = 4,        // TX Retry Buffer: 2^RB_AW flits
    parameter integer TO_LIMIT  = 1500,
    parameter integer NIW_FLITS = 16
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          dl_inactive,
    input  wire          phy_idle,          // LTSSM in Configuration.Idle / Recovery.Idle
    input  wire          phy_l0,            // LTSSM in L0
    input  wire          rate64,            // 64.0 GT/s

    // to / from pcie_fl_tx
    output wire          idle_mode,
    output wire          tlp_hold,
    output wire          nop_force,
    output wire [1:0]    dlp_cmd,
    output wire [9:0]    dlp_seq,
    output wire          rpl_sel,
    output wire [1887:0] rpl_bytes,
    input  wire          fin,
    input  wire [1:0]    fin_kind,
    input  wire [1887:0] fin_bytes,

    // from / to pcie_fl_rx
    input  wire          rpt_valid,
    input  wire          rpt_ok,
    input  wire          rpt_idle,
    input  wire [1:0]    rpt_usage,
    input  wire          rpt_prior,
    input  wire [1:0]    rpt_cmd,
    input  wire [9:0]    rpt_seq,
    output wire          deliver,

    // status and errors
    output reg           rx_idle_ok,        // two consecutive valid IDLE Flits
    output reg           normal,            // Normal Flit Exchange Phase
    output reg  [9:0]    next_tx,
    output reg  [9:0]    ackd,
    output reg  [9:0]    next_exp,
    output reg  [2:0]    replay_num,
    output reg           err_proto,         // Data Link Protocol Error
    output reg           err_timeout,       // Replay Timer Timeout
    output reg           err_rollover,      // REPLAY_NUM Rollover (-> Recovery)
    output reg           err_hs_timeout     // Seq. Number Handshake too long (-> Recovery)
);

    localparam integer RB_D = 1 << RB_AW;
    localparam [9:0]   MAXU = (RB_D - 1 > 511) ? 10'd511 : RB_D - 1;

    // sequence arithmetic: values 1..1023, 1023 is also "0" (mod 1023)
    function [9:0] inc;   input [9:0] a; inc = (a >= 10'd1023) ? 10'd1 : a + 10'd1; endfunction
    function [9:0] dec;   input [9:0] a; dec = (a <= 10'd1) ? 10'd1023 : a - 10'd1; endfunction
    function [9:0] msub;                     // (a - b) mod 1023
        input [9:0] a, b;
        reg [10:0] x, y, d;
        begin
            x = (a == 10'd1023) ? 11'd0 : {1'b0, a};
            y = (b == 10'd1023) ? 11'd0 : {1'b0, b};
            d = (x >= y) ? x - y : x + 11'd1023 - y;
            msub = d[9:0];
        end
    endfunction

    // ------------------------------------------------------------- state
    // transmitter
    reg  [1:0]   cons_exp;
    reg  [2:0]   cons_nak;
    reg          rsched, rprog;
    reg  [9:0]   tx_rpl;
    reg  [10:0]  tocnt;
    reg  [9:0]   nak_ign;
    reg  [5:0]   niw;
    reg  [3:0]   hs_exp;                    // Explicit flits sent, non-zero number (to 9)
    reg  [1:0]   hs_ack;                    // Ack flits sent after an Explicit was received
    reg          hs_rx_exp;
    reg  [9:0]   hs_cnt;                    // flits sent in the handshake phase
    // receiver
    reg  [9:0]   implicit, tx_acknak;
    reg          nie_rcvd, nak_sched, nak_wd, rx_disc;
    reg  [1:0]   idle_run;
    reg          phy_idle_q;

    // retry buffer
    reg  [1887:0] rb_mem [0:RB_D-1];
    reg  [9:0]    rb_seq [0:RB_D-1];
    reg  [RB_AW:0] rb_wp, rb_rp, rpl_ptr;
    wire [RB_AW:0] rb_cnt = rb_wp - rb_rp;

    // -------------------------------------------------- TX flit decision
    // "at least three Nak Flits in a row" is a Normal Flit Exchange rule (the
    // Sequence Number Handshake has no such condition), and 6.1 waives it once
    // NAK_SCHEDULED has been cleared (4.2.3.4.2.1.3)
    wire nak_ok   = !normal || !nak_sched || (cons_nak == 3'd0) || (cons_nak > 3'd2);
    wire expl     = normal ? ((rsched || rprog || cons_exp != 2'd0 || nak_ign != 10'd0) &&
                              cons_exp < 2'd3 && nak_ok)
                           : (cons_exp < 2'd3);
    wire rnum_ok  = rate64 ? (replay_num != 3'd7) : (replay_num < 3'd6);
    // first flit to replay: TX_REPLAY_FLIT_SEQ_NUM, or the oldest stored flit
    // when that one has been acknowledged meanwhile (TX_REPLAY cleared)
    wire [9:0]     rpl_off   = msub(tx_rpl, inc(ackd));
    wire [RB_AW:0] start_ptr = (tx_rpl == 10'd0 || rpl_off >= rb_cnt) ? rb_rp : rb_rp + rpl_off;
    wire rpl_start = rsched && !rprog && expl && cons_exp == 2'd0 && nak_ok && rnum_ok &&
                     (start_ptr != rb_wp);
    wire [RB_AW:0] cur_ptr = rprog ? rpl_ptr : start_ptr;

    assign idle_mode = !phy_l0;
    assign rpl_sel   = phy_l0 && (rprog || rpl_start);
    assign rpl_bytes = rb_mem[cur_ptr[RB_AW-1:0]];
    assign tlp_hold  = rprog || rsched;
    assign nop_force = (rb_cnt >= MAXU);
    assign dlp_cmd   = expl ? 2'b00 : nak_sched ? 2'b10 : 2'b01;
    assign dlp_seq   = !expl              ? tx_acknak :
                       (fin_kind == 2'd3) ? rb_seq[cur_ptr[RB_AW-1:0]] :
                       (fin_kind == 2'd2) ? next_tx : dec(next_tx);

    // ------------------------------------------------ RX flit evaluation
    wire r_val   = rpt_valid && !rx_disc;
    wire r_pay   = (rpt_usage == 2'b01);
    wire r_expl  = (rpt_cmd == 2'b00);
    // NON_IDLE_EXPLICIT_SEQ_NUM_FLIT_RCVD, updated before the rules are evaluated
    wire nie_now = nie_rcvd || (rpt_ok && !rpt_idle && r_expl && rpt_seq != 10'd0);
    // IMPLICIT_RX_FLIT_SEQ_NUM rules
    reg  [9:0] imp;
    always @(*) begin
        imp = implicit;
        if (!rpt_ok) begin
            if (nie_rcvd) imp = inc(implicit);
        end else if (rpt_idle) begin
            imp = implicit;
        end else if (r_expl) begin
            if (rpt_seq != 10'd0) imp = rpt_seq;
        end else if (!r_pay) begin
            if (nie_rcvd && nak_wd && !rpt_prior) imp = dec(implicit);
        end else if (nie_rcvd && (!nak_wd || rpt_prior)) begin
            imp = inc(implicit);
        end
    end
    wire bad_seq = (msub(next_exp, imp) > 10'd511);
    wire bad_nop = bad_seq || (imp == next_exp);
    wire dup     = (msub(tx_acknak, imp) < 10'd511);

    // Ack / Nak / Discard (4.2.3.4.2.1.5), Standard Nak only. Follows the 6.1
    // pseudo-code, which differs from 6.0 in three places:
    //  - until a non-IDLE Explicit flit is received, every flit is discarded
    //    as in the IDLE Flit Handshake Phase (no Nak scheduling at start-up);
    //  - Flit Discard 2 (valid Explicit flit with Sequence Number 0) applies in
    //    every phase;
    //  - with a Standard Nak scheduled, an Explicit NOP Flit carrying
    //    NEXT_EXPECTED - 1 clears NAK_SCHEDULED (the partner has nothing left
    //    to replay), otherwise the NOP is discarded.
    reg        n_nak_sched, n_nak_wd, dlv, perr;
    reg [9:0]  n_acknak, n_exp;
    always @(*) begin : acknak
        n_nak_sched = nak_sched;  n_nak_wd = nak_wd;  n_acknak = tx_acknak;
        n_exp = next_exp;  dlv = 1'b0;  perr = 1'b0;
        if (!nie_now) begin
            ;                                                          // IDLE-phase rules: discard
        end else if (!rpt_ok) begin
            if (nak_sched)   n_nak_wd = 1'b0;                          // Flit Discard 1
            else if (nak_wd) begin                                     // Nak Schedule 1
                n_nak_sched = 1'b1;  n_acknak = dec(next_exp);  n_nak_wd = 1'b0;
            end else         n_nak_wd = 1'b1;                          // Nak Schedule 0
        end else if (rpt_idle) begin
            n_nak_wd = 1'b0;                                           // IDLE Flit: ignore
        end else if (r_expl && rpt_seq == 10'd0) begin
            perr = 1'b1;  n_nak_wd = 1'b0;                             // Flit Discard 2
        end else if (nak_wd) begin
            n_nak_wd = 1'b0;
            if (rpt_prior) begin
                if (!r_pay) begin
                    n_nak_sched = 1'b1;  n_acknak = dec(next_exp);
                end else if (dup) begin
                    if (!nak_sched) begin n_nak_sched = 1'b1; n_acknak = dec(next_exp); end
                end else if (r_expl && imp == next_exp) begin          // Ack Schedule 1
                    n_nak_sched = 1'b0;  n_acknak = imp;  n_exp = inc(imp);  dlv = 1'b1;
                end else if (!nak_sched) begin                         // Nak Schedule 2
                    n_nak_sched = 1'b1;  n_acknak = dec(next_exp);
                end
            end else begin
                if (r_pay ? bad_seq : bad_nop) begin                   // Nak Schedule 2
                    n_nak_sched = 1'b1;  n_acknak = dec(next_exp);
                end else begin
                    if ((r_pay && dup) || !r_pay) n_acknak = dec(next_exp);
                    if (r_pay && next_exp == imp) begin                // Ack Schedule 3
                        n_acknak = next_exp;  n_exp = inc(next_exp);  dlv = 1'b1;
                    end
                end
            end
        end else if (!r_pay) begin
            if (nak_sched) begin
                if (r_expl && imp == dec(next_exp)) n_nak_sched = 1'b0;   // Nak cleared by NOP
            end else if (bad_nop) begin
                n_nak_sched = 1'b1;  n_acknak = dec(next_exp);         // Nak Schedule 2
            end
        end else if (nak_sched) begin                                  // standard_nak_procedure
            if (!dup && r_expl && imp == next_exp) begin               // Ack Schedule 1
                n_nak_sched = 1'b0;  n_acknak = imp;  n_exp = inc(imp);  dlv = 1'b1;
            end
        end else if (dup) begin
            ;                                                          // Flit Discard 0
        end else if (bad_seq) begin
            n_nak_sched = 1'b1;  n_acknak = dec(next_exp);             // Nak Schedule 2
        end else begin
            n_acknak = next_exp;  n_exp = inc(next_exp);  dlv = 1'b1;  // Ack Schedule 0
        end
    end

    assign deliver = r_val && dlv && r_pay;

    // received Ack / Nak (4.2.3.4.2.1.4)
    wire       an      = r_val && rpt_ok && !rpt_idle && !r_expl && rpt_seq != 10'd0;
    wire [9:0] an_k    = msub(rpt_seq, ackd);
    wire       an_bad  = (msub(dec(next_tx), rpt_seq) > MAXU) || (an_k > MAXU) || (an_k > rb_cnt);
    wire       an_ok   = an && !an_bad;
    wire       an_nak  = an_ok && rpt_cmd[1];

    // ----------------------------------------------------------- registers
    integer i;
    reg [RB_AW:0] t_rp, t_rptr;
    reg [9:0]     t_ign;
    reg           t_sched, t_prog;

    always @(posedge clk) begin
        if (fin && fin_kind == 2'd2)
            {rb_seq[rb_wp[RB_AW-1:0]], rb_mem[rb_wp[RB_AW-1:0]]} <= {next_tx, fin_bytes};
    end

    always @(posedge clk) begin
        if (rst || dl_inactive) begin
            next_tx <= 10'd1;  ackd <= 10'd1023;  tx_acknak <= 10'd1023;
            cons_exp <= 2'd0;  cons_nak <= 3'd0;  rsched <= 1'b0;  rprog <= 1'b0;
            tx_rpl <= 10'd0;   tocnt <= 11'd0;    nak_ign <= 10'd0; niw <= 6'd0;
            replay_num <= 3'd0;
            next_exp <= 10'd1; implicit <= 10'd0; nie_rcvd <= 1'b0;
            nak_sched <= 1'b0; nak_wd <= 1'b0;   rx_disc <= 1'b1;  idle_run <= 2'd0;
            rx_idle_ok <= 1'b0; normal <= 1'b0;
            hs_exp <= 4'd0;  hs_ack <= 2'd0;  hs_rx_exp <= 1'b0;  hs_cnt <= 10'd0;
            rb_wp <= 0;  rb_rp <= 0;  rpl_ptr <= 0;
            err_proto <= 1'b0;  err_timeout <= 1'b0;  err_rollover <= 1'b0;  err_hs_timeout <= 1'b0;
            phy_idle_q <= 1'b0;
        end else begin
            err_proto <= 1'b0;  err_timeout <= 1'b0;  err_rollover <= 1'b0;  err_hs_timeout <= 1'b0;
            phy_idle_q <= phy_idle;
            t_rp = rb_rp;  t_rptr = rpl_ptr;  t_ign = nak_ign;
            t_sched = rsched;  t_prog = rprog;

            // ---------------- transmitted flit
            if (fin && fin_kind != 2'd0) begin
                cons_exp <= expl ? ((cons_exp == 2'd3) ? 2'd3 : cons_exp + 2'd1) : 2'd0;
                cons_nak <= (!expl && nak_sched) ? ((cons_nak == 3'd7) ? 3'd7 : cons_nak + 3'd1) : 3'd0;
                if (fin_kind == 2'd2) begin
                    rb_wp   <= rb_wp + 1'b1;
                    next_tx <= inc(next_tx);
                end
                if (fin_kind == 2'd3) begin
                    if (rpl_start) begin
                        t_sched = 1'b0;
                        replay_num <= replay_num + (rate64 ? 3'd1 : 3'd2);
                    end
                    t_rptr = cur_ptr + 1'b1;
                    t_prog = (t_rptr != rb_wp);
                end
                if (rb_cnt != 0 && tocnt != 11'h7FF) tocnt <= tocnt + 11'd1;
                if (niw != 6'd0) niw <= niw - 6'd1;
                if (!normal) begin
                    hs_cnt <= hs_cnt + 10'd1;
                    if (expl && dlp_seq != 10'd0 && hs_exp != 4'd9) hs_exp <= hs_exp + 4'd1;
                    if (!expl && !nak_sched && dlp_seq != 10'd0 && hs_rx_exp && hs_ack != 2'd3)
                        hs_ack <= hs_ack + 2'd1;
                    if (hs_cnt >= (rate64 ? 10'd512 : 10'd256)) begin
                        err_hs_timeout <= 1'b1;  hs_cnt <= 10'd0;
                    end
                end
            end
            if (!normal && hs_exp == 4'd9 && hs_ack == 2'd3) normal <= 1'b1;

            // ---------------- replay rollover (Flit Replay Transmit Rule 2)
            if (t_sched && !t_prog && !rnum_ok && phy_l0) begin
                replay_num  <= replay_num + (rate64 ? 3'd1 : 3'd2);
                err_rollover <= 1'b1;
            end

            // ---------------- replay timeout (Replay Schedule Rule 0)
            if (tocnt >= TO_LIMIT && !t_sched && !t_prog) begin
                t_sched = 1'b1;  tx_rpl <= inc(ackd);
                cons_exp <= 2'd0;  cons_nak <= 3'd0;  tocnt <= 11'd0;
                err_timeout <= 1'b1;
            end

            // ---------------- received flit
            if (rpt_valid) begin
                if (rx_disc) begin
                    // IDLE Flit Handshake: discard, count valid IDLE Flits
                    idle_run <= (rpt_ok && rpt_idle) ? ((idle_run == 2'd2) ? 2'd2 : idle_run + 2'd1) : 2'd0;
                    if (rpt_ok && rpt_idle && idle_run == 2'd1) begin
                        rx_disc <= 1'b0;  rx_idle_ok <= 1'b1;
                    end
                end else begin
                    implicit  <= imp;
                    nak_sched <= n_nak_sched;  nak_wd <= n_nak_wd;
                    tx_acknak <= n_acknak;     next_exp <= n_exp;
                    if (perr) err_proto <= 1'b1;
                    if (rpt_ok && !rpt_idle && r_expl && rpt_seq != 10'd0) begin
                        nie_rcvd <= 1'b1;  hs_rx_exp <= 1'b1;
                    end
                    if (an && an_bad) err_proto <= 1'b1;
                    if (an_ok) begin
                        if (an_k != 10'd0) begin
                            t_rp = rb_rp + an_k;
                            ackd <= rpt_seq;  replay_num <= 3'd0;  tocnt <= 11'd0;
                        end
                        if (!rpt_cmd[1]) begin
                            t_ign = 10'd0;
                            if (msub(rpt_seq, tx_rpl) < MAXU) tx_rpl <= 10'd0;
                        end else begin
                            if (rpt_seq == dec(next_tx)) t_ign = rpt_seq;
                            else if (rpt_seq != nak_ign) t_ign = 10'd0;
                            // Replay Schedule Rule 1: flit N+1 is stored
                            if ((rb_wp - t_rp) != 0 && !t_sched && !t_prog &&
                                (t_ign != rpt_seq || niw == 6'd0)) begin
                                t_sched = 1'b1;  tx_rpl <= inc(rpt_seq);
                                t_ign = rpt_seq;  niw <= NIW_FLITS;
                            end
                        end
                    end
                end
            end
            // replay pointer never behind the oldest stored flit
            if ((rb_wp - t_rptr) > (rb_wp - t_rp)) t_rptr = t_rp;
            if (t_prog && t_rptr == rb_wp) t_prog = 1'b0;
            if (t_sched && t_rp == rb_wp && !(fin && fin_kind == 2'd2)) t_sched = 1'b0;   // nothing left to replay

            rb_rp <= t_rp;  rpl_ptr <= t_rptr;  nak_ign <= t_ign;
            rsched <= t_sched;  rprog <= t_prog;

            // ---------------- entry to the IDLE Flit Handshake Phase
            if (phy_idle && !phy_idle_q) begin
                rx_disc <= 1'b1;  idle_run <= 2'd0;  rx_idle_ok <= 1'b0;
                normal <= 1'b0;  nie_rcvd <= 1'b0;
                cons_exp <= 2'd0;  cons_nak <= 3'd0;
                hs_exp <= 4'd0;  hs_ack <= 2'd0;  hs_rx_exp <= 1'b0;  hs_cnt <= 10'd0;
            end
        end
    end

endmodule

`default_nettype wire
