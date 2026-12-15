// =============================================================================
// pcie_pl_ltssm.v - Link Training and Status State Machine: Detect,
//                   Polling, Configuration, L0, L0s, L1, L2, Recovery with
//                   speed change, Disabled and Hot Reset
//
//   pcie_pl_rx os_* / rx_idle ─► [ per-lane TS counters ] ─┐
//                                                          ▼
//   dir_* (upper layers) ──────────────────────► [ state machine + timer ]
//                                                          │
//                       tx_mode / tx_os_req / TS fields ◄──┘ ─► pcie_pl_tx
//                       rate, scr_dis, link_up, ltssm_state
//
// What it does (spec 4.2.4.3, 4.2.6.1 to 4.2.6.9, 4.2.6.11)
//   * Port role from PORT_TYPE: `PCIE_PORT_RP is a Downstream Port (it
//     picks the Link number, numbers the Lanes, can be directed to
//     Disabled and Hot Reset); `PCIE_PORT_EP is an Upstream Port (it
//     follows: echoes the Link and Lane numbers, enters Disabled / Hot Reset
//     when it receives the Disable Link / Hot Reset bit).
//   * Received TS1/TS2: for every lane and every condition the state
//     machine needs (PAD numbers, matching numbers, Training Control bits,
//     ...) a counter of consecutive identical TS1/TS2 that meet it. A TS
//     that does not meet it, a TS that differs from the one before, a bad
//     TS or another ordered set (not SKP or EIEOS) clears it. All counters
//     clear on every state change, so "N consecutive" means "since entering
//     this state". Conditions use "on any lane" or "on all lanes".
//   * Transmitted ordered sets are counted with tx_os_ack: TS1 sent in the
//     state (1024 in Polling.Active, 16 in Disabled) and TS2 sent after the
//     first TS1 / TS2 was received ("16 TS2 sent after receiving one").
//   * Configuration.Idle / Recovery.Idle: Idle data is sent (8b/10b) or SDS
//     then Idle data (128b/130b); next state L0 after eight consecutive
//     Symbol Times of Idle data received (rx_sym / rx_idle) and 16 Idle
//     Symbol Times sent after receiving one (tx_idle_sym).
//   * L0 to Recovery on a received TS1/TS2, EIOS (no L0s yet), EIEOS or
//     Framing Error at 128b/130b, or when directed (Retrain Link; for a
//     Downstream Port also Disable and Hot Reset, which go L0 -> Recovery
//     -> Recovery.Idle -> Disabled / Hot Reset).
//   * Timeouts from a ms timer: MS_CYC clocks per ms at 2.5 GT/s, scaled
//     by the rate (one symbol per lane per clock, so the clock is faster at
//     higher rates: x2 at 5.0, x4 at 8.0, x8 at 16.0, x16 at 32.0 GT/s).
//   * LinkUp: 0 in Detect, Disabled and Hot Reset; 1 from Configuration.Idle.
//   * Speed change (part B): a directed speed change (dir_speed_change,
//     to the highest rate both ports advertise, capped by target_rate) goes
//     L0 -> Recovery.RcvrLock with the speed_change bit -> RcvrCfg ->
//     Recovery.Speed (EIOSQ, Electrical Idle, rate change, lfsr_init) ->
//     RcvrLock at the new rate -> RcvrCfg -> Recovery.Idle -> L0. The
//     partner follows when it receives eight TS1 with speed_change set.
//     The 24 ms / 48 ms fall-backs of 4.2.6.4 (back to 2.5 GT/s, or back
//     to the rate before Recovery) use changed_speed_recovery.
//   * EIEOS (4.2.4.3): at 5.0 GT/s and 128b/130b an EIEOSQ before the first
//     TS1 of Configuration.Linkwidth.Start and Recovery.RcvrLock and after
//     every 32 TS1/TS2; the count restarts on the first TS2 received in
//     Recovery.RcvrCfg (and Configuration.Complete at 128b/130b).
//   * Control SKP then SDS before the Data Stream at 16.0 GT/s and up.
//   * L0s (L0S_EN): Transmitter: dir_l0s -> EIOSQ, Electrical Idle; when
//     dir_l0s drops, N_FTS FTS (the partner's number; EIEOSQ first at
//     128b/130b), then one SKP (8b/10b) or EIEOSQ + SDS, back to L0.
//     Receiver: EIOS in L0 -> Rx_L0s; Electrical Idle exit -> Rx_L0s.FTS;
//     SKP (8b/10b) or SDS (128b/130b) on all lanes -> L0, or the N_FTS
//     timeout -> Recovery. ltssm_state shows L0S while either side is in
//     L0s.
//   * L1 / L2: when directed (dir_l1 / dir_l2, after the DL power
//     management handshake) the port sends EIOSQ, goes to Electrical Idle
//     and enters L1 / L2 once an EIOS was also received. L1 exits to
//     Recovery on Electrical Idle exit or when dir_l1 drops. L2 exits to
//     Detect: Upstream Port on Electrical Idle exit, Downstream Port when
//     dir_l2 drops.
//   * Disable Scrambling (8b/10b): sent when scr_dis_req; scrambling stops
//     when all lanes received it in two consecutive TS2 in
//     Configuration.Complete, or this port sent it.
//
// Simplifications / limits (later steps)
//   * Recovery.Equalization (step 7): a speed change is only to rates up to
//     5.0 GT/s until then (target_rate caps the advertised rates in
//     Recovery). The 128b/130b paths (SDS, Control SKP, EIEOS, Block
//     Alignment, idle_to_rlock_transitioned) are written here and are
//     exercised from step 7.
//   * Tx_L0s.FTS at 5.0 GT/s sends an EIEOS (14 EIE Symbols) before the
//     FTS instead of four to eight EIE Symbols.
//   * No L1 PM Substates, no L2.TransmitWake (Beacon), no Extended Synch,
//     no de-emphasis selection (analog, no PHY).
//   * Polling.Compliance and Loopback are deferred (D8): where the spec
//     goes to Polling.Compliance the LTSSM goes to Detect.
//   * The Link uses all NUM_LANES lanes: no width downsizing (a lane with
//     no receiver, or a partner with fewer lanes, sends the LTSSM back to
//     Detect), no Lane reversal (an Upstream Port that receives reversed
//     Lane numbers sends its own numbers back, as the spec allows), no
//     crosslink, no upconfigure.
//   * Training Control, Data Rate Identifier and N_FTS of received TS are
//     taken from Lane 0 (pcie_pl_rx gives these for Lane 0 only).
//   * Receiver Detect is the rx_detected input (no PHY): all lanes must
//     detect a receiver, otherwise back to Detect.Quiet.
//   * Lanenum.Accept has an implementation 2 ms timeout to Detect.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_ltssm #(
    parameter PORT_TYPE = `PCIE_PORT_EP,  // EP: Upstream Port, RP: Downstream Port
    parameter NUM_LANES = 1,
    parameter MAX_RATE  = `PCIE_RATE_32G, // highest rate advertised in TS1/TS2
    parameter N_FTS     = 8'd128,         // FTS this receiver needs (TS symbol 3)
    parameter LINK_NUM  = 8'd0,           // Link number sent by a Downstream Port
    parameter MS_CYC    = 250000,         // clocks per 1 ms at 2.5 GT/s
    parameter L0S_EN    = 1,              // Transmitter and Receiver L0s
    parameter TX_IDLE_MIN = 32            // clocks of Electrical Idle before looking for an exit
) (
    input  wire                     clk,
    input  wire                     rst,

    // ---- directives (upper layers / registers) ----
    input  wire                     dir_retrain,    // pulse: Retrain Link
    input  wire                     dir_disable,    // level: Link Disable (Downstream Port)
    input  wire                     dir_hot_reset,  // level: Hot Reset / Secondary Bus Reset (Downstream Port)
    input  wire                     scr_dis_req,    // level: send Disable Scrambling (8b/10b)
    input  wire [2:0]               target_rate,    // highest rate advertised in Recovery (Target Link Speed)
    input  wire                     dir_speed_change, // pulse: change speed (to target_rate or highest common)
    input  wire                     dir_l0s,        // level: Transmitter may enter L0s (ASPM, nothing to send)
    input  wire                     dir_l1,         // level: enter / stay in L1 (after the DL PM handshake)
    input  wire                     dir_l2,         // level: enter / stay in L2

    // ---- lane status (no PHY yet) ----
    input  wire [NUM_LANES-1:0]     rx_detected,    // Receiver Detect result
    input  wire [NUM_LANES-1:0]     rx_elec_idle,   // receiver sees Electrical Idle

    // ---- from pcie_pl_rx ----
    input  wire [NUM_LANES-1:0]     rx_os_valid,
    input  wire [3*NUM_LANES-1:0]   rx_os_kind,
    input  wire [NUM_LANES-1:0]     rx_os_ok,
    input  wire [8*NUM_LANES-1:0]   rx_os_link,
    input  wire [NUM_LANES-1:0]     rx_os_link_pad,
    input  wire [8*NUM_LANES-1:0]   rx_os_lane,
    input  wire [NUM_LANES-1:0]     rx_os_lane_pad,
    input  wire [7:0]               rx_os_n_fts,    // Lane 0
    input  wire [7:0]               rx_os_rate_id,  // Lane 0
    input  wire [7:0]               rx_os_train_ctl,// Lane 0
    input  wire                     rx_sym,
    input  wire                     rx_idle,
    input  wire                     rx_framing_err,
    output reg                      rx_realign,
    output wire                     rx_dsk_skp,     // pcie_pl_rx: deskew on SKP only (Rx_L0s.FTS)

    // ---- to / from pcie_pl_tx ----
    output reg  [1:0]               tx_mode,
    output reg                      tx_os_req,
    output reg  [2:0]               tx_os_kind,
    output reg                      tx_os_skp_ctl,
    output wire [7:0]               tx_link_num,
    output wire                     tx_link_pad,
    output wire [8*NUM_LANES-1:0]   tx_lane_num,
    output wire                     tx_lane_pad,
    output wire [7:0]               tx_n_fts,
    output wire [7:0]               tx_rate_id,
    output wire [7:0]               tx_train_ctl,
    output reg                      tx_skp_en,
    output wire                     tx_flush,
    input  wire                     tx_os_ack,
    input  wire                     tx_os_busy,
    input  wire                     tx_idle_sym,

    // ---- to pcie_pl_tx and pcie_pl_rx ----
    output reg  [2:0]               rate,
    output reg                      scr_dis,
    output wire [3*NUM_LANES-1:0]   lane_seed,
    output reg                      lfsr_init,

    // ---- status ----
    output reg                      link_up,
    output wire [5:0]               ltssm_state,
    output reg  [5:0]               link_width,
    output reg  [7:0]               partner_n_fts,
    output reg  [7:0]               partner_rate_id,
    output wire                     hot_reset,      // Hot Reset state (Upstream Port: reset above the PL)
    output wire                     link_disabled,  // Disabled, lanes in Electrical Idle
    output wire                     tx_in_l0s,
    output wire                     rx_in_l0s
);

    localparam N   = NUM_LANES;
    localparam DSP = (PORT_TYPE == `PCIE_PORT_RP);

    // ---- states ----
    localparam S_DQ   = `PCIE_LTSSM_DETECT_QUIET,  S_DA   = `PCIE_LTSSM_DETECT_ACT,
               S_PA   = `PCIE_LTSSM_POLL_ACT,      S_PC   = `PCIE_LTSSM_POLL_CFG,
               S_LWS  = `PCIE_LTSSM_CFG_LW_START,  S_LWA  = `PCIE_LTSSM_CFG_LW_ACC,
               S_LNW  = `PCIE_LTSSM_CFG_LN_WAIT,   S_LNA  = `PCIE_LTSSM_CFG_LN_ACC,
               S_CC   = `PCIE_LTSSM_CFG_COMPLETE,  S_CI   = `PCIE_LTSSM_CFG_IDLE,
               S_RL   = `PCIE_LTSSM_RCV_LOCK,      S_RC   = `PCIE_LTSSM_RCV_CFG,
               S_RI   = `PCIE_LTSSM_RCV_IDLE,      S_L0   = `PCIE_LTSSM_L0,
               S_DIS  = `PCIE_LTSSM_DISABLED,      S_HR   = `PCIE_LTSSM_HOT_RESET,
               S_RS   = `PCIE_LTSSM_RCV_SPEED,     S_L1   = `PCIE_LTSSM_L1,
               S_L2   = `PCIE_LTSSM_L2;

    // ---- received TS conditions (one counter per lane each) ----
    localparam C_POLL  = 0,   // TS1 PAD/PAD (Compliance Receive 0 or Loopback 1) or TS2 PAD/PAD
               C_TS2P  = 1,   // TS2 PAD/PAD
               C_LNK   = 2,   // TS1 Link non-PAD, Lane PAD (DSP: Link = LINK_NUM)
               C_LL1   = 3,   // TS1 Link and Lane non-PAD
               C_TX1   = 4,   // TS1 Link and Lane = transmitted
               C_TX2   = 5,   // TS2 Link and Lane = transmitted, speed_change 0
               C_TXA   = 6,   // TS1 or TS2 Link and Lane = transmitted, speed_change = directed_speed_change
               C_MIS1  = 7,   // TS1 Link or Lane not = transmitted, speed_change 0
               C_PAD1  = 8,   // TS1 PAD/PAD
               C_LPAD1 = 9,   // TS1 Lane PAD
               C_HR    = 10,  // TS1 Hot Reset bit
               C_DIS   = 11,  // TS1 Disable Link bit
               C_CHG   = 12,  // TS1 Link non-PAD, Lane not as on entry to Lanenum.Wait
               C_TS2   = 13,  // TS2
               C_SCR   = 14,  // TS2 Disable Scrambling bit
               C_HRC   = 15,  // TS1 Hot Reset bit, Link and Lane = transmitted
               C_SC1   = 16,  // TS1 speed_change 1
               C_SC2   = 17,  // TS2 speed_change 1
               C_SCM   = 18;  // TS1 or TS2 Link and Lane = transmitted, speed_change 1
    localparam NC = 19;

    reg  [5:0]  st;
    reg         dsc;                          // directed_speed_change

    // transmitted Link / Lane numbers
    reg  [7:0]  link_sel;
    reg         link_on, lanes_on;

    // ---------------------------------------------------------------------
    // received TS decode per lane
    // ---------------------------------------------------------------------
    wire [7:0] tctl = rx_os_train_ctl;
    wire [7:0] rid  = rx_os_rate_id;

    reg  [8:0]  ent_lane  [0:N-1];            // {pad, num} at entry to Lanenum.Wait
    reg  [8:0]  last_lane [0:N-1];
    reg  [7:0]  last_link [0:N-1];
    reg  [34:0] prev_ts   [0:N-1];            // previous TS on the lane

    wire [N-1:0]    v_ts, v_other;
    wire [NC*N-1:0] m;                        // condition met, [c*N + l]
    wire [N-1:0]    same;
    wire [35*N-1:0] cur_ts;

    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_dec
            wire [2:0] k   = rx_os_kind[3*g +: 3];
            wire       ts1 = (k == `PCIE_OS_TS1);
            wire       ts2 = (k == `PCIE_OS_TS2);
            wire       lp  = rx_os_link_pad[g];
            wire       np  = rx_os_lane_pad[g];
            wire [7:0] lk  = rx_os_link[8*g +: 8];
            wire [7:0] ln  = rx_os_lane[8*g +: 8];
            wire       mtx = !lp && !np && link_on && lanes_on && lk == link_sel && ln == g;
            assign v_ts[g]    = rx_os_valid[g] && rx_os_ok[g] && (ts1 || ts2);
            assign v_other[g] = rx_os_valid[g] && !(rx_os_ok[g] && (ts1 || ts2 ||
                                k == `PCIE_OS_SKP || k == `PCIE_OS_EIEOS));
            assign cur_ts[35*g +: 35] = {ts2, lp, lk, np, ln, rid, tctl};
            assign same[g] = (cur_ts[35*g +: 35] == prev_ts[g]);
            assign m[C_POLL *N+g] = lp && np && (ts2 || (!tctl[4] || tctl[2]));
            assign m[C_TS2P *N+g] = ts2 && lp && np;
            assign m[C_LNK  *N+g] = ts1 && !lp && np && (!DSP || lk == LINK_NUM);
            assign m[C_LL1  *N+g] = ts1 && !lp && !np;
            assign m[C_TX1  *N+g] = ts1 && mtx;
            assign m[C_TX2  *N+g] = ts2 && mtx && !rid[7];
            assign m[C_TXA  *N+g] = mtx && (rid[7] == dsc);
            assign m[C_MIS1 *N+g] = ts1 && !mtx && !rid[7];
            assign m[C_PAD1 *N+g] = ts1 && lp && np;
            assign m[C_LPAD1*N+g] = ts1 && np;
            assign m[C_HR   *N+g] = ts1 && tctl[0];
            assign m[C_DIS  *N+g] = ts1 && tctl[1];
            assign m[C_CHG  *N+g] = ts1 && !lp && ({np, ln} != ent_lane[g]);
            assign m[C_TS2  *N+g] = ts2;
            assign m[C_SCR  *N+g] = ts2 && tctl[3];
            assign m[C_HRC  *N+g] = ts1 && tctl[0] && mtx;
            assign m[C_SC1  *N+g] = ts1 && rid[7];
            assign m[C_SC2  *N+g] = ts2 && rid[7];
            assign m[C_SCM  *N+g] = mtx && rid[7];
        end
    endgenerate

    // consecutive counters, [c*N + l]
    reg  [3:0] cnt [0:NC*N-1];

    // any lane / all lanes at 2 and 8
    reg  [NC-1:0] any1, any2, all2, any8, all8;
    integer c, l;
    always @(*) begin
        for (c = 0; c < NC; c = c + 1) begin
            any1[c] = 1'b0; any2[c] = 1'b0; any8[c] = 1'b0;
            all2[c] = 1'b1; all8[c] = 1'b1;
            for (l = 0; l < N; l = l + 1) begin
                if (cnt[c*N+l] >= 4'd1) any1[c] = 1'b1;
                if (cnt[c*N+l] >= 4'd2) any2[c] = 1'b1; else all2[c] = 1'b0;
                if (cnt[c*N+l] >= 4'd8) any8[c] = 1'b1; else all8[c] = 1'b0;
            end
        end
    end

    // all lanes received the same Link number (Upstream Port)
    reg links_same;
    always @(*) begin
        links_same = 1'b1;
        for (l = 1; l < N; l = l + 1)
            if (last_link[l] != last_link[0]) links_same = 1'b0;
    end

    wire [N-1:0] rx_os_kind_ts2, rx_eios, rx_eieos, rx_skp, rx_sds;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_kind
            assign rx_os_kind_ts2[g] = (rx_os_kind[3*g +: 3] == `PCIE_OS_TS2);
            assign rx_eios[g]  = rx_os_valid[g] && rx_os_ok[g] && rx_os_kind[3*g +: 3] == `PCIE_OS_EIOS;
            assign rx_eieos[g] = rx_os_valid[g] && rx_os_ok[g] && rx_os_kind[3*g +: 3] == `PCIE_OS_EIEOS;
            assign rx_skp[g]   = rx_os_valid[g] && rx_os_ok[g] && rx_os_kind[3*g +: 3] == `PCIE_OS_SKP;
            assign rx_sds[g]   = rx_os_valid[g] && rx_os_ok[g] && rx_os_kind[3*g +: 3] == `PCIE_OS_SDS;
        end
    endgenerate

    wire any_ts1 = |(v_ts & ~rx_os_kind_ts2);
    wire any_ts2 = |(v_ts &  rx_os_kind_ts2);

    // ---------------------------------------------------------------------
    // timer: tus / tms = us / ms since entering the state (or tmr_clr)
    // ---------------------------------------------------------------------
    localparam US_CYC = (MS_CYC / 1000 > 0) ? MS_CYC / 1000 : 1;
    reg  [27:0] tcyc;
    reg  [9:0]  tus;
    reg  [5:0]  tms;
    reg         tmr_clr;
    reg  [7:0]  icnt;                         // clocks in the state (saturating)
    wire [27:0] us_lim = US_CYC << rate;      // rate code 0..4 = x1 .. x16
    wire        b128   = (rate >= `PCIE_RATE_8G);
    wire        b16    = (rate >= `PCIE_RATE_16G);
    wire [1:0]  eieosq = (rate == `PCIE_RATE_32G) ? 2'd2 : 2'd1;   // EIEOS per EIEOSQ
    wire [1:0]  eiosq  = (rate == `PCIE_RATE_5G)  ? 2'd2 : 2'd1;   // EIOS per EIOSQ

    // ---------------------------------------------------------------------
    // state variables
    // ---------------------------------------------------------------------
    reg  [10:0] ts1_sent;                     // TS1 sent in this state
    reg  [4:0]  ts2_aft2, ts2_aft1;           // TS2 sent after first TS2 / TS1 received
    reg  [7:0]  ts2sc_aft;                    // TS2 (speed_change) sent after first TS2 speed_change received
    reg         seen_ts2, seen_ts1, seen_ts2sc;
    reg         sc2_got;                      // RcvrCfg: eight TS2 with speed_change were received
    reg  [3:0]  idle_rx;                      // consecutive Idle Symbol Times received
    reg         seen_idle;
    reg  [4:0]  idle_tx;                      // Idle Symbol Times sent after seen_idle
    reg  [1:0]  sds_ph;                       // 0 Control SKP, 1 SDS, 2 Data Stream
    reg  [N-1:0] eix;                         // Electrical Idle exit seen (Polling)
    reg         got_match;                    // Recovery.RcvrLock: a matching TS seen
    reg         by_tmo;                       // Idle state entered by timeout
    reg  [7:0]  itr;                          // idle_to_rlock_transitioned
    reg         retrain_q, dsc_req;
    reg         q_min;                        // Detect.Quiet entered at a rate other than 2.5
    reg  [1:0]  dph;                          // Disabled: 0 TS1, 1 EIOSQ, 2 drain, 3 EI
    reg  [1:0]  eios_sent;
    reg         eios_rx;                      // EIOS received (Disabled / Recovery.RcvrCfg / Speed)
    reg         hr_ack;
    reg  [2:0]  kind_q;                       // os kind one clock back (os_ack refers to it)
    reg  [7:0]  last_rid;                     // last received Data Rate Identifier
    reg         p_gt2g5;                      // partner advertised > 2.5 GT/s since Detect
    // speed change
    reg         csr;                          // changed_speed_recovery
    reg         ssn;                          // successful_speed_negotiation
    reg  [2:0]  rate_l0;                      // rate when Recovery was entered from L0 / L1
    reg  [1:0]  sp;                           // Recovery.Speed: 0 EIOSQ, 1 drain, 2 wait rx EI, 3 wait
    // EIEOS
    reg  [5:0]  eie_cnt;                      // TS1/TS2 since the last EIEOS
    reg  [1:0]  eie_need;                     // EIEOS still to send now
    // L0s
    reg  [2:0]  tl0s;                         // 0 off, 1 EIOSQ, 2 drain, 3 idle min, 4 idle, 5 FTS, 6 exit
    reg  [7:0]  tl_cnt;
    reg  [7:0]  fts_cnt;
    reg  [1:0]  rl0s;                         // 0 off, 1 entry, 2 idle, 3 FTS
    reg  [15:0] rl_cnt;
    // L1 / L2 entry
    reg  [1:0]  pm_ph;                        // 0 off, 1 EIOSQ, 2 drain, 3 EI
    reg         pm_eios;

    // advertised data rates (bits 5:1 of the Data Rate Identifier)
    function [7:0] rates_upto;
        input [2:0] r;
        begin
            rates_upto = {2'b00, (r >= `PCIE_RATE_32G), (r >= `PCIE_RATE_16G),
                          (r >= `PCIE_RATE_8G), (r >= `PCIE_RATE_5G), 1'b1, 1'b0};
        end
    endfunction
    // highest rate in both identifiers
    function [2:0] common_rate;
        input [7:0] a; input [7:0] b;
        reg [7:0] x;
        begin
            x = a & b;
            if      (x[5]) common_rate = `PCIE_RATE_32G;
            else if (x[4]) common_rate = `PCIE_RATE_16G;
            else if (x[3]) common_rate = `PCIE_RATE_8G;
            else if (x[2]) common_rate = `PCIE_RATE_5G;
            else           common_rate = `PCIE_RATE_2G5;
        end
    endfunction

    wire [2:0] cap_rate  = (target_rate < MAX_RATE) ? target_rate : MAX_RATE;
    wire [7:0] adv_all   = rates_upto(MAX_RATE);
    wire [7:0] adv_rcv   = rates_upto(cap_rate);
    wire       in_rcv    = (st == S_RL || st == S_RC || st == S_RI || st == S_RS ||
                            st == S_L0 || st == S_L1 || st == S_L2);
    wire [7:0] adv_rates = in_rcv ? adv_rcv : adv_all;

    // N_FTS timeout of Rx_L0s.FTS (4.2.6.6.1.3), in clocks (one symbol per clock)
    wire [15:0] rl_lim = b128 ? 16'd24 * (N_FTS + 17 + N_FTS / 32) : 16'd6 * (N_FTS + 3);

    // ---------------------------------------------------------------------
    // transmit side (combinational from the state)
    // ---------------------------------------------------------------------
    assign tx_link_num  = link_sel;
    assign tx_link_pad  = !link_on;
    assign tx_lane_pad  = !lanes_on;
    assign tx_n_fts     = N_FTS;
    assign tx_rate_id   = {dsc && (st == S_RL || st == S_RC), adv_rates[6:0]};
    assign tx_train_ctl = {4'b0000, scr_dis_req && !b128, 1'b0,
                           (st == S_DIS), (st == S_HR)};
    assign tx_flush     = !link_up;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_lane
            assign tx_lane_num[8*g +: 8] = g;
            assign lane_seed[3*g +: 3]   = g;
        end
    endgenerate

    always @(*) begin
        tx_mode = `PCIE_TXM_OS; tx_os_req = 1'b0; tx_os_kind = `PCIE_OS_TS1;
        tx_skp_en = 1'b1; tx_os_skp_ctl = 1'b0;
        case (st)
        S_DQ, S_DA, S_L1, S_L2: begin tx_mode = `PCIE_TXM_EI; tx_skp_en = 1'b0; end
        S_PA, S_LWS, S_LWA, S_LNW, S_LNA, S_RL, S_HR: begin
            tx_os_req = 1'b1;
            if (eie_need != 2'd0) tx_os_kind = `PCIE_OS_EIEOS;
        end
        S_PC, S_CC, S_RC: begin
            tx_os_req = 1'b1;
            tx_os_kind = (eie_need != 2'd0) ? `PCIE_OS_EIEOS : `PCIE_OS_TS2;
        end
        S_CI, S_RI: begin
            if (!b128 || sds_ph == 2'd2) tx_mode = `PCIE_TXM_DATA;
            else if (sds_ph == 2'd0) begin
                tx_os_req = 1'b1; tx_os_kind = `PCIE_OS_SKP; tx_os_skp_ctl = 1'b1;
            end else begin
                tx_os_req = 1'b1; tx_os_kind = `PCIE_OS_SDS;
            end
        end
        S_L0: begin
            if (tl0s != 3'd0) begin
                case (tl0s)
                3'd1: begin tx_os_req = 1'b1; tx_os_kind = `PCIE_OS_EIOS; tx_skp_en = 1'b0; end
                3'd2: tx_skp_en = 1'b0;
                3'd3, 3'd4: begin tx_mode = `PCIE_TXM_EI; tx_skp_en = 1'b0; end
                3'd5: begin
                    tx_os_req = 1'b1; tx_skp_en = 1'b0;
                    tx_os_kind = (eie_need != 2'd0) ? `PCIE_OS_EIEOS : `PCIE_OS_FTS;
                end
                default: begin
                    tx_os_req = 1'b1; tx_skp_en = 1'b0;
                    if (!b128) tx_os_kind = `PCIE_OS_SKP;
                    else tx_os_kind = (eie_need != 2'd0) ? `PCIE_OS_EIEOS : `PCIE_OS_SDS;
                end
                endcase
            end else if (pm_ph != 2'd0) begin
                tx_skp_en = 1'b0;
                if (pm_ph == 2'd1) begin tx_os_req = 1'b1; tx_os_kind = `PCIE_OS_EIOS; end
                else if (pm_ph == 2'd3) tx_mode = `PCIE_TXM_EI;
            end else
                tx_mode = `PCIE_TXM_DATA;
        end
        S_RS: begin
            tx_skp_en = 1'b0;
            if (sp == 2'd0) begin tx_os_req = 1'b1; tx_os_kind = `PCIE_OS_EIOS; end
            else if (sp != 2'd1) tx_mode = `PCIE_TXM_EI;
        end
        S_DIS: begin
            case (dph)
            2'd0: tx_os_req = 1'b1;
            2'd1: begin tx_os_req = 1'b1; tx_os_kind = `PCIE_OS_EIOS; tx_skp_en = 1'b0; end
            2'd2: tx_skp_en = 1'b0;
            default: begin tx_mode = `PCIE_TXM_EI; tx_skp_en = 1'b0; end
            endcase
        end
        default: begin tx_mode = `PCIE_TXM_EI; tx_skp_en = 1'b0; end
        endcase
    end

    assign ltssm_state   = (st == S_L0 && (tl0s != 3'd0 || rl0s != 2'd0)) ? `PCIE_LTSSM_L0S : st;
    assign hot_reset     = (st == S_HR);
    assign link_disabled = (st == S_DIS) && (dph == 2'd3) && eios_rx;
    assign tx_in_l0s     = (st == S_L0) && (tl0s != 3'd0);
    assign rx_dsk_skp    = (st == S_L0) && (rl0s == 2'd3);
    assign rx_in_l0s     = (st == S_L0) && (rl0s != 2'd0);

    // TS1/TS2 count for EIEOS applies in this state (4.2.4.3)
    wire eie_state = b128 ? (st == S_PA || st == S_PC || st == S_LWS || st == S_LWA || st == S_LNW ||
                             st == S_LNA || st == S_CC || st == S_RL || st == S_RC || st == S_HR ||
                             st == S_DIS)
                          : (rate == `PCIE_RATE_5G) && (st == S_LWS || st == S_RL || st == S_RC);

    // ---------------------------------------------------------------------
    // state machine
    // ---------------------------------------------------------------------
    reg  [5:0] nst;
    reg  [2:0] nrate;
    integer i, j;

    task go;
        input [5:0] s;
        begin
            if (nst == st) nst = s;           // first rule that fires wins
        end
    endtask

    always @(posedge clk) begin
        rx_realign <= 1'b0;
        lfsr_init  <= 1'b0;
        if (rst) begin
            st <= S_DQ;
            rate <= `PCIE_RATE_2G5; scr_dis <= 1'b0; link_up <= 1'b0; link_width <= 6'd0;
            partner_n_fts <= 8'd0; partner_rate_id <= 8'd0;
            link_sel <= 8'd0; link_on <= 1'b0; lanes_on <= 1'b0;
            tcyc <= 28'd0; tus <= 10'd0; tms <= 6'd0; icnt <= 8'd0;
            ts1_sent <= 11'd0; ts2_aft2 <= 5'd0; ts2_aft1 <= 5'd0; ts2sc_aft <= 8'd0;
            seen_ts2 <= 1'b0; seen_ts1 <= 1'b0; seen_ts2sc <= 1'b0; sc2_got <= 1'b0;
            idle_rx <= 4'd0; seen_idle <= 1'b0; idle_tx <= 5'd0; sds_ph <= 2'd0;
            eix <= {N{1'b0}}; got_match <= 1'b0; by_tmo <= 1'b0; itr <= 8'd0;
            retrain_q <= 1'b0; dsc_req <= 1'b0; q_min <= 1'b0;
            dph <= 2'd0; eios_sent <= 2'd0; eios_rx <= 1'b0;
            hr_ack <= 1'b0; kind_q <= 3'd0; last_rid <= 8'd0; p_gt2g5 <= 1'b0;
            dsc <= 1'b0; csr <= 1'b0; ssn <= 1'b0; rate_l0 <= `PCIE_RATE_2G5; sp <= 2'd0;
            eie_cnt <= 6'd0; eie_need <= 2'd0;
            tl0s <= 3'd0; tl_cnt <= 8'd0; fts_cnt <= 8'd0; rl0s <= 2'd0; rl_cnt <= 16'd0;
            pm_ph <= 2'd0; pm_eios <= 1'b0;
            for (i = 0; i < NC*N; i = i + 1) cnt[i] <= 4'd0;
            for (i = 0; i < N; i = i + 1) begin
                ent_lane[i] <= 9'h100; last_lane[i] <= 9'h100; last_link[i] <= 8'd0;
                prev_ts[i] <= 35'd0;
            end
        end else begin
            kind_q <= tx_os_kind;
            tmr_clr = 1'b0;
            nst = st;
            if (dir_retrain) retrain_q <= 1'b1;
            if (dir_speed_change) dsc_req <= 1'b1;
            if (|rx_eios) eios_rx <= 1'b1;

            // ============================ transitions ============================
            case (st)
            S_DQ: begin
                if (tms >= 6'd12 || (|(~rx_elec_idle) && (!q_min || tms >= 6'd1)))
                    go(S_DA);
            end
            S_DA: begin
                if (&rx_detected) go(S_PA);
                else go(S_DQ);
            end
            S_PA: begin
                if (ts1_sent >= 11'd1024 && all8[C_POLL]) go(S_PC);
                else if (tms >= 6'd24) begin
                    if (any8[C_POLL] && &eix) go(S_PC);
                    else go(S_DQ);            // Polling.Compliance deferred (D8)
                end
            end
            S_PC: begin
                if (any8[C_TS2P] && ts2_aft2 >= 5'd16) go(S_LWS);
                else if (tms >= 6'd48) go(S_DQ);
            end
            S_LWS: begin
                if (DSP && dir_disable) go(S_DIS);
                else if (!DSP && any2[C_DIS]) go(S_DIS);
                else if (DSP && any2[C_LNK]) go(S_LWA);
                else if (!DSP && all2[C_LNK] && links_same) begin
                    link_sel <= last_link[0]; link_on <= 1'b1;
                    go(S_LWA);
                end else if (tms >= 6'd24) go(S_DQ);
            end
            S_LWA: begin
                if (DSP && all2[C_LNK]) begin lanes_on <= 1'b1; go(S_LNW); end
                else if (!DSP && all2[C_LL1] && links_same && last_link[0] == link_sel) begin
                    lanes_on <= 1'b1; go(S_LNW);
                end else if (all2[C_PAD1] || tms >= 6'd2) go(S_DQ);
            end
            S_LNW: begin
                if (DSP && (any2[C_CHG] || all2[C_TX1])) go(S_LNA);
                else if (!DSP && (any2[C_CHG] || any2[C_TS2])) go(S_LNA);
                else if (all2[C_PAD1] || tms >= 6'd2) go(S_DQ);
            end
            S_LNA: begin
                if (DSP && all2[C_TX1]) go(S_CC);
                else if (!DSP && all2[C_TX2]) go(S_CC);
                else if (!DSP && all2[C_LL1] && !all2[C_TX1]) go(S_LNW);
                else if (DSP && all2[C_LL1]) go(S_DQ);  // numbers do not match: no reversal
                else if (all2[C_PAD1] || tms >= 6'd2) go(S_DQ);
            end
            S_CC: begin
                if (all8[C_TX2] && ts2_aft2 >= 5'd16) begin
                    by_tmo <= 1'b0;
                    go(S_CI);
                end else if (tms >= 6'd2) begin
                    if (b128 && itr != 8'hFF) begin by_tmo <= 1'b1; go(S_CI); end
                    else go(S_DQ);
                end
                if (nst == S_CI) begin
                    partner_n_fts   <= rx_os_n_fts;
                    partner_rate_id <= last_rid;
                    if (last_rid[2]) p_gt2g5 <= 1'b1;
                    link_width      <= N;
                    scr_dis         <= !b128 && (all2[C_SCR] || scr_dis_req);
                end
            end
            S_CI, S_RI: begin
                if (st == S_RI && DSP && dir_disable) go(S_DIS);
                else if (st == S_RI && DSP && dir_hot_reset) go(S_HR);
                else if (st == S_RI && !DSP && any2[C_DIS]) go(S_DIS);
                else if (st == S_RI && !DSP && any2[C_HR]) go(S_HR);
                else if (st == S_RI && any2[C_LPAD1]) go(S_LWS);
                else if (idle_rx >= 4'd8 && idle_tx >= 5'd16 && !(b128 && by_tmo)) begin
                    if (b128) itr <= 8'd0;
                    go(S_L0);
                end else if (tms >= 6'd2) begin
                    if (itr != 8'hFF) begin
                        itr <= b128 ? itr + 8'd1 : 8'hFF;
                        go(S_RL);
                    end else go(S_DQ);
                end
            end
            S_L0: begin
                if (rl0s == 2'd0 && (|v_ts || (b128 && (|rx_eieos || rx_framing_err))))
                    go(S_RL);
                else if (retrain_q || (DSP && (dir_disable || dir_hot_reset)))
                    go(S_RL);
                else if (dsc_req && p_gt2g5 && cap_rate != rate && tl0s == 3'd0 && pm_ph == 2'd0) begin
                    dsc <= 1'b1;
                    go(S_RL);
                end else if (pm_ph == 2'd3 && pm_eios)
                    go(dir_l2 ? S_L2 : S_L1);
                else if (|rx_eios && !(dir_l1 || dir_l2) && (!L0S_EN || rl0s == 2'd3))
                    go(S_RL);                 // no L0s, or EIOS inside Rx_L0s
                else if (rl0s == 2'd3 && rl_cnt >= rl_lim)
                    go(S_RL);                 // N_FTS timeout
                if (nst == S_RL) begin rate_l0 <= rate; csr <= 1'b0; end
            end
            S_L1: begin
                if (icnt >= TX_IDLE_MIN && (|(~rx_elec_idle) || !dir_l1)) begin
                    rate_l0 <= rate; csr <= 1'b0;
                    go(S_RL);
                end
            end
            S_L2: begin
                if (icnt >= TX_IDLE_MIN) begin
                    if (!DSP && |(~rx_elec_idle)) go(S_DQ);
                    else if (DSP && !dir_l2) go(S_DQ);
                end
            end
            S_RL: begin
                if (any8[C_SC1]) dsc <= 1'b1;
                if (all8[C_TXA]) go(S_RC);
                else if (tms >= 6'd24) begin
                    if (any8[C_SCM] && (rate != `PCIE_RATE_2G5 || (adv_rcv[2] && last_rid[2]))) go(S_RC);
                    else if (!csr && rate != `PCIE_RATE_2G5) begin ssn <= 1'b0; go(S_RS); end
                    else if (csr) begin ssn <= 1'b0; go(S_RS); end
                    else if (got_match) begin dsc <= 1'b0; lanes_on <= 1'b0; link_on <= DSP; go(S_LWS); end
                    else go(S_DQ);
                end
            end
            S_RC: begin
                if ((any8[C_SC2] || sc2_got) && dsc && (rate != `PCIE_RATE_2G5 || (adv_rcv[2] && last_rid[2])) &&
                    ts2sc_aft >= (b128 ? 8'd128 : 8'd32)) begin
                    ssn <= 1'b1;
                    partner_rate_id <= last_rid;
                    go(S_RS);
                end else if (all8[C_TX2] && ts2_aft2 >= 5'd16) begin
                    by_tmo <= 1'b0;
                    partner_n_fts   <= rx_os_n_fts;
                    partner_rate_id <= last_rid;
                    if (last_rid[2]) p_gt2g5 <= 1'b1;
                    go(S_RI);
                end else if (any8[C_MIS1] && ts2_aft1 >= 5'd16) begin
                    dsc <= 1'b0; csr <= 1'b0;
                    lanes_on <= 1'b0; link_on <= DSP; go(S_LWS);
                end else if (eios_rx && !seen_ts2 && (csr || rate != `PCIE_RATE_2G5)) begin
                    ssn <= 1'b0; go(S_RS);
                end else if (tms >= 6'd48) begin
                    if (b128 && itr != 8'hFF) begin by_tmo <= 1'b1; go(S_RI); end
                    else go(S_DQ);
                end
            end
            S_RS: begin
                if (sp == 2'd3 && tus >= (ssn ? 10'd1 : 10'd6)) begin
                    rx_realign <= 1'b1;
                    go(S_RL);
                end else if (tms >= 6'd48) go(S_DQ);
            end
            S_HR: begin
                if (DSP) begin
                    if (hr_ack && !dir_hot_reset) go(S_DQ);
                    else if (!hr_ack && tms >= 6'd2) go(S_DQ);
                end else begin
                    // keep the 2 ms timer running only while Hot Reset TS1 keep coming
                    for (i = 0; i < N; i = i + 1)
                        if (v_ts[i] && m[C_HRC*N+i] && cnt[C_HRC*N+i] >= 4'd1) tmr_clr = 1'b1;
                    if (tms >= 6'd2) go(S_DQ);
                end
            end
            S_DIS: begin
                if (DSP) begin
                    if (dph == 2'd3 && !dir_disable) go(S_DQ);
                end else begin
                    if (dph == 2'd3 && eios_rx && |(~rx_elec_idle)) go(S_DQ);
                    else if (!eios_rx && tms >= 6'd2) go(S_DQ);
                end
            end
            default: go(S_DQ);
            endcase

            // Recovery.Speed: rate change once the receivers are in Electrical Idle
            if (st == S_RS && sp == 2'd2 && (eios_rx || &rx_elec_idle)) begin
                if (ssn) begin
                    nrate = common_rate(adv_rcv, partner_rate_id);
                    csr <= 1'b1;
                end else if (csr) begin
                    nrate = rate_l0;
                    csr <= 1'b0;
                end else
                    nrate = `PCIE_RATE_2G5;
                rate <= nrate;
                lfsr_init <= 1'b1;
                tmr_clr = 1'b1;
            end

            // ============================ state change ============================
            if (nst != st || tmr_clr) begin
                tcyc <= 28'd0; tus <= 10'd0;
                if (nst != st || tmr_clr) tms <= 6'd0;
            end else if (tcyc >= us_lim - 28'd1) begin
                tcyc <= 28'd0;
                if (tus == 10'd999) begin
                    tus <= 10'd0;
                    if (tms != 6'h3F) tms <= tms + 6'd1;
                end else tus <= tus + 10'd1;
            end else
                tcyc <= tcyc + 28'd1;

            if (nst != st) begin
                st <= nst;
                icnt <= 8'd0;
                ts1_sent <= 11'd0; ts2_aft2 <= 5'd0; ts2_aft1 <= 5'd0; ts2sc_aft <= 8'd0;
                seen_ts2 <= 1'b0; seen_ts1 <= 1'b0; seen_ts2sc <= 1'b0; sc2_got <= 1'b0;
                idle_rx <= 4'd0; seen_idle <= 1'b0; idle_tx <= 5'd0;
                sds_ph <= b16 ? 2'd0 : 2'd1;
                got_match <= 1'b0;
                tl0s <= 3'd0; rl0s <= 2'd0; pm_ph <= 2'd0; pm_eios <= 1'b0;
                for (i = 0; i < NC*N; i = i + 1) cnt[i] <= 4'd0;
                for (i = 0; i < N; i = i + 1) prev_ts[i] <= 35'h7FFFFFFFF;

                case (nst)
                S_DQ: begin
                    q_min <= (rate != `PCIE_RATE_2G5);
                    rate <= `PCIE_RATE_2G5;
                    link_up <= 1'b0; link_width <= 6'd0; scr_dis <= 1'b0;
                    link_on <= 1'b0; lanes_on <= 1'b0; link_sel <= 8'd0;
                    itr <= 8'd0; retrain_q <= 1'b0; dsc_req <= 1'b0; p_gt2g5 <= 1'b0;
                    dsc <= 1'b0; csr <= 1'b0; eie_need <= 2'd0; eie_cnt <= 6'd0;
                    rx_realign <= 1'b1;
                    if (rate != `PCIE_RATE_2G5) lfsr_init <= 1'b1;
                end
                S_PA: begin
                    eix <= {N{1'b0}};
                    rx_realign <= 1'b1;
                end
                S_LWS: begin
                    if (DSP) begin link_sel <= LINK_NUM; link_on <= 1'b1; end
                    if (st == S_PC) begin link_on <= DSP; lanes_on <= 1'b0; end
                    if (b128 || rate == `PCIE_RATE_5G) begin eie_need <= eieosq; eie_cnt <= 6'd0; end
                end
                S_LNW: for (i = 0; i < N; i = i + 1) ent_lane[i] <= last_lane[i];
                S_CI:  link_up <= 1'b1;
                S_RL: begin
                    retrain_q <= 1'b0; dsc_req <= 1'b0;
                    if (b128 || rate == `PCIE_RATE_5G) begin eie_need <= eieosq; eie_cnt <= 6'd0; end
                    if (st == S_L1) rx_realign <= 1'b1;
                end
                S_RC:  eios_rx <= 1'b0;
                S_RI:  begin dsc <= 1'b0; csr <= 1'b0; end
                S_RS:  begin sp <= 2'd0; eios_sent <= 2'd0; dsc <= 1'b0; end
                S_DIS: begin link_up <= 1'b0; dph <= 2'd0; eios_sent <= 2'd0; eios_rx <= 1'b0; end
                S_HR:  begin link_up <= 1'b0; hr_ack <= 1'b0; end
                default: ;
                endcase
            end else begin
                if (icnt != 8'hFF) icnt <= icnt + 8'd1;

                // ---- receive bookkeeping in the state ----
                for (i = 0; i < N; i = i + 1) begin
                    if (v_ts[i]) begin
                        prev_ts[i]   <= cur_ts[35*i +: 35];
                        last_lane[i] <= {rx_os_lane_pad[i], rx_os_lane[8*i +: 8]};
                        last_link[i] <= rx_os_link[8*i +: 8];
                        for (j = 0; j < NC; j = j + 1) begin
                            if (!m[j*N+i])               cnt[j*N+i] <= 4'd0;
                            else if (!same[i])           cnt[j*N+i] <= 4'd1;
                            else if (cnt[j*N+i] != 4'hF) cnt[j*N+i] <= cnt[j*N+i] + 4'd1;
                        end
                    end else if (v_other[i]) begin
                        prev_ts[i] <= 35'h7FFFFFFFF;
                        for (j = 0; j < NC; j = j + 1) cnt[j*N+i] <= 4'd0;
                    end
                end
                if (|v_ts) last_rid <= rid;
                if (|v_ts &&  any_ts2) begin
                    seen_ts2 <= 1'b1;
                    if (rid[7]) seen_ts2sc <= 1'b1;
                end
                if (|v_ts &&  any_ts1) seen_ts1 <= 1'b1;
                // the partner may already have left RcvrCfg (EIOS clears the counters):
                // eight received TS2 with speed_change stay received
                if (st == S_RC && any8[C_SC2]) sc2_got <= 1'b1;
                if (|(v_ts & m[C_TXA*N +: N])) got_match <= 1'b1;
                if (st == S_PA) eix <= eix | ~rx_elec_idle;

                // ---- transmit bookkeeping ----
                if (tx_os_ack) begin
                    if (kind_q == `PCIE_OS_TS1 && ts1_sent != 11'h7FF) ts1_sent <= ts1_sent + 11'd1;
                    if (kind_q == `PCIE_OS_TS2) begin
                        if (seen_ts2 && ts2_aft2 != 5'h1F) ts2_aft2 <= ts2_aft2 + 5'd1;
                        if (seen_ts1 && ts2_aft1 != 5'h1F) ts2_aft1 <= ts2_aft1 + 5'd1;
                        if (seen_ts2sc && dsc && ts2sc_aft != 8'hFF) ts2sc_aft <= ts2sc_aft + 8'd1;
                    end
                    if (kind_q == `PCIE_OS_EIEOS) begin
                        if (eie_need != 2'd0) eie_need <= eie_need - 2'd1;
                        eie_cnt <= 6'd0;
                        ts2sc_aft <= 8'd0;
                    end else if ((kind_q == `PCIE_OS_TS1 || kind_q == `PCIE_OS_TS2) && eie_state) begin
                        if (eie_cnt == 6'd31) begin eie_cnt <= 6'd0; eie_need <= eieosq; end
                        else eie_cnt <= eie_cnt + 6'd1;
                    end
                    if (kind_q == `PCIE_OS_SKP && (st == S_CI || st == S_RI) && sds_ph == 2'd0) sds_ph <= 2'd1;
                    if (kind_q == `PCIE_OS_SDS && (st == S_CI || st == S_RI)) sds_ph <= 2'd2;
                end

                // first TS2 received in RcvrCfg (and Configuration.Complete at 128b/130b)
                // restarts the EIEOS count (after the transmit count above, so it wins)
                if (|v_ts && any_ts2 && !seen_ts2 && (st == S_RC || (b128 && st == S_CC)))
                    eie_cnt <= 6'd0;

                // ---- Idle data (Configuration.Idle / Recovery.Idle) ----
                if (rx_sym) begin
                    if (rx_idle) begin
                        if (idle_rx != 4'hF) idle_rx <= idle_rx + 4'd1;
                        seen_idle <= 1'b1;
                    end else
                        idle_rx <= 4'd0;
                end
                if (seen_idle && tx_idle_sym && idle_tx != 5'h1F) idle_tx <= idle_tx + 5'd1;

                // ---- Hot Reset: Lane echo seen ----
                if (st == S_HR && any2[C_HRC]) begin
                    hr_ack <= 1'b1;
                    link_up <= 1'b0;
                end

                // ---- Disabled: 16 TS1, EIOSQ, drain, Electrical Idle ----
                if (st == S_DIS) begin
                    case (dph)
                    2'd0: if (ts1_sent >= 11'd16) dph <= 2'd1;
                    2'd1: if (tx_os_ack && kind_q == `PCIE_OS_EIOS) begin
                              eios_sent <= eios_sent + 2'd1;
                              if (eios_sent + 2'd1 >= eiosq) dph <= 2'd2;
                          end
                    2'd2: if (!tx_os_busy && !tx_os_ack) dph <= 2'd3;
                    default: ;
                    endcase
                end

                // ---- Recovery.Speed: EIOSQ, drain, Electrical Idle ----
                if (st == S_RS) begin
                    case (sp)
                    2'd0: if (tx_os_ack && kind_q == `PCIE_OS_EIOS) begin
                              eios_sent <= eios_sent + 2'd1;
                              if (eios_sent + 2'd1 >= eiosq) sp <= 2'd1;
                          end
                    2'd1: if (!tx_os_busy && !tx_os_ack) sp <= 2'd2;
                    2'd2: if (eios_rx || &rx_elec_idle) sp <= 2'd3;
                    default: ;
                    endcase
                end

                // ---- L0: Transmitter L0s ----
                if (st == S_L0) begin
                    case (tl0s)
                    3'd0: if (L0S_EN && dir_l0s && !dir_l1 && !dir_l2 && pm_ph == 2'd0 && !dsc_req) begin
                              tl0s <= 3'd1; eios_sent <= 2'd0;
                          end
                    3'd1: if (tx_os_ack && kind_q == `PCIE_OS_EIOS) begin
                              eios_sent <= eios_sent + 2'd1;
                              if (eios_sent + 2'd1 >= eiosq) tl0s <= 3'd2;
                          end
                    3'd2: if (!tx_os_busy && !tx_os_ack) begin tl0s <= 3'd3; tl_cnt <= 8'd0; end
                    3'd3: begin
                              tl_cnt <= tl_cnt + 8'd1;
                              if (tl_cnt >= TX_IDLE_MIN) tl0s <= 3'd4;
                          end
                    3'd4: if (!dir_l0s) begin
                              tl0s <= 3'd5; fts_cnt <= 8'd0;
                              // EIEOSQ before the FTS (128b/130b); at 5.0 GT/s an EIEOS gives the EIE Symbols
                              eie_need <= b128 ? eieosq : (rate == `PCIE_RATE_5G) ? 2'd1 : 2'd0;
                          end
                    3'd5: if (tx_os_ack && kind_q == `PCIE_OS_FTS) begin
                              fts_cnt <= fts_cnt + 8'd1;
                              if (fts_cnt + 8'd1 >= partner_n_fts) begin
                                  tl0s <= 3'd6;
                                  eie_need <= b128 ? eieosq : 2'd0;
                              end else if (b128 && fts_cnt[4:0] == 5'd31)
                                  eie_need <= eieosq;
                          end else if (partner_n_fts == 8'd0 && eie_need == 2'd0) begin
                              tl0s <= 3'd6;
                              eie_need <= b128 ? eieosq : 2'd0;
                          end
                    default: if (tx_os_ack && (kind_q == `PCIE_OS_SKP || kind_q == `PCIE_OS_SDS))
                                 tl0s <= 3'd0;
                    endcase

                    // ---- Receiver L0s ----
                    case (rl0s)
                    2'd0: if (L0S_EN && |rx_eios && !dir_l1 && !dir_l2) begin
                              rl0s <= 2'd1; rl_cnt <= 16'd0;
                          end
                    2'd1: begin
                              rl_cnt <= rl_cnt + 16'd1;
                              if (rl_cnt >= TX_IDLE_MIN) rl0s <= 2'd2;
                          end
                    2'd2: if (|(~rx_elec_idle)) begin
                              rl0s <= 2'd3; rl_cnt <= 16'd0; rx_realign <= 1'b1;
                          end
                    default: begin
                              if (rl_cnt != 16'hFFFF) rl_cnt <= rl_cnt + 16'd1;
                              if (b128 ? &rx_sds : &rx_skp) rl0s <= 2'd0;
                          end
                    endcase

                    // ---- L1 / L2 entry ----
                    if ((dir_l1 || dir_l2) && |rx_eios) pm_eios <= 1'b1;
                    case (pm_ph)
                    2'd0: if ((dir_l1 || dir_l2) && tl0s == 3'd0) begin
                              pm_ph <= 2'd1; eios_sent <= 2'd0;
                          end
                    2'd1: if (tx_os_ack && kind_q == `PCIE_OS_EIOS) begin
                              eios_sent <= eios_sent + 2'd1;
                              if (eios_sent + 2'd1 >= eiosq) pm_ph <= 2'd2;
                          end
                    2'd2: if (!tx_os_busy && !tx_os_ack) pm_ph <= 2'd3;
                    default: ;
                    endcase
                end
            end
        end
    end

endmodule

`default_nettype wire
