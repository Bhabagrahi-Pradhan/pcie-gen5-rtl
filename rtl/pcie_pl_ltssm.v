// =============================================================================
// pcie_pl_ltssm.v - Link Training and Status State Machine, part A:
//                   Detect, Polling, Configuration, L0, Recovery (no speed
//                   change), Disabled and Hot Reset
//
//   pcie_pl_rx os_* / rx_idle ─► [ per-lane TS counters ] ─┐
//                                                          ▼
//   dir_* (upper layers) ──────────────────────► [ state machine + timer ]
//                                                          │
//                       tx_mode / tx_os_req / TS fields ◄──┘ ─► pcie_pl_tx
//                       rate, scr_dis, link_up, ltssm_state
//
// What it does (spec 4.2.6.1 to 4.2.6.5, 4.2.6.9, 4.2.6.11)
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
//   * Disable Scrambling (8b/10b): sent when scr_dis_req; scrambling stops
//     when all lanes received it in two consecutive TS2 in
//     Configuration.Complete, or this port sent it.
//
// Simplifications / limits (later steps)
//   * Speed change, Recovery.Speed, Recovery.Equalization, L0s, L1, L2
//     (step 6/7): the rate stays 2.5 GT/s; the 128b/130b paths here (SDS,
//     idle_to_rlock_transitioned) are written but only used from step 6.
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
    parameter MS_CYC    = 250000          // clocks per 1 ms at 2.5 GT/s
) (
    input  wire                     clk,
    input  wire                     rst,

    // ---- directives (upper layers / registers) ----
    input  wire                     dir_retrain,    // pulse: Retrain Link
    input  wire                     dir_disable,    // level: Link Disable (Downstream Port)
    input  wire                     dir_hot_reset,  // level: Hot Reset / Secondary Bus Reset (Downstream Port)
    input  wire                     scr_dis_req,    // level: send Disable Scrambling (8b/10b)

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

    // ---- to / from pcie_pl_tx ----
    output reg  [1:0]               tx_mode,
    output reg                      tx_os_req,
    output reg  [2:0]               tx_os_kind,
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
    output wire                     lfsr_init,

    // ---- status ----
    output reg                      link_up,
    output wire [5:0]               ltssm_state,
    output reg  [5:0]               link_width,
    output reg  [7:0]               partner_n_fts,
    output reg  [7:0]               partner_rate_id,
    output wire                     hot_reset,      // Hot Reset state (Upstream Port: reset above the PL)
    output wire                     link_disabled   // Disabled, lanes in Electrical Idle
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
               S_DIS  = `PCIE_LTSSM_DISABLED,      S_HR   = `PCIE_LTSSM_HOT_RESET;

    // ---- received TS conditions (one counter per lane each) ----
    localparam C_POLL  = 0,   // TS1 PAD/PAD (Compliance Receive 0 or Loopback 1) or TS2 PAD/PAD
               C_TS2P  = 1,   // TS2 PAD/PAD
               C_LNK   = 2,   // TS1 Link non-PAD, Lane PAD (DSP: Link = LINK_NUM)
               C_LL1   = 3,   // TS1 Link and Lane non-PAD
               C_TX1   = 4,   // TS1 Link and Lane = transmitted
               C_TX2   = 5,   // TS2 Link and Lane = transmitted, speed_change 0
               C_TXA   = 6,   // TS1 or TS2 Link and Lane = transmitted, speed_change 0
               C_MIS1  = 7,   // TS1 Link or Lane not = transmitted, speed_change 0
               C_PAD1  = 8,   // TS1 PAD/PAD
               C_LPAD1 = 9,   // TS1 Lane PAD
               C_HR    = 10,  // TS1 Hot Reset bit
               C_DIS   = 11,  // TS1 Disable Link bit
               C_CHG   = 12,  // TS1 Link non-PAD, Lane not as on entry to Lanenum.Wait
               C_TS2   = 13,  // TS2
               C_SCR   = 14,  // TS2 Disable Scrambling bit
               C_HRC   = 15;  // TS1 Hot Reset bit, Link and Lane = transmitted
    localparam NC = 16;

    reg  [5:0]  st;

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
            assign m[C_TXA  *N+g] = mtx && !rid[7];
            assign m[C_MIS1 *N+g] = ts1 && !mtx && !rid[7];
            assign m[C_PAD1 *N+g] = ts1 && lp && np;
            assign m[C_LPAD1*N+g] = ts1 && np;
            assign m[C_HR   *N+g] = ts1 && tctl[0];
            assign m[C_DIS  *N+g] = ts1 && tctl[1];
            assign m[C_CHG  *N+g] = ts1 && !lp && ({np, ln} != ent_lane[g]);
            assign m[C_TS2  *N+g] = ts2;
            assign m[C_SCR  *N+g] = ts2 && tctl[3];
            assign m[C_HRC  *N+g] = ts1 && tctl[0] && mtx;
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

    wire [N-1:0] rx_os_kind_ts2, rx_eios, rx_eieos;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_kind
            assign rx_os_kind_ts2[g] = (rx_os_kind[3*g +: 3] == `PCIE_OS_TS2);
            assign rx_eios[g]  = rx_os_valid[g] && rx_os_ok[g] && rx_os_kind[3*g +: 3] == `PCIE_OS_EIOS;
            assign rx_eieos[g] = rx_os_valid[g] && rx_os_ok[g] && rx_os_kind[3*g +: 3] == `PCIE_OS_EIEOS;
        end
    endgenerate

    wire any_ts1 = |(v_ts & ~rx_os_kind_ts2);
    wire any_ts2 = |(v_ts &  rx_os_kind_ts2);

    // ---------------------------------------------------------------------
    // timer: tms = whole ms since entering the state (or tmr_clr)
    // ---------------------------------------------------------------------
    reg  [27:0] tcyc;
    reg  [5:0]  tms;
    reg         tmr_clr;
    wire [27:0] ms_lim = MS_CYC << rate;      // rate code 0..4 = x1 .. x16
    wire        b128   = (rate >= `PCIE_RATE_8G);

    // ---------------------------------------------------------------------
    // state variables
    // ---------------------------------------------------------------------
    reg  [10:0] ts1_sent;                     // TS1 sent in this state
    reg  [4:0]  ts2_aft2, ts2_aft1;           // TS2 sent after first TS2 / TS1 received
    reg         seen_ts2, seen_ts1;
    reg  [3:0]  idle_rx;                      // consecutive Idle Symbol Times received
    reg         seen_idle;
    reg  [4:0]  idle_tx;                      // Idle Symbol Times sent after seen_idle
    reg         sds_done;
    reg  [N-1:0] eix;                         // Electrical Idle exit seen (Polling)
    reg         got_match;                    // Recovery.RcvrLock: a matching TS seen
    reg         by_tmo;                       // Idle state entered by timeout
    reg  [7:0]  itr;                          // idle_to_rlock_transitioned
    reg         retrain_q;
    reg         q_min;                        // Detect.Quiet entered at a rate other than 2.5
    reg  [1:0]  dph;                          // Disabled: 0 TS1, 1 EIOSQ, 2 drain, 3 EI
    reg  [1:0]  eios_sent;
    reg         eios_rx;
    reg         hr_ack;
    reg  [2:0]  kind_q;                       // os kind one clock back (os_ack refers to it)

    wire [7:0] adv_rates;                     // Data Rate Identifier bits 5:1
    assign adv_rates = {2'b00,
                        (MAX_RATE >= `PCIE_RATE_32G), (MAX_RATE >= `PCIE_RATE_16G),
                        (MAX_RATE >= `PCIE_RATE_8G),  (MAX_RATE >= `PCIE_RATE_5G),
                        1'b1, 1'b0};

    // ---------------------------------------------------------------------
    // transmit side (combinational from the state)
    // ---------------------------------------------------------------------
    assign tx_link_num  = link_sel;
    assign tx_link_pad  = !link_on;
    assign tx_lane_pad  = !lanes_on;
    assign tx_n_fts     = N_FTS;
    assign tx_rate_id   = adv_rates;          // speed_change = 0 (step 6)
    assign tx_train_ctl = {4'b0000, scr_dis_req && !b128, 1'b0,
                           (st == S_DIS), (st == S_HR)};
    assign tx_flush     = !link_up;
    assign lfsr_init    = 1'b0;               // step 6 (rate change)
    generate
        for (g = 0; g < N; g = g + 1) begin : g_lane
            assign tx_lane_num[8*g +: 8] = g;
            assign lane_seed[3*g +: 3]   = g;
        end
    endgenerate

    always @(*) begin
        tx_mode = `PCIE_TXM_OS; tx_os_req = 1'b0; tx_os_kind = `PCIE_OS_TS1; tx_skp_en = 1'b1;
        case (st)
        S_DQ, S_DA: begin tx_mode = `PCIE_TXM_EI; tx_skp_en = 1'b0; end
        S_PA, S_LWS, S_LWA, S_LNW, S_LNA, S_RL, S_HR:
            tx_os_req = 1'b1;
        S_PC, S_CC, S_RC: begin tx_os_req = 1'b1; tx_os_kind = `PCIE_OS_TS2; end
        S_CI, S_RI: begin
            if (b128 && !sds_done) begin tx_os_req = 1'b1; tx_os_kind = `PCIE_OS_SDS; end
            else tx_mode = `PCIE_TXM_DATA;
        end
        S_L0: tx_mode = `PCIE_TXM_DATA;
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

    assign ltssm_state   = st;
    assign hot_reset     = (st == S_HR);
    assign link_disabled = (st == S_DIS) && (dph == 2'd3) && eios_rx;

    // ---------------------------------------------------------------------
    // state machine
    // ---------------------------------------------------------------------
    reg  [5:0] nst;
    integer i, j;

    task go;
        input [5:0] s;
        begin
            if (nst == st) nst = s;           // first rule that fires wins
        end
    endtask

    always @(posedge clk) begin
        rx_realign <= 1'b0;
        if (rst) begin
            st <= S_DQ;
            rate <= `PCIE_RATE_2G5; scr_dis <= 1'b0; link_up <= 1'b0; link_width <= 6'd0;
            partner_n_fts <= 8'd0; partner_rate_id <= 8'd0;
            link_sel <= 8'd0; link_on <= 1'b0; lanes_on <= 1'b0;
            tcyc <= 28'd0; tms <= 6'd0;
            ts1_sent <= 11'd0; ts2_aft2 <= 5'd0; ts2_aft1 <= 5'd0; seen_ts2 <= 1'b0; seen_ts1 <= 1'b0;
            idle_rx <= 4'd0; seen_idle <= 1'b0; idle_tx <= 5'd0; sds_done <= 1'b0;
            eix <= {N{1'b0}}; got_match <= 1'b0; by_tmo <= 1'b0; itr <= 8'd0;
            retrain_q <= 1'b0; q_min <= 1'b0; dph <= 2'd0; eios_sent <= 2'd0; eios_rx <= 1'b0;
            hr_ack <= 1'b0; kind_q <= 3'd0;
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
                    partner_rate_id <= rid;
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
                if (|v_ts || |rx_eios || (b128 && (|rx_eieos || rx_framing_err)) ||
                    retrain_q || (DSP && (dir_disable || dir_hot_reset)))
                    go(S_RL);
            end
            S_RL: begin
                if (all8[C_TXA]) go(S_RC);
                else if (tms >= 6'd24) begin
                    if (got_match) begin lanes_on <= 1'b0; link_on <= DSP; go(S_LWS); end
                    else go(S_DQ);
                end
            end
            S_RC: begin
                if (all8[C_TX2] && ts2_aft2 >= 5'd16) begin
                    by_tmo <= 1'b0;
                    partner_n_fts   <= rx_os_n_fts;
                    partner_rate_id <= rid;
                    go(S_RI);
                end else if (any8[C_MIS1] && ts2_aft1 >= 5'd16) begin
                    lanes_on <= 1'b0; link_on <= DSP; go(S_LWS);
                end else if (tms >= 6'd48) begin
                    if (b128 && itr != 8'hFF) begin by_tmo <= 1'b1; go(S_RI); end
                    else go(S_DQ);
                end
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

            // ============================ state change ============================
            if (nst != st || tmr_clr) begin
                tcyc <= 28'd0; tms <= 6'd0;
            end else if (tcyc >= ms_lim - 28'd1) begin
                tcyc <= 28'd0;
                if (tms != 6'h3F) tms <= tms + 6'd1;
            end else
                tcyc <= tcyc + 28'd1;

            if (nst != st) begin
                st <= nst;
                ts1_sent <= 11'd0; ts2_aft2 <= 5'd0; ts2_aft1 <= 5'd0;
                seen_ts2 <= 1'b0; seen_ts1 <= 1'b0;
                idle_rx <= 4'd0; seen_idle <= 1'b0; idle_tx <= 5'd0; sds_done <= 1'b0;
                got_match <= 1'b0;
                for (i = 0; i < NC*N; i = i + 1) cnt[i] <= 4'd0;
                for (i = 0; i < N; i = i + 1) prev_ts[i] <= 35'h7FFFFFFFF;

                case (nst)
                S_DQ: begin
                    q_min <= (rate != `PCIE_RATE_2G5);
                    rate <= `PCIE_RATE_2G5;
                    link_up <= 1'b0; link_width <= 6'd0; scr_dis <= 1'b0;
                    link_on <= 1'b0; lanes_on <= 1'b0; link_sel <= 8'd0;
                    itr <= 8'd0; retrain_q <= 1'b0;
                    rx_realign <= 1'b1;
                end
                S_PA: begin
                    eix <= {N{1'b0}};
                    rx_realign <= 1'b1;
                end
                S_LWS: begin
                    if (DSP) begin link_sel <= LINK_NUM; link_on <= 1'b1; end
                    if (st == S_PC) begin link_on <= DSP; lanes_on <= 1'b0; end
                end
                S_LNW: for (i = 0; i < N; i = i + 1) ent_lane[i] <= last_lane[i];
                S_CI:  link_up <= 1'b1;
                S_RL:  retrain_q <= 1'b0;
                S_DIS: begin link_up <= 1'b0; dph <= 2'd0; eios_sent <= 2'd0; eios_rx <= 1'b0; end
                S_HR:  begin link_up <= 1'b0; hr_ack <= 1'b0; end
                default: ;
                endcase
            end else begin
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
                if (|v_ts &&  any_ts2) seen_ts2 <= 1'b1;
                if (|v_ts &&  any_ts1) seen_ts1 <= 1'b1;
                if (|(v_ts & m[C_TXA*N +: N])) got_match <= 1'b1;
                if (st == S_PA) eix <= eix | ~rx_elec_idle;

                // ---- transmit bookkeeping ----
                if (tx_os_ack) begin
                    if (kind_q == `PCIE_OS_TS1 && ts1_sent != 11'h7FF) ts1_sent <= ts1_sent + 11'd1;
                    if (kind_q == `PCIE_OS_TS2) begin
                        if (seen_ts2 && ts2_aft2 != 5'h1F) ts2_aft2 <= ts2_aft2 + 5'd1;
                        if (seen_ts1 && ts2_aft1 != 5'h1F) ts2_aft1 <= ts2_aft1 + 5'd1;
                    end
                    if (kind_q == `PCIE_OS_SDS) sds_done <= 1'b1;
                end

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
                    if (|rx_eios) eios_rx <= 1'b1;
                    case (dph)
                    2'd0: if (ts1_sent >= 11'd16) dph <= 2'd1;
                    2'd1: if (tx_os_ack && kind_q == `PCIE_OS_EIOS) begin
                              eios_sent <= eios_sent + 2'd1;
                              if (rate != `PCIE_RATE_5G || eios_sent == 2'd1) dph <= 2'd2;
                          end
                    2'd2: if (!tx_os_busy && !tx_os_ack) dph <= 2'd3;
                    default: ;
                    endcase
                end
            end
        end
    end

endmodule

`default_nettype wire
