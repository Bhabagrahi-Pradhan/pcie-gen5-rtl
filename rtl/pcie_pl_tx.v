// =============================================================================
// pcie_pl_tx.v - Physical Layer transmit path: packet framing, Logical Idle,
//                SKP scheduling, ordered sets and scrambling for all lanes
//
//   dl2pl_* ─► [ packet buffer ] ─► [ framer: tokens + bytes ] ─► word ─┐
//               (store and forward)                                     ▼
//   LTSSM os_req / SKP timer ─► pcie_pl_os_tx (per lane) ─► [ lane mux ]
//                                                                  │
//                         pcie_pl_scr8b / pcie_pl_scr128b (per lane) ◄┘
//                                                                  │
//                                                    lane_tx_* (lane interface)
//
// What it does (spec 4.2.1.2, 4.2.2.3.1, 4.2.2.3.2, 4.2.7.3, 4.2.7.2)
//   * Packet buffer: DL beats ({4'b0, seq, 16'h0} + TLP DWs + LCRC, or DLLP
//     DW0 + {CRC16, 16'h0}, see pcie_dl_tx) are stored, and a packet is
//     only sent when all of it is in the buffer, so a packet is never
//     interrupted on the Link. Its length in beats is kept beside it.
//   * Framing, 2.5 / 5.0 GT/s (8b/10b):
//       TLP   STP, seq (2 bytes), TLP, LCRC, END
//       DLLP  SDP, 6 bytes, END
//       Logical Idle: 00h data symbols (scrambled)
//   * Framing, 8.0 GT/s and up (128b/130b), Data Stream in Data Blocks:
//       TLP   STP Token {Length[3:0], 1111b}, {FP, Length[10:4]},
//             {FCRC, seq[11:8]}, seq[7:0}, then TLP and LCRC. Length = DWs
//             of token + TLP + LCRC = number of DL beats of the TLP.
//       DLLP  SDP Token F0h ACh, then the 6 DLLP bytes
//       IDL   00h when nothing is sent
//       EDS   1Fh 80h 90h 00h in the last DW of a Data Block, before a SKP
//             Ordered Set in the Data Stream or before the ordered set that
//             ends the Data Stream
//   * Every packet is a whole number of DWs on the Link (TLP 4 x beats
//     bytes, DLLP 8 bytes), and a packet always starts in Lane 0, so with
//     x1, x2 and x4 no PAD is needed (PAD is only for x8 and wider).
//   * Bytes go to the lanes in order: byte 0 of a DW on Lane 0 (4.2.1.2).
//   * SKP schedule (4.2.7.3): one every SKP_INT_8B Symbol Times (8b/10b)
//     or SKP_INT_128B Blocks (128b/130b) while skp_en = 1 and not in
//     Electrical Idle. Pending SKPs are sent at the next packet or ordered
//     set boundary. In a 128b/130b Data Stream each SKP follows a Data
//     Block that ends with EDS; at 16.0 GT/s and up they alternate
//     Standard / Control SKP (first one Standard).
//   * Data Parity per lane (4.2.7.2): even parity of every scrambled Data
//     Block byte; reset by SDS, by lfsr_init (Recovery.Speed), after a
//     Standard SKP at 8.0 GT/s and after a Control SKP at 16.0 GT/s and up.
//   * Ordered sets from the LTSSM: os_req + os_kind + fields, held until
//     os_ack. The LTSSM may also request a SKP (the single SKP that ends
//     L0s at 8b/10b, or the Control SKP before SDS at 16.0 GT/s and up,
//     os_skp_ctl = 1). In OS mode they are sent back to back. In DATA mode an
//     os_req ends the Data Stream: the current packet finishes, at
//     128b/130b an EDS closes the block, then the ordered set is sent and
//     the Data Stream stays stopped.
//   * tx_mode (`PCIE_TXM_*): EI = Electrical Idle; OS = ordered sets only;
//     DATA = Data Stream. The stream starts when tx_mode changes to DATA
//     (after SDS at 128b/130b, which the LTSSM sends) as soon as the
//     current ordered set ends.
//   * Status for the LTSSM: tx_os_busy (an ordered set is being sent, so the
//     LTSSM waits for it before Electrical Idle) and tx_idle_sym (one
//     Symbol Time of Logical Idle / IDL, to count the 16 Idle data Symbols
//     of Configuration.Idle and Recovery.Idle).
//
// Simplifications / limits
//   * NUM_LANES 1, 2 or 4 (the 32-bit DL path carries 4 bytes per clock).
//     Wider links need a wider DATA_W and are rejected at elaboration.
//   * Nullified TLPs (EDB) are not sent: the DL never nullifies.
//   * In OS mode the LTSSM must keep ordered sets coming; when none is
//     requested the lanes show valid = 0.
//   * One set of TS fields for all lanes except the Lane number and the
//     equalization fields (symbols 6-9), which are per Lane.
//   * SRIS SKP intervals and Lane Margining are not implemented.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_tx #(
    parameter NUM_LANES    = 1,       // 1, 2 or 4
    parameter SCRAMBLE_EN  = 1,
    parameter PB_AW        = 8,       // packet buffer 2**PB_AW DWs (>= largest packet)
    parameter SKP_INT_8B   = 1200,    // Symbol Times between SKPs (1180..1538)
    parameter SKP_INT_128B = 372      // Blocks between SKPs (370..375)
) (
    input  wire                     clk,
    input  wire                     rst,

    // ---- control from the LTSSM ----
    input  wire [2:0]               rate,           // `PCIE_RATE_*
    input  wire [1:0]               tx_mode,        // `PCIE_TXM_*
    input  wire                     scr_dis,        // 8b/10b Disable Scrambling
    input  wire [3*NUM_LANES-1:0]   lane_seed,      // Lane number mod 8, per lane
    input  wire                     lfsr_init,      // 128b/130b LFSR to seed, parity reset
    input  wire                     skp_en,
    input  wire                     flush,          // drop buffered packets (link down)

    // ---- ordered set request (held until os_ack) ----
    input  wire                     os_req,
    input  wire [2:0]               os_kind,        // `PCIE_OS_*
    input  wire                     os_skp_ctl,     // os_kind SKP: Control SKP (16.0 GT/s and up)
    input  wire [7:0]               link_num,
    input  wire                     link_pad,
    input  wire [8*NUM_LANES-1:0]   lane_num,
    input  wire                     lane_pad,
    input  wire [7:0]               n_fts,
    input  wire [7:0]               rate_id,
    input  wire [7:0]               train_ctl,
    input  wire                     ts_eq,
    input  wire [8*NUM_LANES-1:0]   eq_sym6,        // per Lane (equalization fields)
    input  wire [8*NUM_LANES-1:0]   eq_sym7,
    input  wire [8*NUM_LANES-1:0]   eq_sym8,
    input  wire [7*NUM_LANES-1:0]   eq_sym9,
    output reg                      os_ack,         // pulse: requested set started
    output reg                      skp_sent,       // pulse: a SKP set started
    output wire                     data_active,    // Data Stream running
    output wire                     tx_os_busy,     // an ordered set is on the lanes
    output wire                     tx_idle_sym,    // a Logical Idle / IDL Symbol Time is on the lanes

    // ---- from the DL ----
    input  wire                     dl2pl_valid,
    input  wire [31:0]              dl2pl_data,
    input  wire [3:0]               dl2pl_keep,
    input  wire                     dl2pl_last,
    input  wire                     dl2pl_is_dllp,
    output wire                     dl2pl_ready,

    // ---- lane interface ----
    output wire [8*NUM_LANES-1:0]   lane_tx_data,
    output wire [NUM_LANES-1:0]     lane_tx_datak,
    output wire [NUM_LANES-1:0]     lane_tx_valid,
    output wire [NUM_LANES-1:0]     lane_tx_block_start,
    output wire [2*NUM_LANES-1:0]   lane_tx_sync_hdr,
    output wire [NUM_LANES-1:0]     lane_tx_elec_idle,

    output reg                      err_underrun    // should never pulse
);

    // ---------------------------------------------------------------------
    // parameter check
    // ---------------------------------------------------------------------
    generate
        if (NUM_LANES != 1 && NUM_LANES != 2 && NUM_LANES != 4) begin : g_bad
            pcie_param_error_PL_TX_NUM_LANES_1_2_4_only u_err ();
        end
    endgenerate

    localparam PH_LAST = 4 / NUM_LANES - 1;          // clocks per DW word - 1
    localparam [3:0] LAST_WORD_BC = 16 - 4 / NUM_LANES;   // first clock of a block's last DW
    localparam LF_AW = PB_AW - 1;

    wire b128 = (rate >= `PCIE_RATE_8G);
    wire b16  = (rate >= `PCIE_RATE_16G);

    // ---------------------------------------------------------------------
    // packet buffer + length FIFO
    // ---------------------------------------------------------------------
    wire        pb_in_ready, pb_v;
    wire [37:0] pb_d;
    wire        pop;

    reg  [10:0] lf_mem [0:(1<<LF_AW)-1];
    reg  [LF_AW:0] lf_wp, lf_rp;
    reg  [10:0] wr_cnt;
    wire lf_full  = (lf_wp[LF_AW] != lf_rp[LF_AW]) && (lf_wp[LF_AW-1:0] == lf_rp[LF_AW-1:0]);
    wire lf_empty = (lf_wp == lf_rp);
    wire [10:0] lf_head = lf_mem[lf_rp[LF_AW-1:0]];

    assign dl2pl_ready = pb_in_ready && !lf_full;
    wire   acc = dl2pl_valid && dl2pl_ready;

    pcie_tl_fifo #(.W(38), .AW(PB_AW)) u_pb (
        .clk(clk), .rst(rst || flush),
        .in_valid(acc), .in_data({dl2pl_is_dllp, dl2pl_last, dl2pl_keep, dl2pl_data}),
        .in_ready(pb_in_ready),
        .out_valid(pb_v), .out_data(pb_d), .out_ready(pop),
        .overflow());

    wire        pb_dllp = pb_d[37];
    wire        pb_last = pb_d[36];
    wire [3:0]  pb_keep = pb_d[35:32];
    wire [31:0] pb_data = pb_d[31:0];

    always @(posedge clk) begin
        if (rst || flush) begin
            lf_wp  <= 0;
            wr_cnt <= 11'd0;
        end else if (acc) begin
            if (dl2pl_last) begin
                lf_mem[lf_wp[LF_AW-1:0]] <= wr_cnt + 11'd1;
                lf_wp  <= lf_wp + 1'b1;
                wr_cnt <= 11'd0;
            end else
                wr_cnt <= wr_cnt + 11'd1;
        end
    end

    // ---------------------------------------------------------------------
    // STP Token Frame CRC and Frame Parity (4.2.2.3.1)
    // ---------------------------------------------------------------------
    function [31:0] stp_token;
        input [10:0] l;
        input [11:0] seq;
        reg   [3:0]  c;
        reg          p;
        begin
            c[0] = l[10] ^ l[7] ^ l[6] ^ l[4] ^ l[2] ^ l[1] ^ l[0];
            c[1] = l[10] ^ l[9] ^ l[7] ^ l[5] ^ l[4] ^ l[3] ^ l[2];
            c[2] = l[9]  ^ l[8] ^ l[6] ^ l[4] ^ l[3] ^ l[2] ^ l[1];
            c[3] = l[8]  ^ l[7] ^ l[5] ^ l[3] ^ l[2] ^ l[1] ^ l[0];
            p    = l[10] ^ l[9] ^ l[8] ^ l[6] ^ l[5] ^ l[2] ^ l[0];
            // byte 0 in [7:0] (queue order)
            stp_token = {seq[7:0], c, seq[11:8], p, l[10:4], l[3:0], 4'b1111};
        end
    endfunction

    // ---------------------------------------------------------------------
    // state
    // ---------------------------------------------------------------------
    // framer byte queue: byte 0 = next byte to send, in q_d[7:0]
    reg  [95:0] q_d;
    reg  [11:0] q_k;
    reg  [3:0]  qn;
    reg         in_pkt;               // popping a packet from the buffer
    reg  [10:0] wleft;                // words of the current packet not yet sent
    reg         pkt_started;          // a word of the current packet was sent

    // word stage (one DW across the lanes, PH_LAST + 1 clocks)
    reg  [31:0] fw_d;
    reg  [3:0]  fw_k;
    reg         fw_v;
    reg         fw_eds;
    reg         fw_idl;                   // word is Logical Idle / IDL
    reg  [1:0]  ph;
    reg  [3:0]  bc;                   // clock inside the 128b/130b block

    reg         ds_on, ds_go;
    reg  [1:0]  mode_q;
    reg  [1:0]  skp_pend;
    reg  [15:0] skp_cnt;
    reg         skp_ctl_nx;
    reg         par_rst_at_done;

    // os_tx lane 0 status (all lanes run in lockstep)
    wire [NUM_LANES-1:0] os_busy, os_can, os_done;
    wire busy0 = os_busy[0];
    wire can0  = os_can[0];
    wire done0 = os_done[0];

    wire skp_want = skp_en && (skp_pend != 2'd0);
    wire close_req = ds_on && os_req;
    wire hold = close_req || skp_want;

    // ---------------------------------------------------------------------
    // word load and queue (combinational next state)
    // ---------------------------------------------------------------------
    wire start_now = ds_go && !ds_on && !busy0 && (tx_mode == `PCIE_TXM_DATA);
    wire ds_run    = (ds_on || start_now) && (tx_mode != `PCIE_TXM_EI);
    wire load      = ds_run && !busy0 && (!fw_v || ph == PH_LAST[1:0]);
    wire [3:0] bc_load = fw_v ? bc + 4'd1 : 4'd0;
    wire last_word = b128 && (bc_load == LAST_WORD_BC);
    wire eds_sel   = load && last_word && hold && (qn == 4'd0) && !in_pkt;
    wire consume   = load && !eds_sel && (qn >= 4'd4);

    wire [3:0]  qn_c  = consume ? qn - 4'd4 : qn;
    wire [95:0] qd_c  = consume ? (q_d >> 32) : q_d;
    wire [11:0] qk_c  = consume ? (q_k >> 4)  : q_k;

    wire pop_cont = in_pkt && pb_v && (qn_c <= 4'd6);
    wire pop_new  = !in_pkt && !hold && ds_on && !lf_empty && pb_v && (qn_c == 4'd0);
    assign pop    = pop_cont || pop_new;

    // bytes added by a popped beat (byte 0 in [7:0])
    reg  [47:0] ad;
    reg  [5:0]  ak;
    reg  [3:0]  an;
    wire [2:0]  nb = (pb_keep == 4'b1100) ? 3'd2 : 3'd4;
    wire [31:0] pb_le = {pb_data[7:0], pb_data[15:8], pb_data[23:16], pb_data[31:24]};
    always @(*) begin
        ad = 48'd0; ak = 6'd0; an = 4'd0;
        if (pop) begin
            if (pop_new && !pb_dllp) begin
                if (b128) begin
                    ad = {16'd0, stp_token(lf_head, pb_data[27:16])}; an = 4'd4;
                end else begin
                    ad = {24'd0, pb_data[23:16], pb_data[31:24], `PCIE_K_STP};
                    ak = 6'b000001; an = 4'd3;
                end
            end else if (pop_new && pb_dllp) begin
                if (b128) begin
                    ad = {pb_le, `PCIE_TOK_SDP1, `PCIE_TOK_SDP0}; an = 4'd6;
                end else begin
                    ad = {8'd0, pb_le, `PCIE_K_SDP}; ak = 6'b000001; an = 4'd5;
                end
            end else begin
                ad = {16'd0, pb_le};
                if (nb == 3'd2) ad[47:16] = 32'd0;
                an = {1'b0, nb};
                if (pb_last && !b128) begin
                    // END after the last data byte
                    if (nb == 3'd2) begin ad[23:16] = `PCIE_K_END; ak = 6'b000100; end
                    else            begin ad[39:32] = `PCIE_K_END; ak = 6'b010000; end
                    an = an + 4'd1;
                end
            end
        end
    end

    wire [3:0]  qn_nx     = qn_c + an;
    wire        in_pkt_nx = pop ? !pb_last : in_pkt;

    // next word
    reg  [31:0] nw;
    reg  [3:0]  nk;
    always @(*) begin
        if (eds_sel) begin
            // EDS Token 1Fh 80h 90h 00h, byte 0 in [7:0]
            nw = {8'h00, 8'h90, 8'h80, 8'h1F};
            nk = 4'd0;
        end else if (consume) begin
            nw = q_d[31:0];
            nk = q_k[3:0];
        end else begin
            nw = 32'd0;                       // Logical Idle (8b/10b) / IDL (128b/130b)
            nk = 4'd0;
        end
    end

    // where the word stage will be after this edge
    wire       fwv_nx = load ? 1'b1 : (fw_v && ph != PH_LAST[1:0]) && ds_on;
    wire [1:0] ph_nx  = load ? 2'd0 : ph + 2'd1;
    wire [3:0] bc_nx  = load ? bc_load : bc + 4'd1;
    wire       eds_nx = load ? eds_sel : fw_eds;

    // ordered set boundary inside the Data Stream: the word on the lanes
    // during the next clock is the last before the ordered set
    wire bnd8   = !b128 && fwv_nx && (ph_nx == PH_LAST[1:0]) && (qn_nx == 4'd0) && !in_pkt_nx;
    wire bnd128 =  b128 && fwv_nx && eds_nx && (bc_nx == 4'd15);
    wire bnd    = ds_on && (bnd8 || bnd128) && hold;

    // ---------------------------------------------------------------------
    // ordered set starts
    // ---------------------------------------------------------------------
    reg        os_start;
    reg [2:0]  os_k;
    reg        os_ctl, os_after;
    reg        os_is_req;
    always @(*) begin
        os_start = 1'b0; os_k = `PCIE_OS_SKP; os_ctl = 1'b0; os_after = 1'b0; os_is_req = 1'b0;
        if (tx_mode != `PCIE_TXM_EI) begin
            if (ds_on) begin
                if (bnd) begin
                    os_start = 1'b1;
                    if (close_req) begin
                        os_k = os_kind; os_is_req = 1'b1;
                    end else begin
                        os_k = `PCIE_OS_SKP; os_after = b128; os_ctl = b16 && skp_ctl_nx;
                    end
                end
            end else if (!ds_go && tx_mode == `PCIE_TXM_OS && can0) begin
                if (skp_want) begin
                    os_start = 1'b1; os_k = `PCIE_OS_SKP;
                end else if (os_req) begin
                    os_start = 1'b1; os_k = os_kind; os_is_req = 1'b1;
                    os_ctl = b16 && os_skp_ctl && (os_kind == `PCIE_OS_SKP);
                end
            end
        end
    end

    // ---------------------------------------------------------------------
    // sequential
    // ---------------------------------------------------------------------
    wire [15:0] skp_lim  = b128 ? SKP_INT_128B * 16 : SKP_INT_8B;
    wire        skp_due  = skp_en && (tx_mode != `PCIE_TXM_EI) && (skp_cnt >= skp_lim - 16'd1);
    wire        skp_take = os_start && !os_is_req;

    always @(posedge clk) begin
        os_ack       <= 1'b0;
        skp_sent     <= 1'b0;
        err_underrun <= 1'b0;
        if (rst) begin
            q_d <= 96'd0; q_k <= 12'd0; qn <= 4'd0;
            in_pkt <= 1'b0; wleft <= 11'd0; pkt_started <= 1'b0;
            fw_d <= 32'd0; fw_k <= 4'd0; fw_v <= 1'b0; fw_eds <= 1'b0; fw_idl <= 1'b0;
            ph <= 2'd0; bc <= 4'd0;
            ds_on <= 1'b0; ds_go <= 1'b0; mode_q <= `PCIE_TXM_EI;
            skp_pend <= 2'd0; skp_cnt <= 16'd0; skp_ctl_nx <= 1'b0;
            par_rst_at_done <= 1'b0;
            lf_rp <= 0;
        end else begin
            mode_q <= tx_mode;

            // ---- Data Stream on / off ----
            if (tx_mode == `PCIE_TXM_DATA && mode_q != `PCIE_TXM_DATA)
                ds_go <= 1'b1;
            if (tx_mode != `PCIE_TXM_DATA)
                ds_go <= 1'b0;
            if (start_now) begin
                ds_on <= 1'b1; ds_go <= 1'b0; skp_ctl_nx <= 1'b0;
            end
            if (tx_mode == `PCIE_TXM_EI || (os_start && os_is_req && ds_on))
                ds_on <= 1'b0;

            // ---- queue ----
            if (flush) begin
                q_d <= 96'd0; q_k <= 12'd0; qn <= 4'd0; in_pkt <= 1'b0;
                wleft <= 11'd0; pkt_started <= 1'b0; lf_rp <= 0;
            end else begin
                q_d    <= qd_c | ({48'd0, ad} << (8 * qn_c));
                q_k    <= qk_c | ({6'd0, ak} << qn_c);
                qn     <= qn_nx;
                in_pkt <= in_pkt_nx;
                if (pop_new) begin
                    lf_rp       <= lf_rp + 1'b1;
                    wleft       <= lf_head;
                    pkt_started <= 1'b0;
                end else if (consume && wleft != 11'd0) begin
                    wleft       <= wleft - 11'd1;
                    pkt_started <= (wleft != 11'd1);
                end
            end
            if (load && !eds_sel && !consume && pkt_started)
                err_underrun <= 1'b1;

            // ---- word stage ----
            if (load) begin
                fw_d <= nw; fw_k <= nk; fw_v <= 1'b1; fw_eds <= eds_sel; fw_idl <= !eds_sel && !consume;
                ph <= 2'd0; bc <= bc_load;
            end else begin
                if (fw_v && ph != PH_LAST[1:0] && ds_on) ph <= ph + 2'd1;
                else fw_v <= 1'b0;
                if (fw_v) bc <= bc + 4'd1;
            end

            // ---- SKP schedule ----
            if (tx_mode == `PCIE_TXM_EI || !skp_en)
                skp_cnt <= 16'd0;
            else if (skp_due)
                skp_cnt <= 16'd0;
            else
                skp_cnt <= skp_cnt + 16'd1;

            if (!skp_en)
                skp_pend <= 2'd0;
            else if (skp_due && !skp_take && skp_pend != 2'd3)
                skp_pend <= skp_pend + 2'd1;
            else if (skp_take && !skp_due)
                skp_pend <= skp_pend - 2'd1;

            if (os_start) begin
                if (os_is_req) os_ack <= 1'b1;
                else begin
                    skp_sent <= 1'b1;
                    if (ds_on && b16) skp_ctl_nx <= !skp_ctl_nx;
                end
                par_rst_at_done <= !os_is_req && ds_on && b128 && (b16 ? os_ctl : 1'b1);
            end
        end
    end

    assign data_active = ds_on;
    assign tx_os_busy  = busy0;
    assign tx_idle_sym = ds_on && fw_v && fw_idl;

    // ---------------------------------------------------------------------
    // per lane: ordered set generator, lane mux, scramblers, Data Parity
    // ---------------------------------------------------------------------
    reg        ei_q1, ei_q2;
    always @(posedge clk) begin
        if (rst) begin ei_q1 <= 1'b1; ei_q2 <= 1'b1; end
        else begin ei_q1 <= (tx_mode == `PCIE_TXM_EI); ei_q2 <= ei_q1; end
    end

    genvar l;
    generate
        for (l = 0; l < NUM_LANES; l = l + 1) begin : g_lane
            wire [7:0]  o_d;
            wire        o_k, o_v, o_bs;
            wire [1:0]  o_sh;
            wire [22:0] lfsr128;
            reg         par;

            pcie_pl_os_tx u_os (
                .clk(clk), .rst(rst),
                .start(os_start), .kind(os_k), .rate(rate),
                .link_num(link_num), .link_pad(link_pad),
                .lane_num(lane_num[8*l +: 8]), .lane_pad(lane_pad),
                .n_fts(n_fts), .rate_id(rate_id), .train_ctl(train_ctl),
                .ts_eq(ts_eq), .eq_sym6(eq_sym6[8*l +: 8]), .eq_sym7(eq_sym7[8*l +: 8]),
                .eq_sym8(eq_sym8[8*l +: 8]), .eq_sym9(eq_sym9[7*l +: 7]),
                .skp_lfsr(lfsr128), .skp_after_data(os_after),
                .skp_data_parity(par), .skp_ctl(os_ctl),
                .busy(os_busy[l]), .can_start(os_can[l]), .done(os_done[l]),
                .tx_data(o_d), .tx_datak(o_k), .tx_valid(o_v),
                .tx_block_start(o_bs), .tx_sync_hdr(o_sh));

            // byte of the word stage for this lane
            wire [4:0]  bi = ph * NUM_LANES + l;
            wire [7:0]  f_d = fw_d >> (8 * bi);
            wire        f_k = fw_k[bi];
            wire        f_bs = b128 && (bc == 4'd0);

            wire        m_v  = o_v || fw_v;
            wire [7:0]  m_d  = o_v ? o_d : f_d;
            wire        m_k  = o_v ? o_k : (!b128 && f_k);
            wire        m_bs = o_v ? o_bs : (fw_v && f_bs);
            wire [1:0]  m_sh = o_v ? o_sh : ((fw_v && f_bs) ? `PCIE_SH_DATA : 2'b00);
            wire        m_db = !o_v && fw_v && b128;          // Data Block byte

            wire [7:0]  s8_d;  wire s8_k, s8_v;
            wire [7:0]  s1_d;  wire s1_v, s1_bs; wire [1:0] s1_sh;
            reg         db_q;

            pcie_pl_scr8b #(.SCRAMBLE_EN(SCRAMBLE_EN)) u_s8 (
                .clk(clk), .rst(rst), .scr_dis(scr_dis),
                .in_valid(m_v && !b128), .in_data(m_d), .in_datak(m_k),
                .out_valid(s8_v), .out_data(s8_d), .out_datak(s8_k), .lfsr());

            pcie_pl_scr128b #(.SCRAMBLE_EN(SCRAMBLE_EN)) u_s128 (
                .clk(clk), .rst(rst),
                .lane_seed(lane_seed[3*l +: 3]), .lfsr_init(lfsr_init),
                .in_valid(m_v && b128), .in_data(m_d),
                .in_block_start(m_bs), .in_sync_hdr(m_sh),
                .out_valid(s1_v), .out_data(s1_d),
                .out_block_start(s1_bs), .out_sync_hdr(s1_sh),
                .lfsr(lfsr128));

            always @(posedge clk) begin
                if (rst) begin
                    db_q <= 1'b0; par <= 1'b0;
                end else begin
                    db_q <= m_v && m_db;
                    if (lfsr_init || (os_start && os_k == `PCIE_OS_SDS) ||
                        (done0 && par_rst_at_done))
                        par <= 1'b0;
                    else if (s1_v && db_q)
                        par <= par ^ (^s1_d);
                end
            end

            assign lane_tx_data[8*l +: 8]       = b128 ? s1_d : s8_d;
            assign lane_tx_datak[l]             = b128 ? 1'b0 : s8_k;
            assign lane_tx_valid[l]             = b128 ? s1_v : s8_v;
            assign lane_tx_block_start[l]       = b128 ? s1_bs : 1'b0;
            assign lane_tx_sync_hdr[2*l +: 2]   = b128 ? s1_sh : 2'b00;
            assign lane_tx_elec_idle[l]         = ei_q2;
        end
    endgenerate

endmodule

`default_nettype wire
