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
//     bytes, DLLP 8 bytes), and a packet always starts on a DW boundary,
//     i.e. in Lane 4*N. A word is one DW (x1, x2, x4) or NUM_LANES / 4 DWs
//     (x8, x16, Gen6 step G2): each DW slot is filled from the packet
//     buffer, which has one read port per slot, so a packet goes out at
//     full Link rate while the DL writes one beat per clock.
//   * x8 / x16 (4.2.1.2.1, 4.2.2.3.2): a packet may start in any Lane 4*N
//     right after the previous one, at most one STP and one SDP per Symbol
//     Time; after Idle / IDL / PAD the next packet starts in Lane 0 of a
//     later Symbol Time; 8b/10b: PAD fills the rest of a Symbol Time after
//     an END that is not followed by a packet; 128b/130b: IDL Tokens; the
//     EDS Token goes in the last DW of the Block (Lanes N-4..N-1).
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
//   * NUM_LANES 1, 2, 4, 8 or 16. The DL path is 32 bits, so at x8 / x16 the
//     average throughput is one DL beat per clock; packets themselves go
//     out at Link rate (D13).
//   * Nullified TLPs (EDB) are not sent: the DL never nullifies.
//   * In OS mode the LTSSM must keep ordered sets coming; when none is
//     requested the lanes show valid = 0.
//   * One set of TS fields for all lanes except the Lane number and the
//     equalization fields (symbols 6-9), which are per Lane.
//   * SRIS SKP intervals and Lane Margining are not implemented.
//
// Flit Mode (Gen6 step G11, flit_mode = 1; spec 6.1 4.2.3.3, 4.2.3.4.5,
// 4.2.7.3.6, 4.2.7.4.5, 4.2.8.5)
//   * The word stage takes flit words from the flit layer (fo_valid /
//     fo_data / fo_sof / fo_ready, pcie_fl_tx layout: 4*NW bytes, byte 0 in
//     [7:0]) instead of framed packets: no tokens, no Logical Idle / IDL,
//     no EDS. Flit byte i goes to Lane i mod N, Symbol i div N (Tables
//     4-10..4-14); x1 / x2 show each word over 4 / N clocks. A flit starts
//     only with a word that has fo_sof; when no flit is waiting at a flit
//     boundary the PL sends an IDLE Flit itself (256 zero bytes, flit_fill
//     pulses), so the stream never stops. A flit that runs dry part way is
//     padded with zeros and err_underrun pulses.
//   * 8b/10b: the Data Stream starts right after the last TS2. Ordered sets
//     (scheduled SKP, or what the LTSSM requests: TS1 for Recovery, EIOS)
//     go only at a flit boundary.
//   * 128b/130b: the LTSSM sends SDS, then a Control SKP (also at 8.0
//     GT/s), then the Data Stream starts. After that an ordered set slot
//     comes every FLIT_OS_INT flits (0 = Table 4-21, Common Clock: x16 374,
//     x8 187, x4 93, x2 46, x1 23): SKP (Standard / Control in turn) while
//     the stream continues, the requested EIOS, or an EIEOS for any other
//     request (Recovery), followed by a SKP. The SKP timer does not run in
//     the stream. Data Parity: Control SKP rules (reset after a Control
//     SKP) at all 128b/130b rates.
//   * tx_idle_sym pulses once per IDLE Flit (all 256 bytes 0) sent, for the
//     "4 IDLE Flits sent" count of Configuration.Idle / Recovery.Idle.
//
// 64.0 GT/s, 1b/1b (Gen6 step G12; spec 6.1 4.2.3.1, 4.2.8.3, Table 4-21)
//   * Flit Mode only. Blocks as at 128b/130b inside this module, but the
//     lanes carry bytes only (lane_tx_block_start / lane_tx_sync_hdr still
//     mark byte 0 of each block for a PIPE-like PHY; there is no sync
//     header on the wire). Ordered sets in the 1b/1b forms of
//     pcie_pl_os_tx (40-byte Control SKP, SDS sequence of two blocks).
//   * Ordered set slot every 2 x FLIT_OS_INT flits (Table 4-21, 1b/1b
//     column: x16 748 ... x1 46). Only Control SKPs (also outside a Data
//     Stream); Data Parity reset after every SKP.
//   * Gray coding of every scrambled byte after the Data Parity is taken
//     (pcie_pl_scr128b out_gray). No precoding.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_tx #(
    parameter NUM_LANES    = 1,       // 1, 2, 4, 8 or 16
    parameter SCRAMBLE_EN  = 1,
    parameter PB_AW        = 8,       // packet buffer 2**PB_AW DWs (>= largest packet)
    parameter SKP_INT_8B   = 1200,    // Symbol Times between SKPs (1180..1538)
    parameter SKP_INT_128B = 372,     // Blocks between SKPs (370..375)
    parameter FLIT_OS_INT  = 0        // Flit Mode 128b/130b: flits between ordered sets (0 = Table 4-21)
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
    input  wire                     flit_mode,      // Gen6: Data Stream in Flit Mode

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
    input  wire [1:0]               ts1b_form,      // 64.0 GT/s TS1/TS2 Symbols 1-4 (pcie_pl_os_tx)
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

    // ---- from the flit layer (Flit Mode) ----
    input  wire                     fo_valid,
    input  wire [32*((NUM_LANES >= 4) ? NUM_LANES / 4 : 1)-1:0] fo_data,
    input  wire                     fo_sof,
    output wire                     fo_ready,
    output reg                      flit_fill,      // pulse: the PL sent an IDLE Flit (none waiting)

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
        if (NUM_LANES != 1 && NUM_LANES != 2 && NUM_LANES != 4 &&
            NUM_LANES != 8 && NUM_LANES != 16) begin : g_bad
            pcie_param_error_PL_TX_NUM_LANES_1_2_4_8_16_only u_err ();
        end
    endgenerate

    // word = NW DWs on the lanes, shown for PH_LAST + 1 clocks
    localparam NW      = (NUM_LANES >= 4) ? NUM_LANES / 4 : 1;
    localparam PH_LAST = (NUM_LANES >= 4) ? 0 : 4 / NUM_LANES - 1;
    localparam [3:0] LAST_WORD_BC = 15 - PH_LAST;  // first clock of a block's last word
    localparam LF_AW = PB_AW - 1;
    localparam PB_D  = 1 << PB_AW;

    wire b128 = (rate >= `PCIE_RATE_8G);
    wire b16  = (rate >= `PCIE_RATE_16G);
    wire c16  = b16 || flit_mode;          // Control SKP / parity rules of 16.0 GT/s
    wire pam4 = (rate == `PCIE_RATE_64G);  // 1b/1b: Control SKP only

    // Flit Mode: words per flit, ordered set slot interval (Table 4-21)
    localparam integer WPF = 64 / NW;
    localparam integer OSI = (FLIT_OS_INT != 0) ? FLIT_OS_INT :
                             (NUM_LANES == 16) ? 374 : (NUM_LANES == 8) ? 187 :
                             (NUM_LANES == 4)  ? 93  : (NUM_LANES == 2) ? 46 : 23;

    // ---------------------------------------------------------------------
    // packet buffer (store and forward) + length FIFO
    // ---------------------------------------------------------------------
    // pb_mem entry {is_dllp, last, keep, data}. rp is the first beat of the
    // packet being sent (or of the next one); it moves past a packet when
    // the packet's last link DW is loaded, so every beat of a started packet
    // stays readable (several read ports, one per DW slot of a word).
    reg  [37:0]    pb_mem [0:PB_D-1];
    reg  [PB_AW:0] wp, rp;
    reg  [10:0]    lf_mem [0:(1<<LF_AW)-1];
    reg  [LF_AW:0] lf_wp, lf_rp;
    reg  [10:0]    wr_cnt;
    wire [PB_AW:0] pb_cnt   = wp - rp;
    wire           lf_full  = (lf_wp[LF_AW] != lf_rp[LF_AW]) && (lf_wp[LF_AW-1:0] == lf_rp[LF_AW-1:0]);

    assign dl2pl_ready = (pb_cnt != PB_D) && !lf_full;
    wire   acc = dl2pl_valid && dl2pl_ready;

    always @(posedge clk) begin
        if (rst || flush) begin
            wp     <= 0;
            lf_wp  <= 0;
            wr_cnt <= 11'd0;
        end else if (acc) begin
            pb_mem[wp[PB_AW-1:0]] <= {dl2pl_is_dllp, dl2pl_last, dl2pl_keep, dl2pl_data};
            wp <= wp + 1'b1;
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
            // byte 0 in [7:0] (link order)
            stp_token = {seq[7:0], c, seq[11:8], p, l[10:4], l[3:0], 4'b1111};
        end
    endfunction

    // DL beat (byte 0 in [31:24]) to link order (byte 0 in [7:0])
    function [31:0] le;
        input [31:0] x;
        le = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    // ---------------------------------------------------------------------
    // link DW i of a packet: {K flags[3:0], bytes[31:0]}, byte 0 in [7:0].
    // Every packet is as many link DWs as DL beats:
    //   8b/10b TLP   STP seq seq | TLP DWs + LCRC shifted by 3 bytes | END
    //   128b TLP     STP Token | TLP DWs | LCRC
    //   8b/10b DLLP  SDP + 6 bytes + END          (2 DWs)
    //   128b DLLP    SDP Token + 6 bytes          (2 DWs)
    // bp / bc / bn are DL beats i-1, i and i+1.
    // ---------------------------------------------------------------------
    function [35:0] link_dw;
        input [31:0] bp, bc, bn;
        input [10:0] i, len;
        input        dl, b128m;
        reg   [31:0] p, c, n;
        begin
            p = le(bp); c = le(bc); n = le(bn);
            if (!dl && b128m)
                link_dw = (i == 11'd0) ? {4'b0000, stp_token(len, bc[27:16])} : {4'b0000, c};
            else if (!dl)
                link_dw = (i == 11'd0)       ? {4'b0001, n[7:0], bc[23:16], bc[31:24], `PCIE_K_STP} :
                          (i == len - 11'd1) ? {4'b1000, `PCIE_K_END, c[31:8]} :
                                               {4'b0000, n[7:0], c[31:8]};
            else if (b128m)
                link_dw = (i == 11'd0) ? {4'b0000, c[15:0], `PCIE_TOK_SDP1, `PCIE_TOK_SDP0}
                                       : {4'b0000, c[15:0], p[31:16]};
            else
                link_dw = (i == 11'd0) ? {4'b0001, c[23:0], `PCIE_K_SDP}
                                       : {4'b1000, `PCIE_K_END, c[15:0], p[31:24]};
        end
    endfunction

    // ---------------------------------------------------------------------
    // state
    // ---------------------------------------------------------------------
    reg         in_pkt;               // a packet is part sent
    reg  [10:0] clen, cidx;           // its length and next link DW
    reg         cdllp;

    // word stage (NW DWs across the lanes, PH_LAST + 1 clocks)
    reg  [32*NW-1:0] fw_d;
    reg  [4*NW-1:0]  fw_k;
    reg         fw_v;
    reg         fw_eds;
    reg         fw_idl;                   // word is Logical Idle / IDL on every lane
    reg         fw_s0_mid;                // test hook (see n_s0_mid)
    reg  [1:0]  ph;
    reg  [3:0]  bc;                   // clock inside the 128b/130b block

    reg         ds_on, ds_go;
    reg  [1:0]  mode_q;
    reg  [1:0]  skp_pend;
    reg  [15:0] skp_cnt;
    reg         skp_ctl_nx;
    reg         par_rst_at_done;

    // Flit Mode state
    reg  [5:0]  fwi;                  // word of the flit loaded next (0 = flit boundary)
    reg         fw_fl;                // word stage holds the last word of a flit
    reg         src_fl;               // the current flit comes from the flit layer
    reg  [9:0]  fcnt;                 // flits since the stream start / last ordered set
    reg         fz;                   // current flit all zero so far
    reg         fidle;                // pulse: an IDLE Flit went to the word stage
    reg         skp_force;            // SKP after the EIEOS that ended a 128b/130b flit stream

    // os_tx lane 0 status (all lanes run in lockstep)
    wire [NUM_LANES-1:0] os_busy, os_can, os_done;
    wire busy0 = os_busy[0];
    wire can0  = os_can[0];
    wire done0 = os_done[0];

    wire skp_want = skp_en && ((skp_pend != 2'd0) || skp_force);
    wire close_req = ds_on && os_req;
    wire hold = close_req || skp_want;

    // ---------------------------------------------------------------------
    // word load (combinational): fill NW DW slots
    // ---------------------------------------------------------------------
    wire start_now = ds_go && !ds_on && !busy0 && (tx_mode == `PCIE_TXM_DATA);
    wire ds_run    = (ds_on || start_now) && (tx_mode != `PCIE_TXM_EI);
    wire load      = ds_run && !busy0 && (!fw_v || ph == PH_LAST[1:0]);
    wire [3:0] bc_load = fw_v ? bc + 4'd1 : 4'd0;
    wire last_word = b128 && (bc_load == LAST_WORD_BC);

    reg  [32*NW-1:0] nw;              // next word
    reg  [4*NW-1:0]  nk;
    reg              n_eds, n_idl, n_ip, n_dl, n_under;
    reg              n_s0_tok, n_s0_mid;  // test hooks: slot 0 holds an STP word / TLP DW len-3
    reg  [10:0]      n_len, n_idx;
    reg  [PB_AW:0]   n_rp;
    reg  [LF_AW:0]   n_lfr;

    always @(*) begin : pack
        integer j;
        reg        ip, dl, fill, any, stp_u, sdp_u, nd;
        reg [10:0] len, idx;
        reg [PB_AW:0] p, a;
        reg [LF_AW:0] lfr;
        reg [35:0] w;
        ip = in_pkt; dl = cdllp; len = clen; idx = cidx; p = rp; lfr = lf_rp;
        fill = 1'b0; any = 1'b0; stp_u = 1'b0; sdp_u = 1'b0;
        nw = 0; nk = 0; n_eds = 1'b0; n_under = 1'b0; n_s0_tok = 1'b0; n_s0_mid = 1'b0;
        for (j = 0; j < NW; j = j + 1) begin
            // start a packet in this slot (Lane 4*j): whole packet buffered,
            // no Idle / PAD before it in this Symbol Time, at most one STP
            // and one SDP per Symbol Time (4.2.1.2.1, 4.2.2.3.2)
            if (!ip && !fill && !hold && ds_on && lfr != lf_wp) begin
                nd = pb_mem[p[PB_AW-1:0]][37];
                if (!(nd ? sdp_u : stp_u)) begin
                    ip = 1'b1; dl = nd; len = lf_mem[lfr[LF_AW-1:0]]; idx = 11'd0;
                    lfr = lfr + 1'b1;
                    if (nd) sdp_u = 1'b1; else stp_u = 1'b1;
                end
            end
            if (ip) begin
                a = p + idx;
                w = link_dw(pb_mem[(a - 1'b1) & (PB_D - 1)][31:0], pb_mem[a[PB_AW-1:0]][31:0],
                            pb_mem[(a + 1'b1) & (PB_D - 1)][31:0], idx, len, dl, b128);
                if ((a - rp) >= pb_cnt) n_under = 1'b1;
                if (j == 0 && !dl) begin
                    n_s0_tok = (idx == 11'd0);
                    n_s0_mid = (idx == len - 11'd3);
                end
                nw[32*j +: 32] = w[31:0];
                nk[4*j +: 4]   = w[35:32];
                any = 1'b1;
                idx = idx + 11'd1;
                if (idx == len) begin
                    ip = 1'b0; p = p + len;
                end
            end else if (b128 && last_word && hold && j == NW - 1) begin
                // EDS Token in the last DW of the Data Block
                nw[32*j +: 32] = {8'h00, 8'h90, 8'h80, 8'h1F};
                n_eds = 1'b1;
            end else begin
                // Logical Idle / IDL; PAD after a packet that ended inside this
                // Symbol Time (8b/10b, x8 and wider)
                fill = 1'b1;
                if (!b128 && any) begin
                    nw[32*j +: 32] = {4{`PCIE_K_PAD}};
                    nk[4*j +: 4]   = 4'b1111;
                end
            end
        end
        n_idl = !any && !n_eds;
        n_ip = ip; n_dl = dl; n_len = len; n_idx = idx; n_rp = p; n_lfr = lfr;
        if (flit_mode) begin
            // flit word: from the flit layer, or zeros (PL IDLE Flit / underrun)
            nw = 0; nk = 0; n_eds = 1'b0; n_idl = 1'b0; n_under = 1'b0;
            n_s0_tok = 1'b0; n_s0_mid = 1'b0;
            n_ip = in_pkt; n_dl = cdllp; n_len = clen; n_idx = cidx; n_rp = rp; n_lfr = lf_rp;
            if (fwi == 6'd0) begin
                if (fo_valid && fo_sof) nw = fo_data;
            end else if (src_fl) begin
                if (fo_valid) nw = fo_data;
                else n_under = 1'b1;
            end
        end
    end

    // at a flit boundary a word without fo_sof is dropped (resynchronize)
    assign fo_ready = flit_mode && load && ((fwi == 6'd0) ? fo_valid : src_fl);
    wire f_last  = (fwi == WPF - 1);

    // where the word stage will be after this edge
    wire       in_pkt_nx = load ? n_ip : in_pkt;
    wire       fwv_nx = load ? 1'b1 : (fw_v && ph != PH_LAST[1:0]) && ds_on;
    wire [1:0] ph_nx  = load ? 2'd0 : ph + 2'd1;
    wire [3:0] bc_nx  = load ? bc_load : bc + 4'd1;
    wire       eds_nx = load ? n_eds : fw_eds;

    // ordered set boundary inside the Data Stream: the word on the lanes
    // during the next clock is the last before the ordered set
    wire bnd8   = !b128 && fwv_nx && (ph_nx == PH_LAST[1:0]) && !in_pkt_nx;
    wire bnd128 =  b128 && fwv_nx && eds_nx && (bc_nx == 4'd15);
    // Flit Mode: the word on the lanes next clock ends a flit; at 128b/130b
    // an ordered set goes there every OSI flits, at 8b/10b when one is wanted
    wire fl_nx   = load ? f_last : fw_fl;
    wire [9:0] fcnt_nx = fcnt + ((flit_mode && load && f_last) ? 10'd1 : 10'd0);
    wire slot_nx = (fcnt_nx >= (pam4 ? 2 * OSI : OSI));
    wire bndf   = fwv_nx && (ph_nx == PH_LAST[1:0]) && fl_nx && (b128 ? slot_nx : hold);
    wire bnd    = ds_on && (flit_mode ? bndf : ((bnd8 || bnd128) && hold));

    // ---------------------------------------------------------------------
    // ordered set starts
    // ---------------------------------------------------------------------
    reg        os_start;
    reg [2:0]  os_k;
    reg        os_ctl, os_after;
    reg        os_is_req;
    reg        os_eie;                // Flit Mode 128b/130b: EIEOS ends the stream (Recovery)
    // Flit Mode: a requested Control SKP (after SDS) goes before a scheduled one
    wire req_skp = flit_mode && os_req && (os_kind == `PCIE_OS_SKP);
    always @(*) begin
        os_start = 1'b0; os_k = `PCIE_OS_SKP; os_ctl = 1'b0; os_after = 1'b0; os_is_req = 1'b0;
        os_eie = 1'b0;
        if (tx_mode != `PCIE_TXM_EI) begin
            if (ds_on) begin
                if (bnd) begin
                    os_start = 1'b1;
                    if (close_req && flit_mode && b128 && os_kind != `PCIE_OS_EIOS) begin
                        os_k = `PCIE_OS_EIEOS; os_eie = 1'b1;
                    end else if (close_req) begin
                        os_k = os_kind; os_is_req = 1'b1;
                    end else begin
                        os_k = `PCIE_OS_SKP; os_after = b128; os_ctl = pam4 || (c16 && skp_ctl_nx);
                    end
                end
            end else if (!ds_go && tx_mode == `PCIE_TXM_OS && can0) begin
                if (skp_want && !req_skp) begin
                    os_start = 1'b1; os_k = `PCIE_OS_SKP; os_ctl = pam4;
                end else if (os_req) begin
                    os_start = 1'b1; os_k = os_kind; os_is_req = 1'b1;
                    os_ctl = (pam4 || (c16 && os_skp_ctl)) && (os_kind == `PCIE_OS_SKP);
                end
            end
        end
    end

    // ---------------------------------------------------------------------
    // sequential
    // ---------------------------------------------------------------------
    wire [15:0] skp_lim  = b128 ? SKP_INT_128B * 16 : SKP_INT_8B;
    // the SKP timer stops in a 128b/130b flit stream (slots every OSI flits)
    wire        skp_stop = flit_mode && b128 && ds_on;
    wire        skp_due  = skp_en && (tx_mode != `PCIE_TXM_EI) && !skp_stop && (skp_cnt >= skp_lim - 16'd1);
    wire        skp_take = os_start && !os_is_req && (os_k == `PCIE_OS_SKP);

    always @(posedge clk) begin
        os_ack       <= 1'b0;
        skp_sent     <= 1'b0;
        err_underrun <= 1'b0;
        flit_fill    <= 1'b0;
        fidle        <= 1'b0;
        if (rst) begin
            fwi <= 6'd0; fw_fl <= 1'b0; src_fl <= 1'b0; fcnt <= 10'd0; fz <= 1'b0;
            skp_force <= 1'b0;
            in_pkt <= 1'b0; clen <= 11'd0; cidx <= 11'd0; cdllp <= 1'b0;
            fw_d <= 0; fw_k <= 0; fw_s0_mid <= 1'b0; fw_v <= 1'b0; fw_eds <= 1'b0; fw_idl <= 1'b0;
            ph <= 2'd0; bc <= 4'd0;
            ds_on <= 1'b0; ds_go <= 1'b0; mode_q <= `PCIE_TXM_EI;
            skp_pend <= 2'd0; skp_cnt <= 16'd0; skp_ctl_nx <= 1'b0;
            par_rst_at_done <= 1'b0;
            lf_rp <= 0; rp <= 0;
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
            if (tx_mode == `PCIE_TXM_EI || (os_start && (os_is_req || os_eie) && ds_on))
                ds_on <= 1'b0;

            // ---- Flit Mode word / flit position ----
            if (!ds_on || !flit_mode || (os_start && ds_on)) begin
                if (!ds_on || !flit_mode) begin fwi <= 6'd0; fw_fl <= 1'b0; end
                fcnt <= 10'd0;
            end
            if (flit_mode && load) begin
                fwi   <= f_last ? 6'd0 : fwi + 6'd1;
                fw_fl <= f_last;
                if (fwi == 6'd0) begin
                    src_fl <= fo_valid && fo_sof;
                    if (!(fo_valid && fo_sof)) flit_fill <= 1'b1;
                end
                fz    <= ((fwi == 6'd0) || fz) && (nw == 0);
                fidle <= f_last && fz && (nw == 0);
                if (!(os_start && ds_on)) fcnt <= fcnt_nx;
            end
            if (os_start && os_eie) skp_force <= 1'b1;
            else if (os_start && !ds_on && os_k == `PCIE_OS_SKP) skp_force <= 1'b0;
            if (tx_mode == `PCIE_TXM_EI) skp_force <= 1'b0;

            // ---- packet cursor and word stage ----
            if (flush) begin
                in_pkt <= 1'b0; lf_rp <= 0; rp <= 0;
            end else if (load) begin
                in_pkt <= n_ip; cdllp <= n_dl; clen <= n_len; cidx <= n_idx;
                rp <= n_rp; lf_rp <= n_lfr;
                if (n_under) err_underrun <= 1'b1;
            end

            if (load) begin
                fw_d <= nw; fw_k <= nk; fw_v <= 1'b1; fw_eds <= n_eds; fw_idl <= n_idl;
                fw_s0_mid <= n_s0_mid;
                ph <= 2'd0; bc <= bc_load;
            end else begin
                if (fw_v && ph != PH_LAST[1:0] && ds_on) ph <= ph + 2'd1;
                else fw_v <= 1'b0;
                if (fw_v) bc <= bc + 4'd1;
            end

            // ---- SKP schedule ----
            if (tx_mode == `PCIE_TXM_EI || !skp_en || skp_stop)
                skp_cnt <= 16'd0;
            else if (skp_due)
                skp_cnt <= 16'd0;
            else
                skp_cnt <= skp_cnt + 16'd1;

            if (!skp_en)
                skp_pend <= 2'd0;
            else if (skp_due && !skp_take && skp_pend != 2'd3)
                skp_pend <= skp_pend + 2'd1;
            else if (skp_take && !skp_due && skp_pend != 2'd0)
                skp_pend <= skp_pend - 2'd1;

            if (os_start) begin
                if (os_is_req) os_ack <= 1'b1;
                else begin
                    skp_sent <= 1'b1;
                    if (ds_on && c16) skp_ctl_nx <= !skp_ctl_nx;
                end
                par_rst_at_done <= !os_is_req && (os_k == `PCIE_OS_SKP) && ds_on && b128 && (c16 ? os_ctl : 1'b1);
            end
        end
    end

    assign data_active = ds_on;
    assign tx_os_busy  = busy0;
    assign tx_idle_sym = flit_mode ? fidle : (ds_on && fw_v && fw_idl);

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
                .eq_sym8(eq_sym8[8*l +: 8]), .eq_sym9(eq_sym9[7*l +: 7]), .ts1b_form(ts1b_form),
                .skp_lfsr(lfsr128), .skp_after_data(os_after),
                .skp_data_parity(par), .skp_ctl(os_ctl),
                .busy(os_busy[l]), .can_start(os_can[l]), .done(os_done[l]),
                .tx_data(o_d), .tx_datak(o_k), .tx_valid(o_v),
                .tx_block_start(o_bs), .tx_sync_hdr(o_sh));

            // byte of the word stage for this lane
            wire [5:0]  bi = ph * NUM_LANES + l;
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
            wire [7:0]  s1_d;  wire s1_v, s1_bs, s1_g; wire [1:0] s1_sh;
            reg         db_q;

            pcie_pl_scr8b #(.SCRAMBLE_EN(SCRAMBLE_EN)) u_s8 (
                .clk(clk), .rst(rst), .scr_dis(scr_dis),
                .in_valid(m_v && !b128), .in_data(m_d), .in_datak(m_k),
                .out_valid(s8_v), .out_data(s8_d), .out_datak(s8_k), .lfsr());

            pcie_pl_scr128b #(.SCRAMBLE_EN(SCRAMBLE_EN), .RX(0)) u_s128 (
                .clk(clk), .rst(rst), .pam4(pam4),
                .lane_seed(lane_seed[3*l +: 3]), .lfsr_init(lfsr_init),
                .in_valid(m_v && b128), .in_data(m_d),
                .in_block_start(m_bs), .in_sync_hdr(m_sh),
                .out_valid(s1_v), .out_data(s1_d),
                .out_block_start(s1_bs), .out_sync_hdr(s1_sh), .out_gray(s1_g),
                .lfsr(lfsr128));
            // 64.0 GT/s: Gray code the scrambled bytes (the parity above is taken before)
            wire [7:0]  g_d = s1_g ? (s1_d ^ {1'b0, s1_d[7], 1'b0, s1_d[5], 1'b0, s1_d[3], 1'b0, s1_d[1]}) : s1_d;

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

            assign lane_tx_data[8*l +: 8]       = b128 ? g_d : s8_d;
            assign lane_tx_datak[l]             = b128 ? 1'b0 : s8_k;
            assign lane_tx_valid[l]             = b128 ? s1_v : s8_v;
            assign lane_tx_block_start[l]       = b128 ? s1_bs : 1'b0;
            assign lane_tx_sync_hdr[2*l +: 2]   = b128 ? s1_sh : 2'b00;
            assign lane_tx_elec_idle[l]         = ei_q2;
        end
    endgenerate

endmodule

`default_nettype wire
