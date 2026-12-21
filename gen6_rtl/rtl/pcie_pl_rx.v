// =============================================================================
// pcie_pl_rx.v - Physical Layer receive path: lane deskew, descrambling,
//                ordered set detection, Data Stream deframing to the DL
//
//   lane_rx_* ─► [ deskew FIFOs ] ─► pcie_pl_scr8b / pcie_pl_scr128b (per lane)
//                                         │
//                       ┌─────────────────┴──────────────────┐
//                       ▼                                    ▼
//            pcie_pl_os_rx (per lane)              [ Data Stream parser ]
//            os_* to the LTSSM                     8b/10b: STP/SDP/END/EDB, idle
//                                                  128b/130b: blocks + tokens
//                                                         │
//                                                  [ beat FIFO ] ─► pl2dl_*
//
// What it does (spec 4.2.1.2, 4.2.2.2, 4.2.2.3.3, 4.2.2.3.4, 4.2.4.8, 4.2.7.2)
//   * Deskew: each lane writes its symbols into a small FIFO. Unaligned, each
//     lane drops symbols until a marker is at its head (8b/10b: COM;
//     128b/130b: block_start); when every lane shows a marker the lanes are
//     read together. A marker on some lanes but not all while aligned is a
//     deskew error: the FIFOs are emptied and alignment starts again. While
//     not aligned, a lane whose FIFO fills while a marker waits at its head
//     is emptied (that marker is older than the other lanes can reach, for
//     example after a realign that came between the lanes' markers). With
//     dsk_skp (Rx_L0s.FTS, 8b/10b) only a COM followed by SKP is a marker,
//     because FTS repeat every 4 Symbols, less than the allowed skew.
//     Maximum skew 2**DSK_AW - 1 Symbol Times.
//   * Descrambling per lane with the same blocks as the TX side.
//   * Ordered sets: pcie_pl_os_rx per lane; fields for every lane (link and
//     lane numbers, equalization symbols 6-9) and Lane 0 (the rest) go to
//     the LTSSM.
//   * 8b/10b Data Stream: Logical Idle (00h) ignored; STP ... END is a TLP,
//     SDP + 6 bytes + END a DLLP; EDB ends a nullified TLP. A K symbol or
//     length that breaks these rules is a Receiver Error (rx_err); a packet
//     already given to the DL is closed with pl2dl_err. Ordered sets
//     (COM ...) are skipped: TS1/TS2/EIEOS 16 symbols, SKP up to the last
//     SKP, EIOS/FTS 4 symbols.
//   * 128b/130b Data Stream: starts with the Data Block after an SDS. Tokens:
//     IDL, SDP, STP (Frame CRC, Frame Parity and Length 0/2-4/>1151 checked),
//     EDB (only right after a TLP: the TLP is passed on as nullified), EDS
//     (only in the last DW of a block). Block checks: Data Block after EDS,
//     Ordered Set Block without EDS, SKP followed by another Ordered Set
//     Block, Ordered Set Block after SDS, undefined sync header, block type
//     or start not the same on all lanes. Every one is a Framing Error:
//     framing_err pulses (the LTSSM goes to Recovery), the packet in
//     progress is closed with pl2dl_err, and the Data Stream stops until the
//     next SDS. After EDS a SKP keeps the Data Stream; EIOS or EIEOS ends it.
//   * DL beats as pcie_dl_rx expects: TLP {4'b0, seq, 16'h0} (keep 1100b),
//     TLP DWs, LCRC with last; DLLP DW0 then {CRC16, 16'h0} (keep 1100b)
//     with last. The DL cannot stall the PL; beats leave a small FIFO one
//     per clock.
//   * Data Parity per lane (4.2.7.2): XOR of every received Data Block byte
//     before descrambling, reset by SDS and lfsr_init, compared with the
//     parity bit of a SKP that follows a Data Block; a mismatch pulses
//     parity_err for the lane (Lane Error Status, not a Receiver Error).
//     Reset after a Standard SKP at 8.0 GT/s and after a Control SKP at
//     16.0 GT/s and up.
//   * Idle data for the LTSSM (Configuration.Idle / Recovery.Idle need
//     eight consecutive Symbol Times of Idle data): rx_sym pulses for each
//     Symbol Time that is not part of a SKP Ordered Set (8b/10b) or for
//     each Data Stream Symbol Time and each non-SKP Ordered Set Block
//     Symbol Time (128b/130b); rx_idle is set with it when every lane
//     carried Logical Idle (8b/10b 00h data outside a packet) or an IDL
//     Token (128b/130b).
//
// Simplifications / limits
//   * NUM_LANES 1, 2, 4, 8 or 16; logical lane = physical lane (lane
//     reversal is deferred, Gen6 plan G3). x8 / x16: PAD after END is
//     accepted (8b/10b), tokens may start in any Lane 4*N, and the beat FIFO
//     is 512 beats deep to absorb a packet that arrives at Link rate while
//     the DL takes one beat per clock (D13).
//   * The optional IDL-on-every-lane and STP-per-Symbol-Time checks are not
//     done.
//
// Flit Mode (Gen6 step G11, flit_mode = 1; spec 6.1 4.2.3.2, 4.2.3.3)
//   * The Data Stream is a run of 256-byte flits: byte i on Lane i mod N,
//     Symbol i div N. The bytes go out as flit words (fi_valid / fi_data /
//     fi_sof, the pcie_fl_rx layout: 4*NW bytes, byte 0 in [7:0], fi_sof on
//     the word with flit byte 0); x1 / x2 collect 4 / N Symbol Times per
//     word. Nothing is checked inside a flit (an 8b/10b error or K symbol
//     is passed on as a byte: the FEC / CRC of the flit layer decide).
//     pl2dl_* stay idle.
//   * 8b/10b: at a flit boundary a COM on Lane 0 starts an ordered set
//     (skipped as in Non-Flit Mode), any other symbol starts a flit. So the
//     stream starts after the last TS2 and SKPs sit between flits.
//   * 128b/130b: SDS, then a SKP Ordered Set Block (the Control SKP), then
//     the stream starts with byte 0 of a flit in the next Data Block. In
//     the stream an Ordered Set Block is only allowed at a flit boundary:
//     SKP keeps the stream, EIOS / EIEOS end it; anything else, a Data
//     Block right after SDS, or an Ordered Set Block inside a flit is a
//     Framing Error. No EDS. Data Parity: compared on every SKP after a
//     Data Block, reset after a Control SKP (all 128b/130b rates).
//   * rx_sym pulses once per flit received, with rx_idle when all 256 bytes
//     were 0 (an IDLE Flit): the LTSSM counts consecutive IDLE Flits.
//     Non-SKP ordered set Symbol Times pulse rx_sym without rx_idle as in
//     Non-Flit Mode.
//
// 64.0 GT/s, 1b/1b (Gen6 step G12; spec 6.1 4.2.3.1, 4.2.3.2)
//   * Each lane goes through pcie_pl_rx1b first: block alignment on the
//     EIEOS, 1b/1b ordered set rules (5 of 8 bytes, Symbol 0 or 8), the
//     variable-length SKP, the SDS sequence and the Flit Mode ordered set
//     schedule (2 x FLIT_OS_INT flits). It hands on 128b/130b-style
//     blocks, so everything after the deskew FIFOs works as at 32.0 GT/s
//     in Flit Mode. lane_rx_block_start / lane_rx_sync_hdr are not used
//     (there is no sync header on the wire).
//   * Gray decoding before descrambling (pcie_pl_scr128b RX = 1); Data
//     Parity over the Gray-decoded, still scrambled bytes (4.2.8.3).
//   * The two SDS blocks of the SDS sequence are accepted back to back.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_rx #(
    parameter NUM_LANES   = 1,        // 1, 2, 4, 8 or 16
    parameter SCRAMBLE_EN = 1,
    parameter DSK_AW      = 3,        // deskew FIFO 2**DSK_AW symbols per lane
    parameter FLIT_OS_INT = 0         // Flit Mode 128b/130b flits between ordered sets (0 = Table 4-21); 1b/1b twice
) (
    input  wire                     clk,
    input  wire                     rst,

    // ---- control ----
    input  wire [2:0]               rate,
    input  wire                     scr_dis,
    input  wire [3*NUM_LANES-1:0]   lane_seed,
    input  wire                     lfsr_init,
    input  wire                     realign,        // drop deskew lock (e.g. new training)
    input  wire                     dsk_skp,        // 8b/10b: lock only on a SKP Ordered Set (Rx_L0s.FTS)
    input  wire                     flit_mode,      // Gen6: Data Stream in Flit Mode

    // ---- lane interface ----
    input  wire [8*NUM_LANES-1:0]   lane_rx_data,
    input  wire [NUM_LANES-1:0]     lane_rx_datak,
    input  wire [NUM_LANES-1:0]     lane_rx_valid,
    input  wire [NUM_LANES-1:0]     lane_rx_block_start,
    input  wire [2*NUM_LANES-1:0]   lane_rx_sync_hdr,

    // ---- ordered sets to the LTSSM ----
    output wire [NUM_LANES-1:0]     os_valid,
    output wire [3*NUM_LANES-1:0]   os_kind,
    output wire [NUM_LANES-1:0]     os_ok,
    output wire [NUM_LANES-1:0]     os_bad,
    output wire [8*NUM_LANES-1:0]   os_link,
    output wire [NUM_LANES-1:0]     os_link_pad,
    output wire [8*NUM_LANES-1:0]   os_lane,
    output wire [NUM_LANES-1:0]     os_lane_pad,
    output wire [7:0]               os_n_fts,       // Lane 0
    output wire [7:0]               os_rate_id,
    output wire [7:0]               os_train_ctl,
    output wire [NUM_LANES-1:0]     os_ts_eq,       // per Lane
    output wire [8*NUM_LANES-1:0]   os_sym6,        // per Lane (equalization fields)
    output wire [8*NUM_LANES-1:0]   os_sym7,
    output wire [8*NUM_LANES-1:0]   os_sym8,
    output wire [8*NUM_LANES-1:0]   os_sym9,

    // ---- to the DL ----
    output reg                      pl2dl_valid,
    output reg  [31:0]              pl2dl_data,
    output reg  [3:0]               pl2dl_keep,
    output reg                      pl2dl_last,
    output reg                      pl2dl_is_dllp,
    output reg                      pl2dl_err,
    output reg                      pl2dl_nullified,

    // ---- to the flit layer (Flit Mode) ----
    output reg                      fi_valid,
    output reg  [32*((NUM_LANES >= 4) ? NUM_LANES / 4 : 1)-1:0] fi_data,
    output reg                      fi_sof,

    // ---- status ----
    output reg                      aligned,        // lanes deskewed
    output reg                      ds_active,      // 128b/130b Data Stream running
    output reg                      framing_err,    // pulse (128b/130b)
    output reg                      rx_err,         // pulse: Receiver Error
    output reg                      deskew_err,     // pulse
    output reg  [NUM_LANES-1:0]     parity_err,     // pulse per lane
    output reg                      rx_sym,         // pulse: one Symbol Time of the stream seen
    output reg                      rx_idle         // with rx_sym: it was Idle data on all lanes
);

    // ---------------------------------------------------------------------
    // parameter check
    // ---------------------------------------------------------------------
    generate
        if (NUM_LANES != 1 && NUM_LANES != 2 && NUM_LANES != 4 &&
            NUM_LANES != 8 && NUM_LANES != 16) begin : g_bad
            pcie_param_error_PL_RX_NUM_LANES_1_2_4_8_16_only u_err ();
        end
    endgenerate

    // beat FIFO to the DL: x1-x4 give at most about one beat per clock; x8 /
    // x16 deliver a packet at Link rate (up to NUM_LANES / 4 + 1 beats per
    // clock) while the DL takes one, so the FIFO holds a whole burst
    localparam BF_AW = (NUM_LANES >= 8) ? 9 : 3;
    localparam BF_D  = 1 << BF_AW;
    localparam NW    = (NUM_LANES >= 4) ? NUM_LANES / 4 : 1;

    wire b128 = (rate >= `PCIE_RATE_8G);
    wire pam4 = (rate == `PCIE_RATE_64G);
    reg  [2:0] rate_q;

    // =====================================================================
    // 64.0 GT/s: 1b/1b front end per lane (block alignment, ordered sets)
    // =====================================================================
    wire [8*NUM_LANES-1:0] x_d;
    wire [NUM_LANES-1:0]   x_v, x_bs;
    wire [2*NUM_LANES-1:0] x_sh;
    wire [2*NUM_LANES-1:0] x_ph;
    wire [NUM_LANES-1:0]   x_se;
    wire [8*NUM_LANES-1:0] in_d  = pam4 ? x_d  : lane_rx_data;
    wire [NUM_LANES-1:0]   in_v  = pam4 ? x_v  : lane_rx_valid;
    wire [NUM_LANES-1:0]   in_k  = pam4 ? {NUM_LANES{1'b0}} : lane_rx_datak;
    wire [NUM_LANES-1:0]   in_bs = pam4 ? x_bs : lane_rx_block_start;
    wire [2*NUM_LANES-1:0] in_sh = pam4 ? x_sh : lane_rx_sync_hdr;
    genvar xl;
    generate
        for (xl = 0; xl < NUM_LANES; xl = xl + 1) begin : g_x1b
            pcie_pl_rx1b #(.NUM_LANES(NUM_LANES), .FLIT_OS_INT(FLIT_OS_INT)) u_x (
                .clk(clk), .rst(rst || realign || !pam4 || rate != rate_q),
                .in_valid(lane_rx_valid[xl]), .in_data(lane_rx_data[8*xl +: 8]),
                .out_valid(x_v[xl]), .out_data(x_d[8*xl +: 8]),
                .out_block_start(x_bs[xl]), .out_sync_hdr(x_sh[2*xl +: 2]),
                .phase(x_ph[2*xl +: 2]), .slot_err(x_se[xl]));
        end
    endgenerate

    // =====================================================================
    // deskew
    // =====================================================================
    localparam DD = 1 << DSK_AW;
    wire [NUM_LANES-1:0] h_v, h_mark, h_full, h_wait;
    wire                 all_v    = &h_v;
    wire                 all_mark = &h_mark;
    reg                  dsk_flush;       // empty all deskew FIFOs (after a deskew error)
    wire [12*NUM_LANES-1:0] h_e;          // {sh, bs, k, data} at each head
    reg  [NUM_LANES-1:0] rd;              // pop per lane
    reg                  a_v;             // aligned output stage
    reg  [12*NUM_LANES-1:0] a_e;
    reg  [NUM_LANES-1:0] ovf;

    genvar l;
    generate
        for (l = 0; l < NUM_LANES; l = l + 1) begin : g_dsk
            reg [11:0]     mem [0:DD-1];
            reg [DSK_AW:0] wp, rp;
            wire           full = (wp[DSK_AW] != rp[DSK_AW]) && (wp[DSK_AW-1:0] == rp[DSK_AW-1:0]);
            assign h_v[l] = (wp != rp);
            assign h_full[l] = full;
            assign h_e[12*l +: 12] = mem[rp[DSK_AW-1:0]];
            // 8b/10b with dsk_skp: only a COM followed by SKP is a marker (the
            // FTS repeat every 4 symbols, less than the allowed skew); a COM
            // whose next symbol has not arrived yet holds the lane (h_wait)
            wire [11:0]    nx  = mem[rp[DSK_AW-1:0] + 1'b1];
            wire           n2  = ((wp - rp) >= 2);
            wire           com = h_v[l] && h_e[12*l + 8] && h_e[12*l +: 8] == `PCIE_K_COM;
            assign h_mark[l] = h_v[l] && (b128 ? h_e[12*l + 9] :
                               (com && (!dsk_skp || aligned || (n2 && nx[8] && nx[7:0] == `PCIE_K_SKP))));
            assign h_wait[l] = !b128 && dsk_skp && !aligned && com && !n2;
            always @(posedge clk) begin
                ovf[l] <= 1'b0;
                if (rst || realign || rate != rate_q || dsk_flush) begin
                    wp <= 0; rp <= 0;
                end else begin
                    if (in_v[l]) begin
                        if (full) ovf[l] <= 1'b1;
                        else begin
                            mem[wp[DSK_AW-1:0]] <= {in_sh[2*l +: 2], in_bs[l],
                                                    in_k[l], in_d[8*l +: 8]};
                            wp <= wp + 1'b1;
                        end
                    end
                    if (!aligned && full && h_mark[l] && !(all_v && all_mark))
                        rp <= wp;             // stale marker: more skew than the FIFO, empty the lane
                    else if (rd[l]) rp <= rp + 1'b1;
                end
            end
        end
    endgenerate

    wire any_mark = |(h_mark & h_v);

    always @(*) begin
        if (!aligned)
            rd = h_v & ~h_mark & ~h_wait | ((all_v && all_mark) ? {NUM_LANES{1'b1}} : {NUM_LANES{1'b0}});
        else
            rd = all_v ? {NUM_LANES{1'b1}} : {NUM_LANES{1'b0}};
    end

    always @(posedge clk) begin
        deskew_err <= 1'b0;
        dsk_flush  <= 1'b0;
        rate_q <= rate;
        if (rst || realign || rate != rate_q) begin
            aligned <= 1'b0;
            dsk_flush <= 1'b0;
            a_v <= 1'b0;
            a_e <= 0;
        end else begin
            a_v <= 1'b0;
            if (!aligned) begin
                if (all_v && all_mark) begin
                    aligned <= 1'b1;
                    a_v <= 1'b1; a_e <= h_e;
                end
            end else if (|ovf || (all_v && any_mark && !all_mark)) begin
                aligned <= 1'b0;
                deskew_err <= 1'b1;
                dsk_flush  <= 1'b1;
            end else if (all_v) begin
                a_v <= 1'b1; a_e <= h_e;
            end
        end
    end

    // =====================================================================
    // descramble + ordered set parse, per lane
    // =====================================================================
    wire [8*NUM_LANES-1:0]  d_d;
    wire [NUM_LANES-1:0]    d_k, d_bs, d_vl;
    wire [2*NUM_LANES-1:0]  d_sh;
    reg  [8*NUM_LANES-1:0]  raw_q;        // scrambled bytes, aligned with d_*
    wire [NUM_LANES-1:0]    sk_ctl;
    wire [24*NUM_LANES-1:0] sk_tail;

    generate
        for (l = 0; l < NUM_LANES; l = l + 1) begin : g_lane
            wire [7:0] i_d  = a_e[12*l +: 8];
            wire       i_k  = a_e[12*l + 8];
            wire       i_bs = a_e[12*l + 9];
            wire [1:0] i_sh = a_e[12*l + 10 +: 2];
            wire [7:0] s8_d, s1_d;
            wire       s8_k, s8_v, s1_v, s1_bs;
            wire [1:0] s1_sh;
            wire [7:0] n_fts, rate_id, tctl;
            wire [2:0] skp_len;

            pcie_pl_scr8b #(.SCRAMBLE_EN(SCRAMBLE_EN)) u_s8 (
                .clk(clk), .rst(rst), .scr_dis(scr_dis),
                .in_valid(a_v && !b128), .in_data(i_d), .in_datak(i_k),
                .out_valid(s8_v), .out_data(s8_d), .out_datak(s8_k), .lfsr());
            pcie_pl_scr128b #(.SCRAMBLE_EN(SCRAMBLE_EN), .RX(1)) u_s128 (
                .clk(clk), .rst(rst), .pam4(pam4), .lane_seed(lane_seed[3*l +: 3]), .lfsr_init(lfsr_init),
                .in_valid(a_v && b128), .in_data(i_d),
                .in_block_start(i_bs), .in_sync_hdr(i_sh),
                .out_valid(s1_v), .out_data(s1_d),
                .out_block_start(s1_bs), .out_sync_hdr(s1_sh), .out_gray(), .lfsr());

            assign d_vl[l]        = b128 ? s1_v : s8_v;
            assign d_d[8*l +: 8]  = b128 ? s1_d : s8_d;
            assign d_k[l]         = b128 ? 1'b0 : s8_k;
            assign d_bs[l]        = b128 ? s1_bs : 1'b0;
            assign d_sh[2*l +: 2] = s1_sh;
            // Data Parity input: scrambled bytes, Gray-decoded at 64.0 GT/s
            always @(posedge clk) raw_q[8*l +: 8] <= pam4 ? (i_d ^ {1'b0, i_d[7], 1'b0, i_d[5], 1'b0, i_d[3], 1'b0, i_d[1]}) : i_d;

            pcie_pl_os_rx u_os (
                .clk(clk), .rst(rst), .rate(rate),
                .rx_valid(d_vl[l]), .rx_data(d_d[8*l +: 8]), .rx_datak(d_k[l]),
                .rx_block_start(d_bs[l]), .rx_sync_hdr(d_sh[2*l +: 2]),
                .os_valid(os_valid[l]), .os_kind(os_kind[3*l +: 3]), .os_ok(os_ok[l]),
                .os_bad(os_bad[l]),
                .os_link(os_link[8*l +: 8]), .os_link_pad(os_link_pad[l]),
                .os_lane(os_lane[8*l +: 8]), .os_lane_pad(os_lane_pad[l]),
                .os_n_fts(n_fts), .os_rate_id(rate_id), .os_train_ctl(tctl),
                .os_ts_eq(os_ts_eq[l]), .os_sym6(os_sym6[8*l +: 8]), .os_sym7(os_sym7[8*l +: 8]),
                .os_sym8(os_sym8[8*l +: 8]), .os_sym9(os_sym9[8*l +: 8]),
                .os_skp_len(skp_len), .os_skp_tail(sk_tail[24*l +: 24]),
                .os_skp_ctl(sk_ctl[l]));

            if (l == 0) begin : g_l0
                assign os_n_fts = n_fts;  assign os_rate_id = rate_id;
                assign os_train_ctl = tctl;
            end
        end
    endgenerate

    wire d_v = d_vl[0];

    // =====================================================================
    // Data Stream parser (all lanes of one Symbol Time per clock)
    // =====================================================================
    // 8b/10b states
    localparam S_IDLE = 4'd0, S_TLP8 = 4'd1, S_DLLP8 = 4'd2,
    // 128b/130b states
               T_TOK = 4'd3, T_TLP = 4'd4, T_SDP = 4'd5, T_DLLP = 4'd6, T_EDB = 4'd7;

    reg  [3:0]  pst;
    reg  [31:0] acc;
    reg  [2:0]  an;                       // bytes in acc
    reg         first;                    // 8b/10b TLP: seq bytes not yet passed
    reg         opened;                   // DL has seen the first beat of the packet
    reg         pend_v;                   // DW held until we know if it is the last
    reg  [31:0] pend;
    reg  [10:0] dwleft;                   // 128b/130b TLP DWs still to come
    reg  [1:0]  tn;                       // token bytes collected
    reg  [23:0] tokb;                     // token bytes 0-2
    reg  [3:0]  tok_pos;                  // Symbol Time of token byte 0 (for EDS)
    reg  [3:0]  tok_lane;
    reg         hold_v;                   // 128b/130b: TLP last DW waiting for EDB check
    reg  [31:0] hold_d;
    reg  [1:0]  edb_n;

    // 8b/10b ordered set skipping
    reg         os8;
    reg  [4:0]  os8_i;
    reg  [4:0]  os8_len;
    reg         os8_skp;

    // 128b/130b block state
    reg  [4:0]  blk_i;
    reg         cur_data;                 // current block is a Data Block
    reg         ds;                       // Data Stream running (ds_active)
    reg         eds_seen, sds_next, skp_next;
    reg         blk_skp;                  // current block is a SKP Ordered Set
    reg  [NUM_LANES-1:0] par;

    // Flit Mode
    reg  [7:0]  fb;                       // flit byte index of the next byte
    reg  [5:0]  fwn;                      // bytes in the word being collected
    reg  [32*NW-1:0] fwacc;
    reg         fwsof;
    reg         fzero;                    // flit all zero so far

    // beat FIFO {dllp, last, err, nullified, keep, data}
    reg  [39:0] bf [0:BF_D-1];
    reg  [BF_AW:0] bwp, brp;
    reg         bf_ovf;                   // sticky: beat FIFO overflow (test hook, should never set)

    // scratch (blocking, this always block only)
    reg  [3:0]  w;
    reg         fe, re;
    reg  [5:0]  ic;                       // lanes with Idle data this Symbol Time
    reg  [10:0] L;
    reg  [3:0]  c;
    reg  [7:0]  b;
    reg         k;
    integer     i;

    task push;
        input [31:0] d; input [3:0] kp; input lst; input dl; input er; input nu;
        begin
            if (bwp - brp == BF_D) bf_ovf = 1'b1;
            bf[bwp[BF_AW-1:0]] = {dl, lst, er, nu, kp, d};
            bwp = bwp + 1'b1;
        end
    endtask

    // close a packet the DL has already seen, marked bad
    task abort_pkt;
        begin
            if (hold_v) begin push(hold_d, 4'b1111, 1'b1, 1'b0, 1'b1, 1'b0); hold_v = 1'b0; end
            else if (opened) push(pend_v ? pend : acc, 4'b1111, 1'b1, 1'b0, 1'b1, 1'b0);
            opened = 1'b0; pend_v = 1'b0; an = 3'd0;
            pst = S_IDLE;
        end
    endtask

    // ---- Flit Mode: one flit byte ----
    task fbyte;
        input [7:0] bb;
        begin
            if (fwn == 6'd0) fwsof = (fb == 8'd0);
            fwacc[8*fwn +: 8] = bb;
            fzero = ((fb == 8'd0) || fzero) && (bb == 8'h00);
            fwn = fwn + 6'd1;
            if (fwn == 4 * NW) begin
                fi_valid <= 1'b1; fi_data <= fwacc; fi_sof <= fwsof;
                fwn = 6'd0;
            end
            fb = fb + 8'd1;
            if (fb == 8'd0) begin
                rx_sym  <= 1'b1;            // one flit
                rx_idle <= fzero;           // IDLE Flit
            end
        end
    endtask

    task release_hold;
        begin
            if (hold_v) begin push(hold_d, 4'b1111, 1'b1, 1'b0, 1'b0, 1'b0); hold_v = 1'b0; end
        end
    endtask

    // ---- 8b/10b: one symbol ----
    task sym8;
        input [7:0] bb; input kk;
        begin
            case (pst)
            S_IDLE: begin
                if (kk && bb == `PCIE_K_STP) begin
                    pst = S_TLP8; an = 3'd0; first = 1'b1; opened = 1'b0; pend_v = 1'b0;
                end else if (kk && bb == `PCIE_K_SDP) begin
                    pst = S_DLLP8; an = 3'd0; pend_v = 1'b0; opened = 1'b0;
                end else if (kk && bb == `PCIE_K_PAD)
                    ;                       // PAD after END, x8 and wider (4.2.1.2.1)
                else if (kk || bb != 8'h00)
                    re = 1'b1;
            end
            S_TLP8: begin
                if (!kk) begin
                    acc = {acc[23:0], bb}; an = an + 3'd1;
                    if (first && an == 3'd2) begin
                        push({acc[15:0], 16'h0}, 4'b1100, 1'b0, 1'b0, 1'b0, 1'b0);
                        first = 1'b0; opened = 1'b1; an = 3'd0;
                    end else if (!first && an == 3'd4) begin
                        if (pend_v) push(pend, 4'b1111, 1'b0, 1'b0, 1'b0, 1'b0);
                        pend = acc; pend_v = 1'b1; an = 3'd0;
                    end
                end else if (bb == `PCIE_K_END || bb == `PCIE_K_EDB) begin
                    if (pend_v && an == 3'd0 && !first) begin
                        push(pend, 4'b1111, 1'b1, 1'b0, 1'b0, bb == `PCIE_K_EDB);
                        opened = 1'b0; pend_v = 1'b0; pst = S_IDLE;
                    end else begin
                        re = 1'b1; abort_pkt;
                    end
                end else begin
                    re = 1'b1; abort_pkt;
                end
            end
            S_DLLP8: begin
                if (!kk) begin
                    acc = {acc[23:0], bb}; an = an + 3'd1;
                    if (an == 3'd4 && !pend_v) begin pend = acc; pend_v = 1'b1; an = 3'd0; end
                    else if (pend_v && an > 3'd2) begin re = 1'b1; pst = S_IDLE; pend_v = 1'b0; end
                end else if (bb == `PCIE_K_END && pend_v && an == 3'd2) begin
                    push(pend, 4'b1111, 1'b0, 1'b1, 1'b0, 1'b0);
                    push({acc[15:0], 16'h0}, 4'b1100, 1'b1, 1'b1, 1'b0, 1'b0);
                    pend_v = 1'b0; pst = S_IDLE;
                end else begin
                    re = 1'b1; pend_v = 1'b0; pst = S_IDLE;
                end
            end
            default: pst = S_IDLE;
            endcase
        end
    endtask

    // ---- 128b/130b: one Data Stream byte at position (symbol time st, lane ln) ----
    task byte128;
        input [7:0] bb; input [3:0] st; input [3:0] ln;
        begin
            case (pst)
            S_IDLE: begin
                if (hold_v && bb != `PCIE_TOK_EDB) release_hold;
                if (bb == `PCIE_TOK_IDL) ;
                else if (bb == `PCIE_TOK_SDP0) pst = T_SDP;
                else if (bb == `PCIE_TOK_EDB) begin
                    if (hold_v) begin
                        push(hold_d, 4'b1111, 1'b1, 1'b0, 1'b0, 1'b1);
                        hold_v = 1'b0; edb_n = 2'd1; pst = T_EDB;
                    end else fe = 1'b1;
                end else if (bb[3:0] == 4'hF) begin
                    tokb = {16'd0, bb}; tn = 2'd1; tok_pos = st; tok_lane = ln; pst = T_TOK;
                end else fe = 1'b1;
            end
            T_TOK: begin
                if (tn != 2'd3) begin
                    tokb = tokb | ({16'd0, bb} << (8 * tn)); tn = tn + 2'd1;
                end else begin
                    // tokb = {byte2, byte1, byte0}, bb = byte 3
                    if (tokb == 24'h90801F && bb == 8'h00) begin
                        // EDS: must be the last DW of the block
                        if (tok_pos * NUM_LANES + tok_lane != 16 * NUM_LANES - 4) fe = 1'b1;
                        else eds_seen = 1'b1;
                        pst = S_IDLE;
                    end else begin
                        L = {tokb[14:8], tokb[7:4]};
                        c[0] = L[10]^L[7]^L[6]^L[4]^L[2]^L[1]^L[0];
                        c[1] = L[10]^L[9]^L[7]^L[5]^L[4]^L[3]^L[2];
                        c[2] = L[9]^L[8]^L[6]^L[4]^L[3]^L[2]^L[1];
                        c[3] = L[8]^L[7]^L[5]^L[3]^L[2]^L[1]^L[0];
                        if (tokb[23:20] != c || tokb[15] != ^{L, c} ||
                            L == 11'd0 || L == 11'd1 || (L >= 11'd2 && L <= 11'd4) || L > 11'd1151)
                            fe = 1'b1;
                        else begin
                            push({4'h0, tokb[19:16], bb, 16'h0}, 4'b1100, 1'b0, 1'b0, 1'b0, 1'b0);
                            opened = 1'b1; dwleft = L - 11'd1; an = 3'd0; pst = T_TLP;
                        end
                    end
                end
            end
            T_TLP: begin
                acc = {acc[23:0], bb}; an = an + 3'd1;
                if (an == 3'd4) begin
                    an = 3'd0; dwleft = dwleft - 11'd1;
                    if (dwleft == 11'd0) begin
                        hold_d = acc; hold_v = 1'b1; opened = 1'b0; pst = S_IDLE;
                    end else
                        push(acc, 4'b1111, 1'b0, 1'b0, 1'b0, 1'b0);
                end
            end
            T_SDP: begin
                if (bb == `PCIE_TOK_SDP1) begin pst = T_DLLP; an = 3'd0; pend_v = 1'b0; end
                else fe = 1'b1;
            end
            T_DLLP: begin
                acc = {acc[23:0], bb}; an = an + 3'd1;
                if (!pend_v && an == 3'd4) begin pend = acc; pend_v = 1'b1; an = 3'd0; end
                else if (pend_v && an == 3'd2) begin
                    push(pend, 4'b1111, 1'b0, 1'b1, 1'b0, 1'b0);
                    push({acc[15:0], 16'h0}, 4'b1100, 1'b1, 1'b1, 1'b0, 1'b0);
                    pend_v = 1'b0; pst = S_IDLE;
                end
            end
            T_EDB: begin
                if (bb != `PCIE_TOK_EDB) fe = 1'b1;
                edb_n = edb_n + 2'd1;
                if (edb_n == 2'd0) pst = S_IDLE;
            end
            default: pst = S_IDLE;
            endcase
        end
    endtask

    always @(posedge clk) begin
        framing_err <= 1'b0;
        rx_err      <= 1'b0;
        parity_err  <= {NUM_LANES{1'b0}};
        pl2dl_valid <= 1'b0;
        rx_sym      <= 1'b0;
        rx_idle     <= 1'b0;
        fi_valid    <= 1'b0;
        if (rst || !aligned) begin
            pst = S_IDLE; acc = 32'd0; an = 3'd0; first = 1'b0; opened = 1'b0;
            pend_v = 1'b0; pend = 32'd0; dwleft = 11'd0; tn = 2'd0; tokb = 24'd0;
            tok_pos = 4'd0; tok_lane = 4'd0; hold_v = 1'b0; hold_d = 32'd0; edb_n = 2'd0;
            os8 = 1'b0; os8_i = 5'd0; os8_len = 5'd0; os8_skp = 1'b0;
            blk_i = 5'd16; cur_data = 1'b0; eds_seen = 1'b0; sds_next = 1'b0;
            skp_next = 1'b0; ds = 1'b0; blk_skp = 1'b0;
            par = {NUM_LANES{1'b0}};
            fb = 8'd0; fwn = 6'd0; fwsof = 1'b0; fzero = 1'b0;
            ds_active <= 1'b0;
            if (rst) begin
                bwp = 0; brp = 0; bf_ovf = 1'b0;
                pl2dl_data <= 32'd0; pl2dl_keep <= 4'd0; pl2dl_last <= 1'b0;
                pl2dl_is_dllp <= 1'b0; pl2dl_err <= 1'b0; pl2dl_nullified <= 1'b0;
                fwacc = 0; fi_data <= 0; fi_sof <= 1'b0;
            end
        end else begin
            fe = 1'b0; re = 1'b0;

            // ---------------- Data Parity check / reset (SKP results) ----------------
            for (i = 0; i < NUM_LANES; i = i + 1) begin
                if (lfsr_init) par[i] = 1'b0;
                else if (os_valid[i] && os_kind[3*i +: 3] == `PCIE_OS_SKP && b128 && skp_next) begin
                    if (sk_tail[24*i + 23] != par[i]) parity_err[i] <= 1'b1;
                    if (flit_mode ? sk_ctl[i] :
                        ((rate == `PCIE_RATE_8G && !sk_ctl[i]) || (rate >= `PCIE_RATE_16G && sk_ctl[i])))
                        par[i] = 1'b0;
                end
            end

            if (d_v && !b128) begin
                // ======================= 8b/10b =======================
                if (os8) begin
                    os8_i = os8_i + 5'd1;
                    if (os8_i == 5'd1) begin
                        if (d_k[0] && d_d[7:0] == `PCIE_K_SKP) os8_skp = 1'b1;
                        else if (d_k[0] && (d_d[7:0] == `PCIE_K_IDL || d_d[7:0] == `PCIE_K_FTS)) os8_len = 5'd4;
                        else os8_len = 5'd16;
                    end
                    if (os8_skp) begin
                        if (!(d_k[0] && d_d[7:0] == `PCIE_K_SKP)) begin
                            // first symbol after the SKPs: back in the Data Stream
                            os8 = 1'b0; os8_skp = 1'b0;
                        end else if (os8_i == 5'd5) begin
                            os8 = 1'b0; os8_skp = 1'b0;
                            os8_i = 5'd31;      // marks "this symbol consumed"
                        end
                    end else if (os8_i == os8_len - 5'd1) begin
                        os8 = 1'b0;
                        os8_i = 5'd31;
                    end
                end
                if (!os8 && os8_i != 5'd31 && d_k[0] && d_d[7:0] == `PCIE_K_COM &&
                    (!flit_mode || fb == 8'd0)) begin
                    if (pst != S_IDLE) begin re = 1'b1; abort_pkt; end
                    os8 = 1'b1; os8_i = 5'd0; os8_skp = 1'b0; os8_len = 5'd16;
                end
                if (!os8 && os8_i != 5'd31 && flit_mode) begin
                    for (i = 0; i < NUM_LANES; i = i + 1)
                        fbyte(d_d[8*i +: 8]);
                end else if (!os8 && os8_i != 5'd31) begin
                    ic = 6'd0;
                    for (i = 0; i < NUM_LANES; i = i + 1) begin
                        if (pst == S_IDLE && !d_k[i] && d_d[8*i +: 8] == 8'h00) ic = ic + 6'd1;
                        sym8(d_d[8*i +: 8], d_k[i]);
                    end
                    rx_sym  <= 1'b1;
                    rx_idle <= (ic == NUM_LANES);
                end else if (!os8_skp) begin
                    rx_sym  <= 1'b1;            // ordered set Symbol Time (not SKP)
                end
                if (os8_i == 5'd31) os8_i = 5'd0;
            end else if (d_v && b128) begin
                // ======================= 128b/130b =======================
                if (d_bs[0]) begin
                    for (i = 0; i < NUM_LANES; i = i + 1)
                        if (!d_bs[i] || d_sh[2*i +: 2] != d_sh[1:0]) fe = fe | ds | sds_next;
                    blk_i = 5'd0;
                    blk_skp = (d_sh[1:0] == `PCIE_SH_OS) &&
                              (d_d[7:0] == `PCIE_OS128_SKP || d_d[7:0] == `PCIE_OS128_SKP32);
                    if (d_sh[1:0] == `PCIE_SH_DATA && flit_mode) begin
                        // Flit Mode: a Control SKP must come between SDS and the stream
                        if (sds_next) begin fe = 1'b1; sds_next = 1'b0; end
                        cur_data = 1'b1;
                        skp_next = 1'b0;
                    end else if (d_sh[1:0] == `PCIE_SH_OS && flit_mode) begin
                        skp_next = 1'b0;
                        if (sds_next) begin
                            if (blk_skp) begin
                                sds_next = 1'b0;
                                ds = 1'b1; fb = 8'd0; fwn = 6'd0;   // stream starts after this SKP
                            end else if (!(pam4 && d_d[7:0] == `PCIE_OS128_SDS)) begin
                                sds_next = 1'b0; fe = 1'b1;         // (1b/1b: second SDS of the sequence)
                            end
                        end else if (ds) begin
                            if (fb != 8'd0 || fwn != 6'd0) fe = 1'b1;   // inside a flit
                            else if (blk_skp) skp_next = cur_data;
                            else if (d_d[7:0] == `PCIE_OS128_EIOS || d_d[7:0] == `PCIE_OS128_EIEOS)
                                ds = 1'b0;
                            else fe = 1'b1;
                        end
                        if (d_d[7:0] == `PCIE_OS128_SDS) begin
                            sds_next = 1'b1;
                            for (i = 0; i < NUM_LANES; i = i + 1) par[i] = 1'b0;
                        end
                        eds_seen = 1'b0;
                        cur_data = 1'b0;
                    end else if (d_sh[1:0] == `PCIE_SH_DATA) begin
                        if (ds && eds_seen) fe = 1'b1;
                        if (sds_next) begin ds = 1'b1; sds_next = 1'b0; end
                        cur_data = 1'b1;
                        skp_next = 1'b0;
                    end else if (d_sh[1:0] == `PCIE_SH_OS) begin
                        if (sds_next) begin fe = 1'b1; sds_next = 1'b0; end
                        skp_next = 1'b0;
                        if (ds) begin
                            release_hold;
                            if (pst != S_IDLE || !eds_seen || !cur_data) fe = 1'b1;
                            else if (d_d[7:0] == `PCIE_OS128_SKP || d_d[7:0] == `PCIE_OS128_SKP32)
                                skp_next = 1'b1;
                            else if (d_d[7:0] == `PCIE_OS128_EIOS || d_d[7:0] == `PCIE_OS128_EIEOS)
                                ds = 1'b0;
                            else fe = 1'b1;
                        end
                        if (d_d[7:0] == `PCIE_OS128_SDS) begin
                            sds_next = 1'b1;
                            for (i = 0; i < NUM_LANES; i = i + 1) par[i] = 1'b0;
                        end
                        eds_seen = 1'b0;
                        cur_data = 1'b0;
                    end else begin
                        fe = fe | ds;                  // undefined sync header
                        cur_data = 1'b0;
                    end
                end
                if (blk_i < 5'd16) begin
                    if (cur_data) begin
                        for (i = 0; i < NUM_LANES; i = i + 1)
                            par[i] = par[i] ^ (^raw_q[8*i +: 8]);
                        if (ds && flit_mode) begin
                            for (i = 0; i < NUM_LANES; i = i + 1)
                                fbyte(d_d[8*i +: 8]);
                        end else if (ds && !eds_seen) begin
                            ic = 6'd0;
                            for (i = 0; i < NUM_LANES; i = i + 1)
                                if (!fe && !eds_seen) begin
                                    if (pst == S_IDLE && d_d[8*i +: 8] == `PCIE_TOK_IDL) ic = ic + 6'd1;
                                    byte128(d_d[8*i +: 8], blk_i[3:0], i[3:0]);
                                end
                            rx_sym  <= 1'b1;
                            rx_idle <= (ic == NUM_LANES);
                        end
                    end else if (!blk_skp) begin
                        rx_sym <= 1'b1;                // ordered set Symbol Time (not SKP)
                    end
                    blk_i = blk_i + 5'd1;
                end
            end

            if (fe) begin
                framing_err <= 1'b1;
                rx_err      <= 1'b1;
                abort_pkt;
                ds = 1'b0; sds_next = 1'b0; eds_seen = 1'b0; skp_next = 1'b0;
                fb = 8'd0; fwn = 6'd0;
            end
            if (!ds && b128) begin fb = 8'd0; fwn = 6'd0; end
            if (re) rx_err <= 1'b1;
            ds_active <= ds;
        end

        // ---------------- beat FIFO to the DL ----------------
        if (!rst && bwp != brp) begin
            {pl2dl_is_dllp, pl2dl_last, pl2dl_err, pl2dl_nullified, pl2dl_keep, pl2dl_data} <= bf[brp[BF_AW-1:0]];
            pl2dl_valid <= 1'b1;
            brp = brp + 1'b1;
        end
    end

endmodule

`default_nettype wire
