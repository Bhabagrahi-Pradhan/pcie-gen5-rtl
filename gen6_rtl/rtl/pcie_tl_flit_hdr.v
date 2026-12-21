// =============================================================================
// pcie_tl_flit_hdr.v - TLP header converter, Non-Flit Mode <-> Flit Mode
//
//   TL (Non-Flit headers)                       DL (Flit Mode headers)
//   tl_tx_* ──► collect NFM header ─► build FM header (+OHC-A) ──► dl_tx_*
//   tl_rx_* ◄── build NFM header ◄─ collect FM Header Base + OHC ◄── dl_rx_*
//   tl_rel_* ─────────► merge with releases of dropped RX TLPs ───► fc_rel_*
//
// Spec: PCIe Base 6.1, 2.2.1.1 / 2.2.1.2 (Figure 2-6, Table 2-5 Translation
// Rule column), 2.2.1.2 OHC (Table 2-6, Figures 2-7 to 2-11), 2.2.4.1
// (Figures 2-18, 2-19), 2.2.4.2 (Figures 2-24, 2-25), 2.2.5.2, 2.2.7
// (Figures 2-39 to 2-42), 2.2.8 (Figures 2-43, 2-44), 2.2.9.2 (Figure 2-76).
//
// What it does (plan step G10, decision D14)
//   * Lets the existing Non-Flit TL (pcie_tl_ep) run over the Flit Mode DL
//     (pcie_fl_dl). One 32-bit DW per clock, byte 0 in [31:24] on both sides.
//   * flit_mode = 0: both directions pass straight through (no latency).
//     flit_mode must only change while the Link is down (no TLP in flight).
//   * Types translated (both directions, Table 2-5 rule 1:1 or "requires a
//     change of Type"): MRd 32/64 (NFM 0x00 <-> FM 0x03 for 32b), MRdLk,
//     MWr, IORd/IOWr, CfgRd0/1, CfgWr0/1, Cpl, CplD, CplLk, CplDLk, FetchAdd,
//     Swap, CAS, DMWr, Msg / MsgD (all routing).
//   * DW0: Type, TC, OHC, TS, Attr[2:0] = {IDO, RO, NS}, Length.
//     Requests: Requester ID, EP, Tag[13:0] in DW1; AT moves to bits [1:0]
//     of the last address DW (memory requests); byte enables move to OHC-A1
//     (memory requests with non-default byte enables, 2.2.5.2), OHC-A2 (IO,
//     always) or OHC-A3 (Configuration, always).
//     Completions: Completer ID, EP, LA[6], Tag in DW1; Destination BDF,
//     LA[5:2], Byte Count in DW2; Completion Status and LA[1:0] in OHC-A5,
//     present when the status is not SC or LA[1:0] != 0.
//     Messages: EP moves from DW0 to DW1 bit 15, bytes 8 to 15 copied.
//   * FM -> NFM: OHC-B / C / E are dropped, the trailer (TS != 0) is
//     stripped, TD = 0. Byte enables come from OHC-A or the 2.2.5.2 defaults.
//   * 14-bit Tags: the TL keeps 10. For each received Non-Posted request
//     Tag[13:10] is queued (NP_DEPTH entries, in order, with Requester ID
//     and Tag[9:0]) and restored in the TL's Completion(s) for it; the entry
//     is freed by the last Completion (no data, or Byte Count + LA[1:0] fits
//     the payload). Entries without a matching Completion (request dropped
//     by the TL) are skipped; when the queue is full the oldest entry is
//     dropped (its Completion then gets Tag[13:10] = 0), so a TL that never
//     completes cannot stall RX.
//   * RX TLPs that cannot be translated (UIO, Reserved encodings, Local
//     TLPs) are discarded. Their credits (FC Type from Table 2-5) are
//     released on fc_rel_* (merged with the TL's releases) and, unless the
//     FC Type is none, err_rx_blocked pulses.
//
// Simplifications / limits
//   * One TLP at a time per direction; header DWs are collected first
//     (3 to 11 clocks of bubble per TLP).
//   * NFM TLPs the TL never sends (TLP Prefixes, TD = 1, TH = 1 hints,
//     types outside the list) are dropped on TX with err_tx_blocked; the TL
//     gate already counted their credits.
//   * A received Non-Posted UIO / Reserved request gets no Completion (the
//     spec asks for UR). Completion Status / LA[1:0] of OHC-A5 are taken
//     from bits [2:0] / [4:3]; Segments are not supported (DSV = 0).
//   * Tag[13:10] of received Completions is lost (the TL drops Completions).
// =============================================================================
`default_nettype none

module pcie_tl_flit_hdr #(
    parameter integer NP_DEPTH = 8          // queued Tag[13:10] entries (power of 2)
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        flit_mode,           // flit_mode_active (Link down when it changes)

    // ---- TL side, Non-Flit headers ----
    input  wire        tl_tx_valid,
    input  wire [31:0] tl_tx_data,
    input  wire        tl_tx_last,
    output wire        tl_tx_ready,
    output wire        tl_rx_valid,
    output wire [31:0] tl_rx_data,
    output wire        tl_rx_last,
    input  wire        tl_rx_ready,

    // ---- DL side, Flit Mode headers ----
    output wire        dl_tx_valid,
    output wire [31:0] dl_tx_data,
    output wire        dl_tx_last,
    input  wire        dl_tx_ready,
    input  wire        dl_rx_valid,
    input  wire [31:0] dl_rx_data,
    input  wire        dl_rx_last,
    output wire        dl_rx_ready,

    // ---- credit releases: TL's in, merged out ----
    input  wire        tl_rel_valid,
    input  wire [1:0]  tl_rel_type,
    input  wire [8:0]  tl_rel_data,
    output wire        fc_rel_valid,
    output wire [1:0]  fc_rel_type,
    output wire [8:0]  fc_rel_data,

    output reg         err_rx_blocked,      // pulse: RX TLP not translatable (FC Type != none)
    output reg         err_tx_blocked       // pulse: TX TLP not translatable
);

`include "pcie_fl_tlp.vh"

    wire crst = rst || !flit_mode;

    // ------------------------------------------------------------ helpers
    // NFM {Fmt,Type} code -> class. 32b MRd is 0x00 in NFM, 0x03 in FM.
    function nfm_ok;
        input [7:0] c;
        begin
            case (c)
            8'h00, 8'h01, 8'h02, 8'h04, 8'h05, 8'h0A, 8'h0B, 8'h20, 8'h21,
            8'h30, 8'h31, 8'h32, 8'h33, 8'h34, 8'h35, 8'h36, 8'h37,
            8'h40, 8'h42, 8'h44, 8'h45, 8'h4A, 8'h4B, 8'h4C, 8'h4D, 8'h4E, 8'h5B,
            8'h60, 8'h6C, 8'h6D, 8'h6E,
            8'h70, 8'h71, 8'h72, 8'h73, 8'h74, 8'h75, 8'h76, 8'h77, 8'h7B:
                nfm_ok = 1'b1;
            default: nfm_ok = 1'b0;
            endcase
        end
    endfunction
    function [7:0] fm_of_nfm;   input [7:0] c;  fm_of_nfm = (c == 8'h00) ? 8'h03 : c;  endfunction
    function [7:0] nfm_of_fm;   input [7:0] t;  nfm_of_fm = (t == 8'h03) ? 8'h00 : ((t == 8'h00) ? 8'hFF : t);  endfunction
    function is_cpl;  input [7:0] c;  is_cpl = (c[4:1] == 4'b0101);  endfunction   // 0A 0B 4A 4B
    function is_msg;  input [7:0] c;  is_msg = (c[4:3] == 2'b10);    endfunction   // 3x 7x
    function is_cfg;  input [7:0] c;  is_cfg = (c[4:1] == 4'b0010);  endfunction   // 04 05 44 45
    function is_io;   input [7:0] c;  is_io  = (c[4:0] == 5'b00010); endfunction   // 02 42
    function is_mbe;  input [7:0] c;  is_mbe = (c[4:1] == 4'b0000);  endfunction   // MRd MRdLk MWr
    function is_mem;  input [7:0] c;                                               // + AtomicOps, DMWr
        is_mem = (c[4:1] == 4'b0000) || (c[4:0] == 5'h0C) || (c[4:0] == 5'h0D) ||
                 (c[4:0] == 5'h0E) || (c[4:0] == 5'h1B);
    endfunction
    function is_np;   input [7:0] c;                                                // Non-Posted request
        is_np = !is_msg(c) && !is_cpl(c) && !(c[4:0] == 5'h00 && c[6]);
    endfunction
    function [2:0] ohc_dws;  input [4:0] o;
        ohc_dws = o[0] + o[1] + o[2] + ((o[4:3] == 2'd1) ? 3'd1 : (o[4:3] == 2'd2) ? 3'd2 :
                                         (o[4:3] == 2'd3) ? 3'd4 : 3'd0);
    endfunction
    function [2:0] trl_dws;  input [2:0] ts;
        case (ts)
            3'd0: trl_dws = 3'd0;  3'd1, 3'd2: trl_dws = 3'd1;  3'd3, 3'd4: trl_dws = 3'd2;
            3'd5: trl_dws = 3'd3;  3'd6: trl_dws = 3'd4;  default: trl_dws = 3'd5;
        endcase
    endfunction

    // ---------------------------------------------- Tag[13:10] queue (RX -> TX)
    localparam integer QW = (NP_DEPTH <= 2) ? 1 : (NP_DEPTH <= 4) ? 2 : (NP_DEPTH <= 8) ? 3 :
                            (NP_DEPTH <= 16) ? 4 : 5;
    reg  [29:0] q_mem [0:NP_DEPTH-1];      // {Requester ID, Tag[9:0], Tag[13:10]}
    reg  [QW:0] q_wr, q_rd;
    wire        q_empty = (q_wr == q_rd);
    wire        q_full  = (q_wr[QW-1:0] == q_rd[QW-1:0]) && (q_wr[QW] != q_rd[QW]);
    wire [29:0] q_head  = q_mem[q_rd[QW-1:0]];
    reg         q_push, q_pop, q_drop;
    reg  [29:0] q_din;
    always @(posedge clk) begin
        if (crst) begin
            q_wr <= 0;  q_rd <= 0;
        end else begin
            if (q_push) begin q_mem[q_wr[QW-1:0]] <= q_din;  q_wr <= q_wr + 1'b1; end
            q_rd <= q_rd + q_pop + q_drop;
        end
    end

    // ================================================================ TX: NFM -> FM
    localparam [2:0] T_HDR = 3'd0, T_TAG = 3'd1, T_OUT = 3'd2, T_PAY = 3'd3, T_DROP = 3'd4;
    reg  [2:0]  ts;
    reg  [31:0] h0, h1, h2, h3;
    reg  [2:0]  tcnt;                      // header DWs collected
    reg  [2:0]  toi;                       // header DW being sent
    reg         tdone;                     // input TLP already ended (last seen)
    reg  [3:0]  thi;                       // Tag[13:10] for this Completion

    wire [7:0]  tc_    = h0[31:24];
    wire [2:0]  tn_hdr = 3'd3 + h0[29];
    wire [9:0]  tlen   = h0[9:0];
    wire [3:0]  tfbe   = h1[3:0], tlbe = h1[7:4];
    // Tag[7:0]: DW1 [15:8] in requests, DW2 [15:8] in Completions
    wire [9:0]  ttag   = {h0[23], h0[19], is_cpl(h0[31:24]) ? h2[15:8] : h1[15:8]};
    wire        tep    = h0[14];
    wire [2:0]  tattr  = {h0[18], h0[13:12]};
    wire [1:0]  tat    = h0[11:10];
    wire [2:0]  tst    = h1[15:13];        // Completion Status
    wire [6:0]  tla    = h2[6:0];          // Lower Address
    wire [11:0] tbc    = h1[11:0];         // Byte Count
    wire        tcpl   = is_cpl(tc_);
    wire        tmsg   = is_msg(tc_);
    wire        t_ok   = nfm_ok(tc_) && !h0[15] && !h0[16];   // no TD, no TH
    wire        tneedA = is_mbe(tc_) ? ((tfbe != 4'hF) || ((tlen != 10'd1) && (tlbe != 4'hF))) :
                         (is_io(tc_) || is_cfg(tc_)) ? 1'b1 :
                         tcpl ? ((tst != 3'd0) || (tla[1:0] != 2'd0)) : 1'b0;
    wire [31:0] f0 = {fm_of_nfm(tc_), h0[22:20], 4'b0000, tneedA, 3'b000, tattr, tlen};
    wire [31:0] f1 = tcpl ? {h1[31:16], tep, tla[6], thi, ttag} :
                     tmsg ? {h1[31:16], tep, h1[14:0]} :
                            {h1[31:16], tep, 1'b0, 4'b0000, ttag};
    // last address DW gets AT (memory requests), [1:0] = 0 otherwise
    wire [31:0] f2 = tcpl ? {h2[31:16], tla[5:2], tbc} :
                     tmsg ? h2 :
                     (h0[29] ? h2 : {h2[31:2], is_mem(tc_) ? tat : 2'b00});
    wire [31:0] f3 = tmsg ? h3 : {h3[31:2], is_mem(tc_) ? tat : 2'b00};
    wire [31:0] fA = tcpl ? {27'd0, tla[1:0], tst} : {24'd0, tlbe, tfbe};
    wire [2:0]  tob_n = tn_hdr + tneedA;
    reg  [31:0] tob;
    always @(*) begin
        case (toi)
            3'd0: tob = f0;
            3'd1: tob = f1;
            3'd2: tob = f2;
            3'd3: tob = (tn_hdr == 3'd4) ? f3 : fA;      // OHC-A follows the Header Base
            default: tob = fA;
        endcase
    end
    wire        thas_pay = h0[30];
    // Completion: last one for its request?
    wire [12:0] tbc_b    = (tbc == 12'd0) ? 13'd4096 : {1'b0, tbc};
    wire [12:0] tpay_b   = (tlen == 10'd0) ? 13'd4096 : {1'b0, tlen, 2'b00};
    wire        tfinal   = !thas_pay || ((tbc_b + tla[1:0]) <= tpay_b);
    wire        t_good   = t_ok && (thas_pay != tdone);   // payload framing must match Fmt
    wire        tmatch   = !q_empty && (q_head[29:4] == {h2[31:16], ttag});

    wire t_in = tl_tx_valid && tl_tx_ready;
    wire [2:0] t_nexp = (tcnt == 3'd0) ? (3'd3 + tl_tx_data[29]) : tn_hdr;
    assign tl_tx_ready = !flit_mode ? dl_tx_ready :
                         (ts == T_HDR) || (ts == T_DROP) || ((ts == T_PAY) && dl_tx_ready);
    assign dl_tx_valid = !flit_mode ? tl_tx_valid :
                         (ts == T_OUT) || ((ts == T_PAY) && tl_tx_valid);
    assign dl_tx_data  = !flit_mode ? tl_tx_data : ((ts == T_OUT) ? tob : tl_tx_data);
    assign dl_tx_last  = !flit_mode ? tl_tx_last :
                         ((ts == T_OUT) ? ((toi == tob_n - 1'b1) && !thas_pay) : tl_tx_last);

    // TX side pops the tag queue; RX side pushes (separate always blocks below
    // drive q_pop / q_push)
    reg t_pop;
    always @(posedge clk) begin
        err_tx_blocked <= 1'b0;
        if (crst) begin
            ts <= T_HDR;  tcnt <= 3'd0;  toi <= 3'd0;  tdone <= 1'b0;  thi <= 4'd0;
        end else begin
            case (ts)
            T_HDR: if (t_in) begin
                case (tcnt)
                    3'd0: h0 <= tl_tx_data;
                    3'd1: h1 <= tl_tx_data;
                    3'd2: h2 <= tl_tx_data;
                    default: h3 <= tl_tx_data;
                endcase
                tcnt  <= tcnt + 1'b1;
                tdone <= tl_tx_last;
                if (tcnt == 3'd0 && tl_tx_data[31]) begin              // TLP Prefix
                    tcnt <= 3'd0;  err_tx_blocked <= 1'b1;
                    ts   <= tl_tx_last ? T_HDR : T_DROP;
                end else if (tcnt + 1'b1 == t_nexp) begin              // header complete
                    tcnt <= 3'd0;  ts <= T_TAG;
                end else if (tl_tx_last) begin                         // ended inside the header
                    tcnt <= 3'd0;  err_tx_blocked <= 1'b1;
                end
            end
            T_TAG: begin                       // header in h0..h3
                if (!t_good) begin
                    err_tx_blocked <= 1'b1;
                    ts <= tdone ? T_HDR : T_DROP;
                end else if (tcpl && !q_empty && !tmatch) begin
                    // stale entry (request dropped by the TL): skip it
                end else begin
                    thi <= (tcpl && tmatch) ? q_head[3:0] : 4'd0;
                    toi <= 3'd0;
                    ts  <= T_OUT;
                end
            end
            T_OUT: if (dl_tx_ready) begin
                toi <= toi + 1'b1;
                if (toi == tob_n - 1'b1) ts <= thas_pay ? T_PAY : T_HDR;
            end
            T_PAY:  if (t_in && tl_tx_last) ts <= T_HDR;
            T_DROP: if (t_in && tl_tx_last) ts <= T_HDR;
            default: ts <= T_HDR;
            endcase
        end
    end
    always @(*) begin
        t_pop = 1'b0;
        if (!crst && ts == T_TAG && t_good && tcpl && !q_empty)
            t_pop = !tmatch || tfinal;         // skip a stale entry, or free on the last Cpl
    end

    // ================================================================ RX: FM -> NFM
    localparam [2:0] R_HDR = 3'd0, R_BLD = 3'd1, R_OUT = 3'd2, R_PAY = 3'd3, R_TRL = 3'd4, R_DROP = 3'd5;
    reg  [2:0]  rs;
    reg  [31:0] g [0:10];
    reg  [3:0]  rcnt;
    reg  [3:0]  rtot;                      // Header Base + OHC DWs
    reg  [2:0]  roi;
    reg         rdone;
    reg  [10:0] rpay;                      // payload DWs left
    reg         rel_pend;
    reg  [1:0]  rel_type;
    reg  [8:0]  rel_data;

    wire [7:0]  rt     = g[0][31:24];
    wire [7:0]  rc     = nfm_of_fm(rt);
    wire [3:0]  rhb    = fm_hdr_base(rt);
    wire [2:0]  rbase  = rhb[2:0];
    wire [4:0]  rohc   = g[0][20:16];
    wire [9:0]  rlen   = g[0][9:0];
    wire [2:0]  rtc    = g[0][23:21];
    wire [2:0]  rattr  = g[0][12:10];
    wire [31:0] roa    = g[rbase];         // OHC-A follows the Header Base
    wire        rhasA  = rohc[0];
    wire        rcpl   = is_cpl(rc);
    wire        rmsg   = is_msg(rc);
    wire [13:0] rtag   = g[1][13:0];
    wire        rep    = g[1][15];
    wire [31:0] rlast_a = g[rbase - 1'b1];
    wire [1:0]  rat    = (is_mem(rc) && !rmsg && !rcpl) ? rlast_a[1:0] : 2'b00;
    wire        rbe_ok = is_mbe(rc) || is_io(rc) || is_cfg(rc);
    wire [3:0]  rfbe   = !rbe_ok ? 4'h0 : rhasA ? roa[3:0] : 4'hF;
    wire [3:0]  rlbe   = !rbe_ok ? 4'h0 : rhasA ? roa[7:4] : ((rlen == 10'd1) ? 4'h0 : 4'hF);
    wire [2:0]  rst_   = rhasA ? roa[2:0] : 3'd0;
    wire [1:0]  rla10  = rhasA ? roa[4:3] : 2'd0;
    wire [9:0]  rt10   = rmsg ? 10'd0 : rtag[9:0];
    wire [31:0] n0 = {rc, rt10[9], rtc, rt10[8], rattr[2], 1'b0, 1'b0, 1'b0,
                      rep, rattr[1:0], rat, rlen};
    wire [31:0] n1 = rcpl ? {g[1][31:16], rst_, 1'b0, g[2][11:0]} :
                     rmsg ? {g[1][31:16], 1'b0, g[1][14:0]} :
                            {g[1][31:16], rtag[7:0], rlbe, rfbe};
    wire [31:0] n2 = rcpl ? {g[2][31:16], rtag[7:0], 1'b0, g[1][14], g[2][15:12], rla10} :
                     rmsg ? g[2] :
                     (rbase == 3'd3) ? {g[2][31:2], 2'b00} : g[2];
    wire [31:0] n3 = rmsg ? g[3] : {g[3][31:2], 2'b00};
    reg  [31:0] rob;
    always @(*) begin
        case (roi)
            3'd0: rob = n0;  3'd1: rob = n1;  3'd2: rob = n2;  default: rob = n3;
        endcase
    end
    wire        rhas_pay = rhb[3];

    // first-DW view (decisions taken when DW0 arrives)
    wire [7:0]  d_t   = dl_rx_data[31:24];
    wire [3:0]  d_hb  = fm_hdr_base(d_t);
    wire [1:0]  d_fct = fm_fc_type(d_t);
    wire [9:0]  d_len = dl_rx_data[9:0];
    wire        d_ok  = nfm_ok(nfm_of_fm(d_t)) && (d_t != 8'h00);
    wire        d_np  = d_ok && is_np(nfm_of_fm(d_t));
    wire [3:0]  d_tot = d_hb[2:0] + ohc_dws(dl_rx_data[20:16]);

    wire r_in = dl_rx_valid && dl_rx_ready;
    // DW0 waits for a free release slot (drops)
    wire r_take0 = !rel_pend;
    assign dl_rx_ready = !flit_mode ? tl_rx_ready :
                         ((rs == R_HDR) && (rcnt != 4'd0 || r_take0)) ||
                         (rs == R_TRL) || (rs == R_DROP) || ((rs == R_PAY) && tl_rx_ready);
    assign tl_rx_valid = !flit_mode ? dl_rx_valid :
                         (rs == R_OUT) || ((rs == R_PAY) && dl_rx_valid);
    assign tl_rx_data  = !flit_mode ? dl_rx_data : ((rs == R_OUT) ? rob : dl_rx_data);
    assign tl_rx_last  = !flit_mode ? dl_rx_last :
                         ((rs == R_OUT) ? ((roi == rbase - 1'b1) && !rhas_pay) :
                          ((rpay == 11'd1) || dl_rx_last));

    reg r_push;
    always @(posedge clk) begin
        err_rx_blocked <= 1'b0;
        r_push <= 1'b0;
        if (crst) begin
            rs <= R_HDR;  rcnt <= 4'd0;  rtot <= 4'd0;  roi <= 3'd0;  rdone <= 1'b0;
            rpay <= 11'd0;  rel_pend <= 1'b0;  rel_type <= 2'd0;  rel_data <= 9'd0;
        end else begin
            if (rel_pend && !tl_rel_valid) rel_pend <= 1'b0;       // merged out this clock
            case (rs)
            R_HDR: if (r_in) begin
                g[rcnt] <= dl_rx_data;
                rcnt    <= rcnt + 1'b1;
                rdone   <= dl_rx_last;
                if (rcnt == 4'd0) begin
                    rtot <= d_tot;
                    if (!d_ok) begin
                        // not translatable: discard, release its credits
                        rcnt <= 4'd0;
                        if (d_fct != 2'd3) begin
                            rel_pend <= 1'b1;  rel_type <= d_fct;
                            rel_data <= d_hb[3] ? ((((d_len == 10'd0) ? 11'd1024 : {1'b0, d_len}) + 11'd3) >> 2) : 9'd0;
                            err_rx_blocked <= 1'b1;
                        end
                        rs <= dl_rx_last ? R_HDR : R_DROP;
                    end else if (dl_rx_last && d_tot != 4'd1) begin
                        rcnt <= 4'd0;                   // ended inside the header: discard
                        rel_pend <= 1'b1;  rel_type <= d_fct;  rel_data <= 9'd0;
                        err_rx_blocked <= 1'b1;
                    end
                end else if (rcnt + 1'b1 == rtot) begin
                    rcnt <= 4'd0;  rs <= R_BLD;
                end else if (dl_rx_last) begin
                    rcnt <= 4'd0;                       // ended inside the header: discard
                    rel_pend <= 1'b1;  rel_type <= fm_fc_type(rt);  rel_data <= 9'd0;
                    err_rx_blocked <= 1'b1;
                end
            end
            R_BLD: begin                               // header in g[]
                r_push <= is_np(rc);
                roi  <= 3'd0;
                rpay <= rhas_pay ? ((rlen == 10'd0) ? 11'd1024 : {1'b0, rlen}) : 11'd0;
                rs   <= R_OUT;
            end
            R_OUT: if (tl_rx_ready) begin
                roi <= roi + 1'b1;
                if (roi == rbase - 1'b1)
                    rs <= rhas_pay ? R_PAY : (rdone ? R_HDR : R_TRL);
            end
            R_PAY: if (r_in) begin
                rpay <= rpay - 1'b1;
                if (dl_rx_last)          rs <= R_HDR;
                else if (rpay == 11'd1)  rs <= R_TRL;
            end
            R_TRL:  if (r_in && dl_rx_last) rs <= R_HDR;
            R_DROP: if (r_in && dl_rx_last) rs <= R_HDR;
            default: rs <= R_HDR;
            endcase
        end
    end
    // queue push one clock after R_BLD (fields stable in g[])
    always @(*) begin
        q_push = r_push && !crst;
        q_din  = {g[1][31:16], g[1][9:0], g[1][13:10]};
        q_pop  = t_pop;
        q_drop = q_push && q_full && !t_pop;    // full: the oldest entry is dropped
    end

    // ------------------------------------------------------- release merge
    assign fc_rel_valid = tl_rel_valid || (flit_mode && rel_pend);
    assign fc_rel_type  = tl_rel_valid ? tl_rel_type : rel_type;
    assign fc_rel_data  = tl_rel_valid ? tl_rel_data : rel_data;

endmodule

`default_nettype wire
