// =============================================================================
// tb_pcie_pl_tx.v - self-checking test for pcie_pl_tx
//
// Four copies run side by side, x1, x4, x8 and x16 (x8 / x16: Gen6 step G2).
// Each one drives TLPs and DLLPs from
// a DL model and checks the lanes with an independent receiver model:
// descramblers (pcie_pl_scr8b / pcie_pl_scr128b, verified in step 2), lane
// de-striping, and a parser for 8b/10b framing and 128b/130b blocks and
// tokens.
//
// Phases (each at x1 and x4)
//   1. 2.5 GT/s: TS1 x2 in OS mode, then Data Stream with random TLPs /
//      DLLPs, SKPs every SKP_INT_8B, closed with EIOS
//   2. 8.0 GT/s: TS1 x2, SDS, Data Stream, Standard SKPs with EDS before
//      each one, closed with EDS + EIEOS
//   3. 16.0 GT/s: as 2, SKPs alternate Standard / Control
//   4. 32.0 GT/s: as 2, SKP symbol 99h
// Checks
//   * every packet arrives intact and in order: 8b/10b STP / SDP / END,
//     128b/130b STP Token (Length, Frame CRC, Frame Parity, seq) and SDP
//   * Logical Idle / IDL is 00h after descrambling
//   * ordered sets: same on all lanes, Lane number per lane in TS1
//   * 128b/130b: sync headers; EDS in the last DW of the block before every
//     ordered set in the Data Stream; SKP bytes 13-15 = LFSR or Data Parity
//     (checked against parity computed here from the scrambled bytes)
//   * SKP interval, no gap in valid during the Data Stream, no underrun
//   * x8 / x16 lane placement (4.2.1.2.1, 4.2.2.3.2): STP / SDP only in
//     Lane 4*N, at most one STP and one SDP per Symbol Time, no packet after
//     Idle / IDL in the same Symbol Time, 8b/10b PAD only after an END in
//     the same Symbol Time and up to Lane N-1
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_pl_tx;

    reg clk = 0;
    always #2 clk = ~clk;

    wire        done1, done4, done8, done16;
    wire [31:0] err1, err4, err8, err16;

    tb_pcie_pl_tx_unit #(.N(1))  u_x1  (.clk(clk), .done(done1),  .errs(err1));
    tb_pcie_pl_tx_unit #(.N(4))  u_x4  (.clk(clk), .done(done4),  .errs(err4));
    tb_pcie_pl_tx_unit #(.N(8))  u_x8  (.clk(clk), .done(done8),  .errs(err8));
    tb_pcie_pl_tx_unit #(.N(16)) u_x16 (.clk(clk), .done(done16), .errs(err16));

    initial begin
        wait (done1 && done4 && done8 && done16);
        #20;
        $display("x1 errors %0d, x4 errors %0d, x8 errors %0d, x16 errors %0d", err1, err4, err8, err16);
        if (err1 + err4 + err8 + err16 == 0) $display("TB PASSED");
        else                        $display("TB FAILED: %0d errors", err1 + err4 + err8 + err16);
        $finish;
    end

    initial begin
        #4000000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule

// -----------------------------------------------------------------------------
// one link width
// -----------------------------------------------------------------------------
module tb_pcie_pl_tx_unit #(
    parameter N = 1
) (
    input  wire        clk,
    output reg         done,
    output reg  [31:0] errs
);
    localparam SKP8 = 100, SKP128 = 10;

    reg rst = 1;

    // ---------------- DUT ----------------
    reg  [2:0]  rate = `PCIE_RATE_2G5;
    reg  [1:0]  tx_mode = `PCIE_TXM_EI;
    reg         lfsr_init = 0, skp_en = 0, flush = 0;
    reg         os_req = 0;
    reg  [2:0]  os_kind = 0;
    reg         dv = 0, dlast = 0, ddllp = 0;
    reg  [31:0] dd = 0;
    reg  [3:0]  dk = 0;
    wire        dready, os_ack, skp_sent, data_active, underrun;
    wire [8*N-1:0] t_d;
    wire [N-1:0]   t_k, t_v, t_bs, t_ei;
    wire [2*N-1:0] t_sh;

    reg [3*N-1:0] seeds;
    reg [8*N-1:0] lnums;
    integer li;
    initial for (li = 0; li < N; li = li + 1) begin
        seeds[3*li +: 3] = li;
        lnums[8*li +: 8] = li;
    end

    pcie_pl_tx #(.NUM_LANES(N), .PB_AW(6), .SKP_INT_8B(SKP8), .SKP_INT_128B(SKP128)) dut (
        .clk(clk), .rst(rst),
        .rate(rate), .tx_mode(tx_mode), .scr_dis(1'b0), .lane_seed(seeds),
        .lfsr_init(lfsr_init), .skp_en(skp_en), .flush(flush), .flit_mode(1'b0),
        .fo_valid(1'b0), .fo_data({((N >= 4) ? N / 4 : 1){32'h0}}), .fo_sof(1'b0), .fo_ready(), .flit_fill(),
        .os_req(os_req), .os_kind(os_kind), .os_skp_ctl(1'b0), .link_num(8'h00), .link_pad(1'b0),
        .lane_num(lnums), .lane_pad(1'b0), .n_fts(8'h20), .rate_id(8'h1E),
        .train_ctl(8'h00), .ts_eq(1'b0), .eq_sym6({N{8'h00}}), .eq_sym7({N{8'h00}}),
        .eq_sym8({N{8'h00}}), .eq_sym9({N{7'h00}}), .ts1b_form(2'd0),
        .os_ack(os_ack), .skp_sent(skp_sent), .data_active(data_active),
        .dl2pl_valid(dv), .dl2pl_data(dd), .dl2pl_keep(dk), .dl2pl_last(dlast),
        .dl2pl_is_dllp(ddllp), .dl2pl_ready(dready),
        .lane_tx_data(t_d), .lane_tx_datak(t_k), .lane_tx_valid(t_v),
        .lane_tx_block_start(t_bs), .lane_tx_sync_hdr(t_sh), .lane_tx_elec_idle(t_ei),
        .err_underrun(underrun));

    wire b128 = (rate >= `PCIE_RATE_8G);

    // ---------------- receiver model: descramblers ----------------
    wire [8*N-1:0]  r_d;
    wire [N-1:0]    r_k, r_v, r_bs;
    wire [2*N-1:0]  r_sh;
    wire [23*N-1:0] r_lfsr;
    reg  [8*N-1:0]  raw_q;            // scrambled bytes, aligned with r_*

    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_rx
            localparam [2:0] SD = g;
            wire [7:0] d8, d1; wire k8, v8, v1, bs1; wire [1:0] sh1; wire [22:0] lf;
            pcie_pl_scr8b u8 (.clk(clk), .rst(rst), .scr_dis(1'b0),
                .in_valid(t_v[g] && !b128), .in_data(t_d[8*g +: 8]), .in_datak(t_k[g]),
                .out_valid(v8), .out_data(d8), .out_datak(k8), .lfsr());
            pcie_pl_scr128b #(.RX(1)) u1 (.clk(clk), .rst(rst), .pam4(1'b0), .lane_seed(SD), .lfsr_init(lfsr_init),
                .in_valid(t_v[g] && b128), .in_data(t_d[8*g +: 8]),
                .in_block_start(t_bs[g]), .in_sync_hdr(t_sh[2*g +: 2]),
                .out_valid(v1), .out_data(d1), .out_block_start(bs1), .out_sync_hdr(sh1),
                .out_gray(), .lfsr(lf));
            assign r_d[8*g +: 8]  = b128 ? d1 : d8;
            assign r_k[g]         = b128 ? 1'b0 : k8;
            assign r_v[g]         = b128 ? v1 : v8;
            assign r_bs[g]        = b128 ? bs1 : 1'b0;
            assign r_sh[2*g +: 2] = sh1;
            assign r_lfsr[23*g +: 23] = lf;
            always @(posedge clk) raw_q[8*g +: 8] <= t_d[8*g +: 8];
        end
    endgenerate

    // ---------------- errors ----------------
    initial errs = 0;
    task fail;
        input [8*64-1:0] msg;
        begin
            errs = errs + 1;
            if (errs < 20) $display("ERROR x%0d: %0s at %0t", N, msg, $time);
        end
    endtask

    // ---------------- expected packets ----------------
    reg  [7:0]  exp_b   [0:32767];
    integer     exp_st  [0:1023];
    integer     exp_n   [0:1023];       // bytes after the token / seq
    reg         exp_dl  [0:1023];
    reg  [11:0] exp_seq [0:1023];
    integer     n_sent = 0, n_rcvd = 0, bfill = 0;
    reg  [11:0] seq_ctr = 12'h7F0;

    // ---------------- DL driver ----------------
    task beat;
        input [31:0] d; input [3:0] k; input l; input dl;
        reg r;
        begin
            r = 0;
            while (!r) begin
                @(negedge clk);
                dv = 1; dd = d; dk = k; dlast = l; ddllp = dl;
                r = dready;
                @(posedge clk);
            end
            @(negedge clk);
            dv = 0;
        end
    endtask

    task send_tlp;
        input integer ndw;              // TLP DWs + LCRC
        integer j;
        reg [31:0] w;
        begin
            exp_st[n_sent] = bfill; exp_n[n_sent] = 4 * ndw;
            exp_dl[n_sent] = 0; exp_seq[n_sent] = seq_ctr;
            n_sent = n_sent + 1;
            beat({4'h0, seq_ctr, 16'h0}, 4'b1100, 1'b0, 1'b0);
            for (j = 0; j < ndw; j = j + 1) begin
                w = $random;
                exp_b[bfill] = w[31:24]; exp_b[bfill+1] = w[23:16];
                exp_b[bfill+2] = w[15:8]; exp_b[bfill+3] = w[7:0];
                bfill = bfill + 4;
                beat(w, 4'b1111, j == ndw - 1, 1'b0);
                if ($random % 7 == 0) @(negedge clk);
            end
            seq_ctr = seq_ctr + 12'd1;
        end
    endtask

    task send_dllp;
        reg [31:0] w; reg [15:0] c;
        begin
            w = $random; c = $random;
            exp_st[n_sent] = bfill; exp_n[n_sent] = 6;
            exp_dl[n_sent] = 1; exp_seq[n_sent] = 0;
            n_sent = n_sent + 1;
            exp_b[bfill] = w[31:24]; exp_b[bfill+1] = w[23:16];
            exp_b[bfill+2] = w[15:8]; exp_b[bfill+3] = w[7:0];
            exp_b[bfill+4] = c[15:8]; exp_b[bfill+5] = c[7:0];
            bfill = bfill + 6;
            beat(w, 4'b1111, 1'b0, 1'b1);
            beat({c, 16'h0}, 4'b1100, 1'b1, 1'b1);
        end
    endtask

    // ---------------- packet parser ----------------
    localparam P_IDLE = 0, P_TLP8 = 1, P_DLLP8 = 2, P_TOK = 3, P_TLP128 = 4,
               P_SDP = 5, P_DLLP128 = 6;
    integer    pst = P_IDLE;
    reg [7:0]  rb [0:8191];
    integer    rn = 0, rneed = 0;
    reg [7:0]  tok [0:3];
    integer    tn = 0;
    reg [11:0] rseq;
    reg        eds_seen = 0, eds_pos_ok = 0;
    integer    n_eds = 0;
    // lane placement checks, per Symbol Time
    integer    cur_lane = 0, tok_l = 0;
    reg        tok_ai = 0, tok_dup = 0;
    reg        st_stp = 0, st_sdp = 0, st_idle = 0, st_end = 0, st_pad = 0;
    integer    n_pad = 0, n_multi = 0;      // coverage: PAD symbols, Symbol Times with 2 starts

    task st_reset;
        begin
            if (st_stp && st_sdp) n_multi = n_multi + 1;
            st_stp = 0; st_sdp = 0; st_idle = 0; st_end = 0; st_pad = 0;
        end
    endtask

    task start_chk;
        input is_dllp;
        begin
            if (cur_lane % 4 != 0) fail("packet start not in Lane 4*N");
            if (st_idle || st_pad) fail("packet start after Idle / PAD in the Symbol Time");
            if (is_dllp ? st_sdp : st_stp) fail("two STP or two SDP in one Symbol Time");
            if (is_dllp) st_sdp = 1; else st_stp = 1;
        end
    endtask

    task check_pkt;
        input dl;
        input [11:0] sq;
        integer j, base;
        begin
            if (n_rcvd >= n_sent) fail("packet not sent");
            else begin
                if (exp_dl[n_rcvd] !== dl) fail("packet type");
                else if (!dl && exp_seq[n_rcvd] !== sq) fail("TLP seq");
                else if (exp_n[n_rcvd] != rn) begin
                    $display("  len got %0d exp %0d", rn, exp_n[n_rcvd]);
                    fail("packet length");
                end else begin
                    base = exp_st[n_rcvd];
                    for (j = 0; j < rn; j = j + 1)
                        if (rb[j] !== exp_b[base + j]) begin
                            fail("packet byte");
                            j = rn;
                        end
                end
                n_rcvd = n_rcvd + 1;
            end
        end
    endtask

    // one Data Stream byte; pos = byte index inside the 128b/130b block
    task parse;
        input [7:0] b; input k; input integer pos;
        reg [10:0] L; reg [3:0] c; reg p;
        begin
            case (pst)
            P_IDLE: begin
                if (!b128) begin
                    if (st_pad && !(k && b == `PCIE_K_PAD)) fail("PAD not up to Lane N-1");
                    if (k && b == `PCIE_K_STP)      begin start_chk(0); pst = P_TLP8;  rn = 0; end
                    else if (k && b == `PCIE_K_SDP) begin start_chk(1); pst = P_DLLP8; rn = 0; end
                    else if (k && b == `PCIE_K_PAD) begin
                        if (N < 8 || !st_end) fail("PAD not after END in the Symbol Time");
                        st_pad = 1; n_pad = n_pad + 1;
                    end
                    else if (k || b != 8'h00)       fail("8b idle not 00h");
                    else st_idle = 1;
                end else begin
                    if (b == 8'h00) st_idle = 1;
                    else if (b == `PCIE_TOK_SDP0) begin start_chk(1); pst = P_SDP; end
                    else if (b[3:0] == 4'hF) begin
                        // STP or EDS: checked when the token is complete (EDS may follow IDL)
                        tok_l = cur_lane; tok_ai = st_idle || st_pad; tok_dup = st_stp;
                        pst = P_TOK; tok[0] = b; tn = 1;
                    end
                    else fail("128b bad token");
                end
            end
            P_TLP8, P_DLLP8: begin
                if (k && b == `PCIE_K_END) begin
                    st_end = 1;
                    if (pst == P_DLLP8) check_pkt(1'b1, 12'd0);
                    else begin
                        // first two bytes are {0000b, seq}
                        if (rb[0][7:4] !== 4'h0) fail("8b seq reserved bits");
                        rseq = {rb[0][3:0], rb[1]};
                        for (rneed = 2; rneed < rn; rneed = rneed + 1) rb[rneed-2] = rb[rneed];
                        rn = rn - 2;
                        check_pkt(1'b0, rseq);
                    end
                    pst = P_IDLE;
                end else if (k) begin
                    fail("8b K symbol inside packet"); pst = P_IDLE;
                end else begin
                    rb[rn] = b; rn = rn + 1;
                end
            end
            P_TOK: begin
                tok[tn] = b; tn = tn + 1;
                if (tn == 4) begin
                    if (tok[0] == 8'h1F && tok[1] == 8'h80 && tok[2] == 8'h90 && tok[3] == 8'h00) begin
                        n_eds = n_eds + 1;
                        eds_seen = 1;
                        if (pos != 16 * N - 1) fail("EDS not in last DW of block");
                        pst = P_IDLE;
                    end else begin
                        if (tok_l % 4 != 0) fail("STP Token not in Lane 4*N");
                        if (tok_ai) fail("STP Token after IDL in the Symbol Time");
                        if (tok_dup) fail("two STP Tokens in one Symbol Time");
                        st_stp = 1;
                        L = {tok[1][6:0], tok[0][7:4]};
                        c[0] = L[10]^L[7]^L[6]^L[4]^L[2]^L[1]^L[0];
                        c[1] = L[10]^L[9]^L[7]^L[5]^L[4]^L[3]^L[2];
                        c[2] = L[9]^L[8]^L[6]^L[4]^L[3]^L[2]^L[1];
                        c[3] = L[8]^L[7]^L[5]^L[3]^L[2]^L[1]^L[0];
                        p = ^{L, c};
                        if (tok[2][7:4] !== c) fail("STP Frame CRC");
                        if (tok[1][7] !== p)   fail("STP Frame Parity");
                        rseq = {tok[2][3:0], tok[3]};
                        rneed = 4 * (L - 1); rn = 0;
                        pst = P_TLP128;
                    end
                end
            end
            P_TLP128: begin
                rb[rn] = b; rn = rn + 1;
                if (rn == rneed) begin check_pkt(1'b0, rseq); pst = P_IDLE; end
            end
            P_SDP: begin
                if (b !== `PCIE_TOK_SDP1) fail("SDP Token byte 1");
                pst = P_DLLP128; rn = 0;
            end
            P_DLLP128: begin
                rb[rn] = b; rn = rn + 1;
                if (rn == 6) begin check_pkt(1'b1, 12'd0); pst = P_IDLE; end
            end
            endcase
        end
    endtask

    // ---------------- lane monitor ----------------
    integer    sym = 0;                 // Symbol Time counter
    integer    os_i = -1, os_len = 0;   // 8b/10b ordered set in progress
    integer    blk_i = 16;              // 128b/130b position in block
    reg        blk_os = 0;
    reg [7:0]  osb [0:15];
    reg [7:0]  osl [0:15][0:15];        // per lane copy (SKP tail, lane numbers)
    reg        par [0:15];
    reg        in_ds = 0;               // tb: a Data Stream block was seen
    integer    n_ts1 = 0, n_skp = 0, n_eios = 0, n_eieos = 0, n_sds = 0, n_ctl = 0;
    integer    last_skp = 0, max_gap = 0, gap_chk = 0;
    reg        last_ctl = 1;
    integer    l, j2;
    reg        any_v, all_v;
    reg [1:0]  dav;                     // data_active delayed

    task os_done8;
        begin
            if (osb[1] == `PCIE_K_SKP) begin
                n_skp = n_skp + 1;
                if (gap_chk && sym - last_skp > max_gap) max_gap = sym - last_skp;
                last_skp = sym;
            end else if (osb[1] == `PCIE_K_IDL) n_eios = n_eios + 1;
            else if (os_len == 16 && osb[6] == `PCIE_D_TS1) begin
                n_ts1 = n_ts1 + 1;
                for (l = 0; l < N; l = l + 1)
                    if (osl[l][2] !== l) fail("TS1 lane number");
            end else fail("8b unknown ordered set");
        end
    endtask

    task os_done128;
        reg [22:0] lf;
        reg after;
        begin
            after = in_ds;
            if (in_ds && !eds_seen) fail("ordered set in Data Stream without EDS");
            eds_seen = 0;
            if (osb[0] == `PCIE_OS128_TS1) begin
                n_ts1 = n_ts1 + 1;
                for (l = 0; l < N; l = l + 1)
                    if (osl[l][2] !== l) fail("128b TS1 lane number");
            end else if (osb[0] == `PCIE_OS128_SDS) begin
                n_sds = n_sds + 1;
                for (l = 0; l < N; l = l + 1) par[l] = 0;
            end else if (osb[0] == `PCIE_OS128_EIEOS) begin
                n_eieos = n_eieos + 1; in_ds = 0;
            end else if (osb[0] == `PCIE_OS128_EIOS) begin
                n_eios = n_eios + 1; in_ds = 0;
            end else if (osb[0] == ((rate == `PCIE_RATE_32G) ? 8'h99 : 8'hAA)) begin
                n_skp = n_skp + 1;
                if (gap_chk && sym - last_skp > max_gap) max_gap = sym - last_skp;
                last_skp = sym;
                for (j2 = 1; j2 < 12; j2 = j2 + 1)
                    if (osb[j2] !== osb[0]) fail("SKP symbol");
                if (osb[12] == `PCIE_OS128_SKPCTL) begin
                    n_ctl = n_ctl + 1;
                    if (!after || rate < `PCIE_RATE_16G) fail("Control SKP not allowed here");
                    if (last_ctl) fail("SKPs do not alternate");
                    last_ctl = 1;
                    for (l = 0; l < N; l = l + 1) begin
                        if (osl[l][13] !== {par[l], par[l], par[l], 5'd0}) fail("Control SKP parity");
                        if (osl[l][14] !== 8'h00 || osl[l][15] !== 8'h00) fail("Control SKP margin bytes");
                        par[l] = 0;
                    end
                end else if (osb[12] == `PCIE_OS128_SKPEND) begin
                    if (after && rate >= `PCIE_RATE_16G && !last_ctl) fail("SKPs do not alternate");
                    if (after) last_ctl = 0;
                    for (l = 0; l < N; l = l + 1) begin
                        lf = r_lfsr[23*l +: 23];
                        if (osl[l][13][6:0] !== lf[22:16] || osl[l][14] !== lf[15:8] ||
                            osl[l][15] !== lf[7:0]) fail("SKP LFSR bytes");
                        if (osl[l][13][7] !== (after ? par[l] : ~lf[22])) fail("SKP parity bit");
                        if (after && rate == `PCIE_RATE_8G) par[l] = 0;
                    end
                end else fail("SKP_END missing");
            end else fail("128b unknown ordered set");
        end
    endtask

    always @(posedge clk) begin
        if (!rst) begin
            dav <= {dav[0], data_active};
            if (underrun) fail("underrun");
            any_v = |r_v; all_v = &r_v;
            if (any_v && !all_v) fail("lanes not in step");
            if (dav[1] && !all_v) fail("gap in Data Stream");
            if (any_v) begin
                sym = sym + 1;
                if (!b128) begin
                    // ---------- 8b/10b ----------
                    if (os_i < 0 && r_k[0] && r_d[7:0] == `PCIE_K_COM) begin
                        os_i = 0; os_len = 16;
                    end
                    if (os_i >= 0) begin
                        for (l = 0; l < N; l = l + 1) begin
                            osl[l][os_i] = r_d[8*l +: 8];
                            if (os_i != 2 && (r_d[8*l +: 8] !== r_d[7:0] || r_k[l] !== r_k[0]))
                                fail("8b OS differs between lanes");
                        end
                        osb[os_i] = r_d[7:0];
                        if (os_i == 1 && r_k[0] && (r_d[7:0] == `PCIE_K_SKP ||
                            r_d[7:0] == `PCIE_K_IDL || r_d[7:0] == `PCIE_K_FTS)) os_len = 4;
                        os_i = os_i + 1;
                        if (os_i == os_len) begin os_done8; os_i = -1; end
                    end else begin
                        st_reset;
                        for (l = 0; l < N; l = l + 1) begin cur_lane = l; parse(r_d[8*l +: 8], r_k[l], 0); end
                    end
                end else begin
                    // ---------- 128b/130b ----------
                    if (r_bs[0]) begin
                        if (blk_i != 16) fail("block shorter than 16 symbols");
                        for (l = 0; l < N; l = l + 1)
                            if (!r_bs[l] || r_sh[2*l +: 2] !== r_sh[1:0]) fail("sync header differs");
                        if (r_sh[1:0] == `PCIE_SH_OS) blk_os = 1;
                        else if (r_sh[1:0] == `PCIE_SH_DATA) begin
                            blk_os = 0;
                            if (eds_seen) fail("Data Block after EDS");
                            in_ds = 1;
                        end else fail("bad sync header");
                        blk_i = 0;
                    end else if (|r_bs) fail("block_start differs");
                    if (blk_i >= 16) fail("symbol outside a block");
                    else if (blk_os) begin
                        for (l = 0; l < N; l = l + 1) osl[l][blk_i] = r_d[8*l +: 8];
                        osb[blk_i] = r_d[7:0];
                        blk_i = blk_i + 1;
                        if (blk_i == 16) os_done128;
                    end else begin
                        st_reset;
                        for (l = 0; l < N; l = l + 1) begin
                            par[l] = par[l] ^ (^raw_q[8*l +: 8]);
                            cur_lane = l;
                            parse(r_d[8*l +: 8], 1'b0, blk_i * N + l);
                        end
                        blk_i = blk_i + 1;
                    end
                end
            end
        end
    end

    // ---------------- stimulus ----------------
    task req_os;
        input [2:0] kd;
        begin
            @(negedge clk); os_req = 1; os_kind = kd;
            @(posedge clk);
            while (!os_ack) @(posedge clk);
            @(negedge clk); os_req = 0;
        end
    endtask

    task traffic;
        input integer npk;
        integer j;
        begin
            for (j = 0; j < npk; j = j + 1) begin
                if ($random % 3 == 0) send_dllp;
                else send_tlp(2 + ({$random} % 18));
                if ($random % 4 == 0) repeat ({$random} % 40) @(negedge clk);
            end
            j = 0;
            while (n_rcvd < n_sent && j < 20000) begin @(posedge clk); j = j + 1; end
            if (n_rcvd != n_sent) fail("packets missing");
        end
    endtask

    task phase;
        input [2:0] r;
        integer skp0, eds0, lim;
        begin
            @(negedge clk);
            tx_mode = `PCIE_TXM_EI; skp_en = 0;
            // let any ordered set in flight finish before the rate changes
            lim = 0;
            while (lim < 8) begin @(negedge clk); lim = (|t_v || |r_v) ? 0 : lim + 1; end
            rate = r; lfsr_init = 1;
            @(negedge clk); lfsr_init = 0;
            blk_i = 16; os_i = -1; in_ds = 0; eds_seen = 0; last_ctl = 1;
            tx_mode = `PCIE_TXM_OS; skp_en = 1;
            req_os(`PCIE_OS_TS1);
            req_os(`PCIE_OS_TS1);
            if (r >= `PCIE_RATE_8G) req_os(`PCIE_OS_SDS);
            // queue a burst before the Data Stream starts, so that packets go
            // out back to back (x16: an SDP and an STP in one Symbol Time)
            repeat (3) begin send_dllp; send_tlp(2); end
            @(negedge clk); tx_mode = `PCIE_TXM_DATA;
            skp0 = n_skp; eds0 = n_eds;
            last_skp = sym; max_gap = 0; gap_chk = 1;
            traffic(40);
            lim = (r >= `PCIE_RATE_8G) ? SKP128 * 16 + 120 : SKP8 + 120;
            gap_chk = 0;
            if (n_skp - skp0 < 2) fail("too few SKPs");
            if (max_gap > lim) begin
                $display("  SKP gap %0d > %0d", max_gap, lim); fail("SKP interval");
            end
            if (r >= `PCIE_RATE_8G && n_eds - eds0 < n_skp - skp0) fail("EDS count");
            req_os((r >= `PCIE_RATE_8G) ? `PCIE_OS_EIEOS : `PCIE_OS_EIOS);
            @(negedge clk); tx_mode = `PCIE_TXM_OS;
            repeat (40) @(negedge clk);
            if (data_active) fail("Data Stream not stopped");
            $display("x%0d rate %0d: %0d packets, TS1 %0d, SKP %0d (ctl %0d), EDS %0d, max SKP gap %0d, PAD %0d, STP+SDP %0d",
                     N, r, n_rcvd, n_ts1, n_skp - skp0, n_ctl, n_eds - eds0, max_gap, n_pad, n_multi);
        end
    endtask

    initial begin
        done = 0;
        repeat (4) @(posedge clk);
        @(negedge clk) rst = 0;
        repeat (4) @(negedge clk);
        phase(`PCIE_RATE_2G5);
        if (n_eios < 1) fail("no EIOS at close");
        phase(`PCIE_RATE_8G);
        if (n_eieos < 1) fail("no EIEOS at close");
        if (n_sds < 1) fail("no SDS");
        phase(`PCIE_RATE_16G);
        if (n_ctl < 1) fail("no Control SKP at 16 GT/s");
        phase(`PCIE_RATE_32G);
        if (n_ts1 < 8) fail("TS1 count");
        if (N >= 8 && n_pad == 0) fail("coverage: no PAD seen");
        // x8: a DLLP fills a whole Symbol Time and a TLP is 3 DWs or more, so an
        // STP and an SDP can only share a Symbol Time from x16 up
        if (N >= 16 && n_multi == 0) fail("coverage: no Symbol Time with STP and SDP");
        done = 1;
    end

endmodule

`default_nettype wire
