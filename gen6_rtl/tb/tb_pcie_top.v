// =============================================================================
// tb_pcie_top.v - full stack back to back (plan step G16)
//
//   requester model ─► pcie_link (Root Port, Downstream Port) ═ lanes ═ pcie_top (Endpoint)
//   (CfgRd/CfgWr, MWr/MRd,      TL format: Non-Flit headers           pcie_tl_ep + pcie_link
//    checks every Completion)
//
// The Root Port side is pcie_link (converter + both DLs + PL) driven by a
// requester model: Type 0 configuration requests and 32-bit memory requests
// to BAR0 through a pcie_tl_fc_gate, with a shadow copy of BAR0 to check
// every CplD. The lane channel delays each Lane differently; each side has a
// receiver evaluation model for equalization. Two copies:
//
//   u_fl: x4, both ports Flit Mode capable, up to 64.0 GT/s
//     1. reset release: Flit Mode negotiated, DL_Active at 2.5 GT/s
//     2. enumeration (BAR0, Command) and config reads of the Gen6 registers:
//        PCIe Capabilities Flit Mode Supported, Link Capabilities, Link
//        Status speed / width, Link Status 2 Flit Mode Status, 64.0 GT/s
//        Status, Device Control 3 / Status 3 (initial Link Width)
//     3. random MWr / MRd while the Link changes speed to 5.0, 8.0, 16.0,
//        32.0 and 64.0 GT/s; Link Status speed read at every rate;
//        equalization status all ones (PL and the 64.0 GT/s Status register)
//     4. Retrain at 64.0 GT/s with requests in flight
//     5. Flit Mode Disable at the Root Port + Hot Reset: both DLs go down,
//        the Endpoint's non-sticky registers reset (BAR0, Memory Space), the
//        sticky Status 3 is kept; the Link trains in Non-Flit Mode (the same
//        pcie_link / pcie_top now use pcie_dl_top), traffic at 2.5 and
//        8.0 GT/s, Flit Mode Status 0. The Endpoint leaves Hot Reset later
//        than the Root Port (its 2 ms count at the 64.0 GT/s clock), so the
//        Root Port waits in Polling.Configuration for a late partner
//     6. Flit Mode Disable cleared + Hot Reset: Flit Mode again, traffic,
//        5.0 GT/s
//   u_nf: x2, Endpoint without Flit Mode (FLIT_SUPPORTED 0, 32.0 GT/s):
//     Non-Flit (Gen5) fallback with a Flit Mode capable Root Port: train,
//     config reads (Flit Mode Supported / Status 0, no 64.0 GT/s or Device 3
//     capability), traffic while changing speed to 8.0, 16.0, 32.0 GT/s,
//     Retrain at 32.0 GT/s
//   Both: every Completion Successful, data matches the shadow, every
//   request completed; no Data Link Protocol Error, Receiver Overflow, FCPE,
//   REPLAY_NUM rollover, flit RX FIFO overflow, converter drop, PL TX
//   underrun, TL UR / Malformed / Poisoned / Unexpected Completion / RX FIFO
//   overflow anywhere. Replay timeouts after Recovery are counted only.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_top;

    reg clk = 0;
    always #2 clk = ~clk;

    wire        d_fl, d_nf;
    wire [31:0] e_fl, e_nf;

    tb_top_link #(.N(4), .EP_FLIT(1), .EP_SPEED(4'd6), .SKEW(64'h5130), .SEED(3), .FULL(1))
        u_fl (.clk(clk), .done(d_fl), .errs(e_fl));
    tb_top_link #(.N(2), .EP_FLIT(0), .EP_SPEED(4'd5), .SKEW(64'h30),   .SEED(7), .FULL(0))
        u_nf (.clk(clk), .done(d_nf), .errs(e_nf));

    initial begin
        wait (d_fl && d_nf);
        #20;
        $display("errors: flit x4 %0d, non-flit x2 %0d", e_fl, e_nf);
        if (e_fl + e_nf == 0) $display("TB PASSED");
        else $display("TB FAILED: %0d errors", e_fl + e_nf);
        $finish;
    end

    initial begin
        #120000000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule

// ---------------------------------------------------------------------------
// one Link: Root Port model (A) + pcie_top Endpoint (B)
// ---------------------------------------------------------------------------
module tb_top_link #(
    parameter integer N        = 4,
    parameter integer EP_FLIT  = 1,
    parameter [3:0]   EP_SPEED = 4'd6,
    parameter [63:0]  SKEW     = 64'h0,     // 4 bits of delay per Lane, Lane 0 in [3:0]
    parameter integer SEED     = 1,
    parameter integer FULL     = 1          // 1: Flit Mode sequence, 0: Non-Flit fallback
) (
    input  wire        clk,
    output reg         done,
    output reg  [31:0] errs
);

    localparam [31:0] BAR0 = 32'h1000_0000;

    reg rst = 1;
    reg a_retrain = 0, a_spd = 0, a_hr = 0, a_fdis = 0;
    reg [2:0] a_tgt = `PCIE_RATE_2G5;
    integer seed = SEED;

    initial begin errs = 0; done = 0; end

    task err;
        input [8*80-1:0] m;
        begin
            errs = errs + 1;
            if (errs < 30) $display("ERROR %0s x%0d: %0s at %0t", FULL ? "flit" : "non-flit", N, m, $time);
        end
    endtask

    function [31:0] bswap;
        input [31:0] d;
        bswap = {d[7:0], d[15:8], d[23:16], d[31:24]};
    endfunction

    // lanes: t_*[s] is what side s transmits, r_*[s] what it receives
    wire [8*N-1:0] t_d  [0:1];
    wire [N-1:0]   t_k  [0:1], t_v [0:1], t_bs [0:1], t_ei [0:1];
    wire [2*N-1:0] t_sh [0:1];
    wire [8*N-1:0] r_d  [0:1];
    wire [N-1:0]   r_k  [0:1], r_v [0:1], r_bs [0:1], r_ei [0:1];
    wire [2*N-1:0] r_sh [0:1];

    // receiver evaluation models: figure of merit = 10 * preset + 5
    wire [4*N-1:0] ev_p [0:1];
    wire           ev_start [0:1];
    reg            ev_done [0:1];
    reg  [8*N-1:0] ev_fom [0:1];
    initial begin ev_done[0] = 0; ev_done[1] = 0; ev_fom[0] = 0; ev_fom[1] = 0; end
    genvar s;
    generate for (s = 0; s < 2; s = s + 1) begin : ev
        integer el;
        always @(posedge clk) begin
            ev_done[s] <= 1'b0;
            if (ev_start[s]) begin
                repeat (10) @(posedge clk);
                for (el = 0; el < N; el = el + 1) ev_fom[s][8*el +: 8] <= 10 * ev_p[s][4*el +: 4] + 5;
                ev_done[s] <= 1'b1;
            end
        end
    end endgenerate

    // ================================================================ A: Root Port
    reg          tv = 0, tl = 0;
    reg  [31:0]  td = 0;
    wire         trdy, rv, rl, a_up;
    wire [31:0]  rd;
    wire [11:0]  lph, lnph, lcplh;
    wire [15:0]  lpd, lnpd, lcpld;
    wire [5:0]   linf;
    wire [1:0]   lhs, lds, a_dls;
    wire [5:0]   sa, wa;
    wire [2:0]   ra;
    wire         a_fm;
    wire [15:0]  a_eqs;
    wire [7:0]   a_prid;
    wire a_btlp, a_bdllp, a_proto, a_to, a_roll, a_ovf, a_fcpe, a_sd, a_fifo, a_crx, a_ctx, a_rxe, a_fe, a_und;

    pcie_link #(
        .PORT_TYPE(`PCIE_PORT_RP), .NUM_LANES(N), .MAX_RATE(`PCIE_RATE_64G), .FLIT_SUPPORT(1),
        .N_FTS(8'd40), .LINK_NUM(8'd5), .MS_CYC(2000), .L0S_EN(1), .TX_IDLE_MIN(32),
        .FEAT_TX_INTERVAL(600),
        .ADV_PH(16), .ADV_PD(128), .ADV_NPH(8), .ADV_NPD(8), .ADV_CPLH(0), .ADV_CPLD(0),
        .INIT_TX_INTERVAL(400), .UPD_INTERVAL(1500),
        .NF_REPLAY_LIMIT(3000), .FL_TO_LIMIT(400), .FL_FF_AW(6)
    ) rp (
        .clk(clk), .rst(rst),
        .tl2dl_valid(tv), .tl2dl_data(td), .tl2dl_last(tl), .tl2dl_ready(trdy),
        .dl2tl_valid(rv), .dl2tl_data(rd), .dl2tl_last(rl), .dl2tl_ready(1'b1),
        .dl_up(a_up),
        .fc_lim_ph(lph), .fc_lim_pd(lpd), .fc_lim_nph(lnph), .fc_lim_npd(lnpd),
        .fc_lim_cplh(lcplh), .fc_lim_cpld(lcpld), .fc_inf(linf),
        .fc_hdr_scale(lhs), .fc_data_scale(lds),
        .fc_rel_valid(1'b0), .fc_rel_type(2'b0), .fc_rel_data(9'd0),    // only Completions arrive (infinite)
        .dir_retrain(a_retrain), .dir_disable(1'b0), .dir_hot_reset(a_hr),
        .dir_speed_change(a_spd), .target_rate(a_tgt), .flit_dis(a_fdis), .scr_dis_req(1'b0),
        .dir_l0s(1'b0), .dir_l1(1'b0), .dir_l2(1'b0), .dir_eq(1'b0),
        .eq_ctl_8g({N{16'h3424}}), .eq_ctl_16g({N{8'h65}}), .eq_ctl_32g({N{8'h65}}), .eq_ctl_64g({N{8'h65}}),
        .rx_detected({N{1'b1}}), .rx_elec_idle(r_ei[0]),
        .lane_tx_data(t_d[0]), .lane_tx_datak(t_k[0]), .lane_tx_valid(t_v[0]),
        .lane_tx_block_start(t_bs[0]), .lane_tx_sync_hdr(t_sh[0]), .lane_tx_elec_idle(t_ei[0]),
        .lane_rx_data(r_d[0]), .lane_rx_datak(r_k[0]), .lane_rx_valid(r_v[0]),
        .lane_rx_block_start(r_bs[0]), .lane_rx_sync_hdr(r_sh[0]),
        .eq_eval_start(ev_start[0]), .eq_eval_preset(ev_p[0]), .eq_eval_done(ev_done[0]), .eq_eval_fom(ev_fom[0]),
        .tx_preset(), .tx_coef(),
        .ltssm_state(sa), .rate(ra), .link_width(wa), .flit_mode_active(a_fm), .eq_status(a_eqs),
        .partner_rate_id(a_prid), .dl_state(a_dls), .hot_reset(), .link_disabled(),
        .err_bad_tlp(a_btlp), .err_bad_dllp(a_bdllp), .err_dl_proto(a_proto),
        .err_replay_timeout(a_to), .err_replay_rollover(a_roll), .err_rx_overflow(a_ovf),
        .err_fcpe(a_fcpe), .err_surprise_down(a_sd), .err_fl_rx_fifo(a_fifo),
        .err_conv_rx(a_crx), .err_conv_tx(a_ctx), .err_rx(a_rxe), .err_framing(a_fe),
        .err_tx_underrun(a_und));

    // ================================================================ B: Endpoint
    wire [5:0]  sb, wb;
    wire [2:0]  rb;
    wire        b_fm, b_up, b_hr, b_mem, b_bme, b_msie;
    wire [15:0] b_eqs;
    wire [1:0]  b_dls;
    wire [7:0]  b_bus;
    wire [2:0]  b_mps;
    wire b_ur, b_mal, b_poi, b_uc, b_tlov, b_btlp, b_bdllp, b_proto, b_to, b_roll, b_ovf, b_fcpe,
         b_fifo, b_crx, b_ctx, b_rxe, b_fe, b_und;

    pcie_top #(
        .NUM_LANES(N), .MAX_LINK_SPEED(EP_SPEED), .FLIT_SUPPORTED(EP_FLIT),
        .N_FTS(8'd40), .MS_CYC(2000), .L0S_EN(1),
        .FEAT_TX_INTERVAL(600), .ADV_PH(16), .ADV_PD(128), .ADV_NPH(8), .ADV_NPD(8),
        .INIT_TX_INTERVAL(400), .UPD_INTERVAL(1500),
        .NF_REPLAY_LIMIT(3000), .FL_TO_LIMIT(400), .FL_FF_AW(6)
    ) ep (
        .clk(clk), .rst(rst),
        .msi_req(1'b0), .msi_vector(5'd0), .msi_ready(), .msi_sent(), .msi_fail(),
        .dir_retrain(1'b0), .dir_speed_change(1'b0), .dir_l0s(1'b0), .dir_l1(1'b0),
        .rx_detected({N{1'b1}}), .rx_elec_idle(r_ei[1]),
        .lane_tx_data(t_d[1]), .lane_tx_datak(t_k[1]), .lane_tx_valid(t_v[1]),
        .lane_tx_block_start(t_bs[1]), .lane_tx_sync_hdr(t_sh[1]), .lane_tx_elec_idle(t_ei[1]),
        .lane_rx_data(r_d[1]), .lane_rx_datak(r_k[1]), .lane_rx_valid(r_v[1]),
        .lane_rx_block_start(r_bs[1]), .lane_rx_sync_hdr(r_sh[1]),
        .eq_eval_start(ev_start[1]), .eq_eval_preset(ev_p[1]), .eq_eval_done(ev_done[1]), .eq_eval_fom(ev_fom[1]),
        .tx_preset(), .tx_coef(),
        .ltssm_state(sb), .rate(rb), .link_width(wb), .flit_mode_active(b_fm), .eq_status(b_eqs),
        .dl_up(b_up), .dl_state(b_dls), .hot_reset(b_hr),
        .bus_num(b_bus), .mem_enable(b_mem), .bus_master_enable(b_bme), .msi_enable(b_msie),
        .max_payload_size(b_mps),
        .err_ur(b_ur), .err_malformed(b_mal), .err_poisoned(b_poi), .err_unexp_cpl(b_uc),
        .err_tl_overflow(b_tlov), .err_bad_tlp(b_btlp), .err_bad_dllp(b_bdllp), .err_dl_proto(b_proto),
        .err_replay_timeout(b_to), .err_replay_rollover(b_roll), .err_rx_overflow(b_ovf),
        .err_fcpe(b_fcpe), .err_fl_rx_fifo(b_fifo), .err_conv_rx(b_crx), .err_conv_tx(b_ctx),
        .err_rx(b_rxe), .err_framing(b_fe), .err_tx_underrun(b_und));

    // ---------------- channel, both directions, per-Lane skew ----------------
    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_ch
            localparam integer DLY = (SKEW >> (4 * g)) & 15;
            reg  [13:0] sab [0:15];
            reg  [13:0] sba [0:15];
            integer k;
            wire [13:0] ia = {t_ei[0][g], t_v[0][g], t_sh[0][2*g +: 2], t_bs[0][g], t_k[0][g], t_d[0][8*g +: 8]};
            wire [13:0] ib = {t_ei[1][g], t_v[1][g], t_sh[1][2*g +: 2], t_bs[1][g], t_k[1][g], t_d[1][8*g +: 8]};
            always @(posedge clk) begin
                sab[0] <= ia; sba[0] <= ib;
                for (k = 1; k < 16; k = k + 1) begin sab[k] <= sab[k-1]; sba[k] <= sba[k-1]; end
            end
            wire [13:0] oab = (DLY == 0) ? ia : sab[(DLY == 0) ? 0 : DLY - 1];
            wire [13:0] oba = (DLY == 0) ? ib : sba[(DLY == 0) ? 0 : DLY - 1];
            assign r_ei[1][g] = rst ? 1'b1 : oab[13];
            assign r_v[1][g]  = !rst && oab[12] && !oab[13];
            assign r_sh[1][2*g +: 2] = oab[11:10];
            assign r_bs[1][g] = oab[9];
            assign r_k[1][g]  = oab[8];
            assign r_d[1][8*g +: 8] = oab[7:0];
            assign r_ei[0][g] = rst ? 1'b1 : oba[13];
            assign r_v[0][g]  = !rst && oba[12] && !oba[13];
            assign r_sh[0][2*g +: 2] = oba[11:10];
            assign r_bs[0][g] = oba[9];
            assign r_k[0][g]  = oba[8];
            assign r_d[0][8*g +: 8] = oba[7:0];
        end
    endgenerate

    // ================================================================ requester model
    // TX credit gate on the Root Port's limits
    reg         req = 0;
    reg  [1:0]  req_t = 0;
    reg  [10:0] req_len = 0;
    wire        grant;
    pcie_tl_fc_gate gate (
        .clk(clk), .rst(rst), .dl_up(a_up),
        .fc_lim_ph(lph), .fc_lim_pd(lpd), .fc_lim_nph(lnph), .fc_lim_npd(lnpd),
        .fc_lim_cplh(lcplh), .fc_lim_cpld(lcpld), .fc_inf(linf),
        .fc_hdr_scale(lhs), .fc_data_scale(lds),
        .req(req), .req_type(req_t), .req_len_dw(req_len), .grant(grant));

    reg  [31:0] shadow [0:1023];            // BAR0 contents, wire byte order
    reg  [31:0] exp_rd [0:255];             // 16 tags x 16 DWs
    reg  [4:0]  o_len  [0:15];
    reg         o_busy [0:15];
    reg  [31:0] pk [0:40];
    integer     pk_n;
    // configuration request from the main sequence
    reg  [31:0] cpk [0:3];
    integer     cpk_n;
    reg         c_req = 0, c_done = 0;
    reg  [31:0] c_data;
    reg  [2:0]  c_status;
    // traffic
    integer     to_send = 0, n_wr = 0, n_rd = 0, n_rd_done = 0, outstanding = 0, n_cfg = 0;
    integer     init_left = 0;                 // BAR0 initialization writes still to send
    integer     tseed = SEED * 7 + 1;
    integer     i, j, rtag = 0, off, len;
    reg         kind_rd;
    initial for (i = 0; i < 16; i = i + 1) o_busy[i] = 0;

    task send_pk;                               // pk[0..pk_n-1], one request
        input [1:0]  ft;
        input [10:0] dlen;
        begin
            req = 1;  req_t = ft;  req_len = dlen;
            #0.1;
            while (!grant) @(negedge clk);
            @(negedge clk);
            req = 0;
            for (j = 0; j < pk_n; j = j + 1) begin
                if (j > 0) @(negedge clk);
                tv = 1;  td = pk[j];  tl = (j == pk_n - 1);
                #0.1;
                while (!trdy) @(negedge clk);
            end
            @(negedge clk);
            tv = 0;  tl = 0;
        end
    endtask

    initial begin
        forever begin
            @(negedge clk);
            if (a_up && c_req) begin
                for (i = 0; i < cpk_n; i = i + 1) pk[i] = cpk[i];
                pk_n = cpk_n;
                send_pk(`PCIE_FC_NP, (cpk_n == 4) ? 11'd1 : 11'd0);
                c_req = 0;
            end else if (a_up && (init_left > 0 || to_send > 0)) begin
                if (init_left > 0) begin                     // 32 DW MWr in order over BAR0
                    kind_rd = 0;  off = (32 - init_left) * 32;  len = 32;
                end else begin
                    kind_rd = ($random(tseed) & 1);
                    if (kind_rd) begin                       // MRd inside one 64-byte block (single CplD)
                        len = 1 + ($random(tseed) & 15);
                        off = (($random(tseed) & 63) * 16) + (($random(tseed) & 15) % (17 - len));
                        if ((off % 16) + len > 16) off = off - (off % 16);
                    end else begin
                        len = 1 + ($random(tseed) & 31);
                        off = $random(tseed) & 1023;
                        if (off + len > 1024) off = 1024 - len;
                    end
                end
                if (kind_rd) begin
                    while (o_busy[rtag]) @(negedge clk);
                    o_busy[rtag] = 1;  o_len[rtag] = len;
                    for (i = 0; i < len; i = i + 1) exp_rd[rtag * 16 + i] = shadow[off + i];
                    pk[0] = {8'h00, 14'h0, len[9:0]};
                    pk[1] = {16'h0000, 3'b000, rtag[4:0], (len == 1) ? 4'h0 : 4'hF, 4'hF};
                    pk[2] = BAR0 + off * 4;
                    pk_n = 3;
                    outstanding = outstanding + 1;
                    n_rd = n_rd + 1;
                    rtag = (rtag + 1) % 16;
                    send_pk(`PCIE_FC_NP, 11'd0);
                end else begin
                    pk[0] = {8'h40, 14'h0, len[9:0]};
                    pk[1] = {16'h0000, 8'h00, (len == 1) ? 4'h0 : 4'hF, 4'hF};
                    pk[2] = BAR0 + off * 4;
                    for (i = 0; i < len; i = i + 1) begin
                        pk[3 + i] = $random(tseed);
                        shadow[off + i] = pk[3 + i];
                    end
                    pk_n = 3 + len;
                    n_wr = n_wr + 1;
                    send_pk(`PCIE_FC_P, len[10:0]);
                end
                if (init_left > 0) init_left = init_left - 1;
                else to_send = to_send - 1;
                if (($random(tseed) & 7) == 0) repeat ($random(tseed) & 31) @(negedge clk);
            end
        end
    end

    // Completions: Tags 0-15 memory reads, Tag 80h configuration requests
    reg  [31:0] cb [0:40];
    integer     cn = 0, ci;
    reg  [7:0]  ctag;
    always @(posedge clk) begin
        if (rv) begin
            if (cn < 40) cb[cn] = rd;
            cn = cn + 1;
            if (rl) begin
                ctag = cb[2][15:8];
                if (cb[0][31:24] != 8'h4A && cb[0][31:24] != 8'h0A) err("Root Port received a TLP that is not a Completion");
                else if (ctag == 8'h80) begin
                    c_status = cb[1][15:13];
                    c_data   = (cb[0][31:24] == 8'h4A) ? bswap(cb[3]) : 32'h0;
                    c_done   = 1;
                end else if (ctag > 15 || !o_busy[ctag[3:0]]) err("Completion with an unknown Tag");
                else begin
                    if (cb[1][15:13] != 3'b000) err("memory read: Completion Status not SC");
                    if (cb[0][31:24] != 8'h4A || cb[0][9:0] != o_len[ctag[3:0]] || cn != 3 + o_len[ctag[3:0]])
                        err("memory read: CplD length");
                    if (cb[1][11:0] != 4 * o_len[ctag[3:0]]) err("memory read: Byte Count");
                    for (ci = 0; ci < o_len[ctag[3:0]]; ci = ci + 1)
                        if (cb[3 + ci] !== exp_rd[ctag[3:0] * 16 + ci]) begin
                            err("memory read: data mismatch");
                            ci = 99;
                        end
                    o_busy[ctag[3:0]] = 0;
                    outstanding = outstanding - 1;
                    n_rd_done = n_rd_done + 1;
                end
                cn = 0;
            end
        end
    end

    // ---- configuration requests (Type 0, bus 1 device 0 function 0, Tag 80h) ----
    task cfg_rd;
        input  [9:0]  dw;
        output [31:0] v;
        integer t;
        begin
            cpk[0] = {8'h04, 14'h0, 10'd1};
            cpk[1] = {16'h0000, 8'h80, 8'h0F};
            cpk[2] = {8'h01, 5'd0, 3'd0, 4'h0, dw, 2'b00};
            cpk_n = 3;
            c_done = 0;  c_req = 1;
            t = 0;
            while (!c_done && t < 200000) begin @(posedge clk); t = t + 1; end
            if (!c_done) err("configuration read: no Completion");
            else if (c_status != 3'b000) err("configuration read: Completion Status not SC");
            v = c_data;
            n_cfg = n_cfg + 1;
            @(negedge clk);
        end
    endtask

    task cfg_wr;
        input [9:0]  dw;
        input [3:0]  be;
        input [31:0] v;
        integer t;
        begin
            cpk[0] = {8'h44, 14'h0, 10'd1};
            cpk[1] = {16'h0000, 8'h80, 4'h0, be};
            cpk[2] = {8'h01, 5'd0, 3'd0, 4'h0, dw, 2'b00};
            cpk[3] = bswap(v);
            cpk_n = 4;
            c_done = 0;  c_req = 1;
            t = 0;
            while (!c_done && t < 200000) begin @(posedge clk); t = t + 1; end
            if (!c_done) err("configuration write: no Completion");
            else if (c_status != 3'b000) err("configuration write: Completion Status not SC");
            n_cfg = n_cfg + 1;
            @(negedge clk);
        end
    endtask

    reg [31:0] v;
    task expect_cfg;
        input [9:0]  dw;
        input [31:0] mask;
        input [31:0] val;
        input [8*48-1:0] what;
        begin
            cfg_rd(dw, v);
            if ((v & mask) !== val) begin
                err(what);
                $display("  DW %0d read %h, expected %h (mask %h)", dw, v, val, mask);
            end
        end
    endtask

    // ---------------- error monitors ----------------
    integer n_to_a = 0, n_to_b = 0, n_fe = 0;
    always @(posedge clk) if (!rst) begin
        if (a_proto || b_proto) err("Data Link Protocol Error");
        if (a_ovf   || b_ovf)   err("Receiver Overflow");
        if (a_fcpe  || b_fcpe)  err("Flow Control Protocol Error");
        if (a_roll  || b_roll)  err("REPLAY_NUM rollover / handshake timeout");
        if (a_fifo  || b_fifo)  err("flit RX FIFO overflow");
        if (a_crx || a_ctx || b_crx || b_ctx) err("header converter dropped a TLP");
        if (a_und   || b_und)   err("PL TX underrun");
        if (a_sd)               err("Surprise Down");
        if (b_ur)   err("Endpoint: Unsupported Request");
        if (b_mal)  err("Endpoint: Malformed TLP");
        if (b_poi)  err("Endpoint: Poisoned TLP");
        if (b_uc)   err("Endpoint: Unexpected Completion");
        if (b_tlov) err("Endpoint: TL RX FIFO overflow");
        if (a_to) n_to_a = n_to_a + 1;
        if (b_to) n_to_b = n_to_b + 1;
        if (a_fe || b_fe) n_fe = n_fe + 1;
    end

    // ---------------- +trace: LTSSM / DL state changes ----------------
    reg [5:0] tr_sa = 0, tr_sb = 0;
    reg [1:0] tr_da = 0, tr_db = 0;
    reg       trace = 0;
    initial trace = $test$plusargs("trace");
    always @(posedge clk) if (trace) begin
        if (sa != tr_sa || sb != tr_sb || a_dls != tr_da || b_dls != tr_db)
            $display("%0s x%0d %0t: LTSSM RP %0d EP %0d, rate %0d/%0d, flit %0d/%0d, DL %0d/%0d",
                     FULL ? "flit" : "non-flit", N, $time, sa, sb, ra, rb, a_fm, b_fm, a_dls, b_dls);
        tr_sa <= sa; tr_sb <= sb; tr_da <= a_dls; tr_db <= b_dls;
    end

    // ---------------- sequence helpers ----------------
    task wait_active;
        input integer lim;
        integer t;
        begin
            t = 0;
            while (!(a_up && b_up) && t < lim) begin @(posedge clk); t = t + 1; end
            if (t >= lim) err("DL_Active not reached");
            repeat (20) @(posedge clk);
        end
    endtask

    task wait_l0_rate;
        input [2:0] r;
        input integer lim;
        integer t;
        begin
            t = 0;
            while (!(sa == `PCIE_LTSSM_L0 && sb == `PCIE_LTSSM_L0 && ra == r) && t < lim) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= lim) begin
                err("Link did not reach L0 at the rate");
                $display("  states %0d %0d rate %0d", sa, sb, ra);
            end
        end
    endtask

    task wait_traffic;
        input integer lim;
        integer t;
        begin
            t = 0;
            while ((init_left > 0 || to_send > 0 || outstanding > 0 || c_req) && t < lim) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= lim) begin
                err("traffic did not complete");
                $display("  left %0d, outstanding reads %0d", to_send, outstanding);
            end
            repeat (50) @(negedge clk);
        end
    endtask

    task speed_up;
        input [2:0] r;
        begin
            a_tgt = r;
            @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
            repeat (20) @(posedge clk);
            wait_l0_rate(r, 600000);
            $display("%0s x%0d: L0 at rate %0d at %0t", FULL ? "flit" : "non-flit", N, r, $time);
        end
    endtask

    task check_speed;                       // Link Status Current Link Speed / Negotiated Width
        input [2:0] r;
        begin
            expect_cfg(10'd28, 32'h03FF_0000, {6'd0, N[5:0], {1'b0, r} + 4'd1, 16'h0}, "Link Status speed / width");
            if (rb != r) err("Endpoint PL rate");
        end
    endtask

    task enumerate;
        begin
            expect_cfg(10'd4, 32'hFFFF_FFFF, 32'h0, "BAR0 not reset");
            cfg_wr(10'd4, 4'hF, BAR0);
            cfg_wr(10'd1, 4'h3, 32'h0000_0006);   // Memory Space, Bus Master
            expect_cfg(10'd4, 32'hFFFF_FFF0, BAR0, "BAR0");
            if (!b_mem || b_bus != 8'h01) err("Memory Space enable / bus number");
            init_left = 32;                         // fill BAR0, shadow follows
            wait_traffic(300000);
        end
    endtask

    task hot_reset;
        integer t;
        begin
            a_hr = 1;
            t = 0;
            while (!(a_dls == `PCIE_DL_INACTIVE && b_dls == `PCIE_DL_INACTIVE) && t < 100000) begin
                @(posedge clk); t = t + 1;
            end
            if (t >= 100000) err("DLs did not go DL_Inactive on Hot Reset");
            repeat (20) @(posedge clk);
            if (b_mem) err("Memory Space Enable not reset by DL_Down");
            repeat (4000) @(posedge clk);
            a_hr = 0;
            wait_active(400000);
            if (ra != `PCIE_RATE_2G5) err("not 2.5 GT/s after Hot Reset");
        end
    endtask

    // ---------------- sequence ----------------
    localparam [31:0] LCAP = {22'd0, N[5:0], EP_SPEED};
    localparam [2:0]  IW   = (N == 1) ? 3'd0 : (N == 2) ? 3'd1 : (N == 4) ? 3'd2 : (N == 8) ? 3'd3 : 3'd4;

    initial begin
        repeat (10) @(posedge clk);
        rst = 0;

        // ---- 1. train ----
        wait_active(400000);
        if (FULL) begin
            if (!a_fm || !b_fm) err("Flit Mode not negotiated");
        end else begin
            if (a_fm || b_fm) err("Flit Mode active with an Endpoint without Flit Mode");
        end
        if (ra != `PCIE_RATE_2G5 || wb != N) err("not x N at 2.5 GT/s");
        $display("%0s x%0d: DL_Active at %0t", FULL ? "flit" : "non-flit", N, $time);

        // ---- 2. enumeration and Gen6 registers ----
        expect_cfg(10'd0, 32'hFFFF_FFFF, 32'h00FF_1234, "Vendor / Device ID");
        enumerate;
        expect_cfg(10'd24, 32'h8000_0000, FULL ? 32'h8000_0000 : 32'h0, "PCIe Capabilities Flit Mode Supported");
        expect_cfg(10'd27, 32'h0000_03FF, LCAP, "Link Capabilities");
        expect_cfg(10'd36, 32'h0400_000F, {5'd0, FULL[0], 22'd0, EP_SPEED}, "Link Status 2 Flit Mode Status / Target Link Speed");
        check_speed(`PCIE_RATE_2G5);
        if (FULL) begin
            expect_cfg(10'd171, 32'hFFFF_FFFF, 32'h0, "64.0 GT/s Status before 64.0 GT/s");
            expect_cfg(10'd178, 32'hFFFF_FFFF, 32'h0000_0078, "Device Control 3");
            expect_cfg(10'd179, 32'hFFFF_FFFF, {29'd0, IW}, "Device Status 3 initial Link Width");
        end else begin
            expect_cfg(10'd168, 32'hFFFF_FFFF, 32'h0, "no 64.0 GT/s capability");
            expect_cfg(10'd176, 32'hFFFF_FFFF, 32'h0, "no Device 3 capability");
        end

        // ---- 3. traffic while changing speed ----
        to_send = 60;
        wait_traffic(400000);
        to_send = 200;
        if (FULL) speed_up(`PCIE_RATE_5G);
        speed_up(`PCIE_RATE_8G);
        speed_up(`PCIE_RATE_16G);
        speed_up(`PCIE_RATE_32G);
        wait_traffic(600000);
        check_speed(`PCIE_RATE_32G);
        if (a_eqs[11:0] != 12'hFFF || b_eqs[11:0] != 12'hFFF) err("equalization status 8.0 / 16.0 / 32.0 GT/s");
        if (FULL) begin
            expect_cfg(10'd171, 32'hFFFF_FFFF, 32'h0, "64.0 GT/s Status after 32.0 GT/s equalization");
            to_send = 80;
            speed_up(`PCIE_RATE_64G);
            wait_traffic(600000);
            check_speed(`PCIE_RATE_64G);
            if (a_eqs != 16'hFFFF || b_eqs != 16'hFFFF) err("equalization status 64.0 GT/s");
            expect_cfg(10'd171, 32'hFFFF_FFFF, 32'h0000_000F, "64.0 GT/s Status after equalization");
        end else begin
            // Root Port asks for 64.0 GT/s: the Endpoint does not advertise it
            to_send = 40;
            a_tgt = `PCIE_RATE_64G;
            @(posedge clk) a_spd <= 1; @(posedge clk) a_spd <= 0;
            repeat (20) @(posedge clk);
            wait_l0_rate(`PCIE_RATE_32G, 600000);
            wait_traffic(600000);
            check_speed(`PCIE_RATE_32G);
        end

        // ---- 4. retrain with traffic in flight ----
        to_send = 100;
        repeat (300) @(posedge clk);
        @(posedge clk) a_retrain <= 1; @(posedge clk) a_retrain <= 0;
        repeat (20) @(posedge clk);
        wait_l0_rate(FULL ? `PCIE_RATE_64G : `PCIE_RATE_32G, 400000);
        wait_traffic(600000);
        $display("%0s x%0d: retrain with traffic done at %0t", FULL ? "flit" : "non-flit", N, $time);

        if (FULL) begin
            // ---- 5. Flit Mode Disable at the Root Port + Hot Reset: Non-Flit Mode ----
            a_fdis = 1;
            hot_reset;
            if (a_fm || b_fm) err("Flit Mode still active with Flit Mode Disable");
            expect_cfg(10'd179, 32'hFFFF_FFFF, {29'd0, IW}, "Device Status 3 kept through Hot Reset");
            expect_cfg(10'd36, 32'h0400_0000, 32'h0, "Link Status 2 Flit Mode Status in Non-Flit Mode");
            enumerate;
            to_send = 60;
            wait_traffic(400000);
            to_send = 80;
            speed_up(`PCIE_RATE_8G);
            wait_traffic(600000);
            check_speed(`PCIE_RATE_8G);
            $display("flit x%0d: Non-Flit Mode after Flit Mode Disable + Hot Reset done at %0t", N, $time);

            // ---- 6. Flit Mode again ----
            a_fdis = 0;
            hot_reset;
            if (!a_fm || !b_fm) err("Flit Mode not negotiated again");
            expect_cfg(10'd36, 32'h0400_0000, 32'h0400_0000, "Link Status 2 Flit Mode Status back");
            enumerate;
            to_send = 60;
            speed_up(`PCIE_RATE_5G);
            wait_traffic(400000);
            check_speed(`PCIE_RATE_5G);
            $display("flit x%0d: Flit Mode again done at %0t", N, $time);
        end

        // ---- end ----
        if (!a_up || !b_up) err("DL not up at the end");
        if (n_rd_done != n_rd) err("not every memory read completed");
        $display("%0s x%0d: MWr %0d, MRd %0d (completed %0d), config requests %0d; replay timeouts RP %0d EP %0d; framing errors %0d",
                 FULL ? "flit" : "non-flit", N, n_wr, n_rd, n_rd_done, n_cfg, n_to_a, n_to_b, n_fe);
        done = 1;
    end

endmodule

`default_nettype wire
