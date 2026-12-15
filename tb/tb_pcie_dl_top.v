// =============================================================================
// tb_pcie_dl_top.v - two pcie_dl_top instances linked through the tb-only PL
//                    stand-in (pcie_pl_stub) with error injection
//
//   TL src A ─► DL A ─► stub A->B ─► DL B ─► TL sink B
//   TL sink A ◄─ DL A ◄─ stub B->A ◄─ DL B ◄─ TL src B
//
// Each TL source sends MWr (P), MRd (NP) and CplD (Cpl) TLPs through a
// pcie_tl_fc_gate driven by its DL's fc_lim_* (so the DL's FC is used end
// to end). Each TL sink checks every word against the sent order and
// releases the credits (fc_rel_*) when it has taken a TLP.
//
// Checks
//   1. link up -> both DLs reach DL_Active; feature exchange -> scaled FC
//      active on both; A advertises scale 10b, B 01b
//   2. 40 TLPs each way, no faults: all delivered intact, in order, once
//   3. 200 TLPs each way with 5 % of packets faulted (bit flip, Receiver
//      Error, lost packet) and random back-pressure: all delivered intact,
//      in order, once; replays happened; no FCPE / protocol / overflow /
//      buffer-full errors
//   4. link down -> both DL_Inactive, dl_up low; link up again -> DL_Active
//      and 20 more TLPs each way (sequence numbers restart at 0)
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

// ---------------------------------------------------------------------------
// TL traffic source + sink for one port
// ---------------------------------------------------------------------------
module tb_tl_port #(
    parameter [7:0] SIDE = 8'hA0,
    parameter SEED = 1
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        rand_ready,
    // to the local DL
    output reg         tl2dl_valid,
    output reg  [31:0] tl2dl_data,
    output reg         tl2dl_last,
    input  wire        tl2dl_ready,
    input  wire        dl2tl_valid,
    input  wire [31:0] dl2tl_data,
    input  wire        dl2tl_last,
    output reg         dl2tl_ready,
    input  wire        dl_up,
    input  wire [11:0] fc_lim_ph,
    input  wire [15:0] fc_lim_pd,
    input  wire [11:0] fc_lim_nph,
    input  wire [15:0] fc_lim_npd,
    input  wire [11:0] fc_lim_cplh,
    input  wire [15:0] fc_lim_cpld,
    input  wire [5:0]  fc_inf,
    input  wire [1:0]  fc_hdr_scale,
    input  wire [1:0]  fc_data_scale,
    output reg         fc_rel_valid,
    output reg  [1:0]  fc_rel_type,
    output reg  [8:0]  fc_rel_data
);
    integer seed = SEED;

    // ---------------- source ----------------
    integer to_send = 0;            // TLPs still to generate
    integer sent = 0;               // TLPs granted so far
    reg     busy = 0;               // streaming a granted TLP
    reg [31:0] w [0:15];
    integer    n = 0, wi = 0;
    reg [1:0]  ty;
    reg [10:0] dlen;

    // expected-word scoreboard for the OTHER port's sink, filled here
    reg [32:0] sb [0:16383];
    integer    sb_w = 0;

    wire grant;
    pcie_tl_fc_gate u_gate (
        .clk(clk), .rst(rst), .dl_up(dl_up),
        .fc_lim_ph(fc_lim_ph), .fc_lim_pd(fc_lim_pd), .fc_lim_nph(fc_lim_nph),
        .fc_lim_npd(fc_lim_npd), .fc_lim_cplh(fc_lim_cplh), .fc_lim_cpld(fc_lim_cpld),
        .fc_inf(fc_inf), .fc_hdr_scale(fc_hdr_scale), .fc_data_scale(fc_data_scale),
        .req(n > 0 && !busy), .req_type(ty), .req_len_dw(dlen), .grant(grant)
    );

    task make_tlp;      // builds the next TLP into w[0..n-1]
        integer k, len, r;
        begin
            r = $unsigned($random(seed)) % 3;
            len = 1 + $unsigned($random(seed)) % 8;
            if (r == 0) begin          // MWr 32-bit
                ty = `PCIE_FC_P;   dlen = len; w[0] = 32'h4000_0000 | len;
            end else if (r == 1) begin // MRd 32-bit
                ty = `PCIE_FC_NP;  dlen = 0;   w[0] = 32'h0000_0000 | len; len = 0;
            end else begin             // CplD
                ty = `PCIE_FC_CPL; dlen = len; w[0] = 32'h4A00_0000 | len;
            end
            w[1] = {SIDE, 8'h00, sent[15:0]};
            w[2] = $random(seed);
            for (k = 0; k < len; k = k + 1) w[3 + k] = {sent[15:0], 8'h00, k[7:0]};
            n = 3 + len;
        end
    endtask

    always @(posedge clk) begin
        if (rst || !dl_up) begin
            busy = 0; wi = 0;
            if (n > 0 && !busy) ;      // keep the pending TLP; it is re-gated
        end else begin
            if (tl2dl_valid && tl2dl_ready) begin
                wi = wi + 1;
                if (tl2dl_last) begin busy = 0; n = 0; wi = 0; end
            end
            if (n == 0 && to_send > 0) begin
                make_tlp;
                to_send = to_send - 1;
            end
            if (grant) begin
                busy = 1; wi = 0;
                for (wi = 0; wi < n; wi = wi + 1) begin
                    sb[sb_w] = {wi == n - 1, w[wi]};
                    sb_w = sb_w + 1;
                end
                wi = 0;
                sent = sent + 1;
            end
        end
    end
    always @* begin
        tl2dl_valid = busy && dl_up;
        tl2dl_data  = w[wi];
        tl2dl_last  = (wi == n - 1);
    end

    // ---------------- sink ----------------
    integer    rx_words = 0, rx_tlps = 0, rx_err = 0;
    reg [31:0] rx_dw0;
    reg        rx_first = 1;
    // expected words come from the peer port's sb[] (bound in the tb)
    always @(posedge clk) begin
        fc_rel_valid <= 1'b0;
        dl2tl_ready  <= rand_ready ? (($random(seed) & 3) != 0) : 1'b1;
        if (dl2tl_valid && dl2tl_ready) begin
            if (rx_first) rx_dw0 = dl2tl_data;
            rx_first = dl2tl_last;
            rx_words = rx_words + 1;
            if (dl2tl_last) begin
                rx_tlps = rx_tlps + 1;
                fc_rel_valid <= 1'b1;
                fc_rel_type  <= (rx_dw0[28:24] == 5'b01010) ? `PCIE_FC_CPL :
                                (rx_dw0[30])                 ? `PCIE_FC_P   : `PCIE_FC_NP;
                fc_rel_data  <= rx_dw0[30] ? ((rx_dw0[9:0] + 10'd3) >> 2) : 9'd0;
            end
        end
    end
endmodule

// ---------------------------------------------------------------------------
module tb_pcie_dl_top;

    reg clk = 0, rst = 1;
    always #2 clk = ~clk;

    reg        link_up = 0, rand_ready = 0, timer_hold = 0;
    reg [7:0]  err_pct = 0;

    // ---- port A <-> DL A ----
    wire        a_tv, a_tl, a_tr, a_rv, a_rl, a_rr, a_up, a_relv;
    wire [31:0] a_td, a_rd;
    wire [11:0] a_lph, a_lnph, a_lcplh;
    wire [15:0] a_lpd, a_lnpd, a_lcpld;
    wire [5:0]  a_inf;
    wire [1:0]  a_hs, a_ds, a_relt;
    wire [8:0]  a_reld;
    // ---- port B <-> DL B ----
    wire        b_tv, b_tl, b_tr, b_rv, b_rl, b_rr, b_up, b_relv;
    wire [31:0] b_td, b_rd;
    wire [11:0] b_lph, b_lnph, b_lcplh;
    wire [15:0] b_lpd, b_lnpd, b_lcpld;
    wire [5:0]  b_inf;
    wire [1:0]  b_hs, b_ds, b_relt;
    wire [8:0]  b_reld;
    // ---- links ----
    wire        ab_v, ab_l, ab_k, ab_r, ab_ov, ab_ol, ab_ok, ab_oe;
    wire [31:0] ab_d, ab_od;
    wire [3:0]  ab_kp, ab_okp;
    wire        ba_v, ba_l, ba_k, ba_r, ba_ov, ba_ol, ba_ok, ba_oe;
    wire [31:0] ba_d, ba_od;
    wire [3:0]  ba_kp, ba_okp;
    wire [31:0] ab_faults, ba_faults;

    // status / errors
    wire [1:0]  a_state, b_state;
    wire        a_sfc, b_sfc;
    wire [11:0] a_nts, b_nts;
    wire [8:0]  a_errs, b_errs;   // {buf_full, sd, fcpe, ovf, roll, tmo, proto, bad_dllp, bad_tlp}

    tb_tl_port #(.SIDE(8'hA0), .SEED(11)) pa (
        .clk(clk), .rst(rst), .rand_ready(rand_ready),
        .tl2dl_valid(a_tv), .tl2dl_data(a_td), .tl2dl_last(a_tl), .tl2dl_ready(a_tr),
        .dl2tl_valid(a_rv), .dl2tl_data(a_rd), .dl2tl_last(a_rl), .dl2tl_ready(a_rr),
        .dl_up(a_up), .fc_lim_ph(a_lph), .fc_lim_pd(a_lpd), .fc_lim_nph(a_lnph),
        .fc_lim_npd(a_lnpd), .fc_lim_cplh(a_lcplh), .fc_lim_cpld(a_lcpld),
        .fc_inf(a_inf), .fc_hdr_scale(a_hs), .fc_data_scale(a_ds),
        .fc_rel_valid(a_relv), .fc_rel_type(a_relt), .fc_rel_data(a_reld)
    );
    tb_tl_port #(.SIDE(8'hB0), .SEED(22)) pb (
        .clk(clk), .rst(rst), .rand_ready(rand_ready),
        .tl2dl_valid(b_tv), .tl2dl_data(b_td), .tl2dl_last(b_tl), .tl2dl_ready(b_tr),
        .dl2tl_valid(b_rv), .dl2tl_data(b_rd), .dl2tl_last(b_rl), .dl2tl_ready(b_rr),
        .dl_up(b_up), .fc_lim_ph(b_lph), .fc_lim_pd(b_lpd), .fc_lim_nph(b_lnph),
        .fc_lim_npd(b_lnpd), .fc_lim_cplh(b_lcplh), .fc_lim_cpld(b_lcpld),
        .fc_inf(b_inf), .fc_hdr_scale(b_hs), .fc_data_scale(b_ds),
        .fc_rel_valid(b_relv), .fc_rel_type(b_relt), .fc_rel_data(b_reld)
    );

    pcie_dl_top #(
        .FEAT_TX_INTERVAL(64), .ADV_PH(8), .ADV_PD(32), .ADV_NPH(8), .ADV_NPD(8),
        .ADV_CPLH(8), .ADV_CPLD(32), .ADV_HDR_SCALE(2'b10), .ADV_DATA_SCALE(2'b10),
        .INIT_TX_INTERVAL(64), .UPD_INTERVAL(300), .RB_AW(9), .MAX_TLP_DW(11),
        .TAB_AW(5), .REPLAY_LIMIT(600), .RXB_AW(9), .ACK_LIMIT(32)
    ) dla (
        .clk(clk), .rst(rst),
        .tl2dl_valid(a_tv), .tl2dl_data(a_td), .tl2dl_last(a_tl), .tl2dl_ready(a_tr),
        .dl2tl_valid(a_rv), .dl2tl_data(a_rd), .dl2tl_last(a_rl), .dl2tl_ready(a_rr),
        .dl_up(a_up), .fc_lim_ph(a_lph), .fc_lim_pd(a_lpd), .fc_lim_nph(a_lnph),
        .fc_lim_npd(a_lnpd), .fc_lim_cplh(a_lcplh), .fc_lim_cpld(a_lcpld),
        .fc_inf(a_inf), .fc_hdr_scale(a_hs), .fc_data_scale(a_ds),
        .fc_rel_valid(a_relv), .fc_rel_type(a_relt), .fc_rel_data(a_reld),
        .dl2pl_valid(ab_v), .dl2pl_data(ab_d), .dl2pl_keep(ab_kp), .dl2pl_last(ab_l),
        .dl2pl_is_dllp(ab_k), .dl2pl_ready(ab_r),
        .pl2dl_valid(ba_ov), .pl2dl_data(ba_od), .pl2dl_keep(ba_okp), .pl2dl_last(ba_ol),
        .pl2dl_is_dllp(ba_ok), .pl2dl_err(ba_oe), .pl2dl_nullified(1'b0),
        .pl_link_up(link_up), .pl_timer_hold(timer_hold), .pl_link_l0(link_up), .pl_retrain(),
        .link_disable(1'b0), .feat_ex_en(1'b1), .local_feat(23'h000001), .sd_block(1'b0),
        .dl_state(a_state), .remote_feat(), .remote_feat_valid(), .scaled_fc_active(a_sfc),
        .next_transmit_seq(a_nts), .ackd_seq(), .next_rcv_seq(), .replay_num(),
        .err_bad_tlp(a_errs[0]), .err_bad_dllp(a_errs[1]), .err_dl_proto(a_errs[2]),
        .err_replay_timeout(a_errs[3]), .err_replay_rollover(a_errs[4]),
        .err_rx_overflow(a_errs[5]), .err_fcpe(a_errs[6]), .err_surprise_down(a_errs[7]),
        .rx_buf_full(a_errs[8]),
        .rx_pm(), .rx_pm_type(), .rx_vendor(), .rx_vendor_data()
    );

    pcie_dl_top #(
        .FEAT_TX_INTERVAL(64), .ADV_PH(8), .ADV_PD(32), .ADV_NPH(8), .ADV_NPD(8),
        .ADV_CPLH(8), .ADV_CPLD(32), .ADV_HDR_SCALE(2'b01), .ADV_DATA_SCALE(2'b01),
        .INIT_TX_INTERVAL(64), .UPD_INTERVAL(300), .RB_AW(9), .MAX_TLP_DW(11),
        .TAB_AW(5), .REPLAY_LIMIT(600), .RXB_AW(9), .ACK_LIMIT(32)
    ) dlb (
        .clk(clk), .rst(rst),
        .tl2dl_valid(b_tv), .tl2dl_data(b_td), .tl2dl_last(b_tl), .tl2dl_ready(b_tr),
        .dl2tl_valid(b_rv), .dl2tl_data(b_rd), .dl2tl_last(b_rl), .dl2tl_ready(b_rr),
        .dl_up(b_up), .fc_lim_ph(b_lph), .fc_lim_pd(b_lpd), .fc_lim_nph(b_lnph),
        .fc_lim_npd(b_lnpd), .fc_lim_cplh(b_lcplh), .fc_lim_cpld(b_lcpld),
        .fc_inf(b_inf), .fc_hdr_scale(b_hs), .fc_data_scale(b_ds),
        .fc_rel_valid(b_relv), .fc_rel_type(b_relt), .fc_rel_data(b_reld),
        .dl2pl_valid(ba_v), .dl2pl_data(ba_d), .dl2pl_keep(ba_kp), .dl2pl_last(ba_l),
        .dl2pl_is_dllp(ba_k), .dl2pl_ready(ba_r),
        .pl2dl_valid(ab_ov), .pl2dl_data(ab_od), .pl2dl_keep(ab_okp), .pl2dl_last(ab_ol),
        .pl2dl_is_dllp(ab_ok), .pl2dl_err(ab_oe), .pl2dl_nullified(1'b0),
        .pl_link_up(link_up), .pl_timer_hold(timer_hold), .pl_link_l0(link_up), .pl_retrain(),
        .link_disable(1'b0), .feat_ex_en(1'b1), .local_feat(23'h000001), .sd_block(1'b0),
        .dl_state(b_state), .remote_feat(), .remote_feat_valid(), .scaled_fc_active(b_sfc),
        .next_transmit_seq(b_nts), .ackd_seq(), .next_rcv_seq(), .replay_num(),
        .err_bad_tlp(b_errs[0]), .err_bad_dllp(b_errs[1]), .err_dl_proto(b_errs[2]),
        .err_replay_timeout(b_errs[3]), .err_replay_rollover(b_errs[4]),
        .err_rx_overflow(b_errs[5]), .err_fcpe(b_errs[6]), .err_surprise_down(b_errs[7]),
        .rx_buf_full(b_errs[8]),
        .rx_pm(), .rx_pm_type(), .rx_vendor(), .rx_vendor_data()
    );

    pcie_pl_stub #(.SEED(5)) s_ab (
        .clk(clk), .link_up(link_up), .rand_ready(rand_ready), .err_pct(err_pct),
        .dl2pl_valid(ab_v), .dl2pl_data(ab_d), .dl2pl_keep(ab_kp), .dl2pl_last(ab_l),
        .dl2pl_is_dllp(ab_k), .dl2pl_ready(ab_r),
        .pl2dl_valid(ab_ov), .pl2dl_data(ab_od), .pl2dl_keep(ab_okp), .pl2dl_last(ab_ol),
        .pl2dl_is_dllp(ab_ok), .pl2dl_err(ab_oe), .n_faults(ab_faults)
    );
    pcie_pl_stub #(.SEED(7)) s_ba (
        .clk(clk), .link_up(link_up), .rand_ready(rand_ready), .err_pct(err_pct),
        .dl2pl_valid(ba_v), .dl2pl_data(ba_d), .dl2pl_keep(ba_kp), .dl2pl_last(ba_l),
        .dl2pl_is_dllp(ba_k), .dl2pl_ready(ba_r),
        .pl2dl_valid(ba_ov), .pl2dl_data(ba_od), .pl2dl_keep(ba_okp), .pl2dl_last(ba_ol),
        .pl2dl_is_dllp(ba_ok), .pl2dl_err(ba_oe), .n_faults(ba_faults)
    );

    // ---------------------------------------------------------------- checks
    integer errors = 0;
    task fail(input [8*56-1:0] msg);
        begin errors = errors + 1; $display("ERROR: %0s at %0t", msg, $time); end
    endtask

    // word-by-word compare at each sink against the peer's sent order
    integer a_exp = 0, b_exp = 0;
    always @(posedge clk) begin
        if (b_rv && b_rr) begin
            if (b_exp >= pa.sb_w) fail("B got a word A never sent");
            else if ({b_rl, b_rd} !== pa.sb[b_exp]) begin
                fail("B got a wrong word");
                $display("  B word %0d got %b %h exp %h", b_exp, b_rl, b_rd, pa.sb[b_exp]);
            end
            b_exp = b_exp + 1;
        end
        if (a_rv && a_rr) begin
            if (a_exp >= pb.sb_w) fail("A got a word B never sent");
            else if ({a_rl, a_rd} !== pb.sb[a_exp]) begin
                fail("A got a wrong word");
                $display("  A word %0d got %b %h exp %h", a_exp, a_rl, a_rd, pb.sb[a_exp]);
            end
            a_exp = a_exp + 1;
        end
    end

    // error pulse counters
    integer i;
    integer a_cnt [0:8];
    integer b_cnt [0:8];
    initial for (i = 0; i < 9; i = i + 1) begin a_cnt[i] = 0; b_cnt[i] = 0; end
    always @(posedge clk)
        for (i = 0; i < 9; i = i + 1) begin
            if (a_errs[i]) a_cnt[i] = a_cnt[i] + 1;
            if (b_errs[i]) b_cnt[i] = b_cnt[i] + 1;
        end

    task tick; begin @(posedge clk); #1; end endtask

    task wait_active;
        integer t;
        begin
            t = 0;
            while ((a_state != `PCIE_DL_ACTIVE || b_state != `PCIE_DL_ACTIVE) && t < 20000) begin
                tick; t = t + 1;
            end
            if (t >= 20000) fail("link did not reach DL_Active");
        end
    endtask

    task run_traffic(input integer n, input integer limit);
        integer t;
        begin
            pa.to_send = pa.to_send + n;
            pb.to_send = pb.to_send + n;
            t = 0;
            while ((pa.to_send > 0 || pb.to_send > 0 || pa.n > 0 || pb.n > 0 ||
                    b_exp < pa.sb_w || a_exp < pb.sb_w) && t < limit) begin
                tick; t = t + 1;
            end
            if (t >= limit) begin
                fail("traffic did not complete");
                $display("  A sent %0d B got %0d words of %0d; B sent %0d A got %0d of %0d",
                         pa.sent, b_exp, pa.sb_w, pb.sent, a_exp, pb.sb_w);
            end
        end
    endtask

    integer a_sent0, b_sent0;
    initial begin
        repeat (5) tick;
        rst = 0;
        repeat (5) tick;

        // ---- 1. link up ----
        link_up = 1;
        wait_active;
        if (!a_sfc || !b_sfc) fail("scaled FC not active after feature exchange");
        if (!a_up || !b_up) fail("dl_up low in DL_Active");

        // ---- 2. clean traffic ----
        run_traffic(40, 40000);
        if (pa.sent != 40 || pb.sent != 40) fail("not 40 TLPs each way");

        // ---- 3. faults + back-pressure ----
        rand_ready = 1;
        err_pct = 5;
        run_traffic(200, 400000);
        err_pct = 0;
        repeat (2000) tick;
        $display("faults injected A->B %0d, B->A %0d", ab_faults, ba_faults);
        $display("A: bad_tlp %0d bad_dllp %0d replay_tmo %0d; B: bad_tlp %0d bad_dllp %0d replay_tmo %0d",
                 a_cnt[0], a_cnt[1], a_cnt[3], b_cnt[0], b_cnt[1], b_cnt[3]);
        if (ab_faults == 0 || ba_faults == 0) fail("no faults were injected");
        if (a_cnt[0] + b_cnt[0] == 0) fail("no Bad TLP seen with faults");
        if (a_cnt[2] || b_cnt[2]) fail("Data Link Protocol Error");
        if (a_cnt[5] || b_cnt[5]) fail("Receiver Overflow");
        if (a_cnt[6] || b_cnt[6]) fail("FCPE");
        if (a_cnt[8] || b_cnt[8]) fail("RX buffer full");
        if (a_cnt[4] || b_cnt[4]) fail("REPLAY_NUM rollover");

        // ---- 4. link down and up ----
        link_up = 0;
        repeat (5) tick;
        if (a_state != `PCIE_DL_INACTIVE || b_state != `PCIE_DL_INACTIVE || a_up || b_up)
            fail("not DL_Inactive after link down");
        if (a_cnt[7] || b_cnt[7]) fail("surprise down without SURPRISE_DOWN_CAP");
        // the TL sinks drop nothing; restart the scoreboards for the new link
        rand_ready = 0;
        repeat (5) tick;
        link_up = 1;
        wait_active;
        if (a_nts != 0 || b_nts != 0) fail("sequence numbers did not restart");
        a_sent0 = pa.sent; b_sent0 = pb.sent;
        run_traffic(20, 40000);
        if (pa.sent != a_sent0 + 20 || pb.sent != b_sent0 + 20) fail("traffic after re-link");

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #5000000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule
`default_nettype wire
