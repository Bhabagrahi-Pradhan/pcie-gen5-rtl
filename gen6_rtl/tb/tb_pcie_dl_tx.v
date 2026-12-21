// =============================================================================
// tb_pcie_dl_tx.v - self-checking test for the DL transmit path:
//                   pcie_dl_tx + pcie_dl_replay + pcie_dl_dllp (builder)
//
// A PL sink with random back-pressure collects every packet. DLLPs are
// checked by a second pcie_dl_dllp (CRC + decode); TLPs by an independent
// LCRC function in this file.
//
// Checks
//   1. DLLP priority Nak > Ack > InitFC > UpdateFC > Feature, CRC good,
//      fields correct
//   2. TLPs: keep 1100b seq beat, seq 0,1,2..., data intact, LCRC correct
//   3. Ack purges (ACKD_SEQ, rb_empty); Ack of ACKD_SEQ is not an error
//   4. Nak acknowledging part of the buffer -> replay of the rest only,
//      same words; REPLAY_NUM reset by an Ack
//   5. Ack with a never-sent sequence number -> Data Link Protocol Error
//   6. REPLAY_TIMER expiry -> replay_timeout + replay
//   7. 4 replays without progress -> REPLAY_NUM rollover + pl_retrain; the
//      replay waits for Recovery (pl_timer_hold 1 -> 0)
//   8. TLPs blocked while tlp_en = 0 and with 2**TAB_AW TLPs outstanding
//   9. dl_inactive resets NEXT_TRANSMIT_SEQ and ACKD_SEQ
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_dl_tx;

    localparam RLIM = 300;

    reg clk = 0, rst = 1;
    always #2 clk = ~clk;

    reg         dl_inactive = 1, tlp_en = 0, pl_timer_hold = 0;
    reg         nak_req = 0, ack_req = 0;
    reg  [11:0] ack_seq = 0;
    reg         init_tx_due = 0, feat_tx_due = 0;
    reg  [1:0]  init_tx_kind = 0, init_tx_type = 0;
    reg  [2:0]  upd_due = 0;
    reg         rx_ack = 0, rx_nak = 0;
    reg  [11:0] rx_seq = 0;
    reg         ready_rand = 0;

    // TL source
    reg         tl_valid = 0;
    reg  [31:0] tl_data = 0;
    reg         tl_last = 0;
    wire        tl_ready;

    wire        nak_sent, ack_sent, init_tx_done, upd_done, feat_tx_done;
    wire [1:0]  upd_done_type, adv_sel;
    wire [2:0]  bld_kind, bld_vc, bld_pm_type;
    wire [11:0] bld_seq, bld_data_fc;
    wire [1:0]  bld_fc_kind, bld_fc_type, bld_hdr_scale, bld_data_scale;
    wire [7:0]  bld_hdr_fc;
    wire        bld_feat_ack;
    wire [22:0] bld_feat_sup;
    wire [23:0] bld_vendor;
    wire [31:0] bld_dw0;
    wire [15:0] bld_crc;
    wire        pl_valid, pl_last, pl_is_dllp;
    wire [31:0] pl_data;
    wire [3:0]  pl_keep;
    reg         pl_ready = 1;

    wire [11:0] next_seq, ackd_seq;
    wire        tlp_ok, wr_valid, wr_last, rp_req, rp_start, rp_valid, rp_last;
    wire        rp_first, rp_ready, rp_active, rb_empty;
    wire [31:0] wr_data, rp_data;
    wire [1:0]  replay_num;
    wire        dl_proto_err, replay_timeout, replay_rollover, pl_retrain;

    pcie_dl_tx dut (
        .clk(clk), .rst(rst), .dl_inactive(dl_inactive), .tlp_en(tlp_en),
        .tl2dl_valid(tl_valid), .tl2dl_data(tl_data), .tl2dl_last(tl_last), .tl2dl_ready(tl_ready),
        .next_seq(next_seq), .tlp_ok(tlp_ok),
        .wr_valid(wr_valid), .wr_data(wr_data), .wr_last(wr_last),
        .rp_req(rp_req), .rp_start(rp_start), .rp_valid(rp_valid), .rp_data(rp_data),
        .rp_last(rp_last), .rp_first(rp_first), .rp_ready(rp_ready), .rp_active(rp_active),
        .nak_req(nak_req), .ack_req(ack_req), .ack_seq(ack_seq),
        .nak_sent(nak_sent), .ack_sent(ack_sent),
        .init_tx_due(init_tx_due), .init_tx_kind(init_tx_kind), .init_tx_type(init_tx_type),
        .init_tx_done(init_tx_done), .upd_due(upd_due), .upd_done(upd_done),
        .upd_done_type(upd_done_type), .adv_sel(adv_sel),
        .adv_hdr_scale(2'b00), .adv_hdr_fc({6'd0, adv_sel} + 8'h10),
        .adv_data_scale(2'b00), .adv_data_fc({10'd0, adv_sel} + 12'h100),
        .feat_tx_due(feat_tx_due), .feat_tx_ack(1'b1), .feat_tx_sup(23'h000001),
        .feat_tx_done(feat_tx_done),
        .bld_kind(bld_kind), .bld_seq(bld_seq), .bld_fc_kind(bld_fc_kind),
        .bld_fc_type(bld_fc_type), .bld_vc(bld_vc), .bld_hdr_scale(bld_hdr_scale),
        .bld_hdr_fc(bld_hdr_fc), .bld_data_scale(bld_data_scale), .bld_data_fc(bld_data_fc),
        .bld_pm_type(bld_pm_type), .bld_feat_ack(bld_feat_ack), .bld_feat_sup(bld_feat_sup),
        .bld_vendor(bld_vendor), .bld_dw0(bld_dw0), .bld_crc(bld_crc),
        .dl2pl_valid(pl_valid), .dl2pl_data(pl_data), .dl2pl_keep(pl_keep),
        .dl2pl_last(pl_last), .dl2pl_is_dllp(pl_is_dllp), .dl2pl_ready(pl_ready)
    );

    pcie_dl_replay #(.RB_AW(6), .MAX_TLP_DW(8), .TAB_AW(2), .REPLAY_LIMIT(RLIM)) u_rp (
        .clk(clk), .rst(rst), .dl_inactive(dl_inactive), .pl_timer_hold(pl_timer_hold),
        .next_seq(next_seq), .tlp_ok(tlp_ok),
        .wr_valid(wr_valid), .wr_data(wr_data), .wr_last(wr_last),
        .rp_req(rp_req), .rp_start(rp_start), .rp_valid(rp_valid), .rp_data(rp_data),
        .rp_last(rp_last), .rp_first(rp_first), .rp_ready(rp_ready), .rp_active(rp_active),
        .rx_ack(rx_ack), .rx_nak(rx_nak), .rx_seq(rx_seq),
        .ackd_seq(ackd_seq), .replay_num(replay_num), .dl_proto_err(dl_proto_err),
        .replay_timeout(replay_timeout), .replay_rollover(replay_rollover),
        .pl_retrain(pl_retrain), .rb_empty(rb_empty)
    );

    // DLLP builder for the DUT
    pcie_dl_dllp u_bld (
        .clk(clk), .rst(rst), .flit_mode(1'b0), .bld_fc_ded(1'b0), .rx_opt(1'b0),
        .bld_kind(bld_kind), .bld_seq(bld_seq), .bld_fc_kind(bld_fc_kind),
        .bld_fc_type(bld_fc_type), .bld_vc(bld_vc), .bld_hdr_scale(bld_hdr_scale),
        .bld_hdr_fc(bld_hdr_fc), .bld_data_scale(bld_data_scale), .bld_data_fc(bld_data_fc),
        .bld_pm_type(bld_pm_type), .bld_feat_ack(bld_feat_ack), .bld_feat_sup(bld_feat_sup),
        .bld_vendor(bld_vendor), .bld_dw0(bld_dw0), .bld_crc(bld_crc),
        .rx_valid(1'b0), .rx_dw0(32'd0), .rx_crc(16'd0),
        .rx_bad_dllp(), .rx_unsup(), .rx_ack(), .rx_nak(), .rx_seq(), .rx_fc(),
        .rx_fc_kind(), .rx_fc_type(), .rx_fc_vc(), .rx_hdr_scale(), .rx_hdr_fc(),
        .rx_data_scale(), .rx_data_fc(), .rx_pm(), .rx_pm_type(), .rx_feat(),
        .rx_feat_ack(), .rx_feat_sup(), .rx_vendor(), .rx_vendor_data(), .rx_nop()
    );

    // ------------------------------------------------------------------
    // PL sink: random back-pressure, packet collection
    // ------------------------------------------------------------------
    always @(posedge clk) pl_ready <= ready_rand ? ($random & 1) : 1'b1;

    integer errors = 0;
    task fail(input [8*56-1:0] msg);
        begin errors = errors + 1; $display("ERROR: %0s at %0t", msg, $time); end
    endtask

    // independent LCRC (spec Figure 3-16, Table 3-6)
    function [31:0] lcrc_byte;
        input [31:0] c; input [7:0] d;
        integer i; reg [31:0] r;
        begin
            r = c;
            for (i = 0; i < 8; i = i + 1)
                r = {r[30:0], 1'b0} ^ ((r[31] ^ d[i]) ? 32'h04C11DB7 : 32'h0);
            lcrc_byte = r;
        end
    endfunction
    function [31:0] lcrc_field;
        input [31:0] c;
        integer i; reg [31:0] x;
        begin
            x = ~c;
            for (i = 0; i < 8; i = i + 1) begin
                // Table 3-6: result bit 0 -> field bit 7, bit 8 -> 15, ...
                lcrc_field[7-i]  = x[i];    lcrc_field[15-i] = x[8+i];
                lcrc_field[23-i] = x[16+i]; lcrc_field[31-i] = x[24+i];
            end
        end
    endfunction

    reg  [31:0] pkt [0:63];
    reg  [3:0]  pkt_keep0;
    integer     pn = 0;
    reg  [31:0] crc_run;
    integer     b;

    // event log: one entry per packet
    reg  [2:0]  ev_kind [0:255];   // DLLP kind, or 7 = TLP
    reg  [31:0] ev_info [0:255];   // DLLP DW0, or {seq, len, first data[15:0]}
    integer     ev_n = 0;

    // DLLP checker
    reg         ck_valid = 0;
    reg  [31:0] ck_dw0;
    reg  [15:0] ck_crc;
    wire        ck_bad, ck_ack, ck_nak, ck_fc, ck_feat;
    wire [11:0] ck_seq;
    pcie_dl_dllp u_chk (
        .clk(clk), .rst(rst), .flit_mode(1'b0), .bld_fc_ded(1'b0), .rx_opt(1'b0),
        .bld_kind(3'd0), .bld_seq(12'd0), .bld_fc_kind(2'd0), .bld_fc_type(2'd0),
        .bld_vc(3'd0), .bld_hdr_scale(2'd0), .bld_hdr_fc(8'd0), .bld_data_scale(2'd0),
        .bld_data_fc(12'd0), .bld_pm_type(3'd0), .bld_feat_ack(1'b0), .bld_feat_sup(23'd0),
        .bld_vendor(24'd0), .bld_dw0(), .bld_crc(),
        .rx_valid(ck_valid), .rx_dw0(ck_dw0), .rx_crc(ck_crc),
        .rx_bad_dllp(ck_bad), .rx_unsup(), .rx_ack(ck_ack), .rx_nak(ck_nak), .rx_seq(ck_seq),
        .rx_fc(ck_fc), .rx_fc_kind(), .rx_fc_type(), .rx_fc_vc(), .rx_hdr_scale(), .rx_hdr_fc(),
        .rx_data_scale(), .rx_data_fc(), .rx_pm(), .rx_pm_type(), .rx_feat(ck_feat),
        .rx_feat_ack(), .rx_feat_sup(), .rx_vendor(), .rx_vendor_data(), .rx_nop()
    );
    always @(posedge clk) if (ck_bad) fail("DLLP with bad CRC on the link");

    always @(posedge clk) begin
        ck_valid <= 1'b0;
        if (pl_valid && pl_ready) begin
            if (pn == 0) pkt_keep0 = pl_keep;
            pkt[pn] = pl_data;
            pn = pn + 1;
            if (pl_last) begin
                if (pl_is_dllp) begin
                    if (pn != 2 || pkt_keep0 != 4'b1111 || pl_keep != 4'b1100) fail("DLLP beat format");
                    ck_valid <= 1'b1; ck_dw0 <= pkt[0]; ck_crc <= pkt[1][31:16];
                    ev_kind[ev_n] = (pkt[0][31:24] == 8'h00) ? `PCIE_DLLP_ACK :
                                    (pkt[0][31:24] == 8'h10) ? `PCIE_DLLP_NAK :
                                    (pkt[0][31:24] == 8'h02) ? `PCIE_DLLP_FEATURE : `PCIE_DLLP_FC;
                    ev_info[ev_n] = pkt[0];
                end else begin
                    if (pkt_keep0 != 4'b1100 || pkt[0][31:28] != 0 || pkt[0][15:0] != 0) fail("TLP seq beat format");
                    crc_run = 32'hFFFFFFFF;
                    crc_run = lcrc_byte(crc_run, pkt[0][31:24]);
                    crc_run = lcrc_byte(crc_run, pkt[0][23:16]);
                    for (b = 1; b < pn - 1; b = b + 1) begin
                        crc_run = lcrc_byte(crc_run, pkt[b][31:24]);
                        crc_run = lcrc_byte(crc_run, pkt[b][23:16]);
                        crc_run = lcrc_byte(crc_run, pkt[b][15:8]);
                        crc_run = lcrc_byte(crc_run, pkt[b][7:0]);
                    end
                    if (lcrc_field(crc_run) != pkt[pn-1]) begin fail("LCRC mismatch"); $display("  exp %h got %h pn %0d w0 %h w1 %h", lcrc_field(crc_run), pkt[pn-1], pn, pkt[0], pkt[1]); end
                    ev_kind[ev_n] = 3'd7;
                    ev_info[ev_n] = {pkt[0][27:16], 4'd0, pn[7:0] - 8'd2, pkt[1][7:0]};
                end
                ev_n = ev_n + 1;
                pn = 0;
            end
        end
    end

    // ------------------------------------------------------------------
    // TL source: TLP of n DWs, DW i = {tag, 8'hA0 + i}... low byte = tag
    // ------------------------------------------------------------------
    integer tl_q_n = 0;
    reg [7:0] tl_tag [0:31];
    reg [7:0] tl_len [0:31];
    integer   tl_rd = 0, tl_i = 0;

    task queue_tlp(input [7:0] tag, input [7:0] len);
        begin tl_tag[tl_q_n] = tag; tl_len[tl_q_n] = len; tl_q_n = tl_q_n + 1; end
    endtask

    reg [7:0] tl_i8;
    always @(posedge clk) begin
        if (tl_valid && tl_ready) begin
            if (tl_last) begin tl_rd = tl_rd + 1; tl_i = 0; end
            else tl_i = tl_i + 1;
        end
    end
    always @* begin
        tl_i8    = tl_i;
        tl_valid = (tl_rd < tl_q_n);
        tl_data  = {8'h5A, tl_i8, 8'h00, tl_tag[tl_rd]};
        tl_last  = tl_valid && (tl_i8 == tl_len[tl_rd] - 8'd1);
    end

    // count error pulses
    integer n_proto = 0, n_tmo = 0, n_roll = 0, n_rtr = 0;
    always @(posedge clk) begin
        if (dl_proto_err)    n_proto = n_proto + 1;
        if (replay_timeout)  n_tmo   = n_tmo + 1;
        if (replay_rollover) n_roll  = n_roll + 1;
        if (pl_retrain)      n_rtr   = n_rtr + 1;
    end

    // handshake helpers for DLLP requests
    always @(posedge clk) begin
        if (nak_sent) nak_req <= 1'b0;
        if (ack_sent) ack_req <= 1'b0;
        if (feat_tx_done) feat_tx_due <= 1'b0;
        if (upd_done) upd_due[upd_done_type] <= 1'b0;
        if (init_tx_done) begin
            if (init_tx_type == 2'd2) begin init_tx_due <= 1'b0; init_tx_type <= 2'd0; end
            else init_tx_type <= init_tx_type + 2'd1;
        end
    end

    task tick; begin @(posedge clk); #1; end endtask
    task wait_idle(input integer n); begin repeat (n) tick; end endtask
    task acknak(input nak, input [11:0] s);
        begin
            @(posedge clk); #1;
            rx_ack = !nak; rx_nak = nak; rx_seq = s;
            tick;
            rx_ack = 0; rx_nak = 0;
        end
    endtask
    task wait_tlps(input integer n);   // wait until the TL source has sent n TLPs
        integer t;
        begin
            t = 0;
            while (tl_rd < n && t < 5000) begin tick; t = t + 1; end
            if (t >= 5000) fail("TL source stuck");
            wait_idle(10);
        end
    endtask
    function integer find_tlp;      // index of the k-th TLP event from ev index s
        input integer s;
        integer i;
        begin
            find_tlp = -1;
            for (i = ev_n - 1; i >= s; i = i - 1)
                if (ev_kind[i] == 3'd7) find_tlp = i;
        end
    endfunction

    integer e0, i, k;
    initial begin
        repeat (4) tick;
        rst = 0; tick;
        // ---- 1. DLLP priority ----
        dl_inactive = 1; nak_req = 1; tick;
        if (pl_valid) fail("output while dl_inactive");
        dl_inactive = 0;
        @(negedge clk);
        nak_req = 1; ack_req = 1; ack_seq = 12'h123; init_tx_due = 1; init_tx_kind = `PCIE_FCK_INIT1;
        upd_due = 3'b100; feat_tx_due = 1;
        wait_idle(60);
        if (ev_n != 7) fail("expected 7 DLLPs");
        if (ev_info[0] != 32'h1000_0123) fail("first DLLP not Nak 123");
        if (ev_info[1] != 32'h0000_0123) fail("second DLLP not Ack 123");
        if (ev_info[2] != {8'h40, 2'b00, 8'h10, 2'b00, 12'h100}) fail("InitFC1-P fields");
        if (ev_info[3] != {8'h50, 2'b00, 8'h11, 2'b00, 12'h101}) fail("InitFC1-NP fields");
        if (ev_info[4] != {8'h60, 2'b00, 8'h12, 2'b00, 12'h102}) fail("InitFC1-Cpl fields");
        if (ev_info[5] != {8'hA0, 2'b00, 8'h12, 2'b00, 12'h102}) fail("UpdateFC-Cpl fields");
        if (ev_info[6] != 32'h0280_0001) fail("Feature DLLP fields");

        // ---- 8a. no TLP while tlp_en = 0 ----
        ready_rand = 1;
        queue_tlp(8'h01, 8'd3);
        wait_idle(40);
        if (find_tlp(0) != -1) fail("TLP sent while tlp_en = 0");
        // ---- 2. TLPs seq 0, 1, 2 ----
        tlp_en = 1;
        queue_tlp(8'h02, 8'd1);
        queue_tlp(8'h03, 8'd6);
        wait_tlps(3);
        e0 = 7;
        k = 0;
        for (i = 7; i < ev_n; i = i + 1)
            if (ev_kind[i] == 3'd7) begin
                if (ev_info[i][31:20] != k) fail("TLP sequence number");
                k = k + 1;
            end
        if (k != 3) fail("expected 3 TLPs");
        if (next_seq != 12'd3 || rb_empty) fail("next_seq / rb_empty after 3 TLPs");

        // ---- 3. Ack ----
        acknak(0, 12'hFFF);           // = ACKD_SEQ: no error, nothing purged
        acknak(0, 12'd0);
        if (ackd_seq != 12'd0 || rb_empty) fail("Ack 0");
        acknak(0, 12'd2);
        if (ackd_seq != 12'd2 || !rb_empty) fail("Ack 2 did not empty the buffer");
        if (n_proto != 0) fail("protocol error on legal Acks");

        // ---- 5. Ack of a never-sent seq ----
        acknak(0, 12'd10);
        tick;
        if (n_proto != 1 || ackd_seq != 12'd2) fail("no protocol error on Ack 10");

        // ---- 4. Nak 3 with TLPs 3,4 sent -> replay of 4 only ----
        queue_tlp(8'h04, 8'd2);
        queue_tlp(8'h05, 8'd4);
        wait_tlps(5);
        e0 = ev_n;
        acknak(1, 12'd3);
        wait_idle(40);
        i = find_tlp(e0);
        if (i < 0) fail("no replay after Nak");
        else begin
            if (ev_info[i][31:20] != 12'd4 || ev_info[i][7:0] != 8'h05) fail("replayed the wrong TLP");
            if (find_tlp(i + 1) != -1) fail("more than one TLP replayed");
        end
        if (replay_num != 2'd1 || ackd_seq != 12'd3) fail("REPLAY_NUM / ACKD_SEQ after Nak");
        acknak(0, 12'd4);
        if (replay_num != 2'd0 || !rb_empty) fail("Ack after replay");

        // ---- 6. REPLAY_TIMER expiry ----
        queue_tlp(8'h06, 8'd2);
        wait_tlps(6);
        e0 = ev_n;
        repeat (RLIM + 40) tick;
        if (n_tmo != 1) fail("no replay timeout");
        i = find_tlp(e0);
        if (i < 0 || ev_info[i][31:20] != 12'd5) fail("no replay of TLP 5 on timeout");

        // ---- 7. REPLAY_NUM rollover (replay_num is 1 now) ----
        for (k = 0; k < 3; k = k + 1) begin
            acknak(1, 12'd4);          // Nak of ACKD_SEQ: nothing acked
            wait_idle(30);
        end
        if (n_roll != 1 || n_rtr != 1) fail("no REPLAY_NUM rollover / retrain");
        e0 = ev_n;
        wait_idle(30);
        if (find_tlp(e0) != -1) fail("replay before retraining");
        pl_timer_hold = 1; wait_idle(5); pl_timer_hold = 0;
        wait_idle(30);
        if (find_tlp(e0) == -1) fail("no replay after retraining");
        acknak(0, 12'd5);
        if (!rb_empty) fail("buffer not empty after Ack 5");

        // ---- 8b. outstanding cap (4 TLPs) ----
        for (k = 0; k < 6; k = k + 1) queue_tlp(8'h10 + k, 8'd1);
        wait_idle(200);
        if (next_seq != 12'd10) fail("more than 4 TLPs outstanding");
        acknak(0, 12'd7);
        wait_idle(100);
        if (next_seq != 12'd12) fail("TLPs not released after Ack");
        acknak(0, 12'd11);

        // ---- 9. dl_inactive ----
        dl_inactive = 1; tick; dl_inactive = 0; tick;
        if (next_seq != 0 || ackd_seq != 12'hFFF || replay_num != 0 || !rb_empty) fail("dl_inactive reset");

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #400000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule
`default_nettype wire
