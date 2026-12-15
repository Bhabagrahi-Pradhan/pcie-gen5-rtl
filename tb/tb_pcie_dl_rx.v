// =============================================================================
// tb_pcie_dl_rx.v - self-checking test for pcie_dl_rx (TLP receive checks,
//                   store-and-forward, Ack/Nak scheduling, DLLP hand-off)
//
// A PL model sends framed TLPs (seq beat, DWs, LCRC from an independent
// function) and DLLPs. A TL sink with random back-pressure checks every
// forwarded word against the expected TLPs.
//
// Checks
//   1. good TLPs forwarded intact, NEXT_RCV_SEQ, rx_tlp_seen, FC type and
//      credits (MWr = P, MRd = NP, CplD = Cpl)
//   2. Ack after ACK_LIMIT with ack_seq = NEXT_RCV_SEQ - 1; timer idle when
//      everything is acknowledged
//   3. bad LCRC -> Bad TLP + Nak; a second bad one -> no new Nak, no report;
//      a good TLP clears NAK_SCHEDULED
//   4. duplicate -> immediate Ack, no forward, no error
//   5. out of sequence -> Bad TLP + Nak
//   6. nullified + inverted LCRC -> silent drop; nullified + normal LCRC ->
//      Bad TLP
//   7. Receiver Error -> drop + Nak, no Bad TLP report; runt TLP -> Bad TLP
//   8. DLLP hand-off; DLLP with Receiver Error dropped
//   9. dl_up = 0 -> TLP dropped, no Ack / Nak
//  10. Receiver Overflow -> acknowledged, not forwarded, rx_overflow_err
//  11. RX buffer full -> TLP dropped with Nak, replay accepted later
//  12. dl_inactive resets NEXT_RCV_SEQ
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_dl_rx;

    localparam ACKL = 40;

    reg clk = 0, rst = 1;
    always #2 clk = ~clk;

    reg         dl_inactive = 1, dl_up = 1;
    reg         pv = 0, plast = 0, pdllp = 0, perr = 0, pnull = 0;
    reg  [31:0] pdata = 0;
    reg  [3:0]  pkeep = 4'b1111;
    reg         tl_ready = 1, rand_ready = 0, ovf = 0;
    reg         ack_sent = 0, nak_sent = 0;

    wire        rx_dllp_valid, tl_valid, tl_last, tlp_seen, cr_valid;
    wire [31:0] rx_dw0, tl_data;
    wire [15:0] rx_crc;
    wire [1:0]  cr_type;
    wire [8:0]  cr_data;
    wire        ack_req, nak_req, nak_sched, bad_tlp, ovf_err, buf_full;
    wire [11:0] ack_seq, nrs;

    pcie_dl_rx #(.RXB_AW(5), .ACK_LIMIT(ACKL)) dut (
        .clk(clk), .rst(rst), .dl_inactive(dl_inactive), .dl_up(dl_up),
        .pl2dl_valid(pv), .pl2dl_data(pdata), .pl2dl_keep(pkeep), .pl2dl_last(plast),
        .pl2dl_is_dllp(pdllp), .pl2dl_err(perr), .pl2dl_nullified(pnull),
        .rx_dllp_valid(rx_dllp_valid), .rx_dw0(rx_dw0), .rx_crc(rx_crc),
        .dl2tl_valid(tl_valid), .dl2tl_data(tl_data), .dl2tl_last(tl_last), .dl2tl_ready(tl_ready),
        .rx_tlp_seen(tlp_seen), .rx_cr_valid(cr_valid), .rx_cr_type(cr_type),
        .rx_cr_data(cr_data), .rx_overflow(ovf && cr_valid),
        .ack_req(ack_req), .nak_req(nak_req), .ack_seq(ack_seq),
        .ack_sent(ack_sent), .nak_sent(nak_sent),
        .next_rcv_seq(nrs), .nak_scheduled(nak_sched), .bad_tlp(bad_tlp),
        .rx_overflow_err(ovf_err), .rx_buf_full(buf_full)
    );

    integer errors = 0;
    task fail(input [8*56-1:0] msg);
        begin errors = errors + 1; $display("ERROR: %0s at %0t", msg, $time); end
    endtask
    task tick; begin @(posedge clk); #1; end endtask

    // independent LCRC (Figure 3-16, Table 3-6)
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
                lcrc_field[7-i]  = x[i];    lcrc_field[15-i] = x[8+i];
                lcrc_field[23-i] = x[16+i]; lcrc_field[31-i] = x[24+i];
            end
        end
    endfunction

    // ---- expected TL words (scoreboard) ----
    reg  [32:0] exp_q [0:255];
    integer     exp_w = 0, exp_r = 0;
    integer     n_bad = 0, n_tlp_seen = 0, n_ovf = 0, n_full = 0, n_dllp = 0;
    reg  [1:0]  last_cr_type;
    reg  [8:0]  last_cr_data;

    always @(posedge clk) begin
        tl_ready <= rand_ready ? ($random & 1) : 1'b1;
        if (tl_valid && tl_ready) begin
            if (exp_r >= exp_w) fail("unexpected word to the TL");
            else if ({tl_last, tl_data} != exp_q[exp_r]) begin
                fail("wrong word to the TL");
                $display("  got %b %h exp %h", tl_last, tl_data, exp_q[exp_r]);
            end
            exp_r = exp_r + 1;
        end
        if (bad_tlp)       n_bad = n_bad + 1;
        if (tlp_seen)      n_tlp_seen = n_tlp_seen + 1;
        if (ovf_err)       n_ovf = n_ovf + 1;
        if (buf_full)      n_full = n_full + 1;
        if (rx_dllp_valid) n_dllp = n_dllp + 1;
        if (cr_valid) begin last_cr_type = cr_type; last_cr_data = cr_data; end
    end

    // ---- PL model ----
    reg [31:0] tw [0:31];       // TLP DWs to send
    task beat(input [31:0] d, input [3:0] k, input l, input dl, input e, input n);
        begin
            pv = 1; pdata = d; pkeep = k; plast = l; pdllp = dl; perr = e; pnull = n;
            tick;
            pv = 0; plast = 0; pdllp = 0; perr = 0; pnull = 0;
        end
    endtask

    // send TLP: seq, n DWs from tw[], LCRC (corrupt: 0 good, 1 bad, 2 inverted)
    // err_at: beat index for Receiver Error (-1 none); nul: nullified flag;
    // expect_fwd: push the DWs into the scoreboard
    task send_tlp(input [11:0] seq, input integer n, input integer corrupt,
                  input integer err_at, input nul, input expect_fwd);
        integer i;
        reg [31:0] c, f;
        begin
            c = 32'hFFFFFFFF;
            c = lcrc_byte(c, {4'b0, seq[11:8]});
            c = lcrc_byte(c, seq[7:0]);
            for (i = 0; i < n; i = i + 1) begin
                c = lcrc_byte(c, tw[i][31:24]); c = lcrc_byte(c, tw[i][23:16]);
                c = lcrc_byte(c, tw[i][15:8]);  c = lcrc_byte(c, tw[i][7:0]);
            end
            f = lcrc_field(c);
            if (corrupt == 1) f = f ^ 32'h0000_0100;
            if (corrupt == 2) f = ~f;
            beat({4'b0, seq, 16'h0}, 4'b1100, 1'b0, 1'b0, err_at == 0, 1'b0);
            for (i = 0; i < n; i = i + 1) begin
                beat(tw[i], 4'b1111, 1'b0, 1'b0, err_at == i + 1, 1'b0);
                if (expect_fwd) begin
                    exp_q[exp_w] = {i == n - 1, tw[i]};
                    exp_w = exp_w + 1;
                end
            end
            beat(f, 4'b1111, 1'b1, 1'b0, err_at == n + 1, nul);
        end
    endtask

    task set_tlp(input [31:0] dw0, input integer n, input [7:0] tag);
        integer i;
        begin
            tw[0] = dw0;
            for (i = 1; i < n; i = i + 1) tw[i] = {tag, 8'h00, i[15:0]};
        end
    endtask

    task send_ack; begin ack_sent = 1; tick; ack_sent = 0; end endtask
    task send_nak; begin nak_sent = 1; tick; nak_sent = 0; end endtask

    integer i, b0;
    initial begin
        repeat (3) tick;
        rst = 0; dl_inactive = 0; tick;

        // ---- 1. good TLPs: MWr 2 DW data (P), MRd (NP), CplD 5 DW (Cpl) ----
        set_tlp(32'h4000_0002, 5, 8'hA1);            // MWr 32b, len 2
        send_tlp(12'd0, 5, 0, -1, 0, 1);
        tick;
        if (last_cr_type != `PCIE_FC_P || last_cr_data != 9'd1) fail("MWr credits");
        set_tlp(32'h0000_0001, 3, 8'hA2);            // MRd 32b
        send_tlp(12'd1, 3, 0, -1, 0, 1);
        tick;
        if (last_cr_type != `PCIE_FC_NP || last_cr_data != 9'd0) fail("MRd credits");
        set_tlp(32'h4A00_0005, 8, 8'hA3);            // CplD len 5
        send_tlp(12'd2, 8, 0, -1, 0, 1);
        tick;
        if (last_cr_type != `PCIE_FC_CPL || last_cr_data != 9'd2) fail("CplD credits");
        if (nrs != 12'd3 || n_tlp_seen != 3) fail("NEXT_RCV_SEQ after 3 good TLPs");

        // ---- 2. Ack after the latency limit ----
        if (ack_req) fail("Ack before latency limit");
        repeat (ACKL + 2) tick;
        if (!ack_req || ack_seq != 12'd2) fail("no Ack 2 after latency limit");
        send_ack;
        repeat (ACKL + 5) tick;
        if (ack_req) fail("Ack again with nothing unacknowledged");

        // ---- 3. bad LCRC -> Nak; second bad -> nothing new ----
        rand_ready = 1;
        set_tlp(32'h4000_0001, 4, 8'hB1);
        send_tlp(12'd3, 4, 1, -1, 0, 0);
        tick;
        if (!nak_req || !nak_sched || n_bad != 1 || ack_seq != 12'd2) fail("Nak on bad LCRC");
        send_nak;
        send_tlp(12'd3, 4, 1, -1, 0, 0);
        tick;
        if (nak_req || n_bad != 1) fail("second Nak or report while NAK_SCHEDULED");
        repeat (ACKL + 5) tick;
        if (ack_req) fail("Ack while NAK_SCHEDULED");
        send_tlp(12'd3, 4, 0, -1, 0, 1);              // replayed, good
        tick;
        if (nak_sched || nrs != 12'd4) fail("good TLP did not clear NAK_SCHEDULED");

        // ---- 4. duplicate ----
        set_tlp(32'h4000_0001, 4, 8'hC1);
        send_tlp(12'd1, 4, 0, -1, 0, 0);
        tick;
        if (!ack_req || n_bad != 1 || nrs != 12'd4 || ack_seq != 12'd3) fail("duplicate handling");
        send_ack;

        // ---- 5. out of sequence ----
        send_tlp(12'd9, 4, 0, -1, 0, 0);
        tick;
        if (!nak_req || n_bad != 2) fail("out-of-sequence handling");
        send_nak;
        send_tlp(12'd4, 4, 0, -1, 0, 1);              // clears NAK_SCHEDULED
        tick;

        // ---- 6. nullified ----
        set_tlp(32'h4000_0001, 4, 8'hD1);
        send_tlp(12'd5, 4, 2, -1, 1, 0);              // inverted LCRC: silent
        tick;
        if (nak_req || n_bad != 2 || nrs != 12'd5) fail("nullified TLP not silent");
        send_tlp(12'd5, 4, 0, -1, 1, 0);              // nullified, normal LCRC: bad
        tick;
        if (!nak_req || n_bad != 3) fail("bad nullified TLP");
        send_nak;
        send_tlp(12'd5, 4, 0, -1, 0, 1);
        tick;

        // ---- 7. Receiver Error, runt ----
        set_tlp(32'h4000_0001, 4, 8'hE1);
        send_tlp(12'd6, 4, 0, 2, 0, 0);
        tick;
        if (!nak_req || n_bad != 3) fail("Receiver Error handling");
        send_nak;
        send_tlp(12'd6, 4, 0, -1, 0, 1);
        tick;
        beat({4'b0, 12'd7, 16'h0}, 4'b1100, 1'b1, 1'b0, 1'b0, 1'b0);   // 1-beat runt
        tick;
        if (!nak_req || n_bad != 4) fail("runt TLP not bad");
        send_nak;
        send_tlp(12'd7, 4, 0, -1, 0, 1);
        tick;

        // ---- 8. DLLPs ----
        b0 = n_dllp;
        beat(32'h0000_0123, 4'b1111, 1'b0, 1'b1, 1'b0, 1'b0);
        beat(32'hABCD_0000, 4'b1100, 1'b1, 1'b1, 1'b0, 1'b0);
        tick;
        if (n_dllp != b0 + 1 || rx_dw0 != 32'h0000_0123 || rx_crc != 16'hABCD) fail("DLLP hand-off");
        beat(32'h0000_0456, 4'b1111, 1'b0, 1'b1, 1'b1, 1'b0);
        beat(32'h1234_0000, 4'b1100, 1'b1, 1'b1, 1'b0, 1'b0);
        tick;
        if (n_dllp != b0 + 1) fail("DLLP with Receiver Error not dropped");

        // ---- 9. dl_up = 0 ----
        repeat (ACKL + 5) tick; if (ack_req) send_ack;
        tick;
        dl_up = 0;
        set_tlp(32'h4000_0001, 4, 8'hF1);
        send_tlp(12'd8, 4, 0, -1, 0, 0);
        repeat (ACKL + 5) tick;
        if (nrs != 12'd8 || ack_req || nak_req) fail("TLP accepted while DL_Down");
        dl_up = 1;

        // ---- 10. Receiver Overflow ----
        ovf = 1;
        send_tlp(12'd8, 4, 0, -1, 0, 0);
        ovf = 0;
        tick;
        if (nrs != 12'd9 || n_ovf != 1) fail("Receiver Overflow handling");

        // ---- 11. RX buffer full (32 DWs, TL stalled) ----
        while (exp_r < exp_w) tick;
        rand_ready = 0;
        force tl_ready = 1'b0;
        set_tlp(32'h4000_0001, 10, 8'h71);
        send_tlp(12'd9,  10, 0, -1, 0, 1);
        send_tlp(12'd10, 10, 0, -1, 0, 1);
        send_tlp(12'd11, 10, 0, -1, 0, 1);
        send_tlp(12'd12, 10, 0, -1, 0, 0);            // no room
        tick;
        if (n_full != 1 || !nak_req || nrs != 12'd12) begin fail("RX buffer full handling"); $display("  n_full %0d nak %b nrs %0d", n_full, nak_req, nrs); end
        send_nak;
        release tl_ready;
        while (exp_r < exp_w) tick;
        send_tlp(12'd12, 10, 0, -1, 0, 1);
        tick;
        while (exp_r < exp_w) tick;
        if (nrs != 12'd13) fail("TLP after buffer drained");

        // ---- 12. dl_inactive ----
        dl_inactive = 1; tick; dl_inactive = 0; tick;
        if (nrs != 0 || ack_req || nak_req || nak_sched) fail("dl_inactive reset");

        repeat (5) tick;
        if (exp_r != exp_w) fail("not all expected TLP words reached the TL");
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
