// =============================================================================
// tb_pcie_dl_cmsm.v - self-checking test for pcie_dl_cmsm (DLCMSM + feature
//                     exchange)
//
// Checks
//   1. reset -> DL_Inactive, dl_up = 0, dl_inactive = 1
//   2. link_disable holds DL_Inactive even with LinkUp
//   3. LinkUp -> DL_Feature, Feature DLLP requested at once, remote fields
//      clear, Feature Ack = 0
//   4. repeat request every FEAT_TX_INTERVAL clocks, paused by pl_timer_hold
//   5. first Feature DLLP recorded (Ack bit follows), second one ignored,
//      scaled_fc_active
//   6. exit DL_Feature on Feature DLLP with Ack = 1
//   7. DL_Init: fc_init_start, dl_up follows fc_init2, fc_done -> DL_Active
//   8. LinkUp drop in DL_Active -> DL_Inactive + surprise_down; remote
//      fields cleared
//   9. exit DL_Feature on InitFC1, and on MRInit; UpdateFC and InitFC2 do
//      not end DL_Feature (3.3: only InitFC1, MRInit, Feature Ack = 1)
//  10. feat_ex_en = 0 -> straight to DL_Init
//  11. sd_block during DL_Active suppresses surprise_down
//  12. LinkUp drop in DL_Feature and DL_Init -> DL_Inactive, no surprise_down
//  13. a Feature DLLP received in DL_Init or DL_Active does not change the
//      remote fields (3.3: recorded only while in DL_Feature)
//  14. second instance with FEAT_SUPPORT = 0 (Feature Exchange not
//      implemented): DL_Inactive -> DL_Init directly even with
//      feat_ex_en = 1, never requests a Feature DLLP, never records one
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_dl_cmsm;

    localparam IV = 8;      // short Feature DLLP interval for the test

    reg         clk = 0, rst = 1;
    reg         pl_link_up = 0, pl_timer_hold = 0;
    reg         link_disable = 0, feat_ex_en = 1, sd_block = 0;
    reg  [22:0] local_feat = 23'h000001;
    reg         rx_feat = 0, rx_feat_ack = 0, rx_fc = 0, rx_mrinit = 0;
    reg  [22:0] rx_feat_sup = 0;
    reg  [1:0]  rx_fc_kind = 0;
    reg         feat_tx_done = 0, fc_init2 = 0, fc_done = 0;

    wire        feat_tx_due, feat_tx_ack, fc_init_start, dl_inactive, dl_up;
    wire        remote_feat_valid, scaled_fc_active, surprise_down;
    wire [22:0] feat_tx_sup, remote_feat;
    wire [1:0]  dl_state;

    pcie_dl_cmsm #(.FEAT_SUPPORT(1), .SURPRISE_DOWN_CAP(1), .FEAT_TX_INTERVAL(IV)) dut (
        .clk(clk), .rst(rst),
        .pl_link_up(pl_link_up), .pl_timer_hold(pl_timer_hold),
        .link_disable(link_disable), .feat_ex_en(feat_ex_en),
        .local_feat(local_feat), .sd_block(sd_block),
        .rx_feat(rx_feat), .rx_feat_ack(rx_feat_ack), .rx_feat_sup(rx_feat_sup),
        .rx_fc(rx_fc), .rx_fc_kind(rx_fc_kind), .rx_mrinit(rx_mrinit),
        .feat_tx_due(feat_tx_due), .feat_tx_done(feat_tx_done),
        .feat_tx_ack(feat_tx_ack), .feat_tx_sup(feat_tx_sup),
        .fc_init_start(fc_init_start), .fc_init2(fc_init2), .fc_done(fc_done),
        .dl_state(dl_state), .dl_inactive(dl_inactive), .dl_up(dl_up),
        .remote_feat(remote_feat), .remote_feat_valid(remote_feat_valid),
        .scaled_fc_active(scaled_fc_active), .surprise_down(surprise_down)
    );

    // second instance: Feature Exchange not implemented (3.2.1 DL_Inactive
    // exit to DL_Init "Port does not support ... Data Link Feature Exchange")
    wire        feat_tx_due_n, remote_feat_valid_n;
    wire [22:0] remote_feat_n;
    wire [1:0]  dl_state_n;
    pcie_dl_cmsm #(.FEAT_SUPPORT(0), .SURPRISE_DOWN_CAP(1), .FEAT_TX_INTERVAL(IV)) dut_nofeat (
        .clk(clk), .rst(rst),
        .pl_link_up(pl_link_up), .pl_timer_hold(pl_timer_hold),
        .link_disable(link_disable), .feat_ex_en(1'b1),
        .local_feat(local_feat), .sd_block(sd_block),
        .rx_feat(rx_feat), .rx_feat_ack(rx_feat_ack), .rx_feat_sup(rx_feat_sup),
        .rx_fc(rx_fc), .rx_fc_kind(rx_fc_kind), .rx_mrinit(rx_mrinit),
        .feat_tx_due(feat_tx_due_n), .feat_tx_done(1'b0),
        .feat_tx_ack(), .feat_tx_sup(),
        .fc_init_start(), .fc_init2(fc_init2), .fc_done(1'b0),
        .dl_state(dl_state_n), .dl_inactive(), .dl_up(),
        .remote_feat(remote_feat_n), .remote_feat_valid(remote_feat_valid_n),
        .scaled_fc_active(), .surprise_down()
    );

    always #2 clk = ~clk;

    integer errors = 0;
    integer sd_count = 0;
    integer i, req_count;
    always @(posedge clk) if (surprise_down) sd_count = sd_count + 1;
    // FEAT_SUPPORT = 0 instance must never request or record a Feature DLLP
    always @(posedge clk) #1 if (feat_tx_due_n || remote_feat_valid_n) begin
        errors = errors + 1;
        $display("ERROR: FEAT_SUPPORT=0 instance requested or recorded a Feature DLLP at %0t", $time);
    end

    task fail(input [8*48-1:0] msg);
        begin
            errors = errors + 1;
            $display("ERROR: %0s (state %0d) at %0t", msg, dl_state, $time);
        end
    endtask

    task tick; begin @(posedge clk); #1; end endtask

    task expect_state(input [1:0] s, input [8*48-1:0] msg);
        begin if (dl_state !== s) fail(msg); end
    endtask

    task send_feat(input ack, input [22:0] sup);
        begin
            rx_feat = 1; rx_feat_ack = ack; rx_feat_sup = sup;
            tick;
            rx_feat = 0; rx_feat_ack = 0;
        end
    endtask

    // bring the link up to DL_Feature from DL_Inactive
    task to_feature;
        begin
            pl_link_up = 1; tick;
            expect_state(`PCIE_DL_FEATURE, "not in DL_Feature");
        end
    endtask

    // DL_Init -> DL_Active
    task finish_init;
        begin
            expect_state(`PCIE_DL_INIT, "not in DL_Init");
            if (!fc_init_start) fail("fc_init_start low in DL_Init");
            if (dl_up) fail("dl_up in FC_INIT1");
            fc_init2 = 1; #1;
            if (!dl_up) fail("dl_up low in FC_INIT2");
            fc_done = 1; tick; fc_done = 0; fc_init2 = 0;
            expect_state(`PCIE_DL_ACTIVE, "not in DL_Active");
            if (!dl_up || dl_inactive || fc_init_start) fail("DL_Active outputs");
        end
    endtask

    initial begin
        // ---- 1. reset ----
        repeat (3) tick;
        rst = 0; tick;
        expect_state(`PCIE_DL_INACTIVE, "reset state");
        if (dl_up || !dl_inactive || feat_tx_due) fail("DL_Inactive outputs");

        // ---- 2. link disabled ----
        link_disable = 1; pl_link_up = 1;
        repeat (3) tick;
        expect_state(`PCIE_DL_INACTIVE, "left DL_Inactive while disabled");
        link_disable = 0; pl_link_up = 0; tick;

        // ---- 3. DL_Feature entry ----
        to_feature;
        if (!feat_tx_due) fail("no Feature DLLP request on entry");
        if (feat_tx_ack || remote_feat_valid || remote_feat != 0) fail("remote fields not clear");
        if (feat_tx_sup != local_feat) fail("feat_tx_sup != local_feat");
        if (dl_up || dl_inactive) fail("DL_Feature reports DL_Up / inactive");

        // ---- 4. repeat timer ----
        feat_tx_done = 1; tick; feat_tx_done = 0;
        if (feat_tx_due) fail("request not cleared by feat_tx_done");
        req_count = 0;
        for (i = 0; i < 3*IV; i = i + 1) begin
            tick;
            if (feat_tx_due) begin
                req_count = req_count + 1;
                feat_tx_done = 1; tick; feat_tx_done = 0; i = i + 1;
            end
        end
        if (req_count < 2 || req_count > 4) fail("Feature DLLP repeat count");
        // hold: no new request for 3*IV clocks
        feat_tx_done = 1; tick; feat_tx_done = 0;
        pl_timer_hold = 1;
        repeat (3*IV) tick;
        if (feat_tx_due) fail("request while pl_timer_hold");
        pl_timer_hold = 0;
        repeat (IV+1) tick;
        if (!feat_tx_due) fail("no request after hold released");
        feat_tx_done = 1; tick; feat_tx_done = 0;

        // ---- 5. record remote features ----
        send_feat(0, 23'h000001);
        expect_state(`PCIE_DL_FEATURE, "left DL_Feature on Ack=0");
        if (!remote_feat_valid || remote_feat != 23'h000001) fail("remote not recorded");
        if (!feat_tx_ack) fail("Feature Ack not set after record");
        if (!scaled_fc_active) fail("scaled_fc_active low");
        send_feat(0, 23'h000000);
        if (remote_feat != 23'h000001) fail("second Feature DLLP overwrote remote");

        // ---- 14. FEAT_SUPPORT = 0 instance went straight to DL_Init ----
        if (dl_state_n !== `PCIE_DL_INIT) fail("FEAT_SUPPORT=0 not in DL_Init");

        // ---- 6. exit on Ack=1 ----
        send_feat(1, 23'h000001);
        finish_init;
        if (!scaled_fc_active) fail("scaled_fc_active lost in DL_Active");
        // ---- 13a. Feature DLLP in DL_Active is ignored ----
        send_feat(1, 23'h7FFFFE);
        if (remote_feat != 23'h000001 || !remote_feat_valid) fail("Feature DLLP in DL_Active changed remote");

        // ---- 8. LinkUp drop in DL_Active -> surprise down ----
        pl_link_up = 0; tick; tick;
        expect_state(`PCIE_DL_INACTIVE, "no DL_Inactive on LinkUp drop");
        if (sd_count != 1) fail("surprise_down not reported once");
        if (remote_feat_valid || remote_feat != 0) fail("remote not cleared in DL_Inactive");

        // ---- 9a. exit DL_Feature on InitFC1 (remote has no feature exch.) ----
        to_feature;
        rx_fc = 1; rx_fc_kind = `PCIE_FCK_UPDATE; tick; rx_fc = 0;
        expect_state(`PCIE_DL_FEATURE, "left DL_Feature on UpdateFC");
        rx_fc = 1; rx_fc_kind = `PCIE_FCK_INIT2; tick; rx_fc = 0;
        expect_state(`PCIE_DL_FEATURE, "left DL_Feature on InitFC2");
        rx_fc = 1; rx_fc_kind = `PCIE_FCK_INIT1; tick; rx_fc = 0;
        expect_state(`PCIE_DL_INIT, "no exit on InitFC1");
        if (scaled_fc_active) fail("scaled_fc_active without remote");
        if (feat_tx_due) fail("Feature request left on in DL_Init");
        // ---- 13b. Feature DLLP in DL_Init is not recorded ----
        send_feat(0, 23'h000001);
        expect_state(`PCIE_DL_INIT, "Feature DLLP changed DL_Init");
        if (remote_feat_valid || remote_feat != 0) fail("Feature DLLP in DL_Init recorded");
        // ---- 12a. LinkUp drop in DL_Init ----
        pl_link_up = 0; tick;
        expect_state(`PCIE_DL_INACTIVE, "no DL_Inactive from DL_Init");

        // ---- 9b. exit on MRInit ----
        to_feature;
        rx_mrinit = 1; tick; rx_mrinit = 0;
        expect_state(`PCIE_DL_INIT, "no exit on MRInit");
        pl_link_up = 0; tick;

        // ---- 12b. LinkUp drop in DL_Feature ----
        to_feature;
        pl_link_up = 0; tick;
        expect_state(`PCIE_DL_INACTIVE, "no DL_Inactive from DL_Feature");

        // ---- 10. feature exchange disabled ----
        feat_ex_en = 0; pl_link_up = 1; tick;
        expect_state(`PCIE_DL_INIT, "feat_ex_en=0 did not go to DL_Init");
        finish_init;

        // ---- 11. sd_block suppresses surprise down ----
        sd_block = 1; tick; sd_block = 0; tick;
        pl_link_up = 0; tick; tick;
        if (sd_count != 1) fail("surprise_down despite sd_block");
        // blocking ends on the next clean DL_Active entry
        pl_link_up = 1; tick; finish_init;
        pl_link_up = 0; tick; tick;
        if (sd_count != 2) fail("surprise_down not re-armed");

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #200000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule
`default_nettype wire
