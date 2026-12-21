// =============================================================================
// tb_pcie_dl_fc.v - self-checking test for pcie_dl_fc (VC0 FC init, credit
//                   limits, credits allocated / received, UpdateFC schedule)
//
// Checks
//   1. FC_INIT1: InitFC1 set requested P, NP, Cpl in order, repeated after
//      INIT_TX_INTERVAL; paused by pl_timer_hold
//   2. recording InitFC1 values, VC1 DLLP ignored, FI1 only after all three
//   3. FC_INIT2: InitFC2 set restarts at P; FI2 on InitFC2 -> fc_done
//      (and FI2 on a received TLP in a second run)
//   4. limits / infinite flags to the TL; own InitFC fields (adv_*)
//   5. UpdateFC: limit moves by (new - old) mod 2^8 across a wrap; ignored
//      for VC1; FCPE on non-zero value for an infinite type
//   6. credit release -> alloc grows, adv field follows, upd_due set and
//      cleared by upd_done; periodic UpdateFC timer
//   7. Receiver Overflow check: TLPs within allocation pass, the next fails
//   8. scaled FC: values multiplied out (<<2, <<4), own scale fields, FCPE
//      on scale mismatch, scaled update wrap
//   9. dl_inactive clears everything
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_dl_fc;

    localparam IIV = 16, UIV = 20;

    reg         clk = 0, rst = 1;
    reg         dl_inactive = 1, fc_init_start = 0, dl_up = 0, scaled = 0;
    reg         pl_timer_hold = 0, link_l0 = 1;
    reg         rx_fc = 0, rx_tlp_seen = 0;
    reg  [1:0]  rx_fc_kind = 0, rx_fc_type = 0, rx_hdr_scale = 0, rx_data_scale = 0;
    reg  [2:0]  rx_fc_vc = 0;
    reg  [7:0]  rx_hdr_fc = 0;
    reg  [11:0] rx_data_fc = 0;
    reg         fc_rel_valid = 0, rx_cr_valid = 0;
    reg  [1:0]  fc_rel_type = 0, rx_cr_type = 0;
    reg  [8:0]  fc_rel_data = 0, rx_cr_data = 0;
    reg         init_tx_done = 0, upd_done = 0;
    reg  [1:0]  upd_done_type = 0, adv_sel = 0;

    wire        fc_init2, fc_done, rx_overflow, init_tx_due, fcpe;
    wire [11:0] lim_ph, lim_nph, lim_cplh;
    wire [15:0] lim_pd, lim_npd, lim_cpld;
    wire [5:0]  fc_inf;
    wire [1:0]  tl_hs, tl_ds, init_tx_kind, init_tx_type, adv_hs, adv_ds;
    wire [2:0]  upd_due;
    wire [7:0]  adv_hfc;
    wire [11:0] adv_dfc;

    pcie_dl_fc #(.ADV_PH(32), .ADV_PD(256), .ADV_NPH(32), .ADV_NPD(32),
                 .ADV_CPLH(0), .ADV_CPLD(0), .ADV_HDR_SCALE(2'b10),
                 .ADV_DATA_SCALE(2'b10),
                 .INIT_TX_INTERVAL(IIV), .UPD_INTERVAL(UIV)) dut (
        .clk(clk), .rst(rst),
        .flit_mode(1'b0), .rx_fc_ded(1'b0), .rx_ofc(1'b0), .rx_ofc_nph(8'd0), .adv_ded(1'b0), .opt_done(1'b0),
        .fc_merged(), .init_tx_ded(), .opt_due(), .ofc_data(),
        .dl_inactive(dl_inactive), .fc_init_start(fc_init_start),
        .fc_init2(fc_init2), .fc_done(fc_done), .dl_up(dl_up),
        .scaled_fc_active(scaled),
        .pl_timer_hold(pl_timer_hold), .link_l0(link_l0),
        .rx_fc(rx_fc), .rx_fc_kind(rx_fc_kind), .rx_fc_type(rx_fc_type),
        .rx_fc_vc(rx_fc_vc), .rx_hdr_scale(rx_hdr_scale), .rx_hdr_fc(rx_hdr_fc),
        .rx_data_scale(rx_data_scale), .rx_data_fc(rx_data_fc),
        .rx_tlp_seen(rx_tlp_seen),
        .fc_lim_ph(lim_ph), .fc_lim_pd(lim_pd), .fc_lim_nph(lim_nph),
        .fc_lim_npd(lim_npd), .fc_lim_cplh(lim_cplh), .fc_lim_cpld(lim_cpld),
        .fc_inf(fc_inf), .fc_tl_hdr_scale(tl_hs), .fc_tl_data_scale(tl_ds),
        .fc_rel_valid(fc_rel_valid), .fc_rel_type(fc_rel_type), .fc_rel_data(fc_rel_data),
        .rx_cr_valid(rx_cr_valid), .rx_cr_type(rx_cr_type), .rx_cr_data(rx_cr_data),
        .rx_overflow(rx_overflow),
        .init_tx_due(init_tx_due), .init_tx_kind(init_tx_kind), .init_tx_type(init_tx_type),
        .init_tx_done(init_tx_done), .upd_due(upd_due), .upd_done(upd_done),
        .upd_done_type(upd_done_type),
        .adv_sel(adv_sel), .adv_hdr_scale(adv_hs), .adv_hdr_fc(adv_hfc),
        .adv_data_scale(adv_ds), .adv_data_fc(adv_dfc),
        .fcpe(fcpe)
    );

    always #2 clk = ~clk;

    integer errors = 0, fcpe_count = 0, i;
    always @(posedge clk) if (fcpe) fcpe_count = fcpe_count + 1;

    task fail(input [8*52-1:0] msg);
        begin
            errors = errors + 1;
            $display("ERROR: %0s at %0t", msg, $time);
        end
    endtask

    task tick; begin @(posedge clk); #1; end endtask

    // one received FC DLLP
    task fcdllp(input [1:0] kind, input [1:0] typ, input [2:0] vc,
                input [1:0] hs, input [7:0] hfc, input [1:0] ds, input [11:0] dfc);
        begin
            rx_fc = 1; rx_fc_kind = kind; rx_fc_type = typ; rx_fc_vc = vc;
            rx_hdr_scale = hs; rx_hdr_fc = hfc; rx_data_scale = ds; rx_data_fc = dfc;
            tick;
            rx_fc = 0;
        end
    endtask

    // send one InitFC set, checking the order P, NP, Cpl
    task send_set(input [1:0] kind);
        begin
            if (!init_tx_due) fail("no InitFC set requested");
            if (init_tx_kind != kind) fail("wrong InitFC kind");
            if (init_tx_type != `PCIE_FC_P) fail("set does not start with P");
            init_tx_done = 1; tick;
            if (init_tx_type != `PCIE_FC_NP) fail("second of set is not NP");
            tick;
            if (init_tx_type != `PCIE_FC_CPL) fail("third of set is not Cpl");
            tick;
            init_tx_done = 0;
            if (init_tx_due) fail("set still requested after Cpl");
        end
    endtask

    task release_cr(input [1:0] typ, input [8:0] d);
        begin
            fc_rel_valid = 1; fc_rel_type = typ; fc_rel_data = d; tick; fc_rel_valid = 0;
        end
    endtask

    // to a fresh FC_INIT1 from DL_Inactive
    task restart;
        begin
            dl_inactive = 1; fc_init_start = 0; dl_up = 0; tick;
            dl_inactive = 0; tick;
            fc_init_start = 1; tick;
        end
    endtask

    initial begin
        repeat (3) tick;
        rst = 0;
        // ---- 1. FC_INIT1 set ----
        restart;
        if (fc_init2 || fc_done) fail("init flags at start");
        send_set(`PCIE_FCK_INIT1);
        // repeat after the interval
        repeat (IIV) tick;
        if (!init_tx_due) fail("InitFC1 set not repeated");
        send_set(`PCIE_FCK_INIT1);
        pl_timer_hold = 1; repeat (2*IIV) tick;
        if (init_tx_due) fail("InitFC1 set while pl_timer_hold");
        pl_timer_hold = 0;

        // ---- 2. record InitFC1 (P hdr 0x20 data 0x200; NP 0x10/0x0 inf; Cpl inf/inf) ----
        fcdllp(`PCIE_FCK_INIT1, `PCIE_FC_P,  3'd1, 0, 8'h55, 0, 12'h555);   // VC1: ignored
        fcdllp(`PCIE_FCK_INIT1, `PCIE_FC_P,  3'd0, 0, 8'h20, 0, 12'h200);
        fcdllp(`PCIE_FCK_INIT1, `PCIE_FC_NP, 3'd0, 0, 8'h10, 0, 12'h000);
        if (fc_init2) fail("FI1 before all three types");
        // Cpl arrives as InitFC2 (allowed in FC_INIT1)
        fcdllp(`PCIE_FCK_INIT2, `PCIE_FC_CPL, 3'd0, 0, 8'h00, 0, 12'h000);
        if (!fc_init2) fail("no FC_INIT2 after FI1");

        // ---- 4. limits to the TL, own advertisement ----
        if (lim_ph != 12'h020 || lim_pd != 16'h0200) fail("P limits");
        if (lim_nph != 12'h010) fail("NP header limit");
        if (fc_inf != 6'b111000) fail("fc_inf flags");
        if (tl_hs != 2'b11 || tl_ds != 2'b11) fail("TL scale not 11b");
        adv_sel = `PCIE_FC_P; #1;
        if (adv_hfc != 8'd32 || adv_dfc != 12'd256 || adv_hs != 0 || adv_ds != 0) fail("adv P");
        adv_sel = `PCIE_FC_CPL; #1;
        if (adv_hfc != 0 || adv_dfc != 0) fail("adv Cpl not infinite");

        // ---- 3. FC_INIT2: set restarts at P, values ignored ----
        send_set(`PCIE_FCK_INIT2);
        fcdllp(`PCIE_FCK_INIT1, `PCIE_FC_P, 3'd0, 0, 8'h77, 0, 12'h777);
        if (lim_ph != 12'h020) fail("value recorded in FC_INIT2");
        if (fc_done) fail("done on InitFC1 in FC_INIT2");
        fcdllp(`PCIE_FCK_INIT2, `PCIE_FC_NP, 3'd0, 0, 8'h00, 0, 12'h000);
        if (!fc_done || fc_init2) fail("no fc_done on InitFC2");
        if (init_tx_due) fail("InitFC requested after done");
        dl_up = 1; fc_init_start = 0; tick;
        if (!fc_done) fail("fc_done lost when DL_Active");

        // ---- 5. UpdateFC with 8-bit header wrap: 0x20 -> 0xF0 -> 0x10 ----
        fcdllp(`PCIE_FCK_UPDATE, `PCIE_FC_P, 3'd0, 0, 8'hF0, 0, 12'hFFF);
        if (lim_ph != 12'h0F0 || lim_pd != 16'h0FFF) fail("update P");
        fcdllp(`PCIE_FCK_UPDATE, `PCIE_FC_P, 3'd0, 0, 8'h10, 0, 12'h010);
        if (lim_ph != 12'h110 || lim_pd != 16'h1010) fail("update P across wrap");
        fcdllp(`PCIE_FCK_UPDATE, `PCIE_FC_P, 3'd2, 0, 8'h99, 0, 12'h999);
        if (lim_ph != 12'h110) fail("VC2 update not ignored");
        fcdllp(`PCIE_FCK_UPDATE, `PCIE_FC_NP, 3'd0, 0, 8'h12, 0, 12'h000);
        if (lim_nph != 12'h012 || fcpe_count != 0) fail("update NP");
        fcdllp(`PCIE_FCK_UPDATE, `PCIE_FC_NP, 3'd0, 0, 8'h12, 0, 12'h001);
        tick;
        if (fcpe_count != 1) fail("no FCPE on non-zero infinite update");

        // ---- 6. release credits, UpdateFC scheduling ----
        if (upd_due != 0) fail("upd_due before release");
        release_cr(`PCIE_FC_P, 9'd4);
        adv_sel = `PCIE_FC_P; #1;
        if (adv_hfc != 8'd33 || adv_dfc != 12'd260) fail("alloc P after release");
        if (upd_due != 3'b001) fail("no UpdateFC-P due");
        upd_done = 1; upd_done_type = `PCIE_FC_P; tick; upd_done = 0;
        if (upd_due != 0) fail("upd_due not cleared");
        release_cr(`PCIE_FC_CPL, 9'd8);   // infinite: no update
        if (upd_due != 0) fail("UpdateFC for infinite Cpl");
        for (i = 0; i < UIV + 2 && upd_due == 0; i = i + 1) tick;
        if (upd_due != 3'b011) fail("periodic UpdateFC P+NP");
        upd_done = 1; upd_done_type = `PCIE_FC_P; tick;
        upd_done_type = `PCIE_FC_NP; tick; upd_done = 0;

        // ---- 7. Receiver Overflow: NP allocated 32 hdr / 32 data ----
        for (i = 0; i < 32; i = i + 1) begin
            rx_cr_valid = 1; rx_cr_type = `PCIE_FC_NP; rx_cr_data = (i == 0) ? 9'd32 : 9'd0;
            #1;
            if (rx_overflow) fail("overflow within allocation");
            tick;
        end
        rx_cr_data = 0; #1;
        if (!rx_overflow) fail("no overflow on 33rd NP header");
        tick; rx_cr_valid = 0;
        rx_cr_valid = 1; rx_cr_type = `PCIE_FC_CPL; rx_cr_data = 9'd500; #1;
        if (rx_overflow) fail("overflow on infinite Cpl");
        tick; rx_cr_valid = 0;

        // ---- 9. dl_inactive clears ----
        restart;
        if (fc_inf != 0 || lim_ph != 0 || fc_done || upd_due != 0) fail("not cleared by dl_inactive");

        // ---- 8. scaled FC ----
        scaled = 1; #1;
        adv_sel = `PCIE_FC_P; #1;
        if (adv_hs != 2'b10 || adv_ds != 2'b10 || adv_hfc != 8'd8 || adv_dfc != 12'd64) fail("scaled adv P");
        send_set(`PCIE_FCK_INIT1);
        fcdllp(`PCIE_FCK_INIT1, `PCIE_FC_P,   3'd0, 2'b10, 8'h40, 2'b11, 12'h100);
        fcdllp(`PCIE_FCK_INIT1, `PCIE_FC_NP,  3'd0, 2'b01, 8'h08, 2'b01, 12'h008);
        fcdllp(`PCIE_FCK_INIT1, `PCIE_FC_CPL, 3'd0, 2'b11, 8'h00, 2'b11, 12'h000);
        if (lim_ph != 12'h100 || lim_pd != 16'h1000) fail("scaled P limits");
        if (lim_nph != 12'h008 || lim_npd != 16'h0008) fail("scale 01b limits");
        // FI2 by a received TLP
        rx_tlp_seen = 1; tick; rx_tlp_seen = 0;
        if (!fc_done) fail("no fc_done on TLP in FC_INIT2");
        dl_up = 1; fc_init_start = 0;
        // P header field size 10 bits: 0x100 -> HdrFC 0xF0 (=0x3C0) -> 0x10 (=0x040 wrap)
        fcdllp(`PCIE_FCK_UPDATE, `PCIE_FC_P, 3'd0, 2'b10, 8'hF0, 2'b11, 12'h100);
        if (lim_ph != 12'h3C0) fail("scaled update P hdr");
        fcdllp(`PCIE_FCK_UPDATE, `PCIE_FC_P, 3'd0, 2'b10, 8'h10, 2'b11, 12'h100);
        if (lim_ph != 12'h440) fail("scaled update wrap (10-bit)");
        tick;
        i = fcpe_count;
        fcdllp(`PCIE_FCK_UPDATE, `PCIE_FC_P, 3'd0, 2'b01, 8'h10, 2'b11, 12'h100);
        tick;
        if (fcpe_count != i + 1) fail("no FCPE on scale mismatch");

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
