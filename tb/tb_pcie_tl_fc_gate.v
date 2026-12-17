// =============================================================================
// tb_pcie_tl_fc_gate.v - self-checking test of pcie_tl_fc_gate
//
// Checks: gating at the limit, header and data credits, wrap-around modulo
// 2^[Field Size], infinite credits, scaled field sizes, dl_up reset.
// Part 2 (spec-derived boundary vectors, 2.6.1.2 Equations 2-2/2-3 and
// Table 2-45), run for every scale 00b/01b/10b/11b (FS 8/12, 8/12, 10/14,
// 12/16) after a DL_Down/DL_Up so CREDITS_CONSUMED starts at 0:
//   V1 exact fit   : 1H/2D TLP (8 DW) with exactly 1H/2D available -> grant
//   V2 header short: 0H/2D available -> stall, grant once 1 PH arrives
//   V3 data short  : 1H/1D available -> stall, grant once 1 PD arrives
//   V4 payload sizes: 1 DW and 4 DW need 1 data credit, 5 DW needs 2
//   V5 half window : (LIMIT - CUMULATIVE) mod 2^FS == 2^FS/2 -> grant,
//                    == 2^FS/2 + 1 -> stall (header, then data)
//   V6 wrap        : CONSUMED just below 2^FS, LIMIT wrapped past 0:
//                    exact fit -> grant, one short -> stall
//   V7 no data     : a header-only TLP is never stalled by data credits
// Prints "TB PASSED" or "TB FAILED: n errors".
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_tl_fc_gate;
    reg clk = 0, rst = 1, dl_up = 0;
    always #5 clk = ~clk;

    reg  [11:0] lim_ph = 0, lim_nph = 0, lim_cplh = 0;
    reg  [15:0] lim_pd = 0, lim_npd = 0, lim_cpld = 0;
    reg  [5:0]  inf = 0;
    reg  [1:0]  hs = 0, ds = 0;
    reg         req = 0;
    reg  [1:0]  rtype = 0;
    reg  [10:0] rlen = 0;
    wire        grant;
    integer     errors = 0;

    pcie_tl_fc_gate dut (
        .clk(clk), .rst(rst), .dl_up(dl_up),
        .fc_lim_ph(lim_ph), .fc_lim_pd(lim_pd), .fc_lim_nph(lim_nph), .fc_lim_npd(lim_npd),
        .fc_lim_cplh(lim_cplh), .fc_lim_cpld(lim_cpld), .fc_inf(inf),
        .fc_hdr_scale(hs), .fc_data_scale(ds),
        .req(req), .req_type(rtype), .req_len_dw(rlen), .grant(grant)
    );

    // try one TLP: expect grant = exp; if granted, it is consumed on this edge
    task try;
        input [1:0]  t;
        input [10:0] len;
        input        exp;
        input [8*24-1:0] what;
        begin
            rtype = t; rlen = len; req = 1;
            #1;
            if (grant !== exp) begin
                errors = errors + 1;
                $display("ERROR %0s: grant=%b expected %b", what, grant, exp);
            end
            @(posedge clk); #1;
            req = 0;
        end
    endtask

    // hold one TLP pending: grant must stay 0 for 4 clocks, then the missing
    // credit arrives (new limits) and the TLP must be granted on that clock
    task stall_go;
        input [1:0]  t;
        input [10:0] len;
        input [11:0] new_h;
        input [15:0] new_d;
        input [8*24-1:0] what;
        integer k;
        begin
            rtype = t; rlen = len; req = 1;
            for (k = 0; k < 4; k = k + 1) begin
                #1;
                if (grant !== 1'b0) begin
                    errors = errors + 1;
                    $display("ERROR %0s: granted while short", what);
                end
                @(posedge clk); #1;
            end
            lim_ph = new_h; lim_pd = new_d;
            #1;
            if (grant !== 1'b1) begin
                errors = errors + 1;
                $display("ERROR %0s: not granted after credit", what);
            end
            @(posedge clk); #1;
            req = 0;
        end
    endtask

    // part 2: boundary vectors for one scale; P type, nothing infinite
    integer HM, DM, ch, cd;    // 2^FS (hdr, data), CREDITS_CONSUMED model
    task boundary;
        input [1:0] sc;
        begin
            hs = sc; ds = sc; inf = 6'b0;
            HM = (sc == 2'b11) ? 4096  : (sc == 2'b10) ? 1024  : 256;
            DM = (sc == 2'b11) ? 65536 : (sc == 2'b10) ? 16384 : 4096;
            dl_up = 0; @(posedge clk); #1; dl_up = 1;      // CONSUMED = 0
            // V1 exact fit 1H/2D
            lim_ph = 12'd1; lim_pd = 16'd2;
            try(`PCIE_FC_P, 11'd8, 1'b1, "V1 exact 1H/2D");
            // V2 header short: 0H/2D more available
            lim_pd = 16'd4;
            stall_go(`PCIE_FC_P, 11'd8, 12'd2, 16'd4, "V2 hdr short");
            // V3 data short: 1H/1D more available
            lim_ph = 12'd3; lim_pd = 16'd5;
            stall_go(`PCIE_FC_P, 11'd8, 12'd3, 16'd6, "V3 data short");
            // V4 payload sizes (CONSUMED now 3H/6D)
            lim_ph = 12'd6; lim_pd = 16'd8;
            try(`PCIE_FC_P, 11'd1, 1'b1, "V4 1DW = 1 cr");
            try(`PCIE_FC_P, 11'd4, 1'b1, "V4 4DW = 1 cr");
            try(`PCIE_FC_P, 11'd5, 1'b0, "V4 5DW = 2 cr short");
            lim_pd = 16'd10;
            try(`PCIE_FC_P, 11'd5, 1'b1, "V4 5DW = 2 cr");
            ch = 6; cd = 10;                               // CONSUMED 6H/10D
            // V5 half window, header: LIMIT - (ch+1) = HM/2 grants
            lim_ph = (ch + 1 + HM/2) % HM;
            try(`PCIE_FC_P, 11'd0, 1'b1, "V5 hdr diff=2^FS/2");
            ch = ch + 1;
            lim_ph = (ch + 1 + HM/2 + 1) % HM;
            try(`PCIE_FC_P, 11'd0, 1'b0, "V5 hdr diff=2^FS/2+1");
            // V5 half window, data (header kept in range)
            lim_ph = (ch + 4) % HM;
            lim_pd = (cd + 1 + DM/2) % DM;
            try(`PCIE_FC_P, 11'd4, 1'b1, "V5 data diff=2^FS/2");
            ch = ch + 1; cd = cd + 1;
            lim_pd = (cd + 1 + DM/2 + 1) % DM;
            try(`PCIE_FC_P, 11'd4, 1'b0, "V5 data diff=2^FS/2+1");
            // V6 wrap: walk CONSUMED up to 2^FS-1 with in-window limits
            while (ch < HM - 1) begin
                lim_ph = (ch + 1) % HM;
                try(`PCIE_FC_P, 11'd0, 1'b1, "V6 hdr walk");
                ch = ch + 1;
            end
            while (cd < DM - 1) begin
                lim_ph = (ch + 1) % HM; lim_pd = (cd + (((DM - 1 - cd) > 256) ? 256 : (DM - 1 - cd))) % DM;
                try(`PCIE_FC_P, ((((DM - 1 - cd) > 256) ? 256 : (DM - 1 - cd)) * 4) & 11'h7FF, 1'b1, "V6 data walk");
                ch = (ch + 1) % HM; cd = cd + (((DM - 1 - cd) > 256) ? 256 : (DM - 1 - cd));
            end
            // header walk may have wrapped; bring ch to 2^FS-1 again
            while (ch != HM - 1) begin
                lim_ph = (ch + 1) % HM;
                try(`PCIE_FC_P, 11'd0, 1'b1, "V6 hdr rewalk");
                ch = (ch + 1) % HM;
            end
            // now CONSUMED = 2^FS-1 for both; 1H/2D needs LIMIT 0 / 1 (wrapped)
            lim_ph = 12'd0; lim_pd = 16'd0;
            try(`PCIE_FC_P, 11'd8, 1'b0, "V6 wrap data short");
            lim_ph = 12'hFFF & (HM - 1); lim_pd = 16'd1;
            try(`PCIE_FC_P, 11'd8, 1'b0, "V6 wrap hdr short");
            lim_ph = 12'd0; lim_pd = 16'd1;
            try(`PCIE_FC_P, 11'd8, 1'b1, "V6 wrap exact");
            // V7 header-only TLP with zero data credits left
            lim_ph = 12'd1;
            try(`PCIE_FC_P, 11'd0, 1'b1, "V7 no data");
        end
    endtask

    initial begin
        repeat (3) @(posedge clk); #1;
        rst = 0;
        // DL down: nothing is granted
        lim_ph = 12'd2; lim_pd = 16'd8;
        try(`PCIE_FC_P, 11'd4, 1'b0, "dl_down");
        dl_up = 1;
        // posted: 2 hdr, 8 data credits
        try(`PCIE_FC_P, 11'd16, 1'b1, "P 16DW (4 cr)");
        try(`PCIE_FC_P, 11'd17, 1'b0, "P 17DW over data");
        try(`PCIE_FC_P, 11'd16, 1'b1, "P 16DW at limit");
        try(`PCIE_FC_P, 11'd0,  1'b0, "P no hdr credit");
        lim_ph = 12'd3;
        try(`PCIE_FC_P, 11'd0,  1'b1, "P hdr only");
        try(`PCIE_FC_P, 11'd1,  1'b0, "P data exhausted");
        // NP: zero limit blocks, infinite does not
        try(`PCIE_FC_NP, 11'd0, 1'b0, "NP zero limit");
        inf = 6'b001100;
        try(`PCIE_FC_NP, 11'd1, 1'b1, "NP infinite");
        // Cpl wrap-around modulo 2^8: the limit may run at most 2^8/2 ahead,
        // so it is raised in steps of 100 (as UpdateFCs would) past 255
        lim_cplh = 12'd100;
        repeat (100) try(`PCIE_FC_CPL, 11'd0, 1'b1, "Cpl fill 1");
        try(`PCIE_FC_CPL, 11'd0, 1'b0, "Cpl at 100");
        lim_cplh = 12'd200;
        repeat (100) try(`PCIE_FC_CPL, 11'd0, 1'b1, "Cpl fill 2");
        try(`PCIE_FC_CPL, 11'd0, 1'b0, "Cpl at 200");
        lim_cplh = 12'd300 & 12'h0FF;                 // 44 after wrap
        repeat (100) try(`PCIE_FC_CPL, 11'd0, 1'b1, "Cpl fill wrap");
        try(`PCIE_FC_CPL, 11'd0, 1'b0, "Cpl at 300 (wrapped)");
        // Cpl data: 12-bit field, 1024 DW = 256 credits per TLP
        lim_cplh = 12'd100; inf[4] = 1'b1;
        lim_cpld = 16'd1024;
        repeat (4) try(`PCIE_FC_CPL, 11'd1024, 1'b1, "CplD 1024DW");
        try(`PCIE_FC_CPL, 11'd1, 1'b0, "CplD at limit");
        // scaled field size 12 bits for headers: 2^8 more credits not wrapped
        dl_up = 0; @(posedge clk); #1; dl_up = 1;
        hs = 2'b11; lim_ph = 12'd300; lim_pd = 16'd0; inf = 6'b001110;
        repeat (300) try(`PCIE_FC_P, 11'd4, 1'b1, "P scaled fill");
        try(`PCIE_FC_P, 11'd4, 1'b0, "P scaled at 300");

        // part 2: spec-derived boundary vectors for every scale
        boundary(2'b00);
        boundary(2'b01);
        boundary(2'b10);
        boundary(2'b11);

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end
endmodule

`default_nettype wire
