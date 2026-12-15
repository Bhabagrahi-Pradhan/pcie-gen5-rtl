// =============================================================================
// tb_pcie_tl_fc_gate.v - self-checking test of pcie_tl_fc_gate
//
// Checks: gating at the limit, header and data credits, wrap-around modulo
// 2^[Field Size], infinite credits, scaled field sizes, dl_up reset.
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

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end
endmodule

`default_nettype wire
