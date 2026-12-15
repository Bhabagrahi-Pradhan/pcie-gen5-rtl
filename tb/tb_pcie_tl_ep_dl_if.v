// =============================================================================
// tb_pcie_tl_ep_dl_if.v - self-checking test of the TL <-> DL interface
//
// Drives pcie_tl_ep from the DL side and checks:
//   1. nothing is accepted or sent while dl_up = 0 (DL_Down = TL reset)
//   2. a CfgRd0 completion (CplD, 4 DW) is held while CplH has no credit
//   3. the completion goes out once the DL raises the CplH/CplD limits
//   4. fc_rel_* reports 1 NP release (0 data credits) for the CfgRd0
//   5. MSI-style Posted gating: covered by tb_pcie_tl_fc_gate
// Prints "TB PASSED" or "TB FAILED: n errors".
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_tl_ep_dl_if;
    reg clk = 0, rst = 1, dl_up = 0;
    always #5 clk = ~clk;

    reg         rx_valid = 0, rx_last = 0;
    reg  [31:0] rx_data = 0;
    wire        rx_ready;
    wire        tx_valid, tx_last;
    wire [31:0] tx_data;
    reg  [11:0] lim_cplh = 0;
    reg  [15:0] lim_cpld = 0;
    wire        fc_rel_valid;
    wire [1:0]  fc_rel_type;
    wire [8:0]  fc_rel_data;
    integer     errors = 0, tx_cnt = 0, rel_cnt = 0;
    reg  [31:0] tx_dw0;

    pcie_tl_ep dut (
        .clk(clk), .rst(rst),
        .dl2tl_valid(rx_valid), .dl2tl_data(rx_data), .dl2tl_last(rx_last), .dl2tl_ready(rx_ready),
        .tl2dl_valid(tx_valid), .tl2dl_data(tx_data), .tl2dl_last(tx_last), .tl2dl_ready(1'b1),
        .dl_up(dl_up),
        .fc_lim_ph(12'd0), .fc_lim_pd(16'd0), .fc_lim_nph(12'd0), .fc_lim_npd(16'd0),
        .fc_lim_cplh(lim_cplh), .fc_lim_cpld(lim_cpld), .fc_inf(6'b000000),
        .fc_hdr_scale(2'b00), .fc_data_scale(2'b00),
        .msi_req(1'b0), .msi_vector(5'd0), .msi_ready(), .msi_sent(), .msi_fail(),
        .link_speed(4'd5), .link_width(6'd1),
        .fc_rel_valid(fc_rel_valid), .fc_rel_type(fc_rel_type), .fc_rel_data(fc_rel_data),
        .bus_num(), .mem_enable(), .bus_master_enable(), .msi_enable(), .max_payload_size(),
        .err_ur(), .err_malformed(), .err_poisoned(), .err_unexp_cpl(), .dl2tl_overflow()
    );

    always @(posedge clk) begin
        if (tx_valid) begin
            if (tx_cnt == 0) tx_dw0 <= tx_data;
            tx_cnt <= tx_cnt + 1;
        end
        if (fc_rel_valid) begin
            rel_cnt <= rel_cnt + 1;
            if (fc_rel_type != `PCIE_FC_NP || fc_rel_data != 9'd0) begin
                errors = errors + 1;
                $display("ERROR fc_rel type=%0d data=%0d, expected NP/0", fc_rel_type, fc_rel_data);
            end
        end
    end

    task send_dw;
        input [31:0] d;
        input        l;
        begin
            rx_valid = 1; rx_data = d; rx_last = l;
            @(posedge clk); #1;
            rx_valid = 0; rx_last = 0;
        end
    endtask

    task check;
        input cond;
        input [8*40-1:0] what;
        begin
            if (!cond) begin
                errors = errors + 1;
                $display("ERROR %0s", what);
            end
        end
    endtask

    initial begin
        repeat (3) @(posedge clk); #1;
        rst = 0;
        // 1. DL down: RX FIFO held in reset
        repeat (2) @(posedge clk); #1;
        check(rx_ready == 1'b0, "dl2tl_ready must be 0 while DL_Down");
        dl_up = 1;
        @(posedge clk); #1;
        check(rx_ready == 1'b1, "dl2tl_ready must be 1 after DL_Up");
        // 2. CfgRd0, bus 0 dev 0 fn 0, reg 0 (Vendor/Device ID)
        send_dw(32'h0400_0001, 1'b0);
        send_dw(32'h0100_010F, 1'b0);
        send_dw(32'h0000_0000, 1'b1);
        repeat (20) @(posedge clk); #1;
        check(tx_cnt == 0, "completion sent without CplH credit");
        check(rel_cnt == 1, "expected one fc_rel pulse");
        // 3. grant one CplH and one CplD credit
        lim_cplh = 12'd1; lim_cpld = 16'd1;
        repeat (20) @(posedge clk); #1;
        check(tx_cnt == 4, "expected a 4-DW CplD");
        check(tx_dw0 == 32'h4A00_0001, "CplD DW0 mismatch");
        // 4. DL_Down drops everything again
        dl_up = 0;
        @(posedge clk); #1;
        check(rx_ready == 1'b0, "dl2tl_ready must drop on DL_Down");

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end
endmodule

`default_nettype wire
