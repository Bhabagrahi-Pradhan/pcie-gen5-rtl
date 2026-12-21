// =============================================================================
// tb_pcie_tl_ep_dl_if.v - self-checking test of the TL <-> DL interface
//
// Drives pcie_tl_ep from the DL side and checks:
//   1. nothing is accepted or sent while dl_up = 0 (DL_Down = TL reset)
//   2. a CfgRd0 completion (CplD, 4 DW) is held while CplH has no credit;
//      fc_rel_* reports 1 NPH + 0 NPD for the CfgRd0
//   3. CfgWr0 release (spec 2.6.1.2): a CfgWr0 (Device Control, 1 DW) sent
//      while the CfgRd0 completion is stalled stays in the RX buffer, so its
//      release waits. Once the CplD leaves, the CfgWr0 is consumed and
//      fc_rel_* reports 1 NPH + 1 NPD exactly once, while its Cpl (no data)
//      is still queued for lack of CplH credit; the Cpl goes when CplH
//      arrives. A CfgRd0 read-back shows the write was applied.
//   4. sticky bit (spec 2.9.1, 7.4): after DL_Down/DL_Up, Device Control is
//      back to its default except Aux Power PM Enable (bit 10, RWS), which
//      keeps its value; rst clears it.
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
    integer     errors = 0, tx_cnt = 0, pkt_cnt = 0, pos = 0;
    integer     rel_cnt = 0, rel_np = 0, rel_npd = 0;
    reg  [31:0] tx_dw0, tx_dw3;     // DW0 and DW3 of the last packet sent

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
        .flit_mode_status(1'b0), .eq_status_64g(4'h0), .flit_mode_dis(), .target_link_speed(),
        .fc_rel_valid(fc_rel_valid), .fc_rel_type(fc_rel_type), .fc_rel_data(fc_rel_data),
        .bus_num(), .mem_enable(), .bus_master_enable(), .msi_enable(), .max_payload_size(),
        .err_ur(), .err_malformed(), .err_poisoned(), .err_unexp_cpl(), .dl2tl_overflow()
    );

    always @(posedge clk) begin
        if (tx_valid) begin
            tx_cnt <= tx_cnt + 1;
            if (pos == 0) tx_dw0 <= tx_data;
            if (pos == 3) tx_dw3 <= tx_data;
            if (tx_last) begin pos <= 0; pkt_cnt <= pkt_cnt + 1; end
            else         pos <= pos + 1;
        end
        if (fc_rel_valid) begin
            rel_cnt <= rel_cnt + 1;
            if (fc_rel_type != `PCIE_FC_NP) begin
                errors = errors + 1;
                $display("ERROR fc_rel type=%0d, expected NP", fc_rel_type);
            end else begin
                rel_np  <= rel_np + 1;
                rel_npd <= rel_npd + fc_rel_data;
            end
        end
    end

    task send_dw;
        input [31:0] d;
        input        l;
        begin
            rx_valid = 1; rx_data = d; rx_last = l;
            @(posedge clk); #1;
            while (!rx_ready) begin @(posedge clk); #1; end
            rx_valid = 0; rx_last = 0;
        end
    endtask

    // Type 0 config requests to bus 0 dev 0 fn 0, Requester ID 0100h
    task cfg_rd;
        input [7:0] tag;
        input [9:0] reg_dw;
        begin
            send_dw(32'h0400_0001, 1'b0);                   // CfgRd0, length 1
            send_dw({16'h0100, tag, 8'h0F}, 1'b0);          // first BE 1111b
            send_dw({20'h0, reg_dw, 2'b00}, 1'b1);
        end
    endtask

    task cfg_wr;
        input [7:0]  tag;
        input [9:0]  reg_dw;
        input [3:0]  fbe;
        input [31:0] wire_dw;                               // payload as on the wire
        begin
            send_dw(32'h4400_0001, 1'b0);                   // CfgWr0, length 1
            send_dw({16'h0100, tag, 4'h0, fbe}, 1'b0);
            send_dw({20'h0, reg_dw, 2'b00}, 1'b0);
            send_dw(wire_dw, 1'b1);
        end
    endtask

    task check;
        input cond;
        input [8*48-1:0] what;
        begin
            if (!cond) begin
                errors = errors + 1;
                $display("ERROR %0s", what);
            end
        end
    endtask

    // Device Control is config DW 26 (offset 68h), low half. Payload byte 0
    // is on [31:24] of the wire DW, so register value 16'hXXYY reads YYXX_0000.
    localparam [9:0] DEVCTL = 10'd26;

    initial begin
        repeat (3) @(posedge clk); #1;
        rst = 0;
        // 1. DL down: RX FIFO held in reset
        repeat (2) @(posedge clk); #1;
        check(rx_ready == 1'b0, "dl2tl_ready must be 0 while DL_Down");
        dl_up = 1;
        @(posedge clk); #1;
        check(rx_ready == 1'b1, "dl2tl_ready must be 1 after DL_Up");
        // 2. CfgRd0 reg 0 (Vendor/Device ID): completion held, 1 NPH released
        cfg_rd(8'h01, 10'd0);
        repeat (20) @(posedge clk); #1;
        check(tx_cnt == 0, "completion sent without CplH credit");
        check(rel_cnt == 1 && rel_np == 1 && rel_npd == 0, "CfgRd0: expected 1 NPH + 0 NPD");
        // 3. CfgWr0 to Device Control while the CplD is stalled:
        //    write 2C30h = default 2810h + MPS 256B (bit 5) + Aux PM En (bit 10)
        cfg_wr(8'h02, DEVCTL, 4'b0011, 32'h302C_0000);
        repeat (20) @(posedge clk); #1;
        check(rel_cnt == 1, "CfgWr0 released while its entry is still held");
        check(tx_cnt == 0, "nothing may be sent yet");
        // CplD for the CfgRd0 may go: the CfgWr0 is consumed and released
        lim_cplh = 12'd1; lim_cpld = 16'd1;
        repeat (20) @(posedge clk); #1;
        check(pkt_cnt == 1 && tx_cnt == 4, "expected one 4-DW CplD");
        check(tx_dw0 == 32'h4A00_0001, "CplD DW0 mismatch");
        check(rel_cnt == 2 && rel_np == 2 && rel_npd == 1, "CfgWr0: expected 1 NPH + 1 NPD once");
        check(pkt_cnt == 1, "CfgWr0 Cpl must wait for CplH");
        lim_cplh = 12'd2;
        repeat (20) @(posedge clk); #1;
        check(pkt_cnt == 2 && tx_cnt == 7, "expected a 3-DW Cpl for the CfgWr0");
        check(tx_dw0 == 32'h0A00_0000, "Cpl DW0 mismatch (SC, no data)");
        check(rel_cnt == 2, "no further release expected");
        // read back: write applied
        cfg_rd(8'h03, DEVCTL);
        lim_cplh = 12'd3; lim_cpld = 16'd2;
        repeat (30) @(posedge clk); #1;
        check(pkt_cnt == 3, "expected read-back CplD");
        check(tx_dw3 == 32'h302C_0000, "Device Control read-back != 2C30h");
        // 4. DL_Down / DL_Up: only the sticky Aux PM Enable survives
        dl_up = 0;
        @(posedge clk); #1;
        check(rx_ready == 1'b0, "dl2tl_ready must drop on DL_Down");
        repeat (3) @(posedge clk); #1;
        dl_up = 1; lim_cplh = 12'd0; lim_cpld = 16'd0;
        @(posedge clk); #1;
        cfg_rd(8'h04, DEVCTL);
        lim_cplh = 12'd1; lim_cpld = 16'd1;
        repeat (30) @(posedge clk); #1;
        check(pkt_cnt == 4, "expected CplD after DL_Up");
        check(tx_dw3 == 32'h102C_0000, "after DL_Down expected 2C10h (aux kept)");
        // rst clears the sticky bit
        rst = 1; repeat (2) @(posedge clk); #1; rst = 0;
        lim_cplh = 12'd0; lim_cpld = 16'd0;
        @(posedge clk); #1;
        cfg_rd(8'h05, DEVCTL);
        lim_cplh = 12'd1; lim_cpld = 16'd1;
        repeat (30) @(posedge clk); #1;
        check(pkt_cnt == 5, "expected CplD after rst");
        check(tx_dw3 == 32'h1028_0000, "after rst expected default 2810h");
        // 5. DL_Down drops everything again
        dl_up = 0;
        @(posedge clk); #1;
        check(rx_ready == 1'b0, "dl2tl_ready must drop on DL_Down");

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end
endmodule

`default_nettype wire
