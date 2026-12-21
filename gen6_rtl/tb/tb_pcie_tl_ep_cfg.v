// =============================================================================
// tb_pcie_tl_ep_cfg.v - self-checking test of the Gen6 configuration
//                       registers in pcie_tl_ep_cfg (plan step G15)
//
// Three instances share the register access port:
//   A  defaults: MAX_LINK_SPEED 6 (64 GT/s), FLIT_SUPPORTED 1, EQ64 entry FFh
//   B  Gen5: MAX_LINK_SPEED 5, FLIT_SUPPORTED 0 (no Gen6 registers)
//   C  64 GT/s, x4, EQ64_LANE_CTL 4Fh
//
// Checks (spec 6.1 chapter 7)
//   1. reset values: PCIe Capabilities (Flit Mode Supported), Link
//      Capabilities (Max Link Speed), Link Capabilities 2 (Supported Link
//      Speeds Vector 7Eh / 3Eh), Link Control 2 Target Link Speed and the
//      target_link_speed output
//   2. Link Control write mask (21CBh with Flit Mode, 01CBh without),
//      Flit Mode Disable RW and the flit_mode_dis output, cleared by rst
//   3. Target Link Speed write -> target_link_speed output
//   4. Flit Mode Status follows flit_mode_status on A, reads 0 on B
//   5. extended capability list from 0x100: Null (0000h) -> Physical Layer
//      64.0 GT/s (0031h) -> Device 3 (002Fh) -> end; B has none (0x100 = 0)
//   6. 64.0 GT/s Status [3:0] follows eq_status_64g; Capabilities / Control
//      read 0; writes to the extended capabilities are ignored (except
//      Device Control 3)
//   7. 64.0 GT/s Lane Equalization Control entries (FFh on A, 4Fh on C)
//   8. Device 3: Capabilities 3 reads 0, Control 3 [6:3] RW with reset 78h,
//      byte enable, reset by rst; B reads 0 and ignores writes
//   9. Device Status 3 Initial Link Width: first legal width captured, held
//      through width changes and rst (DL_Down), cleared by rst_sticky,
//      illegal widths (0, 12) not captured
//  10. unimplemented space (DW 37-63, around the capabilities, last DW)
//      reads 0 on every instance; Vendor / Device ID unchanged
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_pcie_tl_ep_cfg;

    reg         clk = 0, rst = 1, rst_sticky = 1;
    always #5 clk = ~clk;

    reg  [9:0]  rd_reg = 10'd0;
    reg         wr_en = 0;
    reg  [9:0]  wr_reg = 10'd0;
    reg  [31:0] wr_data = 32'h0;
    reg  [3:0]  wr_be = 4'h0;
    reg  [5:0]  link_width = 6'd0;
    reg         flit_st = 0;
    reg  [3:0]  eq64 = 4'h0;

    wire [31:0] rd_a, rd_b, rd_c;
    wire        fmd_a, fmd_b, fmd_c;
    wire [3:0]  tls_a, tls_b, tls_c;

    pcie_tl_ep_cfg u_a (
        .clk(clk), .rst(rst), .rst_sticky(rst_sticky),
        .rd_reg(rd_reg), .rd_data(rd_a),
        .wr_en(wr_en), .wr_reg(wr_reg), .wr_data(wr_data), .wr_be(wr_be),
        .cap_bus_en(1'b0), .cap_bus(8'h00),
        .ev_ur_detected(1'b0), .ev_nonfatal_detected(1'b0), .ev_detected_parity(1'b0),
        .ev_sig_target_abort(1'b0),
        .link_speed(4'd6), .link_width(link_width),
        .flit_mode_status(flit_st), .eq_status_64g(eq64),
        .bus_num(), .io_enable(), .mem_enable(), .bus_master_enable(),
        .bar0(), .bar1(), .bar2(), .bar3(),
        .max_payload_size(), .max_read_request_size(), .rcb_128(), .ext_tag_enable(),
        .msi_enable(), .msi_mme(), .msi_addr(), .msi_data(), .power_state(),
        .flit_mode_dis(fmd_a), .target_link_speed(tls_a)
    );

    pcie_tl_ep_cfg #(.MAX_LINK_SPEED(4'd5), .FLIT_SUPPORTED(0)) u_b (
        .clk(clk), .rst(rst), .rst_sticky(rst_sticky),
        .rd_reg(rd_reg), .rd_data(rd_b),
        .wr_en(wr_en), .wr_reg(wr_reg), .wr_data(wr_data), .wr_be(wr_be),
        .cap_bus_en(1'b0), .cap_bus(8'h00),
        .ev_ur_detected(1'b0), .ev_nonfatal_detected(1'b0), .ev_detected_parity(1'b0),
        .ev_sig_target_abort(1'b0),
        .link_speed(4'd5), .link_width(link_width),
        .flit_mode_status(flit_st), .eq_status_64g(eq64),
        .bus_num(), .io_enable(), .mem_enable(), .bus_master_enable(),
        .bar0(), .bar1(), .bar2(), .bar3(),
        .max_payload_size(), .max_read_request_size(), .rcb_128(), .ext_tag_enable(),
        .msi_enable(), .msi_mme(), .msi_addr(), .msi_data(), .power_state(),
        .flit_mode_dis(fmd_b), .target_link_speed(tls_b)
    );

    pcie_tl_ep_cfg #(.MAX_LINK_WIDTH(6'd4), .EQ64_LANE_CTL(8'h4F)) u_c (
        .clk(clk), .rst(rst), .rst_sticky(rst_sticky),
        .rd_reg(rd_reg), .rd_data(rd_c),
        .wr_en(wr_en), .wr_reg(wr_reg), .wr_data(wr_data), .wr_be(wr_be),
        .cap_bus_en(1'b0), .cap_bus(8'h00),
        .ev_ur_detected(1'b0), .ev_nonfatal_detected(1'b0), .ev_detected_parity(1'b0),
        .ev_sig_target_abort(1'b0),
        .link_speed(4'd6), .link_width(link_width),
        .flit_mode_status(flit_st), .eq_status_64g(eq64),
        .bus_num(), .io_enable(), .mem_enable(), .bus_master_enable(),
        .bar0(), .bar1(), .bar2(), .bar3(),
        .max_payload_size(), .max_read_request_size(), .rcb_128(), .ext_tag_enable(),
        .msi_enable(), .msi_mme(), .msi_addr(), .msi_data(), .power_state(),
        .flit_mode_dis(fmd_c), .target_link_speed(tls_c)
    );

    // -------------------------------------------------------------------------
    integer errors = 0;

    task check;
        input        cond;
        input [8*80-1:0] msg;
        begin
            if (!cond) begin
                $display("ERROR %0t: %0s", $time, msg);
                errors = errors + 1;
            end
        end
    endtask

    // compare one instance's read of DW r with an expected value
    task expect_rd;
        input [7:0]  inst;      // "A", "B", "C"
        input [9:0]  r;
        input [31:0] exp;
        reg   [31:0] got;
        begin
            rd_reg = r;
            #1;
            got = (inst == "A") ? rd_a : (inst == "B") ? rd_b : rd_c;
            if (got !== exp) begin
                $display("ERROR %0t: %s DW %0d (0x%03h) = %08h, expected %08h",
                         $time, inst, r, {r, 2'b00}, got, exp);
                errors = errors + 1;
            end
        end
    endtask

    task wr;
        input [9:0]  r;
        input [31:0] d;
        input [3:0]  be;
        begin
            @(negedge clk);
            wr_en = 1; wr_reg = r; wr_data = d; wr_be = be;
            @(negedge clk);
            wr_en = 0; wr_be = 4'h0;
        end
    endtask

    task pulse_rst;          // TL reset only (DL_Down)
        begin
            @(negedge clk); rst = 1;
            @(negedge clk); @(negedge clk); rst = 0;
        end
    endtask

    // walk the extended capability list of one instance from 0x100
    reg [31:0] h;
    reg [11:0] p;
    integer    n;
    reg [15:0] ids [0:7];
    reg [11:0] offs [0:7];
    task walk;
        input [7:0] inst;
        begin
            n = 0; p = 12'h100;
            while (p != 12'h000 && n < 8) begin
                rd_reg = p[11:2]; #1;
                h = (inst == "A") ? rd_a : (inst == "B") ? rd_b : rd_c;
                if (h == 32'h0) p = 12'h000;          // no extended capabilities
                else begin
                    ids[n] = h[15:0]; offs[n] = p; n = n + 1;
                    p = h[31:20];
                end
            end
        end
    endtask

    integer i;

    initial begin
        // ---- reset: rst_sticky and rst ----
        repeat (3) @(negedge clk);
        rst_sticky = 0; rst = 0;
        repeat (2) @(negedge clk);

        // ---- 1. reset values ----
        expect_rd("A", 10'd0,  32'h00FF_1234);
        expect_rd("A", 10'd24, 32'h8002_0010);
        expect_rd("B", 10'd24, 32'h0002_0010);
        expect_rd("C", 10'd24, 32'h8002_0010);
        expect_rd("A", 10'd27, 32'h0000_0106);   // x16, 64 GT/s
        expect_rd("B", 10'd27, 32'h0000_0105);   // x16, 32 GT/s
        expect_rd("C", 10'd27, 32'h0000_0046);   // x4, 64 GT/s
        expect_rd("A", 10'd35, 32'h0000_007E);   // 2.5 .. 64 GT/s
        expect_rd("B", 10'd35, 32'h0000_003E);   // 2.5 .. 32 GT/s
        expect_rd("A", 10'd36, 32'h0000_0006);
        expect_rd("B", 10'd36, 32'h0000_0005);
        check(tls_a == 4'd6 && tls_c == 4'd6, "1: A/C target_link_speed != 6 after reset");
        check(tls_b == 4'd5, "1: B target_link_speed != 5 after reset");
        check(!fmd_a && !fmd_b && !fmd_c, "1: flit_mode_dis set after reset");
        $display("1. reset values done at %0t", $time);

        // ---- 2. Link Control: Flit Mode Disable ----
        wr(10'd28, 32'hFFFF_FFFF, 4'b0011);
        expect_rd("A", 10'd28, 32'h1006_21CB);   // status: slot clock, width 0, speed 6
        check(fmd_a == 1'b1 && fmd_c == 1'b1, "2: flit_mode_dis not set on A/C");
        check(fmd_b == 1'b0, "2: flit_mode_dis set on B (no Flit Mode)");
        rd_reg = 10'd28; #1;
        check(rd_b[15:0] == 16'h01CB, "2: B Link Control mask != 01CBh");
        wr(10'd28, 32'h0000_2000, 4'b0010);      // byte 1 only: keep 13, clear 8
        rd_reg = 10'd28; #1;
        check(rd_a[15:0] == 16'h20CB, "2: A byte-1 write of Link Control");
        wr(10'd28, 32'h0000_0000, 4'b0011);
        check(fmd_a == 1'b0, "2: flit_mode_dis not cleared by write 0");
        wr(10'd28, 32'h0000_2000, 4'b0010);
        check(fmd_a == 1'b1, "2: flit_mode_dis not set again");
        pulse_rst;
        check(fmd_a == 1'b0, "2: flit_mode_dis not cleared by rst (DL_Down)");
        $display("2. Flit Mode Disable done at %0t", $time);

        // ---- 3. Target Link Speed ----
        wr(10'd36, 32'h0000_0003, 4'b0001);
        check(tls_a == 4'd3 && tls_b == 4'd3 && tls_c == 4'd3, "3: target_link_speed != 3");
        expect_rd("A", 10'd36, 32'h0000_0003);
        wr(10'd36, 32'h0000_0006, 4'b0001);
        check(tls_a == 4'd6, "3: target_link_speed != 6");
        $display("3. Target Link Speed done at %0t", $time);

        // ---- 4. Flit Mode Status ----
        flit_st = 1;
        expect_rd("A", 10'd36, 32'h0400_0006);
        expect_rd("B", 10'd36, 32'h0000_0006);
        flit_st = 0;
        expect_rd("A", 10'd36, 32'h0000_0006);
        $display("4. Flit Mode Status done at %0t", $time);

        // ---- 5. extended capability list ----
        walk("A");
        check(n == 3, "5: A extended capability count != 3");
        check(ids[0] == 16'h0000 && offs[0] == 12'h100, "5: A first capability not Null @100h");
        check(ids[1] == 16'h0031 && offs[1] == 12'h2A0, "5: A second capability not PL 64G @2A0h");
        check(ids[2] == 16'h002F && offs[2] == 12'h2C0, "5: A third capability not Device 3 @2C0h");
        expect_rd("A", 10'd64,  32'h2A00_0000);
        expect_rd("A", 10'd168, 32'h2C01_0031);
        expect_rd("A", 10'd176, 32'h0001_002F);
        walk("C");
        check(n == 3 && ids[1] == 16'h0031 && ids[2] == 16'h002F, "5: C extended capability list");
        walk("B");
        check(n == 0, "5: B has extended capabilities");
        expect_rd("B", 10'd64,  32'h0);
        expect_rd("B", 10'd168, 32'h0);
        expect_rd("B", 10'd176, 32'h0);
        $display("5. extended capability list done at %0t", $time);

        // ---- 6. 64.0 GT/s Status, Capabilities, Control, write protection ----
        eq64 = 4'b0101;
        expect_rd("A", 10'd171, 32'h0000_0005);
        eq64 = 4'b1111;
        expect_rd("A", 10'd171, 32'h0000_000F);
        expect_rd("C", 10'd171, 32'h0000_000F);
        expect_rd("B", 10'd171, 32'h0);
        for (i = 168; i < 176; i = i + 1) wr(i, 32'hFFFF_FFFF, 4'hF);
        wr(10'd64, 32'hFFFF_FFFF, 4'hF);
        wr(10'd176, 32'hFFFF_FFFF, 4'hF);
        wr(10'd177, 32'hFFFF_FFFF, 4'hF);
        wr(10'd179, 32'hFFFF_FFFF, 4'hF);
        expect_rd("A", 10'd64,  32'h2A00_0000);
        expect_rd("A", 10'd168, 32'h2C01_0031);
        expect_rd("A", 10'd169, 32'h0);
        expect_rd("A", 10'd170, 32'h0);
        expect_rd("A", 10'd171, 32'h0000_000F);
        expect_rd("A", 10'd176, 32'h0001_002F);
        expect_rd("A", 10'd177, 32'h0);
        eq64 = 4'b0000;
        expect_rd("A", 10'd171, 32'h0);
        $display("6. 64.0 GT/s Status and write protection done at %0t", $time);

        // ---- 7. 64.0 GT/s Lane Equalization Control ----
        for (i = 172; i < 176; i = i + 1) begin
            expect_rd("A", i, 32'hFFFF_FFFF);
            expect_rd("C", i, 32'h4F4F_4F4F);
            expect_rd("B", i, 32'h0);
        end
        $display("7. Lane Equalization Control done at %0t", $time);

        // ---- 8. Device Capabilities 3 / Device Control 3 ----
        expect_rd("A", 10'd177, 32'h0);
        pulse_rst;                                 // undo the all-ones write above
        expect_rd("A", 10'd178, 32'h0000_0078);    // L0p Enable 1, Target Link Width 111b
        expect_rd("B", 10'd178, 32'h0);
        wr(10'd178, 32'h0000_0000, 4'b0001);
        expect_rd("A", 10'd178, 32'h0);
        wr(10'd178, 32'hFFFF_FFFF, 4'b1110);       // byte 0 not enabled
        expect_rd("A", 10'd178, 32'h0);
        wr(10'd178, 32'hFFFF_FFFF, 4'b0001);
        expect_rd("A", 10'd178, 32'h0000_0078);    // only bits 6:3 are RW
        expect_rd("B", 10'd178, 32'h0);
        wr(10'd178, 32'h0000_0020, 4'b0001);       // Target Link Width 010b (x4), L0p Enable 0
        expect_rd("A", 10'd178, 32'h0000_0020);
        pulse_rst;
        expect_rd("A", 10'd178, 32'h0000_0078);
        $display("8. Device Capabilities / Control 3 done at %0t", $time);

        // ---- 9. Device Status 3 Initial Link Width ----
        expect_rd("A", 10'd179, 32'h0);            // link_width 0 so far: nothing captured
        link_width = 6'd8;
        @(negedge clk); @(negedge clk);
        expect_rd("A", 10'd179, 32'h0000_0003);    // x8
        expect_rd("C", 10'd179, 32'h0000_0003);
        expect_rd("B", 10'd179, 32'h0);            // no Device 3 capability
        link_width = 6'd16;
        @(negedge clk); @(negedge clk);
        expect_rd("A", 10'd179, 32'h0000_0003);    // held
        pulse_rst;
        expect_rd("A", 10'd179, 32'h0000_0003);    // kept through DL_Down
        // rst_sticky clears it; illegal widths are not captured
        link_width = 6'd12;
        @(negedge clk); rst_sticky = 1; rst = 1;
        @(negedge clk); @(negedge clk); rst_sticky = 0; rst = 0;
        @(negedge clk); @(negedge clk);
        expect_rd("A", 10'd179, 32'h0);
        link_width = 6'd0;
        @(negedge clk); @(negedge clk);
        expect_rd("A", 10'd179, 32'h0);
        link_width = 6'd2;
        @(negedge clk); @(negedge clk);
        expect_rd("A", 10'd179, 32'h0000_0001);    // x2
        link_width = 6'd1;
        @(negedge clk); @(negedge clk);
        expect_rd("A", 10'd179, 32'h0000_0001);
        link_width = 6'd4;
        @(negedge clk); rst_sticky = 1; rst = 1;
        @(negedge clk); @(negedge clk); rst_sticky = 0; rst = 0;
        @(negedge clk); @(negedge clk);
        expect_rd("A", 10'd179, 32'h0000_0002);    // x4, captured right after reset
        link_width = 6'd16;
        @(negedge clk); rst_sticky = 1; rst = 1;
        @(negedge clk); @(negedge clk); rst_sticky = 0; rst = 0;
        @(negedge clk); @(negedge clk);
        expect_rd("A", 10'd179, 32'h0000_0004);    // x16
        $display("9. Initial Link Width done at %0t", $time);

        // ---- 10. unimplemented space reads 0 ----
        for (i = 37; i < 64; i = i + 1) begin
            expect_rd("A", i, 32'h0); expect_rd("B", i, 32'h0); expect_rd("C", i, 32'h0);
        end
        for (i = 65; i < 168; i = i + 11) begin
            expect_rd("A", i, 32'h0); expect_rd("B", i, 32'h0);
        end
        expect_rd("A", 10'd167, 32'h0);
        expect_rd("A", 10'd180, 32'h0);
        expect_rd("A", 10'd200, 32'h0);
        expect_rd("A", 10'd1023, 32'h0);
        wr(10'd180, 32'hFFFF_FFFF, 4'hF);
        expect_rd("A", 10'd180, 32'h0);
        expect_rd("A", 10'd0, 32'h00FF_1234);
        expect_rd("B", 10'd0, 32'h00FF_1234);
        $display("10. unimplemented space done at %0t", $time);

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #1000000;
        $display("TB FAILED: timeout");
        $finish;
    end

endmodule

`default_nettype wire
