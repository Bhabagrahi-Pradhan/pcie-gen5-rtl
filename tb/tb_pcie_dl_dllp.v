// =============================================================================
// tb_pcie_dl_dllp.v - self-checking test of pcie_dl_dllp
//
//   * builds every DLLP kind and checks the 32-bit body against the spec
//     layout (Figures 3-5 to 3-12) and the CRC against known vectors
//     (scripts/gen_crc_vectors.py)
//   * loops each built DLLP into the checker and checks the decode
//   * a corrupted CRC gives rx_bad_dllp only; reserved / MR-IOV types and
//     FC types with bit 3 set give rx_unsup only
//   * non-zero Reserved fields are ignored (3.6.2.2) in Ack, Nak, PM, NOP
//   * maximum field values: seq FFFh (Ack/Nak), every FC kind x type x
//     HdrScale x DataScale with VC 7, HdrFC FFh, DataFC FFFh; Vendor FFFFFFh
// Prints "TB PASSED" or "TB FAILED: n errors".
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_dl_dllp;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    integer errors = 0;

    reg  [2:0]  kind = 0;
    reg  [11:0] seq = 0;
    reg  [1:0]  fck = 0, fct = 0, hs = 0, ds = 0;
    reg  [2:0]  vc = 0, pmt = 0;
    reg  [7:0]  hfc = 0;
    reg  [11:0] dfc = 0;
    reg         fack = 0;
    reg  [22:0] fsup = 0;
    reg  [23:0] vend = 0;
    wire [31:0] dw0;
    wire [15:0] crc;

    reg         rv = 0;
    reg  [31:0] rdw = 0;
    reg  [15:0] rcrc = 0;
    wire        bad, unsup, ack, nak, fc, pm, feat, vnd, nop;
    wire [11:0] rseq, rdfc;
    wire [1:0]  rfck, rfct, rhs, rds;
    wire [2:0]  rvc, rpmt;
    wire [7:0]  rhfc;
    wire        rfack;
    wire [22:0] rfsup;
    wire [23:0] rvend;

    pcie_dl_dllp dut (
        .clk(clk), .rst(rst),
        .bld_kind(kind), .bld_seq(seq), .bld_fc_kind(fck), .bld_fc_type(fct), .bld_vc(vc),
        .bld_hdr_scale(hs), .bld_hdr_fc(hfc), .bld_data_scale(ds), .bld_data_fc(dfc),
        .bld_pm_type(pmt), .bld_feat_ack(fack), .bld_feat_sup(fsup), .bld_vendor(vend),
        .bld_dw0(dw0), .bld_crc(crc),
        .rx_valid(rv), .rx_dw0(rdw), .rx_crc(rcrc),
        .rx_bad_dllp(bad), .rx_unsup(unsup), .rx_ack(ack), .rx_nak(nak), .rx_seq(rseq),
        .rx_fc(fc), .rx_fc_kind(rfck), .rx_fc_type(rfct), .rx_fc_vc(rvc),
        .rx_hdr_scale(rhs), .rx_hdr_fc(rhfc), .rx_data_scale(rds), .rx_data_fc(rdfc),
        .rx_pm(pm), .rx_pm_type(rpmt), .rx_feat(feat), .rx_feat_ack(rfack), .rx_feat_sup(rfsup),
        .rx_vendor(vnd), .rx_vendor_data(rvend), .rx_nop(nop)
    );

    task fail;
        input [8*48-1:0] what;
        begin
            errors = errors + 1;
            $display("ERROR %0s (dw0=%h crc=%h)", what, rdw, rcrc);
        end
    endtask

    // check the built DLLP body (and CRC when exp_crc_en), then decode it
    task build_check;
        input [31:0] exp_dw0;
        input        exp_crc_en;
        input [15:0] exp_crc;
        begin
            #1;
            if (dw0 !== exp_dw0) begin
                errors = errors + 1;
                $display("ERROR build kind %0d: dw0 %h expected %h", kind, dw0, exp_dw0);
            end
            if (exp_crc_en && crc !== exp_crc) begin
                errors = errors + 1;
                $display("ERROR build kind %0d: crc %h expected %h", kind, crc, exp_crc);
            end
            rv = 1; rdw = dw0; rcrc = crc;
            @(posedge clk); #1;
            rv = 0;
        end
    endtask

    // count of decode pulses this cycle must be exactly 1
    wire [3:0] npulse = bad + unsup + ack + nak + fc + pm + feat + vnd + nop;
    always @(posedge clk) #2 if (npulse > 1) begin
        errors = errors + 1;
        $display("ERROR more than one decode pulse");
    end

    task send_raw;
        input [31:0] d;
        input [15:0] c;
        begin
            rv = 1; rdw = d; rcrc = c;
            @(posedge clk); #1;
            rv = 0;
        end
    endtask

    wire [15:0] raw_crc;
    reg  [31:0] raw_dw = 0;
    pcie_dl_crc16 u_ref (.dllp(raw_dw), .crc_field(raw_crc));

    integer i, a, b, c, d;
    reg [1:0] hi;
    initial begin
        repeat (2) @(posedge clk); #1;
        rst = 0;

        // ---- Ack seq 0 / Nak seq ABC (CRC vectors from gen_crc_vectors.py) ----
        kind = `PCIE_DLLP_ACK; seq = 12'h000;
        build_check(32'h0000_0000, 1, 16'hb362);
        if (!(ack && rseq == 12'h000)) fail("decode Ack");
        kind = `PCIE_DLLP_NAK; seq = 12'hABC;
        build_check(32'h1000_0ABC, 1, 16'h7bca);
        if (!(nak && rseq == 12'hABC)) fail("decode Nak");

        // ---- InitFC1-P VC0, HdrFC 32, DataFC 512 (vector 40080200) ----
        kind = `PCIE_DLLP_FC; fck = `PCIE_FCK_INIT1; fct = `PCIE_FC_P; vc = 0;
        hs = 2'b00; hfc = 8'd32; ds = 2'b00; dfc = 12'd512;
        build_check(32'h4008_0200, 1, 16'h8ad5);
        if (!(fc && rfck == `PCIE_FCK_INIT1 && rfct == `PCIE_FC_P && rvc == 0 &&
              rhfc == 8'd32 && rdfc == 12'd512 && rhs == 0 && rds == 0)) fail("decode InitFC1-P");
        // ---- InitFC1-NP (vector 50080200) ----
        fct = `PCIE_FC_NP;
        build_check(32'h5008_0200, 1, 16'h61b2);
        if (!(fc && rfct == `PCIE_FC_NP)) fail("decode InitFC1-NP");
        // ---- InitFC2-Cpl VC5, scaled 11b/10b, HdrFC A5, DataFC 3C3 ----
        fck = `PCIE_FCK_INIT2; fct = `PCIE_FC_CPL; vc = 3'd5;
        hs = 2'b11; hfc = 8'hA5; ds = 2'b10; dfc = 12'h3C3;
        build_check({8'hE5, 2'b11, 8'hA5, 2'b10, 12'h3C3}, 0, 16'h0);
        if (!(fc && rfck == `PCIE_FCK_INIT2 && rfct == `PCIE_FC_CPL && rvc == 3'd5 &&
              rhs == 2'b11 && rhfc == 8'hA5 && rds == 2'b10 && rdfc == 12'h3C3)) fail("decode InitFC2-Cpl");
        // ---- UpdateFC-P/NP/Cpl ----
        fck = `PCIE_FCK_UPDATE; vc = 0; hs = 0; ds = 0; hfc = 8'h12; dfc = 12'h345;
        fct = `PCIE_FC_P;   build_check(32'h8004_8345, 0, 16'h0);
        if (!(fc && rfck == `PCIE_FCK_UPDATE && rfct == `PCIE_FC_P)) fail("decode UpdateFC-P");
        fct = `PCIE_FC_NP;  build_check(32'h9004_8345, 0, 16'h0);
        if (!(fc && rfct == `PCIE_FC_NP)) fail("decode UpdateFC-NP");
        fct = `PCIE_FC_CPL; build_check(32'hA004_8345, 0, 16'h0);
        if (!(fc && rfct == `PCIE_FC_CPL)) fail("decode UpdateFC-Cpl");

        // ---- PM DLLPs ----
        kind = `PCIE_DLLP_PM;
        pmt = `PCIE_PM_ENTER_L1;  build_check(32'h2000_0000, 0, 0); if (!(pm && rpmt == 3'd0)) fail("PM_Enter_L1");
        pmt = `PCIE_PM_ENTER_L23; build_check(32'h2100_0000, 0, 0); if (!(pm && rpmt == 3'd1)) fail("PM_Enter_L23");
        pmt = `PCIE_PM_ASPM_L1;   build_check(32'h2300_0000, 0, 0); if (!(pm && rpmt == 3'd3)) fail("PM_AS_Req_L1");
        pmt = `PCIE_PM_REQ_ACK;   build_check(32'h2400_0000, 0, 0); if (!(pm && rpmt == 3'd4)) fail("PM_Request_Ack");

        // ---- Data_Link_Feature: Ack + Scaled FC supported ----
        kind = `PCIE_DLLP_FEATURE; fack = 1; fsup = 23'h000001;
        build_check(32'h0280_0001, 0, 0);
        if (!(feat && rfack && rfsup == 23'h1)) fail("decode Feature");

        // ---- Vendor-specific, NOP ----
        kind = `PCIE_DLLP_VENDOR; vend = 24'hC0FFEE;
        build_check(32'h30C0_FFEE, 0, 0);
        if (!(vnd && rvend == 24'hC0FFEE)) fail("decode Vendor");
        kind = `PCIE_DLLP_NOP; vend = 24'h123456;
        build_check(32'h3112_3456, 0, 0);
        if (!nop) fail("decode NOP");

        // ---- bad CRC: every single-bit CRC flip is caught ----
        kind = `PCIE_DLLP_ACK; seq = 12'h055; #1;
        for (i = 0; i < 16; i = i + 1) begin
            send_raw(dw0, crc ^ (16'h1 << i));
            if (!(bad && !ack)) fail("bad CRC not flagged");
        end
        // and every single-bit body flip
        for (i = 0; i < 32; i = i + 1) begin
            send_raw(dw0 ^ (32'h1 << i), crc);
            if (!bad) fail("body flip not caught");
        end

        // ---- reserved / MR-IOV types with a good CRC ----
        raw_dw = 32'h0100_0000; #1; send_raw(raw_dw, raw_crc); if (!unsup) fail("MRInit 01h not unsup");
        raw_dw = 32'h7000_0000; #1; send_raw(raw_dw, raw_crc); if (!unsup) fail("MRInitFC1 not unsup");
        raw_dw = 32'hB000_0000; #1; send_raw(raw_dw, raw_crc); if (!unsup) fail("MRUpdateFC not unsup");
        raw_dw = 32'h4800_0000; #1; send_raw(raw_dw, raw_crc); if (!unsup) fail("FC bit3 not unsup");
        raw_dw = 32'h2200_0000; #1; send_raw(raw_dw, raw_crc); if (!unsup) fail("PM 22h not unsup");
        raw_dw = 32'hFF00_0000; #1; send_raw(raw_dw, raw_crc); if (!unsup) fail("FFh not unsup");
        // reserved bits in Ack are ignored
        raw_dw = 32'h00FF_F123; #1; send_raw(raw_dw, raw_crc);
        if (!(ack && rseq == 12'h123)) fail("Ack with reserved bits set");
        // reserved bits in Nak, PM and NOP are ignored
        raw_dw = 32'h10FF_FABC; #1; send_raw(raw_dw, raw_crc);
        if (!(nak && rseq == 12'hABC)) fail("Nak with reserved bits set");
        raw_dw = 32'h20FF_FFFF; #1; send_raw(raw_dw, raw_crc);
        if (!(pm && rpmt == 3'd0)) fail("PM_Enter_L1 with reserved bits set");
        raw_dw = 32'h24AB_CDEF; #1; send_raw(raw_dw, raw_crc);
        if (!(pm && rpmt == 3'd4)) fail("PM_Request_Ack with reserved bits set");
        raw_dw = 32'h31FF_FFFF; #1; send_raw(raw_dw, raw_crc);
        if (!(nop && !unsup)) fail("NOP with all-ones content");

        // ---- maximum field values ----
        kind = `PCIE_DLLP_ACK; seq = 12'hFFF;
        build_check(32'h0000_0FFF, 0, 0);
        if (!(ack && rseq == 12'hFFF)) fail("Ack seq FFF");
        kind = `PCIE_DLLP_NAK;
        build_check(32'h1000_0FFF, 0, 0);
        if (!(nak && rseq == 12'hFFF)) fail("Nak seq FFF");
        kind = `PCIE_DLLP_VENDOR; vend = 24'hFFFFFF;
        build_check(32'h30FF_FFFF, 0, 0);
        if (!(vnd && rvend == 24'hFFFFFF)) fail("Vendor FFFFFF");
        kind = `PCIE_DLLP_FC; vc = 3'd7; hfc = 8'hFF; dfc = 12'hFFF;
        for (a = 0; a < 3; a = a + 1)
            for (b = 0; b < 3; b = b + 1)
                for (c = 0; c < 4; c = c + 1)
                    for (d = 0; d < 4; d = d + 1) begin
                        fck = a; fct = b; hs = c; ds = d;
                        hi = (a == `PCIE_FCK_INIT1) ? 2'b01 :
                             (a == `PCIE_FCK_INIT2) ? 2'b11 : 2'b10;
                        build_check({hi, fct, 1'b0, 3'd7, hs, 8'hFF, ds, 12'hFFF}, 0, 0);
                        if (!(fc && rfck == fck && rfct == fct && rvc == 3'd7 &&
                              rhs == hs && rhfc == 8'hFF && rds == ds && rdfc == 12'hFFF))
                            fail("FC max fields decode");
                    end

        if (errors == 0) $display("TB PASSED");
        else             $display("TB FAILED: %0d errors", errors);
        $finish;
    end
endmodule

`default_nettype wire
