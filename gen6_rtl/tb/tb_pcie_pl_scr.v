// =============================================================================
// tb_pcie_pl_scr.v - self-checking test for pcie_pl_scr8b and pcie_pl_scr128b
//
// Each scrambler (TX) feeds a second copy used as descrambler (RX). Single
// symbols are checked on the TX output against the spec Appendix C tables;
// the RX output must always give back what went into the TX.
//
// Checks
//   8b/10b (Appendix C.1)
//     1. COM then 64 x 00h: scrambled bytes and LFSR values match the tables
//     2. SKP does not advance the LFSR; a K symbol (STP) is not scrambled
//        but advances it
//     3. TS1 (PAD link/lane) and EIEOS: D symbols not scrambled, LFSR
//        advances; SKP / FTS / EIOS sets do not hide the data after them
//     4. scr_dis sends data unscrambled
//   128b/130b (Appendix C.2)
//     5. Lane 0 Data Blocks of 00h: bytes and LFSR match the tables
//     6. seeds for Lanes 0-7 (lfsr_init)
//     7. TS1 block: symbol 0 clear, 1-15 scrambled; LFSR advances
//     8. SKP block (AAh and 99h, 16 and 24 bytes): not scrambled, LFSR held;
//        its LFSR output equals the table value
//     9. EIEOS block: not scrambled, LFSR back to the seed after it
//    10. EIOS / FTS / SDS blocks: not scrambled, LFSR advances
//   Both
//    11. random traffic: descrambler output equals scrambler input,
//        and scrambled data differs from the input
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_pl_scr;

    reg clk = 0, rst = 1;
    always #2 clk = ~clk;

    integer errors = 0;
    task fail;
        input [8*80-1:0] msg;
        begin errors = errors + 1; $display("ERROR: %0s at %0t", msg, $time); end
    endtask

    // ---------------------------------------------------------------------
    // Appendix C tables
    // ---------------------------------------------------------------------
    reg [7:0]  t8_data  [0:63];
    reg [15:0] t8_lfsr  [0:31];
    reg [7:0]  t128_data[0:63];
    reg [22:0] t128_lfsr[0:47];
    integer k;
    initial begin
        // C.1: 00h scrambled after reset, 00h..3Fh
        {t8_data[0],t8_data[1],t8_data[2],t8_data[3],t8_data[4],t8_data[5],t8_data[6],t8_data[7],
         t8_data[8],t8_data[9],t8_data[10],t8_data[11],t8_data[12],t8_data[13],t8_data[14],t8_data[15]} =
            128'hFF_17_C0_14_B2_E7_02_82_72_6E_28_A6_BE_6D_BF_8D;
        {t8_data[16],t8_data[17],t8_data[18],t8_data[19],t8_data[20],t8_data[21],t8_data[22],t8_data[23],
         t8_data[24],t8_data[25],t8_data[26],t8_data[27],t8_data[28],t8_data[29],t8_data[30],t8_data[31]} =
            128'hBE_40_A7_E6_2C_D3_E2_B2_07_02_77_2A_CD_34_BE_E0;
        {t8_data[32],t8_data[33],t8_data[34],t8_data[35],t8_data[36],t8_data[37],t8_data[38],t8_data[39],
         t8_data[40],t8_data[41],t8_data[42],t8_data[43],t8_data[44],t8_data[45],t8_data[46],t8_data[47]} =
            128'hA7_5D_24_B1_9B_A1_BD_22_D4_45_1D_D3_D7_EA_76_EE;
        {t8_data[48],t8_data[49],t8_data[50],t8_data[51],t8_data[52],t8_data[53],t8_data[54],t8_data[55],
         t8_data[56],t8_data[57],t8_data[58],t8_data[59],t8_data[60],t8_data[61],t8_data[62],t8_data[63]} =
            128'h2C_DA_1A_FA_28_2D_36_3B_3A_0E_6F_67_CF_06_4C_26;
        // C.1: LFSR for the first 32 advances
        {t8_lfsr[0],t8_lfsr[1],t8_lfsr[2],t8_lfsr[3],t8_lfsr[4],t8_lfsr[5],t8_lfsr[6],t8_lfsr[7]} =
            128'hFFFF_E817_0328_284B_4DE8_E755_404F_4140;
        {t8_lfsr[8],t8_lfsr[9],t8_lfsr[10],t8_lfsr[11],t8_lfsr[12],t8_lfsr[13],t8_lfsr[14],t8_lfsr[15]} =
            128'h4E79_761E_1466_6574_7DBD_B6E5_FDA6_B165;
        {t8_lfsr[16],t8_lfsr[17],t8_lfsr[18],t8_lfsr[19],t8_lfsr[20],t8_lfsr[21],t8_lfsr[22],t8_lfsr[23]} =
            128'h7D09_02E5_E572_673D_34CF_CB54_4743_4DEF;
        {t8_lfsr[24],t8_lfsr[25],t8_lfsr[26],t8_lfsr[27],t8_lfsr[28],t8_lfsr[29],t8_lfsr[30],t8_lfsr[31]} =
            128'hE055_40E0_EE40_54BE_B334_2C7B_7D0C_07E5;
        // C.2: Lane 0, 00h scrambled, 00h..3Fh
        {t128_data[0],t128_data[1],t128_data[2],t128_data[3],t128_data[4],t128_data[5],t128_data[6],t128_data[7],
         t128_data[8],t128_data[9],t128_data[10],t128_data[11],t128_data[12],t128_data[13],t128_data[14],t128_data[15]} =
            128'h6C_BD_94_98_53_C6_D8_CE_50_6A_75_C1_04_4F_C3_07;
        {t128_data[16],t128_data[17],t128_data[18],t128_data[19],t128_data[20],t128_data[21],t128_data[22],t128_data[23],
         t128_data[24],t128_data[25],t128_data[26],t128_data[27],t128_data[28],t128_data[29],t128_data[30],t128_data[31]} =
            128'h75_26_C6_06_A3_B0_B4_AB_05_11_CC_57_4E_69_42_73;
        {t128_data[32],t128_data[33],t128_data[34],t128_data[35],t128_data[36],t128_data[37],t128_data[38],t128_data[39],
         t128_data[40],t128_data[41],t128_data[42],t128_data[43],t128_data[44],t128_data[45],t128_data[46],t128_data[47]} =
            128'h1D_0F_B7_03_E0_45_BA_5E_30_EB_D7_43_2C_5D_F5_D0;
        {t128_data[48],t128_data[49],t128_data[50],t128_data[51],t128_data[52],t128_data[53],t128_data[54],t128_data[55],
         t128_data[56],t128_data[57],t128_data[58],t128_data[59],t128_data[60],t128_data[61],t128_data[62],t128_data[63]} =
            128'h15_41_76_8E_C3_9D_D1_57_CD_FF_76_A1_7A_4C_64_2E;
        // C.2: Lane 0 LFSR for the first 48 advances
        {t128_lfsr[0],t128_lfsr[1],t128_lfsr[2],t128_lfsr[3],t128_lfsr[4],t128_lfsr[5],t128_lfsr[6],t128_lfsr[7]} =
            {23'h1DBFBC,23'h498C2E,23'h1186E9,23'h0FC5AD,23'h7CB75D,23'h3D8DA2,23'h0ECC8F,23'h379717};
        {t128_lfsr[8],t128_lfsr[9],t128_lfsr[10],t128_lfsr[11],t128_lfsr[12],t128_lfsr[13],t128_lfsr[14],t128_lfsr[15]} =
            {23'h046BDF,23'h21D462,23'h423FCE,23'h5177D6,23'h1447EF,23'h67CBA0,23'h794F7A,23'h6CA2AF};
        {t128_lfsr[16],t128_lfsr[17],t128_lfsr[18],t128_lfsr[19],t128_lfsr[20],t128_lfsr[21],t128_lfsr[22],t128_lfsr[23]} =
            {23'h425060,23'h3ED9D6,23'h3DBF74,23'h3C1A8F,23'h7AE2E0,23'h073E71,23'h137D99,23'h70B139};
        {t128_lfsr[24],t128_lfsr[25],t128_lfsr[26],t128_lfsr[27],t128_lfsr[28],t128_lfsr[29],t128_lfsr[30],t128_lfsr[31]} =
            {23'h44F521,23'h559720,23'h1FBBA8,23'h689D9F,23'h376B02,23'h597FFA,23'h297C0E,23'h7E450A};
        {t128_lfsr[32],t128_lfsr[33],t128_lfsr[34],t128_lfsr[35],t128_lfsr[36],t128_lfsr[37],t128_lfsr[38],t128_lfsr[39]} =
            {23'h4BDE36,23'h669B58,23'h6BB530,23'h78C3F9,23'h0322C0,23'h45C7FB,23'h254F6A,23'h323D89};
        {t128_lfsr[40],t128_lfsr[41],t128_lfsr[42],t128_lfsr[43],t128_lfsr[44],t128_lfsr[45],t128_lfsr[46],t128_lfsr[47]} =
            {23'h07FDD2,23'h71DFBC,23'h68726B,23'h799E27,23'h1CFE8A,23'h4AB864,23'h42CB12,23'h04AAF3};
    end

    // ---------------------------------------------------------------------
    // 8b/10b pair
    // ---------------------------------------------------------------------
    reg        s8_dis = 0, s8_v = 0, s8_k = 0;
    reg  [7:0] s8_d = 0;
    wire       t8_v, t8_k, r8_v, r8_k;
    wire [7:0] t8_d, r8_d;
    wire [15:0] t8_l, r8_l;

    pcie_pl_scr8b u_tx8 (.clk(clk), .rst(rst), .scr_dis(s8_dis),
        .in_valid(s8_v), .in_data(s8_d), .in_datak(s8_k),
        .out_valid(t8_v), .out_data(t8_d), .out_datak(t8_k), .lfsr(t8_l));
    pcie_pl_scr8b u_rx8 (.clk(clk), .rst(rst), .scr_dis(s8_dis),
        .in_valid(t8_v), .in_data(t8_d), .in_datak(t8_k),
        .out_valid(r8_v), .out_data(r8_d), .out_datak(r8_k), .lfsr(r8_l));

    // ---------------------------------------------------------------------
    // 128b/130b pair
    // ---------------------------------------------------------------------
    reg  [2:0] seed = 0;
    reg        init = 0, s1_v = 0, s1_bs = 0;
    reg  [7:0] s1_d = 0;
    reg  [1:0] s1_sh = 0;
    wire       t1_v, t1_bs, r1_v, r1_bs;
    wire [7:0] t1_d, r1_d;
    wire [1:0] t1_sh, r1_sh;
    wire [22:0] t1_l, r1_l;

    pcie_pl_scr128b u_tx128 (.clk(clk), .rst(rst), .pam4(1'b0), .lane_seed(seed), .lfsr_init(init),
        .in_valid(s1_v), .in_data(s1_d), .in_block_start(s1_bs), .in_sync_hdr(s1_sh),
        .out_valid(t1_v), .out_data(t1_d), .out_block_start(t1_bs), .out_sync_hdr(t1_sh),
        .out_gray(), .lfsr(t1_l));
    pcie_pl_scr128b #(.RX(1)) u_rx128 (.clk(clk), .rst(rst), .pam4(1'b0), .lane_seed(seed), .lfsr_init(init),
        .in_valid(t1_v), .in_data(t1_d), .in_block_start(t1_bs), .in_sync_hdr(t1_sh),
        .out_valid(r1_v), .out_data(r1_d), .out_block_start(r1_bs), .out_sync_hdr(r1_sh),
        .out_gray(), .lfsr(r1_l));

    // ---------------------------------------------------------------------
    // round trip: what goes into a TX must come out of its RX two clocks later
    // ---------------------------------------------------------------------
    reg [8:0]  h8_0, h8_1;            // {k, data} pipeline
    reg        hv8_0, hv8_1;
    reg [10:0] h1_0, h1_1;            // {bs, sh, data}
    reg        hv1_0, hv1_1;
    integer    rt8 = 0, rt1 = 0, diff8 = 0, diff1 = 0;
    always @(posedge clk) begin
        if (rst) begin
            hv8_0 <= 0; hv8_1 <= 0; hv1_0 <= 0; hv1_1 <= 0;
        end else begin
            hv8_0 <= s8_v; h8_0 <= {s8_k, s8_d}; hv8_1 <= hv8_0; h8_1 <= h8_0;
            hv1_0 <= s1_v; h1_0 <= {s1_bs, s1_sh, s1_d}; hv1_1 <= hv1_0; h1_1 <= h1_0;
            if (r8_v !== hv8_1) fail("8b RX valid");
            else if (r8_v) begin
                rt8 = rt8 + 1;
                if ({r8_k, r8_d} !== h8_1) fail("8b round trip");
            end
            if (r1_v !== hv1_1) fail("128b RX valid");
            else if (r1_v) begin
                rt1 = rt1 + 1;
                if ({r1_bs, r1_sh, r1_d} !== h1_1) fail("128b round trip");
            end
        end
    end

    // ---------------------------------------------------------------------
    // drivers: one symbol, then check the TX output
    // ---------------------------------------------------------------------
    reg [15:0] l8_before;
    task sym8;
        input [7:0] d;
        input       kk;
        input [8:0] exp;              // {k, data} expected on the TX output
        begin
            s8_v = 1; s8_d = d; s8_k = kk;
            l8_before = t8_l;
            @(posedge clk); #1;
            s8_v = 0;
            if ({t8_k, t8_d} !== exp) begin
                $display("  8b got %h/%h exp %h", t8_k, t8_d, exp);
                fail("8b TX symbol");
            end
        end
    endtask

    reg [22:0] l1_before;
    task byte128;
        input [7:0] d;
        input       bs;
        input [1:0] sh;
        input [7:0] exp;
        begin
            s1_v = 1; s1_d = d; s1_bs = bs; s1_sh = sh;
            l1_before = t1_l;
            @(posedge clk); #1;
            s1_v = 0; s1_bs = 0;
            if (t1_d !== exp || t1_bs !== bs || (bs && t1_sh !== sh)) begin
                $display("  128b got %h exp %h", t1_d, exp);
                fail("128b TX byte");
            end
        end
    endtask

    // Data Block of 00h, expected bytes from table index ti
    task data_block0;
        input integer ti;
        integer j;
        begin
            for (j = 0; j < 16; j = j + 1) begin
                byte128(8'h00, j == 0, `PCIE_SH_DATA, t128_data[ti + j]);
                if (ti + j < 48 && l1_before !== t128_lfsr[ti + j]) fail("128b LFSR vs table");
            end
        end
    endtask

    // Ordered Set Block: sym0, fill byte, length; all bytes must pass unchanged
    task os_block_clear;
        input [7:0] s0;
        input [7:0] fill;
        input integer len;
        integer j;
        begin
            byte128(s0, 1'b1, `PCIE_SH_OS, s0);
            for (j = 1; j < len; j = j + 1)
                byte128(fill, 1'b0, 2'b00, fill);
        end
    endtask

    task init128;
        input [2:0] l;
        begin
            seed = l; init = 1;
            @(posedge clk); #1;
            init = 0;
        end
    endtask

    integer i, j, n;
    reg [7:0] r;
    reg [22:0] seed_exp;
    initial begin
        repeat (3) @(posedge clk);
        #1 rst = 0;
        @(posedge clk); #1;

        // ---------------- 1. 8b/10b table ----------------
        // COM SKP (a 2-symbol SKP OS) resets the LFSR without advancing it;
        // after a COM the next symbol is always part of an ordered set
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        sym8(`PCIE_K_SKP, 1'b1, {1'b1, `PCIE_K_SKP});
        for (i = 0; i < 64; i = i + 1) begin
            sym8(8'h00, 1'b0, {1'b0, t8_data[i]});
            if (i < 32 && l8_before !== t8_lfsr[i]) fail("8b LFSR vs table");
        end

        // ---------------- 2. SKP / K symbols ----------------
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        sym8(`PCIE_K_SKP, 1'b1, {1'b1, `PCIE_K_SKP});
        sym8(8'h00, 1'b0, {1'b0, t8_data[0]});
        sym8(8'h00, 1'b0, {1'b0, t8_data[1]});
        sym8(`PCIE_K_SKP, 1'b1, {1'b1, `PCIE_K_SKP});
        sym8(8'h00, 1'b0, {1'b0, t8_data[2]});          // SKP did not advance
        sym8(`PCIE_K_STP, 1'b1, {1'b1, `PCIE_K_STP});   // K: clear, advances
        sym8(8'h00, 1'b0, {1'b0, t8_data[4]});
        sym8(8'h5A, 1'b0, {1'b0, 8'h5A ^ t8_data[5]});

        // ---------------- 3. ordered sets ----------------
        // TS1 with PAD link / lane: every D symbol clear, LFSR advances 15 times
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        sym8(`PCIE_K_PAD, 1'b1, {1'b1, `PCIE_K_PAD});
        sym8(`PCIE_K_PAD, 1'b1, {1'b1, `PCIE_K_PAD});
        sym8(8'h1F, 1'b0, {1'b0, 8'h1F});
        sym8(8'h02, 1'b0, {1'b0, 8'h02});
        sym8(8'h00, 1'b0, {1'b0, 8'h00});
        for (i = 6; i < 16; i = i + 1) sym8(`PCIE_D_TS1, 1'b0, {1'b0, `PCIE_D_TS1});
        sym8(8'h00, 1'b0, {1'b0, t8_data[15]});
        // TS2 with link number 0 (a D symbol in symbol 1)
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        sym8(8'h00, 1'b0, {1'b0, 8'h00});
        for (i = 2; i < 16; i = i + 1) sym8(`PCIE_D_TS2, 1'b0, {1'b0, `PCIE_D_TS2});
        sym8(8'h00, 1'b0, {1'b0, t8_data[15]});
        // EIEOS: COM, 14 x EIE, D10.2
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        for (i = 1; i < 15; i = i + 1) sym8(`PCIE_K_EIE, 1'b1, {1'b1, `PCIE_K_EIE});
        sym8(8'h4A, 1'b0, {1'b0, 8'h4A});
        sym8(8'h00, 1'b0, {1'b0, t8_data[15]});
        // SKP OS then logical idle: idle data is scrambled from the seed
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        for (i = 1; i < 4; i = i + 1) sym8(`PCIE_K_SKP, 1'b1, {1'b1, `PCIE_K_SKP});
        for (i = 0; i < 4; i = i + 1) sym8(8'h00, 1'b0, {1'b0, t8_data[i]});
        // FTS and EIOS: data right after them is scrambled
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        for (i = 1; i < 4; i = i + 1) sym8(`PCIE_K_FTS, 1'b1, {1'b1, `PCIE_K_FTS});
        sym8(8'h00, 1'b0, {1'b0, t8_data[3]});
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        for (i = 1; i < 4; i = i + 1) sym8(`PCIE_K_IDL, 1'b1, {1'b1, `PCIE_K_IDL});
        sym8(8'h00, 1'b0, {1'b0, t8_data[3]});

        // ---------------- 4. scr_dis ----------------
        repeat (2) @(posedge clk); #1;
        s8_dis = 1;
        sym8(`PCIE_K_COM, 1'b1, {1'b1, `PCIE_K_COM});
        sym8(8'h00, 1'b0, {1'b0, 8'h00});
        sym8(8'hA5, 1'b0, {1'b0, 8'hA5});
        repeat (2) @(posedge clk); #1;
        s8_dis = 0;

        // ---------------- 5. 128b/130b Lane 0 table ----------------
        if (t1_l !== 23'h1DBFBC) fail("128b reset seed");
        data_block0(0);
        data_block0(16);
        data_block0(32);
        data_block0(48);

        // ---------------- 6. seeds ----------------
        for (i = 0; i < 8; i = i + 1) begin
            init128(i);
            case (i)
                0: seed_exp = 23'h1DBFBC; 1: seed_exp = 23'h0607BB;
                2: seed_exp = 23'h1EC760; 3: seed_exp = 23'h18C0DB;
                4: seed_exp = 23'h010F12; 5: seed_exp = 23'h19CFC9;
                6: seed_exp = 23'h0277CE; default: seed_exp = 23'h1BB807;
            endcase
            if (t1_l !== seed_exp || r1_l !== seed_exp) fail("128b lane seed");
        end
        init128(0);

        // ---------------- 7. TS1 block ----------------
        byte128(`PCIE_OS128_TS1, 1'b1, `PCIE_SH_OS, `PCIE_OS128_TS1);
        for (j = 1; j < 16; j = j + 1) byte128(8'h00, 1'b0, 2'b00, t128_data[j]);
        data_block0(16);

        // ---------------- 8. SKP blocks ----------------
        os_block_clear(`PCIE_OS128_SKP, `PCIE_OS128_SKP, 16);
        if (t1_l !== t128_lfsr[32]) fail("128b LFSR during SKP");
        os_block_clear(`PCIE_OS128_SKP32, `PCIE_OS128_SKP32, 24);
        data_block0(32);

        // ---------------- 9. EIEOS ----------------
        byte128(8'h00, 1'b1, `PCIE_SH_OS, 8'h00);
        for (j = 1; j < 16; j = j + 1) byte128(j[0] ? 8'hFF : 8'h00, 1'b0, 2'b00, j[0] ? 8'hFF : 8'h00);
        data_block0(0);

        // ---------------- 10. EIOS / FTS / SDS ----------------
        os_block_clear(`PCIE_OS128_EIOS, `PCIE_OS128_EIOS, 16);
        data_block0(32);
        init128(0);
        os_block_clear(`PCIE_OS128_FTS, 8'hCC, 16);
        data_block0(16);
        init128(0);
        os_block_clear(`PCIE_OS128_SDS, `PCIE_OS128_FTS, 16);
        data_block0(16);

        // ---------------- 11. random round trip ----------------
        diff8 = 0;
        for (n = 0; n < 400; n = n + 1) begin
            r = $random;
            s8_v = 1;
            if (n % 37 == 0)      begin s8_k = 1; s8_d = `PCIE_K_COM; end
            else if (n % 53 == 0) begin s8_k = 1; s8_d = `PCIE_K_SKP; end
            else if (n % 29 == 0) begin s8_k = 1; s8_d = `PCIE_K_STP; end
            else                  begin s8_k = 0; s8_d = r; end
            @(posedge clk); #1;
            if (!t8_k && t8_d !== s8_d) diff8 = diff8 + 1;
        end
        s8_v = 0;
        diff1 = 0;
        init128(5);
        for (n = 0; n < 40; n = n + 1) begin
            r = $random;
            if (n % 7 == 3) begin
                // SKP block of 16 or 20 bytes
                for (j = 0; j < ((n % 2) ? 20 : 16); j = j + 1) begin
                    s1_v = 1; s1_bs = (j == 0); s1_sh = `PCIE_SH_OS;
                    s1_d = (j < ((n % 2) ? 16 : 12)) ? `PCIE_OS128_SKP : 8'hE1;
                    @(posedge clk); #1;
                end
            end else if (n % 11 == 5) begin
                for (j = 0; j < 16; j = j + 1) begin
                    s1_v = 1; s1_bs = (j == 0); s1_sh = `PCIE_SH_OS;
                    s1_d = (j == 0) ? `PCIE_OS128_TS1 : $random;
                    @(posedge clk); #1;
                end
            end else begin
                for (j = 0; j < 16; j = j + 1) begin
                    s1_v = (j != 9) || (n % 3 != 0);     // a hole now and then
                    s1_bs = (j == 0); s1_sh = `PCIE_SH_DATA;
                    s1_d = $random;
                    @(posedge clk); #1;
                    if (s1_v && t1_d !== s1_d) diff1 = diff1 + 1;
                    if (!s1_v) begin s1_v = 1; @(posedge clk); #1; end
                end
            end
        end
        s1_v = 0; s1_bs = 0;
        repeat (4) @(posedge clk);
        if (diff8 < 200) fail("8b random data not scrambled");
        if (diff1 < 200) fail("128b random data not scrambled");
        $display("round trip symbols: 8b %0d, 128b %0d", rt8, rt1);
        if (rt8 < 500 || rt1 < 500) fail("round trip count");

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
