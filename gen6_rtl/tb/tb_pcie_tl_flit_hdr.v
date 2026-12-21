// =============================================================================
// tb_pcie_tl_flit_hdr.v - self-checking test of the TLP header converter
//
//   A. golden vectors written from the spec figures (6.1 Figures 2-6, 2-7 to
//      2-11, 2-39 to 2-42, 2-44, 2-76; 2.2.5.2), both directions (unit Z):
//      MRd32 (Type 03h, AT, 10-bit Tag), MWr64 with OHC-A1, CfgWr0 with
//      OHC-A3, IORd with OHC-A2, CplD with LA[1:0] != 0 (OHC-A5), Cpl UR
//      (OHC-A5), Msg with EP
//   B. random round trip NFM -> X -> FM wire -> Y -> NFM (every translated
//      type, random fields, payloads, back-pressure): the TLP comes back
//      unchanged; on the wire every TLP has the size fm_tlp_dws() gives
//      (the DL's view), MRd32 is Type 03h, OHC-A is present exactly when
//      2.2.5.2 / 2.2.9.2 require it, TS = 0
//   C. FM -> NFM only (unit Z): OHC-B / C / E dropped, trailers stripped;
//      UIO / Reserved / Local / NOP TLPs discarded, credit releases merged
//      with the TL's (counts and data per FC type), err_rx_blocked
//   D. Tag[13:10]: restored on split Completions, stale entry skipped,
//      unknown Tag -> 0, Posted requests not queued
//   E. flit_mode = 0: pass-through in both directions
//   F. pcie_tl_ep behind the converter, driven in Flit Mode: CfgWr0 (BAR0,
//      Command with OHC-A3 BE), MWr32, MRd32 (Type 03h, 14-bit Tag) -> CplD
//      with the written data, MRd32 with 1st BE Ch (OHC-A1) -> CplD with
//      OHC-A5 (LA[1:0] = 10b), CfgRd0 Vendor/Device ID, CfgRd0 to device 1
//      -> Cpl UR (OHC-A5); one credit release per request
// Prints "TB PASSED" or "TB FAILED: n errors".
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
`include "pcie_defines.vh"

module tb_pcie_tl_flit_hdr;
    reg clk = 0, rst = 1;
    always #2 clk = ~clk;
    integer errors = 0;

`include "pcie_fl_tlp.vh"

    task err;
        input [8*80-1:0] msg;
        begin
            errors = errors + 1;
            if (errors <= 20) $display("ERROR: %0s at %0t", msg, $time);
        end
    endtask

    // ================================================== units X -> Y (part B)
    reg         x_tv = 0, x_tl = 0;
    reg  [31:0] x_td = 0;
    wire        x_tr;
    wire        w_v, w_l, w_r;             // the Flit Mode "wire"
    wire [31:0] w_d;
    wire        y_rv, y_rl;
    wire [31:0] y_rd;
    reg         y_rr = 1;
    wire        x_nc1, x_nc2, y_nc1, y_nc2, x_rv, x_rl, y_tv, y_tl;
    wire [31:0] x_rd, y_td;
    wire [1:0]  x_ft, y_ft;
    wire [8:0]  x_fd, y_fd;
    wire        x_fv, y_fv, x_eb, x_tb, y_eb, y_tb, x_dr, y_ttr;

    pcie_tl_flit_hdr X (
        .clk(clk), .rst(rst), .flit_mode(1'b1),
        .tl_tx_valid(x_tv), .tl_tx_data(x_td), .tl_tx_last(x_tl), .tl_tx_ready(x_tr),
        .tl_rx_valid(x_rv), .tl_rx_data(x_rd), .tl_rx_last(x_rl), .tl_rx_ready(1'b1),
        .dl_tx_valid(w_v), .dl_tx_data(w_d), .dl_tx_last(w_l), .dl_tx_ready(w_r),
        .dl_rx_valid(1'b0), .dl_rx_data(32'd0), .dl_rx_last(1'b0), .dl_rx_ready(x_dr),
        .tl_rel_valid(1'b0), .tl_rel_type(2'd0), .tl_rel_data(9'd0),
        .fc_rel_valid(x_fv), .fc_rel_type(x_ft), .fc_rel_data(x_fd),
        .err_rx_blocked(x_eb), .err_tx_blocked(x_tb));
    pcie_tl_flit_hdr Y (
        .clk(clk), .rst(rst), .flit_mode(1'b1),
        .tl_tx_valid(1'b0), .tl_tx_data(32'd0), .tl_tx_last(1'b0), .tl_tx_ready(y_ttr),
        .tl_rx_valid(y_rv), .tl_rx_data(y_rd), .tl_rx_last(y_rl), .tl_rx_ready(y_rr),
        .dl_tx_valid(y_tv), .dl_tx_data(y_td), .dl_tx_last(y_tl), .dl_tx_ready(1'b1),
        .dl_rx_valid(w_v), .dl_rx_data(w_d), .dl_rx_last(w_l), .dl_rx_ready(w_r),
        .tl_rel_valid(1'b0), .tl_rel_type(2'd0), .tl_rel_data(9'd0),
        .fc_rel_valid(y_fv), .fc_rel_type(y_ft), .fc_rel_data(y_fd),
        .err_rx_blocked(y_eb), .err_tx_blocked(y_tb));

    // ================================================== unit Z (parts A, C, D, E)
    reg         z_fm = 1;
    reg         z_tv = 0, z_tl = 0;
    reg  [31:0] z_td = 0;
    wire        z_tr;
    wire        z_ov, z_ol;                // dl_tx
    wire [31:0] z_od;
    reg         z_or = 1;
    reg         z_iv = 0, z_il = 0;        // dl_rx
    reg  [31:0] z_id = 0;
    wire        z_ir;
    wire        z_rv, z_rl;                // tl_rx
    wire [31:0] z_rd;
    reg         z_rr = 1;
    reg         z_lv = 0;                  // tl_rel in
    reg  [1:0]  z_lt = 0;
    reg  [8:0]  z_ld = 0;
    wire        z_fv, z_eb, z_tb;
    wire [1:0]  z_ft;
    wire [8:0]  z_fd;
    pcie_tl_flit_hdr #(.NP_DEPTH(4)) Z (
        .clk(clk), .rst(rst), .flit_mode(z_fm),
        .tl_tx_valid(z_tv), .tl_tx_data(z_td), .tl_tx_last(z_tl), .tl_tx_ready(z_tr),
        .tl_rx_valid(z_rv), .tl_rx_data(z_rd), .tl_rx_last(z_rl), .tl_rx_ready(z_rr),
        .dl_tx_valid(z_ov), .dl_tx_data(z_od), .dl_tx_last(z_ol), .dl_tx_ready(z_or),
        .dl_rx_valid(z_iv), .dl_rx_data(z_id), .dl_rx_last(z_il), .dl_rx_ready(z_ir),
        .tl_rel_valid(z_lv), .tl_rel_type(z_lt), .tl_rel_data(z_ld),
        .fc_rel_valid(z_fv), .fc_rel_type(z_ft), .fc_rel_data(z_fd),
        .err_rx_blocked(z_eb), .err_tx_blocked(z_tb));

    // ---- packet buffers for the drivers ----
    reg  [31:0] pk [0:1100];   integer pk_n;     // packet to send
    reg  [31:0] ex [0:1100];   integer ex_n;     // expected result

    // ================================================== unit F + pcie_tl_ep (part F)
    reg         f_iv = 0, f_il = 0;
    reg  [31:0] f_id = 0;
    wire        f_ir, f_ov, f_ol;
    wire [31:0] f_od;
    wire        e_tv, e_tl, e_tr, e_rv, e_rl, e_rr, e_lv, f_fv, f_eb, f_tb;
    wire [31:0] e_td, e_rd;
    wire [1:0]  e_lt, f_ft;
    wire [8:0]  e_ld, f_fd;
    pcie_tl_flit_hdr F (
        .clk(clk), .rst(rst), .flit_mode(1'b1),
        .tl_tx_valid(e_tv), .tl_tx_data(e_td), .tl_tx_last(e_tl), .tl_tx_ready(e_tr),
        .tl_rx_valid(e_rv), .tl_rx_data(e_rd), .tl_rx_last(e_rl), .tl_rx_ready(e_rr),
        .dl_tx_valid(f_ov), .dl_tx_data(f_od), .dl_tx_last(f_ol), .dl_tx_ready(1'b1),
        .dl_rx_valid(f_iv), .dl_rx_data(f_id), .dl_rx_last(f_il), .dl_rx_ready(f_ir),
        .tl_rel_valid(e_lv), .tl_rel_type(e_lt), .tl_rel_data(e_ld),
        .fc_rel_valid(f_fv), .fc_rel_type(f_ft), .fc_rel_data(f_fd),
        .err_rx_blocked(f_eb), .err_tx_blocked(f_tb));
    pcie_tl_ep ep (
        .clk(clk), .rst(rst),
        .dl2tl_valid(e_rv), .dl2tl_data(e_rd), .dl2tl_last(e_rl), .dl2tl_ready(e_rr),
        .tl2dl_valid(e_tv), .tl2dl_data(e_td), .tl2dl_last(e_tl), .tl2dl_ready(e_tr),
        .dl_up(!rst),
        .fc_lim_ph(12'd0), .fc_lim_pd(16'd0), .fc_lim_nph(12'd0), .fc_lim_npd(16'd0),
        .fc_lim_cplh(12'd0), .fc_lim_cpld(16'd0), .fc_inf(6'b111111),
        .fc_hdr_scale(2'b00), .fc_data_scale(2'b00),
        .msi_req(1'b0), .msi_vector(5'd0), .msi_ready(), .msi_sent(), .msi_fail(),
        .link_speed(4'd6), .link_width(6'd16),
        .flit_mode_status(1'b1), .eq_status_64g(4'hF), .flit_mode_dis(), .target_link_speed(),
        .fc_rel_valid(e_lv), .fc_rel_type(e_lt), .fc_rel_data(e_ld),
        .bus_num(), .mem_enable(), .bus_master_enable(), .msi_enable(), .max_payload_size(),
        .err_ur(), .err_malformed(), .err_poisoned(), .err_unexp_cpl(), .dl2tl_overflow());
    reg  [31:0] fo [0:63];  integer fo_n = 0;  reg fo_done = 0;
    integer     f_rel = 0, f_relnp = 0;
    always @(posedge clk) begin
        if (f_ov) begin fo[fo_n] = f_od; fo_n = fo_n + 1; if (f_ol) fo_done = 1; end
        if (f_fv) begin f_rel = f_rel + 1; if (f_ft == `PCIE_FC_NP) f_relnp = f_relnp + 1; end
        if (f_eb || f_tb) err("F: blocked error");
    end
    // send pk on F.dl_rx; if expect_cpl, wait for one TLP on F.dl_tx
    task f_req;   input expect_cpl;
        integer i;
        begin
            fo_n = 0;  fo_done = 0;
            for (i = 0; i < pk_n; i = i + 1) begin
                @(negedge clk);
                f_iv = 1;  f_id = pk[i];  f_il = (i == pk_n - 1);
                #0.1;
                while (!f_ir) begin @(negedge clk); #0.1; end
            end
            @(negedge clk);  f_iv = 0;  f_il = 0;
            if (expect_cpl) begin
                i = 0;
                while (!fo_done && i < 400) begin @(negedge clk); i = i + 1; end
                if (!fo_done) err("F: no Completion");
            end else
                repeat (40) @(negedge clk);
        end
    endtask
    task f_chk;   input [31:0] got;  input [31:0] exp;  input [8*40-1:0] what;
        if (got !== exp) begin
            $display("  %0s: %h expected %h", what, got, exp);
            err("F: Completion field");
        end
    endtask

    // ---- capture of Z outputs (dl_tx and tl_rx), one TLP each ----
    reg  [31:0] zo [0:1100];  integer zo_n = 0;  reg zo_done = 0;
    reg  [31:0] zr [0:1100];  integer zr_n = 0;  reg zr_done = 0;
    always @(posedge clk) begin
        if (z_ov && z_or) begin zo[zo_n] = z_od; zo_n = zo_n + 1; if (z_ol) zo_done = 1; end
        if (z_rv && z_rr) begin zr[zr_n] = z_rd; zr_n = zr_n + 1; if (z_rl) zr_done = 1; end
    end
    integer n_eb = 0, n_tb = 0;
    always @(posedge clk) begin
        if (z_eb) n_eb = n_eb + 1;
        if (z_tb) n_tb = n_tb + 1;
    end


    task z_send_tl;                              // pk -> Z.tl_tx
        integer i;
        begin
            for (i = 0; i < pk_n; i = i + 1) begin
                @(negedge clk);
                z_tv = 1;  z_td = pk[i];  z_tl = (i == pk_n - 1);
                #0.1;
                while (!z_tr) begin @(negedge clk); #0.1; end
            end
            @(negedge clk);  z_tv = 0;  z_tl = 0;
        end
    endtask
    task z_send_dl;                              // pk -> Z.dl_rx
        integer i;
        begin
            for (i = 0; i < pk_n; i = i + 1) begin
                @(negedge clk);
                z_iv = 1;  z_id = pk[i];  z_il = (i == pk_n - 1);
                #0.1;
                while (!z_ir) begin @(negedge clk); #0.1; end
            end
            @(negedge clk);  z_iv = 0;  z_il = 0;
        end
    endtask
    task z_wait_out;   input integer which;      // 0: dl_tx, 1: tl_rx
        integer t;
        begin
            t = 0;
            while (!(which == 0 ? zo_done : zr_done) && t < 200) begin @(negedge clk); t = t + 1; end
            if (t >= 200) err("no output TLP");
        end
    endtask
    task z_clear;
        begin zo_n = 0; zo_done = 0; zr_n = 0; zr_done = 0; end
    endtask
    task z_cmp;        input integer which;  input [8*40-1:0] what;
        integer i, n;
        begin
            n = (which == 0) ? zo_n : zr_n;
            if (n != ex_n) begin
                $display("  %0s: %0d DWs, expected %0d", what, n, ex_n);
                err("golden: DW count");
            end else
                for (i = 0; i < n; i = i + 1)
                    if (((which == 0) ? zo[i] : zr[i]) !== ex[i]) begin
                        $display("  %0s DW%0d: %h expected %h", what, i, (which == 0) ? zo[i] : zr[i], ex[i]);
                        err("golden: DW value");
                    end
        end
    endtask
    // NFM -> FM through Z, compare; then FM -> NFM back through Z, compare
    reg [31:0] nf [0:31];  integer nf_n;
    reg [31:0] ff [0:31];  integer ff_n;
    task golden;       input [8*40-1:0] what;
        integer i;
        begin
            z_clear;
            for (i = 0; i < nf_n; i = i + 1) pk[i] = nf[i];  pk_n = nf_n;
            for (i = 0; i < ff_n; i = i + 1) ex[i] = ff[i];  ex_n = ff_n;
            fork z_send_tl; z_wait_out(0); join
            z_cmp(0, what);
            z_clear;
            for (i = 0; i < ff_n; i = i + 1) pk[i] = ff[i];  pk_n = ff_n;
            for (i = 0; i < nf_n; i = i + 1) ex[i] = nf[i];  ex_n = nf_n;
            fork z_send_dl; z_wait_out(1); join
            z_cmp(1, what);
            repeat (3) @(negedge clk);
        end
    endtask

    // ================================================== part B: random TLPs
    integer seed = 11;
    reg  [7:0]  codes [0:39];
    integer     n_codes;
    reg  [31:0] em [0:65535];  reg el [0:65535];
    integer     ew = 0, er = 0;
    reg  [31:0] oh0 [0:4095], oh1 [0:4095], oh2 [0:4095];   // original header per TLP
    integer     on_w = 0, on_r = 0;
    integer     n_ohc = 0, n_noohc = 0, n_rt = 0;
    integer     cnt_type [0:255];

    function needA;                              // what 2.2.5.2 / 2.2.9.2 require
        input [31:0] d0, d1, d2;
        reg [7:0] c;
        begin
            c = d0[31:24];
            if (c[4:1] == 4'b0000)                          // MRd MRdLk MWr
                needA = (d1[3:0] != 4'hF) || ((d0[9:0] != 10'd1) && (d1[7:4] != 4'hF));
            else if (c[4:0] == 5'b00010 || c[4:1] == 4'b0010)  // IO, Cfg
                needA = 1'b1;
            else if (c[4:1] == 4'b0101)                     // Completions
                needA = (d1[15:13] != 3'd0) || (d2[1:0] != 2'd0);
            else
                needA = 1'b0;
        end
    endfunction

    task gen_send;                              // one random NFM TLP into X
        reg [7:0] c;  reg [9:0] len, tag;  reg [2:0] tc;  reg [2:0] attr;
        reg [1:0] at;  reg ep;  reg [3:0] fbe, lbe;  reg [31:0] d0, d1, d2, d3;
        integer i, n, k;
        begin
            c    = codes[$unsigned($random(seed)) % n_codes];
            cnt_type[c] = cnt_type[c] + 1;
            tc   = $random(seed);  attr = $random(seed);  ep = $random(seed);
            tag  = $random(seed);
            at   = 2'b00;  fbe = 4'h0;  lbe = 4'h0;
            len  = 1 + ($unsigned($random(seed)) % 16);
            if (c[4:1] == 4'b0000) begin                     // MRd / MRdLk / MWr
                at = $random(seed);
                if ($random(seed) & 1) begin fbe = 4'hF; lbe = (len == 1) ? 4'h0 : 4'hF; end
                else begin
                    fbe = $random(seed);
                    lbe = (len == 1) ? 4'h0 : $random(seed);
                end
            end else if (c[4:0] == 5'b00010 || c[4:1] == 4'b0010) begin   // IO / Cfg
                len = 1;  fbe = $random(seed);
            end else if (c[4:0] == 5'h0C || c[4:0] == 5'h0D || c[4:0] == 5'h0E || c[4:0] == 5'h1B) begin
                at = $random(seed);
                if (c[4:0] != 5'h1B) len = 1 + ($unsigned($random(seed)) % 2);
            end
            if (c[4:3] == 2'b10) begin                       // messages: no Tag in DW0
                if (!c[6]) len = 0;
                d0 = {c, 1'b0, tc, 1'b0, attr[2], 3'b000, ep, attr[1:0], 2'b00, len};
                d1 = $random(seed);  d1[15] = 1'b0;
                d2 = $random(seed);  d3 = $random(seed);
                n  = 4;
            end else if (c[4:1] == 4'b0101) begin            // Completions
                d0 = {c, tag[9], tc, tag[8], attr[2], 3'b000, ep, attr[1:0], 2'b00, len};
                d1 = $random(seed);  d1[12] = 1'b0;          // BCM = 0
                if ($random(seed) & 1) d1[15:13] = 3'd0;
                d2 = $random(seed);  d2[15:8] = tag[7:0];  d2[7] = 1'b0;
                if ($random(seed) & 1) d2[1:0] = 2'b00;
                n  = 3;
            end else begin                                   // requests
                d0 = {c, tag[9], tc, tag[8], attr[2], 3'b000, ep, attr[1:0], at, len};
                d1 = $random(seed);  d1[15:0] = {tag[7:0], lbe, fbe};
                d2 = $random(seed);  d3 = $random(seed);
                if (c[5]) begin d3[1:0] = 2'b00; n = 4; end
                else      begin d2[1:0] = 2'b00; n = 3; end
            end
            oh0[on_w % 4096] = d0;  oh1[on_w % 4096] = d1;  oh2[on_w % 4096] = d2;  on_w = on_w + 1;
            pk[0] = d0;  pk[1] = d1;  pk[2] = d2;  pk[3] = d3;
            if (c[6]) for (k = 0; k < len; k = k + 1) pk[n + k] = $random(seed);
            pk_n = n + (c[6] ? len : 0);
            for (i = 0; i < pk_n; i = i + 1) begin
                em[ew % 65536] = pk[i];  el[ew % 65536] = (i == pk_n - 1);  ew = ew + 1;
            end
            for (i = 0; i < pk_n; i = i + 1) begin
                @(negedge clk);
                x_tv = 1;  x_td = pk[i];  x_tl = (i == pk_n - 1);
                #0.1;
                while (!x_tr) begin @(negedge clk); #0.1; end
            end
            @(negedge clk);  x_tv = 0;  x_tl = 0;
            if (($random(seed) & 3) == 0) repeat ($unsigned($random(seed)) % 8) @(negedge clk);
        end
    endtask

    // ---- Y output == original ----
    always @(posedge clk) if (y_rv && y_rr) begin
        if (er >= ew) err("round trip: extra DW");
        else begin
            if (y_rd !== em[er % 65536] || y_rl !== el[er % 65536]) begin
                if (errors < 10) $display("  rt DW %0d: %h/%b expected %h/%b", er, y_rd, y_rl, em[er % 65536], el[er % 65536]);
                err("round trip: DW mismatch");
            end
            er = er + 1;
            if (y_rl) n_rt = n_rt + 1;
        end
    end
    // ---- Flit Mode wire checks ----
    integer wn = 0;  reg [31:0] w0;
    always @(posedge clk) if (w_v && w_r) begin
        if (wn == 0) w0 = w_d;
        wn = wn + 1;
        if (w_l) begin
            if (on_r >= on_w) err("wire: TLP without original");
            else begin
                if (wn != fm_tlp_dws(w0)) begin
                    $display("  wire TLP %h: %0d DWs, fm_tlp_dws %0d", w0, wn, fm_tlp_dws(w0));
                    err("wire: TLP size != fm_tlp_dws");
                end
                if (w0[31:24] != ((oh0[on_r % 4096][31:24] == 8'h00) ? 8'h03 : oh0[on_r % 4096][31:24]))
                    err("wire: Type");
                if (w0[16] != needA(oh0[on_r % 4096], oh1[on_r % 4096], oh2[on_r % 4096]))
                    err("wire: OHC-A presence");
                if (w0[20:17] != 4'd0 || w0[15:13] != 3'd0) err("wire: OHC-B/C/E or TS set");
                if (w0[16]) n_ohc = n_ohc + 1; else n_noohc = n_noohc + 1;
                on_r = on_r + 1;
            end
            wn = 0;
        end
    end
    always @(posedge clk) if (x_tb || y_eb || y_tb) err("X/Y blocked error");

    // ================================================== stimulus
    integer i, k, t;
    integer rel_in [0:3], rel_out [0:3], reld_in [0:3], reld_out [0:3];
    reg     rel_on = 0;
    always @(posedge clk) begin
        if (z_fv) begin rel_out[z_ft] = rel_out[z_ft] + 1; reld_out[z_ft] = reld_out[z_ft] + z_fd; end
    end
    always @(negedge clk) begin                  // TL releases into Z while rel_on
        if (rel_on && ($random(seed) & 1)) begin
            z_lv = 1;  z_lt = $unsigned($random(seed)) % 3;  z_ld = $random(seed) & 9'h1F;
            rel_in[z_lt] = rel_in[z_lt] + 1;  reld_in[z_lt] = reld_in[z_lt] + z_ld;
        end else
            z_lv = 0;
    end
    always @(negedge clk) y_rr = (($random(seed) & 3) != 0);

    initial begin
        n_codes = 0;
        for (i = 0; i < 256; i = i + 1) cnt_type[i] = 0;
        for (i = 0; i < 4; i = i + 1) begin rel_in[i] = 0; rel_out[i] = 0; reld_in[i] = 0; reld_out[i] = 0; end
        codes[ 0] = 8'h00; codes[ 1] = 8'h20; codes[ 2] = 8'h01; codes[ 3] = 8'h21;
        codes[ 4] = 8'h40; codes[ 5] = 8'h60; codes[ 6] = 8'h02; codes[ 7] = 8'h42;
        codes[ 8] = 8'h04; codes[ 9] = 8'h05; codes[10] = 8'h44; codes[11] = 8'h45;
        codes[12] = 8'h0A; codes[13] = 8'h4A; codes[14] = 8'h0B; codes[15] = 8'h4B;
        codes[16] = 8'h4C; codes[17] = 8'h6C; codes[18] = 8'h4D; codes[19] = 8'h6D;
        codes[20] = 8'h4E; codes[21] = 8'h6E; codes[22] = 8'h5B; codes[23] = 8'h7B;
        codes[24] = 8'h30; codes[25] = 8'h32; codes[26] = 8'h34; codes[27] = 8'h35;
        codes[28] = 8'h70; codes[29] = 8'h72; codes[30] = 8'h74; codes[31] = 8'h73;
        n_codes = 32;
        repeat (5) @(negedge clk);  rst = 0;
        repeat (3) @(negedge clk);

        // ---------------------------------------------------- A: golden vectors
        // A1 MRd32: Len 1, BE 1/0 (default), Tag 2A5h (T9=1, T8=0), TC 3,
        //    Attr {IDO, RO, NS} = 110b, AT 10b, Requester 0100h, Addr 12345678h
        nf[0] = {8'h00, 1'b1, 3'd3, 1'b0, 1'b1, 3'b000, 1'b0, 2'b10, 2'b10, 10'd1};
        nf[1] = {16'h0100, 8'hA5, 4'h0, 4'hF};
        nf[2] = 32'h12345678;
        nf_n = 3;
        ff[0] = {8'h03, 3'd3, 5'b00000, 3'b000, 3'b110, 10'd1};
        ff[1] = {16'h0100, 1'b0, 1'b0, 14'h02A5};
        ff[2] = {30'h12345678 >> 2, 2'b10};
        ff_n = 3;
        golden("A1 MRd32");
        // A2 MWr64 Len 2, 1st BE 3h, Last BE Ch -> OHC-A1, EP = 1
        nf[0] = {8'h60, 1'b0, 3'd0, 1'b0, 1'b0, 3'b000, 1'b1, 2'b00, 2'b00, 10'd2};
        nf[1] = {16'h0203, 8'h11, 4'hC, 4'h3};
        nf[2] = 32'h00000001;  nf[3] = 32'h89ABCDEC;
        nf[4] = 32'hDEADBEEF;  nf[5] = 32'h01234567;  nf_n = 6;
        ff[0] = {8'h60, 3'd0, 5'b00001, 3'b000, 3'b000, 10'd2};
        ff[1] = {16'h0203, 1'b1, 1'b0, 14'h0011};
        ff[2] = 32'h00000001;  ff[3] = 32'h89ABCDEC;
        ff[4] = {8'h00, 8'h00, 8'h00, 4'hC, 4'h3};               // OHC-A1, PV = 0
        ff[5] = 32'hDEADBEEF;  ff[6] = 32'h01234567;  ff_n = 7;
        golden("A2 MWr64 OHC-A1");
        // A3 CfgWr0 to 01:02.3, register 0x104 (ext 1, reg 01h), BE 3h -> OHC-A3
        nf[0] = {8'h44, 1'b0, 3'd0, 1'b0, 1'b0, 3'b000, 1'b0, 2'b00, 2'b00, 10'd1};
        nf[1] = {16'h0000, 8'h07, 4'h0, 4'h3};
        nf[2] = {8'h01, 5'd2, 3'd3, 4'b0000, 4'h1, 6'h01, 2'b00};
        nf[3] = 32'hCAFEF00D;  nf_n = 4;
        ff[0] = {8'h44, 3'd0, 5'b00001, 3'b000, 3'b000, 10'd1};
        ff[1] = {16'h0000, 1'b0, 1'b0, 14'h0007};
        ff[2] = nf[2];
        ff[3] = {8'h00, 8'h00, 1'b0, 7'h00, 4'h0, 4'h3};          // OHC-A3, DSV = 0
        ff[4] = 32'hCAFEF00D;  ff_n = 5;
        golden("A3 CfgWr0 OHC-A3");
        // A4 IORd, BE Fh -> OHC-A2 (always for IO)
        nf[0] = {8'h02, 1'b0, 3'd0, 1'b0, 1'b0, 3'b000, 1'b0, 2'b00, 2'b00, 10'd1};
        nf[1] = {16'h0300, 8'h3C, 4'h0, 4'hF};
        nf[2] = 32'h0000ABC0;  nf_n = 3;
        ff[0] = {8'h02, 3'd0, 5'b00001, 3'b000, 3'b000, 10'd1};
        ff[1] = {16'h0300, 1'b0, 1'b0, 14'h003C};
        ff[2] = 32'h0000ABC0;
        ff[3] = {24'd0, 4'h0, 4'hF};  ff_n = 4;
        golden("A4 IORd OHC-A2");
        // A5 CplD SC, Lower Address 45h (LA[1:0] = 01b -> OHC-A5), Byte Count 7,
        //    Tag 1FFh, Len 2
        nf[0] = {8'h4A, 1'b0, 3'd1, 1'b1, 1'b0, 3'b000, 1'b0, 2'b01, 2'b00, 10'd2};
        nf[1] = {16'h0800, 3'd0, 1'b0, 12'd7};
        nf[2] = {16'h0100, 8'hFF, 1'b0, 7'h45};
        nf[3] = 32'h11223344;  nf[4] = 32'h55667788;  nf_n = 5;
        ff[0] = {8'h4A, 3'd1, 5'b00001, 3'b000, 3'b001, 10'd2};
        ff[1] = {16'h0800, 1'b0, 1'b1, 14'h01FF};                 // EP, LA[6], Tag
        ff[2] = {16'h0100, 4'b0001, 12'd7};                       // Dest BDF, LA[5:2], Byte Count
        ff[3] = {8'h00, 8'h00, 8'h00, 3'b000, 2'b01, 3'd0};       // OHC-A5: LA[1:0], Status
        ff[4] = 32'h11223344;  ff[5] = 32'h55667788;  ff_n = 6;
        golden("A5 CplD OHC-A5");
        // A6 Cpl UR (status 001b), LA 0, Byte Count 4 -> OHC-A5
        nf[0] = {8'h0A, 1'b0, 3'd0, 1'b0, 1'b0, 3'b000, 1'b0, 2'b00, 2'b00, 10'd0};
        nf[1] = {16'h0800, 3'd1, 1'b0, 12'd4};
        nf[2] = {16'h0100, 8'h22, 1'b0, 7'h00};  nf_n = 3;
        ff[0] = {8'h0A, 3'd0, 5'b00001, 3'b000, 3'b000, 10'd0};
        ff[1] = {16'h0800, 1'b0, 1'b0, 14'h0022};
        ff[2] = {16'h0100, 4'b0000, 12'd4};
        ff[3] = {27'd0, 2'b00, 3'd1};  ff_n = 4;
        golden("A6 Cpl UR OHC-A5");
        // A7 Msg routed by ID (r = 010b), EP = 1, code 7Fh (Vendor_Defined Type 1)
        nf[0] = {8'h32, 1'b0, 3'd0, 1'b0, 1'b0, 3'b000, 1'b1, 2'b00, 2'b00, 10'd0};
        nf[1] = {16'h0100, 8'h00, 8'h7F};
        nf[2] = 32'h02000001;  nf[3] = 32'h0000ABCD;  nf_n = 4;
        ff[0] = {8'h32, 3'd0, 5'b00000, 3'b000, 3'b000, 10'd0};
        ff[1] = {16'h0100, 1'b1, 7'h00, 8'h7F};
        ff[2] = 32'h02000001;  ff[3] = 32'h0000ABCD;  ff_n = 4;
        golden("A7 Msg EP");
        if (n_tb != 0 || n_eb != 0) err("A: blocked error on a translatable TLP");
        $display("A: 7 golden TLPs, both directions, done at %0t", $time);

        // ---------------------------------------------------- B: random round trip
        for (k = 0; k < 3000; k = k + 1) gen_send;
        t = 0;
        while ((er < ew) && t < 20000) begin @(negedge clk); t = t + 1; end
        if (er != ew) err("round trip: TLPs missing");
        if (on_r != on_w) err("wire: TLP count");
        k = 0;
        for (i = 0; i < n_codes; i = i + 1) if (cnt_type[codes[i]] == 0) k = k + 1;
        if (k != 0) err("B: a type was not generated");
        if (n_ohc < 200 || n_noohc < 200) err("B: OHC-A coverage");
        $display("B: %0d TLPs round trip, %0d with OHC-A, %0d without, done at %0t", n_rt, n_ohc, n_noohc, $time);

        // ---------------------------------------------------- C: FM -> NFM only
        // C1 MWr32 with OHC-A1 + OHC-B + OHC-E2, TS = 001b (ECRC): stripped
        z_clear;
        pk[0] = {8'h40, 3'd0, 5'b10011, 3'b001, 3'b000, 10'd2};
        pk[1] = {16'h0100, 1'b0, 1'b0, 14'h0005};
        pk[2] = 32'h00001003;                                   // Addr, AT = 11b
        pk[3] = {24'd0, 4'h7, 4'hE};                            // OHC-A1
        pk[4] = 32'h00ABCDE1;                                   // OHC-B (TPH) - dropped
        pk[5] = 32'h11111111;  pk[6] = 32'h22222222;            // OHC-E2 - dropped
        pk[7] = 32'hAAAA0001;  pk[8] = 32'hAAAA0002;            // payload
        pk[9] = 32'hEC0CEC0C;                                   // ECRC trailer - dropped
        pk_n = 10;
        ex[0] = {8'h40, 1'b0, 3'd0, 1'b0, 1'b0, 3'b000, 1'b0, 2'b00, 2'b11, 10'd2};
        ex[1] = {16'h0100, 8'h05, 4'h7, 4'hE};
        ex[2] = 32'h00001000;
        ex[3] = 32'hAAAA0001;  ex[4] = 32'hAAAA0002;  ex_n = 5;
        fork z_send_dl; z_wait_out(1); join
        z_cmp(1, "C1 OHC-B/E + trailer");
        // C2 MRd64 without OHC-A, Len 3: default BE (1st Fh, Last Fh); TS = 011b (2 DW)
        z_clear;
        pk[0] = {8'h20, 3'd0, 5'b00000, 3'b011, 3'b000, 10'd3};
        pk[1] = {16'h0100, 1'b0, 1'b0, 14'h0006};
        pk[2] = 32'h00000002;  pk[3] = 32'h40000001;
        pk[4] = 32'h0;  pk[5] = 32'h0;  pk_n = 6;
        ex[0] = {8'h20, 1'b0, 3'd0, 1'b0, 1'b0, 3'b000, 1'b0, 2'b00, 2'b01, 10'd3};
        ex[1] = {16'h0100, 8'h06, 4'hF, 4'hF};
        ex[2] = 32'h00000002;  ex[3] = 32'h40000000;  ex_n = 4;
        fork z_send_dl; z_wait_out(1); join
        z_cmp(1, "C2 MRd64 default BE + trailer");
        // C3 discards, with TL releases running into the merge
        z_clear;  n_eb = 0;
        rel_on = 1;
        pk[0] = {8'h22, 3'd0, 5'b0, 3'b0, 3'b0, 10'd4};  pk[1] = 0; pk[2] = 0; pk[3] = 0; pk_n = 4;  // UIOMRd: NPR, no data
        z_send_dl;
        pk[0] = {8'h08, 3'd0, 5'b0, 3'b0, 3'b0, 10'd0};  pk_n = 3;                                  // Reserved PR, 3 DW
        z_send_dl;
        pk[0] = {8'h06, 3'd0, 5'b0, 3'b0, 3'b0, 10'd9};  for (i = 1; i < 13; i = i + 1) pk[i] = i;  pk_n = 13;  // Reserved CPL, Length 9
        z_send_dl;
        pk[0] = {8'h8D, 24'h0};  pk_n = 1;                                                           // Local TLP Prefix: none
        z_send_dl;
        pk[0] = 32'h0;  pk_n = 1;                                                                    // NOP: none
        z_send_dl;
        repeat (4) @(negedge clk);
        rel_on = 0;
        repeat (6) @(negedge clk);
        if (zr_n != 0) err("C3: discarded TLP reached the TL");
        if (n_eb != 3) begin $display("  err_rx_blocked %0d", n_eb); err("C3: err_rx_blocked count"); end
        if (rel_out[0] != rel_in[0] + 1 || reld_out[0] != reld_in[0]) err("C3: P releases");
        if (rel_out[1] != rel_in[1] + 1 || reld_out[1] != reld_in[1]) err("C3: NP releases");
        if (rel_out[2] != rel_in[2] + 1 || reld_out[2] != reld_in[2] + 3) err("C3: CPL releases");
        $display("C: OHC-B/E and trailers stripped, 5 discards, releases %0d/%0d/%0d merged with TL %0d/%0d/%0d, done at %0t",
                 rel_out[0], rel_out[1], rel_out[2], rel_in[0], rel_in[1], rel_in[2], $time);

        // ---------------------------------------------------- D: Tag[13:10]
        // D1 MRd64 Tag 3ABCh -> TL sees 2BCh; two CplDs come back with 3ABCh
        z_clear;
        pk[0] = {8'h20, 3'd0, 5'b0, 3'b0, 3'b0, 10'd2};
        pk[1] = {16'h0203, 2'b00, 14'h3ABC};
        pk[2] = 32'h0;  pk[3] = 32'h00000100;  pk_n = 4;
        fork z_send_dl; z_wait_out(1); join
        if ({zr[0][23], zr[0][19], zr[1][15:8]} != 10'h2BC) err("D1: TL Tag[9:0]");
        z_clear;
        pk[0] = {8'h4A, 1'b1, 3'd0, 1'b0, 1'b0, 3'b0, 1'b0, 2'b0, 2'b0, 10'd1};
        pk[1] = {16'h0800, 3'd0, 1'b0, 12'd8};
        pk[2] = {16'h0203, 8'hBC, 1'b0, 7'h00};  pk[3] = 32'h1;  pk_n = 4;
        fork z_send_tl; z_wait_out(0); join
        if (zo[1][13:0] != 14'h3ABC) begin $display("  tag %h", zo[1][13:0]); err("D1: first CplD Tag[13:0]"); end
        z_clear;
        pk[1] = {16'h0800, 3'd0, 1'b0, 12'd4};
        pk[2] = {16'h0203, 8'hBC, 1'b0, 7'h04};  pk_n = 4;
        fork z_send_tl; z_wait_out(0); join
        if (zo[1][13:0] != 14'h3ABC) err("D1: last CplD Tag[13:0]");
        // D2 MRd32 Tag 1123h (the TL drops it: no Completion), CfgRd0 Tag 2456h,
        //    then Cpl for 056h -> 2456h (stale entry skipped); MWr Tag 3FFFh not queued
        z_clear;
        pk[0] = {8'h03, 3'd0, 5'b0, 3'b0, 3'b0, 10'd1};  pk[1] = {16'h0203, 2'b0, 14'h1123};  pk[2] = 32'h100;  pk_n = 3;
        z_send_dl;
        pk[0] = {8'h40, 3'd0, 5'b0, 3'b0, 3'b0, 10'd1};  pk[1] = {16'h0203, 2'b0, 14'h3FFF};  pk[2] = 32'h100;  pk[3] = 32'h9;  pk_n = 4;
        z_send_dl;
        pk[0] = {8'h04, 3'd0, 5'b00001, 3'b0, 3'b0, 10'd1};  pk[1] = {16'h0203, 2'b0, 14'h2456};
        pk[2] = {16'h0100, 16'h0000};  pk[3] = {24'd0, 8'h0F};  pk_n = 4;
        z_send_dl;
        repeat (4) @(negedge clk);
        z_clear;
        pk[0] = {8'h4A, 1'b0, 3'd0, 1'b0, 1'b0, 3'b0, 1'b0, 2'b0, 2'b0, 10'd1};
        pk[1] = {16'h0100, 3'd0, 1'b0, 12'd4};
        pk[2] = {16'h0203, 8'h56, 1'b0, 7'h00};  pk[3] = 32'h1234;  pk_n = 4;
        fork z_send_tl; z_wait_out(0); join
        if (zo[1][13:0] != 14'h2456) begin $display("  tag %h", zo[1][13:0]); err("D2: Tag after a stale entry"); end
        // D3 Cpl with no queued entry -> Tag[13:10] = 0
        z_clear;
        pk[2] = {16'h0203, 8'h77, 1'b0, 7'h00};
        fork z_send_tl; z_wait_out(0); join
        if (zo[1][13:0] != 14'h0077) err("D3: unknown Tag");
        if (Z.q_wr != Z.q_rd) err("D: tag queue not empty at the end");
        $display("D: Tag[13:10] restored, stale entry skipped, done at %0t", $time);

        // ---------------------------------------------------- E: flit_mode = 0
        z_fm = 0;  z_clear;
        @(negedge clk);
        z_tv = 1;  z_td = 32'h00000001;  z_tl = 0;  #0.1;
        if (!(z_ov && z_od == 32'h00000001 && !z_ol)) err("E: TX not passed through");
        z_iv = 1;  z_id = 32'h4A000002;  z_il = 1;  #0.1;
        if (!(z_rv && z_rd == 32'h4A000002 && z_rl)) err("E: RX not passed through");
        z_or = 0;  z_rr = 0;  #0.1;
        if (z_tr || z_ir) err("E: ready not passed through");
        @(negedge clk);  z_tv = 0;  z_iv = 0;  z_il = 0;  z_or = 1;  z_rr = 1;
        $display("E: pass-through, done at %0t", $time);

        // ---------------------------------------------------- F: pcie_tl_ep in Flit Mode
        // F1 CfgWr0 BAR0 = 1000_0000h (bus 01h captured), Tag 3002h -> Cpl SC
        pk[0] = {8'h44, 3'd0, 5'b00001, 3'b0, 3'b0, 10'd1};
        pk[1] = {16'h0000, 2'b00, 14'h3002};
        pk[2] = {8'h01, 5'd0, 3'd0, 4'h0, 4'h0, 6'h04, 2'b00};
        pk[3] = {24'd0, 4'h0, 4'hF};                                   // OHC-A3
        pk[4] = 32'h00000010;                                          // 1000_0000h, byte 0 first
        pk_n = 5;
        f_req(1);
        f_chk(fo_n, 3, "F1 Cpl DWs");
        f_chk(fo[0], {8'h0A, 3'd0, 5'b0, 3'b0, 3'b0, 10'd0}, "F1 DW0");
        f_chk(fo[1], {16'h0100, 1'b0, 1'b0, 14'h3002}, "F1 DW1");
        f_chk(fo[2][31:16], 16'h0000, "F1 Destination BDF");
        // F2 CfgWr0 Command = 0006h (Memory Space, Bus Master), BE 3h, Tag 0011h
        pk[1] = {16'h0000, 2'b00, 14'h0011};
        pk[2] = {8'h01, 5'd0, 3'd0, 4'h0, 4'h0, 6'h01, 2'b00};
        pk[3] = {24'd0, 4'h0, 4'h3};
        pk[4] = 32'h06000000;
        f_req(1);
        f_chk(fo[0][31:24], 8'h0A, "F2 Type");
        f_chk(fo[0][16], 1'b0, "F2 no OHC-A (SC)");
        // F3 MWr32 1000_0010h, 2 DW, default BE (no OHC)
        pk[0] = {8'h40, 3'd0, 5'b0, 3'b0, 3'b0, 10'd2};
        pk[1] = {16'h0000, 2'b00, 14'h0000};
        pk[2] = 32'h10000010;
        pk[3] = 32'hA1B2C3D4;  pk[4] = 32'h5E6F7081;  pk_n = 5;
        f_req(0);
        f_chk(fo_n, 0, "F3 MWr has no Completion");
        // F4 MRd32 (Type 03h) 1000_0010h, 2 DW, Tag 3FFFh -> CplD, BC 8, LA 10h
        pk[0] = {8'h03, 3'd0, 5'b0, 3'b0, 3'b0, 10'd2};
        pk[1] = {16'h0000, 2'b00, 14'h3FFF};
        pk[2] = 32'h10000010;  pk_n = 3;
        f_req(1);
        f_chk(fo_n, 5, "F4 CplD DWs");
        f_chk(fo[0], {8'h4A, 3'd0, 5'b0, 3'b0, 3'b0, 10'd2}, "F4 DW0");
        f_chk(fo[1], {16'h0100, 1'b0, 1'b0, 14'h3FFF}, "F4 DW1");
        f_chk(fo[2], {16'h0000, 4'h4, 12'd8}, "F4 DW2");
        f_chk(fo[3], 32'hA1B2C3D4, "F4 data 0");
        f_chk(fo[4], 32'h5E6F7081, "F4 data 1");
        // F5 MRd32 1000_0014h, 1 DW, 1st BE Ch (OHC-A1) -> CplD, BC 2, LA 16h (OHC-A5)
        pk[0] = {8'h03, 3'd0, 5'b00001, 3'b0, 3'b0, 10'd1};
        pk[1] = {16'h0000, 2'b00, 14'h1555};
        pk[2] = 32'h10000014;
        pk[3] = {24'd0, 4'h0, 4'hC};  pk_n = 4;
        f_req(1);
        f_chk(fo_n, 5, "F5 CplD DWs");
        f_chk(fo[0], {8'h4A, 3'd0, 5'b00001, 3'b0, 3'b0, 10'd1}, "F5 DW0");
        f_chk(fo[1], {16'h0100, 1'b0, 1'b0, 14'h1555}, "F5 DW1");
        f_chk(fo[2], {16'h0000, 4'h5, 12'd2}, "F5 DW2");
        f_chk(fo[3], {27'd0, 2'b10, 3'd0}, "F5 OHC-A5");
        f_chk(fo[4], 32'h5E6F7081, "F5 data");
        // F6 CfgRd0 Vendor/Device ID, Tag 2A01h
        pk[0] = {8'h04, 3'd0, 5'b00001, 3'b0, 3'b0, 10'd1};
        pk[1] = {16'h0000, 2'b00, 14'h2A01};
        pk[2] = {8'h01, 5'd0, 3'd0, 4'h0, 4'h0, 6'h00, 2'b00};
        pk[3] = {24'd0, 4'h0, 4'hF};  pk_n = 4;
        f_req(1);
        f_chk(fo_n, 4, "F6 CplD DWs");
        f_chk(fo[1], {16'h0100, 1'b0, 1'b0, 14'h2A01}, "F6 DW1");
        f_chk(fo[3], 32'h3412FF00, "F6 Vendor / Device ID");
        // F7 CfgRd0 to device 1 -> Cpl UR with OHC-A5
        pk[1] = {16'h0000, 2'b00, 14'h2003};
        pk[2] = {8'h01, 5'd1, 3'd0, 4'h0, 4'h0, 6'h00, 2'b00};
        f_req(1);
        f_chk(fo[0][31:24], 8'h0A, "F7 Type");
        f_chk(fo[0][20:16], 5'b00001, "F7 OHC-A5 present");
        f_chk(fo[1][13:0], 14'h2003, "F7 Tag");
        f_chk(fo[fo_n - 1][2:0], 3'd1, "F7 Completion Status UR");
        repeat (20) @(negedge clk);
        if (f_rel != 7 || f_relnp != 6) begin $display("  releases %0d (NP %0d)", f_rel, f_relnp); err("F: credit releases"); end
        $display("F: pcie_tl_ep in Flit Mode, 7 requests, done at %0t", $time);

        repeat (5) @(negedge clk);
        if (errors == 0) $display("TB PASSED");
        else $display("TB FAILED: %0d errors", errors);
        $finish;
    end
    initial begin #20000000; $display("TB FAILED: timeout"); $finish; end
endmodule

`default_nettype wire
