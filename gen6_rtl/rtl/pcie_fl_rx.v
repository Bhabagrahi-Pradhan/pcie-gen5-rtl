// =============================================================================
// pcie_fl_rx.v - Gen6 Flit Mode RX: flit check and TLP extraction (step G7)
//
// What it does (PCIe Base Spec 6.1):
//   * Collects 256 bytes from the PL words (fi_sof marks byte 0 and
//     re-aligns the collector), then in one clock: FEC decode with one
//     byte corrected per ECC group (pcie_fl_fec_dec, 4.2.3.4.4), CRC of the
//     corrected bytes 0-241 (pcie_fl_crc, 4.2.3.4.3) and DLP decode
//     (Table 4-17).
//   * A flit is valid (4.2.3.4.2) when the CRC matches after correction, no
//     ECC group reports an uncorrectable error, Flit Usage is not a
//     Reserved value (10b, 11b) and a Flit_Marker (Type of DLLP Payload 1b,
//     DLP2 bit 7 = 1) does not carry the Reserved Flit_Status 11b.
//     Flit_Status 01b / 10b (Last TLP Nullified / Poisoned) is not acted on:
//     those TLPs are passed on unchanged (Flit_Marker is not implemented;
//     see doc/gen6_audit_and_plan.md, open question 8).
//   * Report, one clock per flit (rpt_*): valid, corrected (an ECC group
//     fixed a byte), IDLE (valid, Flit Usage 00b, DLP0/1 = 0), Flit Usage,
//     Prior Flit was Payload, Type of DLLP Payload, Replay Command, Flit
//     Sequence Number and the DLLP payload (DLP2 in [31:24]). The retry
//     logic (G8) and the DL (G9) act on it.
//   * deliver (input, same clock as rpt_valid): pass this flit's TLP bytes
//     on. The retry logic drives it (in order, not duplicate, not
//     discarded). Without retry: rpt_ok && Flit Usage 01b.
//   * TLP extraction from delivered flits: the TLP bytes are walked DW by
//     DW with the Flit Mode size decode (pcie_fl_tlp.vh, Table 2-5); TLPs
//     continue across flits, NOP DWs (Type 00h at a TLP boundary) are
//     dropped. Local TLP Prefixes (Type 1000_xxxx) are passed on as the
//     first DWs of the TLP that follows them (no tl_last on a prefix).
//   * TLP output: rx_valid / rx_data / rx_last / rx_ready, one DW a clock,
//     byte 0 in [31:24] (the TL convention).
//
// Structure: delivered flits go into a flit FIFO of 2^FF_AW entries
// {TLP bytes, keep mask, last mask}; the masks are worked out when the flit
// is written (the walk across the 59 DWs is one combinational chain). The
// reader emits the kept DWs in order, one a clock.
//
// Simplifications / limits:
//   * The TLP output is 32 bits: at x8 / x16 full-rate Payload Flits arrive
//     faster than they leave. The FIFO absorbs bursts; when it is full a
//     delivered flit is lost and err_ovf pulses (Flow Control credits must
//     cover the FIFO; see architecture §12.2 D13).
//   * No TLP packing-rule checks (permitted, not required).
// =============================================================================
`default_nettype none

module pcie_fl_rx #(
    parameter integer NUM_LANES = 4,
    parameter integer FF_AW     = 2
) (
    input  wire                      clk,
    input  wire                      rst,

    // flit words from the PL
    input  wire                      fi_valid,
    input  wire [32*((NUM_LANES>=4)?NUM_LANES/4:1)-1:0] fi_data,
    input  wire                      fi_sof,

    // per-flit report
    output reg                       rpt_valid,
    output reg                       rpt_ok,
    output reg                       rpt_corr,
    output reg                       rpt_idle,
    output reg  [1:0]                rpt_usage,
    output reg                       rpt_prior,
    output reg                       rpt_dtype,
    output reg  [1:0]                rpt_cmd,
    output reg  [9:0]                rpt_seq,
    output reg  [31:0]               rpt_dllp,
    input  wire                      deliver,

    // TLPs to the TL
    output wire                      rx_valid,
    output wire [31:0]               rx_data,
    output wire                      rx_last,
    input  wire                      rx_ready,

    output reg                       err_ovf,
    input  wire                      flush           // drop a partly received flit
);

`include "pcie_fl_tlp.vh"

    localparam integer NW  = (NUM_LANES >= 4) ? NUM_LANES / 4 : 1;
    localparam integer WPF = 64 / NW;
    localparam integer FF_D = 1 << FF_AW;

    function [31:0] le;
        input [31:0] x;
        le = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    // ------------------------------------------------------------ collect
    reg  [2047:0] cbuf;
    reg  [6:0]    cidx;
    reg           cfull;                       // a complete flit in cbuf
    wire [6:0]    widx = fi_sof ? 7'd0 : cidx;

    always @(posedge clk) begin
        if (rst || flush) begin
            cidx <= 7'd0;  cfull <= 1'b0;
        end else begin
            cfull <= 1'b0;
            if (fi_valid) begin
                cbuf[32*NW*widx +: 32*NW] <= fi_data;
                if (widx == WPF - 1) begin cidx <= 7'd0; cfull <= 1'b1; end
                else                 cidx <= widx + 7'd1;
            end
        end
    end

    // ------------------------------------------------------------- decode
    wire [1999:0] dd;
    wire [2:0]    d_single, d_unc;
    wire [47:0]   d_synd;
    wire [63:0]   d_crc;
    pcie_fl_fec_dec u_dec (.flit(cbuf), .data(dd), .err_single(d_single), .err_unc(d_unc), .synd(d_synd));
    pcie_fl_crc     u_crc (.data(dd[1935:0]), .crc(d_crc));

    wire [7:0] dlp0 = dd[8*236 +: 8];
    wire [7:0] dlp1 = dd[8*237 +: 8];
    wire [7:0] dlp2 = dd[8*238 +: 8];
    wire       f_rsv_status = dlp0[4] && dlp2[7] && (dlp2[6:5] == 2'b11);   // Flit_Marker, Flit_Status 11b
    wire       f_ok = (d_crc == dd[1999:1936]) && (d_unc == 3'b000) && !dlp0[7] && !f_rsv_status;

    // the report registers hold the flit's TLP bytes for the deliver clock
    reg  [1887:0] r_tlp;
    always @(posedge clk) begin
        if (rst || flush) begin
            rpt_valid <= 1'b0;
        end else begin
            rpt_valid <= cfull;
            if (cfull) begin
                rpt_ok    <= f_ok;
                rpt_corr  <= (d_single != 3'b000);
                rpt_idle  <= f_ok && (dlp0 == 8'd0) && (dlp1 == 8'd0);
                rpt_usage <= dlp0[7:6];
                rpt_prior <= dlp0[5];
                rpt_dtype <= dlp0[4];
                rpt_cmd   <= dlp0[3:2];
                rpt_seq   <= {dlp0[1:0], dlp1};
                rpt_dllp  <= {dd[8*238 +: 8], dd[8*239 +: 8], dd[8*240 +: 8], dd[8*241 +: 8]};
                r_tlp     <= dd[1887:0];
            end
        end
    end

    // ---------------------------------------------- walk a delivered flit
    reg  [10:0]   rem;                          // DWs left of the current TLP
    reg  [10:0]   w_rem;
    reg  [58:0]   w_keep, w_last;
    reg  [31:0]   w_dw;
    reg           w_pfx;
    integer       k;

    always @(*) begin : walk
        w_rem = rem;  w_keep = 59'd0;  w_last = 59'd0;
        for (k = 0; k < 59; k = k + 1) begin
            w_dw = le(r_tlp[32*k +: 32]);
            if (w_rem != 11'd0) begin
                w_keep[k] = 1'b1;
                w_rem = w_rem - 11'd1;
                if (w_rem == 11'd0) w_last[k] = 1'b1;
            end else if (w_dw[31:24] != 8'h00) begin
                w_keep[k] = 1'b1;
                w_pfx = (w_dw[31:28] == 4'b1000);
                w_rem = fm_tlp_dws(w_dw) - 11'd1;
                if (w_rem == 11'd0 && !w_pfx) w_last[k] = 1'b1;
            end
        end
    end

    // ---------------------------------------------------------- flit FIFO
    reg  [1887:0] ff_tlp  [0:FF_D-1];
    reg  [58:0]   ff_keep [0:FF_D-1];
    reg  [58:0]   ff_last [0:FF_D-1];
    reg  [FF_AW:0] ff_wp, ff_rp;
    wire          ff_full  = (ff_wp - ff_rp) == FF_D;
    wire          ff_empty = (ff_wp == ff_rp);
    wire          take     = rpt_valid && deliver;

    always @(posedge clk) begin
        if (rst) begin
            ff_wp <= 0;  rem <= 11'd0;  err_ovf <= 1'b0;
        end else begin
            err_ovf <= take && ff_full;
            if (take && !ff_full) begin
                ff_tlp [ff_wp[FF_AW-1:0]] <= r_tlp;
                ff_keep[ff_wp[FF_AW-1:0]] <= w_keep;
                ff_last[ff_wp[FF_AW-1:0]] <= w_last;
                ff_wp <= ff_wp + 1'b1;
                rem   <= w_rem;
            end
        end
    end

    // ------------------------------------------------------------- reader
    reg  [5:0]    ridx;
    wire [58:0]   cur_keep = ff_keep[ff_rp[FF_AW-1:0]];
    reg  [5:0]    nxt;
    reg           found;
    reg           more;                         // another kept DW after nxt
    integer       m;

    always @(*) begin : find
        found = 1'b0;  nxt = 6'd0;  more = 1'b0;
        for (m = 0; m < 59; m = m + 1) begin
            if (m >= ridx && cur_keep[m]) begin
                if (found) more = 1'b1;
                else begin found = 1'b1; nxt = m; end
            end
        end
    end

    wire          r_have = !ff_empty && found;
    assign rx_valid = r_have;
    assign rx_data  = le(ff_tlp[ff_rp[FF_AW-1:0]][32*nxt +: 32]);
    assign rx_last  = ff_last[ff_rp[FF_AW-1:0]][nxt];
    wire          r_pop = !ff_empty && (!found || (rx_ready && !more));

    always @(posedge clk) begin
        if (rst) begin
            ff_rp <= 0;  ridx <= 6'd0;
        end else if (r_pop) begin
            ff_rp <= ff_rp + 1'b1;  ridx <= 6'd0;
        end else if (r_have && rx_ready) begin
            ridx <= nxt + 6'd1;
        end
    end

endmodule

`default_nettype wire
