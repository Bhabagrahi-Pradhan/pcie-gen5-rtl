// =============================================================================
// pcie_fl_tx.v - Gen6 Flit Mode TX assembler (plan step G6)
//
// What it does (PCIe Base Spec 6.0):
//   * Packs whole TLPs into the 236 TLP bytes of a 256-byte flit (4.2.3.4.1).
//     TLPs are taken store-and-forward from an input buffer, so once a TLP is
//     started all of its DWs are present and it is placed without gaps; TLPs
//     cross flit boundaries freely.
//   * NOP TLPs (1 DW, Type 00h, all bytes 0 in Flit Mode, 2.2.1.2) fill the
//     rest of the TLP bytes when a flit has to close with no complete TLP
//     waiting. Filling always runs to the end of the flit or of the flit half,
//     so the "NOPs to the next 4DW aligned boundary" rule holds.
//   * At most 8 TLPs (partial ones included) start or continue in each flit
//     half (DW 0-31, DW 32-58). When a half is full the rest of it is NOPs.
//   * A flit closes when its 59 DWs are full, or at a TLP boundary when no
//     complete TLP is waiting and waiting longer would leave the link without
//     a flit (the slack test below). A flit with no TLP is a NOP Flit.
//   * DLP bytes 236-241 (Table 4-17, Figures 4-29/4-30):
//       DLP0 = {Flit Usage[1:0], Prior Flit was Payload, Type of DLLP Payload,
//               Replay Command[1:0], Flit Sequence Number[9:8]}
//       DLP1 = Flit Sequence Number[7:0]
//       DLP2..5 = DLLP payload (dllp_data[31:24] in DLP2). With no DLLP
//               offered the bytes are 0, the NOP2 DLLP (Ack encoding, 3.4).
//     Flit Usage is 01b for a Payload Flit, 00b for a NOP or IDLE Flit.
//     Replay Command and Sequence Number come from the retry logic (G8)
//     through dlp_cmd / dlp_seq, read in the clock of fin.
//   * IDLE Flits (idle_mode = 1, Table 4-16): all 256 bytes 0 (NOP TLPs,
//     DLP0/1 = 0, NOP2 DLLP, so CRC and ECC are 0 too).
//   * Flit CRC over bytes 0-241 (pcie_fl_crc) and the 3-way FEC over bytes
//     0-249 (pcie_fl_fec_enc) are added in the same clock (4.2.3.4.3/4).
//   * Replay hook for G8: with rpl_sel = 1 at fin the TLP bytes come from
//     rpl_bytes (a flit stored in the TX Retry Buffer) instead of the
//     assembler, which keeps its partly built flit for later. nop_force = 1
//     sends a NOP Flit instead of a new one (too many unacknowledged
//     flits), again keeping the built flit.
//   * Output: the flit as words of 4*NW bytes (NW = NUM_LANES/4, at least 1),
//     byte 0 of the word in [7:0] (link order, the PL TX word layout),
//     fo_sof on the first word. The PL takes words with fo_ready.
//
// Interfaces:
//   TLP input   tlp_valid / tlp_data / tlp_last / tlp_ready, one DW a beat,
//               byte 0 in [31:24] (the TL convention). Flit Mode TLP format.
//   tlp_hold    do not start a new TLP (retry: REPLAY_IN_PROGRESS, too many
//               unacknowledged flits; IDLE Flit phase). A started TLP is
//               always finished.
//   fin         one clock per flit loaded to the output, with fin_kind
//               (0 IDLE, 1 NOP, 2 new Payload, 3 replayed Payload) and
//               fin_bytes (the 236 TLP bytes, byte 0 in [7:0]) for the TX
//               Retry Buffer. dllp_take = the DLLP payload was used.
//
// Slack test: while the assembler waits at a TLP boundary for a complete
// TLP, it must still be able to fill the flit before the output runs dry.
// It waits only while  out_rem > ceil((59 - fill) / CW) + 2, where out_rem
// is the number of output words not yet taken and CW the DWs copied per
// clock (NW). The output word rate is at most one word a clock, so the flit
// is always complete before the previous one has gone.
//
// Simplifications / limits:
//   * No Flit_Marker / Flit_Status (nullify, poison, PTM): dllp_opt just
//     sets the Type of DLLP Payload bit.
//   * Store and forward: the input buffer (2^IB_AW DWs) must hold the
//     largest TLP. tlp_ready drops when it is full.
//   * flush drops a flit that was partly sent (L0 exit); the retry logic
//     replays it. The partly built flit and the input buffer are kept.
// =============================================================================
`default_nettype none

module pcie_fl_tx #(
    parameter integer NUM_LANES = 4,
    parameter integer IB_AW     = 11
) (
    input  wire                      clk,
    input  wire                      rst,

    // TLPs from the TL (Flit Mode format)
    input  wire                      tlp_valid,
    input  wire [31:0]               tlp_data,
    input  wire                      tlp_last,
    output wire                      tlp_ready,
    input  wire                      tlp_hold,

    // flit control
    input  wire                      idle_mode,
    input  wire                      flush,
    input  wire [1:0]                dlp_cmd,
    input  wire [9:0]                dlp_seq,
    input  wire                      dllp_valid,
    input  wire                      dllp_opt,
    input  wire [31:0]               dllp_data,
    output wire                      dllp_take,
    input  wire                      rpl_sel,
    input  wire [1887:0]             rpl_bytes,
    input  wire                      nop_force,

    output wire                      fin,
    output wire [1:0]                fin_kind,
    output wire [1887:0]             fin_bytes,

    // flit words to the PL
    output wire                      fo_valid,
    output wire [32*((NUM_LANES>=4)?NUM_LANES/4:1)-1:0] fo_data,
    output wire                      fo_sof,
    input  wire                      fo_ready
);

    localparam integer NW  = (NUM_LANES >= 4) ? NUM_LANES / 4 : 1;
    localparam integer CW  = NW;
    localparam integer WPF = 64 / NW;
    localparam integer IB_D = 1 << IB_AW;

    function [31:0] le;
        input [31:0] x;
        le = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    // ---------------------------------------------------------------- input
    reg  [32:0]       ib_mem [0:IB_D-1];        // {last, data}
    reg  [IB_AW:0]    ib_wp, ib_rp;
    reg  [IB_AW:0]    npkt;                     // complete TLPs in the buffer
    wire [IB_AW:0]    ib_cnt = ib_wp - ib_rp;
    assign tlp_ready = (ib_cnt != IB_D);
    wire ib_push = tlp_valid && tlp_ready;

    // ---------------------------------------------------------------- build
    reg  [1887:0]     bbuf;
    reg  [5:0]        bfill;                    // DWs placed, 0..59
    reg               in_tlp;
    reg  [3:0]        hcnt0, hcnt1;             // TLPs in each flit half
    reg               bpay;                     // a TLP DW is in this flit

    // ---------------------------------------------------------------- output
    reg  [2047:0]     obuf;
    reg               ovalid;
    reg  [6:0]        oidx;
    reg               prior_pay;

    wire o_last  = ovalid && fo_ready && (oidx == WPF - 1);
    wire o_free  = !ovalid || o_last;
    wire [7:0] out_rem = ovalid ? (WPF - oidx) : 8'd0;

    // ------------------------------------------------- copy (combinational)
    reg  [1887:0]     n_bbuf;
    reg  [5:0]        n_fill;
    reg               n_in, n_pay;
    reg  [3:0]        n_h0, n_h1;
    reg  [IB_AW:0]    n_rp, n_lasts;
    reg               stop;
    reg  [32:0]       e;
    reg  [6:0]        need;
    integer           j;

    always @(*) begin : copy
        n_bbuf = bbuf;  n_fill = bfill;  n_in = in_tlp;  n_pay = bpay;
        n_h0 = hcnt0;   n_h1 = hcnt1;    n_rp = ib_rp;   n_lasts = 0;
        stop = 1'b0;
        for (j = 0; j < CW; j = j + 1) begin
            if (!stop && n_fill < 6'd59) begin
                if (n_fill == 6'd32 && n_in)
                    n_h1 = 4'd1;                         // TLP continues into half 1
                if (n_in) begin
                    e = ib_mem[n_rp[IB_AW-1:0]];
                    n_bbuf[32*n_fill +: 32] = le(e[31:0]);
                    n_fill = n_fill + 6'd1;  n_rp = n_rp + 1'b1;  n_pay = 1'b1;
                    if (e[32]) begin n_in = 1'b0; n_lasts = n_lasts + 1'b1; end
                end else if ((n_fill < 6'd32) ? (n_h0 == 4'd8) : (n_h1 == 4'd8)) begin
                    n_fill = (n_fill < 6'd32) ? 6'd32 : 6'd59;   // NOPs to end of half
                end else if (!tlp_hold && (npkt - n_lasts) != 0) begin
                    e = ib_mem[n_rp[IB_AW-1:0]];
                    if (n_fill < 6'd32) n_h0 = n_h0 + 4'd1; else n_h1 = n_h1 + 4'd1;
                    n_bbuf[32*n_fill +: 32] = le(e[31:0]);
                    n_fill = n_fill + 6'd1;  n_rp = n_rp + 1'b1;  n_pay = 1'b1;
                    n_in = !e[32];
                    if (e[32]) n_lasts = n_lasts + 1'b1;
                end else begin
                    // wait for a TLP, or close the flit (NOPs to the end)
                    need = ((7'd59 - n_fill) + CW - 1) / CW + 7'd2;
                    if ({1'b0, out_rem} <= need) n_fill = 6'd59;
                    stop = 1'b1;
                end
            end
        end
    end

    // ------------------------------------------------------------ finalize
    wire build_done = (bfill == 6'd59);
    wire do_idle    = idle_mode && o_free;
    wire do_rpl     = !idle_mode && rpl_sel && o_free;
    // nop_force: send a NOP Flit and keep the built flit (retry buffer full)
    wire do_nop     = !idle_mode && !rpl_sel && nop_force && o_free;
    wire do_new     = !idle_mode && !rpl_sel && !nop_force && build_done && o_free;
    assign fin      = do_idle || do_rpl || do_nop || do_new;
    assign fin_kind = do_idle ? 2'd0 : do_rpl ? 2'd3 : (do_new && bpay) ? 2'd2 : 2'd1;
    assign fin_bytes = bbuf;
    wire   f_pay    = do_rpl || (do_new && bpay);
    assign dllp_take = fin && !do_idle && dllp_valid;

    wire [1887:0] f_tlp = do_rpl ? rpl_bytes : do_new ? bbuf : 1888'd0;
    wire [7:0]    dlp0  = do_idle ? 8'd0 :
                          {1'b0, f_pay, prior_pay, dllp_valid & dllp_opt, dlp_cmd, dlp_seq[9:8]};
    wire [7:0]    dlp1  = do_idle ? 8'd0 : dlp_seq[7:0];
    wire [31:0]   dpay  = (!do_idle && dllp_valid) ? dllp_data : 32'd0;
    // DLP bytes 236..241 = DLP0..DLP5, byte 0 in [7:0]
    wire [47:0]   dlp   = {dpay[7:0], dpay[15:8], dpay[23:16], dpay[31:24], dlp1, dlp0};
    wire [1935:0] f_cov = {dlp, f_tlp};
    wire [63:0]   f_crc;
    wire [47:0]   f_ecc;

    pcie_fl_crc     u_crc (.data(f_cov), .crc(f_crc));
    pcie_fl_fec_enc u_ecc (.data({f_crc, f_cov}), .ecc(f_ecc));

    // ----------------------------------------------------------- registers
    always @(posedge clk) begin
        if (rst) begin
            ib_wp <= 0;
        end else if (ib_push) begin
            ib_mem[ib_wp[IB_AW-1:0]] <= {tlp_last, tlp_data};
            ib_wp <= ib_wp + 1'b1;
        end
    end

    wire copy_en = !do_new && !build_done;

    always @(posedge clk) begin
        if (rst) begin
            ib_rp <= 0;  npkt <= 0;
            bbuf <= 1888'd0;  bfill <= 6'd0;  in_tlp <= 1'b0;
            hcnt0 <= 4'd0;  hcnt1 <= 4'd0;  bpay <= 1'b0;
        end else begin
            npkt <= npkt + (ib_push && tlp_last) - (copy_en ? n_lasts : 0);
            if (do_new) begin
                bbuf  <= 1888'd0;  bfill <= 6'd0;  bpay <= 1'b0;
                hcnt0 <= in_tlp ? 4'd1 : 4'd0;   // a TLP continued from this flit
                hcnt1 <= 4'd0;
            end else if (copy_en) begin
                bbuf <= n_bbuf;  bfill <= n_fill;  in_tlp <= n_in;  bpay <= n_pay;
                hcnt0 <= n_h0;   hcnt1 <= n_h1;    ib_rp <= n_rp;
            end
        end
    end

    always @(posedge clk) begin
        if (rst || flush) begin
            ovalid <= 1'b0;  oidx <= 7'd0;
            if (rst) begin obuf <= 2048'd0; prior_pay <= 1'b0; end
        end else begin
            if (fin) begin
                obuf      <= {f_ecc, f_crc, f_cov};
                ovalid    <= 1'b1;
                oidx      <= 7'd0;
                prior_pay <= do_idle ? 1'b0 : f_pay;
            end else if (ovalid && fo_ready) begin
                if (oidx == WPF - 1) ovalid <= 1'b0;
                oidx <= oidx + 7'd1;
            end
        end
    end

    assign fo_valid = ovalid;
    assign fo_data  = obuf[32*NW*oidx +: 32*NW];
    assign fo_sof   = ovalid && (oidx == 7'd0);

endmodule

`default_nettype wire
