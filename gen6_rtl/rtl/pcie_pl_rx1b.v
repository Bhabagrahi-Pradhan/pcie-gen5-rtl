// =============================================================================
// pcie_pl_rx1b.v - Physical Layer 64.0 GT/s (1b/1b) receive front end, one lane
//
//   lane bytes ─► [ 16-byte window ] ─► [ block / chunk classifier ] ─► blocks
//                                                                    (as 128b/130b:
//                                                                     block_start +
//                                                                     sync header)
//
// What it does (spec 6.1 4.2.3.1.5, 4.2.3.1.6, 4.2.3.2, 4.2.5.7, 4.2.8.3)
//   At 64.0 GT/s there is no sync header: block boundaries come from the
//   EIEOS and from the Flit Mode ordered set schedule. This block finds
//   them and hands pcie_pl_rx a stream that looks like 128b/130b blocks
//   (out_block_start on byte 0, out_sync_hdr 01b Ordered Set / 10b Data /
//   11b broken), so the deskew, descrambler, ordered set parser and flit
//   collector of pcie_pl_rx serve 64.0 GT/s too. Latency 16 bytes; a block
//   (or a SKP past its SKP_END) that has been classified also drains when
//   no more bytes come (e.g. the EIOS before Electrical Idle).
//   * Unaligned: nothing goes out until the window holds an EIEOS (8 x 00h,
//     8 x FFh), which starts a block (Aligned).
//   * Aligned (outside a Data Stream), every 16 bytes one block, by the
//     4.2.3.1.5 rules (5 or more of the 8 aligned bytes of a chunk match,
//     and Symbol 0 or 8 matches):
//       EIEOS   -> 8 x 00h, 8 x FFh
//       EIOS    -> 66h x 16 (the 128b/130b EIOS)
//       SKP     -> chunks until 5 bytes match SKP_END or the chunk at bytes
//                  40-47; then the 8-byte PHY Payload. The SKP goes out as
//                  a 16-byte Control SKP (99h x 12, 78h, 3 x data parity,
//                  00h, 00h) over the SKP_END and payload chunks, the SKP
//                  chunks before them are dropped (no output), so any
//                  received length 24 to 56 works; data parity = majority of
//                  the four Port Parity copies (a 2 / 2 tie takes copy 0).
//                  A SKP without SKP_END goes out as an unknown block (FFh).
//       SDS     -> E1h, 87h x 15. A block with at least one B1h C6h C6h C6h
//                  set starts the sequence; the next block is an SDS too if
//                  the two hold 4 good sets, 2 of them at an even position
//                  (bytes 0-3, 8-11).
//       TS1/TS2 -> passed on, Symbol 0 set to the identifier of Symbol 8
//                  when Symbol 0 is broken (pcie_pl_os_rx checks the halves)
//       other   -> passed on (pcie_pl_os_rx reports it as unknown)
//     An EIEOS on another byte boundary while Aligned moves the boundary.
//   * After an SDS sequence the next SKP is the Control SKP; the Data Stream
//     (Locked) starts with the byte after it. Every 16 bytes go out as a
//     Data Block, and after 2 x FLIT_OS_INT flits (1b/1b: twice Table 4-21,
//     Common Clock) an ordered set is due. There the first chunk must
//     match (5 of 8 bytes) a SKP, EIOS or EIEOS (4.2.3.2): SKP keeps the
//     stream, EIOS / EIEOS end it (Aligned), anything else or a SKP
//     without SKP_END is a framing error: an 11b block goes out (the
//     framing error of pcie_pl_rx), slot_err pulses, and the stream ends.
//     A SKP right at the stream start is taken as a SKP too. No realign
//     while Locked.
//   * Gray decoding and descrambling come later (pcie_pl_scr128b).
//
// Limits: byte boundaries only (the lane interface carries bytes, so the
// bit-level search for the EIEOS is the PHY's); one Lane on its own, so
// the lane-to-lane checks of 4.2.3.2 (SKP lengths, mixed SKP / EIOS for
// L0p) are left to pcie_pl_rx's block checks; no TS0 (G13).
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_rx1b #(
    parameter NUM_LANES   = 1,        // Link width (bytes per flit per Lane)
    parameter FLIT_OS_INT = 0         // 128b/130b flits between ordered sets (0 = Table 4-21)
) (
    input  wire       clk,
    input  wire       rst,            // also: not at 64.0 GT/s, realign

    input  wire       in_valid,
    input  wire [7:0] in_data,

    output reg        out_valid,
    output reg  [7:0] out_data,
    output reg        out_block_start,
    output reg  [1:0] out_sync_hdr,

    output reg  [1:0] phase,          // 0 Unaligned, 1 Aligned, 2 Locked (Data Stream)
    output reg        slot_err        // pulse: no SKP / EIOS / EIEOS where one was due
);

    localparam integer OSI0 = (FLIT_OS_INT != 0) ? FLIT_OS_INT :
                              (NUM_LANES == 16) ? 374 : (NUM_LANES == 8) ? 187 :
                              (NUM_LANES == 4)  ? 93  : (NUM_LANES == 2) ? 46 : 23;
    localparam integer OSB  = 2 * OSI0 * (256 / NUM_LANES);   // Data Stream bytes per Lane between ordered sets

    localparam [1:0] P_UNAL = 2'd0, P_ALN = 2'd1, P_LOCK = 2'd2;
    localparam [2:0] U_OS = 3'd0, U_EIOS = 3'd1, U_EIEOS = 3'd2, U_SDS = 3'd3,
                     U_SKP = 3'd4, U_DATA = 3'd5, U_BAD = 3'd6;

    // 8-byte chunks, byte 0 in [7:0]
    localparam [63:0] C_SKP  = 64'h0FF00FF00FF00FF0;
    localparam [63:0] C_END  = 64'hF000F0FFF000F0FF;
    localparam [63:0] C_EIOS = 64'hF00FF00FF00FF00F;
    localparam [63:0] C_ZERO = 64'h0000000000000000;
    localparam [63:0] C_ONES = 64'hFFFFFFFFFFFFFFFF;

    function [3:0] nmatch;                // bytes of a that equal b
        input [63:0] a, b;
        integer i;
        begin
            nmatch = 4'd0;
            for (i = 0; i < 8; i = i + 1)
                if (a[8*i +: 8] == b[8*i +: 8]) nmatch = nmatch + 4'd1;
        end
    endfunction

    function is_ts;
        input [7:0] x;
        is_ts = (x == `PCIE_OS1B_TS1) || (x == `PCIE_OS1B_TS2) || (x == `PCIE_OS1B_TS0);
    endfunction

    function sds_set;                     // B1h C6h C6h C6h
        input [31:0] x;
        sds_set = (x == {`PCIE_OS1B_SDSB, `PCIE_OS1B_SDSB, `PCIE_OS1B_SDSB, `PCIE_OS1B_SDS});
    endfunction

    reg  [127:0] win;                     // byte 0 (the next to go out) in [7:0], byte cnt-1 the newest
    reg  [4:0]   cnt;                     // bytes in the window (up to 16)
    reg          in_unit;                 // inside a block / SKP
    reg  [2:0]   uk;                      // its kind
    reg  [5:0]   pos;                     // next byte of it
    reg          ustr;                    // it is an ordered set inside the Data Stream
    reg  [13:0]  dcnt;                    // Data Stream bytes since the stream start / last ordered set
    reg          after_sds;               // SDS sequence seen: the next SKP starts the stream
    reg          sds_p;                   // the last block started an SDS sequence
    reg  [2:0]   sds_g;                   // its good sets
    reg  [1:0]   sds_ge;                  // its good sets at an even position
    reg  [7:0]   s0c;                     // Symbol 0 to send (TS)
    reg          sk_emit, sk_bad, sk_par;
    reg  [4:0]   sk_n;                    // bytes of the 16-byte SKP sent

    wire [63:0] c0 = win[63:0];
    wire [63:0] c1 = win[127:64];
    wire [7:0]  w0 = win[7:0];
    wire [7:0]  w8 = win[71:64];
    wire        exact_eie = (c0 == C_ZERO) && (c1 == C_ONES);

    always @(posedge clk) begin : main
        reg [1:0]  l_ph;
        reg        l_in, l_str, l_as, l_sp, l_ke, l_kb, l_kp, st, ov, obs, ue, pop, full;
        reg [127:0] nwin;
        reg [4:0]  ncnt;
        reg [2:0]  l_uk, l_sg, g;
        reg [1:0]  l_sge, ge, osh;
        reg [5:0]  l_pos;
        reg [13:0] l_dcnt;
        reg [7:0]  l_s0, ob;
        reg [4:0]  l_kn;
        reg [2:0]  ps;

        out_valid       <= 1'b0;
        out_block_start <= 1'b0;
        out_sync_hdr    <= 2'b00;
        slot_err        <= 1'b0;
        if (rst) begin
            win <= 128'd0; cnt <= 5'd0; in_unit <= 1'b0; uk <= U_OS; pos <= 6'd0;
            ustr <= 1'b0; dcnt <= 14'd0; after_sds <= 1'b0;
            sds_p <= 1'b0; sds_g <= 3'd0; sds_ge <= 2'd0; s0c <= 8'd0;
            sk_emit <= 1'b0; sk_bad <= 1'b0; sk_par <= 1'b0; sk_n <= 5'd0;
            phase <= P_UNAL; out_data <= 8'd0;
        end else begin
            l_ph = phase; l_in = in_unit; l_uk = uk; l_pos = pos; l_str = ustr;
            l_dcnt = dcnt; l_as = after_sds; l_sp = sds_p; l_sg = sds_g; l_sge = sds_ge;
            l_s0 = s0c; l_ke = sk_emit; l_kb = sk_bad; l_kp = sk_par; l_kn = sk_n;

            full = (cnt == 5'd16);
            // a byte leaves the window: with a full window, or inside a block
            // already classified (no lookahead needed any more)
            pop = full && (l_ph == P_UNAL) && !exact_eie;
            if (pop) begin
                ;                                   // Unaligned: drop the byte, keep searching
            end else if ((full && (l_ph != P_UNAL || exact_eie)) ||
                         (cnt != 5'd0 && l_ph != P_UNAL && l_in && (l_uk != U_SKP || l_ke))) begin
                pop = 1'b1;
                // ---------------- does a block start with byte 0? ----------------
                st = full && (!l_in || (l_ph == P_UNAL) || (l_ph == P_ALN && exact_eie));
                if (st) begin
                    l_in = 1'b1; l_pos = 6'd0; l_str = 1'b0;
                    l_ke = 1'b0; l_kb = 1'b0; l_kn = 5'd0;
                    if (l_ph == P_UNAL) l_ph = P_ALN;
                    if (l_ph == P_LOCK) begin
                        if (l_dcnt >= OSB) begin
                            // an ordered set is due (4.2.3.2)
                            l_str = 1'b1;
                            if (nmatch(c0, C_SKP) >= 4'd5)       l_uk = U_SKP;
                            else if (nmatch(c0, C_EIOS) >= 4'd5) l_uk = U_EIOS;
                            else if (nmatch(c0, C_ZERO) >= 4'd5) l_uk = U_EIEOS;
                            else begin l_uk = U_BAD; slot_err <= 1'b1; end
                        end else if (l_dcnt == 14'd0 && nmatch(c0, C_SKP) >= 4'd5 &&
                                     (w0 == `PCIE_OS1B_SKP0 || w8 == `PCIE_OS1B_SKP0 || w8 == 8'hFF)) begin
                            l_uk = U_SKP; l_str = 1'b1;
                        end else
                            l_uk = U_DATA;
                    end else begin
                        // ordered set block outside a Data Stream (4.2.3.1.5)
                        g = {2'b00, sds_set(win[31:0])} + {2'b00, sds_set(win[63:32])} +
                            {2'b00, sds_set(win[95:64])} + {2'b00, sds_set(win[127:96])};
                        ge = {1'b0, sds_set(win[31:0])} + {1'b0, sds_set(win[95:64])};
                        if (nmatch(c0, C_ZERO) >= 4'd5 && nmatch(c1, C_ONES) >= 4'd5 &&
                            (w0 == 8'h00 || w8 == 8'hFF))
                            l_uk = U_EIEOS;
                        else if (nmatch(c0, C_EIOS) >= 4'd5 &&
                                 (w0 == `PCIE_OS1B_EIOS0 || w8 == `PCIE_OS1B_EIOS0))
                            l_uk = U_EIOS;
                        else if (nmatch(c0, C_SKP) >= 4'd5 &&
                                 (w0 == `PCIE_OS1B_SKP0 || w8 == `PCIE_OS1B_SKP0 || w8 == 8'hFF))
                            l_uk = U_SKP;
                        else if (l_sp && ({1'b0, l_sg} + {1'b0, g} >= 4'd4) && ({1'b0, l_sge} + {1'b0, ge} >= 3'd2))
                            l_uk = U_SDS;
                        else if (g != 3'd0)
                            l_uk = U_SDS;
                        else if (is_ts(w0) || is_ts(w8)) begin
                            l_uk = U_OS; l_s0 = is_ts(w0) ? w0 : w8;
                        end else begin
                            l_uk = U_OS; l_s0 = w0;
                        end
                        // SDS sequence bookkeeping
                        if (l_uk == U_SDS) begin
                            if (l_sp && ({1'b0, l_sg} + {1'b0, g} >= 4'd4)) l_sp = 1'b0;   // second of the pair
                            else begin l_sp = 1'b1; l_sg = g; l_sge = ge; end
                            l_as = 1'b1;
                        end else begin
                            l_sp = 1'b0;
                            if (l_uk != U_SKP) l_as = 1'b0;
                        end
                    end
                end

                // ---------------- the byte going out ----------------
                ov = 1'b1; ob = w0; obs = (l_pos == 6'd0); osh = 2'b00;
                case (l_uk)
                U_DATA:  osh = obs ? `PCIE_SH_DATA : 2'b00;
                U_OS:    begin if (obs) ob = l_s0; osh = obs ? `PCIE_SH_OS : 2'b00; end
                U_EIOS:  begin ob = `PCIE_OS128_EIOS; osh = obs ? `PCIE_SH_OS : 2'b00; end
                U_EIEOS: begin ob = l_pos[3] ? 8'hFF : 8'h00; osh = obs ? `PCIE_SH_OS : 2'b00; end
                U_SDS:   begin ob = obs ? `PCIE_OS128_SDS : 8'h87; osh = obs ? `PCIE_SH_OS : 2'b00; end
                U_BAD:   osh = obs ? 2'b11 : 2'b00;
                default: begin                          // U_SKP
                    ov = 1'b0; obs = 1'b0;
                    if (!l_ke && l_pos[2:0] == 3'd0 && l_pos != 6'd0) begin
                        // chunk boundary: c0 is this chunk, c1 the next one
                        if (nmatch(c0, C_END) >= 4'd5) begin
                            ps = {2'b00, c1[1]} + {2'b00, c1[21]} + {2'b00, c1[41]} + {2'b00, c1[61]};
                            l_ke = 1'b1; l_kb = 1'b0; l_kn = 5'd0;
                            l_kp = (ps >= 3'd3) || (ps == 3'd2 && c1[1]);
                        end else if (l_pos == 6'd40) begin
                            l_ke = 1'b1; l_kb = 1'b1; l_kn = 5'd0;
                            if (l_str) slot_err <= 1'b1;
                        end
                    end
                    if (l_ke) begin
                        ov = 1'b1; obs = (l_kn == 5'd0);
                        if (l_kb) begin
                            ob = 8'hFF;
                            osh = obs ? (l_str ? 2'b11 : `PCIE_SH_OS) : 2'b00;
                        end else begin
                            ob = (l_kn < 5'd12) ? `PCIE_OS128_SKP32 :
                                 (l_kn == 5'd12) ? `PCIE_OS128_SKPCTL :
                                 (l_kn == 5'd13) ? {l_kp, l_kp, l_kp, 5'd0} : 8'h00;
                            osh = obs ? `PCIE_SH_OS : 2'b00;
                        end
                        l_kn = l_kn + 5'd1;
                    end
                end
                endcase

                // ---------------- end of the block ----------------
                l_pos = l_pos + 6'd1;
                ue = (l_uk == U_SKP) ? (l_ke && l_kn == 5'd16) : (l_pos == 6'd16);
                if (ue) begin
                    l_in = 1'b0;
                    case (l_uk)
                    U_DATA: l_dcnt = l_dcnt + 14'd16;
                    U_SKP: begin
                        if (l_kb) begin
                            if (l_ph == P_LOCK) l_ph = P_ALN;
                            l_as = 1'b0;
                        end else if (l_str || l_as) begin
                            l_ph = P_LOCK; l_dcnt = 14'd0; l_as = 1'b0;
                        end
                    end
                    default: if (l_ph == P_LOCK) l_ph = P_ALN;   // EIOS / EIEOS / broken: stream ends
                    endcase
                end

                out_valid       <= ov;
                out_data        <= ob;
                out_block_start <= ov && obs;
                out_sync_hdr    <= ov ? osh : 2'b00;
            end

            // window: drop the byte that left, add the new one
            nwin = pop ? {8'h00, win[127:8]} : win;
            ncnt = cnt - {4'd0, pop};
            if (in_valid) begin
                nwin[8*ncnt +: 8] = in_data;
                ncnt = ncnt + 5'd1;
            end
            win <= nwin; cnt <= ncnt;

            phase <= l_ph; in_unit <= l_in; uk <= l_uk; pos <= l_pos; ustr <= l_str;
            dcnt <= l_dcnt; after_sds <= l_as; sds_p <= l_sp; sds_g <= l_sg; sds_ge <= l_sge;
            s0c <= l_s0; sk_emit <= l_ke; sk_bad <= l_kb; sk_par <= l_kp; sk_n <= l_kn;
        end
    end

endmodule
`default_nettype wire
