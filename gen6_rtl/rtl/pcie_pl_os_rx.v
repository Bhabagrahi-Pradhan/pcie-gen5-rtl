// =============================================================================
// pcie_pl_os_rx.v - Physical Layer ordered set parser, one lane
//
//   rx_* (aligned symbols / blocks) ─► [ classify + capture ] ─► os_valid + fields
//
// What it does (spec 4.2.4.1, 4.2.4.4 to 4.2.4.7, 4.2.7, Tables 4-6 to 4-23)
//   * the input is already symbol aligned (8b/10b: datak marks K symbols)
//     or block aligned (128b/130b: rx_block_start + rx_sync_hdr on byte 0);
//     alignment itself is done in pcie_pl_rx
//   * 8b/10b, an ordered set starts with COM:
//       COM IDL IDL IDL          -> EIOS
//       COM 14 x EIE D10.2       -> EIEOS
//       COM 1..5 x SKP           -> SKP (os_skp_len = number of SKPs)
//       COM FTS FTS FTS          -> FTS
//       COM + 15 symbols         -> TS1 / TS2 by the identifiers in symbols
//                                   7-15; symbol 6 is the identifier or, with
//                                   bit 7 set, an EQ TS1/TS2 (os_ts_eq)
//   * 128b/130b, an Ordered Set Block (sync header 01b), byte 0:
//       1Eh / 2Dh TS1 / TS2 (TS1 parity of symbol 9 bit 7 checked; a TS2
//       with symbol 7 bit 7 set is a 128b/130b EQ TS2, os_ts_eq),
//       66h EIOS, 00h EIEOS (pattern for the rate checked), AAh / 99h SKP of
//       8 to 24 symbols ending E1h + 3 LFSR bytes (or 78h + 3 bytes for a
//       Control SKP, os_skp_ctl = 1), 55h FTS, E1h SDS
//   * os_valid pulses once per ordered set with os_kind and the fields;
//     os_ok = 0 when a TS1/TS2 identifier, the TS1 parity or a fixed pattern
//     does not match (the LTSSM ignores such ordered sets). os_bad pulses
//     for an Ordered Set Block with an unknown first byte or a broken SKP.
//   * a Data Block (sync header 10b) or a non-K symbol outside an ordered
//     set is ignored here.
//   * 64.0 GT/s (Gen6 step G12): blocks come from pcie_pl_rx1b, which has
//     already classified them with the 1b/1b majority rules and gives EIOS
//     (66h x 16), EIEOS (8 x 00h, 8 x FFh), SKP (as a 16-byte Control SKP,
//     99h ... 78h, parity) and SDS (E1h, 87h) in a fixed form. TS1 / TS2
//     (1Bh / 39h, Table 4-28) are checked here: a half (symbols 0-7 or
//     8-15) is good when its identifier matches and its 8 bytes XOR to 0
//     (symbol 7 / 15 is the byte parity); the set is os_ok when either
//     half is good, and the fields come from a good half: link (symbol 1),
//     lane (2), os_sym8 / os_sym9 = EQ bytes 2 / 3 (symbols 3 / 4),
//     os_rate_id (5), os_train_ctl (6); os_n_fts = 0.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_os_rx (
    input  wire        clk,
    input  wire        rst,
    input  wire [2:0]  rate,              // `PCIE_RATE_*

    // ---- one lane, aligned ----
    input  wire        rx_valid,
    input  wire [7:0]  rx_data,
    input  wire        rx_datak,
    input  wire        rx_block_start,
    input  wire [1:0]  rx_sync_hdr,

    // ---- result ----
    output reg         os_valid,          // pulse
    output reg  [2:0]  os_kind,
    output reg         os_ok,
    output reg         os_bad,            // pulse: unknown / broken ordered set
    output reg  [7:0]  os_link,
    output reg         os_link_pad,
    output reg  [7:0]  os_lane,
    output reg         os_lane_pad,
    output reg  [7:0]  os_n_fts,
    output reg  [7:0]  os_rate_id,
    output reg  [7:0]  os_train_ctl,
    output reg         os_ts_eq,          // EQ TS: 8b/10b symbol 6 bit 7, 128b/130b TS2 symbol 7 bit 7
    output reg  [7:0]  os_sym6,
    output reg  [7:0]  os_sym7,
    output reg  [7:0]  os_sym8,
    output reg  [7:0]  os_sym9,
    output reg  [2:0]  os_skp_len,        // 8b/10b: number of SKP symbols
    output reg  [23:0] os_skp_tail,       // 128b/130b: the 3 bytes after SKP_END
    output reg         os_skp_ctl         // 128b/130b: Control SKP (SKP_END_CTL)
);

    wire b128 = (rate >= `PCIE_RATE_8G);

    // capture state
    reg        in_os;
    reg [4:0]  idx;                       // symbol index within the ordered set
    reg [2:0]  kd;                        // kind being captured
    reg        good;                      // pattern still matches
    reg [7:0]  c1, c2, c3, c4, c5, c6, c7, c8, c9;
    reg        p1, p2;                    // PAD on link / lane
    reg [7:0]  id;                        // TS identifier expected in 10..15
    reg [2:0]  nskp;
    reg        skp_end_seen;
    reg [4:0]  end_idx;
    // 64.0 GT/s TS halves
    reg [7:0]  pa, pb;                    // XOR of symbols 0-7 / 8-15 so far
    reg [7:0]  a1, a2, a3, a4, a5, a6;    // symbols 1-6
    reg [7:0]  b1, b2, b3, b4, b5, b6;    // symbols 9-14
    reg        bid;                       // symbol 8 is the identifier
    wire       pam4 = (rate == `PCIE_RATE_64G);
    // bits 7, 5, 3, 1 of a half-scrambled TS0 Symbol
    function [3:0] odd4;
        input [7:0] x;
        odd4 = {x[7], x[5], x[3], x[1]};
    endfunction

    // 128b/130b EIEOS pattern for the rate
    function [7:0] eieos_byte;
        input [2:0] rt;
        input [4:0] i;
        begin
            case (rt)
            `PCIE_RATE_8G:  eieos_byte = i[0] ? 8'hFF : 8'h00;
            `PCIE_RATE_16G: eieos_byte = i[1] ? 8'hFF : 8'h00;
            `PCIE_RATE_64G: eieos_byte = i[3] ? 8'hFF : 8'h00;
            default:        eieos_byte = i[2] ? 8'hFF : 8'h00;
            endcase
        end
    endfunction

    wire is_com  = rx_valid && rx_datak && rx_data == `PCIE_K_COM && !b128;
    wire os_blk  = rx_valid && b128 && rx_block_start && rx_sync_hdr == `PCIE_SH_OS;
    wire [7:0] skp128 = (rate >= `PCIE_RATE_32G) ? `PCIE_OS128_SKP32 : `PCIE_OS128_SKP;

    task emit;                            // report the captured ordered set
        input [2:0] kind;
        input       ok;
        begin
            os_valid     <= 1'b1;
            os_kind      <= kind;
            os_ok        <= ok;
            os_link      <= c1;  os_link_pad <= p1;
            os_lane      <= c2;  os_lane_pad <= p2;
            os_n_fts     <= c3;
            os_rate_id   <= c4;
            os_train_ctl <= c5;
            os_sym6      <= c6;  os_sym7 <= c7;  os_sym8 <= c8;  os_sym9 <= c9;
            os_ts_eq     <= b128 ? (kind == `PCIE_OS_TS2 && c7[7]) :
                            (c6[7] && (kind == `PCIE_OS_TS1 || kind == `PCIE_OS_TS2));
        end
    endtask

    always @(posedge clk) begin
        os_valid <= 1'b0;
        os_bad   <= 1'b0;
        if (rst) begin
            in_os <= 1'b0; idx <= 5'd0; kd <= 3'd0; good <= 1'b0;
            c1 <= 8'd0; c2 <= 8'd0; c3 <= 8'd0; c4 <= 8'd0; c5 <= 8'd0;
            c6 <= 8'd0; c7 <= 8'd0; c8 <= 8'd0; c9 <= 8'd0;
            p1 <= 1'b0; p2 <= 1'b0; id <= 8'd0; nskp <= 3'd0;
            skp_end_seen <= 1'b0; end_idx <= 5'd0;
            pa <= 8'd0; pb <= 8'd0; bid <= 1'b0;
            a1 <= 8'd0; a2 <= 8'd0; a3 <= 8'd0; a4 <= 8'd0; a5 <= 8'd0; a6 <= 8'd0;
            b1 <= 8'd0; b2 <= 8'd0; b3 <= 8'd0; b4 <= 8'd0; b5 <= 8'd0; b6 <= 8'd0;
            os_kind <= 3'd0; os_ok <= 1'b0;
            os_link <= 8'd0; os_link_pad <= 1'b0; os_lane <= 8'd0; os_lane_pad <= 1'b0;
            os_n_fts <= 8'd0; os_rate_id <= 8'd0; os_train_ctl <= 8'd0; os_ts_eq <= 1'b0;
            os_sym6 <= 8'd0; os_sym7 <= 8'd0; os_sym8 <= 8'd0; os_sym9 <= 8'd0;
            os_skp_len <= 3'd0; os_skp_tail <= 24'd0; os_skp_ctl <= 1'b0;
        end else if (!b128) begin
            // =================== 8b/10b ===================
            if (rx_valid) begin
                // an 8b/10b SKP ends at the first non-SKP symbol (symbol 2 or later: at
                // symbol 1 kd still holds the kind of the previous ordered set)
                if (in_os && idx != 5'd1 && kd == `PCIE_OS_SKP && !(rx_datak && rx_data == `PCIE_K_SKP)) begin
                    os_skp_len <= nskp;
                    emit(`PCIE_OS_SKP, 1'b1);
                    in_os <= 1'b0;
                end
                if (is_com) begin
                    in_os <= 1'b1; idx <= 5'd1; good <= 1'b1;
                    p1 <= 1'b0; p2 <= 1'b0; nskp <= 3'd0;
                end else if (in_os) begin
                    idx <= idx + 5'd1;
                    if (idx == 5'd1) begin
                        // symbol 1 decides the kind
                        if (rx_datak && rx_data == `PCIE_K_IDL)      kd <= `PCIE_OS_EIOS;
                        else if (rx_datak && rx_data == `PCIE_K_EIE) kd <= `PCIE_OS_EIEOS;
                        else if (rx_datak && rx_data == `PCIE_K_SKP) begin kd <= `PCIE_OS_SKP; nskp <= 3'd1; end
                        else if (rx_datak && rx_data == `PCIE_K_FTS) kd <= `PCIE_OS_FTS;
                        else if (!rx_datak || rx_data == `PCIE_K_PAD) begin
                            kd <= `PCIE_OS_TS1;               // TS1 or TS2, decided by ids
                            c1 <= rx_data; p1 <= rx_datak;
                        end else begin
                            in_os <= 1'b0;                    // other K: not an ordered set
                        end
                    end else begin
                        case (kd)
                        `PCIE_OS_EIOS: begin
                            if (!(rx_datak && rx_data == `PCIE_K_IDL)) good <= 1'b0;
                            if (idx == 5'd3) begin
                                emit(`PCIE_OS_EIOS, good && rx_datak && rx_data == `PCIE_K_IDL);
                                in_os <= 1'b0;
                            end
                        end
                        `PCIE_OS_FTS: begin
                            if (!(rx_datak && rx_data == `PCIE_K_FTS)) good <= 1'b0;
                            if (idx == 5'd3) begin
                                emit(`PCIE_OS_FTS, good && rx_datak && rx_data == `PCIE_K_FTS);
                                in_os <= 1'b0;
                            end
                        end
                        `PCIE_OS_EIEOS: begin
                            if (idx == 5'd15) begin
                                emit(`PCIE_OS_EIEOS, good && !rx_datak && rx_data == `PCIE_D_TS1);
                                in_os <= 1'b0;
                            end else if (!(rx_datak && rx_data == `PCIE_K_EIE)) good <= 1'b0;
                        end
                        `PCIE_OS_SKP: begin
                            if (rx_datak && rx_data == `PCIE_K_SKP) begin
                                nskp <= nskp + 3'd1;
                                if (nskp == 3'd4) begin               // 5th SKP: done
                                    os_skp_len <= 3'd5;
                                    emit(`PCIE_OS_SKP, 1'b1);
                                    in_os <= 1'b0;
                                end
                            end
                        end
                        default: begin                                // TS1 / TS2
                            case (idx)
                            5'd2: begin c2 <= rx_data; p2 <= rx_datak; end
                            5'd3: c3 <= rx_data;
                            5'd4: c4 <= rx_data;
                            5'd5: c5 <= rx_data;
                            5'd6: c6 <= rx_data;
                            5'd7: begin
                                c7 <= rx_data;
                                id <= rx_data;
                                if (rx_datak || (rx_data != `PCIE_D_TS1 && rx_data != `PCIE_D_TS2))
                                    good <= 1'b0;
                            end
                            default: ;
                            endcase
                            if (idx >= 5'd8 && (rx_datak || rx_data != id)) good <= 1'b0;
                            if (idx >= 5'd2 && idx <= 5'd5 && idx != 5'd2 && rx_datak) good <= 1'b0;
                            if (idx == 5'd15) begin
                                emit((id == `PCIE_D_TS2) ? `PCIE_OS_TS2 : `PCIE_OS_TS1,
                                     good && !rx_datak && rx_data == id &&
                                     (c6[7] || c6 == id));
                                in_os <= 1'b0;
                            end
                        end
                        endcase
                    end
                end
            end
        end else begin
            // =================== 128b/130b ===================
            if (rx_valid) begin
                if (os_blk) begin
                    in_os <= 1'b1; idx <= 5'd1; good <= 1'b1;
                    skp_end_seen <= 1'b0;
                    p1 <= 1'b0; p2 <= 1'b0;
                    pa <= rx_data;
                    case (rx_data)
                    `PCIE_OS1B_TS1:    if (pam4) begin kd <= `PCIE_OS_TS1; id <= rx_data; end
                                       else begin in_os <= 1'b0; os_bad <= 1'b1; end
                    `PCIE_OS1B_TS2:    if (pam4) begin kd <= `PCIE_OS_TS2; id <= rx_data; end
                                       else begin in_os <= 1'b0; os_bad <= 1'b1; end
                    `PCIE_OS1B_TS0:    if (pam4) begin kd <= `PCIE_OS_TS0; id <= rx_data; end
                                       else begin in_os <= 1'b0; os_bad <= 1'b1; end
                    `PCIE_OS128_TS1:   if (!pam4) begin kd <= `PCIE_OS_TS1; id <= `PCIE_D_TS1; end
                                       else begin in_os <= 1'b0; os_bad <= 1'b1; end
                    `PCIE_OS128_TS2:   if (!pam4) begin kd <= `PCIE_OS_TS2; id <= `PCIE_D_TS2; end
                                       else begin in_os <= 1'b0; os_bad <= 1'b1; end
                    `PCIE_OS128_EIOS:  kd <= `PCIE_OS_EIOS;
                    `PCIE_OS128_EIEOS: kd <= `PCIE_OS_EIEOS;
                    `PCIE_OS128_FTS:   kd <= `PCIE_OS_FTS;
                    `PCIE_OS128_SDS:   kd <= `PCIE_OS_SDS;
                    default: begin
                        if (rx_data == skp128) kd <= `PCIE_OS_SKP;
                        else begin in_os <= 1'b0; os_bad <= 1'b1; end
                    end
                    endcase
                end else if (in_os) begin
                    idx <= idx + 5'd1;
                    case (kd)
                    `PCIE_OS_TS1, `PCIE_OS_TS2, `PCIE_OS_TS0: if (pam4) begin
                        // 1b/1b: two copies of symbols 0-7, each with its byte parity
                        if (idx <= 5'd7) pa <= pa ^ rx_data;
                        else             pb <= ((idx == 5'd8) ? 8'd0 : pb) ^ rx_data;
                        case (idx)
                        5'd1:  a1 <= rx_data;  5'd2:  a2 <= rx_data;  5'd3:  a3 <= rx_data;
                        5'd4:  a4 <= rx_data;  5'd5:  a5 <= rx_data;  5'd6:  a6 <= rx_data;
                        5'd8:  bid <= (rx_data == id);
                        5'd9:  b1 <= rx_data;  5'd10: b2 <= rx_data;  5'd11: b3 <= rx_data;
                        5'd12: b4 <= rx_data;  5'd13: b5 <= rx_data;  5'd14: b6 <= rx_data;
                        default: ;
                        endcase
                        if (idx == 5'd15) begin : ts1b_end
                            reg aok, bok, t0, p01, up;
                            reg [7:0] y1, y2, y3, y4, y5, y6, pm;
                            reg [3:0] h1, h2, h3, h4, h5, h6;
                            t0  = (kd == `PCIE_OS_TS0);
                            pm  = t0 ? 8'hAA : 8'hFF;     // TS0: only the odd bits carry information
                            aok = ((pa & pm) == 8'd0);
                            bok = bid && (((pb ^ rx_data) & pm) == 8'd0);
                            y1 = aok ? a1 : b1;  y2 = aok ? a2 : b2;  y3 = aok ? a3 : b3;
                            y4 = aok ? a4 : b4;  y5 = aok ? a5 : b5;  y6 = aok ? a6 : b6;
                            h1 = odd4(y1); h2 = odd4(y2); h3 = odd4(y3);
                            h4 = odd4(y4); h5 = odd4(y5); h6 = odd4(y6);
                            p01 = !h1[1];  up = h1[3];
                            os_valid     <= 1'b1;
                            os_kind      <= kd;
                            os_ok        <= aok || bok;
                            os_n_fts     <= 8'd0;
                            os_ts_eq     <= 1'b0;
                            if (t0) begin
                                // TS0 (Table 4-29) to the 128b/130b TS1 layout of symbols 6-9;
                                // Tx Preset Fh when the TS0 carries a cursor instead
                                os_link <= 8'd0; os_link_pad <= 1'b0; os_lane <= 8'd0; os_lane_pad <= 1'b0;
                                os_rate_id <= 8'd0; os_train_ctl <= 8'd0;
                                os_sym6 <= {up, (p01 || up) ? h5 : 4'hF, h1[2], h1[1:0]};
                                os_sym7 <= p01 ? {2'b00, h3[1:0], h2} : {4'b0000, h2};
                                os_sym8 <= p01 ? {2'b00, h4, h3[3:2]} : up ? 8'd0 : {2'b00, h6[1:0], h5};
                                os_sym9 <= p01 ? 8'd0 : {3'b000, h4[0], h3};
                            end else begin
                                // TS1/TS2 (Table 4-28): Symbols 1-2 as Link / Lane numbers, and
                                // Symbols 1-4 as Equalization Bytes 0-3 in the 128b/130b layout
                                os_link      <= y1;
                                os_link_pad  <= (y1 == `PCIE_OS128_PAD);
                                os_lane      <= y2;
                                os_lane_pad  <= (y2 == `PCIE_OS128_PAD);
                                os_rate_id   <= y5;
                                os_train_ctl <= y6;
                                os_sym6      <= y1;
                                os_sym7      <= {4'b0000, y3[3:0]};
                                os_sym8      <= {2'b00, y2[5:0]};
                                os_sym9      <= {1'b0, y3[7], 1'b0, y4[4:0]};
                            end
                            in_os <= 1'b0;
                        end
                    end else begin
                        case (idx)
                        5'd1: begin c1 <= rx_data; p1 <= (rx_data == `PCIE_OS128_PAD); end
                        5'd2: begin c2 <= rx_data; p2 <= (rx_data == `PCIE_OS128_PAD); end
                        5'd3: c3 <= rx_data;
                        5'd4: c4 <= rx_data;
                        5'd5: c5 <= rx_data;
                        5'd6: c6 <= rx_data;
                        5'd7: c7 <= rx_data;
                        5'd8: c8 <= rx_data;
                        5'd9: c9 <= rx_data;
                        default: ;
                        endcase
                        // TS1: identifiers from symbol 10; TS2: from symbol 7
                        // (symbol 7 with bit 7 set: a 128b/130b EQ TS2)
                        if (((kd == `PCIE_OS_TS1) ? (idx >= 5'd10) : (idx >= 5'd7)) &&
                            rx_data != id && !(kd == `PCIE_OS_TS2 && idx == 5'd7 && rx_data[7]))
                            good <= 1'b0;
                        if (idx == 5'd15) begin
                            emit(kd, good && rx_data == id &&
                                     (kd == `PCIE_OS_TS2 || ^{c6, c7, c8, c9} == 1'b0));
                            in_os <= 1'b0;
                        end
                    end
                    `PCIE_OS_SKP: begin
                        if (!skp_end_seen) begin
                            if (rx_data == `PCIE_OS128_SKPEND || rx_data == `PCIE_OS128_SKPCTL) begin
                                skp_end_seen <= 1'b1;
                                end_idx <= idx;
                                os_skp_ctl <= (rx_data == `PCIE_OS128_SKPCTL);
                                // SKP_END must come at 4*N, N = 1..5
                                if (idx[1:0] != 2'b00) good <= 1'b0;
                            end else if (rx_data != skp128 || idx == 5'd20) begin
                                in_os <= 1'b0; os_bad <= 1'b1;
                            end
                        end else begin
                            if (idx == end_idx + 5'd1) os_skp_tail[23:16] <= rx_data;
                            if (idx == end_idx + 5'd2) os_skp_tail[15:8]  <= rx_data;
                            if (idx == end_idx + 5'd3) begin
                                os_skp_tail[7:0] <= rx_data;
                                emit(`PCIE_OS_SKP, good);
                                in_os <= 1'b0;
                            end
                        end
                    end
                    default: begin                          // EIOS / EIEOS / FTS / SDS
                        case (kd)
                        `PCIE_OS_EIOS:  if (rx_data != `PCIE_OS128_EIOS) good <= 1'b0;
                        `PCIE_OS_EIEOS: if (rx_data != eieos_byte(rate, idx)) good <= 1'b0;
                        `PCIE_OS_SDS:   if (rx_data != ((rate >= `PCIE_RATE_32G) ? 8'h87 : 8'h55)) good <= 1'b0;
                        default: ;                          // FTS: content not checked
                        endcase
                        if (idx == 5'd15) begin
                            case (kd)
                            `PCIE_OS_EIOS:  emit(kd, good && rx_data == `PCIE_OS128_EIOS);
                            `PCIE_OS_EIEOS: emit(kd, good && rx_data == eieos_byte(rate, idx));
                            `PCIE_OS_SDS:   emit(kd, good && rx_data == ((rate >= `PCIE_RATE_32G) ? 8'h87 : 8'h55));
                            default:        emit(kd, good);
                            endcase
                            in_os <= 1'b0;
                        end
                    end
                    endcase
                end
            end
        end
    end

endmodule
`default_nettype wire
