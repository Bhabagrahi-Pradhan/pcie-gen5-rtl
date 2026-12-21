// =============================================================================
// pcie_pl_os_tx.v - Physical Layer ordered set generator, one lane
//
//   start + kind + fields ─► [ latch ] ─► one symbol per clock ─► tx_* (lane)
//
// What it does (spec 4.2.4.1, 4.2.4.4 to 4.2.4.7, 4.2.7, Tables 4-6 to 4-23)
//   * builds TS1, TS2, EIOS, EIEOS, SKP, FTS and SDS for the data rate given
//     with start:
//       2.5 / 5.0 GT/s (8b/10b):  symbols with datak
//         TS1/TS2  COM, link, lane, N_FTS, rate id, training control, 10 x ID
//                  (an EQ TS1/TS2 carries eq_sym6 in symbol 6 when ts_eq = 1)
//         EIOS     COM IDL IDL IDL
//         EIEOS    COM, 14 x EIE, D10.2   (5.0 GT/s only)
//         SKP      COM SKP SKP SKP
//         FTS      COM FTS FTS FTS
//       8.0 GT/s and up (128b/130b): 16-byte ordered set blocks, sync header
//       01b and block_start on byte 0
//         TS1      1Eh, link, lane, N_FTS, rate id, training control,
//                  symbols 6-9 from eq_sym6..9 with the even parity bit in
//                  symbol 9 bit 7 (Table 4-6), 4Ah x 6
//         TS2      2Dh, ..., symbol 6 from eq_sym6, 45h x 9 (a 128b/130b EQ
//                  TS2, ts_eq = 1, has eq_sym7 in symbol 7)
//         EIOS     66h x 16
//         EIEOS    00h / FFh in runs of 8 / 16 / 32 bits for 8 / 16 / 32 GT/s
//         SKP      12 x AAh (99h at 32 GT/s), E1h, then the Lane's LFSR
//                  (Table 4-22; bit 7 of byte 13 = data parity after a Data
//                  Block, else ~LFSR[22]). skp_lfsr and skp_data_parity are
//                  read live when bytes 13-15 are built.
//         Control SKP (skp_ctl = 1, Table 4-23): SKP_END_CTL 78h, then
//                  {3 x data parity, Margin CRC = 0}, 00h, 00h (no Lane
//                  Margining payload)
//         FTS      Table 4-17
//         SDS      E1h, 15 x 55h (87h at 32 GT/s)
//   * link / lane numbers are PAD (K23.7, or F7h at 128b/130b) when
//     link_pad / lane_pad are set.
//   * start is taken when can_start = 1 (idle, or the last symbol of the
//     current ordered set is being produced), so a start held high sends
//     ordered sets back to back. busy while sending; done pulses with the
//     last symbol on tx_*.
//
//       64.0 GT/s (1b/1b, Gen6 step G12, spec 6.1 Tables 4-28, 4-33,
//       4-38, 4-43, 4-54, 4-55): blocks without a sync header (block_start
//       and tx_sync_hdr 01b still mark byte 0 for the scrambler)
//         TS1/TS2  1Bh / 39h, link, lane, EQ byte 2 (eq_sym8), EQ byte 3
//                  (eq_sym9), rate id, training control, even byte parity
//                  of symbols 0-6; symbols 8-15 repeat 0-7
//         EIOS     0Fh / F0h alternating
//         EIEOS    8 x 00h, 8 x FFh
//         SDS      the SDS Ordered Set sequence: two blocks of
//                  B1h C6h C6h C6h x 4 (32 symbols, block_start on 0 and 16)
//         SKP      always the 40-symbol Control SKP: 24 SKP symbols
//                  (F0h 0Fh ...), SKP_END FFh F0h 00h F0h x 2, 8-byte PHY
//                  Payload with Payload Type 0 (Margin, no margining) and
//                  Port / Retimer 1 / Retimer 2 Parity = data parity, each
//                  four times (bits 1-3, 21-23, 41-43, 61-63)
//
// DC Balance symbols (TS symbols 14-15 at 128b/130b) are not used: the
// identifier is always sent, which the spec allows. Scrambling is applied
// later (pcie_pl_scr*); ordered sets are not scrambled except where the spec
// says so, which the scrambler handles.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_os_tx (
    input  wire        clk,
    input  wire        rst,

    // ---- request ----
    input  wire        start,
    input  wire [2:0]  kind,              // `PCIE_OS_*
    input  wire [2:0]  rate,              // `PCIE_RATE_*
    input  wire [7:0]  link_num,
    input  wire        link_pad,
    input  wire [7:0]  lane_num,
    input  wire        lane_pad,
    input  wire [7:0]  n_fts,
    input  wire [7:0]  rate_id,           // TS symbol 4
    input  wire [7:0]  train_ctl,         // TS symbol 5
    input  wire        ts_eq,             // EQ TS: 8b/10b symbol 6 = eq_sym6; 128b/130b TS2 symbol 7 = eq_sym7
    input  wire [7:0]  eq_sym6,
    input  wire [7:0]  eq_sym7,           // 128b/130b TS1 (and EQ TS2)
    input  wire [7:0]  eq_sym8,
    input  wire [6:0]  eq_sym9,
    // 1b/1b TS1/TS2 Symbols 1-4 (Table 4-28): 0 Link / Lane numbers (Configuration, Hot Reset),
    // 1 Link number + Equalization Bytes 1-3 (Recovery.RcvrCfg), 2 Equalization Bytes 0-3 (Recovery)
    input  wire [1:0]  ts1b_form,
    input  wire [22:0] skp_lfsr,          // Lane LFSR for the 128b/130b SKP
    input  wire        skp_after_data,    // previous block was a Data Block
    input  wire        skp_data_parity,
    input  wire        skp_ctl,           // 128b/130b: Control SKP (Table 4-23)
    output wire        busy,
    output wire        can_start,
    output reg         done,              // pulse with the last symbol

    // ---- one lane ----
    output reg  [7:0]  tx_data,
    output reg         tx_datak,
    output reg         tx_valid,
    output reg         tx_block_start,
    output reg  [1:0]  tx_sync_hdr
);

    // latched request
    reg        act;
    reg [5:0]  idx;
    reg [5:0]  last_idx;
    reg [2:0]  k;
    reg [2:0]  r;
    reg [7:0]  s1, s2, s3, s4, s5, s6, s7, s8;
    reg [6:0]  s9;
    reg        l_pad, n_pad, eq;
    reg [1:0]  fm;
    reg        after_data, ctl;

    wire b128 = (r >= `PCIE_RATE_8G);
    wire pam4 = (r == `PCIE_RATE_64G);
    assign busy = act;
    assign can_start = !act || (idx == last_idx);

    // even parity of TS1 symbols 6, 7, 8 and symbol 9 bits 6:0 (Table 4-6)
    wire par = ^{s6, s7, s8, s9};

    // 1b/1b TS1/TS2 symbol i (0-7) of a half (Table 4-28). The EQ fields come in the
    // 128b/130b layout (eq_sym6-9) and are placed as Equalization Bytes 0-3:
    //   Byte 0 = symbol 6 {Use Preset, Tx Preset, Reset EIEOS, EC}
    //   Byte 1 = {Retimer EQ Extend 0, Precoding 0, cursor}         (symbol 8)
    //   Byte 2 = {Reject, C-2 000b, pre-cursor[3:0]}                 (symbol 9 bit 6, symbol 7)
    //   Byte 3 = {000b, post-cursor[4:0]}                            (symbol 9)
    function [7:0] ts1b;
        input [2:0] i;
        input [2:0] kk;
        input [1:0] f;
        input [7:0] a1, a2, a5, a6, e6, e7, e8;
        input [6:0] e9;
        input       lp, np;
        reg   [7:0] t0, t1, t2, t3, t4;
        reg         t1q;
        begin
            t1q = (kk == `PCIE_OS_TS1) && (f != 2'd0);
            t0 = (kk == `PCIE_OS_TS1) ? `PCIE_OS1B_TS1 : `PCIE_OS1B_TS2;
            t1 = (f == 2'd2) ? e6 : lp ? `PCIE_OS128_PAD : a1;
            t2 = (f != 2'd0) ? {2'b00, e8[5:0]} : np ? `PCIE_OS128_PAD : a2;
            t3 = t1q ? {e9[6], 3'b000, e7[3:0]} : 8'h00;
            t4 = t1q ? {3'b000, e9[4:0]} : 8'h00;
            case (i)
            3'd0: ts1b = t0;  3'd1: ts1b = t1;  3'd2: ts1b = t2;  3'd3: ts1b = t3;
            3'd4: ts1b = t4;  3'd5: ts1b = a5;  3'd6: ts1b = a6;
            default: ts1b = t0 ^ t1 ^ t2 ^ t3 ^ t4 ^ a5 ^ a6;
            endcase
        end
    endfunction

    // 1b/1b TS0 symbol i (0-7) of a half (Table 4-29). Only bits 7, 5, 3, 1 carry
    // information (n[3:0]); the scrambler makes each even bit equal to the odd bit
    // above it after scrambling (half scrambling, NRZ levels 0 / 3).
    function [7:0] dup;
        input [3:0] n;
        dup = {n[3], n[3], n[2], n[2], n[1], n[1], n[0], n[0]};
    endfunction
    function [7:0] ts0b;
        input [2:0] i;
        input [7:0] e6, e7, e8;
        input [6:0] e9;
        reg   [3:0] n1, n2, n3, n4, n5, n6;
        reg   [7:0] t1, t2, t3, t4, t5, t6;
        reg         p01, up;
        begin
            p01 = !e6[1];                           // EC 00b / 01b: Phases 0 and 1
            up  = e6[7];
            n1  = {e6[7], e6[2], e6[1], e6[0]};     // Use Preset, Reset EIEOS, EC
            n2  = e7[3:0];                          // FS[3:0] / pre-cursor
            n3  = p01 ? {e8[1:0], e7[5:4]} : e9[3:0];          // LF[1:0] FS[5:4] / post[3:0]
            n4  = p01 ? e8[5:2] : {3'b000, e9[4]};             // LF[5:2] / {C-2, post[4]}
            n5  = (p01 || up) ? e6[6:3] : e8[3:0];             // Tx Preset / cursor[3:0]
            n6  = {2'b00, (p01 || up) ? 2'b00 : e8[5:4]};      // Retimer EQ Extend 0, cursor[5:4]
            t1 = dup(n1); t2 = dup(n2); t3 = dup(n3); t4 = dup(n4); t5 = dup(n5); t6 = dup(n6);
            case (i)
            3'd0: ts0b = `PCIE_OS1B_TS0;
            3'd1: ts0b = t1;  3'd2: ts0b = t2;  3'd3: ts0b = t3;
            3'd4: ts0b = t4;  3'd5: ts0b = t5;  3'd6: ts0b = t6;
            default: ts0b = `PCIE_OS1B_TS0 ^ t1 ^ t2 ^ t3 ^ t4 ^ t5 ^ t6;
            endcase
        end
    endfunction

    // 1b/1b Control SKP PHY Payload: Margin type, the three parity bits x 4
    wire [63:0] skp1b_pl = skp_data_parity ? 64'hE0000E0000E0000E : 64'd0;

    // ---- symbol at position idx ----
    reg [7:0] sym;
    reg       symk;
    always @* begin
        sym  = 8'h00;
        symk = 1'b0;
        if (pam4) begin
            // ---------------- 1b/1b (64.0 GT/s) ----------------
            case (k)
            `PCIE_OS_TS1, `PCIE_OS_TS2:
                sym = ts1b(idx[2:0], k, fm, s1, s2, s4, s5, s6, s7, s8, s9, l_pad, n_pad);
            `PCIE_OS_TS0:   sym = ts0b(idx[2:0], s6, s7, s8, s9);
            `PCIE_OS_EIOS:  sym = idx[0] ? 8'hF0 : `PCIE_OS1B_EIOS0;
            `PCIE_OS_EIEOS: sym = idx[3] ? 8'hFF : 8'h00;
            `PCIE_OS_SDS:   sym = (idx[1:0] == 2'd0) ? `PCIE_OS1B_SDS : `PCIE_OS1B_SDSB;
            default: begin                      // SKP (Control, 40 symbols)
                if (idx < 6'd24)      sym = idx[0] ? 8'h0F : `PCIE_OS1B_SKP0;
                else if (idx < 6'd32) sym = (idx[1:0] == 2'd0) ? 8'hFF :
                                            (idx[1:0] == 2'd2) ? 8'h00 : 8'hF0;
                else                  sym = skp1b_pl[8 * idx[2:0] +: 8];
            end
            endcase
        end else if (!b128) begin
            // ---------------- 8b/10b ----------------
            case (k)
            `PCIE_OS_TS1, `PCIE_OS_TS2: begin
                case (idx)
                4'd0:    begin sym = `PCIE_K_COM; symk = 1'b1; end
                4'd1:    begin sym = l_pad ? `PCIE_K_PAD : s1; symk = l_pad; end
                4'd2:    begin sym = n_pad ? `PCIE_K_PAD : s2; symk = n_pad; end
                4'd3:    sym = s3;
                4'd4:    sym = s4;
                4'd5:    sym = s5;
                4'd6:    sym = eq ? s6 : ((k == `PCIE_OS_TS1) ? `PCIE_D_TS1 : `PCIE_D_TS2);
                default: sym = (k == `PCIE_OS_TS1) ? `PCIE_D_TS1 : `PCIE_D_TS2;
                endcase
            end
            `PCIE_OS_EIOS: begin
                symk = 1'b1;
                sym  = (idx == 4'd0) ? `PCIE_K_COM : `PCIE_K_IDL;
            end
            `PCIE_OS_EIEOS: begin
                symk = (idx != 4'd15);
                sym  = (idx == 4'd0)  ? `PCIE_K_COM :
                       (idx == 4'd15) ? `PCIE_D_TS1 : `PCIE_K_EIE;
            end
            `PCIE_OS_FTS: begin
                symk = 1'b1;
                sym  = (idx == 4'd0) ? `PCIE_K_COM : `PCIE_K_FTS;
            end
            default: begin              // SKP (SDS does not exist at 8b/10b)
                symk = 1'b1;
                sym  = (idx == 4'd0) ? `PCIE_K_COM : `PCIE_K_SKP;
            end
            endcase
        end else begin
            // ---------------- 128b/130b ----------------
            case (k)
            `PCIE_OS_TS1, `PCIE_OS_TS2: begin
                case (idx)
                4'd0:    sym = (k == `PCIE_OS_TS1) ? `PCIE_OS128_TS1 : `PCIE_OS128_TS2;
                4'd1:    sym = l_pad ? `PCIE_OS128_PAD : s1;
                4'd2:    sym = n_pad ? `PCIE_OS128_PAD : s2;
                4'd3:    sym = s3;
                4'd4:    sym = s4;
                4'd5:    sym = s5;
                4'd6:    sym = s6;
                4'd7:    sym = (k == `PCIE_OS_TS1 || eq) ? s7 : `PCIE_D_TS2;   // 128b/130b EQ TS2: preset
                4'd8:    sym = (k == `PCIE_OS_TS1) ? s8 : `PCIE_D_TS2;
                4'd9:    sym = (k == `PCIE_OS_TS1) ? {par, s9} : `PCIE_D_TS2;
                default: sym = (k == `PCIE_OS_TS1) ? `PCIE_D_TS1 : `PCIE_D_TS2;
                endcase
            end
            `PCIE_OS_EIOS: sym = `PCIE_OS128_EIOS;
            `PCIE_OS_EIEOS: begin
                case (r)
                `PCIE_RATE_8G:  sym = idx[0] ? 8'hFF : 8'h00;   // 8 bits each
                `PCIE_RATE_16G: sym = idx[1] ? 8'hFF : 8'h00;   // 16 bits each
                default:        sym = idx[2] ? 8'hFF : 8'h00;   // 32 bits each
                endcase
            end
            `PCIE_OS_SKP: begin
                case (idx)
                // the LFSR and the parity are read live: a SKP does not
                // advance the LFSR, and the last Data Block byte has left
                // the scrambler long before symbol 13 is built
                4'd12:   sym = ctl ? `PCIE_OS128_SKPCTL : `PCIE_OS128_SKPEND;
                4'd13:   sym = ctl ? {skp_data_parity, skp_data_parity, skp_data_parity, 5'd0} :
                               {after_data ? skp_data_parity : ~skp_lfsr[22], skp_lfsr[22:16]};
                4'd14:   sym = ctl ? 8'h00 : skp_lfsr[15:8];
                4'd15:   sym = ctl ? 8'h00 : skp_lfsr[7:0];
                default: sym = (r >= `PCIE_RATE_32G) ? `PCIE_OS128_SKP32 : `PCIE_OS128_SKP;
                endcase
            end
            `PCIE_OS_FTS: begin
                case (idx)
                4'd0:  sym = 8'h55;  4'd1:  sym = 8'h47;  4'd2:  sym = 8'h4E;  4'd3:  sym = 8'hC7;
                4'd4:  sym = 8'hCC;  4'd5:  sym = 8'hC6;  4'd6:  sym = 8'hC9;  4'd7:  sym = 8'h25;
                4'd8:  sym = 8'h6E;  4'd9:  sym = 8'hEC;  4'd10: sym = 8'h88;  4'd11: sym = 8'h7F;
                4'd12: sym = 8'h80;  4'd13: sym = 8'h8D;  4'd14: sym = 8'h8B;  default: sym = 8'h8E;
                endcase
            end
            default: begin              // SDS
                sym = (idx == 4'd0) ? `PCIE_OS128_SDS :
                      (r >= `PCIE_RATE_32G) ? 8'h87 : 8'h55;
            end
            endcase
        end
    end

    // number of symbols - 1
    function [5:0] os_last;
        input [2:0] kd;
        input       big;
        input       p4;
        begin
            if (p4 && kd == `PCIE_OS_SKP)                    os_last = 6'd39;
            else if (p4 && kd == `PCIE_OS_SDS)               os_last = 6'd31;
            else if (big)                                    os_last = 6'd15;
            else if (kd == `PCIE_OS_TS1 || kd == `PCIE_OS_TS2 ||
                     kd == `PCIE_OS_EIEOS)                    os_last = 6'd15;
            else                                             os_last = 6'd3;
        end
    endfunction

    // byte 0 of a block: 0, and 16 for the second SDS of the 1b/1b sequence
    wire blk0 = (idx == 6'd0) || (pam4 && k == `PCIE_OS_SDS && idx == 6'd16);

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            act <= 1'b0;
            idx <= 6'd0;
            tx_valid <= 1'b0;
            tx_data <= 8'd0;
            tx_datak <= 1'b0;
            tx_block_start <= 1'b0;
            tx_sync_hdr <= 2'b00;
            k <= 3'd0; r <= 3'd0; last_idx <= 6'd0;
            s1 <= 8'd0; s2 <= 8'd0; s3 <= 8'd0; s4 <= 8'd0; s5 <= 8'd0;
            s6 <= 8'd0; s7 <= 8'd0; s8 <= 8'd0; s9 <= 7'd0;
            l_pad <= 1'b0; n_pad <= 1'b0; eq <= 1'b0; fm <= 2'd0;
            after_data <= 1'b0; ctl <= 1'b0;
        end else begin
            // output register: one symbol per clock
            tx_valid       <= act;
            tx_data        <= sym;
            tx_datak       <= symk;
            tx_block_start <= act && b128 && blk0;
            tx_sync_hdr    <= (act && b128 && blk0) ? `PCIE_SH_OS : 2'b00;
            if (act) begin
                if (idx == last_idx) begin
                    act  <= 1'b0;
                    done <= 1'b1;
                end
                idx <= idx + 6'd1;
            end
            if (start && can_start) begin
                act <= 1'b1;
                idx <= 6'd0;
                k   <= kind;
                r   <= rate;
                last_idx <= os_last(kind, rate >= `PCIE_RATE_8G, rate == `PCIE_RATE_64G);
                s1 <= link_num; s2 <= lane_num; s3 <= n_fts; s4 <= rate_id; s5 <= train_ctl;
                s6 <= eq_sym6;  s7 <= eq_sym7;  s8 <= eq_sym8;  s9 <= eq_sym9;
                l_pad <= link_pad; n_pad <= lane_pad; eq <= ts_eq; fm <= ts1b_form;
                after_data <= skp_after_data; ctl <= skp_ctl;
            end
        end
    end

endmodule
`default_nettype wire
