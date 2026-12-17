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
    reg [3:0]  idx;
    reg [3:0]  last_idx;
    reg [2:0]  k;
    reg [2:0]  r;
    reg [7:0]  s1, s2, s3, s4, s5, s6, s7, s8;
    reg [6:0]  s9;
    reg        l_pad, n_pad, eq;
    reg        after_data, ctl;

    wire b128 = (r >= `PCIE_RATE_8G);
    assign busy = act;
    assign can_start = !act || (idx == last_idx);

    // even parity of TS1 symbols 6, 7, 8 and symbol 9 bits 6:0 (Table 4-6)
    wire par = ^{s6, s7, s8, s9};

    // ---- symbol at position idx ----
    reg [7:0] sym;
    reg       symk;
    always @* begin
        sym  = 8'h00;
        symk = 1'b0;
        if (!b128) begin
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
    function [3:0] os_last;
        input [2:0] kd;
        input       big;
        begin
            if (big)                                         os_last = 4'd15;
            else if (kd == `PCIE_OS_TS1 || kd == `PCIE_OS_TS2 ||
                     kd == `PCIE_OS_EIEOS)                    os_last = 4'd15;
            else                                             os_last = 4'd3;
        end
    endfunction

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            act <= 1'b0;
            idx <= 4'd0;
            tx_valid <= 1'b0;
            tx_data <= 8'd0;
            tx_datak <= 1'b0;
            tx_block_start <= 1'b0;
            tx_sync_hdr <= 2'b00;
            k <= 3'd0; r <= 3'd0; last_idx <= 4'd0;
            s1 <= 8'd0; s2 <= 8'd0; s3 <= 8'd0; s4 <= 8'd0; s5 <= 8'd0;
            s6 <= 8'd0; s7 <= 8'd0; s8 <= 8'd0; s9 <= 7'd0;
            l_pad <= 1'b0; n_pad <= 1'b0; eq <= 1'b0;
            after_data <= 1'b0; ctl <= 1'b0;
        end else begin
            // output register: one symbol per clock
            tx_valid       <= act;
            tx_data        <= sym;
            tx_datak       <= symk;
            tx_block_start <= act && b128 && (idx == 4'd0);
            tx_sync_hdr    <= (act && b128 && idx == 4'd0) ? `PCIE_SH_OS : 2'b00;
            if (act) begin
                if (idx == last_idx) begin
                    act  <= 1'b0;
                    done <= 1'b1;
                end
                idx <= idx + 4'd1;
            end
            if (start && can_start) begin
                act <= 1'b1;
                idx <= 4'd0;
                k   <= kind;
                r   <= rate;
                last_idx <= os_last(kind, rate >= `PCIE_RATE_8G);
                s1 <= link_num; s2 <= lane_num; s3 <= n_fts; s4 <= rate_id; s5 <= train_ctl;
                s6 <= eq_sym6;  s7 <= eq_sym7;  s8 <= eq_sym8;  s9 <= eq_sym9;
                l_pad <= link_pad; n_pad <= lane_pad; eq <= ts_eq;
                after_data <= skp_after_data; ctl <= skp_ctl;
            end
        end
    end

endmodule
`default_nettype wire
