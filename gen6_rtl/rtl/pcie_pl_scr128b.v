// =============================================================================
// pcie_pl_scr128b.v - Physical Layer 128b/130b scrambler / descrambler, one lane
//
//   in_* (byte, block_start, sync_hdr) ─► [ XOR with LFSR ] ─► [ reg ] ─► out_*
//                                               │
//                                 23-bit LFSR, seed by Lane number
//
// What it does (spec 4.2.2.4, Appendix C.2), 8.0 GT/s and above
//   * G(X) = X^23 + X^21 + X^16 + X^8 + X^5 + X^2 + 1, one LFSR per Lane,
//     advanced 8 bits per byte (Appendix C.2 calc_next_lfsr / scramble_data).
//   * Seed from the Lane number modulo 8 (lane_seed): 1DBFBCh, 0607BBh,
//     1EC760h, 18C0DBh, 010F12h, 19CFC9h, 0277CEh, 1BB807h. The LTSSM holds
//     lane_seed at the Lane number of the first Configuration.Idle while
//     LinkUp = 1.
//   * The Sync Header is not scrambled and does not advance the LFSR (it is
//     carried beside the bytes on in_sync_hdr with in_block_start).
//   * Data Block (sync header 10b): all 16 bytes scrambled, LFSR advances.
//   * Ordered Set Block (sync header 01b), by symbol 0:
//       TS1 / TS2   symbol 0 not scrambled, symbols 1-15 scrambled (DC
//                   Balance symbols are not used by this design, so 14-15
//                   are scrambled), LFSR advances
//       EIEOS       not scrambled; the LFSR is set to the seed after its
//                   last symbol (symbol 15)
//       SKP         not scrambled, LFSR does not advance (any length, until
//                   the next block_start); 8.0/16.0 GT/s AAh, 32.0 GT/s 99h
//       FTS, SDS, EIOS and any other set
//                   not scrambled, LFSR advances
//   * Bytes before the first block_start pass through and do not advance.
//   * lfsr_init = 1 sets the LFSR to the seed (e.g. on the switch to
//     128b/130b); rst does the same.
//   * Scrambling and descrambling are the same operation: one module serves
//     TX and RX. The receiver classifies a block by its symbol 0, which is
//     never scrambled. SCRAMBLE_EN = 0 makes it a one-clock pass-through.
//   * lfsr is the current LFSR value, which the TX side puts into the SKP
//     Ordered Set (pcie_pl_os_tx skp_lfsr, Table 4-22).
//   * 64.0 GT/s (pam4 = 1, Gen6 step G12, spec 6.1 4.2.3.1.2, 4.2.3.1.3):
//     same LFSR and block rules (a 1b/1b block carries its kind on
//     in_sync_hdr like a 128b/130b one, see pcie_pl_rx1b / pcie_pl_os_tx).
//     TS1 / TS2 are 1Bh / 39h; their symbols 0 and 8 are not scrambled.
//     A SKP starts with F0h (any length, no LFSR advance).
//     Gray coding (P1 = G1, P0 = G1 ^ G0 on each aligned bit pair) of
//     every scrambled byte: the TX side (RX = 0) flags those bytes on
//     out_gray and the caller codes them after taking the Data Parity;
//     the RX side (RX = 1) decodes them before descrambling. The code is
//     its own inverse. Precoding is not implemented.
//
// One clock of latency on every output.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_scr128b #(
    parameter SCRAMBLE_EN = 1,
    parameter RX          = 0         // 1: descrambler (Gray decode before the XOR at 64.0 GT/s)
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        pam4,              // 64.0 GT/s, 1b/1b

    input  wire [2:0]  lane_seed,         // Lane number modulo 8
    input  wire        lfsr_init,         // set the LFSR to the seed

    // ---- byte in ----
    input  wire        in_valid,
    input  wire [7:0]  in_data,
    input  wire        in_block_start,    // byte 0 of a block
    input  wire [1:0]  in_sync_hdr,       // valid with in_block_start

    // ---- byte out ----
    output reg         out_valid,
    output reg  [7:0]  out_data,
    output reg         out_block_start,
    output reg  [1:0]  out_sync_hdr,
    output reg         out_gray,          // TX, 64.0 GT/s: byte was scrambled, Gray code it

    output wire [22:0] lfsr               // current LFSR value
);

    // block kinds
    localparam M_NONE  = 3'd0;            // nothing seen yet: pass through
    localparam M_DATA  = 3'd1;
    localparam M_TS    = 3'd2;
    localparam M_EIEOS = 3'd3;
    localparam M_SKP   = 3'd4;
    localparam M_OS    = 3'd5;            // FTS / SDS / EIOS / other: bypass
    localparam M_TS0   = 3'd6;            // 64.0 GT/s TS0: like M_TS, half scrambled (NRZ)

    function [22:0] seed_of;
        input [2:0] l;
        begin
            case (l)
                3'd0: seed_of = 23'h1DBFBC;
                3'd1: seed_of = 23'h0607BB;
                3'd2: seed_of = 23'h1EC760;
                3'd3: seed_of = 23'h18C0DB;
                3'd4: seed_of = 23'h010F12;
                3'd5: seed_of = 23'h19CFC9;
                3'd6: seed_of = 23'h0277CE;
                default: seed_of = 23'h1BB807;
            endcase
        end
    endfunction

    // Appendix C.2 calc_next_lfsr
    function [22:0] adv8;
        input [22:0] l;
        begin
            adv8[22] = l[14] ^ l[16] ^ l[18] ^ l[20] ^ l[21] ^ l[22];
            adv8[21] = l[13] ^ l[15] ^ l[17] ^ l[19] ^ l[20] ^ l[21];
            adv8[20] = l[12] ^ l[19] ^ l[21];
            adv8[19] = l[11] ^ l[18] ^ l[20] ^ l[22];
            adv8[18] = l[10] ^ l[17] ^ l[19] ^ l[21];
            adv8[17] = l[9]  ^ l[16] ^ l[18] ^ l[20] ^ l[22];
            adv8[16] = l[8]  ^ l[15] ^ l[17] ^ l[19] ^ l[21] ^ l[22];
            adv8[15] = l[7]  ^ l[22];
            adv8[14] = l[6]  ^ l[21];
            adv8[13] = l[5]  ^ l[20] ^ l[22];
            adv8[12] = l[4]  ^ l[19] ^ l[21] ^ l[22];
            adv8[11] = l[3]  ^ l[18] ^ l[20] ^ l[21] ^ l[22];
            adv8[10] = l[2]  ^ l[17] ^ l[19] ^ l[20] ^ l[21] ^ l[22];
            adv8[9]  = l[1]  ^ l[16] ^ l[18] ^ l[19] ^ l[20] ^ l[21];
            adv8[8]  = l[0]  ^ l[15] ^ l[17] ^ l[18] ^ l[19] ^ l[20];
            adv8[7]  = l[17] ^ l[19] ^ l[20] ^ l[21];
            adv8[6]  = l[16] ^ l[18] ^ l[19] ^ l[20] ^ l[22];
            adv8[5]  = l[15] ^ l[17] ^ l[18] ^ l[19] ^ l[21] ^ l[22];
            adv8[4]  = l[17];
            adv8[3]  = l[16];
            adv8[2]  = l[15] ^ l[22];
            adv8[1]  = l[16] ^ l[18] ^ l[20] ^ l[22];
            adv8[0]  = l[15] ^ l[17] ^ l[19] ^ l[21] ^ l[22];
        end
    endfunction

    // Appendix C.2 scramble_data: the XOR mask for one byte
    function [7:0] mask_of;
        input [22:0] l;
        begin
            mask_of[7] = l[15] ^ l[17] ^ l[19] ^ l[21] ^ l[22];
            mask_of[6] = l[16] ^ l[18] ^ l[20] ^ l[22];
            mask_of[5] = l[17] ^ l[19] ^ l[21];
            mask_of[4] = l[18] ^ l[20] ^ l[22];
            mask_of[3] = l[19] ^ l[21];
            mask_of[2] = l[20] ^ l[22];
            mask_of[1] = l[21];
            mask_of[0] = l[22];
        end
    endfunction

    reg  [22:0] lfsr_q;
    reg  [2:0]  mode_q;
    reg  [3:0]  idx_q;                    // symbol index inside the block (saturates)

    // kind of the block that starts with this byte
    reg  [2:0]  start_mode;
    always @(*) begin
        if (in_sync_hdr == `PCIE_SH_DATA)
            start_mode = M_DATA;
        else if (in_sync_hdr != `PCIE_SH_OS)
            start_mode = M_NONE;          // illegal sync header: pass through
        else begin
            case (in_data)
                `PCIE_OS128_TS1,
                `PCIE_OS128_TS2:   start_mode = pam4 ? M_OS : M_TS;
                `PCIE_OS1B_TS1,
                `PCIE_OS1B_TS2:    start_mode = pam4 ? M_TS : M_OS;
                `PCIE_OS1B_TS0:    start_mode = pam4 ? M_TS0 : M_OS;
                `PCIE_OS1B_SKP0:   start_mode = pam4 ? M_SKP : M_OS;   // 1b/1b SKP (F0h 0Fh ...)
                `PCIE_OS128_EIEOS: start_mode = M_EIEOS;
                `PCIE_OS128_SKP,
                `PCIE_OS128_SKP32: start_mode = M_SKP;
                default:           start_mode = M_OS;
            endcase
        end
    end

    wire [2:0] cur_mode = in_block_start ? start_mode : mode_q;
    wire [3:0] cur_idx  = in_block_start ? 4'd0 : idx_q;

    wire scramble  = (SCRAMBLE_EN != 0) &&
                     ((cur_mode == M_DATA) ||
                      ((cur_mode == M_TS || cur_mode == M_TS0) && (cur_idx != 4'd0) &&
                       !(pam4 && cur_idx == 4'd8)));
    // TS0 (Table 4-29, 4.2.3.1.2): after scrambling, even bit 2i = odd bit 2i+1, no Gray code.
    // The receiver Gray-decodes and descrambles as usual and uses the odd bits only.
    wire half = (RX == 0) && (cur_mode == M_TS0) && scramble;
    function [7:0] nrz;
        input [7:0] x;
        nrz = {x[7], x[7], x[5], x[5], x[3], x[3], x[1], x[1]};
    endfunction
    // Gray code of one byte (its own inverse)
    function [7:0] gray;
        input [7:0] x;
        gray = x ^ {1'b0, x[7], 1'b0, x[5], 1'b0, x[3], 1'b0, x[1]};
    endfunction
    wire [7:0] in_g = (RX != 0 && pam4 && scramble) ? gray(in_data) : in_data;
    wire advance   = (cur_mode != M_NONE) && (cur_mode != M_SKP);
    wire eieos_end = (cur_mode == M_EIEOS) && (cur_idx == 4'd15);

    assign lfsr = lfsr_q;

    always @(posedge clk) begin
        if (rst) begin
            lfsr_q          <= seed_of(lane_seed);
            mode_q          <= M_NONE;
            idx_q           <= 4'd0;
            out_valid       <= 1'b0;
            out_data        <= 8'h00;
            out_block_start <= 1'b0;
            out_sync_hdr    <= 2'b00;
            out_gray        <= 1'b0;
        end else begin
            out_valid <= in_valid;
            if (in_valid) begin
                out_data        <= half ? nrz(in_data ^ mask_of(lfsr_q)) :
                                   scramble ? (in_g ^ mask_of(lfsr_q)) : in_data;
                out_gray        <= (RX == 0) && pam4 && scramble && !half;
                out_block_start <= in_block_start;
                out_sync_hdr    <= in_sync_hdr;
                mode_q          <= cur_mode;
                idx_q           <= (cur_idx == 4'd15) ? 4'd15 : cur_idx + 4'd1;
            end

            if (lfsr_init)
                lfsr_q <= seed_of(lane_seed);
            else if (in_valid) begin
                if (eieos_end)
                    lfsr_q <= seed_of(lane_seed);
                else if (advance)
                    lfsr_q <= adv8(lfsr_q);
            end
        end
    end

endmodule

`default_nettype wire
