// =============================================================================
// pcie_pl_scr8b.v - Physical Layer 8b/10b scrambler / descrambler, one lane
//
//   in_* (symbol + datak) ─► [ XOR with LFSR ] ─► [ reg ] ─► out_*
//                                  │
//                           16-bit LFSR, 8 shifts per symbol
//
// What it does (spec 4.2.1.3, Appendix C.1), 2.5 and 5.0 GT/s
//   * G(X) = X^16 + X^5 + X^4 + X^3 + 1, seed FFFFh. Data bit i is XORed with
//     LFSR bit 15-i, then the LFSR advances eight serial shifts.
//   * COM (K28.5) initializes the LFSR after it passes.
//   * SKP (K28.0) does not advance the LFSR.
//   * K symbols are never scrambled.
//   * D symbols inside an ordered set are not scrambled (they still advance
//     the LFSR). Only TS1, TS2 and EIEOS carry D symbols, and all three are
//     16 symbols long with symbol 1 being a D symbol, PAD (K23.7) or EIE
//     (K28.7). So after a COM, if symbol 1 is one of those, symbols 1-15 are
//     not scrambled; SKP, FTS and EIOS carry only K symbols after the COM.
//   * scr_dis = 1 sends every symbol unscrambled (Disable Scrambling from
//     Configuration, and later Compliance / Loopback); the LFSR keeps running.
//   * Scrambling and descrambling are the same operation: one module serves
//     TX and RX. SCRAMBLE_EN = 0 makes it a one-clock pass-through (used to
//     talk to a link partner that does not scramble).
//
// One clock of latency on every output.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_pl_scr8b #(
    parameter SCRAMBLE_EN = 1
) (
    input  wire        clk,
    input  wire        rst,

    input  wire        scr_dis,           // send unscrambled, LFSR still runs

    // ---- symbol in ----
    input  wire        in_valid,
    input  wire [7:0]  in_data,
    input  wire        in_datak,

    // ---- symbol out ----
    output reg         out_valid,
    output reg  [7:0]  out_data,
    output reg         out_datak,

    output wire [15:0] lfsr               // current LFSR value (debug / test)
);

    // ---------------------------------------------------------------------
    // LFSR advanced eight serial shifts (Appendix C.1 bit_out[] equations)
    // ---------------------------------------------------------------------
    function [15:0] adv8;
        input [15:0] b;
        begin
            adv8[0]  = b[8];
            adv8[1]  = b[9];
            adv8[2]  = b[10];
            adv8[3]  = b[11] ^ b[8];
            adv8[4]  = b[12] ^ b[9]  ^ b[8];
            adv8[5]  = b[13] ^ b[10] ^ b[9]  ^ b[8];
            adv8[6]  = b[14] ^ b[11] ^ b[10] ^ b[9];
            adv8[7]  = b[15] ^ b[12] ^ b[11] ^ b[10];
            adv8[8]  = b[0]  ^ b[13] ^ b[12] ^ b[11];
            adv8[9]  = b[1]  ^ b[14] ^ b[13] ^ b[12];
            adv8[10] = b[2]  ^ b[15] ^ b[14] ^ b[13];
            adv8[11] = b[3]  ^ b[15] ^ b[14];
            adv8[12] = b[4]  ^ b[15];
            adv8[13] = b[5];
            adv8[14] = b[6];
            adv8[15] = b[7];
        end
    endfunction

    reg  [15:0] lfsr_q;
    reg  [3:0]  os_left;                  // D symbols of a TS / EIEOS still to come
    reg         os_sym1;                  // this symbol is symbol 1 of an ordered set

    wire is_com = in_datak && (in_data == `PCIE_K_COM);
    wire is_skp = in_datak && (in_data == `PCIE_K_SKP);

    // symbol 1 of an ordered set decides whether D symbols follow
    wire sym1_has_d = !in_datak || (in_data == `PCIE_K_PAD) ||
                      (in_data == `PCIE_K_EIE);
    wire in_os_d    = os_sym1 ? sym1_has_d : (os_left != 4'd0);

    wire scramble   = (SCRAMBLE_EN != 0) && !scr_dis && !in_datak && !in_os_d;
    wire [7:0] mask = {lfsr_q[8],  lfsr_q[9],  lfsr_q[10], lfsr_q[11],
                       lfsr_q[12], lfsr_q[13], lfsr_q[14], lfsr_q[15]};

    assign lfsr = lfsr_q;

    always @(posedge clk) begin
        if (rst) begin
            lfsr_q    <= 16'hFFFF;
            os_left   <= 4'd0;
            os_sym1   <= 1'b0;
            out_valid <= 1'b0;
            out_data  <= 8'h00;
            out_datak <= 1'b0;
        end else begin
            out_valid <= in_valid;
            if (in_valid) begin
                out_data  <= scramble ? (in_data ^ mask) : in_data;
                out_datak <= in_datak;

                // LFSR
                if (is_com)
                    lfsr_q <= 16'hFFFF;
                else if (!is_skp)
                    lfsr_q <= adv8(lfsr_q);

                // ordered set tracking
                if (is_com) begin
                    os_sym1 <= 1'b1;
                    os_left <= 4'd0;
                end else if (os_sym1) begin
                    os_sym1 <= 1'b0;
                    os_left <= sym1_has_d ? 4'd14 : 4'd0;   // symbols 2-15
                end else if (os_left != 4'd0) begin
                    os_left <= os_left - 4'd1;
                end
            end
        end
    end

endmodule

`default_nettype wire
