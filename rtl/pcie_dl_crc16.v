// =============================================================================
// pcie_dl_crc16.v - Data Link Layer DLLP CRC generator / checker (16-bit CRC)
//
//   4 DLLP bytes ─► [ CRC ] ─► crc_field
//
// What it does (spec 3.5.2, Figure 3-13, Table 3-5)
//   * polynomial 100Bh, seed FFFFh
//   * bytes are taken in order, each byte from bit 0 to bit 7, over all DLLP
//     bits including Reserved fields
//   * the result is complemented and each result byte is bit-reversed into
//     the CRC field (result bit 0 -> field bit 7, bit 8 -> field bit 15)
//
// Interface
//   dllp       the four DLLP bytes before the CRC, byte 0 (DLLP Type) in [31:24]
//   crc_field  the 16-bit CRC field as transmitted: [15:8] is byte 4 of the
//              DLLP, [7:0] is byte 5
//   A DLLP is always 4 bytes + CRC, so this block is purely combinational.
//
// Checking (spec 3.5.2.1): compute over bytes 0-3 of the received DLLP and
// compare with its CRC field.
// =============================================================================
`default_nettype none

module pcie_dl_crc16 (
    input  wire [31:0] dllp,
    output wire [15:0] crc_field
);

    localparam [15:0] POLY = 16'h100B;
    localparam [15:0] SEED = 16'hFFFF;

    // one byte, bit 0 first (Figure 3-13 storage registers)
    function [15:0] crc_byte;
        input [15:0] c;
        input [7:0]  d;
        integer i;
        reg [15:0] r;
        begin
            r = c;
            for (i = 0; i < 8; i = i + 1)
                r = {r[14:0], 1'b0} ^ ((r[15] ^ d[i]) ? POLY : 16'h0);
            crc_byte = r;
        end
    endfunction

    // complement, then bit-reverse each byte (Table 3-5)
    function [15:0] to_field;
        input [15:0] c;
        integer i;
        reg [15:0] n;
        begin
            n = ~c;
            for (i = 0; i < 8; i = i + 1) begin
                to_field[i]     = n[7 - i];
                to_field[8 + i] = n[15 - i];
            end
        end
    endfunction

    wire [15:0] c1 = crc_byte(SEED, dllp[31:24]);
    wire [15:0] c2 = crc_byte(c1,   dllp[23:16]);
    wire [15:0] c3 = crc_byte(c2,   dllp[15:8]);
    wire [15:0] c4 = crc_byte(c3,   dllp[7:0]);

    assign crc_field = to_field(c4);

endmodule

`default_nettype wire
