// =============================================================================
// pcie_dl_crc32.v - Data Link Layer LCRC generator / checker (32-bit LCRC)
//
//   init + bytes ─► [ running CRC register ] ─► crc_field / crc_field_next
//
// What it does (spec 3.6.2.1, Figure 3-16, Table 3-6)
//   * polynomial 04C1_1DB7h, seed FFFF_FFFFh
//   * bytes are taken in order, each byte from bit 0 to bit 7
//   * the remainder is complemented and each result byte is bit-reversed into
//     the LCRC field (result bit 0 -> field bit 7, bit 8 -> field bit 15, ...)
//   * the LCRC covers the 16-bit Sequence Number field ({4'b0, seq[11:0]})
//     followed by the TLP. The caller feeds those bytes; this block does not
//     know about TLPs.
//
// Interface
//   in_valid    a group of 1-4 bytes is present this clock
//   in_init     this group is the first of a packet (CRC restarts from seed)
//   in_data     byte 0 in [31:24] (same byte order as the TL DW stream)
//   in_nbytes   number of valid bytes, taken from [31:24] downwards (1..4)
//   crc_field_next  LCRC field including this clock's bytes (combinational)
//   crc_field       LCRC field of everything up to the previous clock
//   The field is laid out as transmitted: field[31:24] is the first LCRC byte.
//   A nullified TLP uses ~crc_field (spec 3.6.2.1, nullification).
//
// Checking: compute over seq + TLP and compare with the received field.
// =============================================================================
`default_nettype none

module pcie_dl_crc32 (
    input  wire        clk,
    input  wire        rst,
    input  wire        in_valid,
    input  wire        in_init,
    input  wire [31:0] in_data,
    input  wire [2:0]  in_nbytes,
    output wire [31:0] crc_field,
    output wire [31:0] crc_field_next
);

    localparam [31:0] POLY = 32'h04C1_1DB7;
    localparam [31:0] SEED = 32'hFFFF_FFFF;

    // one byte, bit 0 first (Figure 3-16 storage registers)
    function [31:0] crc_byte;
        input [31:0] c;
        input [7:0]  d;
        integer i;
        reg [31:0] r;
        begin
            r = c;
            for (i = 0; i < 8; i = i + 1)
                r = {r[30:0], 1'b0} ^ ((r[31] ^ d[i]) ? POLY : 32'h0);
            crc_byte = r;
        end
    endfunction

    // complement, then bit-reverse each byte (Table 3-6)
    function [31:0] to_field;
        input [31:0] c;
        integer i;
        reg [31:0] n;
        begin
            n = ~c;
            for (i = 0; i < 8; i = i + 1) begin
                to_field[i]      = n[7 - i];
                to_field[8 + i]  = n[15 - i];
                to_field[16 + i] = n[23 - i];
                to_field[24 + i] = n[31 - i];
            end
        end
    endfunction

    reg  [31:0] crc;
    wire [31:0] c0 = in_init ? SEED : crc;
    wire [31:0] c1 = crc_byte(c0, in_data[31:24]);
    wire [31:0] c2 = crc_byte(c1, in_data[23:16]);
    wire [31:0] c3 = crc_byte(c2, in_data[15:8]);
    wire [31:0] c4 = crc_byte(c3, in_data[7:0]);
    wire [31:0] cn = !in_valid          ? crc :
                     (in_nbytes == 3'd1) ? c1 :
                     (in_nbytes == 3'd2) ? c2 :
                     (in_nbytes == 3'd3) ? c3 : c4;

    assign crc_field      = to_field(crc);
    assign crc_field_next = to_field(cn);

    always @(posedge clk) begin
        if (rst) crc <= SEED;
        else     crc <= cn;
    end

endmodule

`default_nettype wire
