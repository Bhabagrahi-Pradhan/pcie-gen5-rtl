// =============================================================================
// pcie_pl_stub.v - TEST BENCH ONLY: one direction of a link between two DLs,
//                  standing in for the Physical Layer, with error injection
//
//   DL A dl2pl_* ─► [ per-packet error injection ] ─► [ FIFO ] ─► DL B pl2dl_*
//
// What it does
//   * takes dl2pl beats with random back-pressure (when rand_ready = 1)
//   * per packet, with probability err_pct %, picks one fault:
//       0 flip one data bit of a random beat (LCRC / CRC16 catches it)
//       1 mark the packet with pl2dl_err (Receiver Error)
//       2 drop the whole packet (lost TLP / DLLP)
//   * delivers the packet beats to the other DL in order, with random
//     idle gaps; the receiving DL cannot stall it (as a real PL)
//   * link_up = 0 flushes the FIFO
// Not synthesizable (uses $random); not part of the RTL.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module pcie_pl_stub #(
    parameter SEED = 1
) (
    input  wire        clk,
    input  wire        link_up,
    input  wire        rand_ready,
    input  wire [7:0]  err_pct,         // 0..100 % of packets get a fault

    input  wire        dl2pl_valid,
    input  wire [31:0] dl2pl_data,
    input  wire [3:0]  dl2pl_keep,
    input  wire        dl2pl_last,
    input  wire        dl2pl_is_dllp,
    output reg         dl2pl_ready,

    output reg         pl2dl_valid,
    output reg  [31:0] pl2dl_data,
    output reg  [3:0]  pl2dl_keep,
    output reg         pl2dl_last,
    output reg         pl2dl_is_dllp,
    output reg         pl2dl_err,

    output reg  [31:0] n_faults          // faults injected so far
);

    integer seed = SEED;

    // FIFO of {err, is_dllp, last, keep, data}
    reg  [38:0] fifo [0:1023];
    integer     wp = 0, rp = 0;

    // per-packet fault state
    reg         in_pkt = 0;
    integer     fault = -1;          // -1 none, 0 flip, 1 err, 2 drop
    integer     flip_beat = 0, beat_i = 0;

    initial begin
        dl2pl_ready = 1'b0;
        pl2dl_valid = 1'b0;
        pl2dl_data  = 32'd0;
        pl2dl_keep  = 4'd0;
        pl2dl_last  = 1'b0;
        pl2dl_is_dllp = 1'b0;
        pl2dl_err   = 1'b0;
        n_faults    = 0;
    end

    reg [31:0] d;
    integer r;

    always @(posedge clk) begin
        // ---------------- input side ----------------
        if (!link_up) begin
            wp = 0; rp = 0; in_pkt = 0;
        end else if (dl2pl_valid && dl2pl_ready) begin
            if (!in_pkt) begin
                in_pkt = 1; beat_i = 0; fault = -1;
                r = $unsigned($random(seed)) % 100;
                if (r < err_pct) begin
                    fault = $unsigned($random(seed)) % 3;
                    flip_beat = $unsigned($random(seed)) % 2;   // beat 0 or 1
                    n_faults = n_faults + 1;
                end
            end
            d = dl2pl_data;
            if (fault == 0 && beat_i == flip_beat && dl2pl_keep == 4'b1111)
                d = dl2pl_data ^ (32'h1 << ($unsigned($random(seed)) % 32));
            if (fault == 0 && beat_i == flip_beat && dl2pl_keep == 4'b1100)
                d = dl2pl_data ^ (32'h1 << (16 + $unsigned($random(seed)) % 16));
            if (fault != 2) begin
                fifo[wp % 1024] = {(fault == 1) && dl2pl_last, dl2pl_is_dllp, dl2pl_last,
                                   dl2pl_keep, d};
                wp = wp + 1;
            end
            beat_i = beat_i + 1;
            if (dl2pl_last) in_pkt = 0;
        end
        dl2pl_ready <= link_up && (!rand_ready || ($random(seed) & 3) != 0) &&
                       (wp - rp < 1000);

        // ---------------- output side ----------------
        if (link_up && rp < wp && (!rand_ready || ($random(seed) & 7) != 0)) begin
            {pl2dl_err, pl2dl_is_dllp, pl2dl_last, pl2dl_keep, pl2dl_data} <= fifo[rp % 1024];
            pl2dl_valid <= 1'b1;
            rp = rp + 1;
        end else begin
            pl2dl_valid <= 1'b0;
        end
    end

endmodule
`default_nettype wire
