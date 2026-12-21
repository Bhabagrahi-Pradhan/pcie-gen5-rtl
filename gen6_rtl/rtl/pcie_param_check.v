// =============================================================================
// pcie_param_check.v - elaboration-time check of the global PCIe parameters
//
// Verilog-2001 has no $error, so an illegal value instantiates a module that
// does not exist. Elaboration then stops with an "unknown module" error whose
// name says what is wrong, e.g. pcie_param_error_NUM_LANES_illegal.
//
// Checks (doc/architecture.md section 1.1, decisions D1 and D9)
//   * FLIT_MODE must be `PCIE_NON_FLIT_MODE: flit mode (Gen6) is reserved
//   * non-flit: DATA_W 32..512, power of 2; NUM_LANES 1, 2, 4, 8, 12, 16, 32
//   * flit    : DATA_W 256 or 512;          NUM_LANES 1, 2, 4, 8, 16
//   * FLIT_SUPPORT (Gen6, run-time Flit Mode capability, D11): 0 or 1; with
//     1, NUM_LANES must be 1, 2, 4, 8 or 16 (spec 6.0 4.2.5.11)
//   * DATA_W_IMPL: widths the instantiating block implements today
//     (the TL implements 32 only; the check goes away as wider paths are built)
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_param_check #(
    parameter integer FLIT_MODE   = `PCIE_NON_FLIT_MODE,
    parameter integer DATA_W      = 32,
    parameter integer NUM_LANES   = 1,
    parameter integer DATA_W_IMPL = 32,     // 0 = any legal width is implemented
    parameter integer FLIT_SUPPORT = 0      // Gen6 Flit Mode capability (0 / 1)
) ();

    localparam DW_POW2 = (DATA_W == 32) || (DATA_W == 64) || (DATA_W == 128) ||
                         (DATA_W == 256) || (DATA_W == 512);

    localparam NF_LANES_OK = (NUM_LANES == 1) || (NUM_LANES == 2) || (NUM_LANES == 4) ||
                             (NUM_LANES == 8) || (NUM_LANES == 12) || (NUM_LANES == 16) ||
                             (NUM_LANES == 32);
    localparam FL_LANES_OK = (NUM_LANES == 1) || (NUM_LANES == 2) || (NUM_LANES == 4) ||
                             (NUM_LANES == 8) || (NUM_LANES == 16);

    localparam NF_DW_OK = DW_POW2;
    localparam FL_DW_OK = (DATA_W == 256) || (DATA_W == 512);

    localparam FLIT    = (FLIT_MODE == `PCIE_FLIT_MODE);
    localparam MODE_OK = (FLIT_MODE == `PCIE_NON_FLIT_MODE) || FLIT;
    localparam LANES_OK = FLIT ? FL_LANES_OK : NF_LANES_OK;
    localparam DW_OK    = FLIT ? FL_DW_OK    : NF_DW_OK;
    localparam IMPL_OK  = (DATA_W_IMPL == 0) || (DATA_W == DATA_W_IMPL);

    localparam FS_OK = (FLIT_SUPPORT == 0) || (FLIT_SUPPORT == 1 && FL_LANES_OK);

    generate
        if (!FS_OK) begin : g_fs
            pcie_param_error_FLIT_SUPPORT_illegal_or_NUM_LANES_not_1_2_4_8_16 u_err ();
        end
        if (!MODE_OK) begin : g_mode
            pcie_param_error_FLIT_MODE_illegal u_err ();
        end
        if (FLIT) begin : g_flit
            pcie_param_error_FLIT_MODE_reserved_not_implemented u_err ();
        end
        if (!LANES_OK) begin : g_lanes
            pcie_param_error_NUM_LANES_illegal u_err ();
        end
        if (!DW_OK) begin : g_dw
            pcie_param_error_DATA_W_illegal u_err ();
        end
        if (DW_OK && !IMPL_OK) begin : g_impl
            pcie_param_error_DATA_W_not_implemented_yet u_err ();
        end
    endgenerate

endmodule

`default_nettype wire
