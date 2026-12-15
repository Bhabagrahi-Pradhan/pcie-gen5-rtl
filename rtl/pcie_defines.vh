// =============================================================================
// pcie_defines.vh - global defines shared by all PCIe RTL layers
//
// The mode values match the SIV VIP (Source/MACRO/COMMON_MACRO/common_macro.svh,
// siv_pcie_cfg::siv_pcie_flit_mode), so the testbench can pass the VIP's value
// straight to the RTL FLIT_MODE parameter.
//
//   FLIT_MODE = `PCIE_NON_FLIT_MODE : Gen1-5 TLP/DLLP framing (built now)
//   FLIT_MODE = `PCIE_FLIT_MODE     : Gen6 flit mode (reserved, elaboration error)
//
// Legal parameter values (doc/architecture.md section 1.1):
//   non-flit: DATA_W 32..512 (power of 2), NUM_LANES 1, 2, 4, 8, 12, 16, 32
//   flit    : DATA_W 256 or 512,           NUM_LANES 1, 2, 4, 8, 16
// =============================================================================
`ifndef PCIE_DEFINES_VH
`define PCIE_DEFINES_VH

`define PCIE_NON_FLIT_MODE 0
`define PCIE_FLIT_MODE     1

// Device/Port Type (PCI Express Capabilities register, spec 7.5.3.2)
`define PCIE_PORT_EP       4'd0     // PCI Express Endpoint
`define PCIE_PORT_RP       4'd4     // Root Port of a Root Complex

// Flow-control credit type encoding used on fc_* buses
`define PCIE_FC_P          2'd0     // posted
`define PCIE_FC_NP         2'd1     // non-posted
`define PCIE_FC_CPL        2'd2     // completion

`endif
