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

// DLLP kinds used by pcie_dl_dllp (build side)
`define PCIE_DLLP_ACK      3'd0
`define PCIE_DLLP_NAK      3'd1
`define PCIE_DLLP_FC       3'd2     // InitFC1 / InitFC2 / UpdateFC
`define PCIE_DLLP_PM       3'd3
`define PCIE_DLLP_FEATURE  3'd4     // Data_Link_Feature
`define PCIE_DLLP_VENDOR   3'd5
`define PCIE_DLLP_NOP      3'd6

// FC DLLP kinds
`define PCIE_FCK_INIT1     2'd0
`define PCIE_FCK_INIT2     2'd1
`define PCIE_FCK_UPDATE    2'd2

// PM DLLP types (low 3 bits of DLLP Type 0010 0xxx, spec Table 3-3)
`define PCIE_PM_ENTER_L1   3'd0
`define PCIE_PM_ENTER_L23  3'd1
`define PCIE_PM_ASPM_L1    3'd3     // PM_Active_State_Request_L1
`define PCIE_PM_REQ_ACK    3'd4     // PM_Request_Ack

// DLCMSM states (spec 3.2, pcie_dl_cmsm)
`define PCIE_DL_INACTIVE   2'd0
`define PCIE_DL_FEATURE    2'd1
`define PCIE_DL_INIT       2'd2
`define PCIE_DL_ACTIVE     2'd3

`endif
