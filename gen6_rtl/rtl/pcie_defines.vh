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
// Gen6 (doc/architecture.md section 12, decision D11): Flit Mode is negotiated
// at run time. FLIT_SUPPORT (0/1) is the capability of a PL / full-stack
// instance; flit_mode_active comes from the LTSSM. FLIT_MODE above only
// selects the compile-time datapath checks of the TL / DL.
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

// ---------------------------------------------------------------------------
// Physical Layer (spec 4.2)
// ---------------------------------------------------------------------------
// link_rate encoding on the lane interface
`define PCIE_RATE_2G5      3'd0
`define PCIE_RATE_5G       3'd1
`define PCIE_RATE_8G       3'd2
`define PCIE_RATE_16G      3'd3
`define PCIE_RATE_32G      3'd4
`define PCIE_RATE_64G      3'd5     // Gen6: 1b/1b, PAM4, Flit Mode only (spec 6.0 4.2.3.1)

// 8b/10b K symbols, as the byte sent with datak = 1 (spec Table 4-1)
`define PCIE_K_COM         8'hBC    // K28.5
`define PCIE_K_STP         8'hFB    // K27.7
`define PCIE_K_SDP         8'h5C    // K28.2
`define PCIE_K_END         8'hFD    // K29.7
`define PCIE_K_EDB         8'hFE    // K30.7
`define PCIE_K_PAD         8'hF7    // K23.7
`define PCIE_K_SKP         8'h1C    // K28.0
`define PCIE_K_FTS         8'h3C    // K28.1
`define PCIE_K_IDL         8'h7C    // K28.3
`define PCIE_K_EIE         8'hFC    // K28.7
`define PCIE_D_TS1         8'h4A    // D10.2, TS1 identifier
`define PCIE_D_TS2         8'h45    // D5.2,  TS2 identifier

// 128b/130b
`define PCIE_SH_DATA       2'b10    // Sync Header, value as written in spec 4.2.2.1 (as PIPE TxSyncHeader)
`define PCIE_SH_OS         2'b01    // Ordered Set Block
`define PCIE_OS128_TS1     8'h1E
`define PCIE_OS128_TS2     8'h2D
`define PCIE_OS128_EIOS    8'h66
`define PCIE_OS128_EIEOS   8'h00
`define PCIE_OS128_SKP     8'hAA    // 8.0 / 16.0 GT/s
`define PCIE_OS128_SKP32   8'h99    // 32.0 GT/s
`define PCIE_OS128_SKPEND  8'hE1
`define PCIE_OS128_SKPCTL  8'h78
`define PCIE_OS128_FTS     8'h55
`define PCIE_OS128_SDS     8'hE1
`define PCIE_OS128_PAD     8'hF7

// 1b/1b, 64.0 GT/s (spec 6.1 Tables 4-28, 4-33, 4-38, 4-43, 4-54)
`define PCIE_OS1B_TS1      8'h1B    // TS1 identifier, Symbols 0 and 8
`define PCIE_OS1B_TS2      8'h39    // TS2 identifier
`define PCIE_OS1B_TS0      8'h33    // TS0 identifier (Table 4-29), half-scrambled NRZ
`define PCIE_OS1B_EIOS0    8'h0F    // EIOS even Symbols (odd: F0h)
`define PCIE_OS1B_SKP0     8'hF0    // SKP even Symbols (odd: 0Fh)
`define PCIE_OS1B_SDS      8'hB1    // SDS Symbols 0, 4, 8, 12 (others C6h)
`define PCIE_OS1B_SDSB     8'hC6

// ordered set kinds (pcie_pl_os_tx / pcie_pl_os_rx)
`define PCIE_OS_TS1        3'd0
`define PCIE_OS_TS2        3'd1
`define PCIE_OS_EIOS       3'd2
`define PCIE_OS_EIEOS      3'd3
`define PCIE_OS_SKP        3'd4
`define PCIE_OS_FTS        3'd5
`define PCIE_OS_SDS        3'd6
`define PCIE_OS_TS0        3'd7     // 64.0 GT/s only: Recovery.Equalization (Table 4-51)

// 128b/130b framing tokens (spec 4.2.2.3.1, Figure 4-13)
`define PCIE_TOK_IDL       8'h00
`define PCIE_TOK_SDP0      8'hF0    // SDP Token byte 0
`define PCIE_TOK_SDP1      8'hAC    // SDP Token byte 1
`define PCIE_TOK_EDS       32'h1F809000   // EDS Token 1Fh 80h 90h 00h, byte 0 in [31:24]
`define PCIE_TOK_EDB       8'hC0    // each of the 4 EDB Token bytes

// pcie_pl_tx transmit mode (set by the LTSSM)
`define PCIE_TXM_EI        2'd0     // Electrical Idle
`define PCIE_TXM_OS        2'd1     // ordered sets only
`define PCIE_TXM_DATA      2'd2     // data stream (L0)

// LTSSM state codes (pcie_pl_ltssm ltssm_state[5:0], spec 4.2.6)
`define PCIE_LTSSM_DETECT_QUIET   6'd0
`define PCIE_LTSSM_DETECT_ACT     6'd1
`define PCIE_LTSSM_POLL_ACT       6'd2
`define PCIE_LTSSM_POLL_COMPL     6'd3     // reserved (Compliance is deferred)
`define PCIE_LTSSM_POLL_CFG       6'd4
`define PCIE_LTSSM_CFG_LW_START   6'd5
`define PCIE_LTSSM_CFG_LW_ACC     6'd6
`define PCIE_LTSSM_CFG_LN_WAIT    6'd7
`define PCIE_LTSSM_CFG_LN_ACC     6'd8
`define PCIE_LTSSM_CFG_COMPLETE   6'd9
`define PCIE_LTSSM_CFG_IDLE       6'd10
`define PCIE_LTSSM_RCV_LOCK       6'd11
`define PCIE_LTSSM_RCV_EQ         6'd12    // step 7
`define PCIE_LTSSM_RCV_SPEED      6'd13    // step 6
`define PCIE_LTSSM_RCV_CFG        6'd14
`define PCIE_LTSSM_RCV_IDLE       6'd15
`define PCIE_LTSSM_L0             6'd16
`define PCIE_LTSSM_L0S            6'd17    // step 6
`define PCIE_LTSSM_L1             6'd18    // step 6
`define PCIE_LTSSM_L2             6'd19    // step 6
`define PCIE_LTSSM_DISABLED       6'd20
`define PCIE_LTSSM_LPBK           6'd21    // reserved (Loopback is deferred)
`define PCIE_LTSSM_HOT_RESET      6'd22

// ---------------------------------------------------------------------------
// Gen6 Flit Mode (spec 6.0 4.2.3.3, 4.2.3.4)
// ---------------------------------------------------------------------------
// TS1/TS2 Symbol 4 (Data Rate Identifier)
`define PCIE_DRI_FLIT          0        // bit 0: Flit Mode Supported
`define PCIE_DRI_SPD_32G   5'b11111     // bits 5:1: 2.5 .. 32.0 GT/s
`define PCIE_DRI_SPD_64G   5'b10111     // bits 5:1: 2.5 .. 64.0 GT/s (only after Flit Mode is negotiated)

// flit layout: byte offsets inside a 256-byte flit
`define PCIE_FLIT_BYTES    256
`define PCIE_FLIT_TLP_B    236          // bytes 0..235: TLP bytes
`define PCIE_FLIT_DLP_OFF  236          // bytes 236..241: DLP0..DLP5
`define PCIE_FLIT_CRC_OFF  242          // bytes 242..249: CRC0..CRC7
`define PCIE_FLIT_ECC_OFF  250          // bytes 250..255: ECC (3 groups x 2 bytes)

// DLP0 bits 7:6, Flit Usage (Table 4-17)
`define PCIE_FLIT_USE_NOP  2'b00        // IDLE Flit or NOP Flit
`define PCIE_FLIT_USE_PAY  2'b01        // Payload Flit

`endif
