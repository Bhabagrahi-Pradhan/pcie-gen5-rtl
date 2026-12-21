// =============================================================================
// pcie_tl_ep_cfg.v - Type 0 configuration space for the PCIe TL Endpoint
//
// Register behaviour follows cocotbext-pcie (function.py / endpoint.py /
// caps/pm.py / caps/msi.py / caps/pcie.py) and PCIe Base Spec 5.0 ch. 7.
// Gen6 registers (G15) follow PCIe Base Spec 6.1: 7.5.3.2 (Flit Mode
// Supported), 7.5.3.6 / 7.5.3.18 (Max Link Speed, Supported Link Speeds
// Vector with 64.0 GT/s), 7.5.3.7 (Flit Mode Disable), 7.5.3.19 / 7.5.3.20
// (Target Link Speed, Flit Mode Status), 7.7.7 (Physical Layer 64.0 GT/s
// Extended Capability), 7.7.9 (Device 3 Extended Capability).
//
//   0x00  Device ID / Vendor ID
//   0x04  Status / Command
//   0x08  Class Code / Revision ID
//   0x0C  BIST / Header Type / Latency Timer / Cache Line Size
//   0x10  BAR0  32-bit memory, non-prefetchable   (BAR0_AW = log2 size, 0 = off)
//   0x14  BAR1  I/O                               (BAR1_AW = log2 size, 0 = off)
//   0x18  BAR2  64-bit memory, prefetchable (lo)  (BAR2_AW = log2 size, 0 = off)
//   0x1C  BAR3  64-bit memory (hi half of BAR2)
//   0x20  BAR4  not implemented (reads 0)
//   0x24  BAR5  not implemented (reads 0)
//   0x2C  Subsystem ID / Subsystem Vendor ID
//   0x34  Capabilities Pointer = 0x40
//   0x3C  Interrupt Pin / Interrupt Line
//   0x40  PM capability          (next 0x48)
//   0x48  MSI capability, 64-bit (next 0x60)
//   0x60  PCI Express capability v2, Endpoint (end of list)
//   0x100 Null extended capability (ID 0000h)   next = first one below
//   0x2A0 Physical Layer 64.0 GT/s (ID 0031h)  only if MAX_LINK_SPEED = 6
//   0x2C0 Device 3 (ID 002Fh)                  only if FLIT_SUPPORTED = 1
//   other extended space reads 0, writes ignored
//
// The extended capabilities sit at the offsets of the RAL map
// (ral/ralf/pcie_cfg.ralf). The RALF describes a fuller map (AER at 0x100,
// Secondary PCIe ... VSEC) that this RTL does not implement yet, so 0x100
// holds a Null capability that points to the first implemented one. With
// neither 64.0 GT/s nor Flit Mode, 0x100 reads 0 (no extended capabilities).
//
// Gen6 sidebands
//   flit_mode_dis      Link Control bit 13, Flit Mode Disable -> PL flit_dis
//   target_link_speed  Link Control 2 [3:0] -> PL target_rate (speed n = rate n-1)
//   flit_mode_status   PL flit_mode_active -> Link Status 2 bit 10
//   eq_status_64g      PL eq_status[15:12] {P3, P2, P1, Complete} -> 64.0 GT/s
//                      Status [3:0] (same bit order)
//   link_width         also captured once into Device Status 3 Initial Link
//                      Width (first legal non-zero width after rst_sticky)
//
// Write data / byte enables are little endian: byte k of the register is
// data[8k+7:8k] and is enabled by be[k] (the spec's view of a CfgWr).
// =============================================================================
`default_nettype none

module pcie_tl_ep_cfg #(
    parameter [15:0] VENDOR_ID        = 16'h1234,
    parameter [15:0] DEVICE_ID        = 16'h00FF,
    parameter [7:0]  REVISION_ID      = 8'h00,
    parameter [23:0] CLASS_CODE       = 24'h058000,   // memory controller, other
    parameter [15:0] SUBSYS_VENDOR_ID = 16'h1234,
    parameter [15:0] SUBSYS_ID        = 16'h0001,
    parameter integer BAR0_AW         = 12,           // 4 KB 32-bit memory BAR
    parameter integer BAR1_AW         = 8,            // 256 B I/O BAR
    parameter integer BAR2_AW         = 16,           // 64 KB 64-bit prefetchable BAR
    parameter [2:0]  MPS_SUPPORTED    = 3'd2,         // 512 B
    parameter [2:0]  MSI_MMC          = 3'd5,         // 32 vectors requested
    parameter [3:0]  MAX_LINK_SPEED   = 4'd6,         // 64 GT/s (Gen6); 5 = 32 GT/s
    parameter [5:0]  MAX_LINK_WIDTH   = 6'd16,
    parameter [7:0]  INT_PIN          = 8'h00,        // no legacy INTx
    parameter integer FLIT_SUPPORTED  = 1,            // PCIe Capabilities bit 15 (HwInit)
    // 64.0 GT/s Lane Equalization Control entry, same for every Lane (HwInit):
    // [7:4] Upstream Port preset, [3:0] Downstream Port preset (spec default 1111b)
    parameter [7:0]  EQ64_LANE_CTL    = 8'hFF
) (
    input  wire        clk,
    input  wire        rst,               // TL reset: rst or DL_Down
    input  wire        rst_sticky,        // resets sticky (RWS) bits only: rst

    // read port (combinational)
    input  wire [9:0]  rd_reg,            // DW index 0..1023
    output reg  [31:0] rd_data,

    // write port
    input  wire        wr_en,
    input  wire [9:0]  wr_reg,
    input  wire [31:0] wr_data,
    input  wire [3:0]  wr_be,

    // bus number capture (from Type 0 config requests)
    input  wire        cap_bus_en,
    input  wire [7:0]  cap_bus,

    // status event inputs (single-cycle pulses)
    input  wire        ev_ur_detected,        // Device Status: UR detected
    input  wire        ev_nonfatal_detected,  // Device Status: non-fatal error detected
    input  wire        ev_detected_parity,    // Status: detected parity error (poisoned TLP rx)
    input  wire        ev_sig_target_abort,   // Status: signaled target abort (CA sent)

    // link state (from DL/PL or tie-off)
    input  wire [3:0]  link_speed,
    input  wire [5:0]  link_width,
    input  wire        flit_mode_status,      // PL flit_mode_active (Link Status 2 bit 10)
    input  wire [3:0]  eq_status_64g,         // PL eq_status[15:12] {P3, P2, P1, Complete}

    // decoded configuration
    output reg  [7:0]  bus_num,
    output wire        io_enable,
    output wire        mem_enable,
    output wire        bus_master_enable,
    output wire [31:0] bar0,
    output wire [31:0] bar1,
    output wire [31:0] bar2,
    output wire [31:0] bar3,
    output wire [2:0]  max_payload_size,      // already clamped to MPS_SUPPORTED
    output wire [2:0]  max_read_request_size,
    output wire        rcb_128,               // Link Control RCB bit
    output wire        ext_tag_enable,
    output wire        msi_enable,
    output wire [2:0]  msi_mme,
    output wire [63:0] msi_addr,
    output wire [15:0] msi_data,
    output wire [1:0]  power_state,
    output wire        flit_mode_dis,         // Link Control bit 13 (to the PL's flit_dis)
    output wire [3:0]  target_link_speed      // Link Control 2 [3:0]
);

    // -------------------------------------------------------------------------
    // parameter checks (Verilog-2001 has no $error: an illegal value
    // instantiates a module that does not exist, as pcie_param_check does)
    //   MAX_LINK_SPEED 1..6; 64.0 GT/s needs Flit Mode (spec 6.1 7.5.3.7);
    //   FLIT_SUPPORTED 0 or 1
    // -------------------------------------------------------------------------
    generate
        if (MAX_LINK_SPEED < 4'd1 || MAX_LINK_SPEED > 4'd6) begin : g_err_speed
            pcie_param_error_MAX_LINK_SPEED_not_1_to_6 u_err ();
        end
        if (MAX_LINK_SPEED == 4'd6 && FLIT_SUPPORTED != 1) begin : g_err_64g
            pcie_param_error_MAX_LINK_SPEED_64G_needs_FLIT_SUPPORTED u_err ();
        end
        if (FLIT_SUPPORTED != 0 && FLIT_SUPPORTED != 1) begin : g_err_fs
            pcie_param_error_FLIT_SUPPORTED_not_0_or_1 u_err ();
        end
    endgenerate

    // -------------------------------------------------------------------------
    // BAR masks (bits that software can write). AW = 0 disables the BAR.
    // -------------------------------------------------------------------------
    localparam [63:0] ONES64 = {64{1'b1}};
    localparam [31:0] BAR0_WMASK = (BAR0_AW == 0) ? 32'h0 : (32'hFFFF_FFF0 & ~((32'h1 << BAR0_AW) - 32'h1));
    localparam [31:0] BAR1_WMASK = (BAR1_AW == 0) ? 32'h0 : (32'hFFFF_FFFC & ~((32'h1 << BAR1_AW) - 32'h1));
    localparam [63:0] BAR2_WM64  = (BAR2_AW == 0) ? 64'h0 : (64'hFFFF_FFFF_FFFF_FFF0 & ~((64'h1 << BAR2_AW) - 64'h1));
    localparam [31:0] BAR2_WMASK = BAR2_WM64[31:0];
    localparam [31:0] BAR3_WMASK = BAR2_WM64[63:32];
    localparam [31:0] BAR0_TYPE  = 32'h0;                                   // 32-bit mem
    localparam [31:0] BAR1_TYPE  = (BAR1_AW == 0) ? 32'h0 : 32'h1;         // I/O
    localparam [31:0] BAR2_TYPE  = (BAR2_AW == 0) ? 32'h0 : 32'hC;         // 64-bit, prefetchable

    localparam [7:0] CAP_PM   = 8'h40;
    localparam [7:0] CAP_MSI  = 8'h48;
    localparam [7:0] CAP_PCIE = 8'h60;

    // extended capabilities (byte offsets, as in ral/ralf/pcie_cfg.ralf)
    localparam [0:0]  FS      = (FLIT_SUPPORTED == 1);
    localparam [0:0]  HAS_64G = (MAX_LINK_SPEED == 4'd6);
    localparam [11:0] XCAP_PL64 = 12'h2A0;
    localparam [11:0] XCAP_DEV3 = 12'h2C0;
    localparam [11:0] NEXT_DEV3 = FS ? XCAP_DEV3 : 12'h000;
    localparam [11:0] NEXT_NULL = HAS_64G ? XCAP_PL64 : NEXT_DEV3;
    localparam [9:0]  DW_NULL = 10'd64;                 // 0x100
    localparam [9:0]  DW_PL64 = 10'd168;                // 0x2A0
    localparam [9:0]  DW_DEV3 = 10'd176;                // 0x2C0
    // Null capability header (ID 0000h, version 0): all zero when nothing
    // follows, which is the "no extended capabilities" encoding
    localparam [31:0] HDR_NULL = {NEXT_NULL, 4'h0, 16'h0000};
    localparam [31:0] HDR_PL64 = {NEXT_DEV3, 4'h1, 16'h0031};
    localparam [31:0] HDR_DEV3 = {12'h000,   4'h1, 16'h002F};

    // byte-masked update: bytes with be[k]=1 take new data where wmask is 1
    function [31:0] bmu;
        input [31:0] old;
        input [31:0] data;
        input [3:0]  be;
        input [31:0] wmask;
        integer k;
        reg [31:0] m;
        begin
            for (k = 0; k < 4; k = k + 1)
                m[8*k +: 8] = be[k] ? wmask[8*k +: 8] : 8'h00;
            bmu = (old & ~m) | (data & m);
        end
    endfunction

    // -------------------------------------------------------------------------
    // registers
    // -------------------------------------------------------------------------
    reg        cmd_io, cmd_mem, cmd_bme, cmd_perr, cmd_serr, cmd_intx_dis;
    reg        st_mdpe, st_sta, st_rta, st_rma, st_sse, st_dpe;
    reg [7:0]  cache_line_size;
    reg [7:0]  int_line;
    reg [31:0] bar0_r, bar1_r, bar2_r, bar3_r;

    reg [1:0]  pm_state;

    reg        msi_en_r;
    reg [2:0]  msi_mme_r;
    reg [31:0] msi_addr_lo;   // [1:0] always 0
    reg [31:0] msi_addr_hi;
    reg [15:0] msi_data_r;

    reg [15:0] dev_ctl;        // bit 10 unused here, see aux_pm_en
    reg        aux_pm_en;      // Device Control bit 10, Aux Power PM Enable (RWS, sticky)
    wire [15:0] dev_ctl_rd = {dev_ctl[15:11], aux_pm_en, dev_ctl[9:0]};
    reg        ds_ced, ds_nfed, ds_fed, ds_urd;
    reg [15:0] link_ctl;
    reg [15:0] dev_ctl2;
    reg [15:0] link_ctl2;
    reg [3:0]  dev_ctl3;       // Device Control 3 [6:3]: Target Link Width, L0p Enable
    reg [2:0]  init_width;     // Device Status 3 Initial Link Width (kept through rst)
    reg        init_width_vld;

    localparam [15:0] DEV_CTL_WMASK   = 16'h79FF; // 0-3 err rpt, 4 RO, 7:5 MPS, 8 ExtTag, 9 phantom, 11 NS, 14:12 MRRS (10 = aux_pm_en)
    localparam [15:0] DEV_CTL_RESET   = 16'h2810; // RO=1, NS=1, MRRS=512B
    // ASPM, RCB, CCC, ext synch, clk PM; bit 13 Flit Mode Disable when FLIT_SUPPORTED
    localparam [15:0] LINK_CTL_WMASK  = FS ? 16'h21CB : 16'h01CB;
    // Device Control 3 [6:3] reset: Target Link Width 111b (Dynamic), L0p Enable 1b
    localparam [3:0]  DEV_CTL3_RESET  = 4'b1111;
    localparam [15:0] DEV_CTL2_WMASK  = 16'h001F; // CTO value / disable
    localparam [15:0] LINK_CTL2_WMASK = 16'h007F;

    // -------------------------------------------------------------------------
    // outputs
    // -------------------------------------------------------------------------
    assign io_enable         = cmd_io;
    assign mem_enable        = cmd_mem;
    assign bus_master_enable = cmd_bme;
    assign bar0 = (bar0_r & BAR0_WMASK) | BAR0_TYPE;
    assign bar1 = (bar1_r & BAR1_WMASK) | BAR1_TYPE;
    assign bar2 = (bar2_r & BAR2_WMASK) | BAR2_TYPE;
    assign bar3 = (bar3_r & BAR3_WMASK);
    assign max_payload_size      = (dev_ctl[7:5] > MPS_SUPPORTED) ? MPS_SUPPORTED : dev_ctl[7:5];
    assign max_read_request_size = dev_ctl[14:12];
    assign ext_tag_enable        = dev_ctl[8];
    assign rcb_128               = link_ctl[3];
    assign msi_enable            = msi_en_r;
    assign msi_mme               = msi_mme_r;
    assign msi_addr              = {msi_addr_hi, msi_addr_lo[31:2], 2'b00};
    assign msi_data              = msi_data_r;
    assign power_state           = pm_state;
    assign flit_mode_dis         = link_ctl[13];
    assign target_link_speed     = link_ctl2[3:0];

    // Link Width -> Device Status 3 encoding (x1 000b ... x16 100b)
    reg [2:0] width_enc;
    reg       width_ok;
    always @* begin
        width_ok = 1'b1;
        case (link_width)
            6'd1:    width_enc = 3'b000;
            6'd2:    width_enc = 3'b001;
            6'd4:    width_enc = 3'b010;
            6'd8:    width_enc = 3'b011;
            6'd16:   width_enc = 3'b100;
            default: begin width_enc = 3'b000; width_ok = 1'b0; end
        endcase
    end

    // 64.0 GT/s Lane Equalization Control: 16 one-byte entries (x16) in 4 DW
    wire [31:0] eq64_dw = {4{EQ64_LANE_CTL}};

    // -------------------------------------------------------------------------
    // read mux
    // -------------------------------------------------------------------------
    always @* begin
        case (rd_reg)
            10'd0:  rd_data = {DEVICE_ID, VENDOR_ID};
            10'd1:  rd_data = {st_dpe, st_sse, st_rma, st_rta, st_sta, 2'b00, st_mdpe,
                               3'b000, 1'b1 /*cap list*/, 1'b0 /*int status*/, 3'b000,
                               5'b00000, cmd_intx_dis, 1'b0, cmd_serr,
                               1'b0, cmd_perr, 3'b000, cmd_bme, cmd_mem, cmd_io};
            10'd2:  rd_data = {CLASS_CODE, REVISION_ID};
            10'd3:  rd_data = {8'h00, 8'h00 /*hdr type 0, single function*/, 8'h00, cache_line_size};
            10'd4:  rd_data = bar0;
            10'd5:  rd_data = bar1;
            10'd6:  rd_data = bar2;
            10'd7:  rd_data = bar3;
            10'd11: rd_data = {SUBSYS_ID, SUBSYS_VENDOR_ID};
            10'd13: rd_data = {24'h0, CAP_PM};
            10'd15: rd_data = {16'h0, INT_PIN, int_line};

            // ---- PM capability @0x40 ----
            10'd16: rd_data = {5'b00000, 1'b0, 1'b0, 3'b000, 1'b0, 1'b0, 1'b0, 3'd3, CAP_MSI, 8'h01};
            10'd17: rd_data = {8'h00, 8'h00, 1'b0, 2'b00, 4'h0, 1'b0, 4'b0000, 1'b1 /*no soft reset*/, 1'b0, pm_state};

            // ---- MSI capability @0x48 (64-bit, no per-vector masking) ----
            10'd18: rd_data = {7'b0, 1'b0 /*PVM*/, 1'b1 /*64b*/, msi_mme_r, MSI_MMC, msi_en_r, CAP_PCIE, 8'h05};
            10'd19: rd_data = {msi_addr_lo[31:2], 2'b00};
            10'd20: rd_data = msi_addr_hi;
            10'd21: rd_data = {16'h0, msi_data_r};

            // ---- PCI Express capability @0x60 ----
            10'd24: rd_data = {FS /*Flit Mode Supported*/, 1'b0, 5'd0 /*int msg num*/,
                               1'b0 /*slot*/, 4'd0 /*endpoint*/, 4'd2 /*ver*/, 8'h00, 8'h10};
            10'd25: rd_data = {3'b000, 1'b0 /*FLR*/, 2'b00, 8'h00, 2'b00, 1'b1 /*RBER*/, 3'b000,
                               3'b000, 3'b000, 1'b1 /*ext tag*/, 2'b00, MPS_SUPPORTED};
            10'd26: rd_data = {10'h0, 1'b0 /*TP*/, 1'b0, ds_urd, ds_fed, ds_nfed, ds_ced, dev_ctl_rd};
            10'd27: rd_data = {8'h00 /*port*/, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 6'h00,
                               2'b00 /*ASPM*/, MAX_LINK_WIDTH, MAX_LINK_SPEED};
            10'd28: rd_data = {3'b000, 1'b1 /*slot clk*/, 2'b00, link_width, link_speed, link_ctl};
            10'd33: rd_data = 32'h0001_0010;   // DevCap2: 10-bit tag completer, CTO disable supported
            10'd34: rd_data = {16'h0, dev_ctl2};
            10'd35: rd_data = {24'h0, (((8'h1 << MAX_LINK_SPEED) - 8'h1) << 1) & 8'hFE};
            // Link Status 2 bit 10 (DW bit 26): Flit Mode Status, RsvdZ without Flit Mode
            10'd36: rd_data = {5'b00000, FS & flit_mode_status, 10'h000, link_ctl2};

            // ---- extended capabilities ----
            DW_NULL: rd_data = HDR_NULL;
            // Physical Layer 64.0 GT/s @0x2A0: Capabilities / Control RsvdP;
            // Status [3:0] from the LTSSM, Link Equalization Request 64.0 GT/s
            // never set, no precoding, No Equalization Needed never received
            DW_PL64:          rd_data = HAS_64G ? HDR_PL64 : 32'h0;
            DW_PL64 + 10'd3:  rd_data = HAS_64G ? {28'h0, eq_status_64g} : 32'h0;
            DW_PL64 + 10'd4,
            DW_PL64 + 10'd5,
            DW_PL64 + 10'd6,
            DW_PL64 + 10'd7:  rd_data = HAS_64G ? eq64_dw : 32'h0;
            // Device 3 @0x2C0: Capabilities 3 = 0 (no L0p, no 14-Bit Tags, no UIO,
            // no DMWr routing), Control 3 [6:3] RW, Status 3 Initial Link Width
            DW_DEV3:          rd_data = FS ? HDR_DEV3 : 32'h0;
            DW_DEV3 + 10'd2:  rd_data = FS ? {25'h0, dev_ctl3, 3'b000} : 32'h0;
            DW_DEV3 + 10'd3:  rd_data = FS ? {29'h0, init_width} : 32'h0;
            default: rd_data = 32'h0;
        endcase
    end

    // -------------------------------------------------------------------------
    // sticky bits (spec 7.4, 2.9.1): reset by rst_sticky only, so they keep
    // their value through DL_Down (which resets the rest of the TL)
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst_sticky)
            aux_pm_en <= 1'b0;
        else if (wr_en && wr_reg == 10'd26 && wr_be[1])
            aux_pm_en <= wr_data[10];
    end

    // Initial Link Width (Device Status 3, 7.7.9.4): the width of the first
    // training after rst_sticky. Taken from the first legal non-zero
    // link_width and kept through rst (DL_Down), so a later retrain or
    // width change does not alter it.
    always @(posedge clk) begin
        if (rst_sticky) begin
            init_width     <= 3'b000;
            init_width_vld <= 1'b0;
        end else if (!init_width_vld && width_ok) begin
            init_width     <= width_enc;
            init_width_vld <= 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // writes and status events
    // -------------------------------------------------------------------------
    wire [31:0] wd = wr_data;

    always @(posedge clk) begin
        if (rst) begin
            bus_num <= 8'h00;
            {cmd_io, cmd_mem, cmd_bme, cmd_perr, cmd_serr, cmd_intx_dis} <= 6'b0;
            {st_mdpe, st_sta, st_rta, st_rma, st_sse, st_dpe} <= 6'b0;
            cache_line_size <= 8'h00;
            int_line  <= 8'h00;
            bar0_r    <= 32'h0;
            bar1_r    <= 32'h0;
            bar2_r    <= 32'h0;
            bar3_r    <= 32'h0;
            pm_state  <= 2'b00;
            msi_en_r  <= 1'b0;
            msi_mme_r <= 3'b000;
            msi_addr_lo <= 32'h0;
            msi_addr_hi <= 32'h0;
            msi_data_r  <= 16'h0;
            dev_ctl   <= DEV_CTL_RESET;
            {ds_ced, ds_nfed, ds_fed, ds_urd} <= 4'b0;
            link_ctl  <= 16'h0;
            dev_ctl2  <= 16'h0;
            link_ctl2 <= {12'h0, MAX_LINK_SPEED};
            dev_ctl3  <= DEV_CTL3_RESET;
        end else begin
            if (cap_bus_en)
                bus_num <= cap_bus;

            // status events (set) - write-1-to-clear below has lower priority
            if (ev_detected_parity)   st_dpe <= 1'b1;
            if (ev_sig_target_abort)  st_sta <= 1'b1;
            if (ev_ur_detected)       ds_urd <= 1'b1;
            if (ev_nonfatal_detected) ds_nfed <= 1'b1;

            if (wr_en) begin
                case (wr_reg)
                    10'd1: begin
                        if (wr_be[0]) begin
                            cmd_io   <= wd[0];
                            cmd_mem  <= wd[1];
                            cmd_bme  <= wd[2];
                            cmd_perr <= wd[6];
                        end
                        if (wr_be[1]) begin
                            cmd_serr     <= wd[8];
                            cmd_intx_dis <= wd[10];
                        end
                        if (wr_be[3]) begin
                            if (wd[24]) st_mdpe <= 1'b0;
                            if (wd[27]) st_sta  <= 1'b0;
                            if (wd[28]) st_rta  <= 1'b0;
                            if (wd[29]) st_rma  <= 1'b0;
                            if (wd[30]) st_sse  <= 1'b0;
                            if (wd[31] && !ev_detected_parity) st_dpe <= 1'b0;
                        end
                    end
                    10'd3:  if (wr_be[0]) cache_line_size <= wd[7:0];
                    10'd4:  bar0_r <= bmu(bar0_r, wd, wr_be, BAR0_WMASK);
                    10'd5:  bar1_r <= bmu(bar1_r, wd, wr_be, BAR1_WMASK);
                    10'd6:  bar2_r <= bmu(bar2_r, wd, wr_be, BAR2_WMASK);
                    10'd7:  bar3_r <= bmu(bar3_r, wd, wr_be, BAR3_WMASK);
                    10'd15: if (wr_be[0]) int_line <= wd[7:0];
                    // PMCSR: only D0 (0) and D3hot (3) are supported
                    10'd17: if (wr_be[0] && (wd[1:0] == 2'b00 || wd[1:0] == 2'b11)) pm_state <= wd[1:0];
                    // MSI
                    10'd18: if (wr_be[2]) begin
                                msi_en_r  <= wd[16];
                                msi_mme_r <= (wd[22:20] > MSI_MMC) ? MSI_MMC : wd[22:20];
                            end
                    10'd19: msi_addr_lo <= bmu(msi_addr_lo, wd, wr_be, 32'hFFFF_FFFC);
                    10'd20: msi_addr_hi <= bmu(msi_addr_hi, wd, wr_be, 32'hFFFF_FFFF);
                    10'd21: msi_data_r  <= bmu({16'h0, msi_data_r}, wd, wr_be, 32'h0000_FFFF);
                    // PCIe Device Control / Status
                    10'd26: begin
                        dev_ctl <= bmu({16'h0, dev_ctl}, wd, wr_be, {16'h0, DEV_CTL_WMASK});
                        if (wr_be[2]) begin
                            if (wd[16]) ds_ced  <= 1'b0;
                            if (wd[17] && !ev_nonfatal_detected) ds_nfed <= 1'b0;
                            if (wd[18]) ds_fed  <= 1'b0;
                            if (wd[19] && !ev_ur_detected) ds_urd <= 1'b0;
                        end
                    end
                    10'd28: link_ctl  <= bmu({16'h0, link_ctl},  wd, wr_be, {16'h0, LINK_CTL_WMASK});
                    10'd34: dev_ctl2  <= bmu({16'h0, dev_ctl2},  wd, wr_be, {16'h0, DEV_CTL2_WMASK});
                    10'd36: link_ctl2 <= bmu({16'h0, link_ctl2}, wd, wr_be, {16'h0, LINK_CTL2_WMASK});
                    // Device Control 3 [6:3]: stored only, L0p is not implemented (G14)
                    DW_DEV3 + 10'd2: if (FS && wr_be[0]) dev_ctl3 <= wd[6:3];
                    default: ;
                endcase
            end
        end
    end

endmodule

`default_nettype wire
