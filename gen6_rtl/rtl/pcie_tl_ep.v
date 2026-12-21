// =============================================================================
// pcie_tl_ep.v - PCIe Transaction Layer Endpoint, top level
//
//   dl2tl_* (from DL) -> RX FIFO -> pcie_tl_ep_core -> tl2dl_* (to DL)
//                                        |      ^
//                       BAR0/1/2 RAMs <--+      +-- fc_lim_* / fc_inf / dl_up (from DL)
//
// TL <-> DL interface (doc/architecture.md section 4.1)
//   tl2dl_*  TLP to transmit: header, data (and ECRC when TD=1), one DW per
//            clock, valid/ready, last on the final DW. The DL adds the
//            sequence number and LCRC.
//   dl2tl_*  received TLP after the DL's LCRC and sequence checks (good TLPs
//            only). dl2tl_ready comes from the RX FIFO. The DL does not need
//            to honour it when the FIFO is sized for the advertised credits.
//   fc_rel_* credits released as RX TLPs are consumed: one pulse per TLP
//            = 1 header credit + fc_rel_data data credits (CREDITS_ALLOCATED
//            in the DL, spec 2.6.1.2).
//   fc_lim_* CREDIT_LIMIT per type from the DL; TX is gated on them.
//   dl_up    DL_Up. This is an Upstream Port, so DL_Down is handled as a
//            reset of the Transaction Layer (spec 2.9.1): registers return
//            to defaults, except sticky (RWS) bits, which only rst clears
//            (Device Control bit 10, Aux Power PM Enable), and TLPs in
//            flight are dropped.
//
// Gen6 configuration sidebands (G15, see pcie_tl_ep_cfg): flit_mode_status
// and eq_status_64g come from the PL (flit_mode_active, eq_status[15:12]);
// flit_mode_dis (Link Control Flit Mode Disable) and target_link_speed
// (Link Control 2) go to the PL (flit_dis, target_rate = speed - 1).
//
// dl2tl_overflow goes sticky if the RX FIFO ever overflows (credits too
// large for RX_FIFO_AW).
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_tl_ep #(
    parameter [15:0] VENDOR_ID        = 16'h1234,
    parameter [15:0] DEVICE_ID        = 16'h00FF,
    parameter [7:0]  REVISION_ID      = 8'h00,
    parameter [23:0] CLASS_CODE       = 24'h058000,
    parameter [15:0] SUBSYS_VENDOR_ID = 16'h1234,
    parameter [15:0] SUBSYS_ID        = 16'h0001,
    parameter integer BAR0_AW         = 12,      // 4 KB, 32-bit memory
    parameter integer BAR1_AW         = 8,       // 256 B, I/O
    parameter integer BAR2_AW         = 16,      // 64 KB, 64-bit prefetchable memory
    parameter [2:0]  MPS_SUPPORTED    = 3'd2,    // 512 B
    parameter [2:0]  MSI_MMC          = 3'd5,
    parameter [3:0]  MAX_LINK_SPEED   = 4'd6,    // 64 GT/s (needs FLIT_SUPPORTED)
    parameter integer FLIT_SUPPORTED  = 1,       // Flit Mode Supported (PCIe Capabilities bit 15)
    parameter integer FLIT_MODE       = `PCIE_NON_FLIT_MODE,  // flit (Gen6) is reserved
    parameter integer DATA_W          = 32,      // TL implements 32 today
    parameter integer NUM_LANES       = 1,       // Max Link Width (1,2,4,8,12,16,32)
    parameter integer PAYLOAD_LE      = 0,
    parameter integer RX_FIFO_AW      = 11       // 2048 DWs
) (
    input  wire        clk,
    input  wire        rst,

    // ---- DL -> TL: received TLPs ----
    input  wire        dl2tl_valid,
    input  wire [31:0] dl2tl_data,
    input  wire        dl2tl_last,
    output wire        dl2tl_ready,

    // ---- TL -> DL: TLPs to transmit ----
    output wire        tl2dl_valid,
    output wire [31:0] tl2dl_data,
    output wire        tl2dl_last,
    input  wire        tl2dl_ready,

    // ---- DL status and partner credit limits ----
    input  wire        dl_up,
    input  wire [11:0] fc_lim_ph,
    input  wire [15:0] fc_lim_pd,
    input  wire [11:0] fc_lim_nph,
    input  wire [15:0] fc_lim_npd,
    input  wire [11:0] fc_lim_cplh,
    input  wire [15:0] fc_lim_cpld,
    input  wire [5:0]  fc_inf,          // infinite: {cpld, cplh, npd, nph, pd, ph}
    input  wire [1:0]  fc_hdr_scale,
    input  wire [1:0]  fc_data_scale,

    input  wire        msi_req,
    input  wire [4:0]  msi_vector,
    output wire        msi_ready,
    output wire        msi_sent,
    output wire        msi_fail,

    input  wire [3:0]  link_speed,
    input  wire [5:0]  link_width,
    input  wire        flit_mode_status,   // PL flit_mode_active
    input  wire [3:0]  eq_status_64g,      // PL eq_status[15:12]
    output wire        flit_mode_dis,      // to the PL flit_dis
    output wire [3:0]  target_link_speed,  // to the PL target_rate (speed n = rate n-1)

    output wire        fc_rel_valid,
    output wire [1:0]  fc_rel_type,
    output wire [8:0]  fc_rel_data,

    output wire [7:0]  bus_num,
    output wire        mem_enable,
    output wire        bus_master_enable,
    output wire        msi_enable,
    output wire [2:0]  max_payload_size,
    output wire        err_ur,
    output wire        err_malformed,
    output wire        err_poisoned,
    output wire        err_unexp_cpl,
    output wire        dl2tl_overflow
);

    pcie_param_check #(
        .FLIT_MODE(FLIT_MODE), .DATA_W(DATA_W), .NUM_LANES(NUM_LANES), .DATA_W_IMPL(32),
        .FLIT_SUPPORT(FLIT_SUPPORTED)
    ) u_param_check ();

    localparam [5:0] MAX_LINK_WIDTH = NUM_LANES;

    // DL_Down resets the Transaction Layer of this Upstream Port (spec 2.9.1)
    wire tl_rst = rst || !dl_up;

    // ---- RX FIFO (not ready while DL_Down) ----
    wire        fifo_in_ready;
    assign      dl2tl_ready = fifo_in_ready && dl_up;
    wire        q_valid, q_ready;
    wire [32:0] q_data;

    pcie_tl_fifo #(.W(33), .AW(RX_FIFO_AW)) u_rx_fifo (
        .clk(clk), .rst(tl_rst),
        .in_valid(dl2tl_valid), .in_data({dl2tl_last, dl2tl_data}), .in_ready(fifo_in_ready),
        .out_valid(q_valid), .out_data(q_data), .out_ready(q_ready),
        .overflow(dl2tl_overflow)
    );

    // ---- core ----
    wire [1:0]  mem_bar;
    wire [29:0] mem_addr;
    wire        mem_we, mem_re;
    wire [3:0]  mem_be;
    wire [31:0] mem_wdata;
    reg  [31:0] mem_rdata;

    pcie_tl_ep_core #(
        .VENDOR_ID(VENDOR_ID), .DEVICE_ID(DEVICE_ID), .REVISION_ID(REVISION_ID),
        .CLASS_CODE(CLASS_CODE), .SUBSYS_VENDOR_ID(SUBSYS_VENDOR_ID), .SUBSYS_ID(SUBSYS_ID),
        .BAR0_AW(BAR0_AW), .BAR1_AW(BAR1_AW), .BAR2_AW(BAR2_AW),
        .MPS_SUPPORTED(MPS_SUPPORTED), .MSI_MMC(MSI_MMC),
        .MAX_LINK_SPEED(MAX_LINK_SPEED), .MAX_LINK_WIDTH(MAX_LINK_WIDTH), .FLIT_SUPPORTED(FLIT_SUPPORTED),
        .PAYLOAD_LE(PAYLOAD_LE)
    ) u_core (
        .clk(clk), .rst(tl_rst), .rst_sticky(rst),
        .rx_valid(q_valid), .rx_data(q_data[31:0]), .rx_last(q_data[32]), .rx_ready(q_ready),
        .tx_valid(tl2dl_valid), .tx_data(tl2dl_data), .tx_last(tl2dl_last), .tx_ready(tl2dl_ready),
        .mem_bar(mem_bar), .mem_addr(mem_addr), .mem_we(mem_we), .mem_be(mem_be),
        .mem_wdata(mem_wdata), .mem_re(mem_re), .mem_rdata(mem_rdata),
        .msi_req(msi_req), .msi_vector(msi_vector), .msi_ready(msi_ready),
        .msi_sent(msi_sent), .msi_fail(msi_fail),
        .dl_up(dl_up),
        .fc_lim_ph(fc_lim_ph), .fc_lim_pd(fc_lim_pd),
        .fc_lim_nph(fc_lim_nph), .fc_lim_npd(fc_lim_npd),
        .fc_lim_cplh(fc_lim_cplh), .fc_lim_cpld(fc_lim_cpld),
        .fc_inf(fc_inf), .fc_hdr_scale(fc_hdr_scale), .fc_data_scale(fc_data_scale),
        .link_speed(link_speed), .link_width(link_width),
        .flit_mode_status(flit_mode_status), .eq_status_64g(eq_status_64g),
        .flit_mode_dis(flit_mode_dis), .target_link_speed(target_link_speed),
        .fc_rel_valid(fc_rel_valid), .fc_rel_type(fc_rel_type), .fc_rel_data(fc_rel_data),
        .bus_num(bus_num), .mem_enable(mem_enable), .bus_master_enable(bus_master_enable),
        .msi_enable(msi_enable), .max_payload_size(max_payload_size),
        .err_ur(err_ur), .err_malformed(err_malformed), .err_poisoned(err_poisoned),
        .err_unexp_cpl(err_unexp_cpl)
    );

    // ---- BAR RAMs ----
    localparam integer R0_AW = (BAR0_AW > 2) ? BAR0_AW - 2 : 1;
    localparam integer R1_AW = (BAR1_AW > 2) ? BAR1_AW - 2 : 1;
    localparam integer R2_AW = (BAR2_AW > 2) ? BAR2_AW - 2 : 1;

    wire [31:0] rd0, rd1, rd2;
    reg  [1:0]  rd_bar_q;

    always @(posedge clk)
        if (mem_re) rd_bar_q <= mem_bar;

    always @* begin
        case (rd_bar_q)
            2'd0:    mem_rdata = rd0;
            2'd1:    mem_rdata = rd1;
            default: mem_rdata = rd2;
        endcase
    end

    pcie_tl_ep_ram #(.AW(R0_AW)) u_bar0_ram (
        .clk(clk), .addr(mem_addr[R0_AW-1:0]),
        .we(mem_we && mem_bar == 2'd0), .be(mem_be), .wdata(mem_wdata),
        .re(mem_re && mem_bar == 2'd0), .rdata(rd0)
    );
    pcie_tl_ep_ram #(.AW(R1_AW)) u_bar1_ram (
        .clk(clk), .addr(mem_addr[R1_AW-1:0]),
        .we(mem_we && mem_bar == 2'd1), .be(mem_be), .wdata(mem_wdata),
        .re(mem_re && mem_bar == 2'd1), .rdata(rd1)
    );
    pcie_tl_ep_ram #(.AW(R2_AW)) u_bar2_ram (
        .clk(clk), .addr(mem_addr[R2_AW-1:0]),
        .we(mem_we && mem_bar == 2'd2), .be(mem_be), .wdata(mem_wdata),
        .re(mem_re && mem_bar == 2'd2), .rdata(rd2)
    );

endmodule

`default_nettype wire
