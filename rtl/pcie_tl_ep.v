// =============================================================================
// pcie_tl_ep.v - PCIe Transaction Layer Endpoint, top level
//
//   rx_* (link partner -> EP) -> RX FIFO -> pcie_tl_ep_core -> tx_* (EP -> partner)
//                                               |
//                                    BAR0 / BAR1 / BAR2 RAMs
//
// The RX side may ignore rx_ready (the SIV bridge has no back-pressure):
// keep RX_FIFO_AW large enough for the traffic and watch rx_overflow.
// =============================================================================
`default_nettype none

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
    parameter [3:0]  MAX_LINK_SPEED   = 4'd5,
    parameter [5:0]  MAX_LINK_WIDTH   = 6'd16,
    parameter integer PAYLOAD_LE      = 0,
    parameter integer RX_FIFO_AW      = 11       // 2048 DWs
) (
    input  wire        clk,
    input  wire        rst,

    input  wire        rx_valid,
    input  wire [31:0] rx_data,
    input  wire        rx_last,
    output wire        rx_ready,

    output wire        tx_valid,
    output wire [31:0] tx_data,
    output wire        tx_last,
    input  wire        tx_ready,

    input  wire        msi_req,
    input  wire [4:0]  msi_vector,
    output wire        msi_ready,
    output wire        msi_sent,
    output wire        msi_fail,

    input  wire [3:0]  link_speed,
    input  wire [5:0]  link_width,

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
    output wire        rx_overflow
);

    // ---- RX FIFO ----
    wire        q_valid, q_ready;
    wire [32:0] q_data;

    pcie_tl_fifo #(.W(33), .AW(RX_FIFO_AW)) u_rx_fifo (
        .clk(clk), .rst(rst),
        .in_valid(rx_valid), .in_data({rx_last, rx_data}), .in_ready(rx_ready),
        .out_valid(q_valid), .out_data(q_data), .out_ready(q_ready),
        .overflow(rx_overflow)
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
        .MAX_LINK_SPEED(MAX_LINK_SPEED), .MAX_LINK_WIDTH(MAX_LINK_WIDTH),
        .PAYLOAD_LE(PAYLOAD_LE)
    ) u_core (
        .clk(clk), .rst(rst),
        .rx_valid(q_valid), .rx_data(q_data[31:0]), .rx_last(q_data[32]), .rx_ready(q_ready),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_last(tx_last), .tx_ready(tx_ready),
        .mem_bar(mem_bar), .mem_addr(mem_addr), .mem_we(mem_we), .mem_be(mem_be),
        .mem_wdata(mem_wdata), .mem_re(mem_re), .mem_rdata(mem_rdata),
        .msi_req(msi_req), .msi_vector(msi_vector), .msi_ready(msi_ready),
        .msi_sent(msi_sent), .msi_fail(msi_fail),
        .link_speed(link_speed), .link_width(link_width),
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
