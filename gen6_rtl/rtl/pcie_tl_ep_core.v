// =============================================================================
// pcie_tl_ep_core.v - PCIe Transaction Layer Endpoint (function 0)
//
// Synthesizable Verilog-2001 rewrite of the endpoint behaviour of
// cocotbext-pcie (Function / Endpoint / MemoryEndpoint), checked against
// PCIe Base Spec 5.0 chapter 2.
//
// TLP interface: one 32-bit DW per clock, DW0 first, valid/data/last/ready.
// Header DWs use the spec's layout with byte 0 in bits [31:24] (Fmt at [31:29]).
// Payload DWs also carry the lowest-address byte in [31:24] (wire order)
// unless PAYLOAD_LE = 1, which takes byte 0 from [7:0] instead (this matches
// the SIV VIP's current payload packing; see VIP issue 1 in the handoff).
//
// What it does
//   RX   MRd32/64      BAR hit + Memory Space enabled -> CplD(s), split on MPS / RCB
//                      otherwise -> Cpl UR
//        MWr32/64      BAR hit + Memory Space enabled -> write with byte enables
//                      otherwise / poisoned -> dropped (UR detected)
//        IORd / IOWr   BAR1 hit + I/O Space enabled -> CplD / Cpl, otherwise Cpl UR
//        CfgRd0/CfgWr0 dev 0, fn 0 -> CplD / Cpl, captures the bus number
//                      other dev/fn or poisoned CfgWr -> Cpl UR
//        CfgRd1/CfgWr1, MRdLk, AtomicOps -> Cpl UR
//        Messages, Completions, TLP prefixes, unknown -> dropped
//        TD=1: the ECRC DW is consumed and ignored
//   TX   completions (above) and MSI memory writes (msi_req)
//
// Simplifications (round 1)
//   * one non-posted request in flight: RX is stalled (rx_ready = 0) while
//     its completion is sent. Put a FIFO in front (pcie_tl_ep does).
//   * no TLP-level ECRC generation/checking, no Message TLPs, no INTx, no AER.
//   * flow control: credits are reported as released (fc_rel_*) once a TLP is
//     consumed (one header credit per pulse). TX is gated by the link
//     partner's credits through pcie_tl_fc_gate (spec 2.6.1.2). The gate is
//     checked once per TLP: per completion of a split read, and per MSI.
//     A completion blocked by credits also blocks a pending MSI behind it
//     (Completion credits are normally infinite for EP/RC partners).
// =============================================================================
`default_nettype none

module pcie_tl_ep_core #(
    parameter [15:0] VENDOR_ID        = 16'h1234,
    parameter [15:0] DEVICE_ID        = 16'h00FF,
    parameter [7:0]  REVISION_ID      = 8'h00,
    parameter [23:0] CLASS_CODE       = 24'h058000,
    parameter [15:0] SUBSYS_VENDOR_ID = 16'h1234,
    parameter [15:0] SUBSYS_ID        = 16'h0001,
    parameter integer BAR0_AW         = 12,
    parameter integer BAR1_AW         = 8,
    parameter integer BAR2_AW         = 16,     // <= 32 for the app address port
    parameter [2:0]  MPS_SUPPORTED    = 3'd2,
    parameter [2:0]  MSI_MMC          = 3'd5,
    parameter [3:0]  MAX_LINK_SPEED   = 4'd6,     // 64 GT/s
    parameter integer FLIT_SUPPORTED  = 1,      // Flit Mode Supported (Gen6 registers, G15)
    parameter [5:0]  MAX_LINK_WIDTH   = 6'd16,
    parameter integer PAYLOAD_LE      = 0
) (
    input  wire        clk,
    input  wire        rst,             // TL reset: rst or DL_Down
    input  wire        rst_sticky,      // sticky config bits only: rst

    // ---- RX TLP stream (link partner -> endpoint) ----
    input  wire        rx_valid,
    input  wire [31:0] rx_data,
    input  wire        rx_last,
    output wire        rx_ready,

    // ---- TX TLP stream (endpoint -> link partner) ----
    output wire        tx_valid,
    output wire [31:0] tx_data,
    output wire        tx_last,
    input  wire        tx_ready,

    // ---- application memory port (BAR-backed storage) ----
    // bar: 0 = BAR0, 1 = BAR1 (I/O), 2 = BAR2/3. addr = DW offset in the BAR.
    // Data is little endian (byte k of the DW at [8k+7:8k]).
    // Read data must be valid exactly one clock after mem_re.
    output reg  [1:0]  mem_bar,
    output reg  [29:0] mem_addr,
    output reg         mem_we,
    output reg  [3:0]  mem_be,
    output reg  [31:0] mem_wdata,
    output reg         mem_re,
    input  wire [31:0] mem_rdata,

    // ---- MSI request ----
    input  wire        msi_req,         // request (held until msi_ready)
    input  wire [4:0]  msi_vector,
    output wire        msi_ready,       // high when a new request can be taken
    output reg         msi_sent,        // pulse: MSI write fully queued for TX
    output reg         msi_fail,        // pulse: request dropped (MSI or BME disabled)

    // ---- TX flow-control credits from the DL (pcie_tl_fc_gate) ----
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

    // ---- link state (for Link Status) ----
    input  wire [3:0]  link_speed,
    input  wire [5:0]  link_width,
    input  wire        flit_mode_status, // PL flit_mode_active (Link Status 2)
    input  wire [3:0]  eq_status_64g,    // PL eq_status[15:12] (64.0 GT/s Status)
    output wire        flit_mode_dis,    // Link Control Flit Mode Disable (PL flit_dis)
    output wire [3:0]  target_link_speed,// Link Control 2 Target Link Speed

    // ---- flow-control credit release (1 pulse per consumed TLP = 1 hdr credit) ----
    output reg         fc_rel_valid,
    output reg  [1:0]  fc_rel_type,     // 0 = posted, 1 = non-posted, 2 = completion
    output reg  [8:0]  fc_rel_data,     // data credits (4 DW units)

    // ---- status / debug ----
    output wire [7:0]  bus_num,
    output wire        mem_enable,
    output wire        bus_master_enable,
    output wire        msi_enable,
    output wire [2:0]  max_payload_size,
    output reg         err_ur,          // pulse: request treated as Unsupported
    output reg         err_malformed,   // pulse: malformed TLP dropped
    output reg         err_poisoned,    // pulse: poisoned TLP received
    output reg         err_unexp_cpl    // pulse: completion received (EP issues no reads)
);

    // =========================================================================
    // byte order helpers
    // =========================================================================
    function [31:0] pl2le;   // payload wire DW -> little-endian data
        input [31:0] d;
        begin
            pl2le = (PAYLOAD_LE != 0) ? d : {d[7:0], d[15:8], d[23:16], d[31:24]};
        end
    endfunction

    // =========================================================================
    // configuration space
    // =========================================================================
    wire [31:0] bar0, bar1, bar2, bar3;
    wire        io_enable;
    wire        rcb_128;
    wire [2:0]  msi_mme;
    wire [63:0] msi_addr;
    wire [15:0] msi_data;
    wire [2:0]  mrrs_unused;
    wire        ext_tag_unused;
    wire [1:0]  pstate_unused;

    reg         cfg_wr_en;
    reg  [9:0]  cfg_wr_reg;
    reg  [31:0] cfg_wr_data;
    reg  [3:0]  cfg_wr_be;
    wire [31:0] cfg_rd_data;
    reg         cap_bus_en;
    reg         ev_ur, ev_dpe;



    wire [15:0] my_id = {bus_num, 5'd0, 3'd0};

    // BAR address masks (address bits that select the BAR)
    localparam [31:0] BAR0_M  = (BAR0_AW == 0) ? 32'h0 : ~((32'h1 << BAR0_AW) - 32'h1);
    localparam [31:0] BAR1_M  = (BAR1_AW == 0) ? 32'h0 : ~((32'h1 << BAR1_AW) - 32'h1);
    localparam [63:0] BAR2_M  = (BAR2_AW == 0) ? 64'h0 : ~((64'h1 << BAR2_AW) - 64'h1);

    // =========================================================================
    // RX: header capture
    // =========================================================================
    localparam [1:0] R_HDR = 2'd0, R_DATA = 2'd1, R_DISP = 2'd2, R_WAIT = 2'd3;
    reg [1:0]  rstate;
    reg [31:0] h0, h1, h2, h3;
    reg [2:0]  hcnt;
    reg [10:0] pcnt;           // payload DWs received
    reg [31:0] pdw0;           // first payload DW (for CfgWr / IOWr)

    assign rx_ready = (rstate == R_HDR) || (rstate == R_DATA);
    wire rx_fire = rx_valid && rx_ready;

    // ---- decode (from captured header) ----
    wire [2:0]  h_fmt    = h0[31:29];
    wire [4:0]  h_type   = h0[28:24];
    wire [9:0]  h_tag    = {h0[23], h0[19], h1[15:8]};
    wire [2:0]  h_tc     = h0[22:20];
    wire [2:0]  h_attr   = {h0[18], h0[13:12]};
    wire        h_td     = h0[15];
    wire        h_ep     = h0[14];
    wire [10:0] h_len    = (h0[9:0] == 10'd0) ? 11'd1024 : {1'b0, h0[9:0]};
    wire [15:0] h_reqid  = h1[31:16];
    wire [3:0]  h_lbe    = h1[7:4];
    wire [3:0]  h_fbe    = h1[3:0];
    wire        h_4dw    = h_fmt[0];
    wire        h_data   = h_fmt[1];
    wire [63:0] h_addr   = h_4dw ? {h2, h3[31:2], 2'b00} : {32'h0, h2[31:2], 2'b00};
    wire [7:0]  h_cfg_bus = h2[31:24];
    wire [4:0]  h_cfg_dev = h2[23:19];
    wire [2:0]  h_cfg_fn  = h2[18:16];
    wire [9:0]  h_cfg_reg = h2[11:2];

    wire t_prefix = h_fmt[2];
    wire t_mrd    = !t_prefix && !h_data && h_type == 5'b00000;
    wire t_mrdlk  = !t_prefix && !h_data && h_type == 5'b00001;
    wire t_mwr    = !t_prefix &&  h_data && h_type == 5'b00000;
    wire t_iord   = h_fmt == 3'b000 && h_type == 5'b00010;
    wire t_iowr   = h_fmt == 3'b010 && h_type == 5'b00010;
    wire t_cfgrd0 = h_fmt == 3'b000 && h_type == 5'b00100;
    wire t_cfgwr0 = h_fmt == 3'b010 && h_type == 5'b00100;
    wire t_cfg1   = (h_fmt == 3'b000 || h_fmt == 3'b010) && h_type == 5'b00101;
    wire t_cpl    = !t_prefix && (h_type == 5'b01010 || h_type == 5'b01011);
    wire t_msg    = !t_prefix && h_4dw && h_type[4:3] == 2'b10;
    wire t_atomic = !t_prefix && h_data && (h_type == 5'b01100 || h_type == 5'b01101 || h_type == 5'b01110);
    wire t_np     = t_mrd || t_mrdlk || t_iord || t_iowr || t_cfgrd0 || t_cfgwr0 || t_cfg1 || t_atomic;

    pcie_tl_ep_cfg #(
        .VENDOR_ID(VENDOR_ID), .DEVICE_ID(DEVICE_ID), .REVISION_ID(REVISION_ID),
        .CLASS_CODE(CLASS_CODE), .SUBSYS_VENDOR_ID(SUBSYS_VENDOR_ID), .SUBSYS_ID(SUBSYS_ID),
        .BAR0_AW(BAR0_AW), .BAR1_AW(BAR1_AW), .BAR2_AW(BAR2_AW),
        .MPS_SUPPORTED(MPS_SUPPORTED), .MSI_MMC(MSI_MMC),
        .MAX_LINK_SPEED(MAX_LINK_SPEED), .MAX_LINK_WIDTH(MAX_LINK_WIDTH), .INT_PIN(8'h00),
        .FLIT_SUPPORTED(FLIT_SUPPORTED)
    ) u_cfg (
        .clk(clk), .rst(rst), .rst_sticky(rst_sticky),
        .rd_reg(h_cfg_reg), .rd_data(cfg_rd_data),
        .wr_en(cfg_wr_en), .wr_reg(cfg_wr_reg), .wr_data(cfg_wr_data), .wr_be(cfg_wr_be),
        .cap_bus_en(cap_bus_en), .cap_bus(h_cfg_bus),
        .ev_ur_detected(ev_ur), .ev_nonfatal_detected(ev_ur), .ev_detected_parity(ev_dpe),
        .ev_sig_target_abort(1'b0),
        .link_speed(link_speed), .link_width(link_width),
        .flit_mode_status(flit_mode_status), .eq_status_64g(eq_status_64g),
        .bus_num(bus_num), .io_enable(io_enable), .mem_enable(mem_enable),
        .bus_master_enable(bus_master_enable),
        .bar0(bar0), .bar1(bar1), .bar2(bar2), .bar3(bar3),
        .max_payload_size(max_payload_size), .max_read_request_size(mrrs_unused),
        .rcb_128(rcb_128), .ext_tag_enable(ext_tag_unused),
        .msi_enable(msi_enable), .msi_mme(msi_mme), .msi_addr(msi_addr), .msi_data(msi_data),
        .power_state(pstate_unused),
        .flit_mode_dis(flit_mode_dis), .target_link_speed(target_link_speed)
    );

    // ---- BAR decode ----
    wire hit_bar0 = (BAR0_AW != 0) && h_addr[63:32] == 32'h0 && ((h_addr[31:0] ^ bar0) & BAR0_M) == 32'h0;
    wire hit_bar2 = (BAR2_AW != 0) && ((h_addr ^ {bar3, bar2}) & BAR2_M) == 64'h0;
    wire hit_bar1 = (BAR1_AW != 0) && !h_4dw && ((h_addr[31:0] ^ bar1) & BAR1_M) == 32'h0;
    wire mem_hit  = mem_enable && (hit_bar0 || hit_bar2);
    wire io_hit   = io_enable && hit_bar1;
    wire [1:0]  hit_bar = hit_bar0 ? 2'd0 : 2'd2;
    wire [29:0] mem_off = hit_bar0 ? (h_addr[31:2] & ~BAR0_M[31:2]) : (h_addr[31:2] & ~BAR2_M[31:2]);
    wire [29:0] io_off  = h_addr[31:2] & ~BAR1_M[31:2];
    wire cfg_match = h_cfg_dev == 5'd0 && h_cfg_fn == 3'd0;

    // ---- byte count / lower address for memory reads (spec 2.3.1.1) ----
    wire [1:0] fb_off = h_fbe[0] ? 2'd0 : h_fbe[1] ? 2'd1 : h_fbe[2] ? 2'd2 : h_fbe[3] ? 2'd3 : 2'd0;
    wire [3:0] be_end = (h_len == 11'd1) ? h_fbe : h_lbe;
    wire [1:0] lb_off = be_end[3] ? 2'd0 : be_end[2] ? 2'd1 : be_end[1] ? 2'd2 : be_end[0] ? 2'd3 : 2'd0;
    wire [12:0] mrd_bc = (h_len == 11'd1 && h_fbe == 4'h0) ? 13'd1
                       : ({h_len, 2'b00} - {11'd0, fb_off} - {11'd0, lb_off});
    wire [6:0]  mrd_la = {h_addr[6:2], fb_off};

    // malformed checks we enforce (cocotbext Tlp.check() equivalents)
    wire bad_cfg_io = (t_iord || t_iowr || t_cfgrd0 || t_cfgwr0 || t_cfg1) &&
                      (h_len != 11'd1 || h_lbe != 4'h0 || h0[11:10] != 2'b00 || h_tc != 3'd0);

    // =========================================================================
    // Completion request to the TX side
    // =========================================================================
    reg        cq_valid;          // set in R_DISP, cleared by TX
    reg [2:0]  cq_status;         // 0 SC, 1 UR, 4 CA
    reg        cq_data;           // completion carries data
    reg        cq_mem;            // data comes from memory (else cq_word)
    reg        cq_split;          // MRd: split on MPS / RCB
    reg [10:0] cq_len;
    reg [12:0] cq_bc;
    reg [6:0]  cq_la;
    reg [1:0]  cq_bar;
    reg [29:0] cq_addr;
    reg [31:0] cq_word;           // little endian
    reg [15:0] cq_reqid;
    reg [9:0]  cq_tag;
    reg [2:0]  cq_tc;
    reg [2:0]  cq_attr;
    wire       cq_done;           // from TX: completion fully issued

    // =========================================================================
    // RX state machine
    // =========================================================================
    wire [2:0] hdr_need = (hcnt == 3'd0) ? (rx_data[29] ? 3'd4 : 3'd3) : (h_4dw ? 3'd4 : 3'd3);
    reg        rx_mem_we;
    reg [29:0] rx_mem_addr;
    reg [3:0]  rx_mem_be;
    reg [31:0] rx_mem_wdata;
    reg [1:0]  rx_mem_bar;

    // memory writes are streamed while the payload arrives
    always @* begin
        rx_mem_we    = 1'b0;
        rx_mem_bar   = hit_bar;
        rx_mem_addr  = mem_off + {19'd0, pcnt};
        rx_mem_wdata = pl2le(rx_data);
        if (h_len == 11'd1)               rx_mem_be = h_fbe;
        else if (pcnt == 11'd0)           rx_mem_be = h_fbe;
        else if (pcnt == h_len - 11'd1)   rx_mem_be = h_lbe;
        else                              rx_mem_be = 4'hF;
        if (rstate == R_DATA && rx_fire && t_mwr && mem_hit && !h_ep && pcnt < h_len)
            rx_mem_we = 1'b1;
        // I/O write is performed in R_DISP
        if (rstate == R_DISP && t_iowr && io_hit && !h_ep && !bad_cfg_io && pcnt != 11'd0) begin
            rx_mem_we    = 1'b1;
            rx_mem_bar   = 2'd1;
            rx_mem_addr  = io_off;
            rx_mem_be    = h_fbe;
            rx_mem_wdata = pl2le(pdw0);
        end
    end

    always @(posedge clk) begin
        cfg_wr_en     <= 1'b0;
        cap_bus_en    <= 1'b0;
        ev_ur         <= 1'b0;
        ev_dpe        <= 1'b0;
        fc_rel_valid  <= 1'b0;
        err_ur        <= 1'b0;
        err_malformed <= 1'b0;
        err_poisoned  <= 1'b0;
        err_unexp_cpl <= 1'b0;

        if (rst) begin
            rstate   <= R_HDR;
            hcnt     <= 3'd0;
            pcnt     <= 11'd0;
            cq_valid <= 1'b0;
            h0 <= 32'h0; h1 <= 32'h0; h2 <= 32'h0; h3 <= 32'h0;
        end else begin
            if (cq_done)
                cq_valid <= 1'b0;

            case (rstate)
            // -----------------------------------------------------------------
            R_HDR: if (rx_fire) begin
                case (hcnt)
                    3'd0: h0 <= rx_data;
                    3'd1: h1 <= rx_data;
                    3'd2: h2 <= rx_data;
                    default: h3 <= rx_data;
                endcase
                pcnt <= 11'd0;
                if (hcnt + 3'd1 == hdr_need) begin
                    hcnt   <= 3'd0;
                    rstate <= rx_last ? R_DISP : R_DATA;
                end else if (rx_last) begin
                    hcnt   <= 3'd0;           // runt TLP
                    err_malformed <= 1'b1;
                end else begin
                    hcnt <= hcnt + 3'd1;
                end
            end
            // -----------------------------------------------------------------
            R_DATA: if (rx_fire) begin
                if (pcnt == 11'd0) pdw0 <= rx_data;
                if (pcnt != 11'h7FF) pcnt <= pcnt + 11'd1;
                if (rx_last) rstate <= R_DISP;
            end
            // -----------------------------------------------------------------
            R_DISP: begin
                // defaults for a completion
                cq_status <= 3'd0;
                cq_data   <= 1'b0;
                cq_mem    <= 1'b0;
                cq_split  <= 1'b0;
                cq_len    <= 11'd1;
                cq_bc     <= 13'd4;
                cq_la     <= 7'd0;
                cq_bar    <= 2'd0;
                cq_addr   <= 30'd0;
                cq_word   <= cfg_rd_data;
                cq_reqid  <= h_reqid;
                cq_tag    <= h_tag;
                cq_tc     <= h_tc;
                cq_attr   <= h_attr;

                fc_rel_valid <= 1'b1;
                fc_rel_type  <= t_cpl ? 2'd2 : (t_np ? 2'd1 : 2'd0);
                fc_rel_data  <= h_data ? ((h_len + 11'd3) >> 2) : 9'd0;

                if (h_ep) begin
                    err_poisoned <= 1'b1;
                    ev_dpe       <= 1'b1;
                end

                rstate <= R_HDR;

                if (t_prefix) begin
                    // TLP prefixes are not supported: drop (cocotbext cannot parse them either)
                    err_malformed <= 1'b1;
                end else if (bad_cfg_io || (h_data && pcnt < h_len && (t_iowr || t_cfgwr0 || t_cfg1))) begin
                    err_malformed <= 1'b1;            // spec: drop, no completion
                end else if (t_mrd) begin
                    cq_valid <= 1'b1;
                    rstate   <= R_WAIT;
                    cq_bc    <= mrd_bc;
                    cq_la    <= mrd_la;
                    if (mem_hit) begin
                        cq_data  <= 1'b1;
                        cq_mem   <= 1'b1;
                        cq_split <= 1'b1;
                        cq_len   <= h_len;
                        cq_bar   <= hit_bar;
                        cq_addr  <= mem_off;
                    end else begin
                        cq_status <= 3'd1;            // UR
                        err_ur <= 1'b1; ev_ur <= 1'b1;
                    end
                end else if (t_mwr) begin
                    if (!mem_hit) begin
                        err_ur <= 1'b1; ev_ur <= 1'b1; // posted: no completion
                    end
                end else if (t_iord) begin
                    cq_valid <= 1'b1;
                    rstate   <= R_WAIT;
                    if (io_hit) begin
                        cq_data <= 1'b1;
                        cq_mem  <= 1'b1;
                        cq_bar  <= 2'd1;
                        cq_addr <= io_off;
                    end else begin
                        cq_status <= 3'd1;
                        err_ur <= 1'b1; ev_ur <= 1'b1;
                    end
                end else if (t_iowr) begin
                    cq_valid <= 1'b1;
                    rstate   <= R_WAIT;
                    if (!io_hit || h_ep) begin
                        cq_status <= 3'd1;
                        err_ur <= 1'b1; ev_ur <= 1'b1;
                    end
                end else if (t_cfgrd0) begin
                    cq_valid <= 1'b1;
                    rstate   <= R_WAIT;
                    if (cfg_match) begin
                        cq_data    <= 1'b1;
                        cap_bus_en <= 1'b1;
                    end else begin
                        cq_status <= 3'd1;
                    end
                end else if (t_cfgwr0) begin
                    cq_valid <= 1'b1;
                    rstate   <= R_WAIT;
                    if (cfg_match && !h_ep) begin
                        cap_bus_en  <= 1'b1;
                        cfg_wr_en   <= 1'b1;
                        cfg_wr_reg  <= h_cfg_reg;
                        cfg_wr_data <= pl2le(pdw0);
                        cfg_wr_be   <= h_fbe;
                    end else begin
                        cq_status <= 3'd1;
                        if (h_ep) begin err_ur <= 1'b1; ev_ur <= 1'b1; end
                    end
                end else if (t_cfg1 || t_mrdlk || t_atomic) begin
                    cq_valid  <= 1'b1;
                    rstate    <= R_WAIT;
                    cq_status <= 3'd1;
                    err_ur <= 1'b1; ev_ur <= 1'b1;
                end else if (t_cpl) begin
                    err_unexp_cpl <= 1'b1;            // this EP never issues reads
                end else if (t_msg) begin
                    // messages are accepted and ignored
                end else begin
                    err_malformed <= 1'b1;            // unknown Fmt/Type
                end
            end
            // -----------------------------------------------------------------
            R_WAIT: if (!cq_valid || cq_done) rstate <= R_HDR;
            endcase
        end
    end

    // =========================================================================
    // TX: word generator -> 1-cycle stage (memory read latency) -> output FIFO
    // =========================================================================
    localparam [3:0] T_IDLE = 4'd0, T_SETUP = 4'd1, T_CH0 = 4'd2, T_CH1 = 4'd3, T_CH2 = 4'd4,
                     T_CD = 4'd5, T_NEXT = 4'd6, T_M0 = 4'd7, T_M1 = 4'd8, T_M2 = 4'd9,
                     T_M3 = 4'd10, T_MD = 4'd11;
    reg [3:0]  tstate;

    // completion progress
    reg [10:0] c_rem_dw;
    reg [12:0] c_rem_bc;
    reg [6:0]  c_la;
    reg [29:0] c_addr;
    reg [10:0] c_clen;          // DWs in the current completion
    reg [10:0] c_dcnt;          // DWs issued in the current completion
    reg        c_done_r;

    // MSI
    reg        msi_pend;
    reg [4:0]  msi_vec;
    reg        msi_64;
    assign msi_ready = !msi_pend;

    // stage 1
    reg        s1_valid, s1_mem, s1_last;
    reg [31:0] s1_data;

    // output FIFO (depth 4)
    reg [32:0] of_mem [0:3];
    reg [1:0]  of_wp, of_rp;
    reg [2:0]  of_cnt;
    wire       of_push = s1_valid;
    wire       of_pop  = tx_valid && tx_ready;
    wire [31:0] s1_word = s1_mem ? (PAYLOAD_LE != 0 ? mem_rdata
                                    : {mem_rdata[7:0], mem_rdata[15:8], mem_rdata[23:16], mem_rdata[31:24]})
                                 : s1_data;
    assign tx_valid = of_cnt != 3'd0;
    assign tx_data  = of_mem[of_rp][31:0];
    assign tx_last  = of_mem[of_rp][32];

    wire can_issue = ({1'b0, of_cnt} + {3'd0, s1_valid}) < 4'd4;

    // chunk length for the next completion (cocotbext handle_mem_read_tlp rule)
    wire [2:0]  eff_mps = max_payload_size;
    wire [10:0] mps_dw  = 11'd32 << eff_mps;
    wire [4:0]  rcb_off = rcb_128 ? c_la[6:2] : {1'b0, c_la[5:2]};
    wire [10:0] chunk   = (cq_split && c_rem_dw > mps_dw) ? (mps_dw - {6'd0, rcb_off}) : c_rem_dw;

    // header fields
    wire [2:0]  c_fmt  = cq_data ? 3'b010 : 3'b000;
    wire [9:0]  c_lenf = cq_data ? c_clen[9:0] : 10'd0;
    wire [31:0] cpl_dw0 = {c_fmt, 5'b01010, cq_tag[9], cq_tc, cq_tag[8], cq_attr[2], 1'b0, 1'b0,
                           1'b0, 1'b0, cq_attr[1:0], 2'b00, c_lenf};
    wire [31:0] cpl_dw1 = {my_id, cq_status, 1'b0, c_rem_bc[11:0]};
    wire [31:0] cpl_dw2 = {cq_reqid, cq_tag[7:0], 1'b0, c_la};

    wire [31:0] msi_mask = (32'h1 << msi_mme) - 32'h1;
    wire [31:0] msi_val  = ({16'h0, msi_data} & ~msi_mask) | ({27'h0, msi_vec} & msi_mask);
    wire [31:0] msi_dw0  = {msi_64 ? 3'b011 : 3'b010, 5'b00000, 8'h00, 6'h00, 10'd1};
    wire [31:0] msi_dw1  = {my_id, 8'h00, 4'h0, 4'hF};

    reg        iss;            // issue a word this cycle
    reg [31:0] iss_data;
    reg        iss_mem;
    reg        iss_last;

    assign cq_done = c_done_r;

    // ---- TX flow-control gate: one check per TLP ----
    wire        fc_start_msi = (tstate == T_IDLE) && !(cq_valid && !c_done_r) && msi_pend;
    wire        fc_req       = (tstate == T_SETUP) || fc_start_msi;
    wire [1:0]  fc_req_type  = (tstate == T_SETUP) ? 2'd2 : 2'd0;     // Cpl : Posted
    wire [10:0] fc_req_len   = (tstate == T_SETUP) ? (cq_data ? chunk : 11'd0) : 11'd1;
    wire        fc_grant;

    pcie_tl_fc_gate u_fc_gate (
        .clk(clk), .rst(rst), .dl_up(dl_up),
        .fc_lim_ph(fc_lim_ph), .fc_lim_pd(fc_lim_pd),
        .fc_lim_nph(fc_lim_nph), .fc_lim_npd(fc_lim_npd),
        .fc_lim_cplh(fc_lim_cplh), .fc_lim_cpld(fc_lim_cpld),
        .fc_inf(fc_inf), .fc_hdr_scale(fc_hdr_scale), .fc_data_scale(fc_data_scale),
        .req(fc_req), .req_type(fc_req_type), .req_len_dw(fc_req_len), .grant(fc_grant)
    );

    always @* begin
        iss      = 1'b0;
        iss_data = 32'h0;
        iss_mem  = 1'b0;
        iss_last = 1'b0;
        if (can_issue) begin
            case (tstate)
                T_CH0: begin iss = 1'b1; iss_data = cpl_dw0; end
                T_CH1: begin iss = 1'b1; iss_data = cpl_dw1; end
                T_CH2: begin iss = 1'b1; iss_data = cpl_dw2; iss_last = !cq_data; end
                T_CD:  begin
                    iss      = 1'b1;
                    iss_mem  = cq_mem;
                    iss_data = PAYLOAD_LE != 0 ? cq_word
                             : {cq_word[7:0], cq_word[15:8], cq_word[23:16], cq_word[31:24]};
                    iss_last = (c_dcnt == c_clen - 11'd1);
                end
                T_M0:  begin iss = 1'b1; iss_data = msi_dw0; end
                T_M1:  begin iss = 1'b1; iss_data = msi_dw1; end
                T_M2:  begin iss = 1'b1; iss_data = msi_64 ? msi_addr[63:32] : msi_addr[31:0]; end
                T_M3:  begin iss = 1'b1; iss_data = msi_addr[31:0]; end
                T_MD:  begin
                    iss = 1'b1; iss_last = 1'b1;
                    iss_data = PAYLOAD_LE != 0 ? msi_val
                             : {msi_val[7:0], msi_val[15:8], msi_val[23:16], msi_val[31:24]};
                end
                default: ;
            endcase
        end
    end

    // memory port: TX reads have priority (RX is stalled while they happen)
    always @* begin
        mem_re    = iss && iss_mem;
        mem_bar   = mem_re ? cq_bar : rx_mem_bar;
        mem_addr  = mem_re ? (c_addr + {19'd0, c_dcnt}) : rx_mem_addr;
        mem_we    = rx_mem_we && !mem_re;
        mem_be    = rx_mem_be;
        mem_wdata = rx_mem_wdata;
    end

    always @(posedge clk) begin
        c_done_r <= 1'b0;
        msi_sent <= 1'b0;
        msi_fail <= 1'b0;
        if (rst) begin
            tstate   <= T_IDLE;
            msi_pend <= 1'b0;
            s1_valid <= 1'b0;
            of_wp <= 2'd0; of_rp <= 2'd0; of_cnt <= 3'd0;
        end else begin
            // ---- MSI request capture ----
            if (msi_req && !msi_pend) begin
                if (msi_enable && bus_master_enable) begin
                    msi_pend <= 1'b1;
                    msi_vec  <= msi_vector;
                end else begin
                    msi_fail <= 1'b1;
                end
            end

            // ---- stage 1 / output FIFO ----
            s1_valid <= iss;
            s1_mem   <= iss_mem;
            s1_data  <= iss_data;
            s1_last  <= iss_last;
            if (of_push) begin
                of_mem[of_wp] <= {s1_last, s1_word};
                of_wp <= of_wp + 2'd1;
            end
            if (of_pop)
                of_rp <= of_rp + 2'd1;
            of_cnt <= of_cnt + {2'd0, of_push} - {2'd0, of_pop};

            // ---- word generator ----
            case (tstate)
                T_IDLE: begin
                    if (cq_valid && !c_done_r) begin
                        c_rem_dw <= cq_len;
                        c_rem_bc <= cq_bc;
                        c_la     <= cq_la;
                        c_addr   <= cq_addr;
                        tstate   <= T_SETUP;
                    end else if (msi_pend && fc_grant) begin
                        msi_64 <= msi_addr[63:32] != 32'h0;
                        tstate <= T_M0;
                    end
                end
                T_SETUP: if (fc_grant) begin
                    c_clen <= chunk;
                    c_dcnt <= 11'd0;
                    tstate <= T_CH0;
                end
                T_CH0: if (iss) tstate <= T_CH1;
                T_CH1: if (iss) tstate <= T_CH2;
                T_CH2: if (iss) tstate <= cq_data ? T_CD : T_NEXT;
                T_CD:  if (iss) begin
                    c_dcnt <= c_dcnt + 11'd1;
                    if (c_dcnt == c_clen - 11'd1) tstate <= T_NEXT;
                end
                T_NEXT: begin
                    // advance to the next completion of a split read
                    c_rem_dw <= c_rem_dw - c_clen;
                    c_rem_bc <= c_rem_bc - ({c_clen, 2'b00} - {11'd0, c_la[1:0]});
                    c_la     <= {c_la[6:2] + c_clen[4:0], 2'b00};
                    c_addr   <= c_addr + {19'd0, c_clen};
                    if (cq_data && c_rem_dw > c_clen) begin
                        tstate <= T_SETUP;
                    end else begin
                        c_done_r <= 1'b1;
                        tstate   <= T_IDLE;
                    end
                end
                T_M0: if (iss) tstate <= T_M1;
                T_M1: if (iss) tstate <= T_M2;
                T_M2: if (iss) tstate <= msi_64 ? T_M3 : T_MD;
                T_M3: if (iss) tstate <= T_MD;
                T_MD: if (iss) begin
                    msi_pend <= 1'b0;
                    msi_sent <= 1'b1;
                    tstate   <= T_IDLE;
                end
                default: tstate <= T_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
