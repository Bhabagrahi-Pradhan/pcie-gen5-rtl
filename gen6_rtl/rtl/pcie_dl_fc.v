// =============================================================================
// pcie_dl_fc.v - Data Link Layer Flow Control: VC0 initialisation, link
//                partner credit limits (TX side) and own receive buffer
//                credits (RX side)
//
//   pcie_dl_cmsm ──fc_init_start──► [ FC_INIT1 / FC_INIT2 ] ──fc_init2/fc_done──►
//   rx FC DLLPs  ─────────────────► [ CREDIT_LIMIT x6     ] ──fc_lim_* / fc_inf──► TL gate
//   TL fc_rel_*  ─────────────────► [ CREDITS_ALLOCATED x6] ──adv_* / upd_due────► TX arbiter
//   RX TLPs      ─────────────────► [ CREDITS_RECEIVED x6 ] ──rx_overflow────────► RX path
//
// What it does (spec 2.6.1, 3.4, 3.4.2, Table 3-4)
//   * FC init for VC0 (3.4.1). In FC_INIT1 and FC_INIT2, init_tx_due asks the
//     TX arbiter for the set InitFCx-P, -NP, -Cpl in that order
//     (init_tx_type); the arbiter pulses init_tx_done after each one. A new
//     set is asked for every INIT_TX_INTERVAL clocks (paused while
//     pl_timer_hold = 1). FC_INIT1: record HdrFC/DataFC (+ scales) from
//     InitFC1/InitFC2 DLLPs; FI1 when P, NP and Cpl are recorded ->
//     FC_INIT2. FC_INIT2: FI2 on any InitFC2, UpdateFC or TLP for VC0 ->
//     fc_done.
//   * CREDIT_LIMIT per type for the TL gate. A received value 0 at init is
//     infinite (fc_inf). Scaled values are multiplied out (Table 3-4:
//     << 0 / 2 / 4 for scale 01b / 10b / 11b; 00b = not scaled).
//     UpdateFC moves the limit by (new - old) mod 2^[Field Size of that
//     type]. The limits are kept modulo 2^12 (hdr) / 2^16 (data), the
//     largest field sizes, so the TL gate always uses scale 11b masks
//     (fc_tl_hdr_scale / fc_tl_data_scale): one modulus for every type
//     whatever scale each type uses.
//   * CREDITS_ALLOCATED per type (own receive buffers): starts at the ADV_*
//     parameters (0 = infinite) and grows with fc_rel_* from the TL.
//     adv_* gives the HdrFC/DataFC/scale fields for InitFC and UpdateFC
//     DLLPs of type adv_sel. When scaled FC is active the DLLPs carry
//     ADV_HDR_SCALE / ADV_DATA_SCALE, else 00b.
//   * UpdateFC scheduling: upd_due[type] is set when credits of a
//     non-infinite type are released (more often than the minimum of
//     2.6.1.2, which is allowed) and for every non-infinite type every
//     UPD_INTERVAL clocks while dl_up and link_l0 (30 us rule). The arbiter
//     pulses upd_done with upd_done_type.
//   * CREDITS_RECEIVED + Receiver Overflow check (2.6.1.2, optional, done):
//     rx_cr_valid with the credits of a received TLP; rx_overflow
//     (combinational) says the TLP exceeds the credits allocated and must
//     be discarded; the counter is then not moved.
//   * Optional FCPE checks done: non-zero UpdateFC value for a type
//     advertised infinite, and UpdateFC scale different from the InitFC
//     scale while scaled FC is active. fcpe is a one-clock pulse.
//
// FC DLLPs for a VC other than VC0 are ignored (VC1-7 not implemented).
// All state is cleared while dl_inactive = 1.
//
// Flit Mode (flit_mode = 1; spec 6.1 3.4, 3.4.1, Table 3-3, 2.6.1,
// 4.2.3.4.2), Gen6 step G9. Shared Flow Control is always on; this port has
// one VC (Extended VC Count 0), so Table 3-3 rows 3 and 4 apply:
//   * an InitFC set is six DLLPs: P, NP, Cpl [Dedicated] then P, NP, Cpl
//     [Shared] (init_tx_ded). Dedicated credits are advertised [Zero]
//     (value 0, scale 01b); the ADV_* credits are Shared; an infinite type is
//     [Infinite.3] (value 0, scale 00b). The scale fields are always used
//     (Scaled FC must be supported with Flit Mode, Table 3-1).
//   * received: FI1 needs all six values. Shared values give CREDIT_LIMIT:
//     value 0 with scale 00b = infinite, 01b = [Zero] (limit 0), 10b =
//     [Merged] (Cpl only: fc_merged, see below). Dedicated values and
//     Dedicated UpdateFCs are recorded as seen only: TLPs are sent on Shared
//     credits, never with a Flit Mode Local TLP Prefix.
//   * Optimized_Update_FC (rx_ofc: Shared PH, PD, NPH of a VC) moves those
//     limits like an UpdateFC, using the scales of the InitFCs; it also sets
//     FI2. Own P credit releases ask for an Optimized_Update_FC (opt_due /
//     opt_done, contents ofc_data) instead of an UpdateFC-P; NP and Cpl use
//     UpdateFC; the periodic timer still asks for an UpdateFC of every finite
//     type (10 us rule of 4.2.3.4.2: set UPD_INTERVAL accordingly).
// Limits (Flit Mode):
//   * [Merged] received for Shared Cpl (Completions share the Posted pool) is
//     not supported: fc_merged = 1 and the Cpl limit stays 0, so Completions
//     are blocked. A link partner with one VC has no reason to use it.
//   * a link partner that advertises [Zero] Shared credits for a type (Table
//     3-3 rows 9 and 11, only when its Extended VC Count is not 0) blocks
//     that type: Dedicated credits are not used.
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_dl_fc #(
    // own receive buffer credits advertised at init, in credits (0 = infinite).
    // With scaled FC active they must be multiples of the scale unit.
    parameter ADV_PH   = 32,
    parameter ADV_PD   = 256,
    parameter ADV_NPH  = 32,
    parameter ADV_NPD  = 32,
    parameter ADV_CPLH = 0,        // Endpoint: infinite completion credits
    parameter ADV_CPLD = 0,
    parameter ADV_HDR_SCALE  = 2'b01,   // used only when scaled FC is active
    parameter ADV_DATA_SCALE = 2'b01,
    parameter INIT_TX_INTERVAL = 1024,  // clocks between InitFC sets (< 34 us), 1..65535
    parameter UPD_INTERVAL     = 4096   // clocks between periodic UpdateFCs (30 us), 1..65535
) (
    input  wire        clk,
    input  wire        rst,

    // ---- DLCMSM ----
    input  wire        dl_inactive,
    input  wire        fc_init_start,
    output wire        fc_init2,
    output wire        fc_done,
    input  wire        dl_up,
    input  wire        scaled_fc_active,
    input  wire        flit_mode,         // Flit Mode rules (see header); stable while DL is up

    // ---- Physical Layer ----
    input  wire        pl_timer_hold,     // LTSSM in Recovery / Configuration
    input  wire        link_l0,           // link in L0 / L0s

    // ---- received FC DLLPs (from pcie_dl_dllp) ----
    input  wire        rx_fc,
    input  wire [1:0]  rx_fc_kind,
    input  wire [1:0]  rx_fc_type,
    input  wire [2:0]  rx_fc_vc,
    input  wire        rx_fc_ded,         // Flit Mode: Dedicated credits
    input  wire [1:0]  rx_hdr_scale,
    input  wire [7:0]  rx_hdr_fc,
    input  wire [1:0]  rx_data_scale,
    input  wire [11:0] rx_data_fc,
    input  wire        rx_ofc,            // pulse: Optimized_Update_FC (Flit Mode); VC in
                                          // rx_fc_vc, PH in rx_hdr_fc, PD in rx_data_fc
    input  wire [7:0]  rx_ofc_nph,
    input  wire        rx_tlp_seen,       // pulse: a good TLP was received (FI2)

    // ---- link partner limits to the TL gate ----
    output wire [11:0] fc_lim_ph,
    output wire [15:0] fc_lim_pd,
    output wire [11:0] fc_lim_nph,
    output wire [15:0] fc_lim_npd,
    output wire [11:0] fc_lim_cplh,
    output wire [15:0] fc_lim_cpld,
    output wire [5:0]  fc_inf,            // {cpld, cplh, npd, nph, pd, ph}
    output wire [1:0]  fc_tl_hdr_scale,   // always 11b (see header)
    output wire [1:0]  fc_tl_data_scale,
    output reg         fc_merged,         // Flit Mode: [Merged] Shared Cpl received (not supported)

    // ---- credits released by the TL (CREDITS_ALLOCATED) ----
    input  wire        fc_rel_valid,
    input  wire [1:0]  fc_rel_type,
    input  wire [8:0]  fc_rel_data,       // + 1 header credit

    // ---- received TLP credits (CREDITS_RECEIVED) ----
    input  wire        rx_cr_valid,
    input  wire [1:0]  rx_cr_type,
    input  wire [8:0]  rx_cr_data,        // + 1 header credit
    output wire        rx_overflow,       // combinational: discard this TLP

    // ---- FC DLLP transmit requests ----
    output wire        init_tx_due,
    output wire [1:0]  init_tx_kind,      // `PCIE_FCK_INIT1 / _INIT2
    output wire [1:0]  init_tx_type,      // next type of the set
    output wire        init_tx_ded,       // Flit Mode: [Dedicated] (1) or [Shared] (0)
    input  wire        init_tx_done,      // pulse: that InitFC DLLP sent
    output reg  [2:0]  upd_due,           // [type] UpdateFC wanted
    input  wire        upd_done,          // pulse: UpdateFC sent
    input  wire [1:0]  upd_done_type,
    output reg         opt_due,           // Flit Mode: Optimized_Update_FC wanted
    input  wire        opt_done,          // pulse: it was sent
    output wire [31:0] ofc_data,          // its 32 bits (DLP2 in [31:24])

    // ---- DLLP field values of type adv_sel (InitFC and UpdateFC) ----
    input  wire [1:0]  adv_sel,
    input  wire        adv_ded,           // Flit Mode: fields of a [Dedicated] InitFC
    output wire [1:0]  adv_hdr_scale,
    output wire [7:0]  adv_hdr_fc,
    output wire [1:0]  adv_data_scale,
    output wire [11:0] adv_data_fc,

    output reg         fcpe               // pulse: Flow Control Protocol Error
);

    // =========================================================================
    // helpers
    // =========================================================================
    function [2:0] sh;                    // Table 3-4 shift for a scale
        input [1:0] s;
        sh = (s == 2'b11) ? 3'd4 : (s == 2'b10) ? 3'd2 : 3'd0;
    endfunction
    function [11:0] hmask;                // 2^[Field Size] - 1, header
        input [1:0] s;
        hmask = (s == 2'b11) ? 12'hFFF : (s == 2'b10) ? 12'h3FF : 12'h0FF;
    endfunction
    function [15:0] dmask;                // 2^[Field Size] - 1, data
        input [1:0] s;
        dmask = (s == 2'b11) ? 16'hFFFF : (s == 2'b10) ? 16'h3FFF : 16'h0FFF;
    endfunction

    // =========================================================================
    // FC init state machine (VC0)
    // =========================================================================
    localparam S_IDLE = 2'd0, S_INIT1 = 2'd1, S_INIT2 = 2'd2, S_DONE = 2'd3;
    reg [1:0]  st;
    reg [2:0]  fi1_seen;                  // [type] recorded in FC_INIT1
    reg        set_due;                   // a set of three (six) is being sent
    reg [1:0]  set_type;
    reg        set_ded;                   // Flit Mode: Dedicated half of the set
    reg [2:0]  ded_seen;                  // Flit Mode: [type] Dedicated recorded in FC_INIT1
    reg [15:0] init_timer;

    wire rx_fc0 = rx_fc && rx_fc_vc == 3'd0;
    wire rx_init = rx_fc0 && (rx_fc_kind == `PCIE_FCK_INIT1 || rx_fc_kind == `PCIE_FCK_INIT2);

    assign fc_init2     = (st == S_INIT2);
    assign fc_done      = (st == S_DONE);
    assign init_tx_due  = set_due && (st == S_INIT1 || st == S_INIT2);
    assign init_tx_kind = (st == S_INIT2) ? `PCIE_FCK_INIT2 : `PCIE_FCK_INIT1;
    assign init_tx_type = set_type;
    assign init_tx_ded  = set_ded;

    wire rx_ofc0 = rx_ofc && rx_fc_vc == 3'd0;
    wire fi2 = (rx_fc0 && (rx_fc_kind == `PCIE_FCK_INIT2 || rx_fc_kind == `PCIE_FCK_UPDATE))
               || rx_ofc0 || rx_tlp_seen;

    // scales are always used in Flit Mode
    wire       scl    = scaled_fc_active || flit_mode;
    // scales used on our own DLLPs
    wire [1:0] own_hs = scl ? ADV_HDR_SCALE  : 2'b00;
    wire [1:0] own_ds = scl ? ADV_DATA_SCALE : 2'b00;

    // =========================================================================
    // link partner CREDIT_LIMIT (index = `PCIE_FC_*)
    // =========================================================================
    reg [11:0] lim_h [0:2];
    reg [15:0] lim_d [0:2];
    reg [1:0]  rhs   [0:2];               // recorded HdrScale / DataScale
    reg [1:0]  rds   [0:2];
    reg [2:0]  inf_h, inf_d;

    assign fc_lim_ph   = lim_h[0];   assign fc_lim_pd   = lim_d[0];
    assign fc_lim_nph  = lim_h[1];   assign fc_lim_npd  = lim_d[1];
    assign fc_lim_cplh = lim_h[2];   assign fc_lim_cpld = lim_d[2];
    assign fc_inf      = {inf_d[2], inf_h[2], inf_d[1], inf_h[1], inf_d[0], inf_h[0]};
    assign fc_tl_hdr_scale  = 2'b11;
    assign fc_tl_data_scale = 2'b11;

    // received values multiplied out; scale ignored when scaled FC is off
    wire [1:0]  rx_hs_eff = scl ? rx_hdr_scale  : 2'b00;
    wire [1:0]  rx_ds_eff = scl ? rx_data_scale : 2'b00;
    // infinite: value 0 ([Infinite.1] / [Infinite.2]); Flit Mode: value 0 with
    // scale 00b only ([Infinite.3]); 01b is [Zero], 10b [Merged]
    wire        rx_inf_h  = (rx_hdr_fc  == 8'd0)  && (!flit_mode || rx_hdr_scale  == 2'b00);
    wire        rx_inf_d  = (rx_data_fc == 12'd0) && (!flit_mode || rx_data_scale == 2'b00);
    wire        rx_mrg    = flit_mode && (rx_hdr_fc == 8'd0) && (rx_hdr_scale == 2'b10);
    wire        rx_shared = !(flit_mode && rx_fc_ded);
    wire [11:0] rx_h_full = {4'd0, rx_hdr_fc}   << sh(rx_hs_eff);
    wire [15:0] rx_d_full = {4'd0, rx_data_fc}  << sh(rx_ds_eff);
    wire [1:0]  t = (rx_fc_type == 2'b11) ? 2'b00 : rx_fc_type;   // 11b is never decoded

    // UpdateFC: advance by (new - old) mod 2^FS of that type
    wire [11:0] upd_dh = ((({4'd0, rx_hdr_fc}  << sh(rhs[t])) - lim_h[t]) & hmask(rhs[t]));
    wire [15:0] upd_dd = ((({4'd0, rx_data_fc} << sh(rds[t])) - lim_d[t]) & dmask(rds[t]));
    // Optimized_Update_FC: Shared PH (rx_hdr_fc), PD (rx_data_fc), NPH (rx_ofc_nph)
    wire [11:0] ofc_dph  = ((({4'd0, rx_hdr_fc}  << sh(rhs[0])) - lim_h[0]) & hmask(rhs[0]));
    wire [15:0] ofc_dpd  = ((({4'd0, rx_data_fc} << sh(rds[0])) - lim_d[0]) & dmask(rds[0]));
    wire [11:0] ofc_dnph = ((({4'd0, rx_ofc_nph} << sh(rhs[1])) - lim_h[1]) & hmask(rhs[1]));

    // =========================================================================
    // own CREDITS_ALLOCATED / CREDITS_RECEIVED
    // =========================================================================
    reg [11:0] alloc_h [0:2];
    reg [15:0] alloc_d [0:2];
    reg [11:0] recv_h  [0:2];
    reg [15:0] recv_d  [0:2];

    wire [2:0] own_inf_h = {ADV_CPLH == 0, ADV_NPH == 0, ADV_PH == 0};
    wire [2:0] own_inf_d = {ADV_CPLD == 0, ADV_NPD == 0, ADV_PD == 0};

    // DLLP fields for adv_sel: (allocated mod 2^FS) >> shift
    wire [1:0]  as = (adv_sel == 2'b11) ? 2'b00 : adv_sel;
    wire [11:0] adv_h_full = alloc_h[as] & hmask(own_hs);
    wire [15:0] adv_d_full = alloc_d[as] & dmask(own_ds);
    wire [11:0] adv_h_sh   = adv_h_full >> sh(own_hs);
    wire [15:0] adv_d_sh   = adv_d_full >> sh(own_ds);
    // Flit Mode: [Dedicated] = [Zero] (0, scale 01b); infinite = [Infinite.3] (0, scale 00b)
    wire        a_ded = flit_mode && adv_ded;
    assign adv_hdr_scale  = a_ded ? 2'b01 : (flit_mode && own_inf_h[as]) ? 2'b00 : own_hs;
    assign adv_data_scale = a_ded ? 2'b01 : (flit_mode && own_inf_d[as]) ? 2'b00 : own_ds;
    assign adv_hdr_fc     = (a_ded || own_inf_h[as]) ? 8'd0  : adv_h_sh[7:0];
    assign adv_data_fc    = (a_ded || own_inf_d[as]) ? 12'd0 : adv_d_sh[11:0];

    // Optimized_Update_FC (Table 4-18): {0, VC 0, Shared NPH, Shared PH, Shared PD}
    wire [11:0] o_ph  = (alloc_h[0] & hmask(own_hs)) >> sh(own_hs);
    wire [11:0] o_nph = (alloc_h[1] & hmask(own_hs)) >> sh(own_hs);
    wire [15:0] o_pd  = (alloc_d[0] & dmask(own_ds)) >> sh(own_ds);
    assign ofc_data = {1'b0, 3'd0, own_inf_h[1] ? 8'd0 : o_nph[7:0],
                       own_inf_h[0] ? 8'd0 : o_ph[7:0], own_inf_d[0] ? 12'd0 : o_pd[11:0]};

    // Receiver Overflow (Equation 2-6) on the credits after this TLP
    wire [1:0]  ct = (rx_cr_type == 2'b11) ? 2'b00 : rx_cr_type;
    wire [11:0] cr_h_after = recv_h[ct] + 12'd1;
    wire [15:0] cr_d_after = recv_d[ct] + {7'd0, rx_cr_data};
    wire [11:0] room_h = (alloc_h[ct] - cr_h_after) & hmask(own_hs);
    wire [15:0] room_d = (alloc_d[ct] - cr_d_after) & dmask(own_ds);
    wire        ovf_h  = !own_inf_h[ct] && (room_h > (hmask(own_hs) >> 1));
    wire        ovf_d  = !own_inf_d[ct] && (room_d > (dmask(own_ds) >> 1));
    assign rx_overflow = rx_cr_valid && (ovf_h || ovf_d);

    reg [15:0] upd_timer;
    reg [2:0]  upd_n;
    integer k;

    always @(posedge clk) begin
        fcpe <= 1'b0;
        if (rst || dl_inactive) begin
            st         <= S_IDLE;
            fi1_seen   <= 3'd0;
            set_due    <= 1'b0;
            set_type   <= `PCIE_FC_P;
            set_ded    <= 1'b0;
            ded_seen   <= 3'd0;
            init_timer <= 16'd0;
            upd_due    <= 3'd0;
            opt_due    <= 1'b0;
            fc_merged  <= 1'b0;
            upd_timer  <= UPD_INTERVAL - 1;
            inf_h      <= 3'd0;
            inf_d      <= 3'd0;
            for (k = 0; k < 3; k = k + 1) begin
                lim_h[k] <= 12'd0;  lim_d[k] <= 16'd0;
                rhs[k]   <= 2'b00;  rds[k]   <= 2'b00;
                recv_h[k] <= 12'd0; recv_d[k] <= 16'd0;
            end
            alloc_h[0] <= ADV_PH;   alloc_d[0] <= ADV_PD;
            alloc_h[1] <= ADV_NPH;  alloc_d[1] <= ADV_NPD;
            alloc_h[2] <= ADV_CPLH; alloc_d[2] <= ADV_CPLD;
        end else begin
            // InitFC set sequencing and repeat timer (FC_INIT1 / FC_INIT2)
            if (st == S_INIT1 || st == S_INIT2) begin
                if (init_tx_done && set_due) begin
                    if (set_type == `PCIE_FC_CPL && flit_mode && set_ded) begin
                        set_ded  <= 1'b0;              // Dedicated half done: Shared half
                        set_type <= `PCIE_FC_P;
                    end else if (set_type == `PCIE_FC_CPL) begin
                        set_due  <= 1'b0;
                        set_type <= `PCIE_FC_P;
                        set_ded  <= flit_mode;
                    end else begin
                        set_type <= set_type + 2'd1;
                    end
                end
                if (!pl_timer_hold) begin
                    if (init_timer == 16'd0) begin
                        set_due    <= 1'b1;
                        init_timer <= INIT_TX_INTERVAL - 1;
                    end else begin
                        init_timer <= init_timer - 16'd1;
                    end
                end
            end

            // ---------------- init state machine (wins over the above) ----
            case (st)
            S_IDLE: if (fc_init_start) begin
                st       <= S_INIT1;
                set_due  <= 1'b1;
                set_type <= `PCIE_FC_P;
                set_ded  <= flit_mode;
                init_timer <= INIT_TX_INTERVAL - 1;
            end
            S_INIT1: begin
                if (rx_init && rx_shared) begin
                    lim_h[t] <= rx_h_full;
                    lim_d[t] <= rx_d_full;
                    inf_h[t] <= rx_inf_h;
                    inf_d[t] <= rx_inf_d;
                    rhs[t]   <= rx_hs_eff;
                    rds[t]   <= rx_ds_eff;
                    fi1_seen[t] <= 1'b1;
                    if (t == `PCIE_FC_CPL) fc_merged <= rx_mrg;
                end
                if (rx_init && !rx_shared) ded_seen[t] <= 1'b1;
                if ((fi1_seen | ((rx_init && rx_shared) ? (3'b001 << t) : 3'b000)) == 3'b111 &&
                    (!flit_mode ||
                     (ded_seen | ((rx_init && !rx_shared) ? (3'b001 << t) : 3'b000)) == 3'b111)) begin
                    st       <= S_INIT2;           // FI1: start InitFC2 sets
                    set_due  <= 1'b1;
                    set_type <= `PCIE_FC_P;
                    set_ded  <= flit_mode;
                    init_timer <= INIT_TX_INTERVAL - 1;
                end
            end
            S_INIT2: if (fi2) begin
                st      <= S_DONE;
                set_due <= 1'b0;
            end
            default: ;                              // S_DONE
            endcase
            if (!fc_init_start && st != S_DONE && st != S_IDLE)
                st <= S_IDLE;                       // DLCMSM left DL_Init

            // ---------------- UpdateFC from the link partner ----------------
            if (rx_fc0 && rx_fc_kind == `PCIE_FCK_UPDATE && st == S_DONE && rx_shared) begin
                if (!inf_h[t]) lim_h[t] <= lim_h[t] + upd_dh;
                else if (rx_hdr_fc != 8'd0) fcpe <= 1'b1;
                if (!inf_d[t]) lim_d[t] <= lim_d[t] + upd_dd;
                else if (rx_data_fc != 12'd0) fcpe <= 1'b1;
                if (scl && !(flit_mode && (inf_h[t] || inf_d[t])) &&
                    (rx_hdr_scale != rhs[t] || rx_data_scale != rds[t])) fcpe <= 1'b1;
            end
            // Optimized_Update_FC (Flit Mode): Shared PH, PD, NPH of VC0
            if (rx_ofc0 && flit_mode && st == S_DONE) begin
                if (!inf_h[0]) lim_h[0] <= lim_h[0] + ofc_dph;
                else if (rx_hdr_fc != 8'd0) fcpe <= 1'b1;
                if (!inf_d[0]) lim_d[0] <= lim_d[0] + ofc_dpd;
                else if (rx_data_fc != 12'd0) fcpe <= 1'b1;
                if (!inf_h[1]) lim_h[1] <= lim_h[1] + ofc_dnph;
                else if (rx_ofc_nph != 8'd0) fcpe <= 1'b1;
            end

            // ---------------- own credits ----------------
            if (fc_rel_valid && fc_rel_type != 2'b11) begin
                if (!own_inf_h[fc_rel_type]) alloc_h[fc_rel_type] <= alloc_h[fc_rel_type] + 12'd1;
                if (!own_inf_d[fc_rel_type]) alloc_d[fc_rel_type] <= alloc_d[fc_rel_type] + {7'd0, fc_rel_data};
            end
            if (rx_cr_valid && !rx_overflow) begin
                recv_h[ct] <= cr_h_after;
                recv_d[ct] <= cr_d_after;
            end

            // ---------------- UpdateFC scheduling ----------------
            upd_n = upd_due;
            if (upd_done && upd_done_type != 2'b11)
                upd_n[upd_done_type] = 1'b0;
            if (dl_up && st == S_DONE) begin
                if (fc_rel_valid && fc_rel_type != 2'b11 &&
                    !(own_inf_h[fc_rel_type] && own_inf_d[fc_rel_type])) begin
                    if (flit_mode && fc_rel_type == `PCIE_FC_P) opt_due <= 1'b1;
                    else upd_n[fc_rel_type] = 1'b1;
                end
                if (link_l0) begin
                    if (upd_timer == 16'd0) begin
                        upd_n     = upd_n | ~(own_inf_h & own_inf_d);
                        upd_timer <= UPD_INTERVAL - 1;
                    end else begin
                        upd_timer <= upd_timer - 16'd1;
                    end
                end
            end
            upd_due <= upd_n;
            if (opt_done && !(dl_up && st == S_DONE && fc_rel_valid && flit_mode &&
                              fc_rel_type == `PCIE_FC_P && !(own_inf_h[0] && own_inf_d[0])))
                opt_due <= 1'b0;
        end
    end

endmodule
`default_nettype wire
