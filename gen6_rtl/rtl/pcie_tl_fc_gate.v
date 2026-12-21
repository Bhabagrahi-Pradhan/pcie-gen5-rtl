// =============================================================================
// pcie_tl_fc_gate.v - Transaction Layer transmit flow-control gate (VC0)
//
//   TL TX source --req(type, hdr, data)--> [ gate ] --grant--> TLP may start
//                                            ^
//   DL (FC tracking of the link partner) ----+ fc_lim_*, fc_inf, fc_*_scale
//
// What it does (spec 2.6.1.2, Table 2-45, 3.4.2)
//   * keeps CREDITS_CONSUMED for PH, PD, NPH, NPD, CplH, CplD
//   * gates a pending TLP with the Transmitter Gate equation:
//       CUMULATIVE_CREDITS_REQUIRED = (CREDITS_CONSUMED + required) mod 2^[Field Size]
//       allow if (CREDIT_LIMIT - CUMULATIVE_CREDITS_REQUIRED) mod 2^[Field Size]
//                <= 2^[Field Size] / 2
//     for both the header and the data credit of the TLP's type
//   * a type advertised as infinite (fc_inf) is never gated
//   * [Field Size] comes from the scale negotiated by Scaled Flow Control:
//       scale 00b/01b: 8 (hdr) / 12 (data), 10b: 10 / 14, 11b: 12 / 16
//   * CREDITS_CONSUMED is updated when the TLP is granted (req && grant)
//   * everything is held at 0 while dl_up is low (FC init is redone on DL_Up)
//
// Interface rules
//   * req is held, with type/hdr/data stable, until grant. grant is
//     combinational from req and the current state.
//   * credits are in normal FC units (1 hdr = 1 TLP, 1 data = 4 DW). The DL
//     already multiplies scaled DLLP values out before driving fc_lim_*.
//
// Simplifications
//   * VC0 only
// =============================================================================
`default_nettype none
`include "pcie_defines.vh"

module pcie_tl_fc_gate (
    input  wire        clk,
    input  wire        rst,
    input  wire        dl_up,

    // ---- credit limits from the DL (CREDIT_LIMIT, spec 2.6.1.2) ----
    input  wire [11:0] fc_lim_ph,
    input  wire [15:0] fc_lim_pd,
    input  wire [11:0] fc_lim_nph,
    input  wire [15:0] fc_lim_npd,
    input  wire [11:0] fc_lim_cplh,
    input  wire [15:0] fc_lim_cpld,
    input  wire [5:0]  fc_inf,          // infinite: {cpld, cplh, npd, nph, pd, ph}
    input  wire [1:0]  fc_hdr_scale,    // HdrScale  (00b = Scaled FC not active)
    input  wire [1:0]  fc_data_scale,   // DataScale (00b = Scaled FC not active)

    // ---- request from the TL TX side ----
    input  wire        req,
    input  wire [1:0]  req_type,        // `PCIE_FC_P / _NP / _CPL
    input  wire [10:0] req_len_dw,      // payload DWs (0 = no data)
    output wire        grant
);

    // [Field Size] masks (Table 2-45)
    wire [11:0] hmask = (fc_hdr_scale  == 2'b11) ? 12'hFFF  :
                        (fc_hdr_scale  == 2'b10) ? 12'h3FF  : 12'h0FF;
    wire [15:0] dmask = (fc_data_scale == 2'b11) ? 16'hFFFF :
                        (fc_data_scale == 2'b10) ? 16'h3FFF : 16'h0FFF;
    wire [11:0] hhalf = (hmask >> 1) + 12'd1;    // 2^[Field Size] / 2
    wire [15:0] dhalf = (dmask >> 1) + 16'd1;

    // credits required by the pending TLP
    wire [15:0] need_d = ({5'd0, req_len_dw} + 16'd3) >> 2;

    // CREDITS_CONSUMED
    reg  [11:0] cc_ph, cc_nph, cc_cplh;
    reg  [15:0] cc_pd, cc_npd, cc_cpld;

    reg  [11:0] cc_h, lim_h;
    reg  [15:0] cc_d, lim_d;
    reg         inf_h, inf_d;

    always @* begin
        case (req_type)
            `PCIE_FC_NP: begin
                cc_h = cc_nph;  lim_h = fc_lim_nph;  inf_h = fc_inf[2];
                cc_d = cc_npd;  lim_d = fc_lim_npd;  inf_d = fc_inf[3];
            end
            `PCIE_FC_CPL: begin
                cc_h = cc_cplh; lim_h = fc_lim_cplh; inf_h = fc_inf[4];
                cc_d = cc_cpld; lim_d = fc_lim_cpld; inf_d = fc_inf[5];
            end
            default: begin
                cc_h = cc_ph;   lim_h = fc_lim_ph;   inf_h = fc_inf[0];
                cc_d = cc_pd;   lim_d = fc_lim_pd;   inf_d = fc_inf[1];
            end
        endcase
    end

    // Equations 2-2 and 2-3
    wire [11:0] cum_h = (cc_h + 12'd1) & hmask;
    wire [15:0] cum_d = (cc_d + need_d) & dmask;
    wire        ok_h  = inf_h || (((lim_h - cum_h) & hmask) <= hhalf);
    wire        ok_d  = inf_d || (need_d == 16'd0) || (((lim_d - cum_d) & dmask) <= dhalf);

    assign grant = req && dl_up && ok_h && ok_d;

    always @(posedge clk) begin
        if (rst || !dl_up) begin
            cc_ph <= 12'd0; cc_nph <= 12'd0; cc_cplh <= 12'd0;
            cc_pd <= 16'd0; cc_npd <= 16'd0; cc_cpld <= 16'd0;
        end else if (grant) begin
            case (req_type)
                `PCIE_FC_NP:  begin cc_nph  <= cum_h; cc_npd  <= cum_d; end
                `PCIE_FC_CPL: begin cc_cplh <= cum_h; cc_cpld <= cum_d; end
                default:      begin cc_ph   <= cum_h; cc_pd   <= cum_d; end
            endcase
        end
    end

endmodule

`default_nettype wire
