// =============================================================================
// pcie_ral_rtl_gen6_test.sv - RAL model vs RTL for the Gen6 registers (G15)
//
// The generated EP model (ral_sys_pcie_ep_cfg) runs against the real
// rtl/pcie_tl_ep_cfg.v (default parameters: 64 GT/s, Flit Mode Supported,
// x16) through a frontdoor that drives the RTL's DW register port directly
// (no link, no VIP). The RTL implements only part of the RALF map (no AER ...
// VSEC, no MSI-X; see ral/README.md), so the test covers the Gen6
// registers only:
//   - Physical Layer 64.0 GT/s (pl64.*) and Device 3 (dev3.*): every field
//   - PCI Express capability: flit_mode_supported, max_link_speed,
//     supported_speeds, flit_mode_dis, target_link_speed, flit_mode_status
//     (all other fields of those registers are excluded from the compare)
// Checks:
//   1. reset values: mirror(UVM_CHECK) on every covered register
//   2. write all-ones then mirror(UVM_CHECK): RW / RO / W1C agree between the
//      model's prediction and the RTL; write 0 and check again
//   3. RTL status inputs reach the fields the model names: 64.0 GT/s Status,
//      Flit Mode Status, Initial Link Width; Flit Mode Disable and Target
//      Link Speed reach the RTL outputs
// Run: sh ral/sim/run_ral_rtl_gen6_test.sh
// =============================================================================
`include "uvm_macros.svh"
module pcie_ral_rtl_gen6_tb;
  import uvm_pkg::*;
`define PCIE_RAL_NO_VIP
`include "pcie_ral_inc.svh"

  // ---------------------------------------------------------------------------
  // RTL
  // ---------------------------------------------------------------------------
  reg         clk = 0, rst = 1, rst_sticky = 1;
  always #5 clk = ~clk;
  reg  [9:0]  rd_reg = 0;
  wire [31:0] rd_data;
  reg         wr_en = 0;
  reg  [9:0]  wr_reg = 0;
  reg  [31:0] wr_data = 0;
  reg  [3:0]  wr_be = 0;
  reg  [5:0]  link_width = 0;
  reg         flit_st = 0;
  reg  [3:0]  eq64 = 0;
  wire        flit_mode_dis;
  wire [3:0]  target_link_speed;

  pcie_tl_ep_cfg dut (
    .clk(clk), .rst(rst), .rst_sticky(rst_sticky),
    .rd_reg(rd_reg), .rd_data(rd_data),
    .wr_en(wr_en), .wr_reg(wr_reg), .wr_data(wr_data), .wr_be(wr_be),
    .cap_bus_en(1'b0), .cap_bus(8'h00),
    .ev_ur_detected(1'b0), .ev_nonfatal_detected(1'b0), .ev_detected_parity(1'b0),
    .ev_sig_target_abort(1'b0),
    .link_speed(4'd6), .link_width(link_width),
    .flit_mode_status(flit_st), .eq_status_64g(eq64),
    .bus_num(), .io_enable(), .mem_enable(), .bus_master_enable(),
    .bar0(), .bar1(), .bar2(), .bar3(),
    .max_payload_size(), .max_read_request_size(), .rcb_128(), .ext_tag_enable(),
    .msi_enable(), .msi_mme(), .msi_addr(), .msi_data(), .power_state(),
    .flit_mode_dis(flit_mode_dis), .target_link_speed(target_link_speed)
  );

  // ---------------------------------------------------------------------------
  // frontdoor: one DW read or write on the RTL register port
  // ---------------------------------------------------------------------------
  class rtl_frontdoor extends uvm_reg_frontdoor;
    `uvm_object_utils(rtl_frontdoor)
    function new(string name = "rtl_frontdoor");
      super.new(name);
    endfunction
    virtual task body();
      uvm_reg r;
      bit [9:0] dw;
      if (!$cast(r, rw_info.element)) `uvm_fatal("FD", "element is not a register")
      dw = r.get_address() >> 2;
      @(negedge clk);
      if (rw_info.kind == UVM_WRITE) begin
        wr_en = 1; wr_reg = dw; wr_data = rw_info.value[0]; wr_be = 4'hF;
        @(negedge clk);
        wr_en = 0; wr_be = 4'h0;
      end else begin
        rd_reg = dw; #1;
        rw_info.value[0] = rd_data;
      end
      rw_info.status = UVM_IS_OK;
    endtask
  endclass

  // ---------------------------------------------------------------------------
  class pcie_ral_rtl_gen6_test extends uvm_test;
    `uvm_component_utils(pcie_ral_rtl_gen6_test)
    ral_sys_pcie_ep_cfg regs;
    uvm_reg cov[$];
    int     n_chk;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      uvm_root::get().set_report_id_action("UVM/RSRC/NOREGEX", UVM_NO_ACTION);
    endfunction

    function void build_phase(uvm_phase phase);
      regs = ral_sys_pcie_ep_cfg::type_id::create("regs");
      regs.build(); regs.lock_model(); regs.reset();
      regs.default_map.set_auto_predict(1);
    endfunction

    // keep only the named fields of r in the compare
    function void only(uvm_reg r, string keep[$]);
      uvm_reg_field fl[$];
      r.get_fields(fl);
      foreach (fl[i]) begin
        bit k = 0;
        foreach (keep[j]) if (fl[i].get_name() == keep[j]) k = 1;
        if (!k) fl[i].set_compare(UVM_NO_CHECK);
      end
      cov.push_back(r);
    endfunction

    function void connect_phase(uvm_phase phase);
      uvm_reg rl[$];
      regs.pl64.get_registers(rl);
      foreach (rl[i]) cov.push_back(rl[i]);
      rl.delete();
      regs.dev3.get_registers(rl);
      foreach (rl[i]) cov.push_back(rl[i]);
      only(regs.exp.cap,           '{"flit_mode_supported"});
      only(regs.exp.link_cap,      '{"max_link_speed"});
      only(regs.exp.link_ctl_sts,  '{"flit_mode_dis"});
      only(regs.exp.link_cap2,     '{"supported_speeds"});
      only(regs.exp.link_ctl_sts2, '{"target_link_speed", "flit_mode_status"});
      foreach (cov[i]) begin
        rtl_frontdoor fd = rtl_frontdoor::type_id::create($sformatf("fd%0d", i));
        cov[i].set_frontdoor(fd, regs.default_map);
      end
    endfunction

    task mirror_all(string tag);
      uvm_status_e s;
      foreach (cov[i]) begin
        cov[i].mirror(s, UVM_CHECK);
        if (s != UVM_IS_OK) `uvm_error(tag, {"mirror not OK: ", cov[i].get_full_name()})
        n_chk++;
      end
      `uvm_info(tag, $sformatf("mirror check done on %0d registers", cov.size()), UVM_NONE)
    endtask

    task expect_field(uvm_reg_field f, uvm_reg_data_t exp);
      uvm_status_e s; uvm_reg_data_t v;
      f.read(s, v);
      if (s != UVM_IS_OK || v != exp)
        `uvm_error("STS", $sformatf("%s = 0x%0h, expected 0x%0h", f.get_full_name(), v, exp))
      n_chk++;
    endtask

    task run_phase(uvm_phase phase);
      uvm_status_e s;
      phase.raise_objection(this);
      repeat (3) @(negedge clk);
      rst = 0; rst_sticky = 0;
      repeat (2) @(negedge clk);

      // 1. reset values
      mirror_all("RESET");

      // 2. write all-ones, then zeros; the model predicts, the RTL answers
      foreach (cov[i]) cov[i].write(s, 32'hFFFF_FFFF);
      mirror_all("ONES");
      if (flit_mode_dis !== 1'b1) `uvm_error("ONES", "flit_mode_dis output not set")
      if (target_link_speed !== 4'hF) `uvm_error("ONES", "target_link_speed output not Fh")
      foreach (cov[i]) cov[i].write(s, 32'h0);
      mirror_all("ZEROS");
      if (flit_mode_dis !== 1'b0) `uvm_error("ZEROS", "flit_mode_dis output not cleared")
      regs.exp.link_ctl_sts2.write(s, 32'h0000_0006);
      if (target_link_speed !== 4'd6) `uvm_error("TLS", "target_link_speed output not 6")

      // 3. status inputs -> fields
      eq64 = 4'b1010; flit_st = 1; link_width = 6'd16;
      repeat (2) @(negedge clk);
      expect_field(regs.pl64.sts.eq_64g_complete,  0);
      expect_field(regs.pl64.sts.eq_64g_phase1_ok, 1);
      expect_field(regs.pl64.sts.eq_64g_phase2_ok, 0);
      expect_field(regs.pl64.sts.eq_64g_phase3_ok, 1);
      expect_field(regs.exp.link_ctl_sts2.flit_mode_status, 1);
      expect_field(regs.dev3.dev_sts3.init_link_width, 3'b100);
      link_width = 6'd4;                           // retrained narrower: Initial Link Width holds
      repeat (2) @(negedge clk);
      expect_field(regs.dev3.dev_sts3.init_link_width, 3'b100);
      eq64 = 4'b0000; flit_st = 0;
      expect_field(regs.pl64.sts.eq_64g_phase3_ok, 0);
      expect_field(regs.exp.link_ctl_sts2.flit_mode_status, 0);
      `uvm_info("STS", "status inputs reach the RAL fields", UVM_NONE)

      `uvm_info("TEST", $sformatf("%0d checks on %0d registers", n_chk, cov.size()), UVM_NONE)
      phase.drop_objection(this);
    endtask
  endclass

  initial run_test("pcie_ral_rtl_gen6_test");
endmodule
