// =============================================================================
// pcie_ral_smoke_test.sv - standalone check of the generated RAL model (no DUT)
//
// Builds the EP and RC models and checks:
//   - every block sits at its planned config-space offset
//   - the PCI capability list (0x34 -> ... -> 0) and the extended capability
//     list (0x100 -> ... -> 0) walk correctly using the reset values
//   - Type 0 / Type 1 header type and PCIe port type per role
// Run: sh ral/sim/run_ral_smoke.sh   (after ral/scripts/gen_ral.sh)
// =============================================================================
`include "uvm_macros.svh"
module pcie_ral_smoke_tb;
  import uvm_pkg::*;
`define PCIE_RAL_NO_VIP
`include "pcie_ral_inc.svh"

  class pcie_ral_smoke_test extends uvm_test;
    `uvm_component_utils(pcie_ral_smoke_test)
    ral_sys_pcie_ep_cfg ep;
    ral_sys_pcie_rc_cfg rc;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      uvm_root::get().set_report_id_action("UVM/RSRC/NOREGEX", UVM_NO_ACTION);
    endfunction

    function void build_phase(uvm_phase phase);
      ep = ral_sys_pcie_ep_cfg::type_id::create("ep");
      ep.build(); ep.lock_model(); ep.reset();
      rc = ral_sys_pcie_rc_cfg::type_id::create("rc");
      rc.build(); pcie_ral_set_rc_resets(rc); rc.lock_model(); rc.reset();
    endfunction

    // reset value of the register at byte address a in map m
    function bit [31:0] rv(uvm_reg_map m, int unsigned a);
      uvm_reg r = m.get_reg_by_offset(a);
      if (r == null) return 32'h0;
      return r.get_reset();
    endfunction

    function void walk(string tag, uvm_reg_map m, int unsigned exp_pci[$], int unsigned exp_ext[$]);
      int unsigned p, n; int unsigned got[$];
      p = rv(m, 'h34) & 'hFC;
      while (p != 0 && got.size() < 32) begin got.push_back(p); p = (rv(m, p) >> 8) & 'hFC; end
      if (got != exp_pci) `uvm_error(tag, $sformatf("PCI cap list %p, expected %p", got, exp_pci))
      else `uvm_info(tag, $sformatf("PCI cap list OK %p", got), UVM_NONE)
      got.delete(); p = 'h100;
      while (p != 0 && got.size() < 32) begin got.push_back(p); p = (rv(m, p) >> 20) & 'hFFC; end
      if (got != exp_ext) `uvm_error(tag, $sformatf("Ext cap list %p, expected %p", got, exp_ext))
      else `uvm_info(tag, $sformatf("Ext cap list OK %p", got), UVM_NONE)
    endfunction

    // every register DW-aligned and at its own config DW (what the adapter sends)
    function void check_addrs(string tag, uvm_reg_block blk);
      uvm_reg rl[$]; string seen[int unsigned]; int unsigned a, dw;
      blk.get_registers(rl);
      foreach (rl[i]) begin
        a = rl[i].get_address(blk.default_map); dw = a >> 2;
        if (a % 4 != 0) `uvm_error(tag, $sformatf("%s at 0x%0h is not DW aligned", rl[i].get_full_name(), a))
        if (seen.exists(dw)) `uvm_error(tag, $sformatf("%s and %s share config DW 0x%0h",
                                        seen[dw], rl[i].get_full_name(), dw))
        seen[dw] = rl[i].get_full_name();
      end
      `uvm_info(tag, $sformatf("Address check done on %0d registers", rl.size()), UVM_NONE)
    endfunction

    task run_phase(uvm_phase phase);
      phase.raise_objection(this);
      ep.print();
      walk("EP", ep.default_map, '{'h40,'h48,'h60,'hA0},
           '{'h100,'h148,'h178,'h188,'h1B8,'h1E8,'h230,'h240,'h248,'h260,'h2A0,'h2C0});
      walk("RC", rc.default_map, '{'h40,'h48,'h60,'hA0},
           '{'h100,'h148,'h178,'h188,'h1B8,'h1E8,'h230,'h248,'h260,'h2A0,'h2C0});
      if (((rv(ep.default_map,'h0C) >> 16) & 'h7F) != 0) `uvm_error("EP", "header type != 0")
      if (((rv(rc.default_map,'h0C) >> 16) & 'h7F) != 1) `uvm_error("RC", "header type != 1")
      if (((rv(ep.default_map,'h60) >> 20) & 'hF) != 0) `uvm_error("EP", "port type != EP")
      if (((rv(rc.default_map,'h60) >> 20) & 'hF) != 4) `uvm_error("RC", "port type != Root Port")
      check_addrs("EP", ep);
      check_addrs("RC", rc);
      phase.drop_objection(this);
    endtask
  endclass

  initial run_test("pcie_ral_smoke_test");
endmodule
