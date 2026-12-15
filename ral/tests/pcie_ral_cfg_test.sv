// =============================================================================
// pcie_ral_cfg_test.sv - frontdoor / predictor self-check (no DUT, no VIP)
//
// A mock completer stands in for the RTL: it keeps its own copy of the EP
// register model, applies CfgWr0 with the RAL access policies and answers
// CfgRd0 with CplD. Like the SIV TL monitor, it reports requests and
// completions through one analysis port reusing a single item object.
// Checks:
//   1. uvm_reg_hw_reset_seq: every register reads its reset value
//   2. write all-ones then mirror(UVM_CHECK) on every register: RW/RO/W1C
//      and byte enables agree between predictor and completer
//   3. reg.read() returns CplD data (not the request's payload)
//   4. a UR completion gives UVM_NOT_OK and leaves the mirror unchanged
// Run: sh ral/sim/run_ral_cfg_test.sh
// =============================================================================
`include "uvm_macros.svh"
module pcie_ral_cfg_tb;
  import uvm_pkg::*;
`include "siv_tl_item_stub.sv"
`include "pcie_ral_inc.svh"

  typedef uvm_sequencer #(siv_pcie_tl_sequence_items) tl_sqr_t;

  // ---------------------------------------------------------------------------
  class mock_completer extends uvm_driver #(siv_pcie_tl_sequence_items);
    `uvm_component_utils(mock_completer)
    uvm_analysis_port #(siv_pcie_tl_sequence_items) mon_port;
    siv_pcie_tl_sequence_items mon_item;      // reused, like siv_tl_mon
    ral_sys_pcie_ep_cfg dut;                  // the "RTL" registers
    bit [11:0] ur_addr = 12'hFFF;             // address answered with UR
    function new(string name, uvm_component parent);
      super.new(name, parent);
      mon_port = new("mon_port", this);
    endfunction
    function void build_phase(uvm_phase phase);
      mon_item = siv_pcie_tl_sequence_items::type_id::create("mon_item");
      dut = ral_sys_pcie_ep_cfg::type_id::create("dut");
      dut.build(); dut.lock_model(); dut.reset();
    endfunction
    task run_phase(uvm_phase phase);
      forever begin
        bit [11:0] a; uvm_reg rg; bit [31:0] rd; bit [2:0] st;
        seq_item_port.get_next_item(req);
        #10ns;
        // monitor: request
        mon_item.pkt_type = 1;
        mon_item.header_config = req.header_config;
        mon_item.payload_m = req.payload_c;
        mon_port.write(mon_item);
        // completer
        a  = {req.header_config.reg_no, 2'b00};
        rg = dut.default_map.get_reg_by_offset(a);
        st = (a == ur_addr) ? 3'b001 : 3'b000;
        rd = 32'h0;
        if (st == 0 && rg != null) begin
          if (req.header_config.fmt[1])
            void'(rg.predict(req.payload_c[0], req.header_config.first_dw, UVM_PREDICT_WRITE));
          else
            rd = rg.get_mirrored_value();
        end
        #10ns;
        // monitor: completion
        mon_item.pkt_type = 4;
        mon_item.header_cpl = '0;
        mon_item.header_cpl.typef = 5'b01010;
        mon_item.header_cpl.fmt = (!req.header_config.fmt[1] && st == 0) ? 3'b010 : 3'b000;
        mon_item.header_cpl.cpl_status = st;
        mon_item.header_cpl.requester_id = req.header_config.requester_id;
        mon_item.header_cpl.tag = req.header_config.tag;
        mon_item.payload_m.delete();
        if (mon_item.header_cpl.fmt == 3'b010) mon_item.payload_m.push_back(rd);
        mon_port.write(mon_item);
        seq_item_port.item_done();
      end
    endtask
  endclass

  // ---------------------------------------------------------------------------
  class pcie_ral_cfg_test extends uvm_test;
    `uvm_component_utils(pcie_ral_cfg_test)
    ral_sys_pcie_ep_cfg    regs;
    tl_sqr_t               sqr;
    mock_completer         drv;
    pcie_ral_adapter       adapter;
    pcie_ral_cfg_predictor pred;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      uvm_root::get().set_report_id_action("UVM/RSRC/NOREGEX", UVM_NO_ACTION);
    endfunction
    function void build_phase(uvm_phase phase);
      regs = ral_sys_pcie_ep_cfg::type_id::create("regs");
      regs.build(); regs.lock_model(); regs.reset();
      sqr  = tl_sqr_t::type_id::create("sqr", this);
      drv  = mock_completer::type_id::create("drv", this);
      pred = pcie_ral_cfg_predictor::type_id::create("pred", this);
      adapter = pcie_ral_adapter::type_id::create("adapter");
    endfunction
    function void connect_phase(uvm_phase phase);
      drv.seq_item_port.connect(sqr.seq_item_export);
      drv.mon_port.connect(pred.analysis_export);
      pcie_ral_install_frontdoor(regs, regs.default_map, sqr, adapter, pred);
    endfunction

    task run_phase(uvm_phase phase);
      uvm_reg_hw_reset_seq rst_seq;
      uvm_reg rl[$]; uvm_status_e s; uvm_reg_data_t v, m;
      phase.raise_objection(this);

      // 1. reset values
      rst_seq = uvm_reg_hw_reset_seq::type_id::create("rst_seq");
      rst_seq.model = regs;
      rst_seq.start(null);
      `uvm_info("TEST", "1. hw_reset_seq done", UVM_NONE)

      // 2. write all-ones, then read back and compare with the predicted mirror
      regs.get_registers(rl);
      foreach (rl[i]) begin
        rl[i].write(s, 32'hFFFF_FFFF);
        if (s != UVM_IS_OK) `uvm_error("TEST", {"write not OK: ", rl[i].get_full_name()})
      end
      foreach (rl[i]) rl[i].mirror(s, UVM_CHECK);
      `uvm_info("TEST", $sformatf("2. write/mirror check done on %0d registers", rl.size()), UVM_NONE)

      // 3. read() returns completion data
      regs.vsec.int_mask.write(s, 32'h0000_005A);
      regs.vsec.int_mask.read(s, v);
      if (s != UVM_IS_OK || v != 32'h5A) `uvm_error("TEST", $sformatf("read data 0x%0h, expected 0x5A", v))
      else `uvm_info("TEST", "3. read() returned CplD data 0x5A", UVM_NONE)

      // 4. UR: NOT_OK and mirror untouched
      m = regs.vsec.int_mask.get_mirrored_value();
      drv.ur_addr = regs.vsec.int_mask.get_address();
      regs.vsec.int_mask.write(s, 32'h0000_00C3);
      if (s != UVM_NOT_OK) `uvm_error("TEST", "UR write did not return UVM_NOT_OK")
      if (regs.vsec.int_mask.get_mirrored_value() != m) `uvm_error("TEST", "mirror changed on UR")
      else `uvm_info("TEST", "4. UR gives UVM_NOT_OK, mirror unchanged", UVM_NONE)
      drv.ur_addr = 12'hFFF;

      `uvm_info("TEST", $sformatf("predictor: %0d req, %0d cpl, %0d unmatched, %0d not-SC",
                pred.n_req, pred.n_cpl, pred.n_unmatched, pred.n_not_sc), UVM_NONE)
      phase.drop_objection(this);
    endtask
  endclass

  initial run_test("pcie_ral_cfg_test");
endmodule
