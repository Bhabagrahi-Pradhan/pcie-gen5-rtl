// =============================================================================
// pcie_ral_cfg_frontdoor.sv - user frontdoor: config TLP out, completion back
//
// Sends CfgRd0/CfgWr0 through the TL sequencer (built by pcie_ral_adapter)
// and waits for the matching completion from pcie_ral_cfg_predictor, so that
// reg.read() returns the CplD data and both calls return the real status
// (UVM_NOT_OK on UR/CA/CRS or timeout).
//
// Install on every register of a model with pcie_ral_install_frontdoor().
// =============================================================================
class pcie_ral_cfg_frontdoor extends uvm_reg_frontdoor;
  `uvm_object_utils(pcie_ral_cfg_frontdoor)

  pcie_ral_adapter       adapter;
  pcie_ral_cfg_predictor pred;
  uvm_reg_map            map;
  time                   timeout = 100us;

  function new(string name = "pcie_ral_cfg_frontdoor");
    super.new(name);
  endfunction

  virtual task body();
    uvm_reg                    rg;
    uvm_reg_bus_op             op;
    uvm_sequence_item          bi;
    siv_pcie_tl_sequence_items tlp;
    bit [31:0]                 rdata;
    bit [2:0]                  st;

    if (!$cast(rg, rw_info.element)) begin
      `uvm_error(get_type_name(), "frontdoor supports registers only")
      rw_info.status = UVM_NOT_OK;
      return;
    end
    op.kind    = rw_info.kind;
    op.addr    = rg.get_address(map);
    op.n_bits  = 32;
    op.byte_en = '1;
    op.data    = (rw_info.kind == UVM_WRITE) ? rw_info.value[0] : '0;

    bi = adapter.reg2bus(op);
    void'($cast(tlp, bi));
    pred.expect_req(tlp.header_config.tag, op.addr[11:0], rw_info.kind == UVM_WRITE,
                    tlp.header_config.first_dw, op.data[31:0]);
    start_item(tlp);
    finish_item(tlp);
    pred.wait_cpl(tlp.header_config.tag, rdata, st, timeout);

    rw_info.status = (st == 3'b000) ? UVM_IS_OK : UVM_NOT_OK;
    if (rw_info.kind == UVM_READ) rw_info.value[0] = rdata;
  endtask
endclass

// Put a config frontdoor on every register of blk for map.
function automatic void pcie_ral_install_frontdoor(uvm_reg_block blk, uvm_reg_map map,
                                                   uvm_sequencer_base sqr,
                                                   pcie_ral_adapter adapter,
                                                   pcie_ral_cfg_predictor pred);
  uvm_reg regs[$];
  blk.get_registers(regs, UVM_HIER);
  foreach (regs[i]) begin
    pcie_ral_cfg_frontdoor fd = pcie_ral_cfg_frontdoor::type_id::create(
                                  {regs[i].get_name(), "_fd"});
    fd.adapter = adapter;
    fd.pred    = pred;
    fd.map     = map;
    regs[i].set_frontdoor(fd, map);
  end
  map.set_sequencer(sqr, adapter);
  map.set_auto_predict(0);
  pred.map          = map;
  pred.requester_id = adapter.requester_id;
endfunction
