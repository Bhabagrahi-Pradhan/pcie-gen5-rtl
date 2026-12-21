// =============================================================================
// pcie_ral_adapter.sv - UVM RAL adapter: register access <-> PCIe config TLP
//
// Converts uvm_reg_bus_op into a Type 0 configuration request on the SIV VIP
// TL sequence item (siv_pcie_tl_sequence_items, pkt_type 1):
//   write -> CfgWr0  (fmt 3'b010, type 5'b00100, len 1, payload_c[0] = data)
//   read  -> CfgRd0  (fmt 3'b000, type 5'b00100, len 1)
// reg_no = DW index (addr[11:2]), first_dw = byte enables, last_dw = 0.
//
// Integration points to confirm against the VIP (see ral/README.md):
//   1. Read data path. bus2reg takes read data from payload_c[0] of the item
//      the driver hands back (provides_responses = 1), or of the completion
//      when used with a monitor-based uvm_reg_predictor.
//   2. Byte order of payload_c[0] (assumed spec order: byte 0 = bits 7:0).
// =============================================================================
class pcie_ral_adapter extends uvm_reg_adapter;
  `uvm_object_utils(pcie_ral_adapter)

  // Completer ID of the target function (bus/dev/fn) and our requester ID.
  bit [7:0]  bus_no       = 8'h01;
  bit [4:0]  dev_no       = 5'h00;
  bit [2:0]  fun_no       = 3'h0;
  bit [15:0] requester_id = 16'h0000;
  bit        use_td       = 1'b0;     // 1 = append ECRC
  bit [7:0]  next_tag     = 8'h00;

  function new(string name = "pcie_ral_adapter");
    super.new(name);
    supports_byte_enable = 1;
    provides_responses   = 0;          // siv_TL_driver returns no rsp: use a predictor
  endfunction

  virtual function uvm_sequence_item reg2bus(const ref uvm_reg_bus_op rw);
    siv_pcie_tl_sequence_items tlp;
    tlp = siv_pcie_tl_sequence_items::type_id::create("cfg_tlp");

    tlp.pkt_type                  = 1;
    tlp.header_config             = '0;
    tlp.header_config.fmt         = (rw.kind == UVM_WRITE) ? 3'b010 : 3'b000;
    tlp.header_config.typef       = 5'b00100;          // Cfg Type 0
    tlp.header_config.td          = use_td;
    tlp.header_config.len         = 10'd1;
    tlp.header_config.requester_id = requester_id;
    tlp.header_config.tag         = next_tag++;
    tlp.header_config.first_dw    = (rw.n_bits >= 32) ? 4'hF : rw.byte_en[3:0];
    tlp.header_config.last_dw     = 4'h0;
    tlp.header_config.bus_no      = bus_no;
    tlp.header_config.dev_no      = dev_no;
    tlp.header_config.fun_no      = fun_no;
    tlp.header_config.reg_no      = rw.addr[11:2];

    tlp.payload_c.delete();
    if (rw.kind == UVM_WRITE) tlp.payload_c.push_back(rw.data[31:0]);

    // The VIP builds TLP_c in post_randomize(); RAL items are not randomized.
    tlp.post_randomize();

    `uvm_info(get_type_name(), $sformatf("reg2bus: %s addr=0x%03h data=0x%08h be=0x%1h",
              (rw.kind == UVM_WRITE) ? "CfgWr0" : "CfgRd0", rw.addr, rw.data[31:0],
              tlp.header_config.first_dw), UVM_HIGH)
    return tlp;
  endfunction

  virtual function void bus2reg(uvm_sequence_item bus_item, ref uvm_reg_bus_op rw);
    siv_pcie_tl_sequence_items tlp;
    if (!$cast(tlp, bus_item)) begin
      `uvm_fatal(get_type_name(), "bus2reg: item is not siv_pcie_tl_sequence_items")
      return;
    end
    rw.addr    = {tlp.header_config.reg_no, 2'b00};
    rw.kind    = (tlp.header_config.fmt[1]) ? UVM_WRITE : UVM_READ;
    rw.n_bits  = 32;
    rw.byte_en = tlp.header_config.first_dw;
    rw.data    = (tlp.payload_c.size() != 0) ? tlp.payload_c[0] : '0;
    rw.status  = UVM_IS_OK;
  endfunction
endclass
