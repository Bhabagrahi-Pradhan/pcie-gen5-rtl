// =============================================================================
// siv_tl_item_stub.sv - minimal stand-in for the SIV VIP TL sequence item
//
// Only for ral/tests (no VIP needed). Header structs are copied from
// PCIe_Gen-6_VIP_Development Source/Transaction_Layer/siv_TL_seq_item.sv so the
// adapter, predictor and frontdoor compile against the same field layout.
// =============================================================================
typedef struct packed{
  bit [2:0]fmt;  bit [4:0] typef;  bit reserve1;  bit [2:0] tc;  bit reserve2;
  bit attr1;  bit reserve3;  bit th;  bit td;  bit ep;  bit [1:0] attr2;  bit [1:0] at;
  bit [9:0] len;  bit [15:0] requester_id;  bit [7:0] tag;  bit [3:0] last_dw;
  bit [3:0] first_dw;  bit [7:0] bus_no;  bit [4:0] dev_no;  bit [2:0] fun_no;
  bit [3:0] reserve4;  bit [9:0] reg_no;  bit [1:0] reserve5;
}config_header_field;

typedef struct packed{
  bit [2:0]fmt;  bit [4:0] typef;  bit reserve1;  bit [2:0] tc;  bit reserve2;
  bit attr1;  bit reserve3;  bit th;  bit td;  bit ep;  bit [1:0] attr2;  bit [1:0] at;
  bit [9:0] len;  bit [15:0] completer_id;  bit [2:0] cpl_status;  bit bcm;
  bit [11:0] byte_count;  bit [15:0] requester_id;  bit [7:0] tag;  bit reserve4;
  bit [6:0] lower_address;
}cpl_header_field;

class siv_pcie_tl_sequence_items extends uvm_sequence_item;
  `uvm_object_utils(siv_pcie_tl_sequence_items)
  rand config_header_field header_config;
  rand cpl_header_field    header_cpl;
  rand bit [31:0] payload_c[$];
  rand bit [31:0] payload_m[$];
  rand int pkt_type;
  function new(string name = "siv_pcie_tl_sequence_items"); super.new(name); endfunction
  function void post_randomize(); endfunction
endclass
