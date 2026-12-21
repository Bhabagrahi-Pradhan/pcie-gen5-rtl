// =============================================================================
// pcie_ral_cfg_predictor.sv - pairs config requests with their completions
//
// The SIV TL driver returns no response item, so a RAL read cannot get its
// data from the request. This component watches the TL monitor(s):
//   - CfgRd0/CfgWr0 (pkt_type 1, type 5'b00100): remembered by tag
//   - Cpl/CplD      (pkt_type 4, type 5'b01010): matched to the request by
//     tag + requester ID. On Successful Completion the register mirror is
//     updated (read: CplD data, write: the written data) through do_predict,
//     which applies each field's access policy (RO, RW, W1C).
// The result is also kept for pcie_ral_cfg_frontdoor (wait_cpl), so
// reg.read() returns the real completion data.
//
// The monitor reuses one item object, so every field needed is copied out in
// write(). Requests and completions may come from different monitors: connect
// them all to analysis_export.
//
// Use with map.set_auto_predict(0).
// =============================================================================
class pcie_ral_cfg_predictor extends uvm_component;
  `uvm_component_utils(pcie_ral_cfg_predictor)

  uvm_analysis_imp #(siv_pcie_tl_sequence_items, pcie_ral_cfg_predictor) analysis_export;
  uvm_reg_map map;              // register map to update (set by the env)
  bit [15:0]  requester_id = 16'h0000;   // ID our config requests use

  typedef struct {
    bit [11:0] addr;
    bit        is_write;
    bit [3:0]  be;
    bit [31:0] wdata;
  } req_t;
  typedef struct {
    bit [2:0]  status;          // 0 = SC, 1 = UR, 2 = CRS, 4 = CA
    bit [31:0] data;
  } cpl_t;

  protected req_t pending [bit [7:0]];
  protected cpl_t done    [bit [7:0]];
  protected event cpl_ev;

  int unsigned n_req, n_cpl, n_unmatched, n_not_sc;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    analysis_export = new("analysis_export", this);
  endfunction

  // Called by the frontdoor before it sends a request, so a completion that
  // arrives in zero time still finds it.
  function void expect_req(bit [7:0] tag, bit [11:0] addr, bit is_write,
                           bit [3:0] be, bit [31:0] wdata);
    req_t r;
    r.addr = addr; r.is_write = is_write; r.be = be; r.wdata = wdata;
    pending[tag] = r;
    done.delete(tag);
  endfunction

  virtual function void write(siv_pcie_tl_sequence_items t);
    if (t.pkt_type == 1 && t.header_config.typef == 5'b00100) begin
      // Config request seen on the link (when no frontdoor registered it)
      req_t r;
      if (t.header_config.requester_id != requester_id) return;
      r.addr     = {t.header_config.reg_no, 2'b00};
      r.is_write = t.header_config.fmt[1];
      r.be       = t.header_config.first_dw;
      r.wdata    = (t.payload_c.size() != 0) ? t.payload_c[0] :
                   (t.payload_m.size() != 0) ? t.payload_m[0] : 32'h0;
      pending[t.header_config.tag] = r;
      n_req++;
    end
    else if (t.pkt_type == 4 && t.header_cpl.typef == 5'b01010) begin
      bit [7:0] tag = t.header_cpl.tag;
      cpl_t c;
      if (t.header_cpl.requester_id != requester_id) return;
      if (!pending.exists(tag)) begin
        n_unmatched++;
        `uvm_warning(get_type_name(), $sformatf("Cpl tag 0x%02h matches no config request", tag))
        return;
      end
      c.status = t.header_cpl.cpl_status;
      c.data   = (t.payload_m.size() != 0) ? t.payload_m[0] :
                 (t.payload_c.size() != 0) ? t.payload_c[0] : 32'h0;
      n_cpl++;
      if (c.status == 3'b000) predict(pending[tag], c.data);
      else begin
        n_not_sc++;
        `uvm_info(get_type_name(), $sformatf("Cfg %s 0x%03h completed with status %0d, mirror unchanged",
                  pending[tag].is_write ? "Wr" : "Rd", pending[tag].addr, c.status), UVM_MEDIUM)
      end
      pending.delete(tag);
      done[tag] = c;
      ->cpl_ev;
    end
  endfunction

  protected function void predict(req_t r, bit [31:0] rdata);
    uvm_reg rg;
    if (map == null) return;
    rg = map.get_reg_by_offset(r.addr);
    if (rg == null) return;              // unimplemented location, reads 0
    if (r.is_write)
      void'(rg.predict(r.wdata, r.be, UVM_PREDICT_WRITE, UVM_FRONTDOOR, map));
    else
      void'(rg.predict(rdata, r.be, UVM_PREDICT_READ, UVM_FRONTDOOR, map));
  endfunction

  // Wait for the completion of tag (timeout in time units; 0 = no timeout).
  task wait_cpl(bit [7:0] tag, output bit [31:0] data, output bit [2:0] status,
                input time timeout = 0);
    time t0 = $time;
    while (!done.exists(tag)) begin
      if (timeout != 0 && ($time - t0) >= timeout) break;
      // guard fork: "disable fork" only kills this wait's own children
      fork begin
        fork
          @cpl_ev;
          if (timeout != 0) #(timeout - ($time - t0)); else wait (0);
        join_any
        disable fork;
      end join
    end
    if (done.exists(tag)) begin
      data = done[tag].data; status = done[tag].status; done.delete(tag);
    end
    else begin
      `uvm_error(get_type_name(), $sformatf("No completion for config tag 0x%02h", tag))
      data = 32'h0; status = 3'b111;
    end
  endtask
endclass
