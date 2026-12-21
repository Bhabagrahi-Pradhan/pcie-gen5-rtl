# PCIe Gen5 / Gen6 RAL model

UVM register model for the PCIe Gen5 / Gen6 RTL's configuration space. It was built
**before** the RTL: the RALF below is the register contract that the RTL
register blocks (`pcie_*_regs.v`) will implement. Today the RTL
(`rtl/pcie_tl_ep_cfg.v`) implements the header, PM, MSI, the PCI Express
capability and, from G15, the Gen6 blocks at 0x2A0 and 0x2C0; 0x100 holds a
Null extended capability (ID 0000h) that points to 0x2A0. MSI-X and the
extended blocks 0x100-0x29F below are planned, not in the RTL yet.

| Path | What |
|---|---|
| `ralf/pcie_cfg.ralf` | Register map source (RALF). One block per header / capability, systems `pcie_ep_cfg` and `pcie_rc_cfg` |
| `scripts/gen_ral.sh` | Runs Synopsys `ralgen` → `sv/gen/ral_pcie_cfg.sv` (not committed, regenerate) |
| `sv/pcie_ral_adapter.sv` | `pcie_ral_adapter`: RAL read/write → CfgRd0/CfgWr0 on `siv_pcie_tl_sequence_items` |
| `sv/pcie_ral_inc.svh` | Include file in the VIP's style (no packages) + `pcie_ral_set_rc_resets()` |
| `tests/pcie_ral_smoke_test.sv` | Standalone check: block offsets, PCI and extended capability chains, role values |
| `sim/run_ral_smoke.sh` | Generate + compile + run the smoke test on VCS |
| `tests/pcie_ral_cfg_test.sv`, `sim/run_ral_cfg_test.sh` | Adapter + predictor + frontdoor against a mock completer built from the same model (no DUT) |
| `tests/pcie_ral_rtl_gen6_test.sv`, `sim/run_ral_rtl_gen6_test.sh` | G15: the model against the RTL (`rtl/pcie_tl_ep_cfg.v`) through a frontdoor on its register port, Gen6 registers and fields only |

## Register map (same layout in both roles, only the header differs)

| Offset | Block | Notes |
|---|---|---|
| 0x000 | Type 0 header (EP) / Type 1 header (RC) | Reset values = `pcie_tl_ep_cfg.v` default parameters |
| 0x040 | Power Management | next 0x48 (same as the existing TL) |
| 0x048 | MSI, 64-bit, per-vector masking | next 0x60 (same as the existing TL) |
| 0x060 | PCI Express Capability v2 | Slot/Root regs used in RC mode. Gen6 (G15): Flit Mode Supported, Max Link Speed 6, speeds vector 3Fh, Flit Mode Disable, Target Link Speed 6, Flit Mode Status |
| 0x0A0 | MSI-X | new; table at BAR0+0x800, PBA at BAR0+0xC00 |
| 0x100 | AER v2 | Root Error regs used in RC mode |
| 0x148 | Secondary PCIe (8 GT/s EQ) | x16 lane EQ control |
| 0x178 | Data Link Feature | Scaled Flow Control |
| 0x188 | Physical Layer 16 GT/s | |
| 0x1B8 | Physical Layer 32 GT/s | |
| 0x1E8 | Lane Margining at the Receiver | x16 |
| 0x230 | Device Serial Number | |
| 0x240 | LTR | EP only |
| 0x248 | L1 PM Substates | |
| 0x260 | VSEC: port control/status | LTSSM/DL state, link status, timer overrides, interrupt status/mask, error counters; next 0x2A0 |
| 0x2A0 | Physical Layer 64.0 GT/s (G15) | spec 6.1 7.7.7: Status, x16 Lane EQ Control |
| 0x2C0 | Device 3 (G15) | spec 6.1 7.7.9: no L0p, no 14-Bit Tags; end of the extended list |

151 registers (EP), 150 (RC). Every register is one DW. Access types: `ro`
(RO, HwInit, RsvdP), `rw`, `w1c`. Sticky fields are marked `# sticky` in the
RALF. Shared blocks carry EP reset values; `pcie_ral_set_rc_resets()` sets the
RC differences (port type 4, Slot Implemented, DLL Active Reporting, no LTR).

## How to run (VCS)

```sh
sh ral/scripts/gen_ral.sh        # ralgen -uvm -l sv -t pcie_cfg
sh ral/sim/run_ral_smoke.sh      # model-only smoke test, no DUT
sh ral/sim/run_ral_cfg_test.sh   # adapter / predictor / frontdoor, mock completer
sh ral/sim/run_ral_rtl_gen6_test.sh  # model vs RTL, Gen6 registers (G15)
```

## Hooking into the SIV VIP

In `testbench.sv`, after `siv_TL_seq_item.sv`:

```systemverilog
`include "pcie_ral_inc.svh"      // +incdir+<rtl>/ral/sv +incdir+<rtl>/ral/sv/gen
```

In the env (VIP as RC, RTL as EP):

```systemverilog
ral_sys_pcie_ep_cfg   dut_regs = ral_sys_pcie_ep_cfg::type_id::create("dut_regs");
pcie_ral_adapter      cfg_adapter = pcie_ral_adapter::type_id::create("cfg_adapter");
uvm_reg_predictor #(siv_pcie_tl_sequence_items) cfg_pred;
dut_regs.build(); dut_regs.lock_model(); dut_regs.reset();
// connect_phase
dut_regs.default_map.set_sequencer(tl_agent.sequencer, cfg_adapter);
dut_regs.default_map.set_auto_predict(0);
cfg_pred.map = dut_regs.default_map; cfg_pred.adapter = cfg_adapter;
tl_agent.mon.mon_port.connect(cfg_pred.bus_in);   // siv_tl_mon::mon_port
```

For VIP as EP and RTL as RC, use `ral_sys_pcie_rc_cfg` and call
`pcie_ral_set_rc_resets()` after `build()`. The RC's own registers are then
programmed from the SoC side (AXI ECAM window), not over the link.

## Open points to confirm with the VIP
1. `siv_TL_driver` returns no response, so read data must come from the
   monitor through `uvm_reg_predictor` (completion payload → `payload_c[0]`).
   The monitor's analysis port and how it pairs a CplD with its CfgRd
   need checking.
2. Byte order of `payload_c[0]` (assumed byte 0 = bits 7:0).
3. The VIP's existing `RegModel_SFR` (VIP-local SRAM) and `dlf_ext_cpb` stay
   as they are; this model is for the DUT's config space.
4. ralgen and the three tests above run on VCS Q-2020.03 (G15). The RALF was
   checked by script for overlapping registers, field widths and reset widths.
