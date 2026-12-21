#!/bin/sh
# Generate the UVM RAL model from the RALF with Synopsys ralgen (ships with VCS).
# Usage: sh ral/scripts/gen_ral.sh        (run from the repo root)
# Output: ral/sv/gen/ral_pcie_cfg.sv  (classes ral_sys_pcie_ep_cfg,
#         ral_sys_pcie_rc_cfg, ral_block_*, ral_reg_*)
set -e
RALF=ral/ralf/pcie_cfg.ralf
OUT=ral/sv/gen
mkdir -p "$OUT"
( cd "$OUT" && ralgen -uvm -l sv -t pcie_cfg -o ral_pcie_cfg "../../ralf/pcie_cfg.ralf" )
echo "RAL generated: $OUT/ral_pcie_cfg.sv"
