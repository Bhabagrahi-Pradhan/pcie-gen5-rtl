#!/bin/sh
# VCS: generated RAL model against the RTL config space (rtl/pcie_tl_ep_cfg.v)
# for the Gen6 registers (G15). Run from repo root.
set -e
[ -f ral/sv/gen/ral_pcie_cfg.sv ] || sh ral/scripts/gen_ral.sh
vcs -full64 -sverilog -ntb_opts uvm-1.2 -timescale=1ns/1ps \
    +incdir+ral/sv +incdir+ral/sv/gen +incdir+rtl \
    ral/tests/pcie_ral_rtl_gen6_test.sv rtl/pcie_tl_ep_cfg.v \
    -top pcie_ral_rtl_gen6_tb -o ral/sim/simv_rtl -l ral/sim/comp_rtl.log
./ral/sim/simv_rtl +UVM_TESTNAME=pcie_ral_rtl_gen6_test -l ral/sim/sim_rtl.log
# VCS exits 0 even with UVM errors: fail the script on any UVM_ERROR/FATAL.
if grep -Eq "^UVM_(ERROR|FATAL) :[ ]*[1-9]" ral/sim/sim_rtl.log; then echo "FAIL: UVM errors in ral/sim/sim_rtl.log"; exit 1; fi
echo "PASS: ral/sim/sim_rtl.log"
