#!/bin/sh
# VCS smoke test for the RAL model alone (no DUT, no VIP). Run from repo root.
set -e
sh ral/scripts/gen_ral.sh
vcs -full64 -sverilog -ntb_opts uvm-1.2 -timescale=1ns/1ps \
    +incdir+ral/sv +incdir+ral/sv/gen \
    ral/tests/pcie_ral_smoke_test.sv -top pcie_ral_smoke_tb -o ral/sim/simv -l ral/sim/comp.log
./ral/sim/simv +UVM_TESTNAME=pcie_ral_smoke_test -l ral/sim/sim.log
# VCS exits 0 even with UVM errors: fail the script on any UVM_ERROR/FATAL.
if grep -Eq "^UVM_(ERROR|FATAL) :[ ]*[1-9]" ral/sim/sim.log; then echo "FAIL: UVM errors in ral/sim/sim.log"; exit 1; fi
echo "PASS: ral/sim/sim.log"
