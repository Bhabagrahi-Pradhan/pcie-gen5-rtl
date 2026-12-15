#!/bin/sh
# VCS self-check of adapter + predictor + frontdoor with a mock completer
# (no DUT, no VIP). Run from repo root after ral/scripts/gen_ral.sh.
set -e
[ -f ral/sv/gen/ral_pcie_cfg.sv ] || sh ral/scripts/gen_ral.sh
vcs -full64 -sverilog -ntb_opts uvm-1.2 -timescale=1ns/1ps \
    +incdir+ral/sv +incdir+ral/sv/gen +incdir+ral/tests \
    ral/tests/pcie_ral_cfg_test.sv -top pcie_ral_cfg_tb -o ral/sim/simv_cfg -l ral/sim/comp_cfg.log
./ral/sim/simv_cfg +UVM_TESTNAME=pcie_ral_cfg_test -l ral/sim/sim_cfg.log
