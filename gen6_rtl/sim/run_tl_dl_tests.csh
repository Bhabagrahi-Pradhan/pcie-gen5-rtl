#!/bin/csh -f
# =============================================================================
# run_tl_dl_tests.csh - compile and run the TL and DL unit tests on VCS
#
# Usage, from the repository root on the VCS server:
#   csh sim/run_tl_dl_tests.csh            (all tests)
#   csh sim/run_tl_dl_tests.csh <tb_name>  (one test, e.g. tb_pcie_dl_cmsm)
#
# Each test is built in sim/out/<test>/ and prints "TB PASSED" or
# "TB FAILED: n errors". A summary is printed at the end; the exit status
# is the number of tests that did not pass.
# =============================================================================
if ( -f ~/setup.cshrc ) source ~/setup.cshrc

set root = `pwd`
set rtl  = $root/rtl
set out  = $root/sim/out
set fail = 0

set tl_files = "$rtl/pcie_param_check.v $rtl/pcie_tl_fc_gate.v $rtl/pcie_tl_fifo.v $rtl/pcie_tl_ep_ram.v $rtl/pcie_tl_ep_cfg.v $rtl/pcie_tl_ep_core.v $rtl/pcie_tl_ep.v"

set tests = ( tb_pcie_tl_fc_gate tb_pcie_tl_ep_dl_if tb_pcie_dl_crc tb_pcie_dl_dllp tb_pcie_dl_cmsm tb_pcie_dl_fc tb_pcie_dl_tx tb_pcie_dl_rx tb_pcie_dl_top tb_pcie_pl_os tb_pcie_pl_scr tb_pcie_pl_tx tb_pcie_pl_rx tb_pcie_pl_ltssm tb_pcie_pl_top tb_pcie_fl_crc_fec tb_pcie_fl_tx tb_pcie_fl_rx tb_pcie_fl_retry tb_pcie_fl_dl tb_pcie_tl_flit_hdr tb_pcie_pl_flit tb_pcie_pl_1b tb_pcie_tl_ep_cfg tb_pcie_top )
if ( $#argv > 0 ) set tests = ( $argv )

foreach name ( $tests )
    if ( $name == tb_pcie_tl_fc_gate ) then
        set files = "$root/tb/$name.v $rtl/pcie_tl_fc_gate.v"
    else if ( $name == tb_pcie_tl_ep_cfg ) then
        set files = "$root/tb/$name.v $rtl/pcie_tl_ep_cfg.v"
    else if ( $name == tb_pcie_dl_crc ) then
        set files = "$root/tb/$name.v $rtl/pcie_dl_crc16.v $rtl/pcie_dl_crc32.v"
    else if ( $name == tb_pcie_dl_dllp ) then
        set files = "$root/tb/$name.v $rtl/pcie_dl_dllp.v $rtl/pcie_dl_crc16.v"
    else if ( $name == tb_pcie_pl_os ) then
        set files = "$root/tb/$name.v $rtl/pcie_pl_os_tx.v $rtl/pcie_pl_os_rx.v"
    else if ( $name == tb_pcie_pl_scr ) then
        set files = "$root/tb/$name.v $rtl/pcie_pl_scr8b.v $rtl/pcie_pl_scr128b.v"
    else if ( $name == tb_pcie_pl_tx ) then
        set files = "$root/tb/$name.v $rtl/pcie_pl_tx.v $rtl/pcie_pl_os_tx.v $rtl/pcie_pl_scr8b.v $rtl/pcie_pl_scr128b.v $rtl/pcie_tl_fifo.v"
    else if ( $name == tb_pcie_pl_rx ) then
        set files = "$root/tb/$name.v $rtl/pcie_pl_rx.v $rtl/pcie_pl_rx1b.v $rtl/pcie_pl_os_rx.v $rtl/pcie_pl_tx.v $rtl/pcie_pl_os_tx.v $rtl/pcie_pl_scr8b.v $rtl/pcie_pl_scr128b.v $rtl/pcie_tl_fifo.v"
    else if ( $name == tb_pcie_pl_ltssm ) then
        set files = "$root/tb/$name.v $rtl/pcie_pl_ltssm.v $rtl/pcie_pl_rx.v $rtl/pcie_pl_rx1b.v $rtl/pcie_pl_os_rx.v $rtl/pcie_pl_tx.v $rtl/pcie_pl_os_tx.v $rtl/pcie_pl_scr8b.v $rtl/pcie_pl_scr128b.v $rtl/pcie_tl_fifo.v"
    else if ( $name == tb_pcie_pl_top ) then
        set files = "$root/tb/$name.v $rtl/pcie_pl_top.v $rtl/pcie_pl_ltssm.v $rtl/pcie_pl_rx.v $rtl/pcie_pl_rx1b.v $rtl/pcie_pl_os_rx.v $rtl/pcie_pl_tx.v $rtl/pcie_pl_os_tx.v $rtl/pcie_pl_scr8b.v $rtl/pcie_pl_scr128b.v $rtl/pcie_tl_fifo.v $rtl/pcie_dl_top.v $rtl/pcie_dl_cmsm.v $rtl/pcie_dl_fc.v $rtl/pcie_dl_tx.v $rtl/pcie_dl_replay.v $rtl/pcie_dl_rx.v $rtl/pcie_dl_dllp.v $rtl/pcie_dl_crc16.v $rtl/pcie_dl_crc32.v $rtl/pcie_tl_fc_gate.v"
    else if ( $name == tb_pcie_top ) then
        set files = "$root/tb/$name.v $rtl/pcie_top.v $rtl/pcie_link.v $rtl/pcie_tl_flit_hdr.v $tl_files $rtl/pcie_pl_top.v $rtl/pcie_pl_ltssm.v $rtl/pcie_pl_rx.v $rtl/pcie_pl_rx1b.v $rtl/pcie_pl_os_rx.v $rtl/pcie_pl_tx.v $rtl/pcie_pl_os_tx.v $rtl/pcie_pl_scr8b.v $rtl/pcie_pl_scr128b.v $rtl/pcie_dl_top.v $rtl/pcie_dl_tx.v $rtl/pcie_dl_replay.v $rtl/pcie_dl_rx.v $rtl/pcie_dl_crc32.v $rtl/pcie_fl_dl.v $rtl/pcie_dl_cmsm.v $rtl/pcie_dl_fc.v $rtl/pcie_dl_dllp.v $rtl/pcie_dl_crc16.v $rtl/pcie_fl_retry.v $rtl/pcie_fl_rx.v $rtl/pcie_fl_tx.v $rtl/pcie_fl_crc.v $rtl/pcie_fl_fec_enc.v $rtl/pcie_fl_fec_dec.v"
    else if ( $name == tb_pcie_pl_flit ) then
        set files = "$root/tb/$name.v $rtl/pcie_pl_top.v $rtl/pcie_pl_ltssm.v $rtl/pcie_pl_rx.v $rtl/pcie_pl_rx1b.v $rtl/pcie_pl_os_rx.v $rtl/pcie_pl_tx.v $rtl/pcie_pl_os_tx.v $rtl/pcie_pl_scr8b.v $rtl/pcie_pl_scr128b.v $rtl/pcie_fl_dl.v $rtl/pcie_dl_cmsm.v $rtl/pcie_dl_fc.v $rtl/pcie_dl_dllp.v $rtl/pcie_dl_crc16.v $rtl/pcie_fl_retry.v $rtl/pcie_fl_rx.v $rtl/pcie_fl_tx.v $rtl/pcie_fl_crc.v $rtl/pcie_fl_fec_enc.v $rtl/pcie_fl_fec_dec.v $rtl/pcie_tl_fc_gate.v"
    else if ( $name == tb_pcie_pl_1b ) then
        set files = "$root/tb/$name.v $rtl/pcie_pl_rx.v $rtl/pcie_pl_rx1b.v $rtl/pcie_pl_os_rx.v $rtl/pcie_pl_tx.v $rtl/pcie_pl_os_tx.v $rtl/pcie_pl_scr8b.v $rtl/pcie_pl_scr128b.v $rtl/pcie_tl_fifo.v"
    else if ( $name == tb_pcie_tl_flit_hdr ) then
        set files = "$root/tb/$name.v $rtl/pcie_tl_flit_hdr.v $tl_files"
    else if ( $name == tb_pcie_fl_dl ) then
        set files = "$root/tb/$name.v $rtl/pcie_fl_dl.v $rtl/pcie_dl_cmsm.v $rtl/pcie_dl_fc.v $rtl/pcie_dl_dllp.v $rtl/pcie_dl_crc16.v $rtl/pcie_fl_retry.v $rtl/pcie_fl_rx.v $rtl/pcie_fl_tx.v $rtl/pcie_fl_crc.v $rtl/pcie_fl_fec_enc.v $rtl/pcie_fl_fec_dec.v $rtl/pcie_tl_fc_gate.v"
    else if ( $name == tb_pcie_fl_retry ) then
        set files = "$root/tb/$name.v $rtl/pcie_fl_retry.v $rtl/pcie_fl_rx.v $rtl/pcie_fl_tx.v $rtl/pcie_fl_crc.v $rtl/pcie_fl_fec_enc.v $rtl/pcie_fl_fec_dec.v"
    else if ( $name == tb_pcie_fl_rx ) then
        set files = "$root/tb/$name.v $rtl/pcie_fl_rx.v $rtl/pcie_fl_tx.v $rtl/pcie_fl_crc.v $rtl/pcie_fl_fec_enc.v $rtl/pcie_fl_fec_dec.v"
    else if ( $name == tb_pcie_fl_tx ) then
        set files = "$root/tb/$name.v $rtl/pcie_fl_tx.v $rtl/pcie_fl_crc.v $rtl/pcie_fl_fec_enc.v $rtl/pcie_fl_fec_dec.v"
    else if ( $name == tb_pcie_fl_crc_fec ) then
        set files = "$root/tb/$name.v $rtl/pcie_fl_crc.v $rtl/pcie_fl_fec_enc.v $rtl/pcie_fl_fec_dec.v"
    else if ( $name == tb_pcie_dl_cmsm ) then
        set files = "$root/tb/$name.v $rtl/pcie_dl_cmsm.v"
    else if ( $name == tb_pcie_dl_fc ) then
        set files = "$root/tb/$name.v $rtl/pcie_dl_fc.v"
    else if ( $name == tb_pcie_dl_top ) then
        set files = "$root/tb/$name.v $root/tb/pcie_pl_stub.v $rtl/pcie_dl_top.v $rtl/pcie_dl_cmsm.v $rtl/pcie_dl_fc.v $rtl/pcie_dl_tx.v $rtl/pcie_dl_replay.v $rtl/pcie_dl_rx.v $rtl/pcie_dl_dllp.v $rtl/pcie_dl_crc16.v $rtl/pcie_dl_crc32.v $rtl/pcie_tl_fc_gate.v"
    else if ( $name == tb_pcie_dl_rx ) then
        set files = "$root/tb/$name.v $rtl/pcie_dl_rx.v $rtl/pcie_dl_crc32.v"
    else if ( $name == tb_pcie_dl_tx ) then
        set files = "$root/tb/$name.v $rtl/pcie_dl_tx.v $rtl/pcie_dl_replay.v $rtl/pcie_dl_dllp.v $rtl/pcie_dl_crc16.v $rtl/pcie_dl_crc32.v"
    else
        set files = "$root/tb/$name.v $tl_files"
    endif
    set dir = $out/$name
    rm -rf $dir
    mkdir -p $dir
    echo "==== ${name}: compile"
    vcs -full64 +v2k -timescale=1ns/1ps +incdir+$rtl +incdir+$root/tb -top $name \
        -Mdir=$dir/csrc -o $dir/simv -l $dir/compile.log $files >& /dev/null
    if ( ! -x $dir/simv ) then
        echo "==== ${name}: COMPILE FAILED (see $dir/compile.log)"
        tail -20 $dir/compile.log
        @ fail = $fail + 1
        continue
    endif
    echo "==== ${name}: run"
    ( cd $dir && ./simv -l run.log >& /dev/null )
    set res = "`grep -h 'TB PASSED\|TB FAILED' $dir/run.log`"
    if ( "$res" == "" ) set res = "NO RESULT (see $dir/run.log)"
    echo "==== ${name}: $res"
    grep -h "^ERROR" $dir/run.log | head -20
    if ( "$res" != "TB PASSED" ) @ fail = $fail + 1
end

echo "==== SUMMARY: $fail test(s) did not pass"
exit $fail
