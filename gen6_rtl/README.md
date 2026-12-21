# gen6_rtl: PCIe Gen6 (Flit Mode, 64.0 GT/s) RTL

This folder holds the complete Gen6 version of the design: RTL, testbenches,
regression script, RAL model and tests, scripts and docs. It runs on its own
and does not use the Gen5 files at the top level of the repository, which stay
as they are on `refine/base`.

Contents: the `gen6/flit-dev` branch at `e13522e` (plan steps G0 to G16)
merged with `refine/base` at `c4d0a08` (DL step 2 CRC refinement, PR #24).

## Where to start

- `doc/gen6_audit_and_plan.md`: the Gen6 plan, step-by-step work log (§7)
  and open questions (§6).
- `doc/architecture.md` §12: Gen6 decisions D11 to D27 and interfaces.
- `doc/rtl_skill.md` Part E: how each Gen6 step was built (E1 to E13).
- `rtl/README.md`: one row per RTL file and testbench.
- Top of the design: `rtl/pcie_top.v` (Endpoint: `pcie_tl_ep` on
  `pcie_link`, up to x16 and 64.0 GT/s, Flit and Non-Flit Mode).

## Running (VCS server, csh)

Run every command from this folder (`gen6_rtl/`); the scripts use paths
relative to it.

```csh
cd gen6_rtl
source ~/setup.cshrc
csh sim/run_tl_dl_tests.csh                # all 25 tests, summary at the end
csh sim/run_tl_dl_tests.csh tb_pcie_top    # one test
sh ral/sim/run_ral_smoke.sh                # RAL model smoke test
sh ral/sim/run_ral_rtl_gen6_test.sh        # RAL model against the RTL (Gen6 registers)
```

Each test builds in `sim/out/<test>/` and writes `run.log` there (`TB PASSED`
or `TB FAILED`). `./simv +trace` in `sim/out/tb_pcie_top/` prints the LTSSM
and DL states of both ports.
