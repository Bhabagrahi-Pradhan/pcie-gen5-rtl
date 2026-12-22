---
name: Project status
description: Progress report for the PCIe Gen5 RTL project; read for the current state of work
---
# PCIe Gen5 RTL — status (as of 2026-12-18)

**RTL development is about 55% done overall** (estimate, weighted by the work left in each area).

1. **TL, DL and PL RTL are first-cut complete (about 70%).** All three layers exist in the TL coding style, and the PL work (PRs #16 to #21) is merged into the review branch `refine/base`. `main` is unchanged.
2. **Spec re-check of DL is in progress (about 25% of the refinement pass).** DL step 1 passed on VCS and is waiting for review in PR #22. Step 2 (CRC) matches the spec with no RTL change, but needs four extra tests and is waiting for the user's OK on five questions. After DL, PL and RC still need the same re-check.
3. **The RAL model is complete (about 60% of the RAL work).** It has 139 EP and 138 RC registers and passes on VCS. Still missing: the connection to the VIP, RTL register blocks for the full map (the current EP covers only 37 registers), backdoor paths, and tests against the real RTL.
4. **The VIP-side fixes haven't started (0%).** The VIP PL extension (K/D, sync headers, scrambling) and the VIP CRC bit-order fix are both waiting for approval. The full RTL-plus-VIP VCS run, and synthesis/timing after that, are still to come.

**Waiting on the user:** review and merge PR #22, answer the DL step 2 questions, and wake Rudra's PC so VCS can run.

# Where the rest lives
- Architecture spec: `doc/architecture.md`
- RTL build steps: `doc/rtl_skill.md`
- RTL file list: `rtl/README.md`
- RAL model: `ral/README.md`
- Project notes (goal, rules, decisions, VIP plans): the other files in `transfer/`. Server addresses, usernames, key names and emails are removed from them.
