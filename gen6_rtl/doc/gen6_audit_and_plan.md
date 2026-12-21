# pcie-gen5-rtl: repository audit and PCIe Gen 6 extension plan

Date: 2026-12-20 (audit). Updated with every Gen6 step (see §7, work log).
Repository: `Bhabagrahi-Pradhan/pcie-gen5-rtl` (cloned to `./pcie-gen5-rtl`)
Spec used: PCI Express Base Specification Revision 6.0 for the audit and G0–G8; Revision 6.1 (`../PCI_Express_Base_6.1 6.pdf`) from the G8 follow-up on (flit retry rules updated to 6.1)

---

## 1. Branch audit

26 remote branches. Checked how far each branch is ahead of or behind `main` and the review branch `refine/base`.

### 1.1 Where the current work is

| Branch | Last commit | What it holds | Status |
| --- | --- | --- | --- |
| **`refine/dl1-tl-dl-if`** | 2026-12-17 | `refine/base` + DL step 1 refinement (sticky Aux PM Enable, FC gate boundary tests) = PR #22 | **Most complete RTL tree.** Waiting for review |
| **`refine/base`** | 2026-12-17 | `main` + PL steps 3 to 8 (PRs #16 to #21 merged here, not to `main`) | Review/integration branch. Baseline 15/15 VCS pass |
| **`claude/project-thread-leoxyg`** | 2026-12-18 (newest) | `main` + `transfer/` folder (project notes, status, VIP plans) | **Notes only, no RTL.** It branches from `main`, so it does not have PL steps 3 to 8 |
| `main` | 2026-12-16 | Up to PR #15 (DL steps 1 to 8, PL steps 1 and 2, RAL) | **Behind**: missing about 5,500 lines of PL (TX, RX, LTSSM, EQ, PL top) |

### 1.2 Stale branches (fully merged, safe to delete after review)

All of these have 0 commits that are not already in `main` or `refine/base`:

- `dl/step1-tl-dl-interface`, `dl/step2-crc` … `dl/step8-top` (merged into `main`)
- `pl/step1-os`, `pl/step2-scr` (merged into `main`)
- `pl/step3-tx` … `pl/step8-top` (merged into `refine/base`, not `main`)
- `doc/architecture-spec`, `doc/lane-interface-decisions`, `doc/rtl-skill`
- `claude/project-thread-eunrx8`, `claude/ral-cfg-predictor-1797337048` (RAL work, merged)

### 1.3 Branch issues to fix

1. `main` is two steps behind the real state. The planned final PR `refine/base` → `main` is still open work.
2. `transfer/` (project notes) is only on a branch cut from `main`. Merge it into `refine/base` so the notes and the RTL live together.
3. PRs #16 to #21 were retargeted to `refine/base`. The notes say they are "to be closed at end". They are still open.

---

## 2. Project status (from the docs and the code)

Docs read: `doc/architecture.md` (spec, decisions D1 to D10), `doc/rtl_skill.md` (build steps), `rtl/README.md`, `transfer/status.md`, `transfer/MEMORY.md` and the other notes.

**Goal:** synthesizable Verilog-2001 PCIe Gen5 RTL (TL + DL + PL logical sub-block), backward compatible to Gen1, dual role (EP and Root Port), registers RAL-programmable. Verified on VCS against RTL-to-RTL testbenches and, later, the SIV Gen6 VIP.

**Overall: about 55% done** (the project's own estimate on 2026-12-18; matches what the code shows).

| Area | State | Notes |
| --- | --- | --- |
| TL | **EP only, completer only, 32-bit.** ~1.2 k lines | Inherited from a cocotbext port. Has a TX flow-control gate. No requester, no RC/Type 1, no AXI, no AER, no messages, no ECRC, 1 outstanding NP, 37 of 139 registers |
| DL | **First cut done** (8 steps, ~2 k lines) | DLCMSM, feature exchange, FC (VC0, scaled FC), seq + LCRC, replay buffer, Ack/Nak, DLLP build/check. Refinement pass: step 1 done (PR #22), step 2 (CRC) reviewed, waiting on 5 user questions |
| PL | **First cut done** (8 steps, ~3.5 k lines) | OS gen/parse, 8b/10b and 128b/130b scramblers, framing, deskew, LTSSM (Detect…L0, Recovery, speed change to 32 GT/s, EQ phases 0 to 3, L0s/L1/L2, Disabled, Hot Reset) |
| RAL | Model done, passes on VCS | 139 EP / 138 RC registers. Not connected to the VIP; RTL implements only 37 registers |
| VIP fixes | Not started | VIP PL extension (K/D, sync header, scrambling) and VIP CRC bit-order fix are waiting for approval |
| Full-stack top | **Missing** | No `pcie_top`. TL↔DL is tested in `tb_pcie_tl_ep_dl_if`, DL+PL in `tb_pcie_pl_top`, but TL+DL+PL never run together |
| Verification | 15 self-checking Verilog TBs | All RTL-vs-RTL except CRC and scrambler (spec vectors). VCS only |

### 2.1 Known gaps in the Gen5 RTL that matter for Gen6

| Gap | Where | Why it matters for Gen6 |
| --- | --- | --- |
| **PL is x1, x2, x4 only** (32-bit DL path, one symbol per lane per clock) | `pcie_pl_tx.v`, `pcie_pl_rx.v`, `pcie_pl_top.v` | Flit mode and L0p need x8 and x16. L0p must support every width up to the configured one |
| **`DATA_W` is 32 only** in TL and DL | `pcie_param_check` `DATA_W_IMPL` | A 256-byte flit at x16 needs a wide datapath |
| **One symbol per lane per clock** | whole PL | At 64 GT/s that is an 8 GHz clock. Need several symbols per lane per clock |
| **`FLIT_MODE` is a compile-time parameter** | `pcie_defines.vh`, D1/D9 | Flit Mode is *negotiated* during training (TS1/TS2 Symbol 4 bit 0). A Gen6 port must fall back to non-flit with a Gen5 partner. It has to be a run-time mode |
| No width downsizing, no lane reversal | LTSSM | Needed for a port to form an xN and an x1 link (required, 4.2.5.11.1), and is the base for L0p |
| TS fields read from Lane 0 only | LTSSM / `pcie_pl_rx` | Flit Mode Supported must be checked on all lanes |
| Compliance, Loopback deferred | LTSSM | Needed later for 64 GT/s compliance patterns |
| No 128b/130b precoding at 32 GT/s, no EQ bypass | LTSSM | Gen6 links often use EQ bypass to the highest rate |
| x12 and x32 allowed in non-flit (D9) | `pcie_param_check.v` | The 6.0 spec allows only x1, x2, x4, x8, x16 (4.2.5.11). Drop x12/x32 when moving to 6.0 compliance |

---

## 3. Interfaces implemented today

### 3.1 Application side (TL top `pcie_tl_ep`)

| Interface | Signals | Notes |
| --- | --- | --- |
| BAR memory | Internal: one `pcie_tl_ep_ram` per BAR (BAR0 4 KB mem, BAR1 256 B I/O, BAR2 64 KB 64-bit prefetchable) | No external memory/app port: the RAMs sit inside the top |
| MSI request | `msi_req`, `msi_vector[4:0]`, `msi_ready`, `msi_sent`, `msi_fail` | MSI only (no MSI-X table, no INTx) |
| Config status out | `bus_num`, `mem_enable`, `bus_master_enable`, `msi_enable`, `max_payload_size` | |
| Link status in | `link_speed[3:0]`, `link_width[5:0]` | For Link Status register |
| Error pulses | `err_ur`, `err_malformed`, `err_poisoned`, `err_unexp_cpl`, `dl2tl_overflow` | No AER logging |

### 3.2 TL ↔ DL (spec §4.1)

| Group | Signals |
| --- | --- |
| TX TLP stream | `tl2dl_valid/data[31:0]/last/ready` (one DW per clock) |
| RX TLP stream | `dl2tl_valid/data[31:0]/last/ready`, `dl2tl_overflow` |
| Link state | `dl_up` |
| Credit limits | `fc_lim_ph/pd/nph/npd/cplh/cpld`, `fc_inf[5:0]`, `fc_hdr_scale`, `fc_data_scale` |
| Credit release | `fc_rel_valid/type/data` |

### 3.3 DL ↔ PL (spec §4.2)

| Group | Signals |
| --- | --- |
| TX packet stream | `dl2pl_valid/data[31:0]/keep[3:0]/last/is_dllp/ready` |
| RX packet stream | `pl2dl_valid/data/keep/last/is_dllp/err/nullified` |
| Link status | `pl_link_up`, `pl_timer_hold`, `pl_link_l0` |
| Retrain request | `pl_retrain` (DL) → `dl_retrain` (PL), REPLAY_NUM rollover |

### 3.4 PL ↔ PHY: lane interface (decision D2, PIPE-like subset)

| Group | Signals (per lane unless noted) |
| --- | --- |
| TX | `lane_tx_data[7:0]`, `lane_tx_datak`, `lane_tx_valid`, `lane_tx_block_start`, `lane_tx_sync_hdr[1:0]`, `lane_tx_elec_idle` |
| RX | `lane_rx_data`, `lane_rx_datak`, `lane_rx_valid`, `lane_rx_block_start`, `lane_rx_sync_hdr`, `rx_elec_idle` |
| Detect | `rx_detected` (tied/strapped, no PHY) |
| Rate | `rate[2:0]` (0 = 2.5 … 4 = 32 GT/s) |
| Equalization | `eq_eval_start`, `eq_eval_preset`, `eq_eval_done`, `eq_eval_fom`, `tx_preset`, `tx_coef[18/lane]` |

### 3.5 Control and status sidebands

| Layer | Inputs | Outputs |
| --- | --- | --- |
| PL | `dir_retrain`, `dir_disable`, `dir_hot_reset`, `dir_speed_change` + `target_rate`, `dir_l0s/l1/l2`, `dir_eq`, `scr_dis_req`, `eq_ctl_8g/16g/32g` | `ltssm_state`, `rate`, `link_width`, `partner_n_fts`, `partner_rate_id`, `eq_status`, `tx_in_l0s`, `rx_in_l0s`, `hot_reset`, `link_disabled`, `rx_aligned`, `err_rx/framing/deskew/parity/tx_underrun` |
| DL | `link_disable`, `feat_ex_en`, `local_feat`, `sd_block` | `dl_state`, `remote_feat`, `scaled_fc_active`, seq numbers, `replay_num`, error pulses, `rx_pm/rx_pm_type`, `rx_vendor/rx_vendor_data` |

### 3.6 Register access

Only through config TLPs (CfgRd0/CfgWr0) on the link. That is the RAL front door. There is no local register bus (APB/AXI-Lite/DBI).

### 3.7 Interfaces not yet present

| Interface | Layer | Why |
| --- | --- | --- |
| AXI4 slave (MMIO + ECAM) and AXI4 master (DMA) | App (RC) | Scenario B in the architecture, decision D5 still open |
| Requester / DMA port with tag management | App (EP + RC) | EP is completer-only |
| AXI4-Stream or wide TLP stream with straddling (`sop/eop` per slot) | App ↔ TL | Standard for wide (256/512-bit) cores |
| Local register bus (APB or AXI4-Lite, "DBI") | App | Local software and RAL back-door access without the link |
| Interrupt interface: MSI-X, INTx | App | |
| Power management interface (D-states, PME, L1/L2 requests, `wake`) | App ↔ TL/PL | |
| Error/AER reporting interface | App | |
| Sideband pins: `perst_n`, `clkreq_n`, `wake_n` | Top | |
| PIPE 5.x / 6.x adapter | PL ↔ PHY | D3 deferred |
| **Flit interface** (DL/flit ↔ PL) | Inside the stack | New in Gen6 (below) |
| **L0p width control** | App/regs ↔ PL | New in Gen6 |

---

## 4. What Gen6 asks for (spec 6.0 facts checked)

| Topic | Spec | What it means for the RTL |
| --- | --- | --- |
| Flit size | 4.2.3.3 | 256 bytes: TLP bytes 0 to 235, DLP 236 to 241 (6 B), CRC 242 to 249 (8 B), ECC 250 to 255 (6 B, 3-way interleaved, single-byte correct per group) |
| Flit at every rate | 4.2.3 | 8b/10b (2.5, 5.0 GT/s): no STP/SDP/END/EDB. 128b/130b (8, 16, 32 GT/s): no framing tokens. 1b/1b (64 GT/s): Flit Mode only. ECC is used at every rate "for consistency" |
| Flit striping | Tables 4-10 to 4-14 | Byte-interleaved across lanes, one table per width x16, x8, x4, x2, x1 |
| 64.0 GT/s | 4.2.3.1 | PAM4, 1b/1b, gray coding, precoding, 1b/1b scrambling. OS blocks are 16 bytes (SKP is 40 B TX, 24 to 56 B RX). New TS0 OS for 64 GT/s EQ. Supported-speeds encoding `1 0111b` |
| Flit Mode negotiation | 4.2.7.3, TS Symbol 4 bit 0 | Flit Mode Supported in TS1/TS2 from Polling. Flit Mode is on if both sides sent it in 8 consecutive TS2 on all lanes. Data stream mode is decided before LinkUp |
| Flit types | Table 4-16 | IDLE flit, NOP flit, Payload flit |
| DLP | 4.2.3.4.2, Table 4-17 | Flit Usage, Prior Flit was Payload, Replay Command, Flit Sequence Number, DLLP payload (Optimized_Update_FC, NOP2, Link Management, standard DLLPs) |
| Flit retry | 4.2.3.4.2.1 | IDLE handshake, sequence-number handshake, normal exchange. Ack/Nak by flit sequence number, standard and selective Nak, replay of TLP bytes only (DLP is refreshed) |
| TLP headers in Flit Mode | 2.2.1.2 | New header layout (Type byte, OHC, 14-bit tags, no TD). The TL must build and parse it |
| Flow control | 3.4, Chapter 2 | Shared Flow Control is always on in Flit Mode |
| Link widths | 4.2.5.11 | x1, x2, x4, x8, x16 only |
| **L0p** | 4.2.6.7 | Flit Mode only, optional but strongly recommended. Symmetric widths; all legal widths up to the configured width must be supported; at least one lane active. Negotiated in Configuration.Complete (LinkUp = 0). Request/Ack/Nak through Link Management DLLP (L0p.Cmd, L0p.Priority). 1 µs response, 2 µs re-request/abandon. Down-size: EIOSQ instead of SKP on lanes turning off. Up-size: TS1 → TS2 → SDS on activating lanes, deskew with SKP, 24 ms timeout → Recovery. Recovery goes back to full configured width. Link Upconfigure (via Configuration) is *not* supported in Flit Mode |
| Registers | Ch. 7 | PCIe Capabilities bit 15 Flit Mode Supported; Link Control Flit Mode Disable; Link Status 2 Flit Mode Status; Device Capabilities/Control/Status 3 (L0p Supported/Enable, Remote L0p Supported); Physical Layer 64.0 GT/s ext cap; Flit Logging ext cap; supported speeds vector with 64 GT/s |

---

## 5. Gen6 extension plan

### 5.1 Architecture decisions to make first (for the decision log, D11+)

| # | Question | Recommendation |
| --- | --- | --- |
| D11 | Flit Mode: compile-time or run-time | **Run-time.** Replace `FLIT_MODE` by `FLIT_SUPPORT` (capability) and a `flit_mode_active` signal from the LTSSM. Keep the non-flit path as is; a Gen6 port must still train non-flit with a Gen5 partner |
| D12 | Where the flit logic lives | **New `pcie_fl_*` block between DL and PL**: flit packer/unpacker, CRC, FEC, flit retry buffer, DLP. Reuse DLCMSM, FC and DLLP formats from the DL. The PL carries whole flits in flit mode instead of TLP/DLLP framing |
| D13 | Datapath width and symbols per clock | Add `SYMS_PER_CLK` (1, 2, 4, 8) per lane. Flit side `FLIT_DW` 256 or 512 bits per beat (a flit = 8 or 4 beats). PL must support x8 and x16 |
| D14 | How the existing TL produces flit-mode TLPs | MVP: a **header converter** (non-flit header ↔ flit-mode header) between TL and the flit packer, so the current EP core works unchanged. Later: native flit-mode TL (OHC, 14-bit tags) |
| D15 | 64 GT/s physical functions (PAM4, gray coding, precoding) | Logical side only: 1b/1b block handling, OS formats, 1b/1b scrambler in the PL. Gray coding and precoding as an optional block at the lane interface (parameter), PAM4 stays in the PHY |
| D16 | Lane interface for 64 GT/s | Extend: `rate` to 3'd5 (64 GT/s), per-lane `SYMS_PER_CLK` bytes, `sync_hdr` unused at 1b/1b, `lane_tx_precode_en`. Plan the PIPE 6.x adapter later (D3) |
| D17 | VIP readiness | Check whether the SIV Gen6 VIP really supports flit mode, 64 GT/s and L0p. Until then, verify RTL-vs-RTL (same as Gen3 to 5 today) |
| D18 | Base branch | Start Gen6 from `refine/base` (after PR #22), on a `gen6/base` integration branch, one PR per step, same flow as DL/PL steps |

### 5.2 Priority 1: basic Gen6 (flit transmission, flit mode at every rate, 64 GT/s, L0p, widths)

> **Scope change (user, 2026-12-20):** G3 (width negotiation: downsizing, lane reversal) and
> G14 (L0p) are **deferred**. G2 (x8/x16) stays. Everything else in this table is in scope.
> Work happens on the local branch `gen6/flit-dev` (from `refine/dl1-tl-dl-if` @0c1cc51);
> no existing branch is changed and nothing is merged or pushed. The VIP has no Gen6
> support, so every step is verified RTL-vs-RTL with self-checking Verilog testbenches, as
> in the DL/PL steps (VCS on the remote server for sign-off).

Order follows the dependencies. Each step = one test + VCS + PR + `rtl_skill.md` section, as the project does today.

| Step | Work | New/changed files | Test |
| --- | --- | --- | --- |
| **G0** | Pre-work: merge `refine/base` to `main` (or agree the base), merge `transfer/` notes, record D11 to D18 in `architecture.md` | docs | — |
| **G1** | Global defines for Gen6: `PCIE_RATE_64G`, flit types, DLP fields, flit layout constants, `FLIT_SUPPORT`, `SYMS_PER_CLK`. Parameter check: widths x1 to x16 for 6.0 | `pcie_defines.vh`, `pcie_param_check.v` | elaboration checks |
| **G2** | **Widen the PL to x8 and x16** and several symbols per clock (TX, RX, deskew, scramblers, OS gen/parse per lane) for the existing non-flit modes | `pcie_pl_tx/rx/os_*/scr*` | re-run all PL TBs at x8, x16 |
| **G3** | **Width negotiation**: downsizing in Configuration (form xN or x1), lane reversal, TS fields checked on every lane | `pcie_pl_ltssm.v`, `pcie_pl_rx.v` | x16 port vs x8/x4/x1 partner, reversed lanes |
| **G4** | **Flit Mode negotiation** in the LTSSM: Flit Mode Supported in TS1/TS2 Symbol 4 bit 0, decision in Configuration, `flit_mode_active`, Flit Mode Disable control. Also 64 GT/s in the Data Rate Identifier (`1 0111b`) | `pcie_pl_ltssm.v`, `pcie_pl_os_tx/rx.v` | Gen6↔Gen6 → flit; Gen6↔Gen5 → non-flit |
| **G5** | **Flit CRC (8 B) and FEC (3-way ECC, 6 B)**: encoder, decoder with single-byte correction per group, uncorrectable detect | `pcie_fl_crc.v`, `pcie_fl_fec_enc.v`, `pcie_fl_fec_dec.v` | spec vectors / reference model, error injection |
| **G6** | **Flit TX assembler**: pack TLP bytes into 236-byte slots (TLPs cross flits), NOP TLP fill, DLP build (Flit Usage, seq, Replay Command, DLLP payload), IDLE/NOP/Payload flits | `pcie_fl_tx.v` | flit content checks |
| **G7** | **Flit RX disassembler**: FEC correct, CRC check, DLP decode, TLP extract, NOP drop | `pcie_fl_rx.v` | TX→RX loop with errors |
| **G8** | **Flit retry**: flit replay buffer (TLP bytes only), IDLE handshake, sequence-number handshake, Ack/Nak by flit sequence number (standard Nak; selective Nak optional later), replay scheduling | `pcie_fl_replay.v`, changes in `pcie_fl_tx/rx` | replay with injected errors |
| **G9** | **DL in flit mode**: DLLPs in DLP bytes 2 to 5 (NOP2, Optimized_Update_FC, InitFC, PM, Link Management), Shared FC (always on in Flit Mode) for VC0, DLCMSM reuse. First: check the flit-mode sections already built (flit layout, CRC/FEC, TX/RX, retry) against Base Spec 6.1 | `pcie_dl_fc.v`, `pcie_dl_dllp.v`, `pcie_dl_top.v` | FC init + updates over flits |
| **G10** | **TL header converter** (non-flit ↔ flit-mode headers) so the EP core sends/receives in flit mode | `pcie_tl_flit_hdr.v` | MRd/MWr/Cfg/Cpl round trip |
| **G11** | **PL flit data stream at 8b/10b and 128b/130b**: flits striped per Tables 4-10 to 4-14, no tokens/K framing, OS insertion at flit boundaries (4.2.3.4.5), SKP/EIEOS rules, IDLE flit start after SDS + Control SKP (128b) or after TS2 (8b/10b) | `pcie_pl_tx/rx.v` | flit mode at 2.5, 5, 8, 16, 32 GT/s, x1 to x16 |
| **G12** | **64 GT/s, 1b/1b**: 16-byte OS blocks (TS1, TS2, EIOS, EIEOS, SDS), 40-byte SKP TX / 24 to 56 B RX, block alignment with EIEOS rules, 1b/1b scrambler, optional gray/precode block | `pcie_pl_os_*`, `pcie_pl_scr128b.v` (1b/1b rules, Gray), `pcie_pl_rx1b.v` (new: alignment and OS rules), `pcie_pl_tx/rx.v`; precoding deferred | x1/x4/x16 at 64 GT/s, OS detection with bit errors |
| **G13** | **Speed change and EQ to 64 GT/s**: Recovery.Speed to 64 GT/s, Recovery.Equalization at 64 GT/s with TS0 OS, settings kept per rate | `pcie_pl_ltssm.v`, `pcie_pl_os_tx.v`, `pcie_pl_os_rx.v`, `pcie_pl_scr128b.v`, `pcie_pl_rx1b.v`, `pcie_pl_tx.v`, `pcie_pl_top.v`, `pcie_defines.vh`; tests `tb_pcie_pl_1b` (step H), `tb_pcie_pl_flit` | train 2.5 → 64 GT/s |
| **G14** | **L0p**: L0p capability exchange in Configuration.Complete; Link Management DLLP (L0p.Cmd, Priority) request/Ack/Nak; 1 µs / 2 µs timers; arbitration of simultaneous requests; down-size (EIOSQ at the next SKP, TTX-IDLE-MIN); up-size (TS1 → TS2 → SDS on new lanes, deskew, 24 ms → Recovery); dynamic flit striping width; Recovery → full width; Hardware Autonomous Width Disable rule; `l0p_req_width` control input | `pcie_pl_ltssm.v` (L0p sub-machine or `pcie_pl_l0p.v`), `pcie_pl_tx/rx.v`, `pcie_dl_dllp.v` | x16 ↔ x8/x4/x2/x1 ↔ x16 with traffic, both sides requesting, Nak, lost Ack (EIOSQ = Ack) |
| **G15** | **Registers**: Flit Mode Supported, Flit Mode Disable, Flit Mode Status, 64 GT/s in Link Cap/Cap 2, Device 3 ext cap (L0p), Physical Layer 64.0 GT/s ext cap (minimum), RALF update | `pcie_tl_ep_cfg.v`, `ral/ralf/pcie_cfg.ralf` | RAL test |
| **G16** | **Full-stack top and test**: `pcie_top` (TL + header converter + DL + flit + PL), two tops back to back: non-flit Gen5 fallback, flit at every rate, 64 GT/s, L0p resizing under traffic, retrain, Hot Reset | `pcie_top.v`, `tb_pcie_top.v` | full VCS suite |

Rough split of effort: G2 to G4 (PL width + negotiation) ~25%, G5 to G9 (flit core + retry + DL) ~35%, G10 to G13 (TL conversion, PL flit stream, 64 GT/s) ~25%, G14 to G16 (L0p, regs, integration) ~15%.

### 5.3 Priority 2: rest of Gen6 (full plan, later)

| Area | Features |
| --- | --- |
| TL | Native flit-mode TL: OHC (Orthogonal Header Content), 14-bit tags, larger tag space and more outstanding NP, TLP prefixes in flit form; requester (DMA, MSI-X); AER with flit-mode header logs; ECRC in flit mode |
| Roles | Root Port: Type 1 header, AXI4 slave/master (D5), enumeration, root error collection |
| DL/flit | Selective Nak, multiple VCs with Shared FC, Flit Logging ext cap (FEC/CRC counters), Flit Performance Measurement, Flit error injection, DL feature exchange rules for flit mode |
| PL | Compliance and modified compliance patterns incl. 64 GT/s, Loopback (incl. flit mode), EQ bypass to highest rate, No Equalization Needed, precoding at 32 GT/s, SRIS SKP intervals, Lane Margining (32 and 64 GT/s), L1 PM substates, Retimer support (Pseudo-port rules), Alternate Protocol negotiation |
| Security | IDE (Integrity and Data Encryption), DOE, CMA/SPDM |
| PHY | PIPE 6.x adapter (SerDes architecture, wide per-lane data), gray coding/precoding in PIPE if the PHY does not do it |
| Verification | VIP hookup (needs VIP flit/64 GT/s/L0p), spec-vector tests for FEC/CRC/1b/1b scrambling, coverage |
| Synthesis | D8: timing closure of FEC decode and wide CRC at the target clock |

### 5.4 Interfaces to add

| Interface | Layer | Priority |
| --- | --- | --- |
| **Flit stream** DL/flit ↔ PL: `fl_tx_valid/data[FLIT_DW-1:0]/flit_start/flit_end/ready`, RX the same plus `fl_rx_fec_corrected`, `fl_rx_crc_err`, `fl_rx_uncorr` | Internal | P1 |
| **DLP sideband** flit core ↔ DL: Ack/Nak flit seq, DLLP payload slot request/grant | Internal | P1 |
| **Wide TL ↔ DL / flit**: `DATA_W` 256/512 with `keep`; later straddling (`sop[]/eop[]` per slot) | Internal | P1 (width), P2 (straddling) |
| **Lane interface v2**: `rate` 64 GT/s, `SYMS_PER_CLK` bytes per lane, precode enable, `flit_mode_active` | PL ↔ PHY | P1 |
| **L0p control/status**: `l0p_en`, `l0p_req_width`, `l0p_priority`, `l0p_active_width`, `l0p_busy`, `l0p_nak` | App/regs ↔ PL | P1 |
| **Flit/FEC status**: corrected / uncorrectable counters, flit replay count | PL/flit → regs | P1 (counters), P2 (Flit Logging cap) |
| AXI4 slave + master (RC, EP DMA) | App | P2 |
| AXI4-Stream TLP interface (straddled) for user logic | App | P2 |
| APB / AXI4-Lite local register (DBI) port | App | P2 |
| MSI-X / INTx, PM (D-state, PME, wake), AER report interfaces | App | P2 |
| `perst_n`, `clkreq_n`, `wake_n` sidebands | Top | P2 |
| PIPE 6.x adapter | PL ↔ PHY | P2 |

---

## 6. Risks and open questions

1. **VIP support.** The VIP is named "Gen-6" but the notes show its PL has no K/D, sync header or scrambling yet. Flit mode, 64 GT/s and L0p in the VIP are unconfirmed. Plan to verify Gen6 RTL-vs-RTL first.
2. **Datapath rework (G2) touches every PL file.** It should land before any flit work, and the 15 existing tests must stay green.
3. **FEC/CRC golden vectors.** The spec gives the generator matrices; a small Python reference model (like `scripts/gen_crc_vectors.py`) is needed for G5.
4. **Clocking.** One symbol per lane per clock does not scale to 64 GT/s; `SYMS_PER_CLK` should be decided before G2.
5. **Approval flow.** The project's rules need user approval for every step and sub-step. This plan is a proposal; nothing has been changed in the repository.
6. **Flit retry corner (found in G8) — resolved by Base Spec 6.1.** Under the 6.0 text, a Nak scheduled when the partner had nothing left to replay was cleared only by the next Explicit Payload Flit, so an idle Link could stay in the Sequence Number Handshake. Spec 6.1 (4.2.3.4.2.1.5) adds the rule that, with a Standard Nak scheduled, an Explicit NOP Flit carrying NEXT_EXPECTED_RX_FLIT_SEQ_NUM - 1 clears NAK_SCHEDULED. 6.1 also discards every flit until a non-IDLE Explicit flit arrives, applies Flit Discard 2 in every phase, and waives the three-Nak minimum once NAK_SCHEDULED is cleared (4.2.3.4.2.1.3). `pcie_fl_retry` follows 6.1 since the G8 follow-up commit; `tb_pcie_fl_retry` no longer sends tail TLPs, so it checks that the handshake completes on an idle Link. The other flit-mode blocks were rechecked against 6.1 in the "6.1 recheck" step (§7).
7. **Icarus for iteration.** The earlier project notes say "no Icarus runs". On `gen6/flit-dev` Icarus was used locally for quick iteration only (nothing in `sim/` depends on it); every "PASSED" in §7 still needs the VCS run (`csh sim/run_tl_dl_tests.csh`).
8. **Flit_Marker (not implemented).** Nullified / Poisoned TLP Flit_Markers and PTM are not implemented. The RX rejects a Flit_Marker with the Reserved Flit_Status (6.1 makes that flit invalid) but passes nullified TLPs up. Needed before error-injection features (TLP nullify) and PTM.
9. **Shared credit corner cases (G9 limit).** A partner that advertises [Merged] Shared Completion credits, or [Zero] Shared credits with Dedicated credits instead (Table 3-3 rows 9 and 11, only when its Extended VC Count is not 0), blocks that TLP type: this port never uses Dedicated credits (no Flit Mode Local TLP Prefix). `fc_merged` flags the first case.
10. **Header converter limits (G10).** A received UIO or Reserved Non-Posted request is discarded without the Unsupported Request Completion the spec asks for (2.2.1.2), so its requester times out; a native Flit Mode TL (Priority 2) removes this. TPH (OHC-B), ECRC (TS), Segments (DSV) are not carried; received Completions lose Tag[13:10] (the EP drops Completions anyway).
11. **PL Flit Mode limits (G11).** Common Clock intervals only (the SRIS rows of Table 4-21 and the SRIS 8b/10b SKP interval are not supported). The RX accepts an ordered set at any flit boundary and does not check the Table 4-21 slot spacing. IDLE Flits are recognized as 256 zero bytes before FEC, so a corrupted IDLE Flit breaks the consecutive count until two clean ones arrive. Control SKP margining fields and retimer parity bits are not used. Recovery entry from a 128b/130b stream waits for the next slot (up to 374 flits at x16), as 4.2.3.4.5 requires. The 8-byte chunk ordered set matching of 4.2.3.2 belongs to 64.0 GT/s (G12).
12. **64.0 GT/s limits (G12).** No precoding (Tx/Rx precoding request of 4.2.3.1.4 is not negotiated; Gray coding is always on). Block alignment works on byte boundaries (the lane interface carries bytes; a bit slip is the PHY's). Only the Margin PHY Payload type is sent, without margining; a 2 / 2 tie of the Port Parity copies takes copy 0. No TS0, no DC Balance symbols, no Modified TS1/TS2 (G13 adds the 64.0 GT/s training path). The 4.2.3.2 checks across lanes (SKP of unequal length, mixed SKP / EIOS for L0p) are not done: each lane classifies on its own and `pcie_pl_rx` checks that block starts and kinds agree. TS1/TS2 Symbols 1 and 2 carry the Link and Lane numbers in every state (the Recovery use as EQ bytes is G13). *G13 update:* TS0 and the Recovery forms of TS1/TS2 Symbols 1-4 now exist; DC Balance symbols and Modified TS1/TS2 still do not.
13. **64.0 GT/s LTSSM limits (G13).** 64.0 GT/s only after 8.0 / 16.0 / 32.0 GT/s were equalized in turn (no equalization bypass to the highest rate, no "no equalization needed" negotiation). Link / Lane numbers are not compared at 64.0 GT/s (assumed to match), so a Link renumbering at 64.0 GT/s is not detected; Configuration (width change) at 64.0 GT/s is not done. Request Equalization in 1b/1b TS2 (Equalization Byte 0) and Loopback EQ are not done. Presets use the P0-P10 numbering and Table 8-1 ratios at 64.0 GT/s too (the 64.0 GT/s preset table is the PHY's). Retimer Equalization Extend is sent as 0 and ignored when received; TS0 has no Reject bit, so an Upstream Port cannot reject the Phase 0 preset at 64.0 GT/s. Equalization timeouts at 64.0 GT/s use a 7-bit ms counter (64 ms fits). The 4-EIEOS EIEOSQ is sent on entry to Recovery.RcvrLock from Recovery.Speed / L1 without the "until exit Electrical Idle or two TS1" stop. Precoding is not negotiated (open question 12).
14. **Gen6 register limits (G15).** Device Capabilities 3 advertises no 14-Bit Tag Completer, although 6.1 7.7.9.2 says it MUST@FLIT be Set: the TL header converter carries only 10-bit Tags to the EP core (Tag[13:10] queue, open question 10), so a native Flit Mode TL is needed first. No L0p (G14 deferred): L0p Supported = 0; Device Control 3 L0p Enable / Target Link Width are stored (RW, defaults 1b / 111b) but drive nothing. On this Upstream Port, DL_Down resets the non-sticky registers (2.9.1), so Flit Mode Disable (RW, not sticky) is already back to 0 when a new training from Detect reaches Configuration: on this Endpoint it has no lasting effect. The bit is mandatory only for Downstream Ports, where DL_Down does not reset it; an RC / DSP config space (Priority 2) gets the real use. Target Link Speed and the 64.0 GT/s Status bits are not sticky here (spec RWS / ROS): Target Link Speed resets with the TL and the Status bits follow the LTSSM's `eq_status[15:12]`, which clears on the LTSSM's reset. The 64.0 GT/s Lane Equalization Control entries are one HwInit value for every Lane (`EQ64_LANE_CTL`); the Upstream Port field is not captured from the received EQ TS2. Link Equalization Request 64.0 GT/s, precoding and No Equalization Needed Received always read 0. Segment Captured and Remote L0p Supported read 0. The RALF holds more blocks (MSI-X, AER ... VSEC) than the RTL, so a full RAL reset / access sequence against the RTL would fail on them; `ral/tests/pcie_ral_rtl_gen6_test.sv` covers the Gen6 registers only.
15. **Full-stack top limits (G16).** `pcie_top` is an Endpoint only: the Root Port in `tb_pcie_top` is a bare `pcie_link` driven by a requester model (no RC / Downstream Port config space, so the RC side's Link Control, Retrain Link and Flit Mode Disable are TB inputs). Both DLs are instantiated side by side (D27): about twice the DL area, only one active. One DW per clock between TL and DL (D13), VC0 only, no L0p (G14 deferred), so the planned "L0p resizing under traffic" of G16 is not tested. The LTSSM's timers count `MS_CYC` at 2.5 GT/s and scale with the rate (one Symbol per Lane per clock); a design with one fixed clock at every rate would need the timer base from a free-running reference instead. MSI, I/O BAR and the 64-bit BAR are not exercised through the full stack (covered by the TL tests). The test checks Completions and memory contents through the Link, not lane-level framing (that stays in `tb_pcie_pl_flit` / `tb_pcie_pl_top`).

---

## 7. Gen6 work log (branch `gen6/flit-dev`, to be pushed to origin for the VCS runs; not merged)

Decisions taken when the work started (recorded in `doc/architecture.md` §12):

| # | Decision |
| --- | --- |
| D11 | Flit Mode is a run-time mode. `FLIT_SUPPORT` parameter (capability) + `flit_mode_active` from the LTSSM. The non-flit path stays for Gen1-5 partners |
| D12 | Flit logic in new `pcie_fl_*` blocks between DL and PL |
| D13 | G2 keeps one symbol per lane per clock. The DL side stays 32 bits; the PL TX reads up to `NUM_LANES/4` packet-buffer beats per clock, the PL RX beat FIFO absorbs link bursts. `SYMS_PER_CLK` > 1 is deferred to the PIPE / synthesis milestone (D3, D8) |
| D14 | MVP flit TLPs through a TL header converter |
| D15 | 64 GT/s: logical 1b/1b only; gray coding / precoding optional at the lane interface; PAM4 in the PHY |
| D16 | Lane interface: `rate` gains 64 GT/s (3'd5) |
| D17 | Verification RTL-vs-RTL (VIP has no Gen6) |
| D18 | Local branch `gen6/flit-dev`, one commit per step, no merge, no push |

| Step | Status | Commit | Notes |
| --- | --- | --- | --- |
| G0 | done | (this commit) | plan moved into the repo, decisions recorded |
| G1 | done | (this commit) | `pcie_defines.vh`: `PCIE_RATE_64G` (3'd5), Data Rate Identifier bits (Flit Mode Supported, 64 GT/s speeds `1 0111b`, legal only after Flit Mode is negotiated), flit layout offsets, Flit Usage codes. `pcie_param_check`: `FLIT_SUPPORT` 0/1, with 1 only x1/x2/x4/x8/x16. Checked by elaboration (FS=1 x16 ok, FS=1 x12 error, FS=2 error) |
| G5 | done | (this commit) | `pcie_fl_crc`, `pcie_fl_fec_enc`, `pcie_fl_fec_dec`, generated `pcie_fl_tab.vh`, Python model `scripts/gen_flit_vectors.py`. Model CRC = spec Appendix K matrix (all 1936 columns). `tb_pcie_fl_crc_fec` PASSED (Icarus, local); VCS run pending |
| G6 | done | (this commit) | `pcie_fl_tx` (assembler, slack-based flit close, NOP fill, 8 TLPs/half, DLP, CRC+FEC, replay substitution), `pcie_fl_tlp.vh` generated from Table 2-5. `tb_pcie_fl_tx` PASSED at x1/x4/x8/x16 (Icarus, local); VCS run pending. Interfaces in architecture §12.4 |
| G7 | done | (this commit) | `pcie_fl_rx` (collect, FEC + CRC + DLP decode, report, deliver hook, TLP walk into a flit FIFO, 1 DW/clock reader). `tb_pcie_fl_rx` PASSED at x1/x4/x8/x16 with single-byte (corrected) and double-byte (detected) errors (Icarus, local); VCS run pending |
| G2 | done | (this commit) | PL TX / RX for x8 and x16 (word of NUM_LANES symbols, Lane 4N STP/SDP, one STP + one SDP per Symbol Time, PAD / IDL rules, own TX packet buffer, 512-deep RX beat FIFO). tb_pcie_pl_tx / rx / ltssm / top PASSED at x1/x4/x8/x16 (Icarus, local); VCS run pending. Committed after G5-G7 because the long LTSSM run finished later |
| G4 | done | (this commit) | LTSSM: Flit Mode Supported (Symbol 4 bit 0) from `FLIT_SUPPORT` / `flit_dis`, `flit_mode_active` decided in Configuration (LinkUp = 0), 1 0111b encode / decode (not advertised until G13). tb_pcie_pl_ltssm PASSED with the four negotiation cases, tb_pcie_pl_top PASSED (Icarus, local); VCS run pending |
| G8 | done | (this commit) | `pcie_fl_retry` (phases, explicit / implicit sequence numbers, TX Retry Buffer, Ack / Nak / Discard, Nak withdrawal, Standard Replay on Nak or timeout, Nak Ignore Window, rollover), `nop_force` in `pcie_fl_tx`. `tb_pcie_fl_retry` PASSED at x2/x4/x16 (84 / 64 / 88 uncorrectable flits, link drops, blackout); tb_pcie_fl_tx / rx re-run PASSED (Icarus, local); VCS run pending. Standard Nak only. Open question 6 (§6) |
| G8 (6.1) | done | (this commit) | Flit retry rules updated to Base Spec 6.1 (4.2.3.4.2.1.3 / .5): NOP-clears-Nak rule, IDLE-phase discard until a non-IDLE Explicit flit, Flit Discard 2 in every phase, no three-Nak minimum once NAK_SCHEDULED is cleared. Open question 6 resolved. `tb_pcie_fl_retry` without tail TLPs (handshake completes on an idle Link) PASSED at x2/x4/x16 (Icarus, local); VCS run pending |
| 6.1 recheck | done | (this commit) | Built flit blocks rechecked against Base Spec 6.1 (review of CRC/FEC tables, flit layout, Table 2-5, LTSSM negotiation: consistent). Fixed: `common_rate` now treats 1 0111b (64.0 GT/s) as including 16.0 / 32.0 GT/s (a 64 GT/s partner turned a 16 GT/s speed change into 8 GT/s); L0s ignored in Flit Mode (4.2.6.6); N_FTS sent as 0 in Flit Mode (Table 4-25); flit RX rejects a Flit_Marker with Reserved Flit_Status. Citations moved to 6.1 numbering. tb_pcie_pl_ltssm (x8 Flit Mode: L0s ignored, N_FTS 0), tb_pcie_pl_top, tb_pcie_fl_rx, tb_pcie_fl_tx PASSED (Icarus, local); the 64 GT/s `common_rate` path needs a 64 GT/s partner (G13) to be exercised |
| G9 | done (x16 fixed in "G9 fix") | (this commit) | Flit Mode DL: `pcie_fl_dl` (DLCMSM + FC + DLLP decode with `flit_mode` around flit TX / RX / retry, DLP arbiter, RX credit check), `pcie_dl_fc` / `pcie_dl_dllp` Flit Mode rules (six InitFCs, Dedicated [Zero] + Shared, [Infinite.3] / [Zero] / [Merged], Optimized_Update_FC, NOP2, Link Management), `fm_fc_type` from Table 2-5. Results (Icarus, local): tb_pcie_fl_dl **x4 PASSED**; **x16 FAILED**: Receiver Overflow on side A about 2 us after traffic starts (NP header: CREDITS_RECEIVED already 6 = allocated while the partner's gate had consumed 6 including this TLP, so the RX credit check in `pcie_fl_dl` counted one NP TLP twice, or a non-header DW as a header); the dropped TLP then gives TLP mismatches and the run hangs. **x2 not run.** Non-flit regressions with `flit_mode` = 0: tb_pcie_dl_dllp, tb_pcie_dl_fc, tb_pcie_dl_tx, tb_pcie_dl_top, tb_pcie_pl_top PASSED. Next: debug x16 on VCS (trace `rx_cr_valid`, `sop`, `cr_done`, `xfer` in `pcie_fl_dl` against the TLP starts seen by the sink) |
| VCS run 1 | done | (this commit) | First VCS (Q-2020.03) regression on the server, 2026-12-21, all 20 tests. 18 PASSED as committed. tb_pcie_fl_retry and tb_pcie_fl_dl did not compile: VCS rejects a task declared inside a `generate for` loop (Error-[FTIFL]); Icarus accepted it. Fixed by inlining each side's sender into its `initial` loop (same stimulus, same per-side regs). After the fix: tb_pcie_fl_retry **PASSED**; tb_pcie_fl_dl x2 and x4 pass, **x16 FAILED** with the same Receiver Overflow as on Icarus (G9 still open). From here on, development happens in the server clone (`~/Desktop/pcie-gen5-rtl`) |
| G9 fix | done | (this commit) | Cause of the x16 Receiver Overflow: in `pcie_dl_cmsm`, `dl_up = st_active \|\| (st_init && fc_init2)` dropped to 0 for one clock between FC_INIT2 and DL_Active (`fc_init2` falls when `fc_done` rises, one clock before the DLCMSM enters DL_Active). The TL gate clears its CREDITS_CONSUMED on `!dl_up`, so a TLP granted in FC_INIT2 (DL_Up is legal there) and sent later was no longer counted: the gate ran one NP header ahead of the partner's allocation and the sixth NP TLP after it overflowed. Present since the Gen5 DLCMSM (also in `pcie_dl_top`); the x16 run was the first to have a grant in FC_INIT2. Fix: `dl_up` also holds with `fc_done` in DL_Init. `tb_pcie_dl_cmsm` now drives `fc_init2` / `fc_done` as `pcie_dl_fc` does and checks that `dl_up` does not drop (fails on the old RTL, passes on the new). VCS Q-2020.03, all 20 tests **PASSED**; tb_pcie_fl_dl passes at x2, x4 and x16 |
| G10 | done | (this commit) | `pcie_tl_flit_hdr`: Non-Flit <-> Flit Mode TLP headers between `pcie_tl_ep` and `pcie_fl_dl` (D22). Translated: MRd (00h <-> 03h), MRdLk, MWr, IO, Cfg 0/1, Cpl / CplD / CplLk / CplDLk, AtomicOps, DMWr, Msg / MsgD. OHC-A1 / A2 / A3 / A5 per 2.2.5.2 and 2.2.9.2; OHC-B / C / E and trailers stripped on RX; Tag[13:10] queue; untranslatable RX TLPs discarded with credit release. VCS: tb_pcie_tl_flit_hdr **PASSED** (golden vectors both directions, 3000 random round trips, discards / releases, Tag queue, pass-through, `pcie_tl_ep` in Flit Mode). Limits (open question 10): no UR Completion for received UIO / Reserved Non-Posted requests, no TPH / ECRC / Segments, Tag[13:10] of received Completions lost |
| G11 | done | fbe680f | PL Data Stream in Flit Mode at 8b/10b and 128b/130b (D23): `pcie_pl_tx` loads flit words (`fo_*`) into its word stage (byte i on Lane i mod N), ordered sets only at flit boundaries (8b/10b: due SKP / requested set; 128b/130b: slot every Table 4-21 flits with SKP Standard / Control, EIOS, or EIEOS + SKP), PL IDLE Flit when no flit waits; `pcie_pl_rx` rebuilds flit words (`fi_*`), stream start after SDS + Control SKP, ordered set blocks only between flits, Control SKP parity rules at 8.0 GT/s too; `pcie_pl_ltssm` Configuration.Idle / Recovery.Idle in Flit Mode (SDS then Control SKP at every 128b/130b rate, 2 IDLE Flits received / 4 sent); `pcie_pl_top` flit ports, `pl_phy_idle`, `pl_flush` after the TX stream ends; `pcie_fl_dl` no longer flushes its RX on `pl_flush`. Bugs found by the new test: SDS skipped at 8.0 GT/s (`sds_ph` start), `pl_flush` cutting the TX flit in flight, the flit RX flush cutting a flit the partner (still in L0) was sending, which then misnumbered the next implicit-sequence flit (x1 retrain at 32.0 GT/s). Test config: the flit RX FIFO must hold as many flits as the header credits advertised (D13). VCS Q-2020.03: tb_pcie_pl_flit **PASSED** at x1 / x2 / x4 / x8 / x16 (330 TLPs each way through 2.5 -> 5.0 -> 8.0 -> 16.0 -> 32.0 GT/s and a retrain at 32.0 GT/s; no PL IDLE Flit fill in L0, no framing error; 8b/10b flit runs and 128b/130b slot intervals checked on the lanes); all 22 tests **PASSED** (tb_pcie_pl_ltssm x8 now runs every LTSSM phase on PL-made IDLE Flits). Limits: open question 11 |
| G12 | done | b848114 | 64.0 GT/s, 1b/1b (D24). `pcie_pl_os_tx`: 1b/1b TS1/TS2 (Table 4-28, two halves with byte parity), EIOS 0Fh/F0h, EIEOS 8 x 00h / 8 x FFh, SDS sequence of two blocks, 40-byte Control SKP with Port / Retimer parity x 4. `pcie_pl_scr128b`: 1b/1b TS / SKP rules, Gray coding (TX after the parity, RX before descrambling). `pcie_pl_tx`: slots every 2 x Table 4-21 flits, Control SKP only. New `pcie_pl_rx1b` per lane: EIEOS block alignment and realign, 5-of-8-byte rules for EIEOS / EIOS / SKP (24 to 56 bytes, majority parity), SDS sequence (4 good sets, 2 even), slot schedule in the stream with framing error; it gives `pcie_pl_rx` 128b/130b-style blocks. `pcie_pl_os_rx`: 1b/1b TS good if either half is good. Bugs found by the new test: the TX scrambler advanced the LFSR over the 1b/1b SKP (its first byte is F0h, not AAh / 99h); the RX window only moved on new bytes, so the last block before the lanes went quiet (e.g. an EIOS) was held back. VCS Q-2020.03: tb_pcie_pl_1b **PASSED** at x1 / x4 / x16 (100 flits each, all checks of steps A to G); all 23 tests **PASSED** (tb_pcie_pl_tx needed its receiver scr128b instance updated for the new `pam4` / `out_gray` ports and `RX(1)`). Limits: open question 12 |
| G13 | done | a6923a0 | Speed change and equalization to 64.0 GT/s (D25). `pcie_pl_ltssm`: 1 0111b advertised in Recovery once 32.0 GT/s is equalized and Flit Mode is on; 128b/130b EQ TS2 at 32.0 GT/s carry the 64.0 GT/s Upstream Port preset (`eq_ctl_64g`); Recovery.Equalization at 64.0 GT/s with TS0 / TS1 per Table 4-51 (DSP Phase 1 EC 00b until two TS0 came, DSP Phase 2 TS0 until two TS0 EC 10b, USP Phase 3 TS0 until two TS1 EC 11b, 24 TS0 EC 00b when Phases 2 / 3 are skipped), 64 / 48 ms timeouts, settings kept for 64.0 GT/s, `eq_status[15:12]`; new counters for TS0, TS0 EC 10b, TS1 EC 11b; Link / Lane numbers assumed to match at 64.0 GT/s; EIEOSQ of 4 EIEOS on entry to Recovery.RcvrLock from Recovery.Speed / L1; 8 IDLE Flits sent before L0 (4.2.7.4.5); `tx_ts1b_form` tells the TX what 1b/1b TS1/TS2 Symbols 1-4 carry (Table 4-28: Link / Lane numbers, Link + EQ Bytes 1-3 in Recovery.RcvrCfg, EQ Bytes 0-3 in Recovery.RcvrLock / Equalization). `pcie_pl_os_tx`: TS0 (Table 4-29, information in bits 7 / 5 / 3 / 1) and the TS1/TS2 forms; `pcie_pl_scr128b`: TS0 half scrambling (even bit = odd bit after scrambling, no Gray code); `pcie_pl_os_rx`: TS0 (parity on the odd bits) and 1b/1b EQ bytes reported in the 128b/130b TS1 layout, so the LTSSM equalization logic is shared; `pcie_pl_rx1b`: 33h is a TS identifier. Tests: `tb_pcie_pl_1b` step H (Recovery-form TS1 and TS0 Phase 1 / 2 / 3 layouts, fields checked, TS0 with a broken first half); `tb_pcie_pl_flit` trains 2.5 to 64.0 GT/s at x1 / x2 / x4 / x8 / x16 with equalization at every 128b/130b and 1b/1b rate, retrains at 64.0 GT/s, checks 2 x Table 4-21 slot runs, `eq_status` = FFFFh, 1 0111b received, TS0 and TS1 EC 1xb seen at 64.0 GT/s. VCS Q-2020.03: tb_pcie_pl_1b **PASSED** (x1 / x4 / x16, TS0 15 each); tb_pcie_pl_flit **PASSED** (all widths L0 at 64.0 GT/s, 390 TLPs each way, 0 errors; at 64.0 GT/s the DSP received 125-136 TS0 and the USP 20-22; x16 B side had 2 replay timeouts, which are recovered by design and not errors); all 23 tests **PASSED**. Limits: open question 13 |
| G15 | done | d1dc826 | Gen6 configuration registers (D26), spec 6.1 ch. 7. `pcie_tl_ep_cfg`: parameter `FLIT_SUPPORTED` (default 1) -> PCI Express Capabilities Flit Mode Supported; `MAX_LINK_SPEED` default 6 (64.0 GT/s) in cfg / core / `pcie_tl_ep` -> Link Capabilities 6, Supported Link Speeds Vector 7Eh, Target Link Speed 6; Link Control bit 13 Flit Mode Disable (write mask 21CBh) -> output `flit_mode_dis`; Link Control 2 -> output `target_link_speed`; Link Status 2 bit 10 Flit Mode Status from input `flit_mode_status`; Null extended capability at 0x100 -> Physical Layer 64.0 GT/s at 0x2A0 (Status [3:0] from input `eq_status_64g`, Lane EQ Control = `EQ64_LANE_CTL`, default FFh) -> Device 3 at 0x2C0 (Capabilities 3 = 0, Control 3 L0p Enable / Target Link Width RW 1b / 111b, Status 3 Initial Link Width captured once, kept through DL_Down); elaboration errors for `MAX_LINK_SPEED` outside 1-6 and 64.0 GT/s without Flit Mode. `pcie_tl_ep` passes `FLIT_SUPPORTED` to `pcie_param_check`. RALF: Gen6 fields in `pcie_exp_cap`, new blocks `pcie_pl64_cap` / `pcie_dev3_cap` at 0x2A0 / 0x2C0 in both systems, VSEC next 0x2A0, header comment (6.1, RTL scope). Tests: new `tb_pcie_tl_ep_cfg` (3 instances, 10 check groups) in `sim/run_tl_dl_tests.csh`; new `ral/tests/pcie_ral_rtl_gen6_test.sv` (RAL model vs RTL through a register-port frontdoor, 17 registers, 60 checks); smoke test extended list. Both new tests fail on mutations (Link Control mask, 64.0 GT/s Status bit, Device Control 3 reset). Found: the G13 commit had overwritten `rtl/README.md` with `ral/README.md`; restored from b848114 with the G13 and G15 rows. VCS Q-2020.03: all 24 tests **PASSED**; RAL (ralgen + UVM 1.2): `run_ral_smoke.sh` PASS (EP 151 / RC 150 registers, both extended lists end 0x260 -> 0x2A0 -> 0x2C0), `run_ral_cfg_test.sh` PASS (151 registers, 0 UVM errors), `run_ral_rtl_gen6_test.sh` PASS. Limits: open question 14 |
| G16 | done | (this commit) | Full-stack top (D27). New `pcie_link`: `pcie_tl_flit_hdr` + `pcie_dl_top` + `pcie_fl_dl` + `pcie_pl_top` for one Port, `flit_mode_active` selects the DL (LinkUp, PL data path, TLPs, credit releases, `dl_up` / `fc_lim_*`), `dl_retrain` from both DLs, `rate64` from the PL rate. New `pcie_top` (Endpoint): `pcie_tl_ep` on `pcie_link`, sidebands Flit Mode Disable -> `flit_dis`, Target Link Speed -> `target_rate` (n-1), rate + 1 -> Current Link Speed, `link_width`, Flit Mode Status, 64.0 GT/s Status; `MAX_RATE` = `MAX_LINK_SPEED` - 1, `FLIT_SUPPORT` = `FLIT_SUPPORTED`. Bug found by the new test and fixed in `pcie_pl_ltssm`: Polling.Configuration checked the live count of eight consecutive TS2 when its 16th TS2 went out; a partner entering late (here the Endpoint leaving Hot Reset after the 2 ms of the 64.0 GT/s clock) sends exactly 16 TS2, so the count dropped first and both ports cycled through Polling / Configuration / Detect. "Eight TS2 received" now stays set (`pc8_got`, 4.2.6.3.2). New `tb_pcie_top`: Root Port `pcie_link` + requester (CfgRd / CfgWr, MWr / MRd to BAR0 with a shadow) back to back with `pcie_top`; x4 Flit Mode: enumeration, Gen6 register reads (Flit Mode Supported / Status, Link Capabilities / Status at every rate, 64.0 GT/s Status 0 then Fh, Device Control 3, Device Status 3), traffic through 2.5 -> 5.0 -> 8.0 -> 16.0 -> 32.0 -> 64.0 GT/s, retrain at 64.0 GT/s, Flit Mode Disable at the Root Port + Hot Reset (Non-Flit on the same instances, BAR0 / Memory Space reset, Status 3 kept, 8.0 GT/s), Hot Reset back to Flit Mode (5.0 GT/s); x2 Non-Flit fallback (Endpoint `FLIT_SUPPORTED` 0, 32.0 GT/s; a 64.0 GT/s request ends at 32.0 GT/s); `+trace` prints LTSSM / DL states. Mutations (Current Link Speed without +1, 64.0 GT/s Status from `eq_status[11:8]`, Flit Mode Status tied to 1) each fail the test. VCS Q-2020.03: tb_pcie_top **PASSED** (x4: 422 MWr, 314 MRd all completed and matched, 29 config requests; x2: 238 MWr, 194 MRd, 13 config requests; no replay timeout; 2 PL framing errors counted during the Hot Resets), no compile warnings; all 25 tests **PASSED**. L0p resizing not tested (G14 deferred). Limits: open question 15 |
