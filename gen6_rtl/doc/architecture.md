# PCIe Gen5 RTL: Architecture Specification

Status: **DRAFT for review.** Nothing in this document is final until it is approved.
Decided so far (2026-12-15): D1, D2, D3, D4, D6, D8, D9, D10. See §11. Still open: D5, D7.
Gen6 decisions D11 to D18 (2026-12-20): see §12.
Items marked **[D#]** are open decisions. Each one has a recommendation, and none of them
is acted on without sign-off. Section numbers (for example §3.4) refer to the PCI Express
Base Specification Revision 5.0 v1.0.

---

## 1. Scope and goals

| Goal | Meaning for the RTL |
| --- | --- |
| Gen5 | 32.0 GT/s, 128b/130b, link widths up to x16 |
| Backward compatible | Trains and runs at 2.5, 5.0, 8.0, 16.0 and 32.0 GT/s. 8b/10b at Gen1/2, 128b/130b at Gen3 to 5 |
| Spec compliant | Every rule this RTL implements is traced to a spec section in the file header or an inline comment, the same way the current TL does it |
| Full stack | Transaction Layer (TL), Data Link Layer (DL) and Physical Layer (PL, logical sub-block / MAC) |
| Dual role | One RTL that works as an **Endpoint (EP)** or a **Root Port (RC)**, chosen by a parameter |
| RAL-ready | Every software-visible register is described once, in a machine-readable register map, so a UVM RAL model can be generated from it later |
| Synthesizable Verilog | Verilog-2001, the same style as the existing TL (§2) |
| Simulator | Synopsys VCS |

Out of scope for now: Gen6 flit mode (the `FLIT_MODE` parameter is reserved, §1.1), PIPE and the electrical sub-block / SerDes. The PL ends at a simple lane interface (§4.3), and a PIPE or SerDes adapter can be added later without changing the PL logic,
Gen6 (PAM4, FLIT mode), SR-IOV, multi-function devices, and switches.

### 1.1 Flit mode and the global parameters

The RTL mirrors the VIP's mode switch `siv_pcie_cfg::siv_pcie_flit_mode` with a Verilog parameter, and the
testbench sets both from the same value. `rtl/pcie_defines.vh` defines:

```verilog
`define PCIE_NON_FLIT_MODE 0   // same value as `SIV_PCIE_NON_FLIT_MODE in the VIP
`define PCIE_FLIT_MODE     1   // same value as `SIV_PCIE_FLIT_MODE in the VIP
```

| Parameter | Non-flit (`FLIT_MODE = 0`, built now, Gen1 to 5) | Flit (`FLIT_MODE = 1`, reserved for Gen6) |
| --- | --- | --- |
| `DATA_W` | 32 to 512, one TLP per beat, no straddling. Default 32 (x1) | 256 or 512 (a flit is 2048 bits) |
| `NUM_LANES` | 1, 2, 4, 8, 12, 16, 32 | 1, 2, 4, 8, 16 (no x12, no x32) |

Any other value, and `FLIT_MODE = 1` itself until Gen6 is built, stops elaboration with an error.

### 1.2 Usage scenarios

```
 Scenario A: verification against the VIP
   VIP (RC) ── link ── [this RTL, PORT_TYPE = EP] ── BAR memory / app

 Scenario B: SoC
   CPU / bus master ── AXI ── [this RTL, PORT_TYPE = RC] ── link ── VIP or device (EP)
```

In both scenarios the VIP holds a RAL model and programs this RTL's registers:
- with config requests (config space, both roles), and
- with memory requests to a BAR (the port's own control/status block, §8).

---

## 2. Coding conventions (taken from the existing TL)

DL and PL follow these rules so that all three layers read the same way.

- **Files:** one module per file, named `pcie_<layer>_<block>.v`, for example `pcie_dl_replay.v` or `pcie_pl_ltssm.v`.
- **File header:** a banner comment giving the module name, a short description, an ASCII block diagram where it helps, a "What it does" list, the spec sections it implements, and a "Simplifications / limits" list.
- `` `default_nettype none `` at the top of each file, and `` `default_nettype wire `` at the end.
- **Clock and reset:** `clk`, with a synchronous active-high `rst`. All sequential logic is in `always @(posedge clk)`, with `if (rst) ... else ...`.
- **State machines:** `localparam` encodings with a short prefix (the TL uses `R_HDR` and `T_IDLE`). The next state is registered in a `case`.
- **Streams:** `valid / data / last / ready` handshakes, where a word moves when `valid && ready`.
- **Parameters:** `parameter [N:0]` or `parameter integer` in UPPER_CASE, with a comment on the default.
- **Helpers:** Verilog-2001 `function` blocks. No SystemVerilog constructs and no `initial` blocks in logic (RAM initial blocks are the only exception, as in `pcie_tl_ep_ram.v`).
- **Status:** single-cycle error pulses `err_*` and sticky flags such as `rx_overflow`, as the TL does now.
- **Byte order:** as in the TL. Header bytes are in spec order with byte 0 in `[31:24]`, and payload byte order is chosen by `PAYLOAD_LE`.

---

## 3. Top-level block diagram

```
                         pcie_top  (PORT_TYPE = EP | RC)
 ┌──────────────────────────────────────────────────────────────────────────────────┐
 │                                                                                  │
 │  app side                                                                        │
 │  EP: BAR RAMs / app port        ┌───────────── TL ─────────────┐                │
 │  RC: AXI slave + AXI master ◄──►│ pcie_tl_rx   pcie_tl_tx       │                │
 │                                 │ pcie_tl_cfg  (Type 0 / Type 1)│                │
 │  port regs (RAL, §8) ◄─────────►│ pcie_tl_cpl  pcie_tl_req      │                │
 │                                 │ pcie_tl_msg  pcie_tl_err(AER) │                │
 │                                 └──────▲───────────────┬────────┘                │
 │                         TLP stream     │ dl2tl         │ tl2dl   + fc credits    │
 │                                 ┌──────┴───── DL ──────▼────────┐                │
 │                                 │ pcie_dl_ctrl   (DLCMSM)        │                │
 │                                 │ pcie_dl_fc     (FC init/upd)   │                │
 │                                 │ pcie_dl_tx     (seq, LCRC)     │                │
 │                                 │ pcie_dl_replay (buffer, timer) │                │
 │                                 │ pcie_dl_rx     (LCRC, seq chk) │                │
 │                                 │ pcie_dl_dllp   (build/check)   │                │
 │                                 └──────▲───────────────┬────────┘                │
 │                    TLP+DLLP stream     │ pl2dl         │ dl2pl                   │
 │                                 ┌──────┴───── PL ──────▼────────┐                │
 │                                 │ pcie_pl_ltssm                  │                │
 │                                 │ pcie_pl_eq      (Gen3+ EQ)     │                │
 │                                 │ pcie_pl_tx  framing, OS gen    │                │
 │                                 │ pcie_pl_rx  deframe, OS det,   │                │
 │                                 │             deskew             │                │
 │                                 │ pcie_pl_scr8b / pcie_pl_scr128b│                │
 │                                 └──────▲───────────────┬────────┘                │
 └────────────────────────────────────────┼───────────────┼─────────────────────────┘
                                          │  lane interface (§4.3)
                                          ▼
                       VIP (via adapter), another pcie_top, or later a PIPE / SerDes adapter
```

---

## 4. Layer interfaces

All three follow the TL stream style. Data width is set by `DATA_W` **[D1]**.

### 4.1 TL ↔ DL (implemented in PR 4, names as in `rtl/pcie_tl_ep.v`)

| Signal | Dir (from TL) | Meaning |
| --- | --- | --- |
| `tl2dl_valid/data/last/ready` | out | TLP to send (header, data, optional ECRC), one DW per clock. The DL adds the sequence number and LCRC |
| `dl2tl_valid/data/last` | in | Received TLP after the LCRC and sequence checks. The DL drops bad TLPs, so the TL sees only good ones |
| `dl2tl_ready` | out | RX FIFO space; 0 while DL_Down. The DL need not honour it when the FIFO covers the advertised credits |
| `dl2tl_overflow` | out | Sticky: the RX FIFO overflowed |
| `fc_lim_ph/pd/nph/npd/cplh/cpld` | in | CREDIT_LIMIT per type in normal FC units (12-bit header, 16-bit data). The TL gates TX on these (§2.6.1.2) |
| `fc_inf[5:0]` | in | Type advertised as infinite: `{cpld, cplh, npd, nph, pd, ph}` |
| `fc_hdr_scale`, `fc_data_scale` | in | Scaled FC values; select [Field Size] (Table 2-45) |
| `fc_rel_valid/type/data` | out | One pulse per consumed RX TLP: 1 header credit plus `fc_rel_data` data credits of type `fc_rel_type` (0 P, 1 NP, 2 Cpl) |
| `dl_up` | in | DL_Up / DL_Down (§3.2). For an Upstream Port, DL_Down resets the TL (§2.9.1) |
| `tl2dl_keep` | out | Reserved for `DATA_W > 32` (not present while `DATA_W = 32`) |

### 4.2 DL ↔ PL

| Signal | Dir (from DL) | Meaning |
| --- | --- | --- |
| `dl2pl_valid/data/last/ready/keep` | out | TLP (with seq and LCRC) or DLLP (with CRC16) to frame |
| `dl2pl_is_dllp` | out | Selects TLP framing (STP) or DLLP framing (SDP) |
| `pl2dl_valid/data/last/keep/is_dllp` | in | Deframed packet |
| `pl2dl_err` | in | Framing or symbol error. The DL treats the packet as bad (for a TLP, a NAK is scheduled) |
| `pl_link_up` | in | LinkUp from the LTSSM (L0, or the Recovery to L0 path) |
| `pl_rate`, `pl_width` | in | Negotiated rate and width (also drive Link Status) |

### 4.3 PL ↔ link: lane interface (decided, D2/D3)

The PL ends at a direct lane interface instead of PIPE. A lane is one TX symbol stream and one RX
symbol stream, so an x1 link has one TX and one RX stream (as in the VIP's `siv_ltssm_intf`).
Symbols are carried **before** 8b/10b encoding, with a K flag, which is the same idea as PIPE's 8-bit
`TxData` and `TxDataK`. `NUM_LANES` is 1 to 16.

| Signal (per lane unless noted) | Dir (from PL) | Meaning |
| --- | --- | --- |
| `lane_tx_data[7:0]` | out | Symbol (8b/10b rates) or byte of a 128b/130b block |
| `lane_tx_datak` | out | 1 = K symbol (COM, SKP, STP, SDP, END and so on). Used at 2.5 and 5.0 GT/s |
| `lane_tx_sync_hdr[1:0]` | out | 128b/130b sync header (01b = data block, 10b = ordered set block). Valid with `block_start` |
| `lane_tx_block_start` | out | First byte of a 128b/130b block |
| `lane_tx_valid` | out | Byte is valid (for 128b/130b gaps) |
| `lane_tx_elec_idle` | out | Transmitter in electrical idle |
| `lane_rx_*` | in | The same set in the RX direction, plus `lane_rx_elec_idle` |
| `link_rate[2:0]` | out, per link | 0 = 2.5, 1 = 5.0, 2 = 8.0, 3 = 16.0, 4 = 32.0 GT/s |
| `rx_detected` | in, per link | Receiver detect result. Tied or strapped high for now (no PHY) |
| `ltssm_state[5:0]` | out, per link | Current LTSSM state, for debug and the VIP's `current_state` |

Scrambling happens in the PL before the lane interface. The parameter `SCRAMBLE_EN` (default 1) lets a
link partner without scrambling connect (Gen1/2 allow scrambling to be disabled through the TS
Training Control bit, §4.2.4.1).

PHY-only functions are stubbed behind parameters for now: receiver detect, equalization coefficient
evaluation (the EQ phases still run in the LTSSM and exchange presets in TS1/TS2), and analog
electrical idle detection.

**Later:** a `pcie_pl_pipe_if.v` adapter (PIPE) or a SerDes wrapper with 8b/10b encode and decode sits
outside this interface. Neither one needs a change inside the LTSSM, framing or scrambling.

---

## 5. Transaction Layer (step 2: extend the existing TL)

What the TL has now and what Gen5 dual-role needs:

| Area | Today | Needed |
| --- | --- | --- |
| Datapath | 32-bit, one DW per clock | Parameterised `DATA_W` **[D1]** |
| Role | EP only | `PORT_TYPE` param: EP (Device/Port Type 0000b) or Root Port (0100b) |
| Config header | Type 0 | Type 0 (EP) or Type 1 (RC: bus numbers, memory/IO/prefetch windows, bridge control, secondary status) (§7.5.1.2, §7.5.1.3) |
| PCIe capability | v2, EP fields | Adds Root Control, Root Capabilities and Root Status for RC (§7.5.3.12 to .14), plus Link Cap 2 and Link Ctl 2 with the supported-speeds vector Gen1 to 5 |
| Extended caps | none | AER (§7.8.4), Secondary PCIe (§7.7.3), Data Link Feature (§7.7.4), PL 16 GT/s (§7.7.5), PL 32 GT/s (§7.7.6), Lane Margining at Receiver (§7.7.7). The last four are needed for 16 and 32 GT/s |
| Requester | none (completer only) | Needed for RC (CPU MMIO and config requests) and for EP DMA and MSI. Includes tag management (8-bit, with 10-bit as an option), completion timeout, and completion matching and reassembly |
| Outstanding NP | 1 | Several, set by a parameter |
| Flow control | `fc_rel` only, no TX gating | Credit-gated TX (P, NP, Cpl × header and data) |
| ECRC | consumed, not checked | Check and generate, optional, controlled by AER |
| Messages | ignored | INTx, PME, ERR_COR/NONFATAL/FATAL, Set_Slot_Power, LTR and so on. The RC collects error and PME messages into Root Status and Root Error Status |
| Errors | pulses | AER logging (header log), error messages (EP), root error collection (RC) |
| App side | BAR RAMs (EP) | EP: keep the BAR RAM/app port. RC: AXI slave (CPU to link) and AXI master (link to system memory) **[D5]** |

The existing files are kept and extended. Renames (for example `pcie_tl_ep_core.v` to `pcie_tl_core.v`
once it handles both roles) are listed separately in **[D7]**.

---

## 6. Data Link Layer (step 3: new)

| Block | Function | Spec |
| --- | --- | --- |
| `pcie_dl_ctrl` | Data Link Control and Management State Machine: DL_Inactive, DL_Feature, DL_Init, DL_Active. Produces DL_Up and DL_Down | §3.2 |
| `pcie_dl_feature` (may be folded into ctrl) | Data Link Feature exchange (Scaled Flow Control bit), with results to the Data Link Feature ext cap | §3.3, §7.7.4 |
| `pcie_dl_fc` | FC init FC1/FC2 (InitFC1/InitFC2 DLLPs for P, NP, Cpl), UpdateFC scheduling and timers, credit limit tracking, Scaled FC (scale factors 1, 4 and 16) | §3.4, §3.4.2, §2.6.1 |
| `pcie_dl_tx` | Adds a 12-bit sequence number and 32-bit LCRC. Arbitrates between TLPs and DLLPs | §3.6.2 |
| `pcie_dl_replay` | Replay buffer (RAM, size set by a parameter), REPLAY_TIMER, REPLAY_NUM rollover (which triggers Recovery in the PL), purge on ACK | §3.6.2 |
| `pcie_dl_rx` | LCRC check, NEXT_RCV_SEQ, duplicate and nullified TLP handling, ACK/NAK scheduling, AckNak latency timer | §3.6.3 |
| `pcie_dl_dllp` | Builds and checks DLLPs (Ack, Nak, InitFC, UpdateFC, PM_*, Vendor, Data_Link_Feature) with CRC16 | §3.5 |
| `pcie_dl_crc32`, `pcie_dl_crc16` | Parallel CRC for `DATA_W` | §3.6.2.1, §3.5.2 |

Timer values (REPLAY_TIMER, AckNak latency) depend on rate, width and MPS. They come from the
spec tables, are set as parameters, and can be overridden through port registers.

---

## 7. Physical Layer, logical sub-block (step 4: new)

| Block | Function | Spec |
| --- | --- | --- |
| `pcie_pl_ltssm` | Detect, Polling, Configuration, L0, Recovery (including Recovery.Speed and Recovery.Equalization), L0s, L1, L2, Disabled, Loopback, Hot Reset. Upstream (EP) or downstream (RC) behaviour is set by `PORT_TYPE` | §4.2.5, §4.2.6 |
| `pcie_pl_eq` | 8, 16 and 32 GT/s equalization phases 0 to 3. Downstream port (RC) and upstream port (EP) roles. Preset and coefficient requests over PIPE | §4.2.3, §4.2.6.4.2 |
| `pcie_pl_tx` | Framing: 8b/10b (STP, SDP, END, EDB, PAD) and 128b/130b (STP, SDP, IDL and EDS tokens, data and OS blocks, sync header). Ordered sets: TS1, TS2, Modified TS (32 GT/s), EIOS, EIEOS, FTS, SKP, SDS | §4.2.1.2, §4.2.2, §4.2.7 |
| `pcie_pl_rx` | Symbol and block alignment, OS detection, deframing with framing-error checks, lane-to-lane deskew, lane reversal and polarity inversion | §4.2.4.x, §4.2.2 |
| `pcie_pl_enc8b10b`, `pcie_pl_dec8b10b` | **Not in the PL for now:** the lane interface carries symbols with `datak`. Planned for the later SerDes adapter | §4.2.1 |
| `pcie_pl_scr8b` | 16-bit LFSR scrambler for Gen1/2 | §4.2.1.3 |
| `pcie_pl_scr128b` | Per-lane 23-bit LFSR scrambler with lane seeds for Gen3 and up, and precoding at 32 GT/s | §4.2.2.4 |
| `pcie_pl_skp` | SKP insertion schedule, and SKP removal on RX if the PHY does not do it | §4.2.7 |

Compliance and modified compliance patterns (§4.2.8 to §4.2.11) and Loopback
(§4.2.6.10) are included, so that the LTSSM can pass compliance-style tests. Lane margining is
handled in the registers and the PIPE message bus. The actual margining is done by the PHY.

---

## 8. Registers and RAL readiness

### 8.1 Register spaces

1. **Configuration space** (4 KB per function). Type 0 or Type 1 header, PCI-compatible caps,
   and extended caps from §5. Reached by config TLPs (from the VIP or from the RC's own ECAM window).
2. **Port control/status block (vendor-specific).** A small register file for things software or
   the RAL needs that the spec space doesn't hold: LTSSM state, link-up status, error and replay
   counters, timer overrides, interrupt status and mask, debug controls. **[D6]** decides where it lives.

### 8.2 Rules that keep the RTL RAL-friendly

- **One source of truth (decided, D4).** Every register is described once in the RALF file
  `ral/ralf/pcie_cfg.ralf` (merged in PR 2), and `ralgen` makes the UVM model from it. Originally proposed as `doc/regmap/*.csv`: block, offset,
  name, field, bits, reset value, access type, and description. The access type uses UVM names
  (`RO`, `RW`, `W1C`, `RS`/sticky noted separately, `WO`). Spec types such as RW1CS and HwInit map to these.
- Each register block is one `pcie_*_regs.v` module (as `pcie_tl_ep_cfg.v` does now) with a simple
  `rd_reg/rd_data`, `wr_en/wr_reg/wr_data/wr_be` port. That port is what the RAL frontdoor reaches.
- No side effects on read, except where the spec requires them. Clear-on-read is avoided, so that
  RAL mirror and predict work.
- Sticky bits (the `S` suffix) are kept through hot reset, as the spec says, and are flagged in the CSV for the RAL.
- A backdoor path (`hdl_path`) for each register is recorded in the CSV, so the RAL can peek and poke in VCS.
- The RAL model itself is future work. This step only guarantees that it can be generated.

---

## 9. Roles: EP versus RC

| Item | EP (`PORT_TYPE = 0`) | RC / Root Port (`PORT_TYPE = 4`) |
| --- | --- | --- |
| Config header | Type 0 | Type 1 |
| Config requests | Completes CfgRd0/CfgWr0 | Issues CfgRd0/Wr0 (secondary bus) and CfgRd1/Wr1 (beyond), from the AXI ECAM window |
| Memory requests | Completes to BARs; issues DMA and MSI | Issues MMIO from AXI; completes inbound DMA to the AXI master; receives MSIs as memory writes and passes them to the interrupt output |
| Messages | Sends ERR_*, PME, INTx | Receives and collects ERR_*, PME and INTx, which go to Root Status and interrupt outputs |
| LTSSM | Upstream port | Downstream port: leads the speed change and equalization phase 1 |
| Link reset | Receives Hot Reset | Sends Hot Reset, handles Secondary Bus Reset in Bridge Control |

Shared logic: all of the DL, most of the PL, the TL decode and build paths, flow control, AER and the ext caps.

---

## 10. Verification plan (VCS)

1. **Per-block self-checking testbenches** in `tb/`, in plain Verilog like the existing `tb_pcie_tl_ep.v`
   (CRC vectors, 8b/10b tables, scrambler sequences against values from the spec, and so on).
2. **Back-to-back:** two `pcie_top` instances (one EP, one RC) joined through a PIPE-to-PIPE loopback model.
   This tests training at every rate, speed changes, FC init, replay (with injected LCRC errors),
   enumeration from the RC, and MMIO plus DMA.
3. **With the VIP:** VIP as RC against RTL as EP, and VIP as EP against RTL as RC, connected at the lane
   interface (§4.3) through a small testbench adapter (lane 0 to `siv_ltssm_intf`). This waits for **D10**,
   the VIP PL update. Until then, Gen3 to Gen5 are tested RTL to RTL (step 2 above).

The `tb/`, `sv/` and `tests/` folders that the TL README mentions are not in the repository.
If they exist somewhere, they should be added first, so that the TL baseline can be simulated before it is changed.

---

## 11. Open decisions

| # | Question | Options | Recommendation |
| --- | --- | --- | --- |
| D1 | Datapath width and core clock | (a) Parameterised `DATA_W` (32 to 512), one TLP per beat, no straddling. (b) Keep 32-bit | **Decided 2026-12-15: (a)**, with the allowed range set by `FLIT_MODE` (§1.1). Default 32 for x1 |
| D2 | Where the VIP connects to the RTL | (a) PIPE. (b) Serial (needs a PHY model). (c) TLP stream (today's SIV bridge, TL only). (d) Direct lane interface | **Decided 2026-12-15: (d)**, the lane interface in §4.3. PIPE and SerDes come later |
| D3 | PIPE version and architecture | (a) PIPE 5.x original. (b) PIPE 5.x SerDes | **Decided 2026-12-15: deferred.** No PIPE for now. The lane interface keeps room for either one through an adapter |
| D4 | Register map source format | CSV, YAML, IP-XACT, or RALF | **Decided: RALF** (`ral/ralf/pcie_cfg.ralf`, PR 2), generated with Synopsys `ralgen` |
| D5 | AXI for RC | AXI4 or AXI4-Lite; data and ID widths | AXI4 full, `AXI_DATA_W = DATA_W`, 4-bit ID, with one slave (MMIO and ECAM window) and one master (DMA) |
| D6 | Where the port control block lives | (a) BAR-mapped. (b) A vendor-specific extended capability (VSEC) in config space | **Decided: (b) VSEC at config offset 0x260** (PR 2) |
| D7 | Renaming EP-specific TL files | Rename (for example `pcie_tl_ep_core.v` to `pcie_tl_core.v`) or keep the names | Rename when the file becomes dual-role, in its own commit, so history stays readable |
| D8 | Target technology | ASIC or FPGA (which device?) | **Decided 2026-12-15:** technology-neutral RTL (no vendor primitives, RAMs behind wrapper modules, synchronous resets), verified against the SIV VIP on VCS. Synthesis and timing are deferred to a later milestone, in a separate thread at the end of RTL development, once a tool and target are available |
| D9 | Max link width to support | x1 to x16 | **Decided 2026-12-15:** non-flit x1 to x32 (1, 2, 4, 8, 12, 16, 32), flit x1 to x16 without x12 (§1.1). The current VIP link is x1 |
| D10 | Order of the VIP PL update and the RTL connection | Update the VIP first, or connect the RTL to today's VIP | **Decided 2026-12-15:** the VIP PL is updated **first** (K/D flag, 128b/130b sync header and block start, rate, scrambling) in a separate thread. Only after that is the RTL connected to the VIP. RTL development continues in parallel |

---

## 12. Gen6 extension (branch `gen6/flit-dev`, started 2026-12-20)

Spec reference for this section: PCI Express Base Specification Revision **6.0**. The plan, the
audit it came from and the step log are in `doc/gen6_audit_and_plan.md`.

### 12.1 Scope of the first Gen6 pass

In scope: Flit Mode at every data rate (2.5 and 5.0 GT/s with 8b/10b, 8.0 to 32.0 GT/s with
128b/130b, 64.0 GT/s with 1b/1b), 256-byte flits with CRC and FEC, flit retry, DLLPs in the DLP
bytes, Flit Mode negotiation, 64.0 GT/s training and equalization, the Gen6 registers, x8 and
x16 links, and a full-stack top.

Deferred: L0p (§4.2.6.7) and Link width negotiation (downsizing, lane reversal, §4.2.5.11),
`SYMS_PER_CLK` > 1, native flit-mode TL (OHC, 14-bit tags), PIPE.

### 12.2 Decisions

| # | Question | Decision |
| --- | --- | --- |
| D11 | Flit Mode at compile time or at run time | **Run time.** A Gen6 port trains in non-flit mode with a Gen1-5 partner. The capability is the parameter `FLIT_SUPPORT`; the LTSSM sets `flit_mode_active` from the Flit Mode Supported bit (TS1/TS2 Symbol 4 bit 0, §4.2.7.3). `FLIT_MODE` stays as the old compile-time switch and selects the TL/DL datapath legality checks only |
| D12 | Where the flit logic lives | New `pcie_fl_*` blocks (flit TX/RX, CRC, FEC, replay) between the DL and the PL. DLCMSM, FC and DLLP formats are reused from the DL |
| D13 | Datapath width | Still one symbol per lane per clock. The DL side stays 32 bits; for x8 and x16 the PL TX reads up to `NUM_LANES/4` beats per clock from its store-and-forward buffer and the PL RX beat FIFO absorbs link-rate bursts. `SYMS_PER_CLK` > 1 is deferred to the PIPE / synthesis milestone |
| D14 | Flit-mode TLP headers | First pass: a header converter between the existing TL and the flit packer |
| D15 | 64.0 GT/s functions | Logical 1b/1b only (OS blocks, 1b/1b scrambling, block alignment). Gray coding and precoding as an optional block at the lane interface; PAM4 is in the PHY |
| D16 | Lane interface at 64.0 GT/s | `rate` encoding gains `3'd5` = 64.0 GT/s; `sync_hdr` is unused at 1b/1b |
| D17 | Verification | RTL against RTL with self-checking Verilog testbenches (the VIP has no Gen6 support), VCS sign-off |
| D18 | Branch | `gen6/flit-dev` from `refine/dl1-tl-dl-if`, one commit per step; no merge. To be pushed to `origin` (only this branch; requested 2026-12-20) so the VCS runs can continue on the remote server; the first push attempt was refused (no write access), a git bundle was made instead |
| D19 | Flit Mode DL structure (G9) | A separate Flit Mode DL top `pcie_fl_dl` that instantiates `pcie_dl_cmsm`, `pcie_dl_fc` and `pcie_dl_dllp` (with `flit_mode = 1`) around the flit blocks; `pcie_dl_top` stays the Non-Flit DL. The full top (G16) selects one with `flit_mode_active`. Cost: one more DLCMSM / FC instance; merging both into one DL top is a later area optimization |
| D20 | Flit Mode Flow Control (G9) | VC0 only, Extended VC Count 0 (Table 3-3 rows 3 and 4): Dedicated credits advertised [Zero], all credits Shared, TLPs use Shared credits only (no Flit Mode Local TLP Prefix). Optimized_Update_FC for P releases, UpdateFC for NP / Cpl and the periodic update |
| D22 | TL in Flit Mode (G10) | Header converter `pcie_tl_flit_hdr` between `pcie_tl_ep` and `pcie_fl_dl` (D14): the EP core stays Non-Flit. Tag[13:10] of received Non-Posted requests is kept in an in-order queue and restored in the TL's Completions. Untranslatable received TLPs are discarded by the converter, which releases their credits on a release stream merged with the TL's |
| D21 | Spec revision | From G8 follow-up on, PCIe Base Spec 6.1 (it replaced the 6.0 PDF in the working directory). The 6.0-based blocks were rechecked against 6.1 |
| D23 | PL in Flit Mode (G11) | The existing `pcie_pl_tx` / `pcie_pl_rx` carry flits when `flit_mode_active` is set: the TX word stage takes flit words (`fo_*`) instead of framed packets, the RX rebuilds flit words (`fi_*`); same lanes, scramblers and ordered set blocks. Ordered sets only at flit boundaries: 8b/10b when one is due or requested; 128b/130b in a fixed slot every Table 4-21 flits (Common Clock), SKP / EIOS / EIEOS + SKP. The PL sends an IDLE Flit itself when no flit is waiting at a boundary. `pl_flush` waits until the TX has ended the stream, so the flit being sent is never cut, and it no longer flushes the flit RX (the partner may still be sending whole flits; `fi_sof` re-aligns) |
| D24 | 64.0 GT/s, 1b/1b (G12) | The 128b/130b block machinery is kept. TX: `pcie_pl_os_tx` builds the 1b/1b ordered sets, `pcie_pl_tx` marks blocks internally as before (sync header and block start are not on the wire), slots every 2 x Table 4-21 flits, Control SKP only, Gray coding after the scrambler. RX: a per-lane front end `pcie_pl_rx1b` finds the blocks (EIEOS alignment, 5-of-8-byte ordered set rules, SDS sequence, slot schedule in the stream) and turns them into 128b/130b-style blocks (a 1b/1b SKP of any length becomes one 16-byte Control SKP carrying the majority parity), so deskew, descrambling, ordered set parsing and flit collection are shared with 8.0 to 32.0 GT/s. No precoding (open question 12) |
| D25 | 64.0 GT/s training (G13) | The LTSSM keeps one equalization engine for all rates: equalization fields stay in the 128b/130b TS1 layout (symbols 6-9) and `pcie_pl_os_tx` / `pcie_pl_os_rx` translate them to and from the 1b/1b TS1 Equalization Bytes and the TS0 fields. The LTSSM only picks TS0 or TS1 per Table 4-51 (TS0 = OS kind 7) and the TS1/TS2 Symbol 1-4 form (`tx_ts1b_form`). 64.0 GT/s is advertised only after 32.0 GT/s is equalized and Flit Mode is on, so the Link climbs one equalized rate at a time as before. Link / Lane numbers are not compared at 64.0 GT/s (open question 13) |
| D26 | Gen6 registers (G15) | In the existing `pcie_tl_ep_cfg` (no new register module). Parameter `FLIT_SUPPORTED` (default 1) sets Flit Mode Supported; `MAX_LINK_SPEED` defaults to 6 (64.0 GT/s) and 6 needs `FLIT_SUPPORTED` (elaboration error otherwise). Extended capabilities at the RALF offsets: a Null capability (ID 0000h) at 0x100 points to Physical Layer 64.0 GT/s at 0x2A0 (present when `MAX_LINK_SPEED` = 6) and Device 3 at 0x2C0 (present when `FLIT_SUPPORTED`); the RALF's AER ... VSEC blocks stay unimplemented. Status comes from the PL as inputs (`flit_mode_status`, `eq_status_64g`); Flit Mode Disable and Target Link Speed go to the PL as outputs, to be wired in G16. Device 3 advertises nothing (no L0p: G14 deferred; no 14-Bit Tags: the header converter carries 10-bit Tags, open question 14); Device Control 3 L0p Enable / Target Link Width are RW as Table 7-109 asks but have no effect. Device Status 3 Initial Link Width is captured once after `rst_sticky` and kept through DL_Down |
| D27 | Full-stack top (G16) | `pcie_link` holds everything below the TL for one Port: `pcie_tl_flit_hdr`, both DLs (`pcie_dl_top` and `pcie_fl_dl`, side by side) and `pcie_pl_top`. The PL's `flit_mode_active` selects one DL: only that DL sees `pl_link_up`, gets the PL data path (`dl2pl_*` / `pl2dl_*` or `fo_*` / `fi_*`, the other side gated), the converter's TLPs and the credit releases, and drives `dl_up` / `fc_lim_*` to the TL; the converter's `flit_mode` is the same bit. The bit only changes in Configuration with LinkUp = 0 or in Detect, when both DLs are DL_Inactive, so no TLP is in flight on a switch. `pcie_top` = `pcie_tl_ep` + `pcie_link` (Endpoint); the TB drives a second `pcie_link` as the Root Port. Area cost of two DLs accepted for now (sharing DLLP / FC blocks between them is Priority 2) |

### 12.3 Link widths

Spec 6.0 §4.2.5.11 allows x1, x2, x4, x8 and x16 only. The x12 and x32 values of D9 remain legal
in the non-flit parameter check for Gen5 compatibility of this code base, but the PL implements
x1, x2, x4, x8 and x16.

### 12.4 Flit layer interfaces (G6 onward)

| Interface | Signals | Notes |
| --- | --- | --- |
| TL -> flit TX | `tlp_valid/tlp_data[31:0]/tlp_last/tlp_ready`, `tlp_hold` | Flit Mode TLP format, byte 0 in [31:24] like the TL. Store and forward |
| retry -> flit TX | `dlp_cmd[1:0]`, `dlp_seq[9:0]`, `rpl_sel`, `rpl_bytes[1887:0]`, `idle_mode`, `flush` | Read in the clock of `fin` |
| flit TX -> retry | `fin`, `fin_kind` (0 IDLE, 1 NOP, 2 Payload, 3 replay), `fin_bytes[1887:0]` | One pulse per flit |
| DL -> flit TX | `dllp_valid/dllp_opt/dllp_data[31:0]/dllp_take` | DLP2-5; 0 (NOP2) when none |
| flit TX -> PL | `fo_valid/fo_data[32*NW-1:0]/fo_sof/fo_ready` | Byte 0 of the word in [7:0] (PL word layout), 64/NW words a flit, back to back |
| PL -> flit RX | `fi_valid/fi_data[32*NW-1:0]/fi_sof` | Same word layout; `fi_sof` re-aligns. No back-pressure |
| flit RX -> retry / DL | `rpt_valid/ok/corr/idle/usage/prior/dtype/cmd/seq/dllp` | One report per flit |
| retry -> flit RX | `deliver` | Same clock as `rpt_valid` |
| flit RX -> TL | `rx_valid/rx_data[31:0]/rx_last/rx_ready`, `err_ovf` | Byte 0 in [31:24]; Local TLP Prefixes go with the TLP after them |
| LTSSM -> flit layer | `flit_mode_active` (from `pcie_pl_ltssm` / `pcie_pl_top`), `flit_dis` input, `FLIT_SUPPORT` parameter | Flit_Mode_Enabled, set in Configuration with LinkUp = 0, cleared in Detect (G4) |
| LTSSM -> retry | `phy_idle` (Configuration.Idle / Recovery.Idle), `phy_l0`, `rate64`, `dl_inactive` | IDLE Flit Handshake entry, L0, FLIT_REPLAY_NUM step |
| retry -> LTSSM / errors | `rx_idle_ok`, `normal`, `err_rollover`, `err_hs_timeout` (both ask for Recovery), `err_timeout`, `err_proto` | |
| TL <-> Flit Mode DL (`pcie_fl_dl`) | `tl2dl_*`, `dl2tl_*`, `dl_up`, `fc_lim_*`, `fc_inf`, `fc_*_scale`, `fc_rel_*` | Same ports as `pcie_dl_top`, TLPs in Flit Mode format (G10 converts). TLPs accepted after FC init (fc_done) |
| Flit Mode DL <-> PL / LTSSM | `fo_*`, `fi_*`, `pl_link_up`, `pl_timer_hold`, `pl_link_l0`, `phy_idle`, `rate64`, `pl_flush`; `rx_idle_ok`, `retrain_req` | `pl_flush` after leaving L0, once the PL TX has ended the stream; it drops a part-sent TX flit only, the flit RX is never flushed (G11); `retrain_req` = REPLAY_NUM rollover or handshake timeout |
| DL (FC / DLCMSM) -> flit TX (DLP arbiter) | InitFC (6 per set), Data Link Feature, Optimized_Update_FC, UpdateFC -> `dllp_valid/dllp_opt/dllp_data`, done on `dllp_take` | NOP2 when nothing is due; DLLPs are not replayed |
| TL <-> header converter (`pcie_tl_flit_hdr`) | `tl_tx_*`, `tl_rx_*` (Non-Flit headers), `tl_rel_*` in | Same stream as `tl2dl_*` / `dl2tl_*`; `flit_mode` = 0 is a pass-through |
| Header converter <-> Flit Mode DL | `dl_tx_*`, `dl_rx_*` (Flit Mode headers), `fc_rel_*` out (TL releases + releases of discarded TLPs), `err_rx_blocked`, `err_tx_blocked` | One TLP per direction at a time; header collected first |
| PL top <-> flit layer (`pcie_pl_top`, G11) | `fo_valid/fo_data/fo_sof/fo_ready` in, `fi_valid/fi_data/fi_sof` out, `pl_phy_idle`, `pl_flush`, `flit_fill`, `FLIT_OS_INT` parameter | Used when `flit_mode_active` = 1 (`dl2pl_*` / `pl2dl_*` idle then). `fo_ready` only while the TX Data Stream runs; a flit starts only on `fo_sof`. `flit_fill` = the PL sent an IDLE Flit of its own. `FLIT_OS_INT` = 0: Table 4-21 Common Clock interval |
| LTSSM <-> TX at 64.0 GT/s (G13) | `tx_ts1b_form` (`pcie_pl_ltssm` -> `pcie_pl_tx` -> `pcie_pl_os_tx`), `eq_ctl_64g` in, `eq_status[15:12]` | `tx_ts1b_form`: 0 Link / Lane numbers, 1 Link + EQ Bytes 1-3 (Recovery.RcvrCfg), 2 EQ Bytes 0-3 (Recovery.RcvrLock / Equalization); `eq_ctl_64g` per Lane [3:0] DSP preset, [7:4] USP preset |
| PL <-> TL configuration space (`pcie_tl_ep` / `pcie_tl_ep_core` / `pcie_tl_ep_cfg`, G15) | `flit_mode_status`, `eq_status_64g[3:0]` in; `flit_mode_dis`, `target_link_speed[3:0]` out; `link_speed`, `link_width` in (as before) | `flit_mode_status` = PL `flit_mode_active` (Link Status 2 bit 10, RsvdZ without `FLIT_SUPPORTED`); `eq_status_64g` = PL `eq_status[15:12]` {P3, P2, P1, Complete} = 64.0 GT/s Status [3:0]; `flit_mode_dis` = Link Control bit 13 -> PL `flit_dis`; `target_link_speed` = Link Control 2 [3:0] -> PL `target_rate` = speed - 1; `link_width` also feeds Device Status 3 Initial Link Width. Wired in the full top (G16) |
| TL <-> Port stack (`pcie_link`, G16) | `tl2dl_*`, `dl2tl_*`, `dl_up`, `fc_lim_*`, `fc_inf`, `fc_*_scale`, `fc_rel_*` (Non-Flit TLP format, as `pcie_tl_ep`); LTSSM directives, `eq_ctl_*`, lanes, PHY equalization; status `ltssm_state`, `rate`, `link_width`, `flit_mode_active`, `eq_status`, `dl_state`; error pulses of both DLs ORed | The DL is chosen by `flit_mode_active` (D27). `dl_retrain` = Non-Flit REPLAY_NUM rollover or the flit DL's `retrain_req`; `rate64` = rate is 64.0 GT/s |
| Config space <-> PL in `pcie_top` (G16) | `flit_mode_dis` -> `flit_dis`; `target_link_speed` n -> `target_rate` n-1 (0 -> 2.5 GT/s, above `MAX_LINK_SPEED` -> the maximum); `rate` + 1 -> `link_speed`; `link_width`; `flit_mode_active` -> `flit_mode_status`; `eq_status[15:12]` -> `eq_status_64g` | Lane Equalization Control 8.0 / 16.0 / 32.0 GT/s are `pcie_top` parameters, 64.0 GT/s uses `EQ64_LANE_CTL` (the value the config space reports) |
| Lane interface at 64.0 GT/s (G12) | `lane_tx_data` / `lane_rx_data` bytes, valid | One byte per Lane per clock, Gray coded where scrambled; `lane_tx_block_start` / `lane_tx_sync_hdr` still mark ordered set and Data Block starts (PIPE-like hint), the RX ignores `lane_rx_block_start` / `lane_rx_sync_hdr` and aligns itself |
