# PCIe Gen5 RTL: Architecture Specification

Status: **DRAFT for review.** Nothing in this document is final until it is approved.
Decided so far (2026-12-15): D1, D2, D3, D4, D6, D8, D9, D10. See §11. Still open: D5, D7.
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
