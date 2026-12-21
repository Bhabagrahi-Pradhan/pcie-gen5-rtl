# rtl_skill.md: how this PCIe Gen5 RTL is built, step by step

This file records the steps taken to build the RTL, in the order they were
done, so the same method can be repeated for the rest of the design or for a
new one. It covers the RTL only: the register model, the VIP and the
testbenches are documented elsewhere.

Every step adds its own section here in the same pull request as its code,
and `rtl/README.md` is updated in that pull request too.

Spec references are to the PCI Express Base Specification Revision 5.0 v1.0.

---

## Contents

- [0. Method used for every step](#0-method-used-for-every-step)
- [Part A: ground work](#part-a-ground-work)
  - [A1. Architecture and decisions](#a1-architecture-and-decisions)
  - [A2. Coding conventions](#a2-coding-conventions)
  - [A3. Global defines and parameter check](#a3-global-defines-and-parameter-check)
- [Part B: Transaction Layer](#part-b-transaction-layer)
  - [B1. Starting point: the existing TL Endpoint](#b1-starting-point-the-existing-tl-endpoint)
  - [B2. TL to DL interface and the TX flow-control gate](#b2-tl-to-dl-interface-and-the-tx-flow-control-gate)
- [Part C: Data Link Layer](#part-c-data-link-layer)
  - [C1. LCRC and DLLP CRC](#c1-lcrc-and-dllp-crc)
  - [C2. DLLP builder and checker](#c2-dllp-builder-and-checker)
  - [C3. DLCMSM and Data Link Feature Exchange](#c3-dlcmsm-and-data-link-feature-exchange)
  - [C4. Flow Control](#c4-flow-control)
  - [C5. TX path and retry buffer](#c5-tx-path-and-retry-buffer)
  - [C6. RX path](#c6-rx-path)
  - [C7. DL top](#c7-dl-top)
- [Part D: Physical Layer](#part-d-physical-layer)
  - [D1. Ordered sets](#d1-ordered-sets)
  - [D2. Scramblers](#d2-scramblers)
  - [D3. TX framing and SKP schedule](#d3-tx-framing-and-skp-schedule)
  - [D4. RX: deskew, deframing and framing errors](#d4-rx-deskew-deframing-and-framing-errors)
  - [D5. LTSSM part A: Detect to L0, Recovery, Disabled, Hot Reset](#d5-ltssm-part-a-detect-to-l0-recovery-disabled-hot-reset)
- [Part E: Gen6 (branch gen6/flit-dev)](#part-e-gen6-branch-gen6flit-dev)
  - [E1. x8 and x16 framing](#e1-x8-and-x16-framing-plan-step-g2)
  - [E2. Flit Mode negotiation](#e2-flit-mode-negotiation-plan-step-g4)
  - [E3. Flit CRC and FEC](#e3-flit-crc-and-fec-plan-step-g5)
  - [E4. Flit TX assembler](#e4-flit-tx-assembler-plan-step-g6)
  - [E5. Flit RX](#e5-flit-rx-check-and-tlp-extraction-plan-step-g7)
  - [E6. Flit retry](#e6-flit-retry-plan-step-g8)
  - [E7. Data Link Layer in Flit Mode](#e7-data-link-layer-in-flit-mode-plan-step-g9)
  - [E8. TLP header converter](#e8-tlp-header-converter-plan-step-g10)
  - [E9. PL Data Stream in Flit Mode](#e9-pl-data-stream-in-flit-mode-plan-step-g11)
  - [E10. 64.0 GT/s, 1b/1b](#e10-640-gts-1b1b-plan-step-g12)
  - [E11. Speed change and equalization to 64.0 GT/s](#e11-speed-change-and-equalization-to-640-gts-plan-step-g13)
  - [E12. Gen6 configuration registers](#e12-gen6-configuration-registers-plan-step-g15)
  - [E13. Full-stack top](#e13-full-stack-top-plan-step-g16)

---

## 0. Method used for every step

1. **Pick one block** with a clear boundary. One module per file, named
   `pcie_<layer>_<block>.v`.
2. **Read the spec section first** and list every rule the block must follow.
   Put that list in the file header under "What it does", with the section
   and table numbers, before writing logic.
3. **Fix the interface** with the blocks around it: signal names, beat
   format, which side owns which counter, and the timing of every pulse
   (combinational or registered, one clock or held).
4. **Write the RTL** in the house style (A2). Registered outputs unless the
   interface says otherwise, one `always @(posedge clk)` per register group,
   `function` blocks for packing and arithmetic.
5. **Keep every limit visible.** Anything not built yet is a parameter, a
   reserved value that fails elaboration, or a line in the header's limits.
6. **Verify the block on VCS** before it goes into a PR, then document it
   here and in `rtl/README.md`.

Lessons that apply everywhere (each one came from a real bug in this design):

- One register, one `always` block. Two blocks writing the same register
  simulate in some tools and fail in others ("multiple drivers").
- Size every intermediate. `wr_ptr - rd_ptr` in a 32-bit context never wraps,
  so a "buffer full" test built on it is never true. Declare the difference
  as a wire of the pointer width plus one bit.
- CRC fields have a bit order of their own (C1). Read the field mapping
  table, not just the polynomial.
- Pure Verilog-2001: no casts, no `logic`, no fractional delays in RTL.

---

## Part A: ground work

### A1. Architecture and decisions

File: `doc/architecture.md`.

Before any code, the whole stack was written down: block diagram, the three
layer interfaces, register spaces, EP and RC roles, and the open decisions.
The decisions that shape the RTL:

| ID | Decision | Effect on the RTL |
| --- | --- | --- |
| D1 | Data path width `DATA_W`, selected by `FLIT_MODE` | Non-flit (Gen1-5) 32 to 512 bits, one TLP per beat, default 32. Flit (Gen6) 256 or 512, reserved |
| D2 | PL ends at a lane interface, not PIPE | Per lane: `data[7:0]`, `datak`, `sync_hdr[1:0]`, `block_start`, `valid`, `elec_idle`. Per link: `link_rate[2:0]`, `rx_detected`, `ltssm_state` |
| D3 | PIPE and SerDes later | A future `pcie_pl_pipe_if.v` adapter sits outside the lane interface |
| D4 | Register map in RALF | Every software-visible register is described once |
| D6 | Port control registers in a VSEC at 0x260 | |
| D8 | Technology-neutral RTL | Synthesis and timing, Compliance patterns and Loopback come at the end of the RTL phase |
| D9 | Link widths follow `FLIT_MODE` | Non-flit x1, x2, x4, x8, x12, x16, x32. Flit x1, x2, x4, x8, x16 |
| — | Dual role | One RTL, `PORT_TYPE` = EP or RC, both built together |
| — | Terminology | "Lane" has the spec meaning: one TX and one RX differential pair |

Still open: D5 (AXI application interface for RC), D7 (TL file renames).

### A2. Coding conventions

The DL and PL copy the style of the existing TL so that all three layers read
the same way:

- Banner header: module name, one-line purpose, an ASCII block diagram, a
  "What it does" list with spec sections, then simplifications and limits.
- `` `default_nettype none `` at the top, `` `default_nettype wire `` at the end,
  `` `include "pcie_defines.vh" `` for shared constants.
- `clk` and a synchronous active-high `rst`; every register in
  `always @(posedge clk)` with `if (rst) ... else ...`.
- State machines with `localparam` encodings and a short prefix.
- Streams use `valid / data / last / ready` (+ `keep` where bytes can be
  partial). A word moves on `valid && ready`.
- Parameters in UPPER_CASE with the default explained in a comment.
- Status as one-clock `err_*` pulses plus sticky flags.
- Byte order as the TL: byte 0 of a header or packet in `[31:24]`.

### A3. Global defines and parameter check

Files: `rtl/pcie_defines.vh`, `rtl/pcie_param_check.v`.

- `pcie_defines.vh` holds every shared constant: `` `PCIE_NON_FLIT_MODE `` (0)
  and `` `PCIE_FLIT_MODE `` (1) with the same values as the VIP's mode
  switch, port types, FC types, and later the PL rates, K symbols, sync
  headers and ordered set identifiers.
- Verilog-2001 has no `$error`. `pcie_param_check` instantiates a module that
  does not exist when a parameter is illegal, so elaboration stops with a
  name that says what is wrong, for example
  `pcie_param_error_NUM_LANES_illegal`. It checks `FLIT_MODE` (flit is
  reserved), `DATA_W` and `NUM_LANES` against D1 and D9, and `DATA_W_IMPL`,
  the widths the instantiating block really supports today.

---

## Part B: Transaction Layer

### B1. Starting point: the existing TL Endpoint

Files: `rtl/pcie_tl_ep.v`, `pcie_tl_ep_core.v`, `pcie_tl_ep_cfg.v`,
`pcie_tl_fifo.v`, `pcie_tl_ep_ram.v`.

The repository started from a Verilog-2001 TL Endpoint: a 32-bit DW stream,
RX FIFO, TLP decode with BAR match, completion builder (MPS and RCB split),
Type 0 configuration space with PM, MSI and PCIe capabilities, and one RAM
per BAR. Its style became the template in A2. Finishing the TL (RC role,
AER, messages, wider data) is a later step.

### B2. TL to DL interface and the TX flow-control gate

Files: `rtl/pcie_tl_fc_gate.v`, changes in `rtl/pcie_tl_ep*.v`.
Spec: 2.6.1.2, Table 2-45, 2.9.1, 3.4.2.

What was done:

1. **Port names follow the DL view**: `dl2tl_*` for received TLPs,
   `tl2dl_*` for TLPs to send, one DW per clock with `last`.
2. **DL_Up / DL_Down**: `dl_up` from the DL. This is an Upstream Port, so
   DL_Down resets the whole TL (2.9.1), and `dl2tl_ready` is 0 while down.
3. **Flow-control gate** (`pcie_tl_fc_gate`): keeps CREDITS_CONSUMED for
   PH, PD, NPH, NPD, CplH, CplD and applies the Transmitter Gate equation
   `(CREDIT_LIMIT - (CREDITS_CONSUMED + required)) mod 2^FS <= 2^FS / 2`
   for both header and data credits of the TLP's type. Field Size comes
   from the scale (Table 2-45). A type advertised infinite is never gated.
   `req` is held until `grant`; `grant` is combinational. Each completion
   and MSI is checked once before its first DW.
4. **Credit release**: `fc_rel_valid/type/data` pulses once per consumed RX
   TLP (1 header credit plus the data credits), so the DL can return
   credits with UpdateFC.
5. **Parameters**: `FLIT_MODE`, `DATA_W` (32 for now), `NUM_LANES` (also
   Max Link Width) replace the old `MAX_LINK_WIDTH`, checked by
   `pcie_param_check`.

#### B2 refinement (refine/base, 2026-12-17)

Spec re-check of this step against 2.6.1.2, Table 2-45, 2.9.1 and 7.4.

1. **Sticky bit kept through DL_Down** (2.9.1: an Upstream Port resets all
   registers on DL_Down *except sticky ones*, 7.4). Device Control bit 10,
   Aux Power PM Enable (RWS), now lives in its own flop `aux_pm_en` in
   `pcie_tl_ep_cfg`, reset by the new `rst_sticky` input. `pcie_tl_ep`
   drives `rst_sticky` from `rst` only; the rest of the TL still uses
   `rst || !dl_up`. Decision (user): this bit is reset by `rst` only.
2. **Gate boundary vectors** (`pcie_tl_fc_gate`, Equations 2-2/2-3), run for
   scales 00b/01b/10b/11b (FS 8/12, 8/12, 10/14, 12/16), CREDITS_CONSUMED
   starting at 0:
   - V1 exact fit: 1H/2D TLP (8 DW) with exactly 1H/2D available: granted.
   - V2 header short (0H/2D): stalls, granted on the clock 1 PH arrives.
   - V3 data short (1H/1D): stalls, granted on the clock 1 PD arrives.
   - V4 payload rounding: 1 DW and 4 DW need 1 data credit, 5 DW needs 2.
   - V5 half window: (LIMIT - CUMULATIVE) mod 2^FS = 2^FS/2 is granted,
     2^FS/2 + 1 stalls (header and data).
   - V6 wrap: CONSUMED = 2^FS - 1, LIMIT wrapped past 0: exact fit granted,
     one header or one data credit short stalls.
   - V7 a header-only TLP is never stalled by data credits.
3. **CfgWr0 release condition** (2.6.1.2): a CfgWr0 is a Non-Posted Request
   with 1 DW of data, so it frees 1 NPH + 1 NPD. `fc_rel_*` pulses once,
   with type NP and 1 data credit, on the clock the TL has consumed the
   whole request from the RX buffer (R_DISP). While an earlier completion
   is stalled the request stays in the RX buffer and nothing is released.
   The write is applied and its Cpl (no data, SC) may stay queued after the
   release until CplH credit arrives.
4. **Deferred to the RC step** (user decision): on DL_Down the RC pauses
   completions already in its pending VC buffers and resumes after DL_Up;
   UR for outstanding requests, the AXI side and retained config state are
   decided in that step.

VCS results (VCS Q-2020.03, branch refine/dl1-tl-dl-if @ 3e1cdd0, log
row 23): `tb_pcie_tl_fc_gate` TB PASSED, `tb_pcie_tl_ep_dl_if` TB PASSED,
0 tests failed, no compile warnings.

---

## Part C: Data Link Layer

The DL was built bottom-up: CRCs, then DLLPs, then the state machine, flow
control, TX, RX and finally the top. Each block has its own file and is
complete on its own, so the top only wires them.

DL beat format (used between DL and PL in both directions):

- TLP: `{4'b0, seq[11:0], 16'h0}` with `keep = 1100b`, then the TLP DWs,
  then the LCRC on the `last` beat.
- DLLP: DW0 (`keep = 1111b`), then `{CRC16, 16'h0}` (`keep = 1100b`, `last`).
- `is_dllp` selects SDP or STP framing in the PL.

### C1. LCRC and DLLP CRC

Files: `rtl/pcie_dl_crc32.v`, `rtl/pcie_dl_crc16.v`.
Spec: 3.6.2.1 (Figure 3-16, Table 3-6), 3.5.2 (Figure 3-13, Table 3-5).

- LCRC: polynomial 04C1_1DB7h, seed FFFF_FFFFh, 1 to 4 bytes per clock,
  over `{4'b0, seq}` followed by the TLP. `crc_field_next` includes this
  clock's bytes; `crc_field` is everything before.
- DLLP CRC: polynomial 100Bh, seed FFFFh, purely combinational over the 4
  DLLP bytes.
- **Bit order (the part that is easy to get wrong):** bytes are processed
  in order, each byte bit 0 first. The remainder is complemented and **each
  result byte is bit-reversed into the field**: result bit 0 goes to field
  bit 7, bit 8 to field bit 15, and so on. `field[31:24]` (LCRC) or
  `field[15:8]` (CRC16) is the first byte sent. Example: Ack with sequence
  0 has CRC field B362h. Returning `~crc` without the reversal gives CD46h,
  which is wrong.
- A nullified TLP uses `~crc_field`.

#### C1 refinement (refine/base, 2026-12-21)

Spec re-check against 3.5.2 (Table 3-5) and 3.6.2.1 (Table 3-6): polynomials,
seeds, bit 0 first, complement and per-byte bit reversal all match, so no RTL
change. The expected values come from `scripts/gen_crc_vectors.py`, which
follows the spec text and is cross-checked against zlib CRC-32 and a
reflected CRC-16 on 2000 random packets (independent of the RTL). Checks
added:

1. **Byte groups of 1 and 3**: every LCRC vector is now fed as 2+4-byte
   groups, 4-byte groups, 3-byte groups and 1 byte per clock
   (`in_nbytes` = 1..4), all giving the same field.
2. **Back-to-back packets**: packet B's `in_init` on the clock right after
   A's last group, `in_valid` never low; A's field is still on `crc_field`
   during that clock and B's field is correct.
3. **Maximum-size TLP**: 4-DW MWr header (Length 0 = 1024 DW, TD = 1),
   1024 payload DWs and ECRC = 1029 DWs, sequence ABCh.
4. **Single-bit errors**: each of the 112 bits of {seq, CfgRd0} and each of
   the 32 bits of an Ack DLLP flipped once changes the CRC field.
5. The inverted LCRC of a nullified TLP is checked with DL TX (C5/step 6).

VCS results (VCS Q-2020.03, refine/dl2-crc @ c733d69, log row 24):
`tb_pcie_dl_crc` TB PASSED, 0 tests failed, no compile warnings.

### C2. DLLP builder and checker

File: `rtl/pcie_dl_dllp.v`. Spec: 3.5, Table 3-3, Figures 3-5 to 3-12.

- Build side (combinational): Ack, Nak, InitFC1/InitFC2/UpdateFC (P, NP,
  Cpl, VC0-7), PM, Data_Link_Feature, Vendor and NOP. Reserved fields are 0.
  Outputs DW0 and the CRC field from C1.
- Check side (one clock): CRC check first; a bad CRC gives only
  `rx_bad_dllp`. A good DLLP becomes one pulse on the matching `rx_*`
  output. Reserved and MR-IOV encodings give `rx_unsup`. NOP is dropped.
- FC fields stay raw here (HdrFC 8 bits, DataFC 12 bits, two scale fields);
  scaling belongs to the FC block, which knows the negotiated scale.
- Layout on the bus, byte 0 in `[31:24]`: FC = `[26:24]` VC,
  `[23:22]` HdrScale, `[21:14]` HdrFC, `[13:12]` DataScale, `[11:0]` DataFC.

### C3. DLCMSM and Data Link Feature Exchange

File: `rtl/pcie_dl_cmsm.v`. Spec: 3.2, 3.2.1, 3.3.
Parameters: `FEAT_SUPPORT`, `SURPRISE_DOWN_CAP`, `FEAT_TX_INTERVAL`.

- States DL_Inactive, DL_Feature, DL_Init, DL_Active (2-bit encodings in
  `pcie_defines.vh`).
- DL_Inactive while LinkUp = 0; `dl_inactive` tells every other DL block to
  clear (retry buffer, sequence numbers, FC).
- DL_Feature: Feature DLLP requested at once and every `FEAT_TX_INTERVAL`
  clocks, timer paused while the LTSSM is in Recovery or Configuration
  (`pl_timer_hold`). Leaves on InitFC1, MRInit or a Feature DLLP with
  Feature Ack.
- DL_Init: starts FC init. `dl_up` = DL_Active, or DL_Init once FC_INIT2 is
  reached.
- Surprise Down: one pulse when LinkUp drops in DL_Active, if
  `SURPRISE_DOWN_CAP` and no blocking case (`sd_block`, latched for the
  whole DL_Active period).
- `scaled_fc_active` = local and remote Scaled FC bit, remote valid.

### C4. Flow Control

File: `rtl/pcie_dl_fc.v`. Spec: 2.6.1, 3.4, 3.4.2, Table 3-4.
Parameters: `ADV_PH/PD/NPH/NPD/CPLH/CPLD` (0 = infinite),
`ADV_HDR_SCALE`, `ADV_DATA_SCALE`, `INIT_TX_INTERVAL`, `UPD_INTERVAL`.

- FC_INIT1 and FC_INIT2 send the set P, NP, Cpl in that order through the
  TX arbiter (`init_tx_due/type`, answered by `init_tx_done`), repeated
  every `INIT_TX_INTERVAL`. FI1 when all three types are recorded, FI2 on
  any InitFC2, UpdateFC or TLP.
- Partner CREDIT_LIMITs for the TL gate: 0 at init means infinite.
  Scaled values are shifted out (<< 0 / 2 / 4). UpdateFC moves a limit by
  `(new - old) mod 2^FS`. Limits are kept modulo 2^12 (header) and 2^16
  (data), the largest Field Sizes, so the TL gate always uses scale 11b and
  one modulus works for every type.
- Own CREDITS_ALLOCATED grows with the TL's `fc_rel_*`. UpdateFC is
  scheduled on every release of a non-infinite type and every
  `UPD_INTERVAL` while in L0.
- Receiver Overflow: CREDITS_RECEIVED against CREDITS_ALLOCATED; an
  overflowing TLP is reported and not counted.
- Optional FCPE checks: UpdateFC non-zero for an infinite type, or a scale
  that differs from InitFC.

### C5. TX path and retry buffer

Files: `rtl/pcie_dl_tx.v`, `rtl/pcie_dl_replay.v`. Spec: 3.6.2, 3.5.
Parameters: `RB_AW`, `MAX_TLP_DW`, `TAB_AW`, `REPLAY_LIMIT`.

- Arbitration at each packet boundary, highest first: **Nak, Ack, InitFC,
  UpdateFC, replay, new TLP, Feature DLLP**. A packet always finishes once
  started.
- New TLP only when FC init is done and the retry buffer allows it: the
  sequence beat, the TL DWs passed straight through, then the LCRC. Every
  word is also written to the retry buffer.
- DLLP: the request is granted, the fields latched, then sent as two beats.
- Retry buffer: NEXT_TRANSMIT_SEQ, ACKD_SEQ, end pointer per sequence
  number. `tlp_ok` drops on the Tx SEQ stall equation, too little free
  space, too many outstanding TLPs, or a pending replay.
- Ack/Nak per Figure 3-18: an unknown sequence number is a DLLP protocol
  error; a newer one purges, reloads ACKD_SEQ and resets REPLAY_NUM and the
  timer; a Nak then starts a replay.
- Replay on Nak or REPLAY_TIMER expiry. REPLAY_NUM rolling over 11b to 00b
  raises the rollover error and asks the PL to retrain; the replay then
  waits until the link has been through Recovery.
- Lessons: the pointers and the replay request were first written from two
  `always` blocks (multiple drivers) and were merged into one; a timeout
  during a replay must stay pending; the replay request is gated so it
  waits for the retrain.

### C6. RX path

File: `rtl/pcie_dl_rx.v`. Spec: 3.6.3.1, Figure 3-19.
Parameters: `RXB_AW`, `ACK_LIMIT`.

- Checks in the order of Figure 3-19: Receiver Error, nullified, LCRC,
  duplicate (`(NEXT_RCV_SEQ - seq) mod 4096 <= 2048`, Ack at once), out of
  sequence (Bad TLP + Nak), expected (forward, NEXT_RCV_SEQ + 1).
- Store-and-forward: words are written as they arrive and committed only
  when the TLP passes; otherwise the write pointer is rewound. A full buffer
  drops the TLP with a Nak so the partner replays it.
- Ack after `ACK_LIMIT` clocks with unacknowledged TLPs, or at once for a
  duplicate. A Nak is scheduled only when NAK_SCHEDULED is clear.
- TLP type and credits go to the FC block for the Receiver Overflow check.
- Lesson: "buffer full" must use a difference of pointer width + 1
  (`[RXB_AW:0] used`), see section 0.

### C7. DL top

File: `rtl/pcie_dl_top.v`. Spec: chapter 3, 4.1, 4.2.

- Wires cmsm, fc, tx, replay, dllp and rx. TL ports are those of
  `pcie_tl_ep` (B2); PL ports use the DL beat format above plus
  `pl_link_up`, `pl_timer_hold`, `pl2dl_err`.
- TLPs pass only after FC init for VC0 (`tlp_en`).
- `fc_hdr_scale` / `fc_data_scale` to the TL are always 11b (see C4).
- PM and Vendor DLLPs are passed out for the PM logic of a later step.

---

## Part D: Physical Layer

PL plan (approved): D1 ordered sets, D2 scramblers, D3 TX framing and SKP
schedule, D4 RX alignment, deframing and deskew, D5 LTSSM part A (Detect to
L0, Disabled, Hot Reset), D6 LTSSM part B (Recovery and speed change, L0s,
L1, L2), D7 equalization, D8 PL top. Common rules for the PL:

- One clock, one symbol (8b/10b) or one byte (128b/130b) per lane per
  clock. Per-lane blocks are written for one lane and instantiated
  `NUM_LANES` times.
- 8b/10b symbols travel as `data[7:0]` + `datak`; encoding to 10 bits is
  outside the lane interface (D2).
- Sync header values as written in spec 4.2.2.1: **10b = Data Block,
  01b = Ordered Set Block** (`` `PCIE_SH_DATA ``, `` `PCIE_SH_OS ``).
- `NUM_LANES` maximum follows `FLIT_MODE` (non-flit 32, flit 16).

### D1. Ordered sets

Files: `rtl/pcie_pl_os_tx.v`, `rtl/pcie_pl_os_rx.v`, additions to
`rtl/pcie_defines.vh`. Spec: 4.2.4.1, 4.2.4.4 to 4.2.4.7, 4.2.7,
Tables 4-6 to 4-23.

Defines added: rates `` `PCIE_RATE_2G5 `` to `` `PCIE_RATE_32G `` (0 to 4),
K symbols (COM BCh, STP FBh, SDP 5Ch, END FDh, EDB FEh, PAD F7h, SKP 1Ch,
FTS 3Ch, IDL 7Ch, EIE FCh), TS identifiers (4Ah, 45h), sync headers,
128b/130b identifiers (TS1 1Eh, TS2 2Dh, EIOS 66h, EIEOS 00h, SKP AAh / 99h
at 32 GT/s, SKP_END E1h, SKP_END_CTL 78h, FTS 55h, SDS E1h) and the ordered
set kinds `` `PCIE_OS_TS1 `` to `` `PCIE_OS_SDS ``.

Generator `pcie_pl_os_tx` (one lane, registered outputs):

- `start` + `kind` + `rate` + fields (link and lane number or PAD, N_FTS,
  rate identifier, training control, EQ symbols, SKP LFSR). Taken when
  `can_start` (idle or on the last symbol), so ordered sets can run back to
  back.
- 8b/10b: TS1/TS2 16 symbols, EIOS / SKP / FTS 4 symbols, EIEOS 16.
- 128b/130b: every set is a 16-byte block with sync header 01b and
  `block_start` on byte 0. TS1 symbol 9 bit 7 is the even parity of symbols
  6 to 9; TS2 symbols 7 to 15 are 45h.
- EIEOS: runs of 00h / FFh whose length follows the rate (8, 16 or 32 bits
  at 8, 16, 32 GT/s).
- SKP (Table 4-22): 12 x AAh (99h at 32 GT/s), SKP_END, then byte 13 =
  data parity after a Data Block or else ~LFSR[22], with LFSR[21:16], then
  LFSR[15:8] and LFSR[7:0].
- DC Balance symbols are not used; the identifier is always sent, which
  the spec allows.

Parser `pcie_pl_os_rx` (one lane):

- Reports `os_valid`, `os_kind`, `os_ok` / `os_bad` and all fields (link,
  lane, N_FTS, rate identifier, training control, EQ symbols, SKP length
  and its LFSR tail).
- Checks identifiers, TS1 parity, EIEOS and SDS patterns, and that SKP_END
  is at a multiple of 4 bytes (SKP length 4N, N = 1 to 5).
- An 8b/10b SKP set is reported at the next non-SKP symbol or after the
  5th SKP. Data blocks are ignored.

### D2. Scramblers

Files: `rtl/pcie_pl_scr8b.v`, `rtl/pcie_pl_scr128b.v`.
Spec: 4.2.1.3 (8b/10b), 4.2.2.4 (128b/130b), Appendix C.1 and C.2.
Parameter: `SCRAMBLE_EN` (default 1; 0 = one-clock pass-through, for a link
partner that does not scramble).

Both blocks are one lane wide with one clock of latency. Scrambling and
descrambling are the same XOR, so the same module is used on TX and RX.
Both decide what to do from the symbols themselves, so no ordered-set
"kind" input is needed and TX and RX stay in step.

8b/10b (`pcie_pl_scr8b`):

- LFSR G(X) = X^16 + X^5 + X^4 + X^3 + 1, seed FFFFh. Data bit i is XORed
  with LFSR bit 15-i, then the LFSR moves 8 shifts. The 8-shift update is
  the parallel form from Appendix C.1 (`adv8`).
- COM resets the LFSR to FFFFh after it passes. SKP does not advance it.
  Every other symbol, K or D, advances it.
- K symbols are never scrambled.
- D symbols inside an ordered set are not scrambled. Only TS1, TS2 and
  EIEOS carry D symbols, and all three are 16 symbols long with symbol 1
  being a D symbol, PAD or EIE. So: after a COM, look at symbol 1; if it is
  one of those, symbols 1 to 15 pass clear. SKP, FTS and EIOS have only K
  symbols after the COM.
- `scr_dis` (Disable Scrambling from TS training control, and later
  Compliance and Loopback) sends data clear while the LFSR keeps running.

128b/130b (`pcie_pl_scr128b`):

- LFSR G(X) = X^23 + X^21 + X^16 + X^8 + X^5 + X^2 + 1, one per lane,
  advanced 8 bits per byte; next-state and XOR mask equations from
  Appendix C.2 (`adv8`, `mask_of`).
- Seed by Lane number modulo 8 (`lane_seed`): 1DBFBCh, 0607BBh, 1EC760h,
  18C0DBh, 010F12h, 19CFC9h, 0277CEh, 1BB807h. The LTSSM (step D5) holds
  `lane_seed` at the Lane number of the first Configuration.Idle while
  LinkUp = 1. `lfsr_init` and `rst` load the seed.
- The sync header is carried beside the bytes and never scrambled.
- Block type is taken at `block_start` from the sync header and, for an
  Ordered Set Block, from symbol 0 (never scrambled, so the receiver sees
  the same value):

  | Block | Scrambled | LFSR |
  | --- | --- | --- |
  | Data Block | all bytes | advances |
  | TS1 / TS2 | symbols 1-15 (DC Balance not used, so 14-15 too) | advances |
  | EIEOS | no | set to the seed after symbol 15 |
  | SKP (AAh, or 99h at 32 GT/s), any length | no | held |
  | FTS, SDS, EIOS | no | advances |

- `lfsr` is the current LFSR value. The TX side feeds it to the SKP
  Ordered Set (`pcie_pl_os_tx` `skp_lfsr`, Table 4-22); it is constant
  during the SKP block because SKP does not advance it.
- Bytes before the first `block_start` pass clear and do not advance.

### D3. TX framing and SKP schedule

Files: `rtl/pcie_pl_tx.v`; changes in `rtl/pcie_pl_os_tx.v` and
`rtl/pcie_defines.vh`. Spec: 4.2.1.2, 4.2.2.3.1, 4.2.2.3.2, 4.2.7.2,
4.2.7.3. Parameters: `NUM_LANES` (1, 2, 4; 8 and 16 since Gen6 step E1), `SCRAMBLE_EN`, `PB_AW`,
`SKP_INT_8B`, `SKP_INT_128B`.

How the TX path is put together:

1. **Packet buffer, store and forward.** A TLP or DLLP may never be
   interrupted on the Link, and a 128b/130b STP Token carries the packet
   length before the packet. Both are solved by buffering: DL beats go into a
   FIFO, and a second small FIFO receives the packet's beat count when its
   `last` beat arrives. A packet is started only when it is complete in the
   buffer. Useful fact: a TLP's STP Length (token + TLP + LCRC in DWs) equals
   its number of DL beats, because DL beat 0 (`{4'b0, seq, 16'h0}`) stands
   where the STP Token goes.
2. **Byte queue (12 bytes).** Each popped beat appends its bytes plus the
   framing for the current encoding:

   | Beat | 8b/10b | 128b/130b |
   | --- | --- | --- |
   | TLP beat 0 | STP (K), seq bytes (2) | STP Token (4): `{Len[3:0],1111b}`, `{FP, Len[10:4]}`, `{FCRC, seq[11:8]}`, `seq[7:0]` |
   | DLLP beat 0 | SDP (K), DW0 | F0h ACh, DW0 |
   | middle | 4 bytes | 4 bytes |
   | last | bytes + END (K) | bytes |

   With this every packet is a whole number of DWs on the Link. A new
   packet is only started with an empty queue, so it always begins on Lane 0
   and no PAD is needed for x1, x2, x4.
3. **Word stage.** One DW (4 bytes) leaves the queue at a time and is spread
   over the lanes: x4 one clock, x2 two clocks, x1 four clocks. Byte 0 goes
   on Lane 0. With nothing to send the word is 00h (Logical Idle / IDL).
4. **Blocks at 128b/130b.** A block is 16 clocks on every lane. A clock
   counter marks `block_start` and sync header 10b for Data Blocks. The
   last DW of a block is where EDS goes.
5. **Ordered sets.** Each lane has a `pcie_pl_os_tx`. A lane mux takes the
   ordered set byte when the generator is active, otherwise the word stage
   byte. An ordered set is started one edge early so that its first symbol
   follows the last data symbol with no gap and no overlap. In OS mode the
   LTSSM's requests (`os_req` held until `os_ack`) run back to back. In DATA
   mode a request closes the Data Stream first (packet end; EDS at
   128b/130b) and then stops the stream.
6. **SKP schedule.** A counter of Symbol Times (8b/10b) or of 16-clock
   blocks (128b/130b) raises a pending count. Pending SKPs stop new packets
   from starting. At 8b/10b the SKP goes at the next packet boundary; at
   128b/130b the stream pads with IDL to the block's last DW, sends EDS, and
   the SKP block follows. At 16.0 GT/s and up the SKPs in a Data Stream
   alternate Standard and Control.
7. **Scrambling and Data Parity.** Each lane has both scramblers (D2); the
   rate selects one. Data Parity is the XOR of every scrambled Data Block
   byte on the lane, reset by SDS, `lfsr_init`, a Standard SKP at 8.0 GT/s
   or a Control SKP at 16.0 GT/s and up.

Changes to `pcie_pl_os_tx` made in this step:

- Control SKP (`skp_ctl`, Table 4-23): SKP_END_CTL 78h, then
  `{parity x3, Margin CRC 0}`, 00h, 00h.
- SKP bytes 13-15 now read `skp_lfsr` and `skp_data_parity` live instead
  of latching them at start. The SKP does not advance the LFSR, and the last
  Data Block byte has passed the scrambler long before symbol 13, so the
  live value is the correct one. A value latched at start was one or two
  bytes early because of the pipeline.

Lessons:

- Time every hand-over between two sources on a lane by the edge at which
  each one's first byte appears. `pcie_pl_os_tx` shows its first symbol one
  clock after `start`, so the start must be given while the last data word
  is still on the lanes.
- The rate must not change while an ordered set is still in flight.

### D4. RX: deskew, deframing and framing errors

Files: `rtl/pcie_pl_rx.v`; `rtl/pcie_pl_os_rx.v` gains `os_skp_ctl`.
Spec: 4.2.1.2, 4.2.2.2, 4.2.2.3.3, 4.2.2.3.4, 4.2.4.8, 4.2.7.2.
Parameters: `NUM_LANES` (1, 2, 4; 8 and 16 since Gen6 step E1), `SCRAMBLE_EN`, `DSK_AW` (deskew depth).

The RX path mirrors the TX path in reverse:

1. **Deskew.** Every lane writes its symbols into a small FIFO. While not
   aligned, a lane drops symbols until a marker is at its head (8b/10b COM,
   128b/130b `block_start`). When every lane shows a marker, all lanes are
   popped together from then on. A marker on some lanes but not all, or a
   FIFO overflow, is a deskew error and alignment starts again. A rate
   change or `realign` also restarts it. Maximum skew = FIFO depth - 1.
2. **Descramble** each lane with the D2 blocks (same seeds, `lfsr_init`
   shared with TX).
3. **Ordered sets.** One `pcie_pl_os_rx` per lane. Link and lane numbers
   are reported per lane (the LTSSM needs them for width and lane
   numbering); the other TS fields come from Lane 0.
4. **Data Stream parser.** One Symbol Time (all lanes, Lane 0 first) is
   handled per clock. The parser runs as a short sequence of blocking steps
   inside one clocked `always` block, one step per lane, so a x4 Symbol
   Time can close one packet and open the next in the same clock.
   - 8b/10b: Logical Idle 00h is skipped. STP starts a TLP: the two
     sequence bytes become beat 0 (`{seq bytes, 16'h0}`, keep 1100b), then
     each 4 bytes is a DW. The last DW is held back until END (last beat)
     or EDB (last beat, nullified) arrives. SDP + 6 bytes + END gives the
     two DLLP beats. Ordered sets (COM ...) are skipped by their length:
     16 for TS1, TS2 and EIEOS, up to the last SKP for SKP, 4 for EIOS and
     FTS. Anything else is a Receiver Error; a packet the DL has already
     started is closed with `pl2dl_err` so the DL Naks it.
   - 128b/130b: the Data Stream starts with the Data Block after SDS.
     Tokens are decoded from the byte stream: IDL, SDP, STP (Frame CRC,
     Frame Parity, Length checks), EDB, EDS. The STP Token gives beat 0
     and the TLP length, so the parser counts DWs instead of looking for an
     END. The TLP's last DW is held until the next byte shows whether an
     EDB follows (then the TLP is passed as nullified).
   - Block checks: Data Block after EDS, Ordered Set Block without EDS,
     SKP followed by another Ordered Set Block, Ordered Set Block after
     SDS, undefined sync header, and lanes that disagree. All are Framing
     Errors: report, close the packet with `pl2dl_err`, stop the Data
     Stream until the next SDS. A SKP after EDS keeps the stream; EIOS or
     EIEOS ends it.
5. **Beat FIFO.** The DL cannot stall the PL, but one Symbol Time can
   finish two beats (for example the two DLLP beats). An 8-entry FIFO sends
   them one per clock.
6. **Data Parity.** XOR of the received (still scrambled) Data Block bytes
   per lane, compared with the SKP parity bit after a Data Block. A
   mismatch pulses `parity_err` for that lane; it is a Lane Error Status
   event, not a Receiver Error. Reset as on the TX side. At 16.0 GT/s and
   up only a Control SKP resets it, so one bad bit can be reported by a
   Standard SKP and again by the next Control SKP.

Lessons:

- A TLP has at least 3 header DWs, so the smallest STP Length is 5 (token +
  3 + LCRC). Lengths 2 to 4 are a permitted Framing Error check.
- Keep the parser's working state as blocking variables in one clocked
  block when one clock carries several symbols; it keeps the per-lane
  steps readable and the result is the same as an unrolled combinational
  chain.

### D5. LTSSM part A: Detect to L0, Recovery, Disabled, Hot Reset

Files: `rtl/pcie_pl_ltssm.v`; small additions to `rtl/pcie_pl_tx.v`
(`tx_os_busy`, `tx_idle_sym`), `rtl/pcie_pl_rx.v` (`rx_sym`, `rx_idle`) and
`rtl/pcie_defines.vh` (`` `PCIE_LTSSM_* `` state codes).
Spec: 4.2.6.1 to 4.2.6.5, 4.2.6.9, 4.2.6.11, 4.2.4.1 (Training Control).
Parameters: `PORT_TYPE` (EP = Upstream Port, RP = Downstream Port),
`NUM_LANES`, `MAX_RATE` (rates advertised), `N_FTS`, `LINK_NUM`
(Downstream Port), `MS_CYC` (clocks per ms at 2.5 GT/s).

The LTSSM drives `pcie_pl_tx` (mode, ordered set requests and TS fields)
and reads `pcie_pl_rx` (ordered set reports, idle data).

1. **State codes** in `pcie_defines.vh`, one 6-bit code per substate, so
   the RAL / debug registers and the VIP adapter can use the same names.
   Codes for later steps (Recovery.Speed, Recovery.Equalization, L0s, L1,
   L2, Loopback, Polling.Compliance) are reserved now.
2. **Received TS conditions.** Every rule in 4.2.6 is "N consecutive TS1 /
   TS2 with property X on any / all lanes". So for each lane and each
   property (PAD numbers, numbers equal to the transmitted ones, Hot Reset
   bit, Disable Link bit, Disable Scrambling bit, Lane number changed since
   entering Lanenum.Wait, ...) there is a 4-bit counter. A TS with the
   property and identical to the previous TS on that lane counts up; a TS
   without it, a bad TS or another ordered set (not SKP / EIEOS) clears it.
   All counters clear on every state change, so a count always means
   "since entering this state". Small any/all reductions give "on any
   lane >= 2", "on all lanes >= 8" and so on.
3. **Transmit counts** use `tx_os_ack` and the kind requested one clock
   earlier: TS1 sent in the state (1024 in Polling.Active, 16 in
   Disabled), TS2 sent after the first TS2 (or TS1) was received ("16 TS2
   sent after receiving one"), Idle Symbol Times sent after the first idle
   was received (`tx_idle_sym`).
4. **Timer.** One ms counter that restarts on every state change. The
   clock runs one symbol per lane, so its frequency follows the rate; the
   ms length is `MS_CYC << rate`.
5. **States written in this step:**
   - Detect.Quiet (12 ms or Electrical Idle exit, 2.5 GT/s, LinkUp = 0),
     Detect.Active (all lanes must detect a receiver).
   - Polling.Active (TS1 PAD/PAD; 1024 sent and 8 received on all lanes,
     or the 24 ms rule), Polling.Configuration (TS2 PAD/PAD).
   - Configuration: Downstream Port sends its Link number, waits for it to
     come back on all lanes, numbers the lanes 0..n-1, waits for the
     numbers to come back, sends TS2. Upstream Port waits for the Link
     number on all lanes, echoes it, then echoes the Lane numbers (its own
     numbers if they differ: no Lane reversal), goes to Complete on TS2.
     Configuration.Complete records the partner N_FTS and data rates and
     decides Disable Scrambling. Configuration.Idle sends Idle data and
     sets LinkUp.
   - L0, and Recovery without a speed change: RcvrLock (8 matching TS on
     all lanes), RcvrCfg (8 matching TS2 and 16 sent; 8 mismatching TS1
     goes to Configuration), Recovery.Idle (Idle data to L0). Recovery is
     needed here because Hot Reset and Disabled are entered from
     Recovery.Idle once the link is up.
   - Disabled: 16 TS1 with Disable Link, EIOSQ (two EIOS at 5.0 GT/s),
     wait for the last ordered set to leave (`tx_os_busy`), Electrical
     Idle. A Downstream Port leaves when no longer directed; an Upstream
     Port leaves on Electrical Idle exit.
   - Hot Reset: TS1 with Hot Reset bit. The Downstream Port stays while
     directed once the partner echoes it; the Upstream Port stays while
     the TS1 keep arriving, and leaves 2 ms after they stop.
6. **What waits for later steps:** speed change, Recovery.Speed and
   Recovery.Equalization (D6/D7), L0s, L1 and L2 (D6), Polling.Compliance
   and Loopback (deferred with D8; where the spec goes to
   Polling.Compliance the LTSSM goes to Detect), link width downsizing and
   Lane reversal (the link uses all `NUM_LANES` lanes).

Lessons:

- Write each spec rule as one condition counter plus an any/all check; the
  state machine then reads almost like the spec text.
- "Consecutive" means identical TS one after another: compare each TS with
  the previous one on that lane, not only the property being counted.
- Count transmitted ordered sets by the acknowledge of the request, with
  the kind registered one clock back, because the acknowledge arrives one
  clock after the start.


### D6. LTSSM part B: speed change, L0s, L1, L2

Files: `rtl/pcie_pl_ltssm.v`; small additions to `rtl/pcie_pl_tx.v`
(`os_skp_ctl`: send a Control SKP when asked) and `rtl/pcie_pl_rx.v`
(`dsk_skp`: deskew on SKP only); two fixes in step 1 and step 4 files.
Spec: 4.2.6.4 (Recovery), 4.2.6.6 (L0), 4.2.6.7 (L0s), 4.2.6.8 (L1),
4.2.6.9 (L2), 4.2.4.4 (EIEOS rules), 4.2.5 (Electrical Idle sequences).
New parameters: `L0S_EN`, `TX_IDLE_MIN` (minimum Electrical Idle time in
clocks before an exit). New inputs: `target_rate`, `dir_speed_change`
(pulse), `dir_l0s`, `dir_l1`, `dir_l2` (levels, from the power management
logic above).

1. **Rates.** Two functions: `rates_upto` (the rate bits up to a limit) and
   `common_rate` (highest rate both sides advertise). Recovery advertises
   rates up to min(`MAX_RATE`, `target_rate`). A sticky flag records that
   the partner advertised more than 2.5 GT/s since Detect, because during a
   speed change the partner's TS may carry only its capped rates.
2. **Speed change** (directed_speed_change, changed_speed_recovery,
   successful_speed_negotiation flags as in the spec):
   - L0 -> Recovery.RcvrLock when directed and the common rate differs from
     the current one; RcvrLock sends TS1 with the speed change bit and sets
     the flag on 8 such TS1 received.
   - Recovery.RcvrCfg -> Recovery.Speed when 8 TS2 with the speed change bit
     were received (latched, so a partner that leaves first is still seen)
     and enough TS2 were sent after that (32 at 8b/10b, 128 at 128b/130b).
   - Recovery.Speed: EIOSQ, wait for the last ordered set to leave, wait for
     the partner's EIOS or Electrical Idle, change rate (common rate on
     success, back to the L0 rate if the change failed, else 2.5 GT/s),
     re-init the scramblers, wait 1 us (6 us after a failed change), then
     Recovery.RcvrLock with a deskew realign.
   - EIEOS before the first TS1 and after every 32 TS1/TS2 at 5.0 GT/s and
     in 128b/130b, as 4.2.4.4 asks.
3. **Control SKP at 16 GT/s and above:** before SDS the LTSSM asks
   `pcie_pl_tx` for a Control SKP (`tx_os_skp_ctl`), then SDS.
4. **L0s** (both directions are independent):
   - Tx_L0s: EIOS (EIOSQ), Electrical Idle for at least `TX_IDLE_MIN`,
     then exit: (EIEOS at 5.0 GT/s) N_FTS FTS, one SKP, back to data.
   - Rx_L0s: EIOS -> Entry -> Idle (Electrical Idle) -> FTS on Electrical
     Idle exit: realign, `dsk_skp` = 1 so the deskew locks only on the SKP
     after the FTS, back to L0 when every lane sees that SKP. A timeout
     from the partner N_FTS goes to Recovery.
   - `ltssm_state` shows L0s while either direction is in L0s.
5. **L1 and L2:** when directed, EIOSQ and Electrical Idle. L1 leaves to
   Recovery after `TX_IDLE_MIN` on Electrical Idle exit or when no longer
   directed. L2 goes to Detect (Upstream Port on Electrical Idle exit,
   Downstream Port when no longer directed).
6. **Fixes found by this step's test:**
   - `pcie_pl_os_rx`: an old SKP symbol ended the next ordered set; the SKP
     end check now ignores the first symbol of a new ordered set.
   - `pcie_pl_rx` deskew: after a realign a lane could lock on a marker
     older than the other lanes. While not aligned, a full lane whose head
     is a marker is emptied; a deskew error empties all lanes.
   - `pcie_pl_rx` deskew with `dsk_skp`: FTS repeat every 4 symbols, less
     than the allowed lane skew, so locking on an FTS COM can pick the
     wrong FTS on some lanes. In Rx_L0s.FTS only a COM followed by SKP is a
     deskew marker.
7. **What waits for later steps:** rates above 5.0 GT/s (they need
   Equalization, D7; the 128b/130b paths are written but not exercised
   yet), L1 PM Substates, Beacon, Extended Synch. At 5.0 GT/s Tx_L0s.FTS
   sends a full EIEOS before the FTS, which covers the 4-8 EIE symbols.

Lessons:

- Latch a "received N" condition when the partner may leave the state
  first; its EIOS clears the consecutive-TS counters.
- A deskew marker must repeat less often than the maximum skew. FTS do
  not, so deskew on the SKP that follows them.
- Every new LTSSM path finds bugs in the earlier blocks (ordered set
  parser, deskew), so run the older block tests again after each change.

### D7. Equalization (8.0 GT/s and above)

Files: `rtl/pcie_pl_ltssm.v` (Recovery.Equalization and the EQ TS2 /
start_equalization_w_preset handling); `rtl/pcie_pl_tx.v` and
`rtl/pcie_pl_rx.v` (equalization symbols 6-9 per Lane);
`rtl/pcie_pl_os_tx.v` / `rtl/pcie_pl_os_rx.v` (128b/130b EQ TS2, preset in
symbol 7).
Spec: 4.2.3 (procedure, coefficient rules, preset encoding), 4.2.6.4.1
(RcvrLock), 4.2.6.4.2 (Recovery.Equalization), 4.2.6.4.4 (RcvrCfg, EQ TS2),
Table 8-1 (preset ratios).
New parameters: `EQ_PH23`, `EQ_FS`, `EQ_LF`, `EQ_TRY`, `EQ_TX_SUP`,
`EQ_RQ_US`. New inputs: `eq_ctl_8g` / `eq_ctl_16g` / `eq_ctl_32g` (Lane
Equalization Control register fields), `dir_eq` (Perform Equalization),
`eq_eval_done` / `eq_eval_fom`. New outputs: `eq_eval_start`,
`eq_eval_preset`, `tx_preset`, `tx_coef`, `eq_status`.

1. **Per-Lane fields.** Every Lane has its own preset and coefficients, so
   the TS symbols 6-9 became per-Lane buses between the LTSSM and
   `pcie_pl_tx` / `pcie_pl_rx`. The ordered set blocks gained the
   128b/130b EQ TS2 (symbol 7 bit 7 set, preset in bits 6:3).
2. **One rate at a time.** Recovery advertises rates only up to the lowest
   rate not yet equalized (equalization_done per rate, cleared in Detect),
   so a Link equalizes 8.0, then 16.0, then 32.0 GT/s, as 4.2.3 expects.
3. **Announcing presets.** In Recovery.RcvrCfg before a change to a rate not
   yet equalized, the Downstream Port sends EQ TS2 (8b/10b, for 8.0 GT/s)
   or 128b/130b EQ TS2 with the Upstream Port's preset from its register.
   The Upstream Port records the preset from eight such TS2 per Lane.
   Recovery.RcvrCfg -> Recovery.Speed needs eight EQ TS2 on all Lanes. At
   128b/130b the 128 TS2 sent after the first one received are not reset
   by EIEOS (only the 8b/10b count of 32 is).
4. **Starting setting.** Recovery.Speed sets start_equalization_w_preset
   and loads the starting preset (Downstream Port: its register field;
   Upstream Port: the preset received, or P4 if none or not supported, with
   Reject Coefficient Values in Phase 0). If the rate was equalized before,
   the kept setting for that rate is loaded instead. Recovery.RcvrLock goes
   straight to Recovery.Equalization when the variable is set.
5. **Phases.** One state, a phase register, and its own timer per phase:
   - Downstream Port: 1 (EC 01b, FS / LF / post-cursor) -> 2 (answer) -> 3
     (ask) -> RcvrLock. With `EQ_PH23` = 0 it goes from Phase 1 to RcvrLock.
   - Upstream Port: 0 (EC 00b) -> 1 -> 2 (ask) -> 3 (answer) -> RcvrLock,
     or 1 -> RcvrLock on eight TS1 with EC 00b.
   - Timeouts (12 / 24 / 32 ms) go to Recovery.Speed with
     successful_speed_negotiation = 0, back to the rate before Recovery.
   - Recovery.RcvrLock -> RcvrCfg now also needs EC 00b in the TS1.
6. **Answering.** Two identical TS1 with this phase's EC hold a request. A
   supported preset (`EQ_TX_SUP`) or legal coefficients (rule 4 of 4.2.3.1:
   pre-cursor <= FS/4, sum = FS, cursor - pre - post >= LF) are applied and
   reflected; otherwise the request is reflected with Reject Coefficient
   Values and the setting is not changed.
7. **Asking.** Each preset of `EQ_TRY` is requested on all Lanes. Once two
   TS1 reflect it (held at least 1 us, at most `EQ_RQ_US`), `eq_eval_start`
   asks the PHY to judge the received signal; `eq_eval_fom` gives a figure
   of merit per Lane. The best accepted preset per Lane (the partner's
   starting preset if none) is requested last and kept. A rejected or
   unanswered preset is never chosen.
8. **Keeping settings.** On leaving Recovery.Equalization the setting in
   use is stored for that rate and loaded again on a later change to it
   without equalizing (for example 5.0 -> 32.0 GT/s after all rates were
   equalized).
9. **Status and redo.** `eq_status` holds the Phase 1/2/3 Successful and
   Complete bits per rate. `dir_eq` (Perform Equalization) at 8.0 GT/s and
   up takes the Downstream Port L0 -> RcvrLock -> Recovery.Equalization; the
   Upstream Port follows on eight TS1 with EC not 00b.
10. **Not done:** coefficient searches (presets only), equalization bypass
    to 32.0 GT/s and No Equalization Needed, precoding, Retimer
    Equalization Extend, Request Equalization / Quiesce Guarantee, the
    Upstream Port's own 128b/130b EQ TS2, and the 1 ms rule for EQ TS2
    seen on only some Lanes.

Lessons:

- Keep the TS symbols 6-9 in the "identical TS" compare: during
  equalization they change while everything else stays the same.
- Separate what is sent in the TS1 (reflected request, reject bit) from the
  setting in use: a rejected request is reflected but not applied.
- Clear the reflection counters when a new request goes out, or an older
  reflection still counted is taken as the answer.
- Read each spec count rule for both encodings: the "no EIEOS in between"
  part of the RcvrCfg TS2 count applies to 8b/10b only.

### D8. PL top

Files: `rtl/pcie_pl_top.v`.
Spec: 3.6.2.1 (DL directs Recovery on REPLAY_NUM rollover; replay timer
held in Recovery / Configuration), 4.2 (layer boundary).

1. **One wrapper, no logic of its own.** `pcie_pl_top` instantiates
   `pcie_pl_ltssm`, `pcie_pl_tx` and `pcie_pl_rx` and wires them as the
   step tests did: TS fields and ordered set requests LTSSM -> TX, ordered
   set reports RX -> LTSSM, rate / scrambler control / LFSR init / lane
   seeds to both, realign and SKP-only deskew to RX.
2. **Ports to the outside**, grouped like the TL and DL tops: DL interface
   (`dl2pl_*` / `pl2dl_*`, the same names as `pcie_dl_top`), lane interface
   (D2), LTSSM directives and Lane Equalization Control values (for the
   registers), the PHY equalization interface, status and error pulses.
3. **DL status signals** come from the LTSSM state: `pl_link_up` = LinkUp,
   `pl_timer_hold` = Configuration or Recovery (codes 5 to 15),
   `pl_link_l0` = L0 or L0s. The DL's REPLAY_NUM rollover pulse
   (`dl_retrain`) is ORed into Retrain Link.
4. **Parameters** pass straight through to the three blocks (port type,
   lanes, rates, N_FTS, timers, equalization, scrambling, buffer sizes).
   NUM_LANES is 1, 2 or 4 for now (TX / RX beat width).

Lessons:

- Build the top only after every block has its own test; the top then
  needs no fixes, and its test checks the layers together (DL over real
  PL with speed changes, equalization, retrain and Hot Reset) rather than
  the blocks again.

---

## Part E: Gen6 (branch gen6/flit-dev)

Spec references in this part are to the PCI Express Base Specification
Revision **6.0**. Scope, decisions D11 to D18 and the step log are in
`doc/architecture.md` §12 and `doc/gen6_audit_and_plan.md`. The VIP has no
Gen6 support, so every step is checked RTL against RTL or against a Python
reference model, with the same self-checking Verilog testbench style.

### E1. x8 and x16 framing (plan step G2)

Files: `rtl/pcie_pl_tx.v`, `rtl/pcie_pl_rx.v`, `rtl/pcie_pl_top.v`
(header); `tb/tb_pcie_pl_tx.v`, `tb/tb_pcie_pl_rx.v`,
`tb/tb_pcie_pl_ltssm.v`, `tb/tb_pcie_pl_top.v` (x8 and x16 copies).
Spec: 4.2.2.3 (128b/130b framing tokens on wide Links), 4.2.4.9 / 4.2.1.2
(8b/10b on wide Links: PAD, STP/SDP Lane rules).

1. **Words of NUM_LANES symbols.** NUM_LANES is now 1, 2, 4, 8 or 16. A
   word holds `NW = NUM_LANES/4` DW slots (one for x1/x2/x4); the TX fills
   all slots of a word in one clock from its own packet buffer (the DL
   side stays 32 bits, decision D13), and the RX beat FIFO (512 deep for
   x8/x16) absorbs the link-rate bursts.
2. **Placement rules for x8 and wider**, enforced by the slot loop:
   STP / SDP only in Lane 4N (a DW slot), at most one STP and one SDP per
   Symbol Time, 8b/10b PAD (K) after an END with no packet following,
   128b/130b IDL after a packet and the next packet in Lane 0 of a later
   Symbol Time, EDS in the last DW of the block.
3. **Own packet buffer.** The TX keeps every queued beat in `pb_mem` with
   a read cursor at the start of the current packet and a length FIFO, so
   a packet is only started when all of it is present (no underrun inside
   a packet at x16).
4. **Deskew** works up to about 2^DSK_AW - 2 Symbol Times of lane-to-lane
   skew; the x8 / x16 tests use skews of 0 to 5.

Test: the four PL tests run x1, x4, x8 and x16. The TX test checks every
token's lane and the STP / SDP / PAD / IDL rules per Symbol Time, with
coverage of PAD at x8 and STP + SDP in one Symbol Time at x16; the RX
test adds overflow checking; the LTSSM and DL + PL top tests train,
change speed, equalize (16 Lanes of presets) and pass data at x8 / x16.

Lessons:

- At x16 one DLLP no longer fills a Symbol Time, so rules that never
  mattered at x4 (two tokens per Symbol Time, PAD fill) need their own
  coverage points, or the test passes without exercising them.
- Lane-indexed expectations in a testbench (here: which Lane's best preset
  is the rejected P7) must be computed, not written for Lane 0 only.

### E2. Flit Mode negotiation (plan step G4)

Files: `rtl/pcie_pl_ltssm.v`, `rtl/pcie_pl_top.v` (pass-through),
`tb/tb_pcie_pl_ltssm.v`. Spec: 4.2.7.3.1 (Flit_Mode_Enabled), Table 4-34
(Data Rate Identifier, Symbol 4), Implementation Note on the 1 0111b
encoding.

1. **One bit out, one bit in.** `FLIT_SUPPORT` (parameter) and
   `flit_dis` (Flit Mode Disable, Link Control 2 bit 13) give Symbol 4
   bit 0 of every TS1 / TS2.
2. **Remember what was sent and what ended Polling.** `fms_hist` is set on
   entry to Polling.Active and cleared if the bit is ever not sent during
   Polling / Configuration; `pc_fms` is the bit in the TS2s that moved
   Polling.Configuration to Configuration (Lane 0).
3. **Decide once.** `flit_mode_active` is set on Configuration.Linkwidth
   .Accept -> Lanenum.Wait with LinkUp = 0 and stays through Recovery;
   Detect clears it, so Hot Reset, Disable and L2 renegotiate.
4. **64.0 GT/s encoding.** 1 0111b is encoded (`rates_upto`) and decoded
   (`common_rate`), but Polling / Configuration advertise at most 1 1111b
   and Recovery at most the next rate to equalize, which stays 32.0 GT/s
   until 64.0 GT/s equalization exists (G13).
5. The transitions are watched in a separate always block (`st_q`), so the
   big state machine is unchanged.
6. **Spec 6.1 recheck.** 1 0111b means "2.5 to 64.0 GT/s": `common_rate`
   expands it before the AND (bit 4, 16.0 GT/s, is 0 in the encoding).
   Once Flit Mode is negotiated L0s is not supported (L0S_EN ignored,
   `l0s_ok`) and N_FTS is Reserved (sent as 0); the LTSSM test checks both
   on the x8 Flit Mode link.

Test: the LTSSM test checks Symbol 4 bit 0 and `flit_mode_active` on both
ports at every link-up: x1 neither port supports Flit Mode, x4 only the
Downstream Port, x8 both (negotiated), x16 both with Flit Mode Disable at
the Upstream Port. Hot Reset, Disable and L2 re-trainings repeat the
check.

### E3. Flit CRC and FEC (plan step G5)

Files: `rtl/pcie_fl_crc.v`, `rtl/pcie_fl_fec_enc.v`, `rtl/pcie_fl_fec_dec.v`,
`rtl/pcie_fl_tab.vh` (generated), `scripts/gen_flit_vectors.py`,
`tb/tb_pcie_fl_crc_fec.v`, `tb/vectors/pcie_fl_vectors.vh` (generated).
Spec: 4.2.3.3, 4.2.3.4.3, 4.2.3.4.4, Appendix J and K.

1. **Reference model first.** `scripts/gen_flit_vectors.py` builds the CRC
   from its definition: GF(2^8) with x^8+x^5+x^3+x+1, g(x) = (x+a)..(x+a^8).
   The script asserts the g(x) coefficients printed in 4.2.3.4.3
   (a^172, a^116, a^186, a^172, a^195, a^134, a^199, a^36). The conventions
   that are not obvious from the text: flit byte 0 is the highest-degree
   message coefficient, bit b of a byte is the a^b coefficient, and CRC0
   (byte 242) is the x^0 coefficient of the remainder. With those, all 1936
   columns equal the Appendix K generator matrix (checked once against the
   matrix in the spec, column by column).
2. **CRC as a linear map.** The CRC of a flit is the XOR of one 64-bit
   column per set bit. The script writes the 1936 columns into
   `pcie_fl_tab.vh` as a `case` function (`fl_crc_col`), so the RTL is a
   plain XOR tree and needs no GF arithmetic.
3. **FEC** (`pcie_fl_fec_enc`): three groups, flit byte i is group i % 3,
   offset i / 3; groups 1 and 2 pad byte 83 with 00h. Check byte
   B84 = sum Bi * a^(84-i) over GF(2^8) with 0x1D (bit b weighs
   a^(84-i+b), table `fl_alpha`), parity B85 = XOR. Bytes 250..255 are
   ECC1[0], ECC2[0], ECC0[0], ECC1[1], ECC2[1], ECC0[1].
4. **FEC decoder** (`pcie_fl_fec_dec`) follows Figure 4-39 / Appendix J.4:
   re-encode, syndromes, both non-zero -> column
   84 - ((log check - log parity) mod 255) (table `fl_log`), column >= 84
   is uncorrectable, else XOR the parity syndrome into that byte. Group 1/2
   column 83 (the pad byte) counts as a single error with nothing to
   correct, as in the appendix. The CRC check on the corrected bytes
   decides whether the flit is valid.
5. **Byte order on every flit bus:** byte 0 in bits [7:0] (link order, the
   same as the PL word stage).

Test (`tb_pcie_fl_crc_fec`): 24 model vectors (all-0, all-1, random) for
CRC and ECC bytes; clean decode; one bad byte per group corrected; two bad
bytes in one group rejected by the CRC; every byte position 0..255
corrupted in turn and corrected with the right group flagged.

Lessons:

- Derive the code from the polynomial, then prove the conventions against
  the spec's own matrix or vectors before writing RTL. The text alone does
  not say which end of the flit is the high-degree term.
- A linear code needs no arithmetic in RTL: a generated column table is
  smaller to review and matches the spec matrix one to one.

### E4. Flit TX assembler (plan step G6)

Files: `rtl/pcie_fl_tx.v`, `rtl/pcie_fl_tlp.vh` (generated by
`scripts/gen_fm_tlp_tab.py` from Table 2-5), `tb/tb_pcie_fl_tx.v`.
Spec: 4.2.3.4.1 (TLP bytes), 4.2.3.4.2 (DLP bytes, Tables 4-16/4-17),
2.2.1.2 (Flit Mode TLP grammar, NOP TLP).

1. **Store and forward in, whole flits out.** In Flit Mode there are no
   framing tokens and no gaps: once the link is in L0 a flit follows a flit.
   So a TLP is only started when all of it is in the input buffer, and a
   flit is closed with NOP DWs when nothing complete is waiting.
2. **Close late, but never too late.** Closing as soon as the input is empty
   wastes flits; closing only when the output is empty leaves a gap if a TLP
   is started at that point. The assembler waits at a TLP boundary only
   while the output still holds more words than it needs to fill the rest
   of the flit (`out_rem > ceil((59 - fill)/CW) + 2`).
3. **NOP is all zeros.** A Flit Mode NOP TLP is Type 00h with every other
   field Reserved, so "fill with NOPs" is "leave the cleared buffer as is";
   filling always runs to the end of the half or flit, which also meets the
   "NOPs up to the next 4DW boundary" rule.
4. **8 TLPs per flit half** counts partial TLPs: a TLP continued from the
   previous flit counts in half 0, one crossing DW 32 counts in half 1.
5. **DLP and retry hooks.** Replay Command and Sequence Number are inputs
   read in the clock of `fin`, so the retry logic (G8) decides them; it
   also gets `fin_kind` and the TLP bytes for its retry buffer and can
   substitute a stored flit with `rpl_sel`. With no DLLP the DLP2-5 bytes
   are 0, the NOP2 DLLP; an IDLE Flit is then 256 zero bytes.
6. **Width.** Output words are `4*NW` bytes (the PL TX word); the
   assembler copies `NW` DWs per clock so it keeps up with x8 and x16.

Test (`tb_pcie_fl_tx`): x1, x4, x8 and x16 units. Each flit is decoded
by the testbench on its own (FEC decoder, CRC, DLP fields, a walk of the
TLP bytes with the Table 2-5 size decode) and compared byte for byte with
the TLPs sent; no gap in the flit stream; IDLE, NOP, Payload and replayed
flits; DLLP payloads; a phase with tlp_hold so short TLPs hit the 8 per
half limit.

Lessons:

- Model the flit with the same size decode the receiver will use; the
  testbench walk found the boundary rules before any RX logic existed.
- Pace the test link like the real one (x1 takes a word every 4 clocks):
  fixed wait times that work at x16 are far too short at x1.

### E5. Flit RX: check and TLP extraction (plan step G7)

Files: `rtl/pcie_fl_rx.v`, `tb/tb_pcie_fl_rx.v`.
Spec: 4.2.3.4.2 (valid flit), Tables 4-16/4-17, 4.2.3.4.3/4, 2.2.1.2.

1. **Decide the flit as a whole.** The 256 bytes are collected (`fi_sof`
   re-aligns), then one clock does FEC correction, the CRC of the corrected
   bytes and the DLP decode. Valid = CRC match, no ECC group uncorrectable,
   Flit Usage not Reserved.
2. **Report, then deliver.** Every flit gives one `rpt_*` report; the retry
   logic answers in the same clock with `deliver`. Only delivered flits
   reach the TLP path, so the TLP walk always sees the flits in order and
   its "DWs left of the current TLP" state stays correct across flits.
3. **Walk once, read slowly.** The 59-DW walk (Table 2-5 size decode,
   NOPs dropped, prefixes kept with the next TLP) is done when the flit is
   written to the flit FIFO and stored as keep / last masks. The reader then
   only needs a find-next-set-bit over the keep mask, one DW a clock.
4. **The rate gap is explicit.** At x8 / x16 the link brings more than one
   DW a clock; the FIFO absorbs bursts and `err_ovf` reports a loss. In
   the full design, Flow Control credits bound what can arrive.

Test (`tb_pcie_fl_rx`): TX -> error injection -> RX at x1/x4/x8/x16.
Single bad bytes in 1 to 3 ECC groups (corrected, delivered); two bad bytes
in one group of NOP / IDLE flits (reported invalid); every TLP byte exact
with `rx_last` placement, Local TLP Prefixes, all DLP fields, random
`rx_ready` stalls, no overflow.

### E6. Flit retry (plan step G8)

Files: `rtl/pcie_fl_retry.v`, `rtl/pcie_fl_tx.v` (`nop_force`),
`tb/tb_pcie_fl_retry.v`. Spec: 4.2.3.4.2.1 and 4.2.3.4.2.1.1 to .7, Base
Spec 6.1 text (it clarifies the 6.0 Ack / Nak / Discard pseudo-code).

1. **Write the spec's variables as registers, with their names.**
   NEXT_TX_FLIT_SEQ_NUM, ACKD_FLIT_SEQ_NUM, TX_ACKNAK_FLIT_SEQ_NUM,
   IMPLICIT_RX_FLIT_SEQ_NUM, NAK_SCHEDULED, NAK_WITHDRAWAL_ALLOWED and the
   rest map one to one (`next_tx`, `ackd`, `tx_acknak`, `implicit`, ...),
   so every rule can be checked against the text.
2. **Sequence numbers live in 1..1023 with 1023 = 0 (mod 1023).** `inc`,
   `dec` and `msub` (difference mod 1023) are the only arithmetic used; the
   reset values 1023 / 3FFh then mean "nothing yet" without special cases.
3. **Decide, then update.** The Replay Command and Sequence Number of the
   next flit, `rpl_sel` and `nop_force` are combinational from registers;
   `pcie_fl_tx` reads them in the clock of `fin`. The receiver side
   (IMPLICIT update, then the Ack / Nak / Discard pseudo-code of
   4.2.3.4.2.1.5) is one combinational block that also gives `deliver`.
   One clocked block applies the transmitted flit, then the received
   Ack / Nak (purge, Nak Ignore, Replay Schedule Rule 1), then the replay
   pointer clamp, in that order.
4. **TX Retry Buffer as a FIFO.** Flits are stored in sequence order, so
   an Ack of N pops `(N - ACKD) mod 1023` entries and a replay starts at
   offset `(TX_REPLAY - (ACKD + 1)) mod 1023` from the head.
5. **Standard Nak only.** No RX Retry Buffer; a received Selective Nak is
   answered with a Standard Replay.

Bugs found by the test, and the rule behind each:

- The "at least 3 Nak Flits" condition (CONSECUTIVE_TX_NAK_FLITS 0 or > 2)
  is a Normal Flit Exchange rule. Applied in the Sequence Number
  Handshake, where one Nak follows every three Explicit flits, a scheduled
  replay can never start and both ports deadlock.
- Under the 6.0 text, a Nak scheduled with nothing left to replay was
  cleared only by an Explicit Payload Flit, so an idle Link could stay in
  the Sequence Number Handshake. Spec 6.1 clears it with an Explicit NOP
  Flit carrying NEXT_EXPECTED - 1. The RTL now follows the 6.1 pseudo-code
  (also: discard everything until a non-IDLE Explicit flit arrives; Flit
  Discard 2 in every phase; no three-Nak minimum once NAK_SCHEDULED is
  cleared), and the test checks the handshake completes on an idle Link
  (open question 6 in `doc/gen6_audit_and_plan.md`, resolved).

Test (`tb_pcie_fl_retry`): two complete flit stacks joined by a link model
with latency, at x2, x4 and x16. IDLE Flit Handshake into L0; random TLPs
both ways from the Sequence Number Handshake on; uncorrectable flits of
every kind (Payload included), correctable flits; two link drops with
Recovery (flits in flight lost); a one-way blackout that only a Replay
Timeout can repair; Recovery on REPLAY_NUM rollover or handshake timeout.
Every TLP must arrive once, in order, byte exact; no Data Link Protocol
Error; both ports end in Normal Flit Exchange with empty retry buffers.

Lessons:

- A Verilog task is static: two `initial` blocks calling the same task
  share its variables. Give each concurrent sender its own task (a task
  inside a generate block is one copy per instance).
- Do not index a net array that generate blocks drive through ports with a
  variable; select with constants per side.

### E7. Data Link Layer in Flit Mode (plan step G9)

Files: `rtl/pcie_fl_dl.v` (new), `rtl/pcie_dl_fc.v`, `rtl/pcie_dl_dllp.v`
(`flit_mode` input), `scripts/gen_fm_tlp_tab.py` (FC Type column),
`tb/tb_pcie_fl_dl.v`. Spec 6.1: 3.3, 3.4, 3.4.1 (Table 3-3), 3.5 (Table
3-5, Figures 3-8 to 3-11), 3.6.1.1, 3.6.2.3, 4.2.3.4.2 (Tables 4-17,
4-18).

1. **Reuse the DL blocks, add a mode input.** The DLCMSM is unchanged
   (Feature exchange is required with Flit Mode). `pcie_dl_fc` and
   `pcie_dl_dllp` get `flit_mode`; with it at 0 they behave exactly as
   before (the existing DL tests are the proof). The flit-mode DL top
   `pcie_fl_dl` instantiates them with `flit_mode = 1` around the flit
   blocks (decision D19).
2. **One VC means Table 3-3 rows 3 and 4.** Dedicated credits are
   advertised [Zero], every credit is Shared, an InitFC set is six DLLPs.
   TLPs are sent on Shared credits only, so no Flit Mode Local TLP Prefix
   is ever needed.
3. **Value 0 is not "infinite" any more.** In Flit Mode the scale tells:
   00b [Infinite.3], 01b [Zero], 10b [Merged]. Infinite types must be
   advertised with scale 00b.
4. **DLLPs are best effort.** A DLLP lost with its flit is not replayed.
   InitFC, Feature and periodic UpdateFC DLLPs repeat, so the test checks
   at the end that every CREDIT_LIMIT equals the partner's
   CREDITS_ALLOCATED (in units of the partner's scale).
5. **One DLLP slot per flit.** The DLP arbiter is combinational and is read
   in the clock of `fin`; `dllp_take` is the "done" for the chosen source.
   Optimized_Update_FC (P releases) and UpdateFC take turns when both are
   due.
6. **Credit check on the RX TLP stream.** The FC Type comes from Table 2-5
   (`fm_fc_type`, now generated with the sizes). The decision is taken on
   the first DW and held (`cr_done` / `ovf_q`) while the TL back-pressures,
   so a TLP is counted once.

Test (`tb_pcie_fl_dl`, x2 / x4 / x16): Configuration.Idle into L0, DL_Feature
and DL_Init carried in DLP 2..5, a link down / up cycle (FC init again),
small credits with scale 01b on one side and 10b on the other (one side has
infinite Completion credits), TL gates in front of both DLs, sinks with
random back-pressure and late credit release, flit errors and two
Recoveries. Every TLP arrives once and in order; no Receiver Overflow, FCPE
or Data Link Protocol Error; the gates blocked and both UpdateFC and
Optimized_Update_FC were received; the final limits match the partner's
allocations.

Lessons:

- **DL_Up must not drop on the way to DL_Active.** `pcie_dl_fc` lowers
  `fc_init2` in the clock it raises `fc_done`, and the DLCMSM leaves DL_Init
  one clock later, so `dl_up = st_init && fc_init2` had a one-clock gap. The
  TL gate resets CREDITS_CONSUMED on `!dl_up`, so a TLP granted in FC_INIT2
  was forgotten and the gate later overran the partner (x16 Receiver
  Overflow, about 10 TLPs after it). Fix: `fc_init2 || fc_done`. A unit test
  that raises `fc_done` while `fc_init2` is still high cannot see this:
  drive handshakes the way the real neighbour block does.
- VCS rejects a task declared inside a `generate for` loop (Icarus accepts
  it): inline the per-side sender instead.

- In a testbench, `req = 1; while (!grant) ...` reads `grant` before the
  continuous assignment has followed `req`: the loop waits one extra
  clock, during which the gate already consumed the credits, and they are
  consumed twice. Step past the update (`#0.1`) before testing `grant`.
- DL_Up rises on entry to FC_INIT2, before FC init is complete: checks
  that depend on FC_INIT2 need a few clocks after DL_Up.
- With scale 10b, credits are returned in units of 4: a limit can be up to
  3 below the partner's allocation and that is correct.

### E8. TLP header converter (plan step G10)

Files: `rtl/pcie_tl_flit_hdr.v` (new), `tb/tb_pcie_tl_flit_hdr.v`. Spec 6.1:
2.2.1.2 (Figure 2-6, Table 2-5 Translation Rule, Table 2-6 and Figures 2-7
to 2-11 for OHC-A), 2.2.4 (Figures 2-18, 2-19, 2-24, 2-25), 2.2.5.2,
2.2.7 (Figures 2-39 to 2-42), 2.2.8 (Figure 2-44), 2.2.9.2 (Figure 2-76).

1. **Where fields move.** DW0 loses Fmt / T9 / T8 / TH / TD / EP / AT and
   gains OHC[4:0] and TS[2:0]; Attr stays {IDO, RO, NS}. Requests: Tag[13:0]
   and EP in DW1, AT in bits [1:0] of the last address DW. Completions:
   LA[6] in DW1, LA[5:2] + Byte Count in DW2, Status + LA[1:0] in OHC-A5.
   Messages: EP in DW1 bit 15.
2. **OHC-A is conditional.** Memory requests carry OHC-A1 only when the
   byte enables are not the default (1st DW BE 1111b, Last DW BE 1111b for
   Length >= 2); IO always OHC-A2, Configuration always OHC-A3;
   Completions OHC-A5 when the status is not SC or LA[1:0] != 0. The RX
   side applies the same defaults when OHC-A is absent.
3. **One type changes value.** 32-bit MRd is 00h in Non-Flit Mode and 03h in
   Flit Mode (00h is NOP); every other translated type keeps its code.
4. **14-bit Tags with a 10-bit TL.** The converter queues Tag[13:10] per
   received Non-Posted request and puts it back into the Completion that
   matches Requester ID and Tag[9:0]; entries whose request got no
   Completion are skipped, and a full queue drops its oldest entry rather
   than stall RX.
5. **Discarded TLPs still return credits.** The DL counted them (G9), so
   the converter releases them on `fc_rel_*`, merged with the TL's stream.

Test (`tb_pcie_tl_flit_hdr`): golden vectors written from the figures in
both directions; 3000 random TLPs Non-Flit -> Flit -> Non-Flit with
back-pressure (each TLP on the Flit Mode side has the size
`fm_tlp_dws` gives and OHC-A exactly when required); OHC-B / E and
trailer stripping; UIO / Reserved / Local / NOP discards with the release
counts; the Tag queue; pass-through; `pcie_tl_ep` behind the converter
answering Flit Mode CfgWr0 / CfgRd0 / MWr / MRd with correct Completions.

Lessons:

- The Completion Tag is in DW2 [15:8], not DW1 (DW1 holds Status, BCM and
  Byte Count there). The golden CplD vector caught this at once; random
  round trips alone would not, because the same wrong field is read back.
- A queue that only the other direction drains can deadlock a one-sided
  test (or a TL that never completes): let it drop the oldest entry.

### E9. PL Data Stream in Flit Mode (plan step G11)

Files: `rtl/pcie_pl_tx.v`, `rtl/pcie_pl_rx.v`, `rtl/pcie_pl_ltssm.v`,
`rtl/pcie_pl_top.v`, `rtl/pcie_fl_dl.v` (changed), `tb/tb_pcie_pl_flit.v`
(new), `tb/tb_pcie_pl_ltssm.v` / `tb_pcie_pl_tx.v` / `tb_pcie_pl_rx.v` /
`tb_pcie_pl_top.v` (new ports tied or wired). Spec 6.1:
4.2.1 (Data Stream definition), 4.2.3.2, 4.2.3.3 (Tables 4-10 to 4-14),
4.2.3.4.5 (Table 4-21), 4.2.7.3.6 / 4.2.7.4.5 (Configuration.Idle /
Recovery.Idle), 4.2.8.1 (SDS then Control SKP), 4.2.8.5 (SKP formats and
Data Parity in Flit Mode).

1. **Reuse the word stage.** A flit word (4*NW bytes, byte 0 in [7:0]) has
   the same shape as a PL TX word, so byte i of a flit lands on Lane i mod
   N, Symbol i div N with no new striping logic; x1 / x2 already show a
   word over 4 / N clocks. Flit Mode only changes what is loaded (flit
   words, no tokens) and where ordered sets may go.
2. **Ordered sets only between flits.** 8b/10b: a due SKP or a requested
   set (TS1 for Recovery, EIOS) waits for the flit boundary; the RX treats
   a COM on Lane 0 as an ordered set only at a flit boundary. 128b/130b:
   a fixed slot every Table 4-21 flits carries SKP (Standard / Control in
   turn), EIOS, or EIEOS + SKP for Recovery; the SKP timer is stopped in
   the stream. Flits are a whole number of 128b/130b blocks at every width,
   so slots fall on block boundaries.
3. **Start of the stream.** 8b/10b: right after the last TS2.
   128b/130b: SDS, then a Control SKP (also at 8.0 GT/s), then Data Blocks;
   the RX starts its flit byte count after that SKP block and treats a Data
   Block right after SDS as a Framing Error.
4. **L0 entry counts flits.** `rx_sym` / `rx_idle` and `tx_idle_sym` pulse
   once per flit (IDLE Flit = 256 zero bytes), and the LTSSM needs 2
   received / 4 sent instead of 8 / 16 Symbol Times.
5. **Never cut a flit.** The PL sends an IDLE Flit itself when no flit
   waits at a boundary, and `pl_flush` (the flit DL drops what it holds)
   waits until the TX has ended its stream at a flit boundary.

Test (`tb_pcie_pl_flit`): x1, x2, x4, x8, x16, each two `pcie_pl_top`
(FLIT_SUPPORT = 1, Downstream / Upstream Port) with a `pcie_fl_dl` on
top, a skewed lane channel and an equalization model. Train in Flit Mode
to DL_Active, random TLPs both ways at 2.5 GT/s, then while the Link
changes speed to 5.0, 8.0, 16.0 and 32.0 GT/s (equalization at each
128b/130b rate), and through a retrain at 32.0 GT/s. Every TLP is checked
once, in order, byte exact. On the lanes (A -> B, Lane 0 after the
scrambler): 8b/10b runs of data Symbols are whole flits; 128b/130b runs of
Data Blocks between Ordered Set Blocks equal the Table 4-21 interval.
`tb_pcie_pl_ltssm` x8 (Flit Mode negotiated, no flit layer) now runs on
PL-made IDLE Flits through every LTSSM phase.

Lessons:

- The LTSSM started `sds_ph` past the Control SKP below 16.0 GT/s (right
  for Non-Flit Mode). In Flit Mode the first step is SDS at every
  128b/130b rate, so at 8.0 GT/s the SDS was skipped and the partner never
  started its stream. Only the 8.0 GT/s step showed it; 16.0 and 32.0
  passed.
- `pl_flush` on the L0 exit edge cut the flit the PL was still sending
  (TX underrun at every Recovery entry). The flush has to follow the end of
  the Data Stream, not the state change.
- The flit DL also flushed its RX on `pl_flush`. With a real PL the partner
  is often still in L0 and streaming when this side leaves L0, so the flush
  cut a received flit; the next flit (implicit sequence number) was then
  taken as the lost one and its TLPs were delivered in the wrong place
  (x1, retrain at 32.0 GT/s). The RX needs no flush: streams end on flit
  boundaries and `fi_sof` re-aligns the collector. `pcie_fl_dl` now
  flushes the TX only. The old link model in `tb_pcie_fl_dl` cut flits
  abruptly and hid this.
- A lane checker that starts in the middle of a TS counts its tail as data:
  sync it on the first COM.
- At x8 / x16 the flit RX FIFO overflowed and TLPs were lost when the
  test advertised 40 header credits against an 8-flit FIFO. The FIFO holds
  whole flits and a flit may carry one small TLP, so 2^FF_AW must cover
  the header credits advertised (D13); the test now uses FF_AW = 6.

### E10. 64.0 GT/s, 1b/1b (plan step G12)

Files: `rtl/pcie_pl_rx1b.v`, `tb/tb_pcie_pl_1b.v` (new);
`rtl/pcie_pl_os_tx.v`, `rtl/pcie_pl_os_rx.v`, `rtl/pcie_pl_scr128b.v`,
`rtl/pcie_pl_tx.v`, `rtl/pcie_pl_rx.v`, `rtl/pcie_pl_top.v`,
`rtl/pcie_defines.vh`, `tb/tb_pcie_pl_scr.v` (changed). Spec 6.1: 4.2.3.1
(1b/1b, scrambling, Gray coding, ordered set blocks, alignment), 4.2.3.2
(ordered sets in a Flit Mode stream), Tables 4-28, 4-33, 4-38, 4-43,
4-54, 4-55, 4.2.5.7 (SDS sequence), 4.2.8.3 (SKP and Data Parity),
Table 4-21 (1b/1b intervals).

1. **Keep the block machinery, translate at the edge.** Inside the PL a
   64.0 GT/s ordered set or 16-byte stretch of the stream is still a
   "block" with block_start and a sync header kind; only the wire lacks
   them. On RX one module per lane (`pcie_pl_rx1b`) recovers the blocks and
   puts the 128b/130b markers back, so deskew, descrambler, ordered set
   parser and flit collector need almost no change. Flits are a whole
   number of 16-byte stretches per lane at every width, so slots fall on
   block boundaries.
2. **Classify with a 16-byte window.** The front end delays every lane by
   16 bytes and decides when byte 0 of a block is the oldest byte, with
   the whole block in view: 5 of 8 aligned bytes plus Symbol 0 or 8 for
   EIEOS / EIOS / SKP, 4 good B1h C6h C6h C6h sets over the SDS pair, TS
   identifier in Symbol 0 or 8. It hands on canonical forms (EIOS as 66h,
   EIEOS pattern, SDS as E1h / 87h) so a set received with errors looks
   clean downstream.
3. **Variable SKP length.** The receiver accepts 24 to 56 bytes in 8-byte
   chunks. The front end drops the SKP chunks and emits one 16-byte
   128b/130b-style Control SKP over the SKP_END and payload chunks, with
   the majority of the four Port Parity copies. The LFSR does not move
   over a SKP on either side, so dropping bytes keeps TX and RX in step.
4. **The stream follows the schedule.** There is no sync header to say
   "ordered set here": once Locked (after SDS sequence + Control SKP) the
   front end counts 2 x Table 4-21 flits and checks the next chunk for
   SKP / EIOS / EIEOS; anything else is a framing error.
5. **Gray coding sits around the scrambler.** TX: scramble, take the Data
   Parity, then Gray code; RX: Gray decode, take the parity, descramble.
   Gray coding of a bit pair (P1 = G1, P0 = G1 ^ G0) is its own inverse.

Test (`tb_pcie_pl_1b`): `pcie_pl_tx` -> lanes (bytes only, per-lane skew,
byte-error injector, byte slip) -> `pcie_pl_rx` at 64.0 GT/s for x1, x4,
x16, ordered sets requested by the test: alignment, TS1/TS2 fields,
TS1 / EIEOS / EIOS / SKP with bit errors, SDS sequence with a broken set,
Flit Mode stream with slot SKPs (3 bad bytes, one parity copy flipped: no
error; three copies flipped: parity mismatch on every lane), stream end on
EIEOS, framing error at a slot and recovery, byte slip and realign on
EIEOS. Flits carry their number and a pattern; every one is checked.

Lessons:

- The TX scrambler picks the block kind from Symbol 0. The 1b/1b SKP starts
  with F0h, not AAh / 99h, so it was scrambled as "other ordered set" and
  the LFSR advanced 40 bytes on TX only; everything after the first SKP
  descrambled wrong. Every new ordered set encoding needs its kind in the
  scrambler too.
- A window that moves only when a byte arrives holds the last block back
  when the lanes stop (the test's ordered set gaps; on a real link the
  EIOS before Electrical Idle). Once a block is classified its bytes must
  drain without new input.
- The deskew FIFO (8 entries) handles a skew of 6 Symbol Times, not 7:
  the early lane writes one more byte while the late lane's marker reaches
  its FIFO head.

### E11. Speed change and equalization to 64.0 GT/s (plan step G13)

Files: `rtl/pcie_pl_ltssm.v`, `rtl/pcie_pl_os_tx.v`, `rtl/pcie_pl_os_rx.v`,
`rtl/pcie_pl_scr128b.v`, `rtl/pcie_pl_rx1b.v`, `rtl/pcie_pl_tx.v`,
`rtl/pcie_pl_top.v`, `rtl/pcie_defines.vh`; tests `tb/tb_pcie_pl_1b.v`
(step H), `tb/tb_pcie_pl_flit.v` (64.0 GT/s), port updates in
`tb_pcie_pl_ltssm`, `tb_pcie_pl_top`, `tb_pcie_pl_tx`, `tb_pcie_pl_rx`,
`tb_pcie_pl_os`. Spec 6.1: 4.2.4 (Table 4-22), 4.2.5 (Matching Link and
Lane Numbers for 1b/1b Encoding), Tables 4-28 / 4-29 (TS1/TS2 and TS0 at
1b/1b), 4.2.3.1.2 / 4.2.3.1.3 (half scrambling, Gray code), 4.2.5.2
(EIEOSQ at 64.0 GT/s), 4.2.7.4.2 (Recovery.Equalization, Table 4-51),
4.2.7.4.5 (8 IDLE Flits at 1b/1b).

1. **One equalization engine, many encodings.** The LTSSM's phase logic,
   request / reflect handshake and preset search were written against the
   128b/130b TS1 fields (symbol 6 EC / preset / Use Preset, symbols 7-9
   coefficients and Reject). At 1b/1b the same fields sit in TS1
   Equalization Bytes 0-3 or in a TS0 with only odd bits used. The
   generator and parser translate at the edge, so the LTSSM changes are
   small: which ordered set to send (TS0 / TS1) and what to wait for.
2. **Table 4-51 is about who switches when.** TS0 is NRZ (levels 0 / 3) so
   a receiver that is not yet tuned for PAM4 can follow it. Each Port
   switches its own TX to TS1 only after it has seen the partner ready:
   the DSP in Phase 2 after two TS0 with EC 10b, the USP in Phase 3 after
   two TS1 with EC 11b. The responses (with Reject) are always TS1.
3. **Half scrambling.** Scramble all 8 bits, then copy each odd bit into
   the even bit below it; no Gray code. The receiver Gray decodes and
   descrambles as for any byte; the odd bits come out right whatever the
   even bits do, so the parity check and the fields use the odd bits only
   (mask AAh).
4. **A TS0 is not a TS1.** It has no Data Rate Identifier and no Link /
   Lane numbers: the LTSSM must not take a Data Rate Identifier or a
   "TS1 / TS2 received" from it, must not reset the TS counters on it
   (it is a training set, not "another ordered set"), and keeps it apart
   in the consecutive check (TS kind is part of the compared value).
5. **Symbols 1-4 change meaning with the state.** Configuration and Hot
   Reset carry Link / Lane numbers; Recovery.RcvrCfg the Link number and
   EQ Bytes 1-3; Recovery.RcvrLock / Equalization EQ Bytes 0-3. The
   receiver reports both readings and the LTSSM uses the one for its state.

Test: `tb_pcie_pl_1b` step H sends the Recovery form of TS1 and TS0 in the
Phase 1 (FS / LF / preset), Phase 2 (preset request) and Phase 3
(coefficients) layouts and checks the decoded fields, one TS0 with its
first half broken. `tb_pcie_pl_flit` trains two full stacks from 2.5 to
64.0 GT/s at x1 to x16 with TLPs both ways, equalizes at 64.0 GT/s with
the receiver evaluation model, retrains at 64.0 GT/s, and counts the TS0
and TS1 (EC 1xb) seen at 64.0 GT/s on both sides.

Lessons:

- Reuse beats a second state machine: keeping the 128b/130b field layout
  inside the LTSSM made 64.0 GT/s equalization pass on the first full-link
  run.
- Any new ordered set kind needs a decision in every place that sorts
  ordered sets: scrambler mode, front end identifier list, parser,
  "valid TS" and "other ordered set" in the LTSSM, Data Rate Identifier
  capture, EIEOS interval count.
- Coverage counters matter when a test passes first time: they show the
  TS0 to TS1 switch happened (and the right side received what).

### E12. Gen6 configuration registers (plan step G15)

Files: `rtl/pcie_tl_ep_cfg.v`, `rtl/pcie_tl_ep_core.v`, `rtl/pcie_tl_ep.v`,
`ral/ralf/pcie_cfg.ralf`; tests `tb/tb_pcie_tl_ep_cfg.v` (new, in
`sim/run_tl_dl_tests.csh`), `ral/tests/pcie_ral_rtl_gen6_test.sv` with
`ral/sim/run_ral_rtl_gen6_test.sh` (new), `ral/tests/pcie_ral_smoke_test.sv`
(extended list); port hookups in `tb_pcie_tl_ep_dl_if`, `tb_pcie_tl_flit_hdr`.
Spec 6.1: 7.5.3.2 (Flit Mode Supported, bit 15), 7.5.3.6 (Max Link Speed
0110b), 7.5.3.7 (Flit Mode Disable, bit 13), 7.5.3.18 (Supported Link Speeds
Vector bit 5 = 64.0 GT/s), 7.5.3.19 (Target Link Speed), 7.5.3.20 (Flit Mode
Status, bit 10), 7.7.7 (Physical Layer 64.0 GT/s Extended Capability,
Tables 7-85 to 7-89), 7.7.9 (Device 3 Extended Capability, Tables 7-107 to
7-110).

1. **The RALF is the map, the RTL is a subset.** The RALF already placed
   AER at 0x100 and a chain up to the VSEC at 0x260, none of which the RTL
   has. The Gen6 blocks go after the VSEC (0x2A0, 0x2C0) so the RALF chain
   only gains a tail, and the RTL starts its own chain with a Null
   capability (ID 0000h, version 0) at 0x100 that points to 0x2A0. When a
   later step implements AER, it replaces the Null capability and nothing
   else moves.
2. **Capabilities follow the parameters.** Physical Layer 64.0 GT/s exists
   only with `MAX_LINK_SPEED` = 6, Device 3 only with `FLIT_SUPPORTED`, and
   with neither 0x100 reads 0 (the "no extended capabilities" encoding).
   64.0 GT/s without Flit Mode is illegal (7.5.3.7: disabling Flit Mode
   disables 64.0 GT/s), so it stops elaboration like `pcie_param_check`.
3. **Config space holds no link state.** Flit Mode Status, the 64.0 GT/s
   equalization status and the Link Width come from the PL as inputs; Flit
   Mode Disable and Target Link Speed leave as outputs. The register block
   does not decide anything, so G16 only wires ports. The LTSSM's
   `eq_status[15:12]` already has the spec's bit order {P3, P2, P1,
   Complete}.
4. **Read Table 7-109 before hardwiring.** L0p is deferred, but Device
   Control 3 L0p Enable (default 1b) and Target Link Width (default 111b,
   RsvdP only without Flit Mode) are plain RW. They are stored and do
   nothing; hardwiring them to 0 would fail a register test against the
   spec defaults.
5. **Initial Link Width is sticky by meaning.** It reports the first
   training, so it is captured once (first legal non-zero `link_width`) and
   only `rst_sticky` clears it; DL_Down (the TL reset of an Upstream Port)
   keeps it.

Tests: `tb_pcie_tl_ep_cfg` runs three instances (64 GT/s with Flit Mode,
Gen5 without, x4 with a non-default EQ preset) and checks reset values,
masks and outputs, the extended list walk, status inputs, write
protection, Device Control 3, the Initial Link Width capture / hold /
clear and unimplemented space. `pcie_ral_rtl_gen6_test` runs the
generated RAL model against the RTL through a frontdoor on the register
port: reset values, all-ones and all-zeros writes with `mirror(UVM_CHECK)`
on the 17 Gen6 registers (other fields of the shared PCI Express
capability registers excluded from the compare), and the status inputs
read through the model's field names. Both were checked with mutations
(Link Control mask, 64.0 GT/s Status bit, Device Control 3 reset): they
fail.

Lessons:

- A RAL test against a mock built from the same RALF only proves the model
  is self-consistent. Run the model against the RTL, even for a subset, to
  catch the RTL and the RALF drifting apart.
- Exclude fields from the compare (`set_compare(UVM_NO_CHECK)`) instead of
  leaving registers out: the registers the Gen6 bits share with older,
  partly implemented fields are still covered.
- Check what a docs-only commit changed: the G13 commit had replaced
  `rtl/README.md` with a copy of `ral/README.md`; G15 restores it from
  b848114 and adds the G13 and G15 rows.

### E13. Full-stack top (plan step G16)

Files: `rtl/pcie_link.v` (new), `rtl/pcie_top.v` (new), `rtl/pcie_pl_ltssm.v`
(Polling.Configuration fix); test `tb/tb_pcie_top.v` (new, in
`sim/run_tl_dl_tests.csh`). Spec 6.1: 1.5 (layers), 2.9.1 (DL_Down resets
the TL), 4.2.6.3.2 (Polling.Configuration), 4.2.7.3.2 / 4.2.7.1.1 (Flit Mode
set in Configuration, cleared in Detect), 7.5.3.18 to 7.5.3.20, 7.7.7, 7.7.9.

1. **Split the stack where a testbench needs it.** `pcie_link` is the whole
   Port below the TL (header converter, both DLs, PL) with a `PORT_TYPE`
   parameter; `pcie_top` only adds `pcie_tl_ep` and the config sidebands.
   The Root Port side of the test is a second `pcie_link` driven by a
   requester model, so there is no RC config space to write first.
2. **Both DLs, one bit selects.** `flit_mode_active` changes only while
   LinkUp = 0, so both DLs are DL_Inactive at that moment. The unselected DL
   never sees `pl_link_up` and stays DL_Inactive; its inputs from the PL and
   the converter are gated with the mode bit, and the outputs to the TL are
   muxed. The header converter takes the same bit (pass-through in
   Non-Flit Mode). No extra state machine.
3. **Rate and speed codes differ by one.** The PL's `rate` (0 = 2.5 GT/s)
   is the spec's speed code minus 1 (1 = 2.5 GT/s). Convert at the top:
   Current Link Speed = rate + 1, `target_rate` = Target Link Speed - 1 (0
   read as 2.5 GT/s). The test reads Link Status at every rate, so an off-by-one
   fails.
4. **Test what only the full stack shows.** The x4 copy runs enumeration and
   the Gen6 register reads through the Link, memory traffic during every speed
   change up to 64.0 GT/s, a retrain at 64.0 GT/s, then Flit Mode Disable
   at the Root Port + Hot Reset (the same instances run Non-Flit, so the
   mode switch is tested both ways) and a Hot Reset back to Flit Mode. The x2 copy has an
   Endpoint without Flit Mode (32.0 GT/s): Non-Flit fallback against a
   Flit Mode capable Root Port, and a 64.0 GT/s request that ends at 32.0.
   BAR0, Memory Space Enable are checked reset by DL_Down, Device Status 3
   kept (sticky).
5. **Timers count in the PL clock of the current rate.** The LTSSM's
   microsecond counter is `MS_CYC / 1000 << rate` clocks (one Symbol per
   Lane per clock, so the clock scales with the rate). A testbench with one
   clock makes 2 ms at 64.0 GT/s 32 times longer than at 2.5 GT/s: after a
   Hot Reset from 64.0 GT/s the Root Port is back in Detect / Polling at
   2.5 GT/s about 0.5 ms (TB time) before the Endpoint leaves Hot Reset.
   This asymmetry found a real bug (next item).
6. **"Eight TS2 received" is an event, not a level.** Polling.Configuration
   exits after eight consecutive TS2 were received and 16 TS2 were sent after
   the first one. The LTSSM checked the live consecutive count when its 16th
   TS2 went out. A partner that entered Polling.Configuration late gets our
   TS2 at once, sends exactly 16 TS2 and moves on to TS1, so the count
   dropped just before our 16th TS2: both ports went back and forth between
   Polling, Configuration and Detect. Now `pc8_got` keeps the event (like
   `sc2_got` in Recovery.RcvrCfg).

Tests: `tb_pcie_top` (two copies, described in the file header) checks every
Completion against a BAR0 shadow (Successful status, length, Byte Count,
data), that every MRd completes, and that no Data Link Protocol Error, Receiver
Overflow, FCPE, REPLAY_NUM rollover, flit RX FIFO overflow, converter drop,
PL TX underrun or TL error happens. Mutations of `pcie_top` (Current Link
Speed without +1, 64.0 GT/s Status from `eq_status[11:8]`, Flit Mode Status
tied to 1) each fail the test; without the Polling.Configuration fix the
Link does not train after the Hot Reset with Flit Mode Disable.

Lessons:

- Run a mode switch on the same instances. Two Links each fixed in one
  mode would not have reached the late Polling.Configuration case.
- When a TB fails only after a reset sequence, trace the LTSSM states of both
  ports first (`+trace`). The back-and-forth between Polling.Configuration,
  Configuration and Detect pointed at the exit condition within one run.
- `$time` in a module is in its own time unit (ns here) while `%t` prints in
  the simulation precision (ps): a debug filter on `$time` needs ns.
