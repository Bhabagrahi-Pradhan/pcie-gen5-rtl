# pcie_tl_ep: Verilog PCIe Transaction Layer Endpoint

This is a synthesizable Verilog-2001 PCIe **Transaction Layer Endpoint**. It
re-implements the endpoint behaviour of cocotbext-pcie (`Function`, `Endpoint`,
`MemoryEndpoint`, PM/MSI/PCIe capabilities) in RTL, checked against the PCIe Base
Spec 5.0. It is not a line-by-line translation. The Python package also models a
host, enumeration, switches and a link, and none of that is hardware. Only the
endpoint function is rewritten here.

> **Status:** the RTL compiles cleanly with Icarus 12 (`-Wall`). The TL↔DL
> interface tests in `tb/` pass (see "Running"). `tb/tb_pcie_tl_ep.v`, `tests/`
> and `sv/` from the original handoff are not in this repository yet.

> **Build guide:** [`../doc/rtl_skill.md`](../doc/rtl_skill.md) records, step
> by step, how this RTL is built (TL, DL and PL). Each step's pull request
> adds its section there and updates this README.

## Block diagram

```
 dl2tl_valid/data/last ─► RX FIFO ─► pcie_tl_ep_core ──────────► tl2dl_valid/data/last
   (from DL)            (2K DW)     │  RX: header capture, decode, BAR match   (to DL)
                                    │  TX gate: pcie_tl_fc_gate ◄── fc_lim_* / fc_inf (from DL)
                                  │  cfg: pcie_tl_ep_cfg (Type 0 space + caps)
                                  │  TX: completion builder (MPS/RCB split), MSI
                                  └─ mem port ─► BAR0 RAM (4 KB) / BAR1 RAM (256 B I/O) / BAR2 RAM (64 KB)
```

| File | Contents |
| --- | --- |
| `pcie_tl_ep.v` | top: RX FIFO + core + one RAM per BAR. Gen6 (G15): `FLIT_SUPPORTED` parameter, `MAX_LINK_SPEED` default 6 (64 GT/s), ports `flit_mode_status` / `eq_status_64g` in, `flit_mode_dis` / `target_link_speed` out |
| `pcie_tl_ep_core.v` | TLP decode, request handling, completion/MSI generation. Passes the G15 parameter and ports to the config space |
| `pcie_tl_ep_cfg.v` | configuration space registers and capabilities. Gen6 (G15): Flit Mode Supported, Max Link Speed / Supported Link Speeds 64 GT/s, Flit Mode Disable, Flit Mode Status, Null extended capability at 0x100, Physical Layer 64.0 GT/s at 0x2A0, Device 3 at 0x2C0 |
| `../tb/tb_pcie_tl_ep_cfg.v` | Gen6 G15: three `pcie_tl_ep_cfg` instances (64 GT/s + Flit Mode, Gen5 without Flit Mode, x4 with another EQ preset): reset values, Flit Mode Disable and Link Control mask, Target Link Speed, Flit Mode Status, extended capability list, 64.0 GT/s Status / Lane EQ Control, write protection, Device Control 3, Initial Link Width capture / hold / clear, unimplemented space |
| `pcie_tl_fc_gate.v` | TX flow-control gate: CREDITS_CONSUMED and the Transmitter Gate (spec 2.6.1.2) |
| `pcie_tl_fifo.v`, `pcie_tl_ep_ram.v` | sync FIFO, byte-enable RAM (1-clock read) |
| `pcie_defines.vh` | global defines: flit-mode values (same as the SIV VIP), port types, FC types |
| `pcie_param_check.v` | elaboration check of `FLIT_MODE`, `DATA_W`, `NUM_LANES` |
| `../tb/tb_pcie_tl_fc_gate.v` | self-checking test of the FC gate |
| `../tb/tb_pcie_tl_ep_dl_if.v` | self-checking test of the TL↔DL interface on `pcie_tl_ep` |
| `pcie_dl_crc32.v` | DL: LCRC generator/checker (spec 3.6.2.1), 1-4 bytes per clock |
| `pcie_dl_crc16.v` | DL: DLLP CRC (spec 3.5.2), combinational over the 4 DLLP bytes |
| `../tb/tb_pcie_dl_crc.v` | self-checking CRC test; vectors from `../scripts/gen_crc_vectors.py` |
| `pcie_dl_dllp.v` | DL: DLLP builder and receive checker/decoder (spec 3.5, Table 3-3). Gen6 `flit_mode`: no CRC16, NOP2, Dedicated/Shared bit, Link Management, Optimized_Update_FC decode (G9) |
| `../tb/tb_pcie_dl_dllp.v` | self-checking DLLP build/decode/CRC-error test |
| `pcie_dl_cmsm.v` | DL: link state machine DLCMSM (spec 3.2) + Data Link Feature Exchange (spec 3.3) |
| `../tb/tb_pcie_dl_cmsm.v` | self-checking DLCMSM / feature exchange / surprise-down test |
| `pcie_dl_fc.v` | DL: VC0 FC init (spec 3.4), partner CREDIT_LIMITs for the TL gate, own CREDITS_ALLOCATED/RECEIVED, UpdateFC schedule, scaled FC. Gen6 `flit_mode`: six InitFCs (Dedicated [Zero] + Shared), [Infinite.3]/[Zero]/[Merged], Optimized_Update_FC RX and TX (G9) |
| `../tb/tb_pcie_dl_fc.v` | self-checking FC init / update / overflow / scaled FC test |
| `pcie_dl_tx.v` | DL: TLP seq + LCRC, replay, TLP/DLLP arbitration to the PL (spec 3.6.2) |
| `pcie_dl_replay.v` | DL: retry buffer (4 KB default), Ack/Nak processing, REPLAY_TIMER, REPLAY_NUM (spec 3.6.2) |
| `../tb/tb_pcie_dl_tx.v` | self-checking TX / replay / Ack-Nak / arbitration test |
| `pcie_dl_rx.v` | DL: TLP LCRC + sequence check, store-and-forward RX buffer, Ack/Nak scheduling, DLLP hand-off (spec 3.6.3) |
| `../tb/tb_pcie_dl_rx.v` | self-checking RX checks / Ack-Nak / overflow / buffer-full test |
| `pcie_dl_top.v` | DL top: wires cmsm, fc, tx, replay, dllp and rx; TL ports as spec 4.1, PL ports as spec 4.2 |
| `../tb/pcie_pl_stub.v` | tb only: PL stand-in for one link direction with error injection (bit flip, Receiver Error, lost packet) |
| `../tb/tb_pcie_dl_top.v` | two DLs over the stub: link up, feature exchange, FC, traffic with faults, link down/up |
| `pcie_pl_os_tx.v` | PL: ordered set generator, one lane (TS1/TS2, EQ TS2 incl. 128b/130b, EIOS, EIEOS, SKP incl. Control SKP, FTS, SDS; 8b/10b and 128b/130b). 64.0 GT/s (G12): 1b/1b TS1/TS2 (two halves with byte parity), EIOS, EIEOS, SDS sequence (2 blocks), 40-byte Control SKP with the PHY Payload parity copies. G13: TS0 and the Recovery forms of 1b/1b TS1/TS2 Symbols 1-4 (`tx_ts1b_form`) |
| `pcie_pl_os_rx.v` | PL: ordered set parser, one lane, with identifier / parity / pattern checks (Standard and Control SKP). 64.0 GT/s (G12): 1b/1b TS1/TS2, good when either half is good. G13: TS0 (odd-bit parity), 1b/1b EQ bytes reported in the 128b/130b TS1 layout |
| `../tb/tb_pcie_pl_os.v` | self-checking OS generator/parser test against spec Tables 4-6 to 4-23 |
| `pcie_pl_scr8b.v` | PL: 8b/10b scrambler/descrambler, one lane (spec 4.2.1.3): COM reset, SKP hold, K and ordered-set D symbols clear |
| `pcie_pl_scr128b.v` | PL: 128b/130b scrambler/descrambler, one lane (spec 4.2.2.4): per-Lane seeds, TS / SKP / EIEOS / other OS block rules. 64.0 GT/s (G12): 1b/1b TS (Symbols 0 and 8 clear) and SKP rules, Gray coding of scrambled bytes |
| `../tb/tb_pcie_pl_scr.v` | self-checking scrambler test against spec Appendix C tables, plus scrambler-to-descrambler round trip |
| `pcie_pl_tx.v` | PL: TX path for x1/x2/x4/x8/x16 (x8/x16: Gen6 step G2, Lane 4N tokens, PAD / IDL rules): packet buffer, 8b/10b framing (STP/SDP/END, Logical Idle) and 128b/130b Data Stream (STP/SDP/IDL/EDS tokens, sync headers), SKP schedule (Standard/Control), Control SKP on LTSSM request, Data Parity, LTSSM ordered sets (equalization fields per Lane), per-lane scramblers. Flit Mode (G11): flit words from the flit layer, ordered sets only at flit boundaries (Table 4-21 slots at 128b/130b), PL IDLE Flit fill. 64.0 GT/s (G12): 1b/1b slots (twice Table 4-21), Control SKP only, Gray coding |
| `../tb/tb_pcie_pl_tx.v` | x1, x4, x8 and x16 (token Lane placement per Symbol Time) at 2.5/8/16/32 GT/s: packets through a receiver model, tokens, EDS before every ordered set, SKP content and interval |
| `pcie_pl_rx.v` | PL: RX path for x1/x2/x4/x8/x16: lane deskew (SKP-only lock for L0s exit), descrambling, ordered set reports per lane, 8b/10b and 128b/130b deframing to DL beats, framing / Receiver errors, Data Parity check. Flit Mode (G11): flit words to the flit layer, stream start after SDS + Control SKP, ordered set blocks only between flits, IDLE Flit count for the LTSSM. 64.0 GT/s (G12): `pcie_pl_rx1b` per lane, Gray decoding, SDS sequence |
| `../tb/tb_pcie_pl_rx.v` | pcie_pl_tx -> skewed lanes -> pcie_pl_rx at x1 and x4, all rates: beats equal, K-symbol, payload, IDL and STP Token error injection |
| `pcie_pl_ltssm.v` | PL: LTSSM: Detect, Polling, Configuration (Link and Lane numbering), L0, Recovery with speed change up to 32.0 GT/s, Recovery.Equalization (EQ TS2 presets, Phases 0-3, preset search with a PHY figure of merit, settings kept per rate, redo), L0s, L1, L2, Disabled, Hot Reset; Downstream / Upstream Port by `PORT_TYPE`  Gen6: Flit Mode Supported bit, `flit_mode_active` negotiation (G4); Flit Mode Configuration.Idle / Recovery.Idle (SDS then Control SKP, 2 IDLE Flits received / 4 sent) (G11); speed change and equalization to 64.0 GT/s with TS0 / TS1 per Table 4-51, `eq_status[15:12]`, 8 IDLE Flits at 1b/1b (G13); Polling.Configuration keeps "eight TS2 received" once seen, for a partner that enters late and leaves after 16 TS2 (G16) |
| `pcie_pl_rx1b.v` | PL: 64.0 GT/s (1b/1b) receive front end, one lane (G12): block alignment on EIEOS, ordered set rules with bit errors (5 of 8 bytes), SKP of 24 to 56 bytes, SDS sequence, Flit Mode ordered set schedule with framing errors; hands 128b/130b-style blocks to `pcie_pl_rx` |
| `../tb/tb_pcie_pl_1b.v` | Gen6 G12: `pcie_pl_tx` -> skewed lanes -> `pcie_pl_rx` at 64.0 GT/s, x1 / x4 / x16: alignment, TS1/TS2 fields, ordered sets with bit errors, SDS + Control SKP, Flit Mode stream with slot SKPs (errors tolerated, parity majority, parity mismatch), stream end on EIEOS, framing error at a slot, byte slip and realign. G13 step H: Recovery-form TS1 and TS0 fields |
| `../tb/tb_pcie_pl_ltssm.v` | Downstream Port <-> Upstream Port (LTSSM + TX + RX each) at x1 and x4: no receiver, Polling timeout, training to L0, data, retrain from both sides, speed change up and down, L0s both ways, L1, L2, equalization at 8.0 / 16.0 / 32.0 GT/s (presets, reject, status), kept settings, redo, Hot Reset, Disable, Disable Scrambling. x8 negotiates Flit Mode and runs every phase on PL-made IDLE Flits (G11) |
| `pcie_pl_top.v` | PL top: `pcie_pl_ltssm` + `pcie_pl_tx` + `pcie_pl_rx`; DL interface, lane interface, LTSSM directives, Lane Equalization Control inputs, PHY equalization interface, status and error pulses; DL status (`pl_link_up`, `pl_timer_hold`, `pl_link_l0`) and DL retrain request. Flit Mode (G11): flit word ports `fo_*` / `fi_*`, `pl_phy_idle`, `pl_flush` |
| `../tb/tb_pcie_pl_top.v` | DL + PL end to end at x1 and x4: two `pcie_dl_top` over two `pcie_pl_top`, TLP traffic at 2.5 GT/s, during speed changes with equalization to 32.0 GT/s, through a retrain, and after a Hot Reset |
| `../tb/tb_pcie_pl_flit.v` | Gen6 G11: Flit Mode end to end at x1, x2, x4, x8, x16: two `pcie_fl_dl` over two `pcie_pl_top` (FLIT_SUPPORT = 1), TLPs at 2.5 GT/s, during speed changes to 5.0, 8.0, 16.0, 32.0 GT/s and a retrain; lane checks: ordered sets only between flits (8b/10b), Table 4-21 slot interval (128b/130b). G13: trains on to 64.0 GT/s with equalization and retrains there |
| `pcie_fl_crc.v` | Gen6 flit: 8-byte Flit CRC over bytes 0..241 (spec 6.0 4.2.3.4.3, Appendix K matrix as generated columns) |
| `pcie_fl_fec_enc.v` | Gen6 flit: 3-way interleaved FEC encoder, 6 ECC bytes (spec 6.0 4.2.3.4.4, Appendix J) |
| `pcie_fl_fec_dec.v` | Gen6 flit: FEC decoder, one byte corrected per group, per-group status and syndromes |
| `pcie_fl_tab.vh` | generated by `../scripts/gen_flit_vectors.py`: FEC alpha/log tables, CRC columns |
| `../tb/tb_pcie_fl_crc_fec.v` | Gen6: CRC / ECC against the Python model, single-byte correction at every position, double errors caught by the CRC |
| `pcie_fl_tx.v` | Gen6 flit TX assembler: TLPs into 236-byte slots, NOP fill, 8-TLP-per-half rule, DLP, CRC + FEC, IDLE / NOP / Payload / replayed flits, lane-word output |
| `pcie_fl_tlp.vh` | generated by `../scripts/gen_fm_tlp_tab.py`: Flit Mode TLP size from the first header DW (Table 2-5, OHC, TS) |
| `../tb/tb_pcie_fl_tx.v` | Gen6: x1/x4/x8/x16 flit content against an independent decode (FEC, CRC, DLP, TLP walk), no gaps, replays |
| `pcie_fl_rx.v` | Gen6 flit RX: collect, FEC correct, CRC, DLP decode, per-flit report, TLP extraction from delivered flits (NOPs dropped, prefixes kept) |
| `../tb/tb_pcie_fl_rx.v` | Gen6: TX -> error injection -> RX at x1/x4/x8/x16, corrected and uncorrectable flits, TLPs byte exact |
| `pcie_fl_retry.v` | Gen6 flit retry: IDLE / Sequence Number Handshake / Normal phases, Replay Command and Sequence Number per flit, TX Retry Buffer, Ack / Nak / Discard rules, Nak withdrawal, Standard Replay on Nak or timeout, Nak Ignore Window, REPLAY_NUM rollover |
| `../tb/tb_pcie_fl_retry.v` | Gen6: two flit stacks over a lossy link (x2/x4/x16): errors on every flit kind, link drops with Recovery, blackout (Replay Timeout); every TLP once, in order |
| `pcie_fl_dl.v` | Gen6 Flit Mode DL top: DLCMSM + FC + DLLP decode (flit_mode) around flit TX / RX / retry; DLP arbiter (InitFC, Feature, UpdateFC, Optimized_Update_FC, NOP2); RX credit check (Receiver Overflow) on Flit Mode TLPs |
| `pcie_tl_flit_hdr.v` | Gen6 TLP header converter Non-Flit <-> Flit Mode between the TL and the Flit Mode DL: Type change for MRd32, Tag[13:0], OHC-A1/A2/A3/A5 (byte enables, Completion Status, LA[1:0]), OHC-B/C/E and trailer stripped on RX, Tag[13:10] restored on Completions, untranslatable RX TLPs discarded with their credits released; pass-through when `flit_mode` = 0 |
| `../tb/tb_pcie_tl_flit_hdr.v` | Gen6: golden vectors from the spec figures (both directions), 3000 random TLPs round trip with size / OHC checks, OHC / trailer stripping, discards and release merge, Tag[13:10] queue, pass-through, and `pcie_tl_ep` answering Flit Mode Cfg / MWr / MRd requests |
| `../tb/tb_pcie_fl_dl.v` | Gen6: two Flit Mode DLs over a lossy link (x2/x4/x16) with TL gates and sinks: bring-up, link down / up, small scaled credits, UpdateFC / Optimized_Update_FC, Recoveries; every TLP once, in order; final limits = partner allocations |
| `pcie_link.v` | Gen6 G16: one Port's stack below the TL: `pcie_tl_flit_hdr` + `pcie_dl_top` (Non-Flit) + `pcie_fl_dl` (Flit Mode) + `pcie_pl_top`. The PL's `flit_mode_active` picks the DL (LinkUp, data path, credit releases, `dl_up` / `fc_lim_*` to the TL); the other DL stays DL_Inactive. TL ports in Non-Flit format (as `pcie_tl_ep`); `PORT_TYPE` parameter, so a testbench can use it as the Root Port |
| `pcie_top.v` | Gen6 G16: full-stack Endpoint, `pcie_tl_ep` on `pcie_link`, up to x16 and 64 GT/s. Config space sidebands wired: Flit Mode Disable -> PL `flit_dis`, Target Link Speed n -> `target_rate` n-1, PL rate + 1 -> Current Link Speed, `link_width`, `flit_mode_active` -> Flit Mode Status, `eq_status[15:12]` -> 64.0 GT/s Status |
| `../tb/tb_pcie_top.v` | Gen6 G16: Root Port model (`pcie_link` + requester with a BAR0 shadow) back to back with `pcie_top`. x4 Flit Mode: enumeration, Gen6 register reads, MWr / MRd while changing speed 2.5 -> 64.0 GT/s, retrain at 64.0 GT/s, Flit Mode Disable + Hot Reset (Non-Flit, 8.0 GT/s), Hot Reset back to Flit Mode. x2 Non-Flit fallback (Endpoint without Flit Mode, 32.0 GT/s). `+trace` prints LTSSM / DL state changes |
| `../tb/tb_pcie_tl_ep.v` | self-checking Verilog testbench (no UVM, no Python) |
| `../tests/pcie_tl_ep/` | cocotb test: cocotbext `RootComplex` enumerates and drives the RTL |
| `../sv/tl_ep_vip_top.sv` | VCS top: SIV VIP TL (RC) ↔ `siv_tl_cocotb_bridge` ↔ RTL EP |

## TLP interface (TL ↔ DL)

The TLP ports are named for the DL: `dl2tl_*` (received TLPs) and `tl2dl_*`
(TLPs to send). The format is the same DW stream as before:

- One 32-bit DW per clock, DW0 first, `last` on the final DW.
- Header DWs are in spec layout, with byte 0 in `[31:24]` (Fmt in `[31:29]`).
- Payload DWs are in wire order: the lowest-address byte is in `[31:24]`.
  `PAYLOAD_LE=1` takes byte 0 from `[7:0]` instead, to match the VIP's current
  packing (VIP issue 1).
- `dl2tl_ready` comes from the RX FIFO and is 0 while DL_Down. A sender with no
  back-pressure (the SIV bridge) can ignore it. `dl2tl_overflow` goes sticky if
  the FIFO ever overflows.
- `tl2dl_ready` is honoured. Tie it to 1 for the bridge.
- `dl_up` is DL_Up from the DL. This is an Upstream Port, so DL_Down resets the
  whole TL (spec 2.9.1) except sticky (RWS) config bits, which only `rst`
  clears: Device Control bit 10, Aux Power PM Enable (spec 7.4). For the old
  bridge flow, tie `dl_up` to 1.
- `fc_lim_{ph,pd,nph,npd,cplh,cpld}` are the partner's CREDIT_LIMITs in normal FC
  units, `fc_inf` marks types advertised as infinite (`{cpld, cplh, npd, nph, pd, ph}`),
  and `fc_hdr_scale` / `fc_data_scale` select the [Field Size] (Table 2-45). Each
  completion and each MSI is checked once before its first DW goes out. For
  the old bridge flow, tie `fc_inf` to `6'h3F`.
- `fc_rel_*` pulses once per consumed RX TLP: 1 header credit plus
  `fc_rel_data` data credits, of type `fc_rel_type` (0 P, 1 NP, 2 Cpl).

Parameters: `FLIT_MODE` (`` `PCIE_NON_FLIT_MODE `` only; flit is reserved),
`DATA_W` (32 only, for now), and `NUM_LANES` (1, 2, 4, 8, 12, 16 or 32, which
also sets Max Link Width). `NUM_LANES` replaces the old `MAX_LINK_WIDTH`.
`FLIT_SUPPORTED` (default 1) sets the Flit Mode registers; with it, `NUM_LANES`
must be 1, 2, 4, 8 or 16. `MAX_LINK_SPEED` 6 (64 GT/s, the default) needs
`FLIT_SUPPORTED` = 1.
Illegal values stop elaboration with a `pcie_param_error_*` message.

## Behaviour

| Received | Condition | Response |
| --- | --- | --- |
| MRd 32/64 | BAR0/BAR2 hit, Memory Space on | CplD(s): split at MPS, cut on an RCB boundary. Byte Count, Lower Address and Completer ID are correct |
| MRd | no hit / Memory Space off | Cpl UR (Length 0) |
| MWr 32/64 | hit, not poisoned | written with First/Last BE |
| MWr | no hit / poisoned | dropped (sets UR Detected / Detected Parity) |
| IORd / IOWr | BAR1 hit, I/O Space on | CplD / Cpl, Byte Count 4 |
| IORd / IOWr | no hit / poisoned IOWr | Cpl UR |
| CfgRd0 / CfgWr0 | device 0, function 0 | CplD / Cpl, bus number captured |
| CfgRd0 / CfgWr0 | other device/function, or poisoned CfgWr | Cpl UR |
| CfgRd1/Wr1, MRdLk, FetchAdd/Swap/CAS | | Cpl UR |
| Messages | | accepted and ignored |
| Completions | | dropped (`err_unexp_cpl`); this EP never issues reads |
| TLP prefix, unknown type, cfg/IO with Length≠1 or Last BE≠0 | | dropped (`err_malformed`) |
| TD=1 | | ECRC DW consumed and not checked |

`msi_req` + `msi_vector` sends a 3DW MSI MWr, or 4DW when the upper address is
non-zero. Its data is Message Data with the vector in the low MME bits.
`msi_fail` pulses if MSI or Bus Master is disabled.

## Configuration space

| Offset | Register |
| --- | --- |
| 0x00 | Vendor 0x1234, Device 0x00FF (parameters) |
| 0x04 | Command: IO, Mem, BME, PERR, SERR, INTx-dis. Status: cap list, RW1C error bits |
| 0x10 | BAR0: 32-bit memory, 2^`BAR0_AW` bytes (default 4 KB) |
| 0x14 | BAR1: I/O, 2^`BAR1_AW` bytes (default 256 B) |
| 0x18/0x1C | BAR2/3: 64-bit prefetchable, 2^`BAR2_AW` bytes (default 64 KB) |
| 0x40 | PM cap v3: D0/D3hot, No_Soft_Reset |
| 0x48 | MSI cap: 64-bit, MMC = `MSI_MMC` (32 vectors) |
| 0x60 | PCIe cap v2, Endpoint. Flit Mode Supported (bit 31 of the DW) = `FLIT_SUPPORTED`. DevCap: MPS = `MPS_SUPPORTED` (512 B), ext tag, RBER. DevCtl: MPS/MRRS/RO/NS. LinkCap/Status: speed `MAX_LINK_SPEED` (6 = 64 GT/s), width. LinkCtl: RCB, Flit Mode Disable (bit 13). DevCap2: 10-bit tag completer. LinkCap2: speeds vector up to `MAX_LINK_SPEED`. LinkCtl2: Target Link Speed. LinkSts2: Flit Mode Status (bit 10) |
| 0x100 | Null extended capability (ID 0000h) pointing to the first one below; 0 when there are none |
| 0x2A0 | Physical Layer 64.0 GT/s (when `MAX_LINK_SPEED` = 6): Status [3:0] from `eq_status_64g`, Lane EQ Control = `EQ64_LANE_CTL` per Lane |
| 0x2C0 | Device 3 (when `FLIT_SUPPORTED`): Capabilities 3 = 0 (no L0p, no 14-Bit Tags), Control 3 L0p Enable / Target Link Width stored, Status 3 Initial Link Width |

A BAR is disabled by setting its `*_AW` parameter to 0.

## How it compares with cocotbext-pcie's endpoint

The RTL deliberately differs from cocotbext in these places:

- RCB comes from Link Control (64 or 128 B). cocotbext hard-codes 128 B.
- A configuration request to device ≠ 0 gets UR. That matches cocotbext, where
  `device_num` is 0.
- The CfgRd/IO Length check really runs. cocotbext's `Tlp.check()` compares
  against a set with `==`, so its check never fires.
- A poisoned CfgWr/IOWr gets UR, as the spec requires (2.7.2.2).

## Limits (round 1)

- One non-posted request at a time: RX stalls while its completion is sent. The
  FIFO absorbs the traffic behind it.
- No ECRC generation or checking, no INTx/Messages, no AER, no FLR, no multi-function.
- Flow control: TX is gated per TLP. A completion that is blocked by credits
  also blocks a pending MSI behind it (Completion credits are normally infinite).
- The application memory port carries 30 DW address bits, so BAR2 is limited to 4 GB.

## Running

### TL↔DL interface tests (this repository, Icarus or VCS)

On the VCS server, from the repository root:

```csh
csh sim/run_tl_dl_tests.csh      # sources ~/setup.cshrc, builds in sim/out/, prints a summary
```

With Icarus:

```sh
iverilog -g2005 -Wall -I rtl -o tb_gate.vvp tb/tb_pcie_tl_fc_gate.v rtl/pcie_tl_fc_gate.v && vvp tb_gate.vvp
iverilog -g2005 -Wall -I rtl -o tb_dlif.vvp tb/tb_pcie_tl_ep_dl_if.v rtl/*.v && vvp tb_dlif.vvp
iverilog -g2005 -Wall -I rtl -I tb -o tb_crc.vvp tb/tb_pcie_dl_crc.v rtl/pcie_dl_crc16.v rtl/pcie_dl_crc32.v && vvp tb_crc.vvp
iverilog -g2005 -Wall -I rtl -I tb -o tb_dllp.vvp tb/tb_pcie_dl_dllp.v rtl/pcie_dl_dllp.v rtl/pcie_dl_crc16.v && vvp tb_dllp.vvp
# VCS: vcs -full64 +v2k -timescale=1ns/1ps +incdir+rtl tb/tb_pcie_tl_ep_dl_if.v rtl/*.v -o simv && ./simv
```

Each prints `TB PASSED` or `TB FAILED: n errors`. Every RTL file now needs `+incdir+rtl`
(`-I rtl` in Icarus) for `pcie_defines.vh`.

### Standalone testbench (VCS on the server, no Python needed)

```sh
cd <repo>
vcs -full64 -sverilog +v2k -timescale=1ns/1ps -f tb/files.f -top tb_pcie_tl_ep -o simv_ep -l comp_ep.log
./simv_ep -l run_ep.log            # +TX_BP for back-pressure, +WAVES for a VCD
```

Icarus: `iverilog -g2005 -o tb_ep.vvp -f tb/files.f && vvp tb_ep.vvp`. The run
prints `TB PASSED` or `TB FAILED: n errors`.

### cocotb test against the cocotbext RootComplex (Python 3.9+)

```sh
pip install cocotb cocotbext-axi -e .
cd tests/pcie_tl_ep && make            # SIM=icarus (default) or SIM=verilator
```

Tests: enumerate, config space, BAR0/BAR2 memory (all lengths 1-40 at all byte
offsets, up to 2 KB), MPS/RCB splitting, I/O BAR, MSI (32 vectors), UR cases,
and TX back-pressure.

### With the SIV VIP as Root Complex (VCS + UVM, server, csh)

The steps are the same as the bridge kit, except that `tl_ep_vip_top.sv` replaces
`tl_cocotb_top.sv` and the RTL files are added.

```csh
setenv VIP_ROOT ~/pcie_gen6_off/PCIe_Gen-6_VIP_Development
source ~/pcie_setup.cshrc
cd ~/vip_bridge                      # bridge kit, plus rtl/ and sv/tl_ep_vip_top.sv copied in
sed -e '/pcie_top\.sv/d' -e '/_test_lib\.svh/d' -e '/_tests_/d' -e '/pl_test_list/d' $VIP_ROOT/TestBench/testbench.sv > sv/tl_ep_vip_tb_local.sv
echo '`include "siv_tl_cocotb_bridge.sv"' >> sv/tl_ep_vip_tb_local.sv
echo '`include "tl_ep_vip_top.sv"'        >> sv/tl_ep_vip_tb_local.sv
sed -e "s#+incdir+#+incdir+$VIP_ROOT/#" -e '/testbench\.sv/d' $VIP_ROOT/Sim/vip.f > vip_local.f
vcs -full64 -sverilog -timescale=1ns/1ps -debug_access+all +incdir+$UVM_HOME/src $UVM_HOME/src/dpi/uvm_dpi.cc -CFLAGS -DVCS \
    -f vip_local.f +incdir+sv rtl/pcie_tl_fifo.v rtl/pcie_tl_ep_ram.v rtl/pcie_tl_ep_cfg.v rtl/pcie_tl_ep_core.v rtl/pcie_tl_ep.v \
    sv/tl_ep_vip_tb_local.sv -top top -o simv_ep_vip -l compile_ep_vip.log
./simv_ep_vip +UVM_TESTNAME=siv_tl_cocotb_test +VIP_ROLE=RC +TL_SEQS=mem_wr_rd_seq +TLP_LOG +UVM_VERBOSITY=UVM_MEDIUM -l run_ep_vip.log
```

Add `+define+VIP_PAYLOAD_LE` to the `vcs` line to match the VIP's payload byte
order. The log ends with a per-run summary: TLP counts, UR, malformed and
poisoned TLPs, and RX overflow.

**Expected VIP-side mismatches.** These come from the handoff's VIP issue list
and are not RTL bugs:

- payload byte order (issue 1, unless `VIP_PAYLOAD_LE`);
- `config_wr_rd_seq` targets a random bus/dev/fn, so the RTL answers UR (issue 13);
- AT≠0 or TC≠0 on Cfg/IO requests, which the RTL drops as malformed, so the VIP
  waits for a completion (issue 6). TD=1 with no digest (issue 8) is harmless,
  because the RTL frames TLPs on `last`, not on TD;
- the VIP RC counts CplDs as ceil(len/RCB) and ignores Byte Count (issue 4).
