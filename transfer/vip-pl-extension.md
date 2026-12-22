---
name: VIP PL extension (K/D, sync header, scrambling)
description: State and plan for adding K/D, 128b/130b sync headers, scrambling, rate to the VIP PL
---
# Context (2026-12-15)
User asked (main thread) to add K/D flag, 128b/130b sync headers and scrambling to the VIP PL BEFORE it connects to the RTL. Thread: "Add K/D, sync headers and scrambling to VIP PL" (cmsg_019WCHtCiUsoKFHPjfj6cxFvHzvrSPAGkreQysHG55EuwF). Repo Bhabagrahi-Pradhan/PCIe_Gen-6_VIP_Development (attached read-only to the thread session; push not yet requested). Link is x1: "2 lanes" in user's words = one TX + one RX direction.
Coordinator asks: also a rate signal, cover driver + monitor, match RTL names data/datak/sync_hdr[1:0]/block_start/elec_idle + link-wide rate.

# VIP PL facts found
- No PL monitor class. RX parsing is in siv_PL_ltssm_driver.sv: ltssm_rx (OS detect by first byte value) and valid_data_rx (framing tokens). Coverage class reads the vif.
- tx_data is written directly in ~8 places in the driver (tran_os, tran_all_os, drive_raw_bytes_with_tokens, DISABLE xx).
- VIP uses Gen1 OS encodings (COM=BC in TS sym0) AND Gen3-style 4-byte STP/SDP tokens at every rate. Neither is right for all rates.
- cur_data_rate/com_data_rate are single globals (siv_PL_parameters.svh) shared by RC and EP agents; 5-bit SPEED_* codes.

# Plan status
Plan + 4 decisions (A Gen-specific symbols/framing, B monitor, C x1 only, D PIPE 3-bit rate) posted 2026-12-15, waiting for user approval. Nothing written yet.
