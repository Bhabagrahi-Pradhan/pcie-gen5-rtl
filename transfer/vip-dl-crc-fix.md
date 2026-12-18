---
name: VIP DL CRC bit-order fix
description: State of the VIP DLLP CRC / LCRC per-byte bit reversal fix (thread "Fix VIP DL CRC bit ordering")
---
# VIP DL CRC bit-order fix (started 2026-12-15)
- Repo Bhabagrahi-Pradhan/PCIe_Gen-6_VIP_Development, base branch DL_BRANCH (ce07ec8 at start). Read access attached; push access NOT yet requested (ask user first).
- Bug: Source/Data-Link_Layer/siv_DL_pcie_seq_item.sv calculate_dllp_crc16, calculate_lcrc_bytes, calculate_lcrc return ~crc without per-byte bit reversal (spec 3.5.2 / 3.6.2.1). Ack seq 0: spec B362, VIP CD46.
- All users (TX packing, driver RX DLLP/DLF/LCRC checks, Scripts/siv_pcie_xact_logger.sv, seq_dup/seq_skip tests) call these functions; no hardcoded CRC values in tests. So the fix is only in the 3 functions.
- calculate_lcrc (word version) is unused.
- Side bug seen (not in scope unless approved): do_pack_bytes uses `dllp_type==8'b00100???` (== with ?), should be ==?.
- Status: proposal sent to user 2026-12-15, waiting for approval. Nothing changed yet.
