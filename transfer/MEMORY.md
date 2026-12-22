# PCIe RTL Development — project memory

## Goal (from user, 2026-12-14; corrected 13:27)
- Build a spec-compliant, backward-compatible PCIe Gen5 **RTL** (not a VIP; "VIP" earlier was a typo) with complete TL, DL and PL.
- RTL has registers that will be programmed via a RAL model from a separate VIP connected to it.
- Language: Verilog, synthesizable, same coding style and approach as the existing TL. DL and PL built from scratch but must look like the TL.
- Simulator: VCS.
- Role (decided 2026-12-14): build EP and RC together from the start (dual-role RTL, not EP first then RC). Must support both: VIP as RC + RTL as EP, and SoC use (CPU -> AXI -> RTL as RC -> VIP as EP).
- Code lives on user's computer: "D:\RTL Development". Only TL files exist in rtl/ (32-bit DW stream, never simulated).
- PCIe base specs v1.0 through 6.1 are uploaded in /mnt/project-files.

## Working rules (user's standing instruction)
- Every step needs the user's explicit approval. Confirm and ask before adding, doing or modifying anything; never act on own initiative.
- Check the user's messages for typos and clarify before executing or starting anything.
- Sub-step rule (user 2026-12-17): before executing any step, verify every planned sub-step by asking the user questions; only proceed once they confirm all. Re-checking DL from DL-step 1 (2026-12-17); user asked if refinements can be reviewed without merging PRs.
- 2026-12-17: review branch `refine/base` (PL #16-#21 merged there; main untouched). Refinements = one PR per step into refine/base. DL step1 decisions: Device Control bit10 sticky (reset only by rst); RC on DL_Down pauses pending-VC completions, resumes on DL_Up (UR/AXI/config retention decided at RC step).
- Sim rule (user 2026-12-17): skip Icarus; run tests only on VCS on the user's server. The PC makes no code edits; it only runs VCS on branches Claude sends.
- Keep all project info transparent across the whole project (all threads), not just one thread.
- Details: [pcie-vip-ground-rules.md](pcie-vip-ground-rules.md)
- Main work thread: "Help me work out a plan for a project" (cmsg_019WCHtCiUsoKFHPjfj6cxFv9P3NEqBSeAaL1RQ9uKn7cH).

## RAL-first (decided 2026-12-15)
- User asked to build the UVM RAL model before RTL. Thread "Build RAL model before RTL" (cmsg_019WCHtCiUsoKFHPjfj6cxFvS2CikoRQxDxVUJDsxJzNFB). User said "go" with all recommendations: RAL in this repo under ral/, RALF + ralgen, VSEC for port control regs, add LTR + L1 PM Substates, skip SR-IOV/ACS for now. User runs VCS/ralgen on their server.
- VIP repo: Bhabagrahi-Pradhan/PCIe_Gen-6_VIP_Development (Claude GitHub App lacked access as of 2026-12-15 06:07Z).
- VIP PL extension (K/D, sync headers, scrambling, rate) before RTL hookup: [vip-pl-extension.md](vip-pl-extension.md)
- VIP DLLP CRC / LCRC bit-order fix (DL_BRANCH): [vip-dl-crc-fix.md](vip-dl-crc-fix.md)

## Decisions 2026-12-15 (RTL thread)
- "Lane" = spec meaning (TX+RX pair); link is x1. Next work: DL RTL + TL<->DL interface.
- D1: param DATA_W 32-512, one TLP/beat; Verilog FLIT_MODE param mirrors VIP siv_pcie_flit_mode; build non-flit (Gen1-5) fully, flit reserved.
- D9: non-flit widths x1,2,4,8,12,16,32; flit x1,2,4,8,16; others fail elaboration.
- D8: technology-neutral RTL, verify vs SIV VIP on VCS. Synthesis/timing deferred to a separate thread at the end of RTL development.

## VCS server (from Rudra, 2026-12-15)
- Rudra (team member using this account) runs VCS. Server <vcs-server>, user <server-user>. Setup: `source ~/setup.cshrc`; VCS Q-2020.03. Repo cloned at ~/Accelerator_project/pcie-gen5-rtl via SSH (HTTPS fails). SSH key has passphrase; ssh-agent not enabled on their Windows PC, so non-interactive SSH pending.
- 2026-12-15 10:16Z: working route = Remote Control on Rudra's PC <Rudra PC>, folder `D:\Accelerator project\pcie-gen5-rtl`; Git Bash agent at $HOME/.ssh/agent.sock with <ssh-key> (Rudra re-adds after reboot). SSH by IP <server-ip> with -o HostKeyAlgorithms=+ssh-rsa -o PubkeyAcceptedAlgorithms=+ssh-rsa. Details: [vcs-server-access.md](vcs-server-access.md)
- Rudra's GitHub username is rudraprasadr (repo collaborator): assign every PR to both Bhabagrahi-Pradhan and rudraprasadr.
- VCS failure rule (user 2026-12-15 15:38Z): if VCS can't run on the first try (network or any other issue), tell the user immediately; don't retry or spend tokens.
- Per-step rule (2026-12-15): do a step, run VCS, show the results, and wait for the user to verify before starting the next step.
