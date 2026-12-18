---
name: VCS server access
description: How the user runs VCS (server, setup, repo path, SSH limits); read before running sims
---
# VCS server (from Rudra, 2026-12-15)
- The person typing as "SCALEDGE INDIA PVT LTD" introduced themselves as Rudra. Rudra's GitHub login is also rudraprasadr (repo collaborator). Assign every new PR to both Bhabagrahi-Pradhan and rudraprasadr (asked 2026-12-15). Rudra wants PRs OPENED by rudraprasadr: gh 2.106.1 on <Rudra PC> is logged in as rudraprasadr (push access). Plan: cloud session writes code + pushes branch with commit author "<Rudra GitHub noreply email>", RC session on Rudra's PC opens the PR with gh (user OK'd this flow 2026-12-15).
- Permanent results record (user, 2026-12-15): ONE cumulative log file on Rudra's PC: D:\Accelerator project\pcie-gen5-rtl-logs\verification_log.md (entry per step/run, "Verified by Rudra: pending/yes"), raw server logs in runs/<date>_<branch>_<commit>/. Append after every VCS run; flip to yes only when user verifies in thread. Keep the log SHORT and concise (user 2026-12-15); full output goes in runs\ folders.
- Token saving (user 2026-12-15): VCS on the server is the only sim check. Skip local Icarus runs. Report only TB PASSED/FAILED lines + SUMMARY + log row; full logs stay in runs\.
- Fail fast (user 2026-12-15 15:38Z): if a VCS run can't start on the first try (network, SSH, PC offline, anything), tell the user IMMEDIATELY and stop; no retries or debugging that waste tokens. Server is reachable only when the PC is on the office network/VPN.
- Server: <vcs-server>, user <server-user>. Rudra uses MobaXterm on Windows.
- Setup: `source ~/setup.cshrc`; VCS Q-2020.03 at /global/apps/vcs_2020.03. Shell is csh. License not yet verified.
- Repo clone on server: ~/Accelerator_project/pcie-gen5-rtl (git over SSH works; HTTPS fails; FIPS warning harmless).
- SSH key has a passphrase; Windows ssh-agent can't be enabled (no admin), so non-interactive SSH from a Remote Control session isn't possible yet. Never ask for or handle passphrases.
- WORKING 2026-12-15: Remote Control on Rudra's PC <Rudra PC>, folder D:\Accelerator project\pcie-gen5-rtl. Rudra loads key <ssh-key> into a Git Bash ssh-agent at $HOME/.ssh/agent.sock (redo after reboot). Use IP <server-ip> (hostname doesn't resolve from PC) with -o BatchMode=yes -o HostKeyAlgorithms=+ssh-rsa -o PubkeyAcceptedAlgorithms=+ssh-rsa. Clone branch on PC over HTTPS with LF endings (PC has core.autocrlf=true; CRLF breaks csh), copy with tar over ssh (scp/SFTP fails on this server) to ~/Accelerator_project/pcie-gen5-rtl-ci/<branch>/ on server, run there (server's GitHub key has a passphrase, so no git pull on server).
- Earlier approach: user runs `csh sim/run_tl_dl_tests.csh` (added on PR #4 branch) in MobaXterm and pastes the summary.
