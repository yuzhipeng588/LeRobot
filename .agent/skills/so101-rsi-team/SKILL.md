---
name: so101-rsi-team
description: Multi-agent Recursive Self-Improvement (RSI) orchestrator team and strict video-verified loop for SO-101 tablet control. Use whenever improving click accuracy, speed, drag rate, or adaptation on the Test Ground or game UI so the main chat stays thin and no step or learned lesson is ever lost across context compaction.
---

# SO-101 Recursive Self-Improvement (RSI) Agent Team

## Architecture (Thin Main Session + 6-Agent Team)
The **Main Session** stays thin and clean: it only chats with the user, digests goals/constraints, confirms the user's hands are off the mouse/keyboard during hardware runs, dispatches `rsi-orchestrator` (or `rsi-pm`), and reports concise verified results.

All heavy execution, video watching, evaluation, strategy, and code edits are offloaded to a **2-tier 6-agent team**:

| Tier | Role | Subagent Name | Tools | Responsibility |
|---|---|---|---|---|
| **Inner Loop** | **Team Lead** | `rsi-orchestrator` | Write + Subagents | Reads `rsi_log.md`, `rsi_roadmap.md`, `kinematics_3d_calib.json`; runs the strict RSI loop; updates `rsi_log.md`; cannot declare victory without `rsi-judge` `APPROVE`. |
| **Inner Loop** | **Formula Auditor** | `formula-auditor` | Read-only | **MANDATORY Pre-Demo Gate:** Audits `tablet_server.py`, `kinematics_3d.py`, `kinematics_3d_calib.json`, and `rsi_log.md` before EVERY Test Ground demo; verifies 100% of autonomous arm commands derive from declared closed-form formulas with zero hardcoded joint angles/heuristics/fallbacks and issues `AUDIT PASS` or `AUDIT FAIL`. |
| **Inner Loop** | **Hardware Runner** | `rsi-runner` | Write (Shell) | Only runs AFTER `formula-auditor` returns `AUDIT PASS`. Verifies `:8766/health` & `:8767/status`, runs Test Ground benchmark, **MANDATORILY exports 3-camera 3 fps `.mp4`**, closes Test Ground, confirms arm parked high. |
| **Inner Loop** | **Video Critic** | `rsi-video-critic` | Read-only | **MANDATORILY watches `.mp4` via `read_file`**, correlates every miss/drag/wrong-button with timestamps, classifies root causes. |
| **Inner Loop** | **Independent Judge** | `rsi-judge` | Read-only | Independently evaluates progress against `rsi_roadmap.md` acceptance criteria + anti-overfitting checks. Issues strict verdict: **`APPROVE`**, **`CONTINUE`** (with exact gap), or **`PIVOT/ESCALATE`** (stalled or external interference). |
| **Inner Loop** | **Physics Engineer** | `rsi-engineer` | Write | Runs only when `rsi-judge` returns `CONTINUE`; applies one minimal, generalizable physics/code fix from Video Critic + Judge feedback; reloads `:8766/restart` and verifies `/health`. |
| **Outer Loop** | **Product Manager** | `rsi-pm` | Write (`rsi_roadmap.md` only) | Runs when `rsi-judge` returns `APPROVE` or `PIVOT/ESCALATE` (or when asked by user). Owns `rsi_roadmap.md`, translates the ultimate game goal into the next milestone/requirements, and proposes workflow optimizations. |

## Persistent Memory (Immune to Context Compaction)
Every agent MUST read these files before acting:
1. `C:\Users\zhipe\lerobot\tablet_tools\rsi_roadmap.md` — Ultimate goal, active milestone acceptance criteria, and workflow backlog.
2. `C:\Users\zhipe\lerobot\tablet_tools\rsi_log.md` — Chronological experiment ledger + **Never-Repeat Rules** + **Verified Physics Facts**.
3. `C:\Users\zhipe\lerobot\tablet_tools\learned_physics.json` — Live parameters loaded fresh by `tablet_server.py` on every `/smart_click`.

## Strict 7-Step RSI Loop (Never Skip a Step)
1. **Plan (`rsi-orchestrator`):** Read `rsi_roadmap.md`, `rsi_log.md`, and `kinematics_3d_calib.json`.
2. **Pre-Demo Formula Audit Gate (`formula-auditor` — MANDATORY):** Run `formula-auditor` before EVERY Test Ground demo to confirm every arm command in `/click` and `/home` derives strictly from declared formulas F1-F6 with zero hardcoded joint values, zero heuristics, and zero unnecessary fallbacks. If `AUDIT FAIL`, STOP and fix before touching hardware.
3. **Execute & Record (`rsi-runner`):** Run the Test Ground benchmark (`POST :8766/click`) and **always** export the 3-camera `.mp4` clip.
4. **Watch & Diagnose (`rsi-video-critic`):** Watch the `.mp4` clip via `read_file` and report timestamped root causes for every miss/drag/wrong-button.
5. **Evaluate & Gate (`rsi-judge`):** Independently grade the run + video report against `rsi_roadmap.md` and trend in `rsi_log.md`. Return `APPROVE`, `CONTINUE`, or `PIVOT/ESCALATE`.
6. **Patch & Reload (`rsi-engineer`, if `CONTINUE`):** Apply one clean, formula-only, generalizable fix from learned calibration parameters, reload `POST :8766/restart`, verify `/health`, and re-run Step 2 (`formula-auditor`). Append full iteration record to `rsi_log.md` and loop.
7. **Advance / Optimize (`rsi-pm`, if `APPROVE` or `PIVOT/ESCALATE`):** Update `rsi_roadmap.md`, propose the next milestone/requirement or workflow upgrade, and return the proposal to the Main Session for user alignment.

## Hard Safety & Environment Invariants (ALL Agents Must Obey)
- **100% physical pen clicks only** (no `SendInput` cheating).
- **NEVER command or open the gripper** (pen is taped on; torque disabled).
- **ALWAYS use pure 3D Formula F3/F5 vertical lift** (`vertical_drop_joints(..., target_h_mm=h_clear_mm)` / `compensated_vertical_lift_joints(...)`) before travel and in `finally:` (never hardcoded degree offsets) so the pen leaves tablet hover range cleanly and returns to calibrated Formula F2 home pose.
- **Windows Smart App Control:** Never invoke `.venv\Scripts\python.exe`. Use pure PowerShell `Invoke-RestMethod` for HTTP calls, or the signed base CPython 3.12 binary (`C:\Users\zhipe\AppData\Roaming\uv\python\cpython-3.12-windows-x86_64-none\python.exe`).
- **Test Ground JSON schema:** Dot button type is `$d.required` (`"left"` or `"right"`), never `$d.button` or `$d.kind`.
