---
name: so101-tablet-control
description: Safe, formula-driven procedure for controlling the SO-101 follower arm over a drawing tablet (canonical GitHub repo setup, pure-formula hover/click execution, two-level recalibration, pre-demo formula audit gate, and hardware safety).
---

# SO-101 Pure-Formula 3D Tablet Control Guide

## Canonical Workspace & Services
Run all hardware services directly from this repository root (`LeRobot/`) so every session uses identical code, calibration constants, and skills:

- **Python Runtime (Windows Smart App Control):** If `.venv\Scripts\python.exe` is blocked by Windows policy, use signed base CPython 3.12 (`LEROBOT_ROOT` defaults to the parent directory containing `.venv` / `src`) or PowerShell `Invoke-RestMethod`.
- **Hardware Executor (`tablet_tools/tablet_server.py`, `http://127.0.0.1:8766`):**
  ```powershell
  python tablet_tools/tablet_server.py
  ```
  - Connects to `SO101Follower` (`port="COM4"`, `use_degrees=True`, `max_relative_target=15.0`).
  - Must run on the user's **active desktop session** (sandboxed sub-desktops block `GetCursorPos()` and hide OpenCV windows). Always reload in place via `POST /restart` (never kill/relaunch from an isolated subshell).
  - Autonomous endpoints: `POST /click` (`{"x", "y", "button"}`), `POST /home`, `POST /release`, `POST /launch_test_ground`, `GET /health`, `GET /state`.
  - **Idle cool-down & auto-wake:** After `idle_release_s` (`20 s`) of inactivity—or whenever `POST /release` or normal server shutdown runs—the controller clears the tablet via Formula F5, lowers gently to the calibrated off-screen rest pose (`rest_screen_xyz`, Formula F2), and disables motor torque so motors stay cool and save energy. The next `/click` or `/home` re-enables arm torque cleanly while keeping `gripper` torque disabled.
  - Manual teleop passthroughs (`/send_joints`, `/move_joints`) are strictly isolated and never invoked by `/click` or `/home`.
- **Vision Streamer (`tablet_tools/vision_stream.py`, `http://127.0.0.1:8767`):** Exports 3-camera `.mp4` verification recordings (`GET /save_video`).
- **Test Ground (`tablet_tools/test_ground.py`, `http://127.0.0.1:8768`):** Simulated `1285 × 1040` scorer (`radius = 10`, pass `<= 11 px`) tracking accuracy, drag faults, wrong-button faults, and raw pointer events.

---

## Pure-Formula Control & Pre-Demo Audit Gate
All autonomous arm commands in `/click` and `/home` must compute angles **exclusively** from the closed-form equations declared in `tablet_tools/rsi_log.md` (**Formulas F0–F6**) and implemented in `tablet_tools/kinematics_3d.py`, reading learned constants directly from `tablet_tools/kinematics_3d_calib.json`:
- Zero hardcoded joint poses, zero hardcoded degree offsets, zero heuristic lift ramps, zero per-target lookup tables, and zero silent `.get(..., fallback)` parameter defaults.
- **Mandatory Pre-Demo Audit:** Before running any Test Ground benchmark or demo after modifying control code, formulas, or `kinematics_3d_calib.json`, run `python tablet_tools/kinematics_3d.py` self-test and obtain **`AUDIT PASS`** from a read-only **Formula Auditor** verifying 1:1 parity across `tablet_server.py`, `kinematics_3d.py`, `kinematics_3d_calib.json`, `warmup_recalibrate.py`, and `rsi_log.md`.

---

## Cross-Session Startup & Two-Level Recalibration Procedure

A fresh agent session can execute `/click` and `/home` immediately if hardware has not moved. Before any major task—or after days/weeks of normal drift—follow this deterministic procedure (zero heuristics, zero random constants):

### Level 1: Autonomous Warm-Up & Cross-Validated Compliance Refit (Normal Drift)
Use when clicks drift slightly (motor sag, tip wear, temperature) without moving the tablet or pen mount:
1. **Run readiness check:**
   ```powershell
   python tablet_tools/warmup_recalibrate.py --check-only
   ```
   - Runs the standardized 9-zone cold Test Ground grid (`1285 × 1040`, all 4 corners, 4 mid-edges, and center).
   - If `verdict == "READY"` (`>= 7/9` pass, `0` drags, `0` wrong buttons), proceed directly to your task.
2. **Automatic refit (`verdict == "REFIT_RECOMMENDED"`):**
   ```powershell
   python tablet_tools/warmup_recalibrate.py --apply-refit
   ```
   - Re-optimizes **only** the 5 universal Formula F4 downward compliance weights (`servo_drop_model`) via nonlinear least squares against fresh registered clicks, and re-optimizes the 3 Formula F5 upward motor tracking ratios (`servo_lift_model`) if drag or large release Y-drift appears.
   - Evaluates **Leave-One-Zone-Out (LOZO)** cross-validation so parameters generalize across unseen screen zones rather than overfitting individual dots.
   - Backs up the prior calibration to `kinematics_3d_calib.backup.json`, writes `kinematics_3d_calib.json` only if LOZO improves (or lift drag refit succeeds), verifies IK/FK round-trip math, and reloads `:8766/restart`.
3. **Audit & confirm:** Run the Formula Auditor check and one clean `warmup_recalibrate.py --check-only` pass.

### Level 2: Full Hands-Free Plane & Pen Geometry Recalibration (Physical Move)
Use if the tablet shifted, the pen was re-taped, or `warmup_recalibrate.py` reports `MANUAL_PLANE_CALIB_NEEDED`:
1. Run `python tablet_tools/manual_calibrate_3d.py` while supervised (disables holding torque so you guide the pen tip to 9 targets and demonstrate 1 left + 1 right touch, re-fitting link offsets and flat plane vectors).
2. Immediately follow with **Level 1** (`warmup_recalibrate.py --apply-refit` -> Formula Auditor -> `--check-only`) before starting your task.

---

## Hard Safety Invariants (NEVER Violate)
1. **NEVER command or enable `gripper` torque:** Keep `gripper` torque disabled at all times.
2. **NEVER click inside a live production game window during testing/calibration:** Use `test_ground.py` (`:8768`) exclusively.
3. **Always lift, park, & release motor torque when idle:** Use **Formula F5** clear lifts (`h_clear_mm`) and **Formula F2** home/rest parking (`home_screen_xyz` / `rest_screen_xyz`), leaving `pen_down: false` and calling `POST /release` (or letting `idle_release_s` trigger) after tasks so motors are not held energized indefinitely.
4. **Enforce safety bounds:** Touch targets remain clamped within `touch_h_safety_bounds_mm` and gated by live non-stale cursor readback.
5. **Keep runtime artifacts untracked:** Never commit click logs, backup calibration files, webcam frames, game backgrounds, or `.mp4` clips.
