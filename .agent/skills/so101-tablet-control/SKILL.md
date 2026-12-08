---
name: so101-tablet-control
description: Safe, formula-driven procedure for controlling the SO-101 follower arm over a drawing tablet (3D calibration, pure-formula hover/click execution, pre-demo formula audit gate, camera verification, and hardware safety).
---

# SO-101 Pure-Formula 3D Tablet Control Guide

## Services & Architecture
- **Python Runtime (Windows Smart App Control):** Do **not** invoke `.venv\Scripts\python.exe` if blocked by Windows policy; use signed base CPython 3.12 (setting `LEROBOT_ROOT` if needed so `.venv/Lib/site-packages` is on `sys.path`) or PowerShell `Invoke-RestMethod`.
- **Hardware Executor (`tablet_tools/tablet_server.py`, `http://127.0.0.1:8766`):**
  - Connects to `SO101Follower` (`port="COM4"`, `use_degrees=True`, `max_relative_target=15.0`).
  - Must run on the user's **active desktop session** (sandboxed sub-desktops block `GetCursorPos()` and hide OpenCV windows). Reload code/calib in place via `POST /restart` (never kill/relaunch from an isolated subshell).
  - Autonomous endpoints: `POST /click` (`{"x", "y", "button"}`), `POST /home`, `POST /launch_test_ground`, `GET /health`, `GET /state`.
  - Manual teleop passthroughs (`/send_joints`, `/move_joints`) are strictly isolated and never invoked by `/click` or `/home`.
- **Vision Streamer (`tablet_tools/vision_stream.py`, `http://127.0.0.1:8767`):** 3 fps rolling buffer exporting composite `.mp4` clips (`GET /save_video`).
- **Test Ground (`tablet_tools/test_ground.py`, `http://127.0.0.1:8768`):** Simulated `1285 × 1040` target scorer (`radius = 10`, pass `<= 11 px`) tracking click accuracy, drag faults, wrong-button faults, and raw pointer events.

---

## Pure-Formula Control & Pre-Demo Audit Gate
All autonomous arm commands in `/click` and `/home` must compute angles **exclusively** from the closed-form equations declared in `tablet_tools/rsi_log.md` (**Formulas F0–F6**) and implemented in `tablet_tools/kinematics_3d.py`, reading learned constants directly from `tablet_tools/kinematics_3d_calib.json`:
- Zero hardcoded joint poses, zero hardcoded degree offsets, zero heuristic lift ramps, zero per-target lookup tables, and zero silent `.get(..., fallback)` parameter defaults.
- **Mandatory Pre-Demo Audit:** Before running any Test Ground benchmark or demo after modifying control code, formulas, or `kinematics_3d_calib.json`, run a read-only **Formula Auditor** check confirming 1:1 parity across `tablet_server.py`, `kinematics_3d.py`, `kinematics_3d_calib.json`, and `rsi_log.md`, and run `python tablet_tools/kinematics_3d.py` self-test.

---

## Hard Safety Invariants (NEVER Violate)
1. **NEVER command or enable `gripper` torque:** Keep `gripper` torque disabled at all times; the stylus is fixed to the gripper mount.
2. **NEVER click inside a live production game window:** Run benchmarks and validation exclusively on the simulated `test_ground.py` window (`:8768`).
3. **Always lift & park via pure 3D formulas:** Pre-travel and `finally:` lifts must use **Formula F5** (`compensated_vertical_lift_joints` to `h_clear_mm`) followed by **Formula F2** home parking (`home_screen_xyz`), leaving `pen_down: false` and the user's cursor free.
4. **Always enforce downward safety bounds:** Touch targets (`h_left_mm`, `h_right_mm`) are clamped strictly within `touch_h_safety_bounds_mm` and gated by active non-stale cursor detection inside the tablet area.
5. **Do not commit private logs or media:** Keep raw click logs, game background screenshots, webcam frames, and `.mp4` recordings untracked (`.gitignore`).

---

## Calibration & Verification Workflow
1. **3D Physical Calibration (`tablet_tools/manual_calibrate_3d.py`):** Only run while supervised (`COM4` free or via torque toggle on `:8766/set_torque`). Captures 9 zero-force touch samples across the full screen area and fits link/plane parameters into `kinematics_3d_calib.json`.
2. **Compliance Fitting (`fit_cursor_drop_compliance` / `fit_lift_compliance` in `kinematics_3d.py`):** Fits the 5 universal downward compliance constants (`servo_drop_model`, validated via Leave-One-Zone-Out) and upward motor tracking ratios (`servo_lift_model`).
3. **Full-Screen 9-Zone Test Ground Benchmark:**
   - Launch Test Ground via `POST :8766/launch_test_ground`, confirm `window_rect == [0, 0, 1285, 1040]`.
   - Test cold one-try left & right clicks across top, middle, and bottom corners/edges/center via `POST :8766/click` with `{"x", "y", "button"}` only.
   - Save 3-camera `.mp4` recordings (`:8767/save_video`) and visually inspect vertical contact, straight liftoffs, zero drags, and clean home return before reporting results.
