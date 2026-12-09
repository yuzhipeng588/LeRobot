# SO-101 Drawing Tablet Control — Final Approach & Lessons Learned

This note summarizes the final pure-formula 3D controller that reached **8 / 9 (88.9%)** cold first-try accuracy across the full `1285 × 1040` Test Ground with **0 drags**, **0 wrong-button clicks**, and **exact 1:1 pointer events** (`Model v7.9`), along with the major approaches tried along the way.

---

## 1. Final Approach (Model v7.9 — Pure Closed-Form 3D Physics)

Every autonomous arm command in `/click` and `/home` is derived strictly from closed-form equations (**Formulas F0–F6** in [`tablet_tools/kinematics_3d.py`](../tablet_tools/kinematics_3d.py) and [`tablet_tools/rsi_log.md`](../tablet_tools/rsi_log.md)) using learned calibration values stored in [`tablet_tools/kinematics_3d_calib.json`](../tablet_tools/kinematics_3d_calib.json). Zero hardcoded poses, zero hardcoded degree offsets, zero heuristics, and zero fallback defaults are used.

### Core Pipeline (Per Click)
1. **3D Kinematics & Calibrated Flat Tablet Plane (Formulas F0–F2):**
   - `forward_kinematics_mm` (**F0**) maps joint angles cleanly to 3D pen-tip coordinates `(X_b, Y_b, Z_b)` in millimeters relative to the robot base.
   - `screen_to_xyz_mm` (**F1**) projects `(sx, sy, h_mm)` onto the fitted flat tablet plane (`p0`, `u`, `v`, normal `n_hat`).
   - `inverse_kinematics_mm` / `screen_to_joints` (**F2**) solves shoulder pan + 2-link Law of Cosines + vertical wrist pitch (`v_sum = 0`) for high travel (`h_travel_mm`), home parking (`home_screen_xyz`), top-down cursor acquisition (`h_hover_mm`), and clear-air hover moves.
2. **Unidirectional Clear-Air Hover Sweep (`_sweep_to` via F2 + F6):**
   - Before each alignment step, the stylus lifts by `sweep_clearance_mm` (`6.5 mm`) to a consistent lead point and glides into the target aim direction so gear backlash always settles from the same side — including tight corners (`Top-Left`, `Bottom-Left`, `Bottom-Right`).
   - A self-bounded hover ceiling trim loop (`hover_h_ceil_max_trims`, `hover_h_ceil_mm`, `hover_h_ceil_min_cmd_mm`) keeps bottom-row hovers cleanly inside tracking range (`~7.0–8.8 mm`) even when moving toward maximum reach.
3. **5-Parameter Downward Drop Compliance + Pan Coupling (Formulas F3 + F4):**
   - `vertical_drop_joints` (**F3**) computes the differential straight-down move along desk `-Z` from live encoder readback to calibrated touch depth (`h_left_mm = -0.8`, `h_right_mm = -0.85`).
   - Because servos droop slightly under gravity/load during a fast vertical drop, `predict_actual_drop_joints` (**F4**) predicts physical post-drop angles using 5 fitted universal constants (`shoulder_lift`, `elbow_flex` gain + deadband, `wrist_flex`, and elastic `shoulder_pan_coupling = 0.0316 * dL_cmd * sin(psi)`), projecting hover aim back via F0+F1 (`87.5%` Leave-One-Zone-Out across 48 registered clicks).
4. **Ratio-Matched Inverse-Compliance Vertical Release Lift (Formula F5):**
   - Uncompensated upward vertical moves cause wrist-pitch diving into the glass or stalling at extended bottom reach. `compensated_vertical_lift_joints` (**F5**) scales each joint's upward delta inversely by its learned tracking efficiency (`servo_lift_model`) with a uniform scalar envelope (`max_lift_cmd_deg = 24.0`), keeping physical velocity collinear with straight-up `-Z -> +Z` lift (`6.76–11.89 mm` clearance, **0 drags across all 9 zones**).
5. **Cosine Trajectory Blending (Formula F6), Idle Motor Release, & Pre-Demo Audit:**
   - Every multi-tick motion (`move_smooth`, `_move_chunked`, `_move_from_cmd`) follows cosine easing (**F6**).
   - After `idle_release_s` (`20 s`) of inactivity—or via `POST /release` or clean server shutdown—the arm clears the tablet via **F5**, lowers gently to its calibrated off-screen rest pose (`rest_screen_xyz` via **F2**), and disables motor torque so motors stay cool and save power (re-enabling cleanly on the next command).
   - Before any Test Ground demo, a lightweight read-only **Formula Auditor** check verifies that every autonomous command matches Formulas F0–F6 and `rsi_log.md` 1:1 with zero hardcoded poses, heuristics, or `.get()` fallbacks.

---

## 2. Major Approaches Tried Along the Way

| Phase | Approach Tried | What Happened & Why We Changed It |
| :--- | :--- | :--- |
| **1. Early 2D Prototypes** | Fixed degree lifts/dips + linear Y-parallax slope + multi-step hop-and-refine loop | Hopping out of hover tracking broke cursor feedback on misses, causing integral windup flings, extended-reach gravity stalls, and dragging across tablet tilt differences. Replaced entirely by continuous 3D millimeter kinematics on a fitted flat tablet plane. |
| **2. Multi-Agent RSI Team** | Full 7-role autonomous multi-agent team (`orchestrator`, `runner`, `video-critic`, `judge`, `engineer`, `pm`) | In practice, heavy multi-agent handoffs added coordination overhead and stale state drift. We dropped the multi-agent team workflow in favor of a tight direct engineering loop backed by **one** focused read-only **Formula Auditor** pre-demo gate. |
| **3. Early 3D Lift Fixes** | Uncompensated geometric vertical lift (**F3** upward) or hardcoded joint lift-ramp arrays | Uncompensated **F3** upward commands caused large wrist pitch dives during retract (`WRONG_BUTTON` / glass scrapes), while hardcoded lift arrays violated pure-formula rules and saturated `shoulder_lift`. Solved cleanly by **F5** ratio-matched inverse compliance + uniform scalar envelope. |
| **4. Slower / Deeper Touch Timing** | Increasing `left_drop_duration_s` (`0.20 s`), `left_settle_s` (`0.06 s`), `h_left_mm` (`-0.9`), and `right_drop_duration_s` (`0.22 s`) | Slower descent caused small lateral nib creep on initial glass contact, aborting Windows Ink Press-and-Hold (`4/9` wrong-button faults). Restoring crisp `0.16 s` / `0.02 s` left and `0.17 s` right drops reduced wrong-button faults to **0 / 9**. |
| **5. Touch vs. Registered Compliance Fitting** | Fitting Formula **F4** solely on encoder/cursor readback at `s5_touch` | Windows Ink registers pointer down ~6–7 px lower as upward release begins, leaving systematic `+Y` misses on centered touches. Fitting the exact same 5 universal **F4** constants directly against registered Test Ground hits lifted Leave-One-Zone-Out accuracy from `79.2%` to **`87.5%`** (`8/9` first-try pass, `0` drags, `0` wrong buttons). |

---

## 3. Recalibration & Cross-Session Maintenance

Because all arm geometry and compliance constants live in [`tablet_tools/kinematics_3d_calib.json`](../tablet_tools/kinematics_3d_calib.json), formulas never need to be rewritten after normal hardware drift—only the learned numbers are recalculated via [`tablet_tools/warmup_recalibrate.py`](../tablet_tools/warmup_recalibrate.py) using deterministic optimization (zero heuristics or random constants):

1. **Level 1 — Normal Drift (`warmup_recalibrate.py --check-only` / `--apply-refit`):**
   - Runs a standardized 9-zone Test Ground pass (4 corners, 4 mid-edges, center).
   - If accuracy drops below threshold or drags appear, re-fits **only** the 5 universal downward **Formula F4** compliance parameters (`servo_drop_model`, `least_squares` against fresh registered click shifts) and, when release drags or large Y-drift occur, the 3 upward **Formula F5** motor tracking efficiencies (`servo_lift_model`).
   - Holds out each target zone in turn (**Leave-One-Zone-Out**) and backs up + updates `kinematics_3d_calib.json` **only** if out-of-sample cross-validation improves, followed by the Formula Auditor check and in-place reload.
2. **Level 2 — Physical Setup Moved (`manual_calibrate_3d.py` + Level 1):**
   - If the tablet, stylus mount, or arm base physically moved, run [`tablet_tools/manual_calibrate_3d.py`](../tablet_tools/manual_calibrate_3d.py) (9 zero-force guided touches) to re-fit the flat tablet plane and pen vector, then run Level 1 (`--apply-refit`) to refresh compliance parameters.
