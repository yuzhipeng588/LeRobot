# Pure-Formula 3D SO-101 Drawing Tablet Controller

Closed-form 3D physical kinematics, learned downward/upward compliance compensation, and vision-verified Test Ground automation for an **SO-101** follower arm holding a stylus over a fixed flat drawing tablet.

Every autonomous arm command in `/click` and `/home` is computed exclusively from declared closed-form mathematical equations (**Formulas F0–F6**) using learned calibration constants stored in `tablet_tools/kinematics_3d_calib.json` — with **zero** hardcoded joint poses, **zero** hardcoded motor degree offsets, **zero** per-target lookup tables, and **zero** silent parameter fallback defaults.

---

## Repository Layout

| Path | Purpose |
| :--- | :--- |
| `tablet_tools/kinematics_3d.py` | Closed-form 3D forward kinematics (**F0**), tablet plane projection (**F1**), inverse kinematics (**F2**), differential vertical drop (**F3**), 5-parameter downward servo drop + pan coupling compliance (**F4**), and ratio-matched inverse-compliance vertical lift (**F5**), plus compliance fitting helpers and standalone self-test. |
| `tablet_tools/tablet_server.py` | Hardware executor HTTP server (`127.0.0.1:8766`). Executes `/click`, `/home`, and `/release` solely via Formulas F1–F6, auto-releases arm torque after `idle_release_s` (`20 s`) and on clean shutdown, auto-wakes on next command, and enforces safety guards. |
| `tablet_tools/tablet_control.py` | Cosine-blended trajectory interpolation (**F6**, `move_smooth`) and Windows cursor / button-state readers. |
| `tablet_tools/kinematics_3d_calib.json` | Single source of truth for calibrated arm geometry, tablet plane vectors, target heights (`h_left_mm`, `h_right_mm`, `h_hover_mm`, `h_release_mm`, `h_clear_mm`, `h_travel_mm`), 3D home & low off-screen rest coordinates (`home_screen_xyz`, `rest_screen_xyz`), learned `servo_drop_model` & `servo_lift_model`, and `motion_params`. |
| `tablet_tools/calib_3d_samples.json` | Zero-force manual 3D touch samples used to fit link/plane geometry. |
| `tablet_tools/manual_calibrate_3d.py` | Interactive hands-free 9-dot calibration and human demonstration fitter (Level 2 physical move recalibration). |
| `tablet_tools/warmup_recalibrate.py` | Cross-session 9-zone warm-up check & LOZO-validated compliance recalibrator (Level 1 normal drift refit). |
| `tablet_tools/test_ground.py` | Simulated full-screen OpenCV + Win32 Test Ground (`1285 x 1040`, port `8768`) that scores left/right click accuracy (`radius = 10`, pass `<= 11 px`), drag faults, wrong-button faults, and raw pointer events. |
| `tablet_tools/vision_stream.py` | Multi-camera ring-buffer HTTP daemon (`127.0.0.1:8767`) for side-profile & screen video verification. |
| `tablet_tools/rsi_log.md` | Authoritative `Declared Control Formulas (F0–F6)` spec and chronological hardware benchmark ledger. |
| `.agent/skills/` | Safe 3D tablet-control & Pre-Demo Formula Audit guide (`so101-tablet-control`). |
| `docs/APPROACH.md` | Concise summary of the final pure-formula 3D approach and brief retrospective of prior approaches tried. |

---

## Declared Control Formulas (F0–F6)

Full equations and symbol definitions live in [`tablet_tools/rsi_log.md`](tablet_tools/rsi_log.md#declared-control-formulas-authoritative-spec--model-v7--2026-12-08) and as inline `# FORMULA Fk` comments directly above every arm command in [`tablet_tools/kinematics_3d.py`](tablet_tools/kinematics_3d.py) and [`tablet_tools/tablet_server.py`](tablet_tools/tablet_server.py):

- **F0 (`forward_kinematics_mm`):** 3D pen-tip coordinates from cylindrical joint angles and calibrated link offsets.
- **F1 (`screen_to_xyz_mm` / `xyz_to_screen`):** Exact affine + normal projection between `(sx, sy, h_mm)` screen pixels/millimeters and 3D desk coordinates.
- **F2 (`inverse_kinematics_mm` / `screen_to_joints`):** Closed-form shoulder pan + 2-link Law of Cosines + constant vertical wrist pitch sum (used for `home_screen_xyz`, `rest_screen_xyz` cool-down pose, `h_travel_mm`, `h_hover_mm`, unidirectional `_sweep_to`, and calibrated hover ceiling trims).
- **F3 (`vertical_drop_joints`):** Differential straight-down move along desk `-Z` from live encoder readback to `target_h_mm`.
- **F4 (`predict_actual_drop_joints` / `predict_drop_shift_px`):** 5-parameter learned downward servo compliance (`shoulder_lift`, `elbow_flex` gain + deadband, `wrist_flex`, and elastic `shoulder_pan_coupling`) projected back into hover-aim compensation.
- **F5 (`compensated_vertical_lift_joints`):** Ratio-matched inverse upward compliance + uniform scalar envelope scaling (`max_lift_cmd_deg`) so `shoulder_lift`, `elbow_flex`, and `wrist_flex` break tablet contact straight upward with zero wrist dive or drag.
- **F6 (`move_smooth` / `_move_chunked` / `_move_from_cmd`):** Cosine trajectory blending $\mathbf{q}(i) = \mathbf{q}_0 + \frac{1}{2}(1 - \cos(\frac{\pi i}{N}))(\mathbf{q}_1 - \mathbf{q}_0)$.

Manual passthrough endpoints (`/send_joints`, `/move_joints`) are isolated for interactive teleoperation and are never invoked by autonomous `/click` or `/home` flows.

> **Agent End-to-End Click Workflow (Zero-Heuristic Separation):**
> - [`tablet_tools/vision_stream.py`](tablet_tools/vision_stream.py) passively streams raw desktop + camera frames (`GET :8767/snapshot`, `/save_video`) with zero task logic.
> - **The AI agent / subagent** inspects the screen image directly, maps any requested button into desktop screen coordinates, sends plain `{"x", "y", "button"}` to [`tablet_tools/tablet_server.py`](tablet_tools/tablet_server.py) (`POST :8766/click`), visually verifies the outcome, and decides whether to retry or release (`POST :8766/release`). Never add vision, screenshots, or UI heuristics to `tablet_server.py`. See [`.agent/skills/so101-tablet-control/SKILL.md`](.agent/skills/so101-tablet-control/SKILL.md).

---

> See [`docs/APPROACH.md`](docs/APPROACH.md) for a concise walkthrough of the final pure-formula 3D controller design and the major approaches tried along the way.

## Pre-Demo Formula Audit Workflow

Before any live Test Ground demo is executed (see `.agent/skills/so101-tablet-control/SKILL.md`), a read-only **Formula Auditor** checks that:
1. Every autonomous arm movement in `/click` and `/home` computes angles exclusively from Formulas F0–F6 using constants in `kinematics_3d_calib.json`.
2. Code `# FORMULA Fk` comments match `Declared Control Formulas` in `tablet_tools/rsi_log.md` 1:1.
3. Zero hardcoded joint poses, degree offsets, lift ramps, per-target lookup tables, or `.get(..., fallback)` parameter defaults exist.

---

## Verified Benchmark — Full-Screen 9-Target 3×3 Cold ONE-TRY Run (Model v7.9)

Tested cold (one attempt per dot, zero retries, `1285 x 1040` Test Ground window, `radius = 10`, pass `<= 11 px`):

- **Overall Score:** **8 / 9 (88.9%)** — **5 / 5 (100%)** Top & Center screen, **3 / 4 (75%)** Bottom & Mid-Right screen
- **Drag Faults:** **0 / 9**
- **Wrong-Button Faults:** **0 / 9** (all 5 left clicks and all 4 right clicks dispatched cleanly)
- **Early Grazes:** **0 / 9**
- **Raw Pointer Events:** Exact **18** (`10` on Screen 1 + `8` on Screen 2 — strict 1:1 `DOWN`/`UP` pairs)
- **Vertical Release Lift:** **6.76 – 11.89 mm** straight up after every click

| Zone | Target `(x, y)` | Button | Registered Distance | Release Lift | Result |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Top-Left | `(180, 220)` | Left | `4.47 px` | `9.43 mm` | PASS |
| Top-Center | `(640, 240)` | Right | `5.39 px` | `9.02 mm` | PASS |
| Top-Right | `(1060, 250)` | Left | `9.43 px` | `8.34 mm` | PASS |
| Mid-Left | `(170, 540)` | Right | `2.24 px` | `11.85 mm` | PASS |
| Center | `(640, 540)` | Left | `9.85 px` | `11.89 mm` | PASS |
| Mid-Right | `(1080, 560)` | Right | `10.82 px` | `11.02 mm` | PASS |
| Bottom-Left | `(160, 930)` | Left | `14.00 px` | `6.76 mm` | MISS (`0` drag, exact `X`) |
| Bottom-Center | `(640, 920)` | Right | `7.28 px` | `10.53 mm` | PASS |
| Bottom-Right | `(1060, 950)` | Left | `4.12 px` | `9.04 mm` | PASS |

---

## Quickstart

Set `LEROBOT_ROOT` if your LeRobot checkout / `.venv` lives outside the parent directory, then run the 3D math self-test or launch the HTTP server:

```powershell
# 1. Verify closed-form 3D FK/IK and compliance math (Model v7.9)
python tablet_tools/kinematics_3d.py

# 2. Start the SO-101 hardware controller server (requires connected SO-101 + tablet)
python tablet_tools/tablet_server.py

# 3. Launch the standalone Test Ground simulator for safe benchmarking
python tablet_tools/test_ground.py

# 4. Run cross-session 9-zone warm-up readiness check (or --apply-refit on drift)
python tablet_tools/warmup_recalibrate.py --check-only
```
