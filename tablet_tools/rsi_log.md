# SO-101 Tablet Control — Formula Spec & Experiment Ledger

> For a concise high-level summary of the final approach and lessons learned, see [`docs/APPROACH.md`](../docs/APPROACH.md).

## Current System Overview (Model v7.9 — Pure-Formula 3D Control)
- **Hardware & Services:**
  - `tablet_server.py` (`http://127.0.0.1:8766`): pure closed-form 3D hardware executor (**Formulas F1–F6**) reading calibrated constants strictly from `kinematics_3d_calib.json` (zero hardcoded poses/offsets, zero `.get()` fallbacks). Supports in-place reload via `POST /restart`.
  - `kinematics_3d.py`: exact 3D kinematics (**F0–F2**), differential vertical drop (**F3**), 5-parameter learned drop compliance + elastic pan coupling (**F4**), and ratio-matched inverse-compliance vertical lift (**F5**).
  - `vision_stream.py` (`http://127.0.0.1:8767`): multi-camera rolling buffer exporting `.mp4` verification recordings via `GET /save_video`.
  - `test_ground.py` (`http://127.0.0.1:8768`): full-screen `1285 × 1040` benchmark simulator (`radius = 10`, pass `<= 11 px`, dot button field `required`).
- **Pre-Demo Gate:** Run `python tablet_tools/kinematics_3d.py` self-test + read-only **Formula Auditor** verification before any Test Ground demo.
- **Note on Historical Entries Below:** Iterations `0–3` and the earlier experiments below document the progression from early 2D angle-offset prototypes and an initial multi-agent RSI workflow (later simplified to a direct engineering loop + Formula Auditor gate) up through the final `Declared Control Formulas (Model v7)` spec and `Run 29` (`8/9 = 88.9%`, `0` drags, `0` wrong buttons).

---

## Early Historical Log (Pre-3D Archive)

### Iter 0 — Baseline Video-Diagnosed Run (`task-1546`, 2026-12-06)
- **Model:** Online linear parallax (`drop_dx_0=-6, drop_dy_0=16, drop_dy_y=36`), flat `d_lift_left=2.0, d_lift_right=2.7`, `lift_hov_off=-3.3/-3.2/-3.0`.
- **Result:** `1/6` (`L: 1/3, R: 0/3`), `Drags: 8`, `WrongBtn: 2`, `49.06 s`.
- **Video Findings (`tg_video_diag.mp4`):**
  1. **Dot 5 `(423, 827)` (`00:37–00:38`):** Parallax aim landed **dead center** `(423, 833)` (`6 px` error, `0` drags), but `d_lift_left=2.0°` hovered ~1 mm above glass without triggering click.
  2. **Dot 1 (`00:12–00:14`):** `lift_hov_off=-3.3°` at top grazed/clicked Dot 1 during hover refinement (causing drags).
  3. **Dots 1, 2, 3, 6 (`00:06, 00:15, 00:32, 00:42`):** Physical mouse/Alt-Tab pulled cursor off-tablet (`x=1280..1335`) mid-run.
- **Patch Applied (Pending Next Run):**
  - Raised top hover clearance (`-3.8° / -3.4° / -3.0°`), deepened Y-banded drop (`d_lift_left: 2.3/2.5/2.7°`, `d_lift_right: 3.0/3.1/3.3°`, `hold_s_left: 0.08 s`), added off-tablet SGD guard (`x <= 1265, y <= 1005`), reloaded `:8766/restart`.

### Iter 1 — Post-Y-Band Video-Verified Run (`rsi_iter_1.mp4`, 2026-12-06)
- **Result:** `2/6` (`L: 0/3`, `R: 2/3`), `Drags: 3`, `WrongBtn: 1`, `49.69 s`. (`0` external mouse interference.)
  - `#1 (654,670) R`: MISS `23.2 px` (`pred_dy=+63.9`, `obs=+79`), Drag #1 during travel `(608,323)`.
  - `#2 (944,427) L`: NO CLICK (`obs=(-19,+95)`, 0 drags; poisoned SGD to `pred_dy=+85.0`).
  - `#3 (278,608) R`: PASS `11.0 px` (`obs=+74`).
  - `#4 (992,741) L`: MISS `34.8 px` (`pred_dy=+85.0`, `obs=+46`, double tap).
  - `#5 (1068,179) L`: WRONG_BUTTON `16.3 px` (got right, need left; `obs=+39`).
  - `#6 (781,859) R`: PASS `5.8 px` (`obs=+77`), Drags #2 & #3 on `#5 -> #6` travel.
- **Video Findings (`rsi_iter_1.mp4`):**
  1. **Left vs. Right `drop_dy` split (~30 px) + SGD poisoning:** Right clicks dropped `+74..+79 px` (`mean +76.7 px`), whereas Left clicks dropped `+39..+46 px`. Sharing one `drop_dy` plus updating SGD on Dot #2's unverified `+95 px` no-click swing broke both #1 (overshot below) and #4 (undershot 33 px above).
  2. **Extended-reach post-click lift stall (`00:44`–`00:46`):** On Dot #5 (aim `16.3 px`, inside hit radius!), the post-click retract stalled under gravity, leaving the pen motionless on glass `>2.3 s` → triggered Windows Right-Click (`WRONG_BUTTON`) and cascaded into Drags #2 & #3 on `#5 -> #6` travel (`00:47`–`00:49`).
  3. **Brief/shallow Left tap on #2 (`00:24`) & initial travel graze on #1 (`00:11`):** `hold_s_left = 0.08 s` didn't register nib switch on #2; travel to #1 grazed `(608,323)`.
- **Judge Verdict:** `CONTINUE` (progress vs. Iter 0; patch needed for dual-joint post-click/pre-travel lift, Left/Right split `drop_dy` + contact-gated SGD, and slightly firmer/longer Left touchdown).
- **Patch Applied (`rsi-engineer`, reloaded `:8766/restart`, `/health` OK):**
  - Added anti-stall follow-through ticks in `_dual_joint_lift` (defeating `max_relative_target=5.0` extended-reach lag) and moved `_dual_joint_lift(11°, 7°, 0.22s)` immediately after `hold_s` before SGD/JSON I/O.
  - Split Left/Right `drop_dy` via `right_drop_dy_offset = 28.0` (`drop_dy_0 = 36.0`, `drop_dy_y = 10.0`, `drop_dx_0 = -8.0`), gated SGD (`|obs_dx| < 35`, `5 <= obs_dy <= 90`, `|obs_dy - pred| <= 30`), and separated Left vs. Right SGD updates.
  - Bumped `hold_s_left: 0.08 -> 0.15 s` (all bands) and `mid_band.d_lift_left: 2.5 -> 2.7°`.

### Iter 2 — Post-Dual-Lift & Split-Parallax Run (`rsi_iter_2.mp4`, 2026-12-06)
- **Result:** `0/6` (`L: 0/3`, `R: 0/3`), `Drags: 6`, `WrongBtn: 6`, `64.37 s`. (`0` pen slip, `0` tablet shift, `0` mouse interference.)
  - `#1 (293,591) R`, `#3 (346,300) L`, `#5 (1116,456) L`: Refine ABORT (`10.2 s` each, cursor frozen at prior dot, `0` drags).
  - `#2 (542,497) L`: MISS `54.8 px` (`hover=9.4px`, `pred_dy=+42.7`, `obs_dy=+93`, `0` drags).
  - `#4 (1036,690) R`: Refine ABORT (`10.2 s`, `+3 drags, +2 wrong_btn left` at `[1021,684]`).
  - `#6 (900,529) R`: WRONG_BUTTON + DRAG (`17.1 px` inside hit radius!, `pred_dy=+71.4`, `obs_dy=+92`, `+3 drags, +4 wrong_btn left`).
- **Video Findings (`rsi_iter_2.mp4`):**
  1. **Post-lift EMR loss (`#1, #3, #5`):** Anti-stall `_dual_joint_lift` now reaches full height, so rushed `0.18 s` descent fails to re-enter EMR hover range; `tablet_server.py:400` only checked `x > 1280 or y > 1020`, missing stale on-tablet cursors and looping 10 blind hops (`~30 s` wasted).
  2. **Bottom-band hover graze (`#4`):** `bottom_band.lift_hov_off = -3.0°` grazed the glass at `(1036, 690)`.
  3. **Negative `d_wrist` (`-0.6°/-0.7°`) & L/R symmetry:** Mid-band `#2 L` (`+93 px`) and `#6 R` (`+92 px`) dropped nearly identically once `d_lift_left=2.7°`; negative `d_wrist` tilted the pen backward `+Y`, amplifying the drop swing and causing `#6` to slide `15 px` after glass contact (`[889,531] -> [895,545]`), canceling Windows Right-Click hold into `left` clicks + drags.
- **Judge Verdict:** `CONTINUE` (directly fixable software/kinematic interaction; patch descent/stale-cursor EMR acquisition, raise `bottom_band.lift_hov_off`, neutralize `d_wrist -> 0.0°`, and align L/R `drop_dy`).
- **Patch Applied (`rsi-engineer`, reloaded `:8766/restart`, `/health` OK):**
  - Added stale-cursor EMR acquisition loop (5 steps of `+0.6°` if `|pos - pre_move_pos| <= 2 px` or out of bounds, local-only), lengthened initial descent (`0.35 -> 0.40 s`), and softened refine hops (`5°/4°`, descent `0.18 -> 0.28 s`).
  - Raised `bottom_band.lift_hov_off: -3.0 -> -3.4°`.
  - Neutralized `d_wrist_left = 0.0`, `d_wrist_right = 0.0` and aligned `kinematic_drop_model` (`drop_dx_0=-8.0, drop_dy_0=42.0, drop_dy_y=32.0, right_drop_dy_offset=6.0`, widened SGD clamps).

### Iter 3 — Stale-Cursor Guard & Neutral `d_wrist=0` Run (`rsi_iter_3.mp4`, 2026-12-06)
- **Result:** `1/6` (`L: 0/3`, `R: 1/3`), `Drags: 3`, `WrongBtn: 1`, `62.13 s`. (`0` pen slip, `0` tablet shift, `0` mouse interference.)
  - `#1 (899,501) R`: MISS `78.8 px` (`hover=[913,426]` stale pre-run cursor coincidentally `7.9 px <= tol_px` from `aim` → skipped EMR acquisition, dropped in mid-air, `obs_drop=[+7,-1]`, 2x `left` MISS).
  - `#2 (502,144) L`: MISS `25.6 px` (`12.82 s`, `pred_dy=+41`, `obs_dy=+15`, `right` MISS at `[493,121]` — top-band drop is only `+15 px` and uncapped step-down grazed top glass >2.3 s).
  - `#3 (641,800) R`, `#4 (712,278) L`, `#5 (159,737) L`: Refine ABORT (`11.8 s` each, `+3 drags, +1 wrong_btn`).
  - `#6 (364,816) R`: **CLEAN PASS** `14.9 px` (`0` drags, `obs_drop=[-6,+67]`, `7.64 s`) — confirmed `d_wrist = 0.0°` completely eliminated Iter 2's post-contact slide!
- **Video Findings (`rsi_iter_3.mp4`):**
  1. **Architectural Bottleneck — Stale-Cursor Integral Windup in `5°/4°` Hop-and-Refine Loop (`#3, #4, #5`):** Hopping out of EMR on every small refine correction breaks EMR contact; when descent stops above EMR, the frozen cursor trips `stuck_x/y -> 2` (`2.1x` gain) and blindly integrates `vx/vy` up to `±120 px/step`, flinging the arm `200–330 px` off-target (`35+ s` wasted).
  2. **Stale-Cursor Bypass (`#1`):** `tablet_server.py:410` skipped EMR acquisition when `hypot(aim - stale_pos) <= tol_px`.
  3. **True `d_wrist=0` Linear `drop_dy(y)` Slope (`#2` & `#6`):** `+15 px` at `y=144` and `+67 px` at `y=816` (`drop_dy_0 ≈ 18`, `drop_dy_y ≈ 40`).
- **Judge Verdict:** `PIVOT_ESCALATE` (3-iteration budget exhausted at `1/6` with `L: 0/3` across all 3 runs due to the hop-and-refine control architecture; dispatched `rsi-pm` to propose architectural pivot to continuous in-EMR hover glide + hardened EMR acquisition).
- **M1b Architectural Pivot Applied (`rsi-engineer`, 6/6 offline unit tests PASS, reloaded `:8766/restart`, `/health` OK):**
  - Replaced `5°/4°` hop-and-refine with continuous in-EMR XY hover glide (`refine_hover_in_emr`, `duration_s=0.22 + 0.10 s`, dual-joint lifts reserved for inter-dot travel / `err > 250 px` / post-click retract).
  - Added cursor-freshness gating (freezes `vx/vy` & `stuck` when `|pos - prev| <= 1 px` after `> 12 px` move, running bounded `+0.5°` EMR re-acquisition).
  - Hardened initial EMR acquisition (`acquire_emr_hover`): removed `hypot(aim - pos) > tol_px` bypass, added `±18 px` live-ownership wiggle on coincidental match (`<= 25 px`), capped step-down at `+1.5°` top / `+2.0°` mid & bottom.
  - Recalibrated `drop_dy` prior for `d_wrist = 0.0°`: `drop_dx_0=-8.0, drop_dy_0=18.0, drop_dy_y=40.0, right_drop_dy_offset=4.0`.

### Iter 4 — M1b Run 1: Continuous In-EMR Hover Glide (`rsi_iter_4.mp4`, 2026-12-06)
- **Result:** `1/6` (`L: 0/3`, `R: 1/3`), `Drags: 2`, `WrongBtn: 2`, **`39.87 s`** (beats `<= 45 s` target! `0` windup flings, `0` mouse interference, `0` pen slip, `0` tablet shift).
  - `#1 (696,192) R`: hover `5.0 px`, `obs=[+14,+14]`, MISS `28.2 px` (`0` drags).
  - `#2 (256,861) L`: hover `6.6 px`, `obs=[-3,+31]` vs `pred=+74.1`, `right` MISS `36.1 px`, stray `left` `[570,166]` on transit from #1.
  - `#3 (835,707) R`: hover `4.7 px`, `obs=[-1,+9]` vs `pred=+63.7`, MISS `52.5 px` (`0` drags).
  - `#4 (1076,844) L`: ABORT `23.8 px`, 3x stray `left` `[1100,786]`.
  - `#5 (1104,255) R`: **PASS** `15.5 px`, `obs=[0,0]`, 2x `WRONG_BUTTON (got left)` at `[1096,239]` before PASS.
  - `#6 (1096,615) L`: ABORT `EMR hover lost` (`31.6 px`), stray `left` `[1114,204]` on transit from #5.
- **Video Findings (`rsi_iter_4.mp4`):**
  1. **M1b glide is a major win:** Total time dropped `62.13 s -> 39.87 s`, `0` integral-windup flings, `4.7–6.6 px` hover precision.
  2. **Single Root Bug (`refine_hover_in_emr`):** Treating `move_dist > 12 px` + `|Δpos| <= 1 px` as "EMR lost" mistook **SO-101 gear backlash / pan reversal deadband** for EMR loss and stepped `lift_hov_off` down `+0.5°` repeatedly onto the glass — simultaneously causing `#4/#5` grazes, collapsed `obs_drop_dy` (`+31, +9, 0 px`), `#2` over-compression `>2.3 s` stall (`right` on Left dot), and `#6` false EMR abort.
  3. **Top-band transit grazes:** `[570,166]` and `[1114,204]` on departure from top-band dots `#1` and `#5`.
- **Judge Verdict:** `CONTINUE` (M1b Run 1; fix backlash-vs-EMR-loss in `refine_hover_in_emr`, bump post-click dual-joint lift to `13°/8°`, keep `drop_dy` priors intact, update offline unit tests before Iter 5).
- **Patch Applied (`rsi-engineer`, 5/5 offline unit tests PASS, reloaded `:8766/restart`, `/health` OK):**
  - Raised `refine_hover_in_emr` frozen-cursor threshold `12 -> 45 px` (small-move stalls treated as SO-101 gear backlash with `0` Z step-down and bounded `<= 1.6x` boost) and capped global EMR step-down at `+1.0°` across all bands.
  - Subtracted acquisition `delta_hov` from `d_lift` (`>= 1.5°`) to prevent touchdown over-compression; bumped `_dual_joint_lift` & `j_hi` to `13°/8°` (`sh_moved >= 7.0°, el_moved >= 5.5°`) to eliminate top-band transit grazes; added `base_lift_hov_off`, `lift_hov_off`, `emr_step_downs` telemetry.

### Iter 5 — M1b Run 2: Backlash Fix & `13°/8°` Lift (`rsi_iter_5.mp4`, 2026-12-06)
- **Result:** `1/6` (`L: 1/3` — FIRST clean Left-click PASS on `r=14px`!, `R: 0/3`), `Drags: 4`, `WrongBtn: 1`, **`37.29 s`** (`0` inter-dot transit drags, `0` windup flings, `0` mouse/slip/shift).
  - `#1 (761,356) L mid`: **PASS** (`hit=[751,358]`, `0` drags, `4.82 s`, `lift_hov=-2.9 (1 step_down)`, actual click drop `[-4,+34 px]` matched `pred=[-3.6,+33.7]` to `<0.5 px`!).
  - `#2 (1069,601) R`, `#3 (367,573) R` (abort), `#4 (425,769) L`, `#5 (767,708) L`, `#6 (244,809) R` (`WRONG_BUTTON` left on approach): all started skimming/touching glass at `-3.4°..-2.9°`, causing `+4` hover drags and collapsed `obs_drop_dy = 0..+16 px` (`30–68 px` misses above dots).
- **Video Findings (`rsi_iter_5.mp4`):**
  1. **`13°/8°` dual-joint lift = `0` transit drags** across all 6 dots; speed `37.29 s` well under `45 s`.
  2. **Root Cause (Bottom-of-EMR Hover):** Starting at `lift_hov_off = -3.4°` dropped directly to the **bottom edge (0–2 mm)** of Wacom EMR on `y >= 570`, reporting a live cursor (`0 step_downs`) while skimming/pinned on the glass! Only `#1` started above glass and locked onto the **top edge of EMR** (`0` drags, `<0.5 px` parallax match, `PASS`).
- **Judge Verdict:** `CONTINUE` (clear forward progress; implement **Top-of-EMR Auto-Acquisition** starting above EMR at `-5.4/-5.2/-5.6°`, `elbow_hov_off=-1.0°`, acquisition cap `+3.0°`, remove `d_lift - delta_hov` subtraction, calibrate `d_lift` for top-of-EMR drops, pass offline unit tests before Iter 6).
- **Patch Applied (`rsi-engineer`, offline unit tests PASS, reloaded `:8766/restart`, `/health` OK):**
  - Raised `base_lift_hov_off` above EMR ceiling (`-5.4 / -5.2 / -5.6°`) and `elbow_flex_hover_deg: -0.5 -> -1.0°`; separated `acquire_emr_hover` cap (`+3.0°`, fast `0.16s/0.08s` `+0.5°` steps stopping on first live cursor) from `refine_hover_in_emr` cap (`+1.0°` relative to acquired top-of-EMR height).
  - Removed `d_lift - delta_hov` subtraction; calibrated top-of-EMR drops (`d_lift_left: 3.0/3.2/3.3°`, `d_lift_right: 3.5/3.6/3.8°`) and restored `kinematic_drop_model` (`drop_dx_0=-4.0, drop_dy_0=16.0, drop_dy_y=39.0, right_drop_dy_offset=4.0`).

### Iter 6 — M1b Run 3: Top-of-EMR Auto-Acquisition (`rsi_iter_6.mp4`, 2026-12-06)
- **Result:** `2/6` (`L: 0/3`, `R: 2/3` — `#4` & `#5` PASS!), **`0` refine aborts**, `0` windup flings, `Drags: 3`, `WrongBtn: 1`, **`41.01 s`** (`0` mouse/slip/shift).
  - `#1 (877,422) L mid`: landed **`6.1 px` dead-center** (`0` drags, `obs=[-6,+28]`), `lift_hov=-3.2` (`4 step_downs`), buried to `0.0°` → post-click lift stall `>2.3 s` → `WrongBtn: 1`.
  - `#2 (616,423) R mid`: `lift_hov=-5.2 (0 step_downs)`, `obs=[-5,-1]`, `+1 drag`, MISS above.
  - `#3 (795,159) L top` & `#6 (1083,524) L mid`: `6` fast `0.08 s` step-downs overshot EMR wake-up onto glass (`-2.4° / -2.2°`), stacking `d_lift_left` buried nib to `+0.6° / +1.0°` → `left + right` MISS.
  - `#4 (1066,168) R top` & `#5 (820,635) R bot`: **PASS** (`dy=15 px`, touch floor `-1.9° / -1.8°`, `obs=[-6,+6]` & `[-6,+25]`), `+1` transit graze each.
- **Video Findings (`rsi_iter_6.mp4`):**
  1. **Touch-floor law verified:** Passing dots touched at **`rough_lift - 1.9°..-1.8°`**; all 3 Left dots stacked `d_lift_left` on `4–6` fast `0.08 s` step-downs, burying nib to `0.0°..+1.0°` and pinning it `>2.3 s` (triggering Windows Right-Click).
  2. **Zero-variance X drop & clean Y drop:** Across all 3 clean drops (`#4, #1, #5`), `obs_dx = -6, -6, -6 px` and `obs_dy = +6 / +28 / +25 px`.
- **Judge Verdict:** `CONTINUE` (strong monotonic progress; slow `acquire_emr_hover` settle `0.08 -> 0.14 s`, cap `lift_hov_off <= -3.6°`, enforce touch-floor clamp `-1.5°` L / `-1.3°` R with `d_lift >= 1.6°`, update `drop_dx_0=-6, drop_dy_0=10, drop_dy_y=20, right_drop_dy_offset=0`, pass unit tests before Iter 7).
- **Patch Applied (`rsi-engineer`, offline unit tests PASS, reloaded `:8766/restart`, `/health` OK):**
  - Added `MAX_HOVER_LIFT_OFF = -3.6` hard hover ceiling in `acquire_emr_hover` (sleep `0.08 -> 0.14 s`) & `refine_hover_in_emr`; added `compute_clamped_d_lift` (`touch_floor = -1.5°` L / `-1.3°` R, `d_lift_eff >= 1.6°`) + telemetry (`d_lift_eff`, `target_touch_off`); added `0.06 s` top-band post-lift settle; updated `kinematic_drop_model` (`drop_dx_0=-6.0, drop_dy_0=10.0, drop_dy_y=20.0, right_drop_dy_offset=0.0`).

### Iter 7 — M1b Run 4: Depth-Floor Clamp & `0.14 s` EMR Settle (`rsi_iter_7.mp4`, 2026-12-06)
- **Result:** `2/6` (`L: 0/3`, `R: 2/3` — `#2` PASS `11.7 px`, `#4` PASS `8.5 px`), `Drags: 4`, `WrongBtn: 1`, **`29.19 s`** (record speed! `0` windup flings, `0` mouse/slip/shift).
  - `#1 (1064,603) L bot`: landed **`7.6 px` dead-center** (`target_touch_off=-2.3°`, `3.64 s`), but plunge grazed `[1041,588]` and fired `WRONG_BUTTON #1 (right)` `1.43 s` later.
  - `#2 (323,584) R mid` & `#4 (270,778) R bot`: **PASS** (`11.7 px` & `8.5 px`), `+1` drag each (`#2` plunge `[396,544]`, `#4` mid-transit swoop `[388,263]`).
  - `#3 (554,169) L top` & `#5 (885,393) R mid`: EMR acquisition ABORT (`3 step_downs`, stopped at `-3.9° / -3.7°` by global `-3.6°` cap while visibly 15–20 mm above glass).
  - `#6 (912,864) L bot`: mid-transit swoop drag `[882,544]`, refine ABORT `22.6 px`.
- **Video Findings (`rsi_iter_7.mp4`):**
  1. **Mid-Transit Joint-Space Swoop (`#4 [388,263]`, `#6 [882,544]`):** Simultaneous `move_smooth(j_hi)` lets gravity-assisted `elbow_flex` drop faster than gravity-opposed `shoulder_lift` rises on top->bottom transits!
  2. **Fast `j_hi -> j_hov` Plunge Overshoot (`#1 [1041,588]`, `#2 [396,544]`):** `0.40 s` descent from `13°/8°` overshoots under gravity inertia on lower-mid/bottom dots.
  3. **Global `-3.6°` Cap Too High for Top/Upper-Mid (`#3, #5`):** Clean EMR hover is `-1.3..-1.7°` at top and `-2.5..-2.8°` at mid (`learned_physics.json`), requiring Y-banded `MAX_HOVER_LIFT_OFF`.
- **Judge Verdict:** `CONTINUE` (final Phase-2 budgeted run Iter 8: enforce `elbow_flex = min(cur_elbow, j_hi["elbow_flex"])` during horizontal transit, soften descent `0.40 -> 0.55 s` + raise bottom start to `-6.2°`, use Y-banded `MAX_HOVER_LIFT_OFF` `-2.2 / -2.8 / -4.0°`, keep `compute_clamped_d_lift`, pass unit tests before Iter 8).
- **Patch Applied (`rsi-engineer`, offline unit tests PASS, reloaded `:8766/restart`, `/health` OK):**
  - Added `compute_safe_transit_joints` (`elbow_flex = min(cur_elbow, j_hi["elbow_flex"])`) to eliminate top->bottom mid-transit swoop; softened `j_hi -> j_hov` descent `0.40 -> 0.55 s`.
  - Replaced global `-3.6°` with Y-banded `max_hover_lift_off_for_band` (`-2.2 / -2.8 / -4.0°`), fixed loop boundary to reach exact band cap, raised bottom start `-5.6 -> -6.2°` (top `-5.4 -> -4.8°`), and restored `kinematic_drop_model` (`-6.0, 10.0, 20.0, 0.0`).

### Iter 8 — M1b Run 5: Safe Transit + Soft Descent + Y-Banded Hover Cap (`rsi_iter_8.mp4`, 2026-12-06)
- **Result:** `1/6` (`L: 1/3` — `#4 L top` CLEAN PASS `0 drags, 0 wrong_btn`, `R: 0/3`), `Drags: 2` (`0` drags through Dot #4!; `0` transit drags; `0` plunge drags), **`WrongBtn: 0`**, **`29.01 s`** (record speed! `0` windup flings, `0` mouse/slip/shift).
  - `#1 (622,648) L`, `#2 (979,623) R`, `#3 (204,665) R`: `0` drags, hit abrupt `-4.0°` bottom-band cap at `y=623..665` (EMR acquisition ABORT).
  - `#4 (518,303) L top`: **CLEAN PASS** (`lift_hov=-2.3°`, `d_lift_eff=1.6°`, `target_touch_off=-1.5°`, `0` drags, `0` wrong_btn).
  - `#5 (315,272) R top`: ABORT after hover graze (`+1 drag`); TG saw `left (t=851.46)` -> **`right (t=851.97, +0.51 s)`** -> `left (t=852.02, +0.05 s)`.
  - `#6 (444,736) L bot`: `0` transit swoop, `lift_hov=-6.2° (0 step_downs)`, `hover=4.1 px`, dropped `obs=[-20,+52]` (`22.4 px` MISS), fired **`right`** on a `<1 s` `0.15 s` Left click!
- **Video Findings (`rsi_iter_8.mp4`):**
  1. **Verified Keepers:** `compute_safe_transit_joints` + `0.55 s` soft descent achieved **`0` transit drags, `0` plunge drags, `0` windup flings, `29.01 s`**.
  2. **CORRECTION (Live Camera Verified by User/Main Session):** The Wacom pen barrel side-button hypothesis was **ruled out** — white tape and gripper jaws wrap **above** the lower barrel rocker buttons. The **true root cause** of premature `<ButtonPress-3>` (`right`) on `#5` (`+0.51 s`) and `#6` (and Iter 7 `#1`) is **early glass contact during hover/soft-descent (or lingering near glass on retract)**, starting Windows' `2.3 s` Press-and-Hold Right-Click timer early before/during the click phase!
  3. **Discontinuous `y=600` Cap Cliff (`#1–#3`):** Abrupt jump from `-2.8°` to `-4.0°` at `y=600` blocked `y=623..665` acquisition; needs smooth continuous `max_hover_lift_off(y)` (`-2.2°` at `y=160` -> `-3.2°` at `y=650` -> `-4.0°` at `y>=780`) + `drop_dy_y: 20 -> 32`.
- **Judge Verdict:** `PIVOT_ESCALATE` (overturned to software-only continuation after live camera ruled out barrel-button blocker; resume autonomous Iter 9..13 with smooth `max_hover_lift_off(y)`, `drop_dy_y=32`, and crisp left-click retract).
- **Patch Applied (`rsi-engineer`, offline unit tests PASS, reloaded `:8766/restart`, `/health` OK):**
  - Replaced abrupt `y=600` cliff with smooth continuous `max_hover_lift_off_for_y(y)` (`160 -> -2.3°`, `650 -> -3.2°`, `780 -> -4.0°`) and `base_hover_lift_off_for_y(y)` (`160 -> -4.8°`, `780 -> -6.2°`).
  - Recalibrated `kinematic_drop_model` (`drop_dx_0=-7.0, drop_dy_0=12.0, drop_dy_y=32.0, right_drop_dy_offset=0.0`), set `hold_s_left=0.12 s`, and crisped post-click retract `duration_s=0.20 s`.

### Iter 9 — Smooth Hover Curve & `drop_dy_y=32` (`rsi_iter_9.mp4`, 2026-12-06)
- **Result:** `1/6` (`L: 0/3`, `R: 1/3` — `#4 R` PASS `8.0 px`, `#5 R` missed by `3 px` at `21.0 px`), `Drags: 3`, `WrongBtn: 2`, `Aborts: 2`, **`42.55 s`** (`0` windup flings, `0` mouse/slip/shift).
  - `#1 (720,602) L` & `#6 (1040,650) L`: ABORT (`-3.11° / -3.2°` cap still ~10–15 mm above EMR in `y=600..665` zone).
  - `#2 (519,470) R`: `d_lift_eff=1.6°` (clamped ~half of nominal `3.6°`) dropped only `+14 px` vs unscaled `pred_dy=+31.8 px` → missed `26 px` above (`0` drags).
  - `#3 (849,240) L`: `max(1.6, ...)` overrode `touch_floor=-1.5°` → drove `-2.481 + 1.6 = -0.881°`, pinning nib `>2.3 s` (`left + right`) and stalling `0.20 s` retract → cascaded into `#4` sagged onto glass (`+1 drag, +2 wrong_btn` before `#4` PASS).
  - `#5 (1012,826) R`: stalled `0.20 s` retract off `#4` caused `+2` transit drags (`[1079,276]`, `[976,680]`); drop `obs=[-15,+66]` missed `18 px` hit radius by only `3 px` (`21.0 px`).
- **Judge Verdict:** `CONTINUE` (strictly enforce `touch_floor` in `compute_clamped_d_lift` + scale `pred_drop_dy` by `d_lift_eff / d_lift_nominal` before refine; shift `max_hover_lift_off_for_y` knee to `y=660`; restore post-click `_dual_joint_lift` `0.30 s` + 8 follow-through ticks; bump `drop_dy_y: 32 -> 38`; update offline unit tests before Iter 10).
- **Patch Applied (`rsi-engineer`, offline unit tests PASS, reloaded `:8766/restart`, `/health` OK):**
  - Strictly enforced `touch_floor` (`-1.5° L / -1.3° R`, `min_d_lift=0.8°`) in `compute_clamped_d_lift` and added `compute_scaled_drop` pre-refine (`aim` scaled by `d_lift_eff / d_lift_nominal`; SGD gated to `drop_scale >= 0.85`).
  - Shifted hover curve knee to `y=660` (`max: 160->-2.2°, 660->-2.6°, 760->-4.0°`; `base: 160->-4.8°, 660->-5.2°, 760->-6.2°`), restored post-click `_dual_joint_lift` `0.30 s` + 8 follow-through ticks (`sh>=8.0°, el>=6.0°`), and bumped `drop_dy_y: 32 -> 38`.

### Iter 10 — Strict Floor, Scaled Drop & `y=660` Knee (`rsi_iter_10.mp4`, 2026-12-06)
- **Result:** **`3/6`** (`L: 2/3, R: 1/3` — **BEST SCORE YET!** `#1 L` PASS, `#3 L` PASS*, `#5 R` CLEAN PASS `0 drags`), **`0` aborts**, `0` windup flings, **`0` spurious right-clicks on Left dots**, **`43.13 s`**, `Drags: 6`, `WrongBtn: 1` (`#2 R` arrival graze). (`0` mouse/slip/shift.)
- **Video Findings (`rsi_iter_10.mp4`):**
  1. **Mid-sweep diagonal drags (`#2->#3 [732,368]`, `#5->#6 [413,332]`):** `move_smooth(j_transit, 0.42s)` ran open-loop without checking `shoulder_pan` arrival, plunging `j_hov` mid-pan; redundant 2nd pre-travel `_dual_joint_lift` wasted ~6 s.
  2. **Mid-band arrival graze (`#2 -5.02°`, `#3 -5.07°`, `0 step_downs`):** Mid-Y/right surface bow means `-5.0°` already grazed glass (`#2` `WRONG_BUTTON left` + drags).
  3. **Radial `drop_dx(x)`:** Far-left `#6 (x=282)` shifted `+13 px` right toward robot base vs `-16 px` at center `#4 (x=513)`.
- **Judge Verdict:** `CONTINUE` (clamp both `shoulder_lift` & `elbow_flex` in `compute_safe_transit_joints` + closed-loop `shoulder_pan <= 2.5°` gate before descent + skip redundant 2nd lift; raise `base_hover_lift_off_for_y` to `-5.0 / -6.0 / -6.6°`; add radial `drop_dx(x)` model & reset `right_drop_dy_offset=0.0`; pass unit tests before Iter 11).
- **Patch Applied (`rsi-engineer`, 6/6 offline unit tests PASS, reloaded `:8766/restart`, `/health` OK):**
  - Clamped both `shoulder_lift` & `elbow_flex` in `compute_safe_transit_joints`, added closed-loop `shoulder_pan <= 2.5°` arrival gate (up to 6 ticks @ 45 ms) before descent, and skipped redundant pre-travel lift when already high.
  - Raised `base_hover_lift_off_for_y` (`160->-5.0°`, `450..660->-6.0°`, `760->-6.6°`) with `max_acquire_step_down=3.6`; added radial `predict_drop_dx(x)` (`drop_dx_0=-6.0, drop_dx_x=-16.0`) and reset `kinematic_drop_model` (`drop_dy_0=14.0, drop_dy_y=38.0, right_drop_dy_offset=0.0`).

### Iter 11 — Closed-Loop Pan Transit & Raised Hover (`rsi_iter_11.mp4`, 2026-12-06)
- **Result:** `1/6` (`L: 0/3`, `R: 1/3` — `#3 R` PASS `17 px`), `Drags: 3` (down from `6`), **`WrongBtn: 0`**, **`35.05 s`** (down `8.08 s`!), hover precision **`1.2–7.7 px`** across all 5 converged dots (`1` abort on `#5`). (`0` windup flings, `0` mouse/slip/shift.)
- **Video Findings (`rsi_iter_11.mp4`):**
  1. **Root Kinematic Bottleneck (`obs_drop_dy` `+7` to `+97 px`):** With `d_wrist = 0.0°`, a `+3.3°` `shoulder_lift` + `+0.5°` `elbow_flex` drop pitches the 95 mm pen barrel backward `+3.8°`, sweeping `~20–30 px/deg` in free air (`#1 +66 px`, `#6 +97 px` from high air vs `#2 +7 px`, `#3 +21 px` from low air). A `±1°` air-gap difference causes `±25–35 px` error — `2×` the `18 px` hit radius.
  2. **Drag #3 (`#5 -> #6 [638,310]`):** `#5` ABORTED while low (`-2.257°`) and `#6`'s pre-travel lift skip misfired because it compared `#6`'s low `j_hov` rather than lifting unconditionally on abort.
  3. **`drop_dx_x = -16.0` wrong sign:** `#1 (x=843)` and `#4 (x=721)` shifted `+14 px` (opposite of `-12 px`).
- **Judge Verdict:** `CONTINUE` (add proportional positive wrist counter-rotation `d_wrist = +0.65 * (d_lift_eff + d_elbow)` to keep pen vertical during drop and slash air-gap `px/deg` sensitivity; scale down `drop_dy` prior to `6 / 16`; force unconditional `_dual_joint_lift` on abort & tighten pre-travel lift guard; reset `drop_dx_x=0.0` and raise mid `base_hover` `-6.0 -> -6.5°`; pass unit tests before Iter 12).

### Breakthrough — Return-to-Rest + Closed-Loop Mid-Air Descent + Least-Squares Fitted Formula (`task-1776`, `task-1782`, `task-1787`, `task-1796`)
- **Methodology (User-proposed):** Canonical `REST_HOME` pose before every dot (`fit_and_train.py`) -> solve each dot until clean PASS -> ridge-regularized least-squares fit of 3D planes (`hover_off(x,y)`, `touch_off(x,y,btn)`, `kw(x,y)`) from `successful_trials.jsonl` -> deploy cold on unseen `r = 14 px` dots.
- **Key Physics Fixes:**
  1. Dropped from **commanded** hover `j_cmd` (not sagged `rb`), eliminating the `+3.5..+4.7°` sag-multiplier slam.
  2. Set `d_elbow = 0.0°` (eliminated `+39..+54 px/deg` swing) and negative `d_wrist = kw(x,y) * d_lift` (`k0 = -1.22`), achieving `0–11 px` drop drift across the full tablet.
  3. 3-step closed-loop mid-air descent + 4-corner contactless EMR-ceiling plane fit (`TL=-2.5, TR=-3.3, BL=-3.0, BR=-2.1`).
- **Best Cold First-Try Result (`task-1796`, `fitted_cold_eval_v4.mp4`):**
  - **`4/6` cold first-try (`3/3 = 100% Left`, `1/3 Right`)**, **`6/6` converged (`0` aborts)**!
  - Left passes: `(-1, -17)`, `(-6, -7)`, `(-16, 0)`; Right pass: `(0, -12)`.
  - Miss #5 R `(546, 271)` landed `7.2 px` dead-center with `0` drags — just ~0.3° too shallow (`t_right` bumped `0.35 -> 0.65`).

### 28-Trial Converged Formula (`task-1810`, 4 Collection Rounds + Cold Eval `fitted_30trials_cold_eval.mp4`)
- **Dataset:** `28` verified successful trials persisted in `successful_trials.jsonl` (`learned_physics.json["fitted_formula"]`).
- **Converged Coefficients (`n = 11 -> 15 -> 21 -> 28` rock-solid stability):**
  - `hover_off(x, y)`: `h0 = -2.776, hx = -0.503, hy = +1.160`
  - `touch_off(x, y, btn)`: `t0 = 2.543, tx = +0.033, ty = +0.130, t_right = +0.494`
  - `kw(x, y)`: `k0 = -1.181, kx = -0.030, ky = -0.046`
- **Performance:**
  - Collection rounds achieved **`4/6` Try-1 passes** (`0` drags on 3 of 4 in Round 1 and Round 4) and **`6/6` solved** in Round 2.
  - Final Cold 6-Dot Eval (`fitted_30trials_cold_eval.mp4`): **`3/6` cold first-try (`1/3 L, 2/3 R`), `Drags: 2`** — and **`3/4` (75%)** of converged dots passed with **1–7 px bullseye precision** (`(0, 1) px`, `(-2, -5) px`, `(4, -6) px`), with Dot #5 missing `18 px` by `1.3 px` (`0` drags). Only remaining gap: top-edge (`y < 240`) hover start is slightly too high (`-4.8°`), causing 2 top-edge aborts.

### Paused Checkpoint — Batch 1 v4 (`golden_batch1_v4.mp4`, 60/60 attempts, 0 thermal aborts)
- **Progress:** `Mid-Right (980, 500) L` locked **`3/3`** (`13.9, 14.3, 6.3 px`, `0..+1 px` drop drift) and saved to `golden_dots.jsonl`! Three more dots hit **`2/3`** (`Top-Left` `0 px` drift, `Top-Right` `2/3` clean `0`-drag on tries 9–10, `Bottom-Center` `2/3`).
- **Rock-solid repeatability confirmed on Extreme-Bottom `(809, 869)`:** 7/10 tries landed at `[807..808, 895..902]` (`±2 px` repeatability, `0` drags on 9/10 tries!), simply `+29 px` south because `d_wrist_eff` hit the `-6.2°` clamp.
- **Ready Next Steps When Resumed:**
  1. Raise `d_wrist_eff` clamp (`-6.2° -> -7.5°`) in `tablet_server.py` so `Bottom-Center` & `Extreme-Bottom` cancel that `+20..+29 px` drift.
  2. Grant `+2` bonus attempts in `verify_golden_batch.py` when a streak is active at `attempt == max_attempts` (so `2/3` streaks finish `3/3`).
  3. Finish locking 6/6 golden dots -> `formula-scientist` -> cold 6-dot test -> repeat until `6/6` cold first-try.


---

## Milestone: 6/6 Cold First-Try in a Row (`cold_eval_v48_6of6.mp4`) — 2026-12-07
- **Result:** **6/6 (100%)** cold first-try from canonical `REST_HOME` on game-icon-sized Test Ground (`r = 14 px`, `18 px` hit radius), **Left: 3/3 (100%)**, **Right: 3/3 (100%)**, **0 aborts**, **Drags: 4** (0 drags across Dots #2, #4, #5, #6), **Total Time: 56.85 s** (~9.5 s/dot), **Mean Error: 9.6 px**.
- **Per-Dot Results (`v48`):**
  1. Left `(857, 150)`: PASS, `err=(6, -10)`, `8.56 s`
  2. Left `(606, 441)`: PASS, `err=(-3, 5)`, `6.12 s` (0 drag)
  3. Left `(581, 233)`: PASS, `err=(-2, 5)`, `6.10 s`
  4. Right `(222, 351)`: PASS, `err=(-5, 15)`, `10.34 s` (0 drag)
  5. Right `(323, 768)`: PASS, `err=(-2, -8)`, `8.77 s` (0 drag)
  6. Right `(977, 612)`: PASS, `err=(-3, 9)`, `9.01 s` (0 drag)
- **Key Pure-Weight Physics Breakthroughs:**
  - 3-point coupled Z-probe revealed the true tablet glass plane has a strong Y-slope (`t_glass(y) ≈ 1.50 + 2.85·uy` from `-0.50°` at top to `+1.50°` at mid to `+3.50°` at bottom) and removed the legacy hardcoded `max(-3.9, min(-2.9, ...))` hover clamp.
  - Added pure adjustable horizontal drop pre-aim `x_lead(x) = xl_0 + xl_x·ux` (`xl_0 = 4.0`) alongside `y_lead(y) = yl_0 + yl_y·uy + yl_y2·uy²`.
  - Eliminated hover pan-backlash integrator windup (`max_stuck = 2`, `max_gain = 1.6×`, `tol_px = 7.0`, graceful exit `<= 10 px` after step 8) and softened Right-Click touchdown (`0.22 s` vs `0.14 s` Left; `hold_s = 0.10 s` Left / `3.6 s` Right).
  - Pure adjustable weights in `learned_physics.json["fitted_formula"]`: `h0=-2.80, hx=-0.235, hy=-0.30, hy2=-2.00, t0=2.40, tx=0.20, ty=1.40, ty2=0.0, t_right=1.75, el_0=0.2, el_y=0.45, el_w_couple=0.7, wrist_lead=0.85, xl_0=4.0, xl_x=0.0, yl_0=5.0, yl_y=10.0, yl_y2=8.0, k0=-1.182, kx=-0.022, ky=-0.048, ky2=0.029`.
- **Video Evidence:** `C:\Users\zhipe\.gemini\antigravity\brain\0ab8e7a7-a51f-4989-946e-440213d182a3\cold_eval_v48_6of6.mp4`


---

## Milestone: Flawless 6/6 (0 Drags, 0 WrongBtn) & 15/18 (83.3%) 3-Run Reliability — 2026-12-07
- **3-Run Consecutive Benchmark (`demo_rel_18..20`, 100% pure adjustable-weight formula, zero legacy bands):**
  - **Run 18 (`demo_rel_18.mp4`):** `4/6` (`L: 1/3`, **`R: 3/3`**, `Drags: 1`, `WrongBtn: 2`, `55.26 s`)
  - **Run 19 (`demo_rel_19.mp4`):** `5/6` (**`L: 3/3`**, `R: 2/3`, `Drags: 2`, `WrongBtn: 2`, `63.04 s`)
  - **Run 20 (`demo_rel_20.mp4`):** **`6/6` (`L: 3/3`, `R: 3/3`, `Drags: 0`, `WrongBtn: 0`, `57.28 s` — FLAWLESS!)**
  - **3-Run Total:** **`15/18 (83.3%)`** | **Left: `7/9`** | **Right: `8/9 (88.9%)`** | **Avg Drags: `1.0`** | **Avg WrongBtn: `1.3`**
- **Key Breakthroughs That Solved Right-Click Reliability:**
  1. **Separated in-air vs. on-glass wrist coupling (`k_press = -0.25`):** Stopped `-1.18 × t_right` from skidding the pen tip sideways across the glass after contact (eliminated on-glass skidding and cut drags from `4–6` down to `0–2`).
  2. **Windows `500 ms` `DoubleClickTime` reset (`0.65 s` `hop_up` air pause for Right-Click):** Prevented any prior hover graze from making Windows suppress Press-and-Hold as tap #2 of a double-click.
  3. **Crisp single-step `0.18 s` (`40 Hz`) Right-Click touchdown + direct `_dual_joint_lift`:** Proved `4/4 (100%)` at hard dot `(395, 447)` (up from `0/5` with slow `0.48 s` on-glass creep) and jumped Right-Click from `3/9` → **`8/9 (88.9%)`**!
  4. **Cleaned schema v2 `learned_physics.json`:** Stripped all dead legacy `top/mid/left/right` region/band heuristics from both `learned_physics.json` and `tablet_server.py`.
- **Video Evidence:** `C:\Users\zhipe\.gemini\antigravity\brain\0ab8e7a7-a51f-4989-946e-440213d182a3\demo_rel_20.mp4`


---

## Pure 3D Physical Model — Adaptive Learning & Video-Verified Control Loop (`tiger_final_verified.mp4`) — 2026-12-07
- **Calib Session:** `leader_20261207_171149` (`kinematics_3d_calib.json`, `model_version: 1 -> 2`)
- **Phase A (Feather-Light Pressure & Direct-Hit Learning, `r=10 px` / `r=12 px` Right):**
  1. Center Left `(640, 540)` (`r=10`): Passed on Try 4 (`hit_xy=[634, 543]`, `err=(6, -3)` / `6.7 px`, `aim=(791, 468)`, `target_h_mm=+0.2`, `drag_faults=2`, `wrong_button_faults=0`, feather-light on side webcam).
  2. Top-Left Left `(300, 220)` (`r=10`): 7 tries tested (`target_h_mm=+0.2, -0.1, -0.4, -0.7, -0.9, -0.3`); achieved `1.4–8.0 px` XY precision (`aim=(215, 97)`, `xy=[301, 221]`/`[299, 212]`/`[300, 228]`), `0` drags, feather-light contact, but Windows fired `ButtonPress-3` (`right`) with `pen_down=False` (`WRONG_BUTTON #1`) across all tries.
  3. Tiger Icon Left `(1052, 1003)` (`r=10`): Passed on Try 4 (`hit_xy=[1058, 1005]`, `err=(-6, -2)` / `6.3 px`, `aim=(1175, 910)`, `target_h_mm=+0.2`, `h_hover_mm=10.0`, `drag_faults=0`, `wrong_button_faults=0`, feather-light on side webcam).
  4. Close Menu Right `(700, 500)` (`r=12`): Passed on Try 4 (`hit_xy=[701, 499]`, `err=(-1, 1)` / `1.4 px`, `aim=(809, 416)`, `target_h_mm=-0.4`, `h_hover_mm=11.0`, `drag_faults=0`, stray lift `left` event at `[702, 510]`, feather-light on side webcam).
  - Updated `kinematics_3d_calib.json`: `h_left_mm=0.2`, `h_right_mm=-0.4`.
- **Phase B (`refit_from_history`, `n_samples=11`):**
  - `accepted=True`, `model_version: 1 -> 2`
  - `old_stats`: `rmse_z_mm=0.66`, `max_z_mm=1.481`, `mean_xy_px=19.97`, `max_xy_px=33.4`
  - `new_stats`: `rmse_z_mm=0.69`, `max_z_mm=1.782`, `mean_xy_px=15.12`, `max_xy_px=28.45`
- **Phase C (2-Trial Tiger Icon Playground Demo, `r=10 px`, `tiger_final_verified.mp4`):**
  - **Trial 1:** `0/2` (`Dot #1 L`: missed `[1042, 1036]` / `[1002, 993]`; `Dot #2 R`: missed `[684, 507]` / `[685, 497]`; `Drags: 1`, `WrongBtn: 0`).
  - **Trial 2:** `1/2` (`Dot #1 L`: `[1097, 1019]` -> `[1056, 991]`, `12.6 px` miss; `Dot #2 R`: `WRONG_BUTTON` at `[703, 507]` -> **PASS #2** at `[703, 496]`, `err=(-3, 4)` / `5.0 px`; `Drags: 3`, `WrongBtn: 1`).
  - **Overall Pass Rate:** `1/4 (25%)` dots passed (`0/2 Left`, `1/2 Right`), feather-light contact with zero pen bending verified across all 84 frames of `tiger_final_verified.mp4`.


---

## Pure 3D 2-Motion Verification — Tiger Icon & Close Menu (`tiger_2motion_demo.mp4`) — 2026-12-07
- **Calib / Model:** `kinematics_3d_calib.json` (`model_version: 2`, `calib_session_id: leader_20261207_171149`), pure 2-Motion (`4a` high clear-air centering -> `4b` vertical trim `h_mm >= 11.0` -> `4c` single post-trim re-lock -> pure `[0,0,-1]` drop + snap-up release -> calm natural `REST_HOME`).
- **3-Trial Score (`r=10 px`, pass `<= 11 px`):**
  - **Cold Trial 1:** `1/2` (`Dot #1 L (1052,1003)`: aborted `err=39.3 px` cold & `err=217.5 px` retry; `Dot #2 R (700,500)`: **PASS #2 cold** at `[697, 508]`, `err=(-3, 8)` / `8.5 px` TG, `land_err=12.4 px`, `drop=(-10, -7)`, `h_cur=4.851 mm`, `Drags: 0`, `WrongBtn: 0`).
  - **Trial 2:** `0/2` (`Dot #1 L`: aborted `err=212.8 px` cold, retry `target_h_mm=-0.3` reached `land_err=11.4 px` / `[1044, 1020]` MISS; `Dot #2 R`: cold `hover=[730,502]`, `land_err=30.1 px` MISS, retry `aim=(701,494)` `hover=[726,505]`, `land_err=26.2 px` MISS; `Drags: 0`, `WrongBtn: 0`).
  - **Trial 3 (`tiger_2motion_demo.mp4`):** `0/2` (`Dot #1 L`: cold `land_err=30.1 px`, retry `aim=(1055,989)` `land_err=15.5 px`; `Dot #2 R`: cold `land_err=24.4 px`, retry `aim=(708,494)` `land_err=28.2 px`; `Drags: 1`, `WrongBtn: 0`).
  - **Totals:** Cold first-try **`1/6`** (`L: 0/3`, `R: 1/3`), Adapted **`1/6`** (`L: 0/3`, `R: 1/3`), Total Drags `1` (`0` in Trials 1 & 2), Total WrongBtn `0`.
- **Video Findings (`tiger_2motion_demo.mp4`, 79 frames, 3.0 fps):**
  1. Calm, smooth straight-up lift-off & return to `REST_HOME` with **zero** backward shoulder/wrist whip.
  2. Clear air gap during hover and feather-light vertical touch with **zero** pen bending and **zero** wrong-button faults.
  3. **Remaining Bottleneck:** Stage `4a` centers at high air (`~12–16 mm`), `4b` vertical trim shifts cursor `+25–30 px` (leaving `[726..730, 502..508]` on `Dot #2` in Trials 2 & 3), and `4c`'s single step hits `shoulder_pan` `~0.35°` deadband (`8.484°` stuck vs `8.132°`). Meanwhile `(1052, 1003)` had 3/6 hover-convergence aborts when initial cursor acquisition landed near the bottom edge (`[1190, 1165]` / `[837, 1036]`).


---

## Pure 3D 2-Motion Learn -> Save -> 3-Trial Cold Replay (`tiger_2motion_stable.mp4`) — 2026-12-07
- **Phase 1 (Learn Best Parameters, up to 5 attempts from `REST_HOME`):**
  - `tiger_icon (1052, 1003, left)`: Converged in **2 attempts** (`att 1`: `err=37.22 px`; **`att 2`**: `aim=(1055.4, 971.5), target_h_mm=0.0` -> `PASS`, `hit=[1046, 1005]`, `tg_err=6.32 px`, `Drags: 0`, `WrongBtn: 0`, `h_cur=6.016 mm`, `drop_dy=+34`).
  - `close_menu (700, 500, right)`: Tested 5 attempts; best `hit` on **`att 4`** (`aim=(671.1, 490.6), target_h_mm=-0.4` -> `PASS`, `hit=[697, 504]`, `tg_err=5.0 px`, `Drags: 0`, `WrongBtn: 5` pre-hold hover grazes).
- **Phase 2 (`verified_targets.json`):** Saved learned parameters to `C:\Users\zhipe\lerobot\tablet_tools\verified_targets.json`.
- **Phase 3 (3-Trial Zero-Retry Stability Replay, `r=10 px`):**
  - **Trial 1:** `2/2` (`tiger_icon`: `PASS #1` `[1057, 1005]` `5.39 px`, `h_cur=5.446 mm`, `drop_dy=+32`; `close_menu`: `PASS #2` `[698, 493]` `7.28 px`, `Drags: 1`, `WrongBtn: 7`).
  - **Trial 2:** `1/2` (`tiger_icon`: `MISS` `[1064, 987]` `20.0 px` due to `h_cur=2.909 mm` -> `drop_dy=+14`; `close_menu`: `PASS #2` `[699, 495]` `5.10 px`, `Drags: 0`, `WrongBtn: 3`).
  - **Trial 3 (`tiger_2motion_stable.mp4`):** `1/2` (`tiger_icon`: `MISS` `[1063, 987]` `19.4 px` due to `h_cur=2.909 mm` -> `drop_dy=+14`; `close_menu`: `PASS #2` `[699, 495]` `5.10 px`, `Drags: 0`, `WrongBtn: 1`).
  - **Totals:** **`4/6 (66.7%)`** zero-retry (`tiger_icon: 1/3`, `close_menu: 3/3 = 100%` within `5.1–7.3 px`), **`Drags: 1` total (`0` in T2 & T3)**, **`WrongBtn: 11` total** (all `left` Stage 4b/4c grazes at `[698, 504..509]` before `close_menu` Right-Click `PASS`).
- **Video Inspection (`tiger_2motion_stable.mp4`, 53 frames, 3.0 fps):**
  - Calm, smooth lift-off and full return to `REST_HOME` with zero whip; feather-light touch with zero pen bending; green `OK` ring on `close_menu` (`5.1 px`); Stage 4b/4c trim height variance (`5.45 mm` vs `2.91 mm` on Tiger Icon, `~4.0 mm` graze on Close Menu) is the sole remaining cause of `drop_dy` split (`+32` vs `+14 px`) and pre-hold `left` grazes.


---

## Pure 3D 2-Motion (`5.5 mm` Clear-Air Window + Elbow Lead) Learn -> Save -> 3-Trial Replay (`tiger_2motion_v2_stable.mp4`) — 2026-12-07
- **Test Ground:** `test_ground.py` rebuilt cleanly on OpenCV Win32UI + `ctypes.windll.user32` (bypassing blocked `_tkinter.pyd`).
- **Safety & Cleanliness Milestone:** **`0` drag faults (`drag_faults = 0`) and `0` wrong-button faults (`wrong_button_faults = 0`) across ALL 13 clicks (Phase 1 + Phase 3)**! `h_cur_mm` locked consistently at **`4.96–6.09 mm`** across all converged runs (`tiger_icon`: `4.960–6.086 mm`; `close_menu`: `5.343–6.067 mm` after att 1).
- **Phase 1 (Learn Best Parameters, up to 5 attempts from `REST_HOME`):**
  - `tiger_icon (1052, 1003, left)`: Passed on **`att 2`** (`aim=(1044.3, 1011.5), target_h_mm=0.0` -> `PASS #1`, `hit=[1055, 1008]`, `tg_err=5.83 px`, `h_cur=4.960 mm`, `drop_dy=+29`, `Drags: 0`, `WrongBtn: 0`).
  - `close_menu (700, 500, right)`: 5 attempts (`att 1`: `26.93 px`; `att 2`: hover abort `44.5 px`; `att 3`: `28.28 px`; `att 4`: `19.21 px`; `att 5`: best `13.15 px` at `[698, 513]`, `aim=(664.4, 522.1), target_h_mm=-0.4`, `h_cur=5.343 mm`, `Drags: 0`, `WrongBtn: 0`).
- **Phase 2 (`verified_targets.json`):** Updated `C:\Users\zhipe\lerobot\tablet_tools\verified_targets.json`.
- **Phase 3 (3-Trial Zero-Retry Stability Replay, `r=10 px`):**
  - **Trial 1:** `1/2` (`tiger_icon`: **`PASS #1`** `[1057, 1004]` `5.10 px`, `h_cur=6.086 mm`, `drop_dy=+27`; `close_menu`: `MISS` `[681, 520]` `27.6 px`, `h_cur=5.500 mm`; `Drags: 0`, `WrongBtn: 0`).
  - **Trial 2:** `0/2` (`tiger_icon`: `MISS` `[1051, 1034]`/`[1043, 1054]`, `h_cur=5.656 mm`, `drop_dy=+34`; `close_menu`: hover abort `err=43.2 px`; `Drags: 0`, `WrongBtn: 0`).
  - **Trial 3 (`tiger_2motion_v2_stable.mp4`):** `1/2` (`tiger_icon`: `MISS` `[1065, 981]` `25.6 px`, `h_cur=5.559 mm`, `drop_dy=+28`; `close_menu`: **`PASS #2`** `[700, 494]` `6.00 px`, `h_cur=6.067 mm`, `drop_dy=+19`; `Drags: 0`, `WrongBtn: 0`).
  - **Totals:** **`2/6`** zero-retry (`tiger_icon: 1/3`, `close_menu: 1/3`), **`Drags: 0`**, **`WrongBtn: 0`**.
- **Video Inspection (`tiger_2motion_v2_stable.mp4`, 53 frames, 3.0 fps):**
  - Clear `~5.5–6.0 mm` air gap during hover centering, feather-light touch with **zero** pen bending, smooth whip-free lift-off & full return to `REST_HOME`, green `OK` ring on `close_menu` (`[700, 494]`, `6.0 px`).
  - **Remaining Issue:** Even with `h_cur_mm` locked at `5.0–6.1 mm`, `hover_joints` pitch varied (`shoulder_lift=-6.77, wrist_flex=-71.0` in T1/T2 vs `-3.52, -76.1` in T3) and the `~27–34 px` drop slide caused `<ButtonPress-1>` registration (`reg_xy`) to differ from post-hold `touch_cursor` by `25–36 px`, creating `±25 px` Y-variance on `tiger_icon` across identical `aim` replays.


---

## Pure 3D 2-Motion (`5.5 mm`, No `e_lead`) Learn -> Save -> 3-Trial Replay (`tiger_2motion_final_stable.mp4`) — 2026-12-07
- **Phase 1 (Learn Best Parameters, up to 5 attempts from `REST_HOME`):**
  - `tiger_icon (1052, 1003, left)`: Passed on **`att 4`** (`aim=(1029.9, 971.6), target_h_mm=0.0` -> `PASS #1`, `hit=[1046, 1005]`, `tg_err=6.32 px`, `h_cur=5.914 mm`, `Drags: 0`, `WrongBtn: 0`).
  - `close_menu (700, 500, right)`: Passed on **`att 3`** (`aim=(666.0, 500.8), target_h_mm=-0.4` -> `PASS #1`, `hit=[700, 498]`, **`tg_err=2.00 px`**, `h_cur=5.156 mm`, `Drags: 0`, `WrongBtn: 0`).
- **Phase 2 (`verified_targets.json`):** Saved both targets to `C:\Users\zhipe\lerobot\tablet_tools\verified_targets.json`.
- **Phase 3 (3-Trial Zero-Retry Stability Replay, `r=10 px`):**
  - **Trial 1:** `1/2` (`tiger_icon`: `MISS` `[1050, 987]` `16.1 px`, `h_cur=3.433 mm`, `drop_dy=+17`; `close_menu`: **`PASS #2`** `[696, 508]` `8.94 px`, `h_cur=4.080 mm`; `Drags: 0`, `WrongBtn: 2`).
  - **Trial 2:** **`2/2` FLAWLESS** (`tiger_icon`: **`PASS #1`** `[1046, 997]` `8.49 px`, `h_cur=6.174 mm`; `close_menu`: **`PASS #2`** `[699, 500]` **`1.00 px`**, `h_cur=5.889 mm`; **`Drags: 0`, `WrongBtn: 0`**).
  - **Trial 3 (`tiger_2motion_final_stable.mp4`):** `1/2` (`tiger_icon`: **`PASS #1`** `[1057, 1010]` `8.60 px`, `h_cur=5.950 mm`; `close_menu`: `MISS` `[697, 512]` `12.4 px`, `h_cur=5.592 mm`; **`Drags: 0`, `WrongBtn: 0`**).
  - **Totals:** **`4/6 (66.7%)`** zero-retry (`tiger_icon: 2/3`, `close_menu: 2/3`), **`Drags: 0` across all 13 clicks (Phase 1 + Phase 3)**, `WrongBtn: 2` (T1 only; `0` in T2 & T3).
- **Video Inspection (`tiger_2motion_final_stable.mp4`, 47 frames, 3.0 fps):**
  - Clear `~5.6–6.0 mm` air hover, feather-light vertical contact with **zero** pen bending, smooth calm lift-off & full return to `REST_HOME` with **zero** whip, and green `OK` ring on `tiger_icon` (`[1057, 1010]`, `8.60 px`, `PASS #1`).



---

## Generalized Pure 3D Formula — Strict Cold ONE-TRY 10-Icon Benchmark (`generalized_3d_benchmark.mp4`) — 2026-12-07
- **Model & Controller:** `kinematics_3d_calib.json` (`model_version: 5`, universal physical geometry + monotonic deadband servo drop model; **zero** `verified_targets.json`, **zero** heuristics/region rules), `tablet_server.py` (clean unidirectional `_sweep_to` + up to 5 linear `0.90` adaptive hover sweeps + gravity-compensated `s6_rel`), `test_ground.py` (verified `window_rect == [0, 0, 1285, 1040]`, `radius=10` / pass `<= 11 px`).
- **Strict Cold ONE-TRY 10-Icon Score (`raw {"x": x, "y": y, "button": btn}` only, 0 retries):**
  - **Overall:** **`8/10 (80.0%)`** (`4/5` Screen 1 + `4/5` Screen 2)
  - **Unseen Targets Split:** **`5/6 (83.3%)`** (`#2, #3, #6, #7, #8` passed; `#1` missed)
  - **Faults & Safety:** **`drag_faults = 0`**, **`wrong_button_faults = 0`**, **`early_graze = False` on `10/10`**, **`10/10` exact 1-to-1 single clicks**
- **Per-Icon Breakdown:**
  - **Screen 1 (`4/5`, `scratch/generalized_3d_screen1.mp4`, 138 frames @ 3.0 fps):**
    1. `(440, 310, left)` [unseen]: `MISS` (`40.2 px`, hit `[458, 274]`, hover `[445, 275]`, touch `[460, 266]`, `s6_rel=5.19 mm`)
    2. `(840, 310, right)` [unseen]: **`PASS #2`** (`3.61 px`, hit `[843, 312]`, `s6_rel=4.05 mm`)
    3. `(320, 520, left)` [unseen]: **`PASS #3`** (`10.44 px`, hit `[317, 510]`, `s6_rel=6.23 mm`)
    4. `(700, 500, right)` [familiar]: **`PASS #4`** (`8.00 px`, hit `[700, 492]`, `s6_rel=6.05 mm`)
    5. `(460, 720, left)` [familiar]: **`PASS #5`** (`7.28 px`, hit `[467, 718]`, `s6_rel=6.24 mm`)
  - **Screen 2 (`4/5`, `generalized_3d_benchmark.mp4`, 126 frames @ 3.0 fps):**
    6. `(860, 740, right)` [unseen]: **`PASS #1`** (`8.54 px`, hit `[868, 737]`, `s6_rel=7.81 mm`)
    7. `(560, 420, left)` [unseen]: **`PASS #2`** (`10.44 px`, hit `[570, 417]`, `s6_rel=5.35 mm`)
    8. `(300, 860, right)` [unseen]: **`PASS #3`** (`5.83 px`, hit `[303, 855]`, `s6_rel=9.07 mm`)
    9. `(920, 880, right)` [familiar]: **`PASS #4`** (`10.63 px`, hit `[928, 873]`, `s6_rel=8.26 mm`)
    10. `(1052, 1003, left)` [familiar]: `MISS` (`13.60 px`, hit `[1060, 992]`, `s6_rel=6.23 mm` — `2.6 px` past rim)
- **Video Inspection:** Verified both videos (`138` and `126` frames) directly: smooth mid-air sweeps (`5.08–8.67 mm`), feather-light contact across center and far corners with zero pen bending, zero drags, and calm return to home.


---

## Declared Control Formulas (Authoritative Spec — Model v7) — 2026-12-08

Every autonomous arm command in `tablet_tools/tablet_server.py` (`/click` and `/home`) MUST be computed exclusively by the closed-form mathematical equations below using learned/calibrated physical constants loaded directly from `tablet_tools/kinematics_3d_calib.json` (`model_version: 7`). Zero hardcoded joint angles, zero hardcoded degree offsets, zero heuristic lift ramps, zero per-icon lookup tables, and zero silent `.get()` fallbacks are permitted on calibration or motion parameters.

1. **Formula F0 (`forward_kinematics_mm`):**
   - $\psi = \text{rad}(q_{\text{pan}} + d_{\text{pan}})$, $p_1 = \text{rad}(q_L + d_{p1})$, $p_2 = \text{rad}(q_L + q_E + d_{p2})$, $a_w = \text{rad}(q_L + q_E + q_W + d_{aw})$.
   - $R = r_0 + L_1\sin p_1 + L_2\sin p_2 + L_{\text{grip}}\cos a_w - L_{\text{pen}}\sin a_w$.
   - $Z_b = L_1\cos p_1 + L_2\cos p_2 - L_{\text{grip}}\sin a_w - L_{\text{pen}}\cos a_w$.
   - $X_b = R\sin\psi + s_{\text{pen}}\cos\psi$, $Y_b = R\cos\psi - s_{\text{pen}}\sin\psi$.
2. **Formula F1 (`screen_to_xyz_mm` & `xyz_to_screen`):**
   - $\hat{\mathbf{n}} = (\mathbf{v} \times \mathbf{u}) / \|\mathbf{v} \times \mathbf{u}\|$.
   - $P(s_x, s_y, h) = \mathbf{p}_0 + s_x\mathbf{u} + s_y\mathbf{v} + h\hat{\mathbf{n}}$.
3. **Formula F2 (`inverse_kinematics_mm` & `screen_to_joints`):**
   - Closed-form cylindrical shoulder pan + 2-link Law of Cosines + constant vertical pitch sum $q_W = v_{\text{sum}} - (q_L + q_E)$.
   - Used for home pose (`home_screen_xyz`), behind-tablet folded rest pose (`rest_screen_xyz` + `rest_vsum_deg` via Formula F1+F2 on `/release` and `idle_release_s` cool-down), high travel (`h_travel_mm`), top-down cursor acquisition (`h_hover_mm`), safety-floor lifts, calibrated ceiling trim (`while ceil_trims < hover_h_ceil_max_trims and (h_mm - h_step) >= hover_h_ceil_min_cmd_mm and h_enc > hover_h_ceil_mm`), and unidirectional approach sweeps (`_sweep_to` with `sweep_lead_x_px`, `sweep_lead_y_px`, `sweep_clearance_mm`).
4. **Formula F3 (`vertical_drop_joints`):**
   - $\mathbf{x}_{\text{cur}} = \text{FK}(\mathbf{q}_{\text{rb}})$, $v_{\text{sum,cur}} = q_L + q_E + q_W$, $\Delta z = \text{clip}(h_{\text{target}} - h_{\text{cur}}, -14, 26)$.
   - $\mathbf{q}_{\text{dst}}[j] = \mathbf{q}_{\text{rb}}[j] + \big[\text{IK}(\mathbf{x}_{\text{cur}} + \Delta z\hat{\mathbf{z}} + \Delta x\hat{\mathbf{u}} + \Delta y\hat{\mathbf{v}}, v_{\text{sum,cur}})[j] - \text{IK}(\mathbf{x}_{\text{cur}}, v_{\text{sum,cur}})[j]\big]$.
   - Used for all downward moves: Stage 5 straight-down touch (`h_left_mm` / `h_right_mm` clamped by `touch_h_safety_bounds_mm`, plus `drop_dx_mm`/`drop_dy_mm`) and right-click hop (`right_hop_h_mm`).
5. **Formula F4 (`predict_actual_drop_joints` & `predict_drop_shift_px`):**
   - Universal 5-parameter learned downward compliance (`servo_drop_model`): $\Delta q_{\text{act},j} = g_{\text{drop},j}\Delta q_{\text{cmd},j}$ for `(shoulder_lift, wrist_flex)`, $\text{sign}(\Delta q_{\text{cmd},E})\max(0, g_{\text{drop},E}|\Delta q_{\text{cmd},E}| - d_E)$ for `elbow_flex`, and $q_{\text{pan,act}} = q_{\text{pan,hov}} + k_{\text{pan}}\,\Delta q_{\text{cmd},L}\,\sin(\text{rad}(q_{\text{pan,hov}} + d_{\text{pan}}))$ for `shoulder_pan_coupling`, projected via F0 + F1 to shift hover aim $(x_{\text{aim}}, y_{\text{aim}}) = (t_x - \Delta x_{\text{pred}}, t_y - \Delta y_{\text{pred}})$ linearly with `hover_gain`.
6. **Formula F5 (`compensated_vertical_lift_joints`):**
   - Geometric pure-vertical target $\mathbf{q}_{\text{geo}} = \text{F3}(\mathbf{q}_{\text{start}}, h_{\text{start}} + \Delta h)$.
   - Learned upward motor efficiencies `servo_lift_model` (loaded directly from `kinematics_3d_calib.json`, fitted on `0.19 s` encoder release lifts) + calibrated scalar envelope `max_lift_cmd_deg`:
     $$\Delta q_{\text{raw}}[j] = \frac{g_L}{g_j}(q_{\text{geo}}[j] - q_{\text{start}}[j]) - \mathbb{I}[j=\text{shoulder\_lift}]\cdot\delta_{\text{shoulder}}$$
     $$s = \min\!\Big(1.0,\ \frac{\text{max\_lift\_cmd\_deg}}{\max_k |\Delta q_{\text{raw}}[k]|}\Big), \qquad \mathbf{q}_{\text{rel}}[j] = q_{\text{start}}[j] + s\cdot\Delta q_{\text{raw}}[j]$$
   - Used for **ALL** upward vertical lifts (`up_pre`, `s6_rel` with `h_release_mm`, `up_j` with `h_clear_mm`, `/release` clear lift, and `finally:` `up_fin` with `h_clear_mm`), keeping physical upward joint velocity strictly collinear with pure 3D vertical lift (zero wrist dive during retract, zero XY release drag, and zero single-joint servo clamping).
7. **Formula F6 (Cosine Trajectory Interpolation — `move_smooth`, `_move_chunked`, `_move_from_cmd`):**
   - $\mathbf{q}(i) = \mathbf{q}_{\text{start}} + \tfrac{1}{2}\big(1 - \cos(\tfrac{\pi i}{N})\big)(\mathbf{q}_{\text{target}} - \mathbf{q}_{\text{start}})$.
- **Manual Endpoints Only:** `/send_joints` (`send_joints_step`) and `/move_joints` (`move_joints_safe`) are manual teleop passthrough endpoints and are NEVER called by `/click` or `/home`.

---

## Run 29 — Audited Pure-Formula Model v7.9 Full-Screen 9-Target Cold Benchmark (`8/9 = 88.9%` PASS, Zero Faults) — 2026-12-08

- **Pre-Demo Audit Gate (`formula-auditor`):** **`AUDIT PASS`** (verified 100% Formula F0–F6 compliance in `tablet_server.py`, `kinematics_3d.py`, `kinematics_3d_calib.json`, and `rsi_log.md`; zero hardcoded poses/offsets; zero `.get()` fallbacks on calibrated/motion/click inputs; `verified_targets.json` absent).
- **Overall Cold ONE-TRY Score (`window_rect = [0, 0, 1285, 1040]`, `radius = 10`):**
  - **Total:** **`8 / 9 PASSED (88.9%)`** — **Screen 1: `5 / 5 (100.0%)`**, **Screen 2: `3 / 4 (75.0%)`**
  - **`drag_faults`:** **`0`** (`0` Screen 1, `0` Screen 2)
  - **`wrong_button_faults`:** **`0`** (`0` Screen 1, `0` Screen 2)
  - **`early_graze`:** **`False` on `9 / 9`**
  - **`raw_events`:** Screen 1 = **`10`**, Screen 2 = **`8`** (**18 total = exact 1:1 `9 DOWN + 9 UP` across the entire 3x3 board, zero stray/align taps**)
  - **Vertical release clearance (`s6_rel`):** `6.76 – 11.89 mm` (`pen_down = False` on `9 / 9`)
- **Per-Target Registered Results:**
  1. Top-Left `(180, 220)` left: **PASS** `4.47 px` (`[184, 222]`, `s6_rel = 9.43 mm`)
  2. Top-Center `(640, 240)` right: **PASS** `5.39 px` (`[638, 235]`, `s6_rel = 9.02 mm`)
  3. Top-Right `(1060, 250)` left: **PASS** `9.43 px` (`[1052, 245]`, `s6_rel = 8.34 mm`)
  4. Mid-Left `(170, 540)` right: **PASS** `2.24 px` (`[172, 539]`, `s6_rel = 11.85 mm`)
  5. Center `(640, 540)` left: **PASS** `9.85 px` (`[631, 544]`, `s6_rel = 11.89 mm`)
  6. Mid-Right `(1080, 560)` right: **PASS** `10.82 px` (`[1086, 569]`, `s6_rel = 11.02 mm`)
  7. Bottom-Left `(160, 930)` left: MISS `14.0 px` (`[160, 916]`, `s6_rel = 6.76 mm`, `0` drag)
  8. Bottom-Center `(640, 920)` right: **PASS** `7.28 px` (`[642, 927]`, `s6_rel = 10.53 mm`)
  9. Bottom-Right `(1060, 950)` left: **PASS** `4.12 px` (`[1061, 954]`, `s6_rel = 9.04 mm`)
- **Supervisor Video Verification:** Both `scratch/grid9_screen1.mp4` (`59` frames @ `3.0 fps`) and `grid9_full_screen_benchmark.mp4` (`53` frames @ `3.0 fps`) inspected via `read_file`. Right-hand and middle cameras confirm feather-light vertical contact, zero nib bending, crisp straight-up releases, zero drags, and calm home return (left screen-capture panel was black during capture while Test Ground logged all events cleanly).
- **Rule Carried Forward:** Always obtain **`AUDIT PASS`** from `formula-auditor` before every Test Ground demo; keep all autonomous arm control strictly formula-driven with zero fallbacks and zero hardcoded poses/offsets.



---

## Run 30 — Gentle Wake-Up Update & Live 9-Spot Warm-Up Verification (GitHub Repo) — 2026-12-08

- **Controller Update (`tablet_tools/tablet_server.py`):** Expanded `_move_chunked` segment cap from `min(4, ...)` to `min(16, ...)` with `dt_chunk = max(0.12, duration_s / n_chunks)` so cold wake-ups from the folded off-screen rest pose (`shoulder_lift ≈ -103.7°`) split into smooth `<= 13°` cosine chunks. Also normalized remaining file paths in `Declared Control Formulas` above to repo-relative paths.
- **Pre-Demo Audit Gate (`formula-auditor`):** **`AUDIT PASS`** after the edit.
- **Live Cold Wake-Up 9-Spot Warm-Up (`warmup_recalibrate.py --check-only`):**
  - Started from `torque_enabled: false` in resting pose (`shoulder_lift = -103.736°`) via in-place `POST /restart`.
  - **Score:** **`6 / 9 PASSED`** — **Screen 1: `5 / 5 (100%)`**, **Screen 2: `1 / 4`** (`0` `drag_faults`, `0` `wrong_button_faults`, `0` `aborts`, `18/18` clean `DOWN + UP` raw events, `median_err_px = 8.06`, `verdict = REFIT_RECOMMENDED`).
  - Screen 2 misses were borderline (`#6 Mid-Right` `14.4 px`, `#7 Bottom-Left` `12.8 px`, `#9 Bottom-Right` `14.4 px` against `radius = 10`, where `#9` ran out of hover steps after a late height-guard lift while Formula F4 drop prediction stayed within `2.5 px`).
  - Offline LOZO cross-validation check (`warmup_recalibrate.py --apply-refit --dry-run`) confirmed existing `kinematics_3d_calib.json` outperformed refitting (`cur_mean_px = 7.21` vs `lozo_mean_px = 7.83`), so calibration was cleanly kept unchanged.
- **Video & Automatic Cool-Down Verification:** Visually inspected `warmup_live_check.mp4` (`127` frames @ `3.0 fps`) via `read_file`: confirmed smooth unhurried wake-up from the parked resting pose behind the tablet, light vertical touches, crisp straight-up releases, and automatic return to relaxed motor power-off (`torque_enabled: false`, `shoulder_lift = -103.648°`).


---

## Run 31 — Safe Behind-Tablet Park, Left-Settle & Hover-Envelope Tune, and Live Game Task — 2026-12-08

- **Behind-Tablet Safe Rest Pose (`tablet_tools/kinematics_3d_calib.json` & `tablet_tools/tablet_server.py`):**
  - Replaced the low front-edge rest target (`[550.0, 1180.0, 12.0]`) with a pure Formula F1+F2 behind-tablet folded rest (`rest_screen_xyz: [450.3, 2226.9, 237.7]`, `rest_vsum_deg: -96.0`, `duration_s: 1.0`). Verified visually (`verify_safe_rest.mp4`, `task_step3_release_final.mp4`) that releasing folds smoothly backward behind the tablet with zero drop onto the surface and `torque_enabled: false`.
- **Left-Settle & Bottom-Right Hover Envelope Tuning (`tablet_tools/kinematics_3d_calib.json`):**
  - Updated `left_drop_duration_s: 0.17`, `left_settle_s: 0.05` (preventing mid-motion positive `s5_h` on left touches), plus `acq_h_max_enc_mm: 10.5`, `hover_h_ceil_max_trims: 6`, `hover_max_steps: 12` (eliminating bottom-right Wacom hover dropouts while keeping `h_hover_mm: 24.0` and `servo_lift_model: {0.28, 0.26, 0.95}`).
- **Pre-Demo Audit Gate (`formula-auditor`):** **`AUDIT PASS`**.
- **Test Ground 9-Zone Cold Verification (`warmup_final_verify.json`, `warmup_final_verify.mp4`):**
  - **`8 / 9 PASSED (88.9%)`**, **`0` drag faults**, **`0` wrong-button faults**, **`0` aborts**, **`median_err_px = 6.4`**, **`verdict = READY`** (`#9 Bottom-Right` passed at `5.0 px`, `s5_h = -0.50 mm`, `s6_h = 9.08 mm`).
- **Live Two-Step Game Task (`Cancel and Restart Auto-Battle Operator`):**
  - Dismissed an overlapping stall pop-up cleanly via title-bar right-click (`480, 329`).
  - **Action 1 (`取消` left-click at `321, 725`):** Landed `[326, 725]` (`5.0 px`, `s5_h = -0.22 mm`, `0` drag) and closed `自动战斗` cleanly (`task_step1_cancel_v2_retry.mp4`).
  - **Action 2 (Second-row `F4` right-click at `1067, 966` & `1068, 966`):** Both right-clicks converged (`0` dropouts) and landed squarely inside the crossed-swords icon (`[1059, 965]` and `[1057, 962]`, `s5_h = -0.73 / -0.67 mm`, `s6_h = 11.5–11.7 mm`, `0` drag, hover tooltip visible in `task_step2_f4_final.mp4`), though the game client did not re-open `自动战斗` in that state.
  - **Action 3:** Clean behind-tablet park & release (`torque_enabled: false`, `task_step3_release_final.mp4`).
- **Cross-Session Skill (`SKILL.md`):** Added safe overlapping-window dismissal, banned reusing cached coordinates across cycles (must re-locate targets fresh from each new snapshot), and made post-click snapshot + recorded video inspection mandatory on every click.
