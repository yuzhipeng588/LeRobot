---
name: so101-tablet-control
description: Safe, vision-guided manual and procedure for controlling the SO-101 follower arm over an EMR drawing tablet (calibration mode, hover/click refinement, camera monitoring, and gripper safety). Use whenever asked to move, click, calibrate, or interact with the game/screen using the SO-101 arm.
---

# SO-101 Drawing Tablet Control & Calibration Skill

## Hardware & Paths
- **Python Environment:** `C:\Users\zhipe\lerobot\.venv\Scripts\python.exe`
- **Follower Arm:** `SO101Follower` on `COM4` (`id="my_so101_follower"`, `use_degrees=True`, `max_relative_target=5.0`, `disable_torque_on_disconnect=False`)
- **Leader Arm:** `COM3` (`id="my_so101_leader"`) — only one process may open `COM4` at a time.
- **Calibration File:** `C:\Users\zhipe\lerobot\tablet_tools\tablet_calib.json` (rough reference only).
- **Controller Script:** `C:\Users\zhipe\lerobot\tablet_tools\tablet_control.py`
- **Live Feedback Server (Preferred when running):** `C:\Users\zhipe\lerobot\tablet_tools\tablet_server.py` (`http://127.0.0.1:8766/act`, 20 Hz `GetCursorPos()` closed-loop refinement + zero startup latency + `POST /restart` self-reload)
- **Calibration Script:** `C:\Users\zhipe\lerobot\tablet_tools\tablet_calibrate.py`
- **Cameras:**
  - **OBS `screen` (`1280×720`):** `cv2.VideoCapture(3, cv2.CAP_DSHOW)`
  - **Overhead / Physical Monitor Cameras:** OpenCV indices `1` and `2` (check before/during moves to verify clearance and ensure no human hand is on the arm).

## Hard Safety Invariants (NEVER Violate)
1. **NEVER open or command the gripper:** Always disable `gripper` torque (`follower.bus.disable_torque(["gripper"])`) and never include `"gripper.pos"` in `send_action(...)`. The pen is taped to the gripper; opening it will break the mount.
2. **Correct `shoulder_lift` sign:**
   - **Decreasing** `shoulder_lift` (`-`) lifts the arm **UP** away from the tablet.
   - **Increasing** `shoulder_lift` (`+`) lowers the arm **DOWN** toward the tablet.
3. **Never drag across the tablet:** Always lift (`shoulder_lift -= 6°` to `-10°` from calibrated hover) before any horizontal movement, then lower at the destination.
4. **Never blind-dip hard & keep Z-drop vertical:**
   - Never send a large downward dip (`> 0.5°` at once) blindly.
   - To drop **straight down ($\Delta z < 0, \Delta r \approx 0$)** without sliding the cursor horizontally on the tablet: increase `elbow_flex` (`+0.4°` to `+0.5°` per step) while counter-rotating `wrist_flex` (`-0.4°` to `-0.5°`) to keep the pen vertical—instead of pitching `shoulder_lift` forward. Step down gently with a strict cap (`<= 2.5°` total) so the pen tip never presses hard.
5. **Always park high after every task:** Every command/task must end by lifting away (`shoulder_lift -= 15°`) so the pen is well outside the tablet's ~10 mm hover range and the user's mouse is never frozen.

---

## Mode 1: Calibration Mode
Run this whenever the user moves the tablet, changes its height, re-tapes the pen, or asks to recalibrate:

1. **Rough 6-Point Capture (Interactive):**
   Ask the user to run `python tablet_tools\tablet_calibrate.py` (torque disabled on all joints) and guide the pen to 4 hovering corners + center hover + center touch. Treat `tablet_calib.json` as a **rough starting reference only**.
2. **Verify Clearance on Overhead Camera:**
   Capture `cam 1` / `cam 2` to confirm the tablet is inside the arm's 50–70% reach sweet spot and no cables/hands obstruct motion.
3. **Vision-Guided Hover Height Check:**
   Lift `-10°`, move over the center `(630, 500)`, and lower to `calibrated_shoulder_lift - 3.0°`. Capture OBS `screen` (`index 3`, `DSHOW`):
   - If the cursor is not responding yet, step down by `+0.5°` increments until hover tracking engages cleanly without touching the pad.
4. **Feather-Light Click Depth Calibration:**
   From the hover height, step down in `+0.3°` increments (cap `+2.0°`) while watching OBS `screen` until a light click/highlight registers, then lift immediately (`-15°`). Record the gentle `touch_delta` (`0.3°–0.9°`) so future clicks use minimum force.

---

## Mode 2: Task Execution Mode (Vision-Guided Move & Click)

When the user asks to interact with the screen (e.g., *"left click the tiger icon"* or *"right click X"*):

1. **Safety & Clearance Pre-Check:**
   Capture the overhead camera (`cam 1` / `cam 2`) to ensure no hand is holding the arm and the workspace is clear.
2. **Target Acquisition:**
   Capture a fresh `1280×720` frame from OBS `screen` (`index 3`, `DSHOW`). Locate the target `(tx, ty)` (visually or via `gemma4:e4b` `box_2d`) and convert from `1280×720` OBS coordinates to the calibrated Windows screen range in `tablet_calib.json`.
3. **Lifted Travel + High Hover:**
   Lift `shoulder_lift -= 6°`, move smoothly (`cosine` interpolation, `max_relative_target=5.0`) to the rough `(tx, ty)` pose, and lower to safe hover (`calibrated - 2.0°` or `-3.0°`).
4. **Vision-Guided `(dx, dy)` Refinement:**
   Capture OBS `screen` and locate the actual game cursor `(cx, cy)`:
   - Compute `(dx, dy) = (tx - cx, ty - cy)`.
   - If `hypot(dx, dy) > 15 px`, lift slightly (`-4°`), shift the target by `0.8 * (dx, dy)`, lower back to hover, and re-verify on OBS `screen` (repeat up to 3–4 times).
5. **Feather-Light Click (Verified from User Hand Demo & 9-Point Calibration):**
   - Hover height during refinement: pure elbow-only hover (`hover_elbow = 2.0°`, lift-and-reland before every horizontal move so windows are never dragged).
   - Zero-drift vertical Z-drop (`tap_click`): `elbow_flex +dip_deg` with **`wrist_flex -0.60 * dip_deg`** (measured directly from the user's hand demo `-0.70 / +1.14 = -0.60`, keeping `shoulder_lift` 100% locked) and lifting `clear` (`elbow_flex -3.5°`, `wrist_flex +2.1°`) before `lift_away`.
   - **Left-click:** `dip_deg = 4.2°` (or 9-point calibrated value), `hold_s = 0.25 s`.
   - **Right-click:** `dip_deg = 4.2°`, `hold_s = 3.0 s` (Windows Registry `HoldTime = 2300 ms`), motionless hold until white circle completes.
   - **Always wrap in `try ... finally: lift_away(15°)`** so the cursor is freed after every action, abort, or error.
6. **Verify & Park High:**
   Lift away (`shoulder_lift -= 15°`), then capture OBS `screen` (and overhead camera if needed) to confirm:
   - The intended UI action succeeded.
   - The arm is parked high and the user's mouse is free.

---

## Continuous Monitoring & Recovery
- **Before/during every move:** Watch for clamped-goal warnings, unexpected cursor dragging (if a window moves during travel, immediately lift `-10°`!), or missed hover tracking.
- **If anything looks wrong** on the overhead camera or OBS `screen` (e.g., pen angled, cable snagging, cursor frozen, wrong menu opened): **stop immediately, run `--lift-only` (`shoulder_lift -= 15°`), report what was observed, and recalibrate/adjust before retrying.**
