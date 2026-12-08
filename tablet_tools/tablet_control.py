"""Closed-loop SO-101 controller for EMR drawing tablet + optional gemma4:e4b vision.

SAFETY:
- Never commands or opens the gripper (`gripper` torque is disabled on connect).
- Moves smoothly in small interpolated steps.
"""

import argparse
import base64
import ctypes
import json
import math
import re
import time
from pathlib import Path

import cv2
import numpy as np
import requests

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
CALIB_PATH = Path(__file__).parent / "tablet_calib.json"


class POINT(ctypes.Structure):
    _fields_ = [("x", ctypes.c_long), ("y", ctypes.c_long)]


def get_cursor_pos() -> tuple[int, int] | None:
    pt = POINT()
    ok = ctypes.windll.user32.GetCursorPos(ctypes.byref(pt))
    if not ok:
        return None
    return int(pt.x), int(pt.y)


def is_pen_down() -> bool:
    """Returns True if Wacom pen tip is currently pressing the tablet (Windows VK_LBUTTON)."""
    return bool(ctypes.windll.user32.GetAsyncKeyState(0x01) & 0x8000)


# SO-101 planar link lengths (mm): upper arm (shoulder->elbow) and forearm (elbow->wrist)
L1_MM = 115.9
L2_MM = 134.9


def vertical_z_step(joints: dict[str, float], dz_mm: float) -> dict[str, float]:
    """Compute exact 2-link Jacobian joint deltas for pure vertical dz_mm (+ = UP, - = DOWN) with dr = 0.

    Keeps the pen vertical by counter-rotating wrist_flex by -(dq1 + dq2).
    """
    q1 = math.radians(joints["shoulder_lift"])
    q12 = math.radians(joints["shoulder_lift"] + joints["elbow_flex"])
    # Forward kinematics (r = horizontal reach, z = height):
    #   r = L1*sin(q1) + L2*sin(q12)
    #   z = L1*cos(q1) + L2*cos(q12)
    # Jacobian J = [[dr/dq1, dr/dq2], [dz/dq1, dz/dq2]]:
    j11 = L1_MM * math.cos(q1) + L2_MM * math.cos(q12)
    j12 = L2_MM * math.cos(q12)
    j21 = -L1_MM * math.sin(q1) - L2_MM * math.sin(q12)
    j22 = -L2_MM * math.sin(q12)
    det = j11 * j22 - j12 * j21
    if abs(det) < 1e-3:
        # Near singularity fallback: gentle elbow_flex move
        dq1_deg = 0.0
        dq2_deg = -dz_mm * 0.45
    else:
        # Solve J * [dq1, dq2]^T = [0, dz_mm]^T
        dq1_rad = (-j12 * dz_mm) / det
        dq2_rad = (j11 * dz_mm) / det
        dq1_deg = math.degrees(dq1_rad)
        dq2_deg = math.degrees(dq2_rad)

    # Safety clamp per call so we never command a violent jump
    dq1_deg = float(np.clip(dq1_deg, -12.0, 12.0))
    dq2_deg = float(np.clip(dq2_deg, -12.0, 12.0))

    out = dict(joints)
    out["shoulder_lift"] = joints["shoulder_lift"] + dq1_deg
    out["elbow_flex"] = joints["elbow_flex"] + dq2_deg
    out["wrist_flex"] = joints["wrist_flex"] - (dq1_deg + dq2_deg)
    return out


class TabletMapper:
    """Maps screen (x, y) coordinates to the 5 SO-101 arm joint angles using 4-corner calibration."""

    def __init__(self, calib_path: Path = CALIB_PATH) -> None:
        self.poses = json.loads(calib_path.read_text(encoding="utf-8"))
        # Build 2D affine/bilinear bounds from the 4 corners
        tl = self.poses["top_left"]
        tr = self.poses["top_right"]
        br = self.poses["bottom_right"]
        bl = self.poses["bottom_left"]

        self.x_min = 0.5 * (tl["cursor"][0] + bl["cursor"][0])
        self.x_max = 0.5 * (tr["cursor"][0] + br["cursor"][0])
        self.y_min = 0.5 * (tl["cursor"][1] + tr["cursor"][1])
        self.y_max = 0.5 * (bl["cursor"][1] + br["cursor"][1])

    def screen_to_joints(self, sx: float, sy: float) -> dict[str, float]:
        u = float(np.clip((sx - self.x_min) / max(1.0, self.x_max - self.x_min), -0.2, 1.25))
        v = float(np.clip((sy - self.y_min) / max(1.0, self.y_max - self.y_min), -0.2, 1.25))

        tl = self.poses["top_left"]["joints"]
        tr = self.poses["top_right"]["joints"]
        br = self.poses["bottom_right"]["joints"]
        bl = self.poses["bottom_left"]["joints"]

        joints = {}
        for j in ARM_JOINTS:
            top = (1.0 - u) * tl[j] + u * tr[j]
            bot = (1.0 - u) * bl[j] + u * br[j]
            joints[j] = (1.0 - v) * top + v * bot
        return joints


def move_smooth(follower: SO101Follower, target_joints: dict[str, float], duration_s: float = 0.8, hz: float = 20.0) -> None:
    obs = follower.get_observation()
    start_joints = {j: float(obs[f"{j}.pos"]) for j in ARM_JOINTS}
    steps = max(1, int(duration_s * hz))
    dt = 1.0 / hz
    for i in range(1, steps + 1):
        alpha = 0.5 * (1.0 - math.cos(math.pi * i / steps))  # cosine ease-in-out
        action = {f"{j}.pos": start_joints[j] + alpha * (target_joints[j] - start_joints[j]) for j in ARM_JOINTS}
        follower.send_action(action)
        time.sleep(dt)


def move_and_refine(
    follower: SO101Follower,
    mapper: TabletMapper,
    target_x: float,
    target_y: float,
    tol_px: float = 15.0,
    max_iters: int = 4,
    hover_lift_deg: float = 6.0,
) -> tuple[int, int] | None:
    vx, vy = float(target_x), float(target_y)
    # Decreasing shoulder_lift lifts the upper arm UP off the tablet
    obs = follower.get_observation()
    cur_pose = {j: float(obs[f"{j}.pos"]) for j in ARM_JOINTS}
    cur_pose["shoulder_lift"] -= hover_lift_deg
    move_smooth(follower, cur_pose, duration_s=0.4)

    joints = mapper.screen_to_joints(vx, vy)
    joints_lifted = dict(joints)
    joints_lifted["shoulder_lift"] -= hover_lift_deg
    move_smooth(follower, joints_lifted, duration_s=1.2)
    # Lower to calibrated hover height
    move_smooth(follower, joints, duration_s=0.4)
    time.sleep(0.25)

    pos = get_cursor_pos()
    if pos is None:
        print("[refine] GetCursorPos unavailable in this session; using direct 4-corner mapping.")
        return None
    cx, cy = pos
    for it in range(max_iters):
        dx = target_x - cx
        dy = target_y - cy
        err = math.hypot(dx, dy)
        print(f"[refine {it}] target=({target_x:.0f}, {target_y:.0f}) cursor=({cx}, {cy}) err={err:.1f}px")
        if err <= tol_px:
            break
        vx += 0.8 * dx
        vy += 0.8 * dy
        joints = mapper.screen_to_joints(vx, vy)
        move_smooth(follower, joints, duration_s=0.45)
        time.sleep(0.2)
        pos = get_cursor_pos()
        if pos is None:
            break
        cx, cy = pos
    return cx, cy


def touch_stop_click(
    follower: SO101Follower,
    max_dip_mm: float = 12.0,
    step_mm: float = 1.0,
    hold_s: float = 0.15,
) -> dict:
    """Feather-light closed-loop click: steps straight down in -step_mm Jacobian increments and
    STOPS the instant Windows VK_LBUTTON (Wacom pen nib switch) fires.
    """
    obs = follower.get_observation()
    hover = {j: float(obs[f"{j}.pos"]) for j in ARM_JOINTS}
    cur = dict(hover)
    dipped_mm = 0.0
    touched = False

    # If already touching before click, lift slightly first so we register a clean press
    if is_pen_down():
        hover = vertical_z_step(hover, +3.0)
        move_smooth(follower, hover, duration_s=0.15)
        cur = dict(hover)
        time.sleep(0.05)

    steps = max(1, int(max_dip_mm / step_mm))
    for _ in range(steps):
        cur = vertical_z_step(cur, -step_mm)
        dipped_mm += step_mm
        move_smooth(follower, cur, duration_s=0.06, hz=50.0)
        # Poll VK_LBUTTON briefly after each 1 mm step
        for _ in range(4):
            if is_pen_down():
                touched = True
                break
            time.sleep(0.015)
        if touched:
            break

    if touched:
        time.sleep(hold_s)
    # Lift cleanly back to hover
    move_smooth(follower, hover, duration_s=0.2)
    return {"touched": touched, "dipped_mm": round(dipped_mm, 1)}


def tap_click(follower: SO101Follower, dip_deg: float = 3.8, hold_s: float = 0.25) -> None:
    """Zero-drift vertical Z-drop: empirically solved zero-crossing ratio wrist/elbow = -0.84
    (-0.60 gave +23.8 px/deg, -1.00 gave -15.7 px/deg -> -0.84 cancels Y-drift to ~0 px!).
    Lifts cleanly +3.5 deg above hover before shoulder_lift lift_away.
    """
    obs = follower.get_observation()
    hover = {j: float(obs[f"{j}.pos"]) for j in ARM_JOINTS}
    touch = dict(hover)
    touch["elbow_flex"] = hover["elbow_flex"] + dip_deg
    touch["wrist_flex"] = hover["wrist_flex"] - 0.84 * dip_deg
    clear = dict(hover)
    clear["elbow_flex"] = hover["elbow_flex"] - 3.5
    clear["wrist_flex"] = hover["wrist_flex"] + 0.84 * 3.5
    move_smooth(follower, touch, duration_s=0.20)
    time.sleep(hold_s)
    move_smooth(follower, clear, duration_s=0.18)
    time.sleep(0.08)


def lift_away(follower: SO101Follower, lift_deg: float = 15.0) -> None:
    """Decreases shoulder_lift to lift the pen well out of tablet hover range."""
    obs = follower.get_observation()
    pose = {j: float(obs[f"{j}.pos"]) for j in ARM_JOINTS}
    pose["shoulder_lift"] = pose["shoulder_lift"] - lift_deg
    move_smooth(follower, pose, duration_s=0.6)


def ask_gemma4_target(instruction: str, screen_w: int, screen_h: int, ollama_url: str = "http://localhost:11435/api/generate") -> tuple[int, int]:
    cap = cv2.VideoCapture(3, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError("Failed to capture from OBS Virtual Camera (index 3, DSHOW)")

    _, buf = cv2.imencode(".jpg", frame)
    b64 = base64.b64encode(buf).decode("utf-8")
    prompt = (
        f"Task: {instruction}. "
        "Return ONLY a JSON object with key \"box_2d\" in [ymin, xmin, ymax, xmax] normalized to 0-1000."
    )
    resp = requests.post(
        ollama_url,
        json={
            "model": "gemma4:e4b",
            "prompt": prompt,
            "images": [b64],
            "stream": False,
            "think": False,
            "options": {"temperature": 0, "num_predict": 120},
        },
        timeout=120,
    )
    txt = resp.json().get("response", "").strip()
    print("gemma4 raw:", txt)
    m = re.search(r"\{.*\}", txt, re.S)
    box = json.loads(m.group(0)).get("box_2d", []) if m else []
    if len(box) != 4:
        raise ValueError(f"Could not parse box_2d from gemma4: {txt}")
    ymin, xmin, ymax, xmax = box
    tx = int(((xmin + xmax) / 2.0) * screen_w / 1000.0)
    ty = int(((ymin + ymax) / 2.0) * screen_h / 1000.0)
    return tx, ty


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--x", type=float, default=None)
    parser.add_argument("--y", type=float, default=None)
    parser.add_argument("--gemma", type=str, default=None, help="Instruction for gemma4:e4b to pick target")
    parser.add_argument("--click", choices=["none", "left", "right"], default="none")
    parser.add_argument("--dip-deg", type=float, default=1.5)
    parser.add_argument("--lift", action="store_true", help="Lift arm out of hover range after action")
    parser.add_argument("--lift-only", action="store_true", help="Immediately lift arm up and exit")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    if args.lift_only:
        cfg = SO101FollowerConfig(
            port="COM4",
            id="my_so101_follower",
            use_degrees=True,
            max_relative_target=5.0,
            disable_torque_on_disconnect=False,
        )
        follower = SO101Follower(cfg)
        follower.connect(calibrate=True)
        follower.bus.disable_torque(["gripper"])
        try:
            lift_away(follower, lift_deg=15.0)
            print("Lifted arm safely away from tablet.")
        finally:
            follower.disconnect()
        return

    mapper = TabletMapper()
    if args.gemma:
        tx, ty = ask_gemma4_target(args.gemma, int(mapper.x_max), int(mapper.y_max))
        print(f"gemma4 target: ({tx}, {ty})")
    elif args.x is not None and args.y is not None:
        tx, ty = args.x, args.y
    else:
        tx, ty = 0.5 * (mapper.x_min + mapper.x_max), 0.5 * (mapper.y_min + mapper.y_max)

    joints = mapper.screen_to_joints(tx, ty)
    print(f"Target ({tx:.0f}, {ty:.0f}) -> joints: { {k: round(v, 2) for k, v in joints.items()} }")
    if args.dry_run:
        return

    cfg = SO101FollowerConfig(
        port="COM4",
        id="my_so101_follower",
        use_degrees=True,
        max_relative_target=5.0,
        disable_torque_on_disconnect=False,
    )
    follower = SO101Follower(cfg)
    follower.connect(calibrate=True)
    # SAFETY: Disable gripper torque so it is never driven or opened.
    follower.bus.disable_torque(["gripper"])

    try:
        move_and_refine(follower, mapper, tx, ty)
        if args.click == "left":
            tap_click(follower, dip_deg=args.dip_deg, hold_s=0.08)
        elif args.click == "right":
            tap_click(follower, dip_deg=args.dip_deg, hold_s=0.95)
        if args.lift:
            lift_away(follower)
    finally:
        follower.disconnect()


if __name__ == "__main__":
    main()
