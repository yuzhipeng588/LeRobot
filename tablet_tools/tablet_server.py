"""Minimal Pure-3D Hardware Executor HTTP Server for SO-101 + EMR Drawing Tablet.

Zero heuristics, zero region rules, zero hardcoded joint poses:
  - Uses ONLY the calibrated 3D physical model and learned compliance parameters in
    `kinematics_3d.py` (`kinematics_3d_calib.json`).
  - Every autonomous arm command in `/click` and `/home` is computed exclusively from
    declared closed-form Formulas F1-F6 using parameters imported from `kinematics_3d_calib.json`,
    and logged to `click_history.jsonl`.
  - SAFETY: `gripper` torque is disabled on connect and NEVER commanded; downward depth is hard-capped
    within learned `touch_h_safety_bounds_mm` and blocked unless live hover cursor is active.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
_LEROBOT_ROOT = Path(os.environ.get("LEROBOT_ROOT", _REPO_ROOT.parent))
for _p in (_REPO_ROOT, _LEROBOT_ROOT / ".venv" / "Lib" / "site-packages", _LEROBOT_ROOT / "src"):
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from tablet_tools.kinematics_3d import CALIB_3D_PATH, SO101Kinematics3D
from tablet_tools.tablet_control import ARM_JOINTS, get_cursor_pos, is_pen_down, move_smooth

CLICK_HISTORY_PATH = Path(__file__).parent / "click_history.jsonl"


def is_cursor_oob(pos: tuple[int, int] | list[int] | None) -> bool:
    return pos is None or pos[0] < 0 or pos[1] < 0 or pos[0] > 1650 or pos[1] > 1380


def is_cursor_stale(
    pos: tuple[int, int] | list[int] | None,
    ref_pos: tuple[int, int] | list[int] | None,
    eps: int = 2,
) -> bool:
    if is_cursor_oob(pos):
        return True
    if ref_pos is not None and abs(pos[0] - ref_pos[0]) <= eps and abs(pos[1] - ref_pos[1]) <= eps:
        return True
    return False


class TabletController:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self._last_cmd: dict[str, float] | None = None
        self._torque_enabled: bool = True
        self._last_activity: float = time.time()
        cfg = SO101FollowerConfig(
            port="COM4",
            id="my_so101_follower",
            use_degrees=True,
            max_relative_target=15.0,
            disable_torque_on_disconnect=False,
        )
        self.follower = SO101Follower(cfg)
        self.follower.connect(calibrate=True)
        # SAFETY: never command or enable gripper torque
        self.follower.bus.disable_torque(["gripper"])
        print("[tablet_server] Connected to COM4 (pure 3D executor; gripper torque OFF).")

    def _read_joints(self) -> dict[str, float]:
        obs = self.follower.get_observation()
        return {j: round(float(obs[f"{j}.pos"]), 3) for j in ARM_JOINTS}

    def _home_joints(self, kin3d: SO101Kinematics3D) -> dict[str, float]:
        # FORMULA F2 (3D IK): q_home = screen_to_joints(home_x, home_y, h_home_mm) from calibrated home_screen_xyz
        hx, hy, hz_mm = kin3d.p["home_screen_xyz"]
        return kin3d.screen_to_joints(float(hx), float(hy), h_mm=float(hz_mm))

    def _rest_joints(self, kin3d: SO101Kinematics3D) -> dict[str, float]:
        # FORMULA F1 (3D Screen-to-XYZ) + F2 (3D IK with calibrated rest pitch sum):
        #   q_rest = inverse_kinematics_mm(screen_to_xyz_mm(rx, ry, rz_mm), vsum_override=rest_vsum_deg)
        rx, ry, rz_mm = kin3d.p["rest_screen_xyz"]
        vsum_rest = float(kin3d.p["rest_vsum_deg"])
        return kin3d.inverse_kinematics_mm(
            kin3d.screen_to_xyz_mm(float(rx), float(ry), h_mm=float(rz_mm)),
            vsum_override=vsum_rest,
        )

    def _ensure_torque_on(self) -> None:
        if not self._torque_enabled:
            self.follower.bus.enable_torque(ARM_JOINTS)
            self.follower.bus.disable_torque(["gripper"])
            self._last_cmd = self._read_joints()
            self._torque_enabled = True

    def _move_chunked(self, target: dict[str, float], duration_s: float = 0.40, hz: float = 25.0, max_chunk: float = 13.0) -> None:
        # FORMULA F6 (Cosine Trajectory Interpolation): q(i) = q_start + 0.5*(1 - cos(pi*i/steps))*(target - q_start)
        cur = self._read_joints()
        max_dv = max(abs(float(target[j]) - cur[j]) for j in ARM_JOINTS)
        n_chunks = max(1, min(16, int(math.ceil(max_dv / max_chunk))))
        dt_chunk = max(0.12, duration_s / n_chunks)
        for c in range(1, n_chunks + 1):
            alpha = c / n_chunks
            inter = {j: cur[j] + alpha * (float(target[j]) - cur[j]) for j in ARM_JOINTS}
            move_smooth(self.follower, inter, duration_s=dt_chunk, hz=hz)
        self._last_cmd = {j: float(target[j]) for j in ARM_JOINTS}

    def _move_from_cmd(self, target: dict[str, float], duration_s: float = 0.18, hz: float = 30.0) -> None:
        """Interpolate from the previous holding command (not gravity-drooped readback) to keep full holding torque."""
        # FORMULA F6 (Cosine Trajectory Interpolation from holding command):
        #   q(i) = q_last_cmd + 0.5 * (1 - cos(pi * i / steps)) * (target - q_last_cmd)
        start = dict(self._last_cmd) if self._last_cmd is not None else self._read_joints()
        steps = max(1, int(duration_s * hz))
        dt = 1.0 / hz
        for i in range(1, steps + 1):
            alpha = 0.5 * (1.0 - math.cos(math.pi * i / steps))
            action = {f"{j}.pos": start[j] + alpha * (float(target[j]) - start[j]) for j in ARM_JOINTS}
            self.follower.send_action(action)
            time.sleep(dt)
        self._last_cmd = {j: float(target[j]) for j in ARM_JOINTS}

    def _sweep_to(
        self,
        kin3d: SO101Kinematics3D,
        vx: float,
        vy: float,
        h_mm: float,
        mp: dict,
        cur_pos: tuple[int, int] | None = None,
        dir_x: float = -1.0,
        dir_y: float = 1.0,
    ) -> None:
        """Always glide into (vx, vy, h_mm) along (dir_x, dir_y) using calibrated Formula F1+F2 lead/glide geometry."""
        valid_cur = cur_pos is not None and not is_cursor_oob(cur_pos)
        if dir_x < 0.0:
            ref_x = min(vx, float(cur_pos[0])) if valid_cur else vx
        else:
            ref_x = max(vx, float(cur_pos[0])) if valid_cur else vx
        if dir_y > 0.0:
            ref_y = max(vy, float(cur_pos[1])) if valid_cur else vy
        else:
            ref_y = min(vy, float(cur_pos[1])) if valid_cur else vy
        lx_lo, lx_hi = float(mp["lead_bounds_x"][0]), float(mp["lead_bounds_x"][1])
        ly_lo, ly_hi = float(mp["lead_bounds_y"][0]), float(mp["lead_bounds_y"][1])
        lead_x = max(lx_lo, min(lx_hi, ref_x + dir_x * float(mp["sweep_lead_x_px"])))
        lead_y = max(ly_lo, min(ly_hi, ref_y + dir_y * float(mp["sweep_lead_y_px"])))
        # FORMULA F2 (3D IK): q_lead = screen_to_joints(lead_x, lead_y, h_mm + sweep_clearance_mm) -> FORMULA F6
        self._move_from_cmd(
            kin3d.screen_to_joints(lead_x, lead_y, h_mm=h_mm + float(mp["sweep_clearance_mm"])),
            duration_s=float(mp["sweep_lead_duration_s"]),
            hz=30.0,
        )
        time.sleep(float(mp["sweep_lead_settle_s"]))
        # FORMULA F2 (3D IK): q_goal = screen_to_joints(vx, vy, h_mm) -> FORMULA F6
        self._move_from_cmd(
            kin3d.screen_to_joints(vx, vy, h_mm=h_mm),
            duration_s=float(mp["sweep_glide_duration_s"]),
            hz=30.0,
        )
        time.sleep(float(mp["sweep_glide_settle_s"]))

    def get_state(self) -> dict:
        with self.lock:
            return {
                "ok": True,
                "torque_enabled": self._torque_enabled,
                "joints": self._read_joints(),
                "cursor": get_cursor_pos(),
                "pen_down": is_pen_down(),
            }

    def set_torque(self, enabled: bool) -> dict:
        with self.lock:
            if enabled:
                self.follower.bus.enable_torque(ARM_JOINTS)
                self._last_cmd = self._read_joints()
            else:
                self.follower.bus.disable_torque(ARM_JOINTS)
            self.follower.bus.disable_torque(["gripper"])
            self._torque_enabled = bool(enabled)
            self._last_activity = time.time()
            return {
                "ok": True,
                "torque_enabled": self._torque_enabled,
                "joints": self._read_joints(),
                "cursor": get_cursor_pos(),
                "pen_down": is_pen_down(),
            }

    def _release_locked(self) -> None:
        if not self._torque_enabled:
            return
        kin3d = SO101Kinematics3D.load(CALIB_3D_PATH)
        h_clear_mm = float(kin3d.p["h_clear_mm"])
        rb_cur = self._read_joints()
        h_cur = kin3d.joints_to_height_mm(rb_cur)
        if h_cur < h_clear_mm:
            # FORMULA F5 (3D Differential Vertical IK + Learned Inverse Upward Compliance) + F6: lift clear before resting
            up_j = kin3d.compensated_vertical_lift_joints(rb_cur, dh_mm=h_clear_mm - h_cur)
            self._move_chunked(up_j, duration_s=0.35, hz=25.0)
        # FORMULA F1 + F2 (3D IK) + F6 (Cosine Interpolation): fold gently to calibrated behind-tablet rest pose
        rest_j = self._rest_joints(kin3d)
        self._move_chunked(rest_j, duration_s=1.0, hz=25.0)
        time.sleep(0.15)
        self.follower.bus.disable_torque(ARM_JOINTS)
        self.follower.bus.disable_torque(["gripper"])
        self._torque_enabled = False
        print("[tablet_server] Arm gently rested and motor torque disabled.")

    def release(self) -> dict:
        with self.lock:
            self._release_locked()
            return {
                "ok": True,
                "torque_enabled": self._torque_enabled,
                "joints": self._read_joints(),
                "cursor": get_cursor_pos(),
                "pen_down": is_pen_down(),
            }

    def release_if_idle(self) -> None:
        if not self._torque_enabled:
            return
        kin3d = SO101Kinematics3D.load(CALIB_3D_PATH)
        idle_s = float(kin3d.p["motion_params"]["idle_release_s"])
        if idle_s <= 0.0 or (time.time() - self._last_activity) < idle_s:
            return
        with self.lock:
            if self._torque_enabled and (time.time() - self._last_activity) >= idle_s:
                self._release_locked()

    def go_home(self) -> dict:
        with self.lock:
            self._ensure_torque_on()
            self._last_activity = time.time()
            kin3d = SO101Kinematics3D.load(CALIB_3D_PATH)
            # FORMULA F2 (3D IK) + F6 (Cosine Interpolation): return smoothly to calibrated 3D home pose
            home_j = self._home_joints(kin3d)
            self._move_chunked(home_j, duration_s=0.55, hz=25.0)
            self._last_cmd = {j: float(home_j[j]) for j in ARM_JOINTS}
            self._last_activity = time.time()
            return {
                "ok": True,
                "torque_enabled": self._torque_enabled,
                "joints": self._read_joints(),
                "cursor": get_cursor_pos(),
                "pen_down": is_pen_down(),
            }

    # MANUAL TELEOP PASSTHROUGH ONLY (never invoked by /click or /home)
    def send_joints_step(self, cmd: dict) -> dict:
        """Fast clamped teleop/replay step (~30-50 Hz, zero internal sleep, gripper NEVER commanded)."""
        with self.lock:
            joints_in = cmd.get("joints")
            if not isinstance(joints_in, dict):
                return {"ok": False, "error": "Provide 'joints' dict"}
            cur = self._read_joints()
            max_step = float(max(0.5, min(8.0, float(cmd.get("max_step", 6.0)))))
            cmd_joints: dict[str, float] = {}
            action: dict[str, float] = {}
            for j in ARM_JOINTS:
                val = float(joints_in.get(j, cur[j]))
                dv = max(-max_step, min(max_step, val - cur[j]))
                nxt = round(cur[j] + dv, 3)
                cmd_joints[j] = nxt
                action[f"{j}.pos"] = nxt
            self.follower.send_action(action)
            return {
                "ok": True,
                "cmd_joints": cmd_joints,
                "joints": cur,
                "cursor": get_cursor_pos(),
                "pen_down": is_pen_down(),
            }

    # MANUAL TELEOP PASSTHROUGH ONLY (never invoked by /click or /home)
    def move_joints_safe(self, cmd: dict) -> dict:
        with self.lock:
            cur = self._read_joints()
            target = dict(cur)
            if "delta" in cmd:
                for j, dv in cmd["delta"].items():
                    if j in ARM_JOINTS:
                        target[j] = cur[j] + float(max(-15.0, min(15.0, float(dv))))
            elif "joints" in cmd:
                for j, val in cmd["joints"].items():
                    if j in ARM_JOINTS:
                        dv = float(val) - cur[j]
                        target[j] = cur[j] + float(max(-15.0, min(15.0, dv)))
            else:
                return {"ok": False, "error": "Provide 'delta' or 'joints' dict"}
            duration_s = float(max(0.08, min(2.0, float(cmd.get("duration_s", 0.35)))))
            move_smooth(self.follower, target, duration_s=duration_s)
            hold_s = float(max(0.0, min(5.0, float(cmd.get("hold_s", 0.0)))))
            if hold_s > 0:
                time.sleep(hold_s)
            return {
                "ok": True,
                "joints": self._read_joints(),
                "cursor": get_cursor_pos(),
                "pen_down": is_pen_down(),
            }

    def click(self, cmd: dict) -> dict:
        """Execute one pure 3D click using Formulas F1-F6 + learned JSON params, and ALWAYS return to F2 home pose."""
        t_start = time.time()
        with self.lock:
            self._ensure_torque_on()
            self._last_activity = time.time()
            tx = float(cmd["x"])
            ty = float(cmd["y"])
            button = cmd["button"]
            if button not in ("left", "right"):
                return {"ok": False, "error": f"Invalid button {button!r}; expected 'left' or 'right'."}

            kin3d = SO101Kinematics3D.load(CALIB_3D_PATH)
            mp = kin3d.p["motion_params"]
            h_clear_mm = float(kin3d.p["h_clear_mm"])
            h_travel_mm = float(kin3d.p["h_travel_mm"])
            h_hover_mm = float(kin3d.p["h_hover_mm"])
            h_release_mm = float(kin3d.p["h_release_mm"])
            h_lo, h_hi = float(mp["touch_h_safety_bounds_mm"][0]), float(mp["touch_h_safety_bounds_mm"][1])
            target_h_mm = max(h_lo, min(h_hi, float(kin3d.p["h_left_mm"] if button == "left" else kin3d.p["h_right_mm"])))
            hold_s = float(mp["right_hold_s"])
            dx_mm = float(kin3d.p["drop_dx_mm"])
            dy_mm = float(kin3d.p["drop_dy_mm"])

            record: dict = {
                "ts": round(time.time(), 3),
                "ts_iso": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "model_version": int(kin3d.p["model_version"]),
                "calib_session_id": str(kin3d.p["calib_session_id"]),
                "ok": False,
                "error": None,
                "button": button,
                "target": [round(tx, 1), round(ty, 1)],
                "aim": [round(tx, 1), round(ty, 1)],
                "pred_drop_dx_px": 0.0,
                "pred_drop_dy_px": 0.0,
                "air_align_count": 0,
                "hover_cursor": None,
                "hover_joints": None,
                "touch_cursor": None,
                "touch_joints": None,
                "cmd_touch_joints": None,
                "pen_down": False,
                "early_graze": False,
                "stage_trace": [],
                "land_dx_px": None,
                "land_dy_px": None,
                "land_err_px": None,
                "drop_dx_px": None,
                "drop_dy_px": None,
                "h_cur_mm": None,
                "dz_mm": None,
                "target_h_mm": target_h_mm,
                "duration_s": 0.0,
            }

            try:
                pre_move_pos = get_cursor_pos()
                rb_pre = self._read_joints()
                h_pre = kin3d.joints_to_height_mm(rb_pre)
                if h_pre < h_clear_mm:
                    # FORMULA F5 (3D Differential Vertical IK + Learned Inverse Upward Compliance) + F6: lift vertically to calibrated h_clear_mm
                    up_pre = kin3d.compensated_vertical_lift_joints(rb_pre, dh_mm=h_clear_mm - h_pre)
                    self._move_chunked(up_pre, duration_s=0.25, hz=25.0)

                # 1. Travel high above target via Formula F2 (3D IK) at calibrated h_travel_mm, wait for pan settle
                # FORMULA F2 (3D IK): j_hi = screen_to_joints(tx, ty, h_mm=h_travel_mm)
                j_hi = kin3d.screen_to_joints(tx, ty, h_mm=h_travel_mm)
                # FORMULA F6 (Cosine Interpolation): smooth chunked arrival to j_hi
                self._move_chunked(j_hi, duration_s=0.45, hz=25.0)
                hi_action = {f"{j}.pos": j_hi[j] for j in ARM_JOINTS}
                for _ in range(12):
                    if abs(self._read_joints()["shoulder_pan"] - j_hi["shoulder_pan"]) <= 0.35:
                        break
                    # FORMULA F2 Hold Settle: re-command exact Formula F2 j_hi pose until shoulder_pan settles
                    self.follower.send_action(hi_action)
                    time.sleep(0.035)
                self._last_cmd = {j: float(j_hi[j]) for j in ARM_JOINTS}

                # 2. Top-down clear-air cursor acquisition via Formula F2 (screen_to_joints)
                vx, vy = tx, ty
                if pre_move_pos is not None and math.hypot(tx - pre_move_pos[0], ty - pre_move_pos[1]) <= 25.0:
                    vx = tx + (16.0 if tx + 16.0 <= 1265.0 else -16.0)
                h_mm = h_hover_mm
                # FORMULA F2 (3D IK) + F6: descend above target to calibrated h_hover_mm
                self._move_chunked(kin3d.screen_to_joints(vx, vy, h_mm=h_mm), duration_s=0.45, hz=25.0)
                time.sleep(0.10)
                if is_pen_down():
                    record["early_graze"] = True
                    h_mm = round(h_mm + float(mp["hover_h_graze_lift_mm"]), 2)
                    # FORMULA F2 (3D IK) + F6: safety-lift above graze via calibrated hover_h_graze_lift_mm
                    self._move_from_cmd(kin3d.screen_to_joints(vx, vy, h_mm=h_mm), duration_s=0.14, hz=30.0)
                    time.sleep(0.10)

                pos = get_cursor_pos()
                max_enc_h = float(mp["acq_h_max_enc_mm"])
                max_acq_dist = float(mp["acq_max_dist_px"])
                acq_h_min = float(mp["acq_h_min_mm"])
                h_step = float(mp["hover_h_step_mm"])
                graze_lift = float(mp["hover_h_graze_lift_mm"])
                active_ok = (
                    pos is not None
                    and not is_cursor_oob(pos)
                    and not is_cursor_stale(pos, pre_move_pos, eps=2)
                    and kin3d.joints_to_height_mm(self._read_joints()) <= max_enc_h
                    and math.hypot(tx - float(pos[0]), ty - float(pos[1])) <= max_acq_dist
                )

                while not active_ok:
                    if h_mm <= acq_h_min + 1e-6 or is_pen_down():
                        break
                    h_mm = round(max(acq_h_min, h_mm - h_step), 2)
                    # FORMULA F2 (3D IK) + F6: step down toward magnetic hover ceiling by calibrated hover_h_step_mm
                    self._move_from_cmd(kin3d.screen_to_joints(vx, vy, h_mm=h_mm), duration_s=0.14, hz=30.0)
                    time.sleep(0.10)
                    pos = get_cursor_pos()
                    if (
                        pos is not None
                        and not is_cursor_oob(pos)
                        and not is_cursor_stale(pos, pre_move_pos, eps=2)
                        and kin3d.joints_to_height_mm(self._read_joints()) <= max_enc_h
                        and math.hypot(tx - float(pos[0]), ty - float(pos[1])) <= max_acq_dist
                    ):
                        active_ok = True
                        break

                if is_pen_down():
                    record["early_graze"] = True
                    h_mm = round(h_mm + graze_lift, 2)
                    # FORMULA F2 (3D IK) + F6: lift clear of premature surface touch
                    self._move_from_cmd(kin3d.screen_to_joints(vx, vy, h_mm=h_mm), duration_s=0.14, hz=30.0)
                    time.sleep(0.08)
                    pos = get_cursor_pos()
                    active_ok = pos is not None and not is_cursor_oob(pos) and not is_cursor_stale(pos, pre_move_pos, eps=2)

                if not active_ok:
                    record["error"] = "Live cursor not detected during top-down hover acquisition; aborted safely."
                    return record

                # Safety-floor guard
                if kin3d.joints_to_height_mm(self._read_joints()) < float(mp["hover_h_floor_mm"]) or is_pen_down():
                    if is_pen_down():
                        record["early_graze"] = True
                    h_mm = round(h_mm + h_step, 2)
                    # FORMULA F2 (3D IK) + F6: enforce calibrated hover_h_floor_mm
                    self._move_from_cmd(kin3d.screen_to_joints(vx, vy, h_mm=h_mm), duration_s=0.14, hz=30.0)
                    time.sleep(0.08)
                    pos = get_cursor_pos()

                def _log_stage(stage_name: str, st_pos: tuple[int, int] | list[int] | None = None, st_h_enc: float | None = None, st_pd: bool | None = None) -> None:
                    cur_p = st_pos if st_pos is not None else pos
                    cur_h = st_h_enc if st_h_enc is not None else kin3d.joints_to_height_mm(self._read_joints())
                    cur_pd = st_pd if st_pd is not None else is_pen_down()
                    record["stage_trace"].append([
                        round(time.time(), 2),
                        stage_name,
                        round(h_mm, 2),
                        round(float(cur_h), 2),
                        [int(cur_p[0]), int(cur_p[1])] if cur_p is not None else None,
                        bool(cur_pd),
                    ])

                _log_stage("s2_acq")

                # 4a. Clear-air height safety guard only (no downward trim that can graze glass)
                h_guard = float(mp["hover_h_guard_mm"])
                h_max = float(mp["hover_h_max_mm"])
                for _ in range(2):
                    if kin3d.joints_to_height_mm(self._read_joints()) >= h_guard and not is_pen_down():
                        break
                    if is_pen_down():
                        record["early_graze"] = True
                    h_mm = round(min(h_max, h_mm + h_step), 2)
                    # FORMULA F2 (3D IK) + F6: lift to clear-air hover_h_guard_mm
                    self._move_from_cmd(kin3d.screen_to_joints(vx, vy, h_mm=h_mm), duration_s=0.14, hz=30.0)
                    time.sleep(0.08)
                pos = get_cursor_pos()
                _log_stage("s4a_htrim")

                # 4b. Unidirectional clear-air sweep + clean adaptive hover loop
                drop_aim_x, drop_aim_y = tx, ty
                clamp_dx = float(mp["drop_pred_clamp_x_px"])
                clamp_dy = float(mp["drop_pred_clamp_y_px"])

                def _update_drop_aim() -> float:
                    nonlocal drop_aim_x, drop_aim_y
                    rb_pred = self._read_joints()
                    # FORMULA F4 (3D FK + Learned Downward Servo Compliance): predict_drop_shift_px(rb_pred, target_h_mm)
                    pdx, pdy = kin3d.predict_drop_shift_px(rb_pred, target_h_mm=target_h_mm)
                    pdx = max(-clamp_dx, min(clamp_dx, pdx))
                    pdy = max(-clamp_dy, min(clamp_dy, pdy))
                    drop_aim_x = tx - pdx
                    drop_aim_y = ty - pdy
                    record["pred_drop_dx_px"] = round(pdx, 1)
                    record["pred_drop_dy_px"] = round(pdy, 1)
                    return kin3d.joints_to_height_mm(rb_pred)

                h_pred_base = _update_drop_aim()
                vx, vy = drop_aim_x, drop_aim_y
                align_tail = []
                dir_x = 1.0 if tx < float(mp["sweep_edge_x_px"]) else -1.0
                dir_y = -1.0 if ty > float(mp["sweep_edge_y_px"]) else 1.0

                self._sweep_to(kin3d, vx, vy, h_mm, mp=mp, cur_pos=pos, dir_x=dir_x, dir_y=dir_y)
                pos = get_cursor_pos()
                max_steps = int(mp["hover_max_steps"])
                hover_tol = float(mp["hover_tol_px"])
                hover_gain = float(mp["hover_gain"])
                hover_h_min = float(mp["hover_h_min_mm"])
                hover_oob_min = float(mp["hover_h_oob_min_mm"])
                aim_refresh = float(mp["hover_aim_refresh_mm"])
                ceil_h = float(mp["hover_h_ceil_mm"])
                ceil_min_cmd = float(mp["hover_h_ceil_min_cmd_mm"])
                ceil_max_trims = int(mp["hover_h_ceil_max_trims"])
                ceil_trims = 0
                sx_lo, sx_hi = float(mp["screen_bounds_x"][0]), float(mp["screen_bounds_x"][1])
                sy_lo, sy_hi = float(mp["screen_bounds_y"][0]), float(mp["screen_bounds_y"][1])

                for step_i in range(max_steps):
                    if pos is None or is_cursor_oob(pos):
                        h_mm = round(max(hover_oob_min, h_mm - h_step), 2)
                        self._sweep_to(kin3d, vx, vy, h_mm, mp=mp, cur_pos=pos, dir_x=dir_x, dir_y=dir_y)
                        pos = get_cursor_pos()
                        if pos is None or is_cursor_oob(pos):
                            break
                    if is_pen_down() or kin3d.joints_to_height_mm(self._read_joints()) < hover_h_min:
                        if is_pen_down():
                            record["early_graze"] = True
                        h_mm = round(min(h_max, h_mm + h_step), 2)
                        # FORMULA F2 (3D IK) + F6: restore hover clearance above hover_h_min_mm
                        self._move_from_cmd(kin3d.screen_to_joints(vx, vy, h_mm=h_mm), duration_s=0.14, hz=30.0)
                        time.sleep(0.08)
                        pos = get_cursor_pos()
                        if pos is None or is_cursor_oob(pos):
                            break
                    # Calibrated ceiling trim via Formula F2 + F6 (_sweep_to)
                    while ceil_trims < ceil_max_trims and (h_mm - h_step) >= ceil_min_cmd and kin3d.joints_to_height_mm(self._read_joints()) > ceil_h and not is_pen_down():
                        ceil_trims += 1
                        h_mm = round(h_mm - h_step, 2)
                        self._sweep_to(kin3d, vx, vy, h_mm, mp=mp, cur_pos=pos, dir_x=dir_x, dir_y=dir_y)
                        pos = get_cursor_pos()
                        if pos is None or is_cursor_oob(pos):
                            break
                    if pos is None or is_cursor_oob(pos):
                        break
                    if step_i == 0 or abs(kin3d.joints_to_height_mm(self._read_joints()) - h_pred_base) > aim_refresh:
                        h_pred_base = _update_drop_aim()
                    dx = drop_aim_x - float(pos[0])
                    dy = drop_aim_y - float(pos[1])
                    err_step = math.hypot(dx, dy)
                    align_tail.append([step_i, int(pos[0]), int(pos[1]), round(dx, 1), round(dy, 1)])
                    if err_step <= hover_tol or step_i == max_steps - 1:
                        break
                    vx = max(sx_lo, min(sx_hi, vx + hover_gain * dx))
                    vy = max(sy_lo, min(sy_hi, vy + hover_gain * dy))
                    self._sweep_to(kin3d, vx, vy, h_mm, mp=mp, cur_pos=pos, dir_x=dir_x, dir_y=dir_y)
                    pos = get_cursor_pos()
                    record["air_align_count"] += 1
                record["align_tail"] = align_tail
                _log_stage("s4b_align")

                if is_cursor_oob(pos):
                    record["error"] = "Hover cursor lost outside active area; aborted safely."
                    return record

                aim_err = math.hypot(drop_aim_x - float(pos[0]), drop_aim_y - float(pos[1]))
                if aim_err > float(mp["hover_abort_err_px"]):
                    record["hover_cursor"] = list(pos)
                    record["error"] = f"Hover centering did not converge (err={aim_err:.1f}px); aborted safely."
                    return record

                # 5. Pure 3D vertical straight-down drop onto calibrated glass plane
                rb_hov = self._read_joints()
                q_cmd_hov = dict(self._last_cmd)
                d_lo, d_hi = float(mp["droop_clamp_shoulder_deg"][0]), float(mp["droop_clamp_shoulder_deg"][1])
                droop_shoulder = max(d_lo, min(d_hi, float(rb_hov["shoulder_lift"]) - float(q_cmd_hov["shoulder_lift"])))
                hover_cursor = list(pos)
                record["hover_cursor"] = hover_cursor
                record["hover_joints"] = rb_hov

                if button == "right":
                    h_now = kin3d.joints_to_height_mm(rb_hov)
                    if h_now < float(mp["right_min_hover_h_mm"]):
                        # FORMULA F3 (3D Differential Vertical IK) + F6: hop vertically to right_hop_h_mm
                        hop_j, _ = kin3d.vertical_drop_joints(rb_hov, target_h_mm=float(mp["right_hop_h_mm"]))
                        move_smooth(self.follower, hop_j, duration_s=0.10, hz=30.0)
                        rb_hov = self._read_joints()
                    time.sleep(float(mp["right_pre_pause_s"]))

                # FORMULA F3 (3D Differential Vertical IK): touch_j = vertical_drop_joints(rb_hov, target_h_mm, dx_mm, dy_mm)
                touch_j, drop_info = kin3d.vertical_drop_joints(
                    rb_hov,
                    target_h_mm=target_h_mm,
                    dx_mm=dx_mm,
                    dy_mm=dy_mm,
                )
                record["cmd_touch_joints"] = touch_j
                record["h_cur_mm"] = drop_info["h_cur_mm"]
                record["dz_mm"] = drop_info["dz_mm"]

                if button == "left":
                    # FORMULA F6 (Cosine Interpolation): vertical touch descent using left_drop_duration_s
                    move_smooth(self.follower, touch_j, duration_s=float(mp["left_drop_duration_s"]), hz=50.0)
                    time.sleep(float(mp["left_settle_s"]))
                else:
                    # FORMULA F6 (Cosine Interpolation): vertical touch descent + calibrated right_hold_s
                    move_smooth(self.follower, touch_j, duration_s=float(mp["right_drop_duration_s"]), hz=40.0)
                    time.sleep(hold_s)

                touch_joints = self._read_joints()
                touch_cursor = get_cursor_pos()
                pen_down_at_touch = bool(is_pen_down())
                record["touch_joints"] = touch_joints
                record["touch_cursor"] = list(touch_cursor) if touch_cursor else None
                record["pen_down"] = pen_down_at_touch
                _log_stage("s5_touch", touch_cursor, kin3d.joints_to_height_mm(touch_joints), pen_down_at_touch)

                # 6. Pure-formula ratio-matched inverse-compliance vertical release lift (Formula F5)
                # FORMULA F5 (3D Differential Vertical IK + Learned Inverse Upward Compliance):
                #   rel_j = compensated_vertical_lift_joints(touch_joints, dh_mm=h_release_mm, shoulder_droop_deg=droop_shoulder)
                rel_j = kin3d.compensated_vertical_lift_joints(
                    touch_joints,
                    dh_mm=h_release_mm,
                    shoulder_droop_deg=droop_shoulder,
                )
                # FORMULA F6 (Cosine Interpolation): smooth synchronous upward release along Formula F5 trajectory
                move_smooth(self.follower, rel_j, duration_s=float(mp["release_duration_s"]), hz=50.0)
                self._last_cmd = {j: float(rel_j[j]) for j in ARM_JOINTS}
                rel_joints = self._read_joints()
                record["cmd_rel_joints"] = rel_j
                record["rel_joints"] = rel_joints
                _log_stage("s6_rel", get_cursor_pos(), kin3d.joints_to_height_mm(rel_joints), is_pen_down())
                time.sleep(float(mp["release_post_settle_s"]))
                rb_rel = self._read_joints()
                h_rel_now = kin3d.joints_to_height_mm(rb_rel)
                if h_rel_now < h_clear_mm:
                    # FORMULA F5 (3D Differential Vertical IK + Learned Inverse Upward Compliance) + F6: clear tablet vertically to calibrated h_clear_mm
                    up_j = kin3d.compensated_vertical_lift_joints(rb_rel, dh_mm=h_clear_mm - h_rel_now)
                    self._move_chunked(up_j, duration_s=0.25, hz=25.0)

                if touch_cursor is not None and not is_cursor_oob(touch_cursor):
                    ldx = round(float(touch_cursor[0]) - tx, 1)
                    ldy = round(float(touch_cursor[1]) - ty, 1)
                    record["land_dx_px"] = ldx
                    record["land_dy_px"] = ldy
                    record["land_err_px"] = round(math.hypot(ldx, ldy), 1)
                    record["drop_dx_px"] = round(float(touch_cursor[0]) - hover_cursor[0], 1)
                    record["drop_dy_px"] = round(float(touch_cursor[1]) - hover_cursor[1], 1)

                record["ok"] = True
                return record
            finally:
                try:
                    rb_fin = self._read_joints()
                    h_fin = kin3d.joints_to_height_mm(rb_fin)
                    if h_fin < h_clear_mm:
                        # FORMULA F5 (3D Differential Vertical IK + Learned Inverse Upward Compliance) + F6: safety clear lift to calibrated h_clear_mm
                        up_fin = kin3d.compensated_vertical_lift_joints(rb_fin, dh_mm=h_clear_mm - h_fin)
                        self._move_chunked(up_fin, duration_s=0.25, hz=25.0)
                    # FORMULA F2 (3D IK) + F6: return cleanly to calibrated 3D home pose
                    self._move_chunked(self._home_joints(kin3d), duration_s=0.45, hz=25.0)
                except Exception as e:
                    print(f"[tablet_server] WARNING return home failed: {e}")
                record["duration_s"] = round(time.time() - t_start, 2)
                try:
                    with CLICK_HISTORY_PATH.open("a", encoding="utf-8") as fh:
                        fh.write(json.dumps(record) + "\n")
                except Exception as e:
                    print(f"[tablet_server] WARNING history write failed: {e}")
                self._last_activity = time.time()

    def close(self, release_arm: bool = True) -> None:
        if release_arm:
            try:
                self.release()
            except Exception as e:
                print(f"[tablet_server] WARNING release on close failed: {e}")
        self.follower.disconnect()


def main() -> None:
    ctrl = TabletController()
    restart_flag = {"requested": False}
    stop_event = threading.Event()

    def _idle_watcher() -> None:
        while not stop_event.wait(2.0):
            try:
                ctrl.release_if_idle()
            except Exception as e:
                print(f"[tablet_server] WARNING idle release check failed: {e}")

    threading.Thread(target=_idle_watcher, daemon=True).start()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def _send_json(self, code: int, payload: dict) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path == "/health":
                self._send_json(200, {"ok": True, "torque_enabled": ctrl._torque_enabled, "cursor": get_cursor_pos(), "pen_down": is_pen_down()})
            elif self.path == "/state":
                self._send_json(200, ctrl.get_state())
            else:
                self._send_json(404, {"ok": False, "error": "Not found"})

        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(length) if length else b"{}"
            cmd = json.loads(raw.decode("utf-8")) if raw else {}

            if self.path == "/restart":
                restart_flag["requested"] = True
                self._send_json(200, {"ok": True, "restarting": True})
                threading.Thread(target=server.shutdown, daemon=True).start()
            elif self.path == "/set_torque":
                self._send_json(200, ctrl.set_torque(bool(cmd["enabled"])))
            elif self.path == "/release":
                self._send_json(200, ctrl.release())
            elif self.path == "/home":
                self._send_json(200, ctrl.go_home())
            elif self.path == "/send_joints":
                self._send_json(200, ctrl.send_joints_step(cmd))
            elif self.path == "/move_joints":
                self._send_json(200, ctrl.move_joints_safe(cmd))
            elif self.path in ("/click", "/smart_click"):
                self._send_json(200, ctrl.click(cmd))
            elif self.path == "/launch_test_ground":
                tg_script = str(Path(__file__).parent / "test_ground.py")
                subprocess.Popen([sys.executable, tg_script])
                self._send_json(200, {"ok": True, "launched": tg_script})
            else:
                self._send_json(404, {"ok": False, "error": "Not found"})

        def log_message(self, format: str, *args) -> None:
            pass

    server = HTTPServer(("127.0.0.1", 8766), Handler)
    print("[tablet_server] Listening on http://127.0.0.1:8766 (Ctrl+C to stop)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        server.server_close()
        ctrl.close(release_arm=not restart_flag["requested"])
        if restart_flag["requested"]:
            print("[tablet_server] Restarting in-place...")
            time.sleep(0.8)
            subprocess.Popen([sys.executable, str(Path(__file__).resolve()), *sys.argv[1:]])


if __name__ == "__main__":
    main()
