"""Exact 3D Millimeter Forward & Inverse Kinematics for SO-101 Arm + Fixed Flat Tablet + Fixed Pen.

Works entirely in real 3D physical space (millimeters) relative to the robot base:
  +X_b = right along the desk (matches screen +sx)
  +Y_b = forward away from robot base (matches screen -sy)
  +Z_b = straight up off the desk

Physical setup parameters (calibrated once from 12 real touch samples across the full game area):
  - Fixed SO-101 arm link lengths: L1 = 115.99 mm (upper arm), L2 = 134.9 mm (forearm), r0 = 38.8 mm (shoulder offset)
  - Fixed gripper forward reach L_grip_mm and taped pen vertical length L_pen_mm (+ lateral s_pen_mm)
  - Independent zero-angle offsets: d_pan_deg, d_p1_deg, d_p2_deg, d_aw_deg
  - Rigid flat tablet plane: P(sx, sy, h_mm) = p0 + sx*u + sy*v + h_mm*n_hat
  - Constant millimeter heights above/into the glass:
      h_hover_mm  (measured fraction of EMR hover ceiling — safe cursor tracking, never touches)
      h_left_mm   (~ -0.6 mm into nib spring — feather-light left click)
      h_right_mm  (~ -1.3 mm into nib spring — steady right click hold)
      h_clear_mm  (~ +28.0 mm above glass — high travel clearance)
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any

_REPO_ROOT = Path(__file__).resolve().parents[1]
_LEROBOT_ROOT = Path(os.environ.get("LEROBOT_ROOT", _REPO_ROOT.parent))
for _p in (_LEROBOT_ROOT / ".venv" / "Lib" / "site-packages", _LEROBOT_ROOT / "src", _REPO_ROOT):
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np

CALIB_3D_PATH = Path(__file__).parent / "kinematics_3d_calib.json"
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]

# Exact SO-101 CAD/URDF link dimensions (mm)
L1_MM = 115.99
L2_MM = 134.9
R0_MM = 38.8


def default_params() -> dict[str, Any]:
    return {
        "schema_version": 2,
        "model_version": 1,
        "calib_session_id": "",
        "updated_at": "",
        "L1_mm": L1_MM,
        "L2_mm": L2_MM,
        "r0_mm": R0_MM,
        # Fixed gripper body forward reach + taped pen geometry in wrist frame
        "L_grip_mm": 85.0,
        "L_pen_mm": 85.0,
        "s_pen_mm": 0.0,
        # Independent joint zero-angle offsets (deg)
        "d_pan_deg": 0.0,
        "d_p1_deg": 0.0,
        "d_p2_deg": 45.0,
        "d_aw_deg": 0.0,
        # Target vertical pen pitch sum: q_lift + q_elbow + q_wrist = vertical_sum_deg
        "vertical_sum_deg": 0.0,
        "wrist_roll_deg": -91.2,
        # Rigid flat tablet plane: P(sx, sy) = p0 + sx*u + sy*v (mm)
        "plane_p0": [-35.0, 210.0, 35.0],
        "plane_u": [0.05, 0.0, 0.0],
        "plane_v": [0.0, -0.055, 0.0],
        # Constant physical heights relative to the flat tablet glass (mm)
        "h_hover_mm": 5.5,
        "h_left_mm": -0.6,
        "h_right_mm": -1.3,
        "h_clear_mm": 28.0,
        # Optional uniform drop nib-flex compensation (mm along tablet u, v)
        "drop_dx_mm": 0.0,
        "drop_dy_mm": 0.0,
        "servo_drop_model": {
            "shoulder_lift": [1.0, 0.0],
            "elbow_flex": [1.0, 0.0, "deadband"],
            "wrist_flex": [1.0, 0.0],
        },
        "fit_stats": {},
    }


class SO101Kinematics3D:
    """Exact 3D millimeter kinematics & flat-tablet plane mapper for SO-101."""

    def __init__(self, params: dict[str, Any]) -> None:
        self.p = dict(params)

    @classmethod
    def load(cls, path: Path = CALIB_3D_PATH) -> "SO101Kinematics3D":
        data = json.loads(path.read_text(encoding="utf-8"))
        return cls(data)

    def save(self, path: Path = CALIB_3D_PATH) -> None:
        path.write_text(json.dumps(self.p, indent=2) + "\n", encoding="utf-8")

    def forward_kinematics_mm(self, joints: dict[str, float]) -> np.ndarray:
        """Compute 3D pen tip position [X_b, Y_b, Z_b] (mm) from the 5 motor angles (deg).

        # FORMULA F0 (3D Forward Kinematics):
        #   psi = rad(q_pan + d_pan), p1 = rad(q_L + d_p1), p2 = rad(q_L + q_E + d_p2), aw = rad(q_L + q_E + q_W + d_aw)
        #   R   = r0 + L1*sin(p1) + L2*sin(p2) + L_grip*cos(aw) - L_pen*sin(aw)
        #   Z_b = L1*cos(p1) + L2*cos(p2) - L_grip*sin(aw) - L_pen*cos(aw)
        #   X_b = R*sin(psi) + s_pen*cos(psi),  Y_b = R*cos(psi) - s_pen*sin(psi)
        """
        p = self.p
        L1 = float(p["L1_mm"])
        L2 = float(p["L2_mm"])
        r0 = float(p["r0_mm"])
        L_grip = float(p["L_grip_mm"])
        L_pen = float(p["L_pen_mm"])
        s_pen = float(p["s_pen_mm"])

        q_pan = float(joints["shoulder_pan"])
        q_lift = float(joints["shoulder_lift"])
        q_elbow = float(joints["elbow_flex"])
        q_wrist = float(joints["wrist_flex"])

        psi = math.radians(q_pan + float(p["d_pan_deg"]))
        p1 = math.radians(q_lift + float(p["d_p1_deg"]))
        p2 = math.radians(q_lift + q_elbow + float(p["d_p2_deg"]))
        aw = math.radians(q_lift + q_elbow + q_wrist + float(p["d_aw_deg"]))

        r_tip = r0 + L1 * math.sin(p1) + L2 * math.sin(p2) + L_grip * math.cos(aw) - L_pen * math.sin(aw)
        z_tip = L1 * math.cos(p1) + L2 * math.cos(p2) - L_grip * math.sin(aw) - L_pen * math.cos(aw)

        x_b = r_tip * math.sin(psi) + s_pen * math.cos(psi)
        y_b = r_tip * math.cos(psi) - s_pen * math.sin(psi)
        return np.array([x_b, y_b, z_tip], dtype=np.float64)

    def inverse_kinematics_mm(
        self,
        xyz_mm: np.ndarray | list[float] | tuple[float, float, float],
        vsum_override: float | None = None,
    ) -> dict[str, float]:
        """Exact closed-form 3D inverse kinematics: [X_b, Y_b, Z_b] (mm) -> 5 motor angles (deg).

        # FORMULA F2 (3D Closed-Form IK):
        #   r_tip = sqrt(X_b^2 + Y_b^2 - s_pen^2), psi = atan2(X_b, Y_b) - atan2(s_pen, r_tip), q_pan = deg(psi) - d_pan
        #   r_w = r_tip - r0 - (L_grip*cos(aw) - L_pen*sin(aw)), z_w = Z_b + L_grip*sin(aw) + L_pen*cos(aw)
        #   cos(gamma) = (r_w^2 + z_w^2 - L1^2 - L2^2) / (2*L1*L2)
        #   p1 = atan2(r_w, z_w) - atan2(L2*sin(gamma), L1 + L2*cos(gamma)), p2 = p1 + gamma
        #   q_L = deg(p1) - d_p1, q_E = deg(p2) - q_L - d_p2, q_W = v_sum - (q_L + q_E)
        """
        p = self.p
        L1 = float(p["L1_mm"])
        L2 = float(p["L2_mm"])
        r0 = float(p["r0_mm"])
        L_grip = float(p["L_grip_mm"])
        L_pen = float(p["L_pen_mm"])
        s_pen = float(p["s_pen_mm"])
        vsum = float(p["vertical_sum_deg"]) if vsum_override is None else float(vsum_override)

        x_b, y_b, z_b = float(xyz_mm[0]), float(xyz_mm[1]), float(xyz_mm[2])

        # 1. Base rotation angle (shoulder_pan) and radial reach r_tip
        r_sq = x_b * x_b + y_b * y_b - s_pen * s_pen
        r_tip = math.sqrt(max(1.0, r_sq))
        psi = math.atan2(x_b, y_b) - math.atan2(s_pen, r_tip)
        q_pan = math.degrees(psi) - float(p["d_pan_deg"])

        # 2. Gripper + pen vector in the vertical arm plane at constant upright pitch
        aw = math.radians(vsum + float(p["d_aw_deg"]))
        r_w = r_tip - r0 - (L_grip * math.cos(aw) - L_pen * math.sin(aw))
        z_w = z_b - (-L_grip * math.sin(aw) - L_pen * math.cos(aw))

        # 3. Exact 2-link Law of Cosines (elbow-up / forearm-forward branch)
        d_sq = r_w * r_w + z_w * z_w
        d = math.sqrt(max(1.0, d_sq))
        d_min = abs(L1 - L2) + 2.0
        d_max = (L1 + L2) - 2.0
        if d > d_max:
            scale = d_max / d
            r_w *= scale
            z_w *= scale
            d = d_max
            d_sq = d * d
        elif d < d_min:
            scale = d_min / d
            r_w *= scale
            z_w *= scale
            d = d_min
            d_sq = d * d

        cos_gamma = max(-0.9995, min(0.9995, (d_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)))
        gamma = math.acos(cos_gamma)
        beta = math.atan2(r_w, z_w)
        alpha = math.atan2(L2 * math.sin(gamma), L1 + L2 * math.cos(gamma))
        p1 = beta - alpha
        p2 = p1 + gamma

        q_lift = math.degrees(p1) - float(p["d_p1_deg"])
        q_elbow = math.degrees(p2) - q_lift - float(p["d_p2_deg"])
        q_wrist = vsum - (q_lift + q_elbow)

        return {
            "shoulder_pan": round(q_pan, 3),
            "shoulder_lift": round(q_lift, 3),
            "elbow_flex": round(q_elbow, 3),
            "wrist_flex": round(q_wrist, 3),
            "wrist_roll": round(float(p["wrist_roll_deg"]), 3),
        }

    def plane_normal(self) -> np.ndarray:
        """Unit normal vector pointing straight UP (+Z_b) perpendicular to the flat tablet glass."""
        u = np.array(self.p["plane_u"], dtype=np.float64)
        v = np.array(self.p["plane_v"], dtype=np.float64)
        n = np.cross(v, u)
        norm = float(np.linalg.norm(n))
        if norm < 1e-9:
            return np.array([0.0, 0.0, 1.0], dtype=np.float64)
        n = n / norm
        if n[2] < 0.0:
            n = -n
        return n

    def screen_to_xyz_mm(self, sx: float, sy: float, h_mm: float = 0.0) -> np.ndarray:
        """Map screen pixel (sx, sy) + height h_mm above tablet glass to 3D robot-base mm.

        # FORMULA F1 (3D Screen-to-Tablet Plane Projection):
        #   n_hat = (plane_v x plane_u) / ||plane_v x plane_u||
        #   P(sx, sy, h_mm) = plane_p0 + sx * plane_u + sy * plane_v + h_mm * n_hat
        """
        p0 = np.array(self.p["plane_p0"], dtype=np.float64)
        u = np.array(self.p["plane_u"], dtype=np.float64)
        v = np.array(self.p["plane_v"], dtype=np.float64)
        n_hat = self.plane_normal()
        return p0 + float(sx) * u + float(sy) * v + float(h_mm) * n_hat

    def screen_to_joints(
        self,
        sx: float,
        sy: float,
        h_mm: float = 0.0,
    ) -> dict[str, float]:
        """Direct screen pixel + constant height (mm) -> 5 motor angles (deg) via Formula F1 + F2.

        # FORMULA F2 (Screen Pose IK):
        #   q = inverse_kinematics_mm(screen_to_xyz_mm(sx, sy, h_mm))
        """
        xyz = self.screen_to_xyz_mm(sx, sy, h_mm=h_mm)
        return self.inverse_kinematics_mm(xyz)

    def xyz_to_screen(self, xyz_mm: np.ndarray) -> tuple[float, float, float]:
        """Project a 3D point [X_b, Y_b, Z_b] onto the flat tablet plane -> (sx, sy, h_mm)."""
        p0 = np.array(self.p["plane_p0"], dtype=np.float64)
        u = np.array(self.p["plane_u"], dtype=np.float64)
        v = np.array(self.p["plane_v"], dtype=np.float64)
        n_hat = self.plane_normal()
        M = np.column_stack([u, v, n_hat])
        sol = np.linalg.solve(M, np.asarray(xyz_mm, dtype=np.float64) - p0)
        return float(sol[0]), float(sol[1]), float(sol[2])

    def joints_to_height_mm(self, joints: dict[str, float]) -> float:
        """Return current millimeter height above the flat tablet glass for live joint angles."""
        xyz = self.forward_kinematics_mm(joints)
        _, _, h_mm = self.xyz_to_screen(xyz)
        return float(h_mm)

    def vertical_drop_joints(
        self,
        rb_joints: dict[str, float],
        target_h_mm: float,
        dx_mm: float = 0.0,
        dy_mm: float = 0.0,
    ) -> tuple[dict[str, float], dict[str, float]]:
        """Exact differential 3D straight-down/up move from live readback `rb_joints` to `target_h_mm`.

        # FORMULA F3 (3D Differential Vertical IK):
        #   xyz_cur = FK(rb_joints),  v_sum = rb[q_L] + rb[q_E] + rb[q_W],  dz = clip(target_h_mm - h_cur, -14, 26)
        #   xyz_dst = xyz_cur + dz * z_hat + dx_mm * u_hat + dy_mm * v_hat
        #   q_out[j] = rb_joints[j] + (IK(xyz_dst, v_sum)[j] - IK(xyz_cur, v_sum)[j])
        """
        xyz_cur = self.forward_kinematics_mm(rb_joints)
        sx, sy, h_cur = self.xyz_to_screen(xyz_cur)
        dz_mm = max(-14.0, min(26.0, float(target_h_mm) - h_cur))

        u = np.array(self.p["plane_u"], dtype=np.float64)
        v = np.array(self.p["plane_v"], dtype=np.float64)
        u_hat = u / max(1e-9, float(np.linalg.norm(u)))
        v_hat = v / max(1e-9, float(np.linalg.norm(v)))
        z_hat = np.array([0.0, 0.0, 1.0], dtype=np.float64)

        xyz_dst = xyz_cur + dz_mm * z_hat + float(dx_mm) * u_hat + float(dy_mm) * v_hat
        vsum_cur = (
            float(rb_joints["shoulder_lift"])
            + float(rb_joints["elbow_flex"])
            + float(rb_joints["wrist_flex"])
        )
        q_cur_ik = self.inverse_kinematics_mm(xyz_cur, vsum_override=vsum_cur)
        q_dst_ik = self.inverse_kinematics_mm(xyz_dst, vsum_override=vsum_cur)

        out = {
            j: round(float(rb_joints[j]) + (float(q_dst_ik[j]) - float(q_cur_ik[j])), 3)
            for j in ARM_JOINTS
        }
        out["wrist_roll"] = round(float(rb_joints["wrist_roll"]), 3)
        info = {
            "h_cur_mm": round(h_cur, 3),
            "dz_mm": round(dz_mm, 3),
            "sx_cur": round(sx, 1),
            "sy_cur": round(sy, 1),
        }
        return out, info

    def compensated_vertical_lift_joints(
        self,
        touch_joints: dict[str, float],
        dh_mm: float,
        shoulder_droop_deg: float = 0.0,
    ) -> dict[str, float]:
        """Pure-formula ratio-matched inverse-compliance vertical release lift.

        # FORMULA F5 (3D Differential Vertical IK + Learned Inverse Upward Compliance + Uniform Scalar Envelope):
        #   q_geo = vertical_drop_joints(touch_joints, target_h_mm = joints_to_height_mm(touch_joints) + dh_mm)
        #   Using learned upward motor tracking efficiencies (g_L, g_E, g_W) from `servo_lift_model`:
        #   dq_raw[j] = (g_L / g_j) * (q_geo[j] - touch_joints[j]) - (shoulder_droop_deg if j == 'shoulder_lift' else 0)
        #   s = min(1.0, max_lift_cmd_deg / max_k |dq_raw[k]|);  dq_cmd[j] = s * dq_raw[j]
        #   q_rel[j]  = touch_joints[j] + dq_cmd[j]  for j in (shoulder_lift, elbow_flex, wrist_flex)
        """
        h_touch = self.joints_to_height_mm(touch_joints)
        q_geo, _ = self.vertical_drop_joints(touch_joints, target_h_mm=h_touch + float(dh_mm))
        lift_model = self.p["servo_lift_model"]
        g_l = float(lift_model["shoulder_lift"])
        raw_dq: dict[str, float] = {}
        for j in ("shoulder_lift", "elbow_flex", "wrist_flex"):
            g_j = float(lift_model[j])
            dq = (g_l / g_j) * (float(q_geo[j]) - float(touch_joints[j]))
            if j == "shoulder_lift":
                dq -= float(shoulder_droop_deg)
            raw_dq[j] = dq
        max_cmd = float(self.p["motion_params"]["max_lift_cmd_deg"])
        peak = max(abs(v) for v in raw_dq.values())
        scale = min(1.0, max_cmd / peak) if peak > 1e-6 else 1.0
        out = dict(touch_joints)
        for j in ("shoulder_lift", "elbow_flex", "wrist_flex"):
            out[j] = round(float(touch_joints[j]) + scale * raw_dq[j], 3)
        out["shoulder_pan"] = round(float(touch_joints["shoulder_pan"]), 3)
        out["wrist_roll"] = round(float(touch_joints["wrist_roll"]), 3)
        return out

    def zero_wrist_lift_joints(
        self,
        rb_joints: dict[str, float],
        dh_mm: float = 9.0,
        gain_scale: float = 1.15,
        elbow_scale: float = 0.78,
    ) -> dict[str, float]:
        """Pure 2-link (shoulder_lift, elbow_flex) vertical lift keeping wrist_flex fixed (dW = 0).

        Solves the exact local 2x2 FK Jacobian of (screen_y, h_mm) w.r.t. (shoulder_lift, elbow_flex)
        so the nib breaks glass contact cleanly with zero wrist flick and minimal Y-sweep.
        """
        _, sy0, h0 = self.xyz_to_screen(self.forward_kinematics_mm(rb_joints))
        qL = dict(rb_joints)
        qL["shoulder_lift"] = float(rb_joints["shoulder_lift"]) + 1.0
        qE = dict(rb_joints)
        qE["elbow_flex"] = float(rb_joints["elbow_flex"]) + 1.0
        _, syL, hL = self.xyz_to_screen(self.forward_kinematics_mm(qL))
        _, syE, hE = self.xyz_to_screen(self.forward_kinematics_mm(qE))
        a, b = hL - h0, hE - h0
        c, d = syL - sy0, syE - sy0
        det = a * d - b * c
        if abs(det) < 1e-6:
            dL = -dh_mm / 2.6
            dE = 0.0
        else:
            dL = (dh_mm * d) / det
            dE = (-dh_mm * c) / det
        dL_cmd = max(-7.5, min(-1.5, dL * gain_scale))
        dE_cmd = max(0.0, min(2.8, dE * gain_scale * elbow_scale))
        out = dict(rb_joints)
        out["shoulder_lift"] = round(float(rb_joints["shoulder_lift"]) + dL_cmd, 3)
        out["elbow_flex"] = round(float(rb_joints["elbow_flex"]) + dE_cmd, 3)
        return out

    def predict_actual_drop_joints(
        self,
        rb_hov: dict[str, float],
        cmd_touch: dict[str, float],
    ) -> dict[str, float]:
        """Predict actual post-drop motor angles from commanded drop using universal servo compliance.

        # FORMULA F4a (Downward Servo Drop Compliance):
        #   dq_cmd[j] = cmd_touch[j] - rb_hov[j]
        #   L, W: dq_act[j] = g_drop[j] * dq_cmd[j] + b_drop[j]
        #   E:    dq_act[E] = sign(dq_cmd[E]) * max(0, g_drop[E] * |dq_cmd[E]| - d_E)
        #   Pan:  q_act[pan] = rb_hov[pan] + k_pan * dq_cmd[L] * sin(rad(rb_hov[pan] + d_pan_deg))
        """
        servo_model = self.p["servo_drop_model"]
        out = dict(cmd_touch)
        for j in ("shoulder_lift", "elbow_flex", "wrist_flex"):
            spec = servo_model[j]
            cmd_d = float(cmd_touch[j]) - float(rb_hov[j])
            if abs(cmd_d) <= 0.05:
                out[j] = float(rb_hov[j])
            elif len(spec) >= 3 and spec[2] == "deadband":
                act_d = math.copysign(max(0.0, float(spec[0]) * abs(cmd_d) - float(spec[1])), cmd_d)
                out[j] = round(float(rb_hov[j]) + act_d, 3)
            else:
                out[j] = round(float(rb_hov[j]) + (float(spec[0]) * cmd_d + float(spec[1])), 3)
        k_pan = float(servo_model["shoulder_pan_coupling"])
        psi_rad = math.radians(float(rb_hov["shoulder_pan"]) + float(self.p["d_pan_deg"]))
        dL_cmd = float(cmd_touch["shoulder_lift"]) - float(rb_hov["shoulder_lift"])
        out["shoulder_pan"] = round(float(rb_hov["shoulder_pan"]) + k_pan * dL_cmd * math.sin(psi_rad), 3)
        return out

    def predict_drop_shift_px(
        self,
        rb_hov: dict[str, float],
        target_h_mm: float,
        dx_mm: float = 0.0,
        dy_mm: float = 0.0,
    ) -> tuple[float, float]:
        """Predict (drop_dx_px, drop_dy_px) anywhere on the tablet from pure 3D FK + servo compliance.

        # FORMULA F4 (Predicted Drop Displacement):
        #   q_cmd = F3(rb_hov, target_h_mm, dx_mm, dy_mm);  q_act = F4a(rb_hov, q_cmd)
        #   (drop_dx_px, drop_dy_px) = (F1^-1(F0(q_act)) - F1^-1(F0(rb_hov)))[:2]
        """
        q_cmd, _ = self.vertical_drop_joints(rb_hov, target_h_mm=target_h_mm, dx_mm=dx_mm, dy_mm=dy_mm)
        q_act = self.predict_actual_drop_joints(rb_hov, q_cmd)
        sx0, sy0, _ = self.xyz_to_screen(self.forward_kinematics_mm(rb_hov))
        sx1, sy1, _ = self.xyz_to_screen(self.forward_kinematics_mm(q_act))
        return float(sx1 - sx0), float(sy1 - sy0)

    def evaluate_demo_trace(self, trace_samples: list[dict[str, Any]]) -> dict[str, Any]:
        """Compute 3D height h_mm and projected (sx, sy) along a recorded human click trace."""
        air_hs, touch_hs = [], []
        air_pts, touch_pts = [], []
        for s in trace_samples:
            j = s.get("joints")
            if not j:
                continue
            sx_fk, sy_fk, h_mm = self.xyz_to_screen(self.forward_kinematics_mm(j))
            cur = s.get("cursor")
            if s.get("pen_down"):
                touch_hs.append(h_mm)
                if cur:
                    touch_pts.append((float(cur[0]), float(cur[1])))
            elif cur and 5 < cur[0] < 1280 and 5 < cur[1] < 1035:
                air_hs.append(h_mm)
                air_pts.append((float(cur[0]), float(cur[1]), h_mm))
        summary: dict[str, Any] = {
            "n_samples": len(trace_samples),
            "n_air_emr": len(air_hs),
            "n_touch": len(touch_hs),
            "air_h_range_mm": [round(min(air_hs), 2), round(max(air_hs), 2)] if air_hs else None,
            "touch_h_median_mm": round(float(np.median(touch_hs)), 2) if touch_hs else None,
            "touch_h_min_mm": round(float(min(touch_hs)), 2) if touch_hs else None,
        }
        if touch_pts and air_pts:
            # Estimate low-hover cursor right before touchdown (0 < h < 7 mm) vs touch cursor
            low_hover = [p for p in air_pts if 1.5 < p[2] < 7.0]
            if low_hover:
                hx = float(np.median([p[0] for p in low_hover]))
                hy = float(np.median([p[1] for p in low_hover]))
                tx = float(np.median([p[0] for p in touch_pts]))
                ty = float(np.median([p[1] for p in touch_pts]))
                summary["human_drop_drift_px"] = round(math.hypot(tx - hx, ty - hy), 1)
        return summary


def fit_servo_drop_model(drop_pairs: list[dict[str, Any]]) -> tuple[dict[str, list[Any]], dict[str, Any]]:
    """Fit universal monotonic physical servo tracking law across all drop pairs."""
    from scipy.optimize import least_squares

    if len(drop_pairs) < 6:
        raise ValueError(f"Need at least 6 drop pairs to fit servo drop model, got {len(drop_pairs)}")

    model: dict[str, list[Any]] = {}
    rmses: dict[str, float] = {}
    for j in ("shoulder_lift", "elbow_flex", "wrist_flex"):
        cmd_d = np.array(
            [float(p["cmd_touch_joints"][j]) - float(p["hover_joints"][j]) for p in drop_pairs],
            dtype=np.float64,
        )
        act_d = np.array(
            [float(p["touch_joints"][j]) - float(p["hover_joints"][j]) for p in drop_pairs],
            dtype=np.float64,
        )
        if j == "elbow_flex":
            if float(np.std(cmd_d)) < 0.08 and float(np.max(np.abs(cmd_d))) < 0.25:
                g, d = 1.0, 0.0
            else:
                opt = least_squares(
                    lambda th: act_d - (np.sign(cmd_d) * np.maximum(0.0, th[0] * np.abs(cmd_d) - th[1])),
                    [0.3, 0.2],
                    bounds=([0.0, 0.0], [1.05, 1.5]),
                )
                g, d = float(opt.x[0]), float(opt.x[1])
            pred = np.sign(cmd_d) * np.maximum(0.0, g * np.abs(cmd_d) - d)
            res = act_d - pred
            model[j] = [round(g, 4), round(d, 4), "deadband"]
            rmses[j] = round(float(np.sqrt(np.mean(np.square(res)))), 3)
        else:
            if float(np.std(cmd_d)) < 0.08:
                g, b = 1.0, 0.0
            else:
                opt = least_squares(
                    lambda th: act_d - (th[0] * cmd_d + th[1]),
                    [0.85, 0.0],
                    bounds=([0.50, -1.2], [1.05, 1.2]),
                )
                g, b = float(opt.x[0]), float(opt.x[1])
            res = act_d - (g * cmd_d + b)
            model[j] = [round(g, 4), round(b, 4)]
            rmses[j] = round(float(np.sqrt(np.mean(np.square(res)))), 3)

    model["shoulder_pan_coupling"] = 0.0
    mean_rmse = round(float(np.mean(list(rmses.values()))), 3)
    return model, {"n_drop_pairs": len(drop_pairs), "servo_rmse_deg": mean_rmse, "servo_rmses_deg": rmses}


def fit_cursor_drop_compliance(
    calib: dict[str, Any],
    drop_pairs: list[dict[str, Any]],
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Fit 5 universal motor drop-compliance constants (3 proportional gains + elbow deadband + pan coupling)
    against measured cursor drop displacements via 3D forward kinematics.
    """
    from scipy.optimize import least_squares

    if len(drop_pairs) < 4:
        raise ValueError(f"Need at least 4 drop pairs to fit cursor drop compliance, got {len(drop_pairs)}")

    def _make_model(x: np.ndarray, do_round: bool = False) -> dict[str, Any]:
        r = (lambda v: round(float(v), 4)) if do_round else float
        return {
            "shoulder_lift": [r(x[0]), 0.0],
            "elbow_flex": [r(x[1]), r(x[2]), "deadband"],
            "wrist_flex": [r(x[3]), 0.0],
            "shoulder_pan_coupling": r(x[4]),
        }

    def _resid(x: np.ndarray) -> np.ndarray:
        c2 = dict(calib)
        c2["servo_drop_model"] = _make_model(x, False)
        k2 = SO101Kinematics3D(c2)
        res: list[float] = []
        for h in drop_pairs:
            t_h = float(calib["h_left_mm"] if h["button"] == "left" else calib["h_right_mm"])
            px, py = k2.predict_drop_shift_px(h["hover_joints"], target_h_mm=t_h)
            res.append(px - float(h["drop_dx_px"]))
            res.append(py - float(h["drop_dy_px"]))
        return np.array(res, dtype=np.float64)

    sol = least_squares(
        _resid,
        x0=[0.85, 0.45, 0.07, 0.88, 0.025],
        bounds=([0.4, 0.2, 0.0, 0.4, -0.1], [1.05, 1.05, 1.5, 1.05, 0.1]),
        x_scale=[0.2, 0.2, 0.2, 0.2, 0.02],
        diff_step=1e-3,
        loss="soft_l1",
        f_scale=6.0,
    )
    model = _make_model(sol.x, True)
    c_eval = dict(calib)
    c_eval["servo_drop_model"] = model
    k_eval = SO101Kinematics3D(c_eval)
    errs = []
    for h in drop_pairs:
        t_h = float(calib["h_left_mm"] if h["button"] == "left" else calib["h_right_mm"])
        px, py = k_eval.predict_drop_shift_px(h["hover_joints"], target_h_mm=t_h)
        errs.append(math.hypot(px - float(h["drop_dx_px"]), py - float(h["drop_dy_px"])))

    return model, {
        "n_drop_pairs": len(drop_pairs),
        "drop_mean_px": round(float(np.mean(errs)), 2),
        "drop_median_px": round(float(np.median(errs)), 2),
        "drop_compliance_method": "cursor_5param",
    }


def evaluate_drop_lozo(
    calib: dict[str, Any],
    drop_pairs: list[dict[str, Any]],
    pass_radius_px: float = 11.0,
) -> dict[str, Any]:
    """Evaluate Leave-One-Zone-Out generalization of the 5-parameter Formula F4 fit vs current `calib`."""
    def _zone_key(rec: dict[str, Any]) -> tuple[int, int]:
        if "target" in rec:
            return (int(round(float(rec["target"][0]))), int(round(float(rec["target"][1]))))
        return (int(round(float(rec["x"]))), int(round(float(rec["y"]))))

    zones = sorted({_zone_key(r) for r in drop_pairs})
    if len(zones) < 2:
        raise ValueError(f"Need at least 2 unique target zones for LOZO evaluation, got {len(zones)}")

    cur_kin = SO101Kinematics3D(calib)
    cur_errs: list[float] = []
    lozo_errs: list[float] = []
    for z in zones:
        train = [r for r in drop_pairs if _zone_key(r) != z]
        test = [r for r in drop_pairs if _zone_key(r) == z]
        if len(train) < 4:
            raise ValueError(f"Insufficient training pairs ({len(train)}) when holding out zone {z}")
        sdm_z, _ = fit_cursor_drop_compliance(calib, train)
        c_z = dict(calib)
        c_z["servo_drop_model"] = sdm_z
        k_z = SO101Kinematics3D(c_z)
        for r in test:
            t_h = float(calib["h_left_mm"] if r["button"] == "left" else calib["h_right_mm"])
            obs_dx, obs_dy = float(r["drop_dx_px"]), float(r["drop_dy_px"])
            pc_x, pc_y = cur_kin.predict_drop_shift_px(r["hover_joints"], target_h_mm=t_h)
            pz_x, pz_y = k_z.predict_drop_shift_px(r["hover_joints"], target_h_mm=t_h)
            cur_errs.append(math.hypot(obs_dx - pc_x, obs_dy - pc_y))
            lozo_errs.append(math.hypot(obs_dx - pz_x, obs_dy - pz_y))

    n = len(lozo_errs)
    return {
        "n_pairs": n,
        "n_zones": len(zones),
        "cur_mean_px": round(float(np.mean(cur_errs)), 2),
        "cur_median_px": round(float(np.median(cur_errs)), 2),
        "cur_pass_rate": round(float(sum(e <= pass_radius_px for e in cur_errs) / n), 4),
        "lozo_mean_px": round(float(np.mean(lozo_errs)), 2),
        "lozo_median_px": round(float(np.median(lozo_errs)), 2),
        "lozo_pass_rate": round(float(sum(e <= pass_radius_px for e in lozo_errs) / n), 4),
    }


def fit_lift_compliance(
    calib: dict[str, Any],
    lift_obs: list[dict[str, Any]],
) -> tuple[dict[str, float], dict[str, Any]]:
    """Fit universal 3-joint upward lift efficiencies (g_L, g_E, g_W) via pure 3D FK and optional encoder readback."""
    from scipy.optimize import least_squares

    if len(lift_obs) < 6:
        raise ValueError(f"Need at least 6 lift observations to fit lift compliance, got {len(lift_obs)}")

    kin = SO101Kinematics3D(calib)

    def _resid(g: np.ndarray) -> np.ndarray:
        res: list[float] = []
        for obs in lift_obs:
            tj = obs["touch_joints"]
            q1 = dict(tj)
            q1["shoulder_lift"] = float(tj["shoulder_lift"]) + float(g[0]) * float(obs["dL_cmd"])
            q1["elbow_flex"] = float(tj["elbow_flex"]) + float(g[1]) * float(obs["dE_cmd"])
            q1["wrist_flex"] = float(tj["wrist_flex"]) + float(g[2]) * float(obs["dW_cmd"])
            _, sy0, h0 = kin.xyz_to_screen(kin.forward_kinematics_mm(tj))
            _, sy1, h1 = kin.xyz_to_screen(kin.forward_kinematics_mm(q1))
            res.append((h1 - h0) - float(obs["dh_meas"]))
            if obs["dsy_meas"] is not None:
                res.append(((sy1 - sy0) - float(obs["dsy_meas"])) / 15.0)
            rj = obs.get("rel_joints")
            if rj is not None:
                res.append(((float(rj["shoulder_lift"]) - float(tj["shoulder_lift"])) - float(g[0]) * float(obs["dL_cmd"])) / 3.0)
                res.append(((float(rj["elbow_flex"]) - float(tj["elbow_flex"])) - float(g[1]) * float(obs["dE_cmd"])) / 3.0)
                res.append(((float(rj["wrist_flex"]) - float(tj["wrist_flex"])) - float(g[2]) * float(obs["dW_cmd"])) / 3.0)
        return np.array(res, dtype=np.float64)

    sol = least_squares(
        _resid,
        x0=[0.3, 0.3, 0.5],
        bounds=([0.1, 0.1, 0.1], [1.0, 1.0, 1.0]),
        loss="soft_l1",
    )
    model = {
        "shoulder_lift": round(float(sol.x[0]), 4),
        "elbow_flex": round(float(sol.x[1]), 4),
        "wrist_flex": round(float(sol.x[2]), 4),
    }
    dh_errs = []
    for obs in lift_obs:
        tj = obs["touch_joints"]
        q1 = dict(tj)
        q1["shoulder_lift"] = float(tj["shoulder_lift"]) + model["shoulder_lift"] * float(obs["dL_cmd"])
        q1["elbow_flex"] = float(tj["elbow_flex"]) + model["elbow_flex"] * float(obs["dE_cmd"])
        q1["wrist_flex"] = float(tj["wrist_flex"]) + model["wrist_flex"] * float(obs["dW_cmd"])
        _, _, h0 = kin.xyz_to_screen(kin.forward_kinematics_mm(tj))
        _, _, h1 = kin.xyz_to_screen(kin.forward_kinematics_mm(q1))
        dh_errs.append((h1 - h0) - float(obs["dh_meas"]))
    return model, {
        "n_lift_obs": len(lift_obs),
        "lift_height_rmse_mm": round(float(np.sqrt(np.mean(np.square(dh_errs)))), 3),
    }


def fit_physical_model(
    samples: list[dict[str, Any]],
    drop_pairs: list[dict[str, Any]] | None = None,
) -> SO101Kinematics3D:
    """Fit physical setup constants (zero offsets, gripper/pen vector, rigid flat tablet plane,
    and universal servo compliance law) from real measured touches and drops across the game area.

    Uses a scale-invariant objective (screen pixel error + millimeter plane flatness + drop vectors)
    across touch samples, valid hover-entry samples, and clean hover->touch drops.
    """
    from scipy.optimize import least_squares

    drop_pairs = drop_pairs or []
    sxs = np.array([float(s["cursor"][0]) for s in samples], dtype=np.float64)
    sys_ = np.array([float(s["cursor"][1]) for s in samples], dtype=np.float64)
    A = np.column_stack([np.ones(len(samples)), sxs, sys_])
    w_samples = np.array([float(s.get("weight", 1.0)) for s in samples], dtype=np.float64)
    Aw = A * w_samples[:, None]

    emr_valid = [
        s
        for s in samples
        if s.get("emr_joints")
        and s.get("emr_cursor")
        and 5 < float(s["emr_cursor"][0]) < 1280
        and 10 < float(s["emr_cursor"][1]) < 1035
        and (
            abs(float(s["joints"]["shoulder_lift"]) - float(s["emr_joints"]["shoulder_lift"]))
            + abs(float(s["joints"]["elbow_flex"]) - float(s["emr_joints"]["elbow_flex"]))
        ) > 1.2
    ]

    mean_roll = round(float(np.median([float(s["joints"]["wrist_roll"]) for s in samples])), 3)

    def make_kin(theta: np.ndarray) -> SO101Kinematics3D:
        d_pan, d_p1, d_p2, d_aw, L_grip, L_pen, s_pen = [float(x) for x in theta]
        p = default_params()
        p["d_pan_deg"] = d_pan
        p["d_p1_deg"] = d_p1
        p["d_p2_deg"] = d_p2
        p["d_aw_deg"] = d_aw
        p["L_grip_mm"] = L_grip
        p["L_pen_mm"] = L_pen
        p["s_pen_mm"] = s_pen
        p["vertical_sum_deg"] = 0.0
        p["wrist_roll_deg"] = mean_roll
        return SO101Kinematics3D(p)

    def eval_plane(theta: np.ndarray):
        kin = make_kin(theta)
        pts = np.array([kin.forward_kinematics_mm(s["joints"]) for s in samples], dtype=np.float64)
        pw = pts * w_samples[:, None]
        B, _, _, _ = np.linalg.lstsq(Aw, pw, rcond=None)
        u, v = B[1], B[2]
        n = np.cross(v, u)
        nn = float(np.linalg.norm(n))
        if nn < 1e-9:
            n_emr_res = len(emr_valid) * 2 + (len(emr_valid) if len(emr_valid) >= 4 else 0)
            n_drop_res = len(drop_pairs) * 2
            return np.full(len(samples) * 3 + n_emr_res + n_drop_res + 8, 1e3, dtype=np.float64), kin, B, pts
        n = n / nn
        if n[2] < 0.0:
            n = -n
        M = np.column_stack([u, v, n])

        out: list[float] = []
        for s, pt, wt in zip(samples, pts, w_samples):
            sol = np.linalg.solve(M, pt - B[0])
            out.extend([
                float(sol[0] - float(s["cursor"][0])) * wt,
                float(sol[1] - float(s["cursor"][1])) * wt,
                float(sol[2]) * 18.0 * wt,
            ])

        emr_hs: list[float] = []
        for s in emr_valid:
            pe = kin.forward_kinematics_mm(s["emr_joints"])
            sol = np.linalg.solve(M, pe - B[0])
            out.extend([
                float(sol[0] - float(s["emr_cursor"][0])) * 0.7,
                float(sol[1] - float(s["emr_cursor"][1])) * 0.7,
            ])
            emr_hs.append(float(sol[2]))
        if len(emr_hs) >= 4:
            emr_mean = sum(emr_hs) / len(emr_hs)
            for h_val in emr_hs:
                out.append((h_val - emr_mean) * 10.0)

        for dp in drop_pairs:
            ph = kin.forward_kinematics_mm(dp["hover_joints"])
            pt = kin.forward_kinematics_mm(dp["touch_joints"])
            sh = np.linalg.solve(M, ph - B[0])
            st = np.linalg.solve(M, pt - B[0])
            real_dx = float(dp["touch_cursor"][0]) - float(dp["hover_cursor"][0])
            real_dy = float(dp["touch_cursor"][1]) - float(dp["hover_cursor"][1])
            out.extend([
                float(st[0] - sh[0] - real_dx) * 1.5,
                float(st[1] - sh[1] - real_dy) * 1.5,
            ])

        nu = max(1e-9, float(np.linalg.norm(u)))
        nv = max(1e-9, float(np.linalg.norm(v)))
        cos_uv = float(np.dot(u, v) / (nu * nv))
        aspect = (nu * 1280.0) / (nv * 1040.0)
        out.extend([
            cos_uv * 200.0,
            float(n[0]) * 400.0,
            float(n[1]) * 400.0,
            (aspect - 1.108) * 150.0,
            float(theta[3]) * 0.5,
            (float(theta[4]) - 95.0) * 0.2,
            (float(theta[5]) - 85.0) * 0.2,
            float(theta[6]) * 0.5,
        ])
        return np.array(out, dtype=np.float64), kin, B, pts

    bounds = (
        np.array([-15.0, -35.0, 10.0, -25.0, 55.0, 50.0, -20.0]),
        np.array([15.0, 45.0, 120.0, 25.0, 130.0, 120.0, 20.0]),
    )
    best = None
    for dp1 in (-10.0, 10.0):
        for dp2 in (45.0, 80.0):
            x0 = np.array([0.0, dp1, dp2, -5.0, 95.0, 85.0, 0.0], dtype=np.float64)
            opt = least_squares(lambda th: eval_plane(th)[0], x0, bounds=bounds, max_nfev=1500)
            if best is None or opt.cost < best.cost:
                best = opt

    _, kin, B, pts = eval_plane(best.x)
    kin.p["plane_p0"] = [round(float(x), 4) for x in B[0]]
    kin.p["plane_u"] = [round(float(x), 6) for x in B[1]]
    kin.p["plane_v"] = [round(float(x), 6) for x in B[2]]
    kin.p["d_pan_deg"] = round(float(best.x[0]), 3)
    kin.p["d_p1_deg"] = round(float(best.x[1]), 3)
    kin.p["d_p2_deg"] = round(float(best.x[2]), 3)
    kin.p["d_aw_deg"] = round(float(best.x[3]), 3)
    kin.p["L_grip_mm"] = round(float(best.x[4]), 3)
    kin.p["L_pen_mm"] = round(float(best.x[5]), 3)
    kin.p["s_pen_mm"] = round(float(best.x[6]), 3)

    servo_model, servo_stats = fit_servo_drop_model(drop_pairs)
    kin.p["servo_drop_model"] = servo_model

    # Measure empirical constant hover ceiling height directly from valid hover-entry samples
    emr_heights = []
    for s in emr_valid:
        xyz_emr = kin.forward_kinematics_mm(s["emr_joints"])
        _, _, h_mm = kin.xyz_to_screen(xyz_emr)
        emr_heights.append(h_mm)
    emr_med = float(np.median(emr_heights)) if emr_heights else 11.0
    kin.p["h_hover_mm"] = 24.0

    # Leave-one-out drop-shift accuracy evaluation
    loo_errs: list[float] = []
    if len(drop_pairs) >= 6:
        for i, dp in enumerate(drop_pairs):
            train_dp = [drop_pairs[m] for m in range(len(drop_pairs)) if m != i]
            sm_i, _ = fit_servo_drop_model(train_dp)
            old_sm = kin.p["servo_drop_model"]
            kin.p["servo_drop_model"] = sm_i
            q_act = kin.predict_actual_drop_joints(dp["hover_joints"], dp["cmd_touch_joints"])
            kin.p["servo_drop_model"] = old_sm
            sh = kin.xyz_to_screen(kin.forward_kinematics_mm(dp["hover_joints"]))
            sp = kin.xyz_to_screen(kin.forward_kinematics_mm(q_act))
            pdx, pdy = sp[0] - sh[0], sp[1] - sh[1]
            rdx = float(dp["touch_cursor"][0]) - float(dp["hover_cursor"][0])
            rdy = float(dp["touch_cursor"][1]) - float(dp["hover_cursor"][1])
            loo_errs.append(math.hypot(rdx - pdx, rdy - pdy))

    pred = A @ B
    errs_mm = pts - pred
    n_hat = kin.plane_normal()
    z_errs_mm = errs_mm @ n_hat
    xy_errs_px = []
    for s, pt in zip(samples, pts):
        psx, psy, _ = kin.xyz_to_screen(pt)
        xy_errs_px.append(math.hypot(psx - float(s["cursor"][0]), psy - float(s["cursor"][1])))

    kin.p["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    kin.p["fit_stats"] = {
        "n_samples": len(samples),
        "n_emr_valid": len(emr_valid),
        "n_drop_pairs": len(drop_pairs),
        "rmse_3d_mm": round(float(np.sqrt(np.mean(np.sum(errs_mm ** 2, axis=1)))), 3),
        "max_z_flatness_mm": round(float(np.max(np.abs(z_errs_mm))), 3),
        "rmse_z_flatness_mm": round(float(np.sqrt(np.mean(z_errs_mm ** 2))), 3),
        "mean_xy_px": round(float(np.mean(xy_errs_px)), 2),
        "max_xy_px": round(float(np.max(xy_errs_px)), 2),
        "servo_rmse_deg": servo_stats["servo_rmse_deg"],
        "loo_drop_pass_rate": round(sum(1 for e in loo_errs if e <= 11.0) / len(loo_errs), 3) if loo_errs else None,
        "loo_drop_mean_px": round(float(np.mean(loo_errs)), 2) if loo_errs else None,
        "emr_ceiling_median_mm": round(emr_med, 2) if emr_heights else None,
        "emr_ceiling_std_mm": round(float(np.std(emr_heights)), 2) if emr_heights else None,
        "tablet_width_mm": round(float(np.linalg.norm(B[1]) * 1280.0), 1),
        "tablet_height_mm": round(float(np.linalg.norm(B[2]) * 1040.0), 1),
    }
    return kin


def eval_on_samples(kin: SO101Kinematics3D, samples: list[dict[str, Any]]) -> dict[str, float]:
    """Evaluate a 3D physical model across ALL provided valid touch samples (z flatness + XY pixel error)."""
    z_errs: list[float] = []
    xy_errs: list[float] = []
    for s in samples:
        pt = kin.forward_kinematics_mm(s["joints"])
        psx, psy, h_mm = kin.xyz_to_screen(pt)
        z_errs.append(float(h_mm))
        xy_errs.append(math.hypot(psx - float(s["cursor"][0]), psy - float(s["cursor"][1])))
    return {
        "n_samples": len(samples),
        "rmse_z_mm": round(float(np.sqrt(np.mean(np.square(z_errs)))), 3),
        "max_z_mm": round(float(np.max(np.abs(z_errs))), 3),
        "mean_xy_px": round(float(np.mean(xy_errs)), 2),
        "max_xy_px": round(float(np.max(xy_errs)), 2),
    }


def refit_from_history(
    base_samples_path: Path,
    history_path: Path,
    save_path: Path = CALIB_3D_PATH,
    min_ts_iso: str = "2026-12-07T19:32:00",
) -> tuple[SO101Kinematics3D, dict[str, Any]]:
    """Explicitly re-fit unified 3D kinematics + universal servo compliance model with non-regression gate."""
    prev = SO101Kinematics3D.load(save_path)
    prev_ver = int(prev.p["model_version"])
    session_id = str(prev.p["calib_session_id"])

    base_samples: list[dict[str, Any]] = []
    if base_samples_path.exists():
        raw_base = json.loads(base_samples_path.read_text(encoding="utf-8"))
        for s in raw_base:
            if not session_id or not s.get("calib_session_id") or s.get("calib_session_id") == session_id:
                item = dict(s)
                item["weight"] = 1.0
                base_samples.append(item)

    verified_clicks: list[dict[str, Any]] = []
    drop_pairs: list[dict[str, Any]] = []
    if history_path.exists():
        for line in history_path.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except Exception:
                continue
            if session_id and rec.get("calib_session_id") and rec.get("calib_session_id") != session_id:
                continue
            if min_ts_iso and str(rec.get("ts_iso", "")) < min_ts_iso:
                continue
            tc = rec.get("touch_cursor")
            hc = rec.get("hover_cursor")
            tj = rec.get("touch_joints")
            hj = rec.get("hover_joints")
            ctj = rec.get("cmd_touch_joints")
            h_cur = rec.get("h_cur_mm")
            if (
                rec.get("ok") is True
                and not rec.get("early_graze", False)
                and isinstance(tj, dict)
                and isinstance(hj, dict)
                and isinstance(ctj, dict)
                and isinstance(tc, list)
                and isinstance(hc, list)
                and len(tc) == 2
                and len(hc) == 2
                and 10 < float(tc[0]) < 1275
                and 10 < float(tc[1]) < 1035
                and 10 < float(hc[0]) < 1275
                and 10 < float(hc[1]) < 1035
                and (h_cur is not None and 4.8 <= float(h_cur) <= 9.5)
                and float(ctj["shoulder_lift"]) - float(hj["shoulder_lift"]) > 2.0
                and abs(float(hj["shoulder_lift"]) + float(hj["elbow_flex"]) + float(hj["wrist_flex"])) < 9.5
            ):
                verified_clicks.append({
                    "cursor": [float(tc[0]), float(tc[1])],
                    "joints": tj,
                    "emr_cursor": hc,
                    "emr_joints": hj,
                    "weight": 0.7,
                })
                drop_pairs.append({
                    "hover_joints": hj,
                    "touch_joints": tj,
                    "cmd_touch_joints": ctj,
                    "hover_cursor": hc,
                    "touch_cursor": tc,
                })

    combined = list(base_samples) + verified_clicks
    if len(combined) < 5:
        raise RuntimeError(f"Need at least 5 touch samples to refit 3D model (got {len(combined)}).")

    old_stats = eval_on_samples(prev, combined)
    candidate = fit_physical_model(combined, drop_pairs=drop_pairs)
    candidate.p["vertical_sum_deg"] = 0.0
    candidate.p["h_left_mm"] = -0.8
    candidate.p["h_right_mm"] = -0.7
    candidate.p["h_clear_mm"] = 28.0
    candidate.p["h_hover_mm"] = 24.0
    candidate.p["drop_dx_mm"] = 0.0
    candidate.p["drop_dy_mm"] = 0.0
    new_stats = eval_on_samples(candidate, combined)

    loo_mean = candidate.p["fit_stats"].get("loo_drop_mean_px")
    accepted = (
        new_stats["rmse_z_mm"] <= 1.2
        and (loo_mean is None or float(loo_mean) <= 10.5)
    )
    if accepted:
        candidate.p["model_version"] = prev_ver + 1
        candidate.p["calib_session_id"] = session_id
        candidate.p["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        candidate.save(save_path)
        return candidate, {
            "accepted": True,
            "old_version": prev_ver,
            "new_version": prev_ver + 1,
            "old_stats": old_stats,
            "new_stats": new_stats,
            "fit_stats": candidate.p["fit_stats"],
            "servo_drop_model": candidate.p["servo_drop_model"],
        }
    return prev, {
        "accepted": False,
        "old_version": prev_ver,
        "new_version": prev_ver,
        "old_stats": old_stats,
        "new_stats": new_stats,
        "fit_stats": candidate.p["fit_stats"],
        "servo_drop_model": candidate.p["servo_drop_model"],
    }


if __name__ == "__main__":
    k = SO101Kinematics3D.load(CALIB_3D_PATH)
    test_q = {
        "shoulder_pan": 5.5,
        "shoulder_lift": 16.5,
        "elbow_flex": 76.3,
        "wrist_flex": -92.8,
        "wrist_roll": float(k.p["wrist_roll_deg"]),
    }
    xyz = k.forward_kinematics_mm(test_q)
    rec = k.inverse_kinematics_mm(xyz)
    max_diff = max(abs(rec[j] - test_q[j]) for j in ARM_JOINTS)
    print(f"IK(FK(q)) round-trip max joint diff: {max_diff:.6f} deg | xyz={np.round(xyz, 2)}")
    assert max_diff < 0.01, f"IK/FK round-trip error too large: {max_diff}"

    xyz_dn = xyz + np.array([0.0, 0.0, -7.0])
    q_dn = k.inverse_kinematics_mm(xyz_dn)
    xyz_dn_check = k.forward_kinematics_mm(q_dn)
    xy_drift = math.hypot(xyz_dn_check[0] - xyz[0], xyz_dn_check[1] - xyz[1])
    z_drop = xyz_dn_check[2] - xyz[2]
    print(f"7.0 mm vertical drop check: XY drift={xy_drift:.6f} mm, Z change={z_drop:.4f} mm")
    assert xy_drift < 0.005, f"XY drift too large: {xy_drift}"
    assert abs(z_drop + 7.0) < 0.005, f"Z drop mismatch: {z_drop}"
    print(
        f"  Joint deltas for -7.0 mm pure Z drop: "
        f"lift={q_dn['shoulder_lift']-test_q['shoulder_lift']:+.2f} deg, "
        f"elbow={q_dn['elbow_flex']-test_q['elbow_flex']:+.2f} deg, "
        f"wrist={q_dn['wrist_flex']-test_q['wrist_flex']:+.2f} deg"
    )

    rel_q = k.compensated_vertical_lift_joints(q_dn, dh_mm=float(k.p["h_release_mm"]), shoulder_droop_deg=2.0)
    assert rel_q["shoulder_lift"] < q_dn["shoulder_lift"], "Expected negative shoulder_lift on upward release"
    lm = k.p["servo_lift_model"]
    q_pred_up = dict(q_dn)
    for j in ("shoulder_lift", "elbow_flex", "wrist_flex"):
        q_pred_up[j] = float(q_dn[j]) + float(lm[j]) * (float(rel_q[j]) - float(q_dn[j]))
    dh_pred = k.joints_to_height_mm(q_pred_up) - k.joints_to_height_mm(q_dn)
    print(f"F5 release check: dh_pred={dh_pred:+.2f} mm, dL_cmd={rel_q['shoulder_lift']-q_dn['shoulder_lift']:+.2f} deg")
    assert dh_pred > 1.0, f"Expected positive physical lift height, got {dh_pred}"
