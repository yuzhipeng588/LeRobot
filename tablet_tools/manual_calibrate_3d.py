"""Zero-Force, Hands-Free 9-Dot Manual Calibration + 12-Second Human Click Demo for SO-101.

DO NOT run while unsupervised: disables arm motor torque so the user can gently rest the
pen tip on 9 full-area targets (#9 is the tiger icon at 1052, 1003) and demonstrate one gentle
Left-Click and Right-Click at the center. Re-enables holding torque after a 3-second audible
countdown, then fits the exact 3D physical model and cross-checks it against the human demo.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
import urllib.request
from pathlib import Path

import winsound

_REPO_ROOT = Path(__file__).resolve().parents[1]
_LEROBOT_ROOT = Path(os.environ.get("LEROBOT_ROOT", _REPO_ROOT.parent))
for _p in (_REPO_ROOT, _LEROBOT_ROOT / ".venv" / "Lib" / "site-packages", _LEROBOT_ROOT / "src"):
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from tablet_tools.kinematics_3d import CALIB_3D_PATH, fit_physical_model

SERVER = "http://127.0.0.1:8766"
TG = "http://127.0.0.1:8768"
SAMPLES_PATH = Path(__file__).parent / "calib_3d_samples.json"
DEMO_PATH = Path(__file__).parent / "manual_demo_trace.json"
GAME_BG_PATH = str(Path(__file__).parent / "game_bg_tiger.png")

CALIB_POINTS = [
    (180, 140),
    (640, 140),
    (1100, 140),
    (180, 540),
    (640, 540),
    (1100, 540),
    (180, 970),
    (640, 970),
    (1052, 1003),
]


def get_json(url: str, timeout: float = 20.0) -> dict:
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def post_json(url: str, payload: dict | None = None, timeout: float = 30.0) -> dict:
    data = json.dumps(payload or {}).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def wait_pen_up(min_up_s: float = 0.40) -> None:
    up_since: float | None = None
    while True:
        st = get_json(f"{SERVER}/state")
        if not st.get("pen_down", False):
            if up_since is None:
                up_since = time.time()
            if (time.time() - up_since) >= min_up_s:
                return
        else:
            up_since = None
        time.sleep(0.05)


def run_manual_calibration(demo_seconds: float = 25.0) -> None:
    calib_session_id = time.strftime("cal_%Y%m%d_%H%M%S")
    post_json(f"{SERVER}/launch_test_ground", {})
    time.sleep(2.0)

    samples: list[dict] = []
    demo_trace: list[dict] = []
    torque_disabled = False

    try:
        # Step 1: 3-second audible + visual countdown before turning motor holding torque OFF
        post_json(
            f"{TG}/reset",
            {
                "dots": [],
                "bg_image": "",
                "banner": "HOLD THE ARM — Turning motor power OFF in 3... 2... 1...",
            },
        )
        print("[manual_cal] HOLD THE ARM — turning motor holding power OFF in 3..2..1...", flush=True)
        for freq in (523, 523, 784):
            winsound.Beep(freq, 200)
            time.sleep(0.8)

        res_t = post_json(f"{SERVER}/set_torque", {"enabled": False})
        torque_disabled = True
        print(f"[manual_cal] Arm motor torque OFF (session={calib_session_id}). Start joints={res_t.get('joints')}", flush=True)
        winsound.Beep(880, 140)

        # Step 2: 9-dot gentle touch collection across full game area
        for idx, (tx, ty) in enumerate(CALIB_POINTS, 1):
            is_tiger = (tx, ty) == (1052, 1003)
            label = "TIGER ICON" if is_tiger else f"dot {idx}/9"
            banner = f"HAND CALIBRATION [{idx}/9] ({label}): Tap gently inside bright circle ({tx},{ty}), then lift up"
            post_json(
                f"{TG}/reset",
                {
                    "dots": [{"x": tx, "y": ty, "required": "left"}],
                    "bg_image": GAME_BG_PATH if is_tiger else "",
                    "radius": 20 if is_tiger else 22,
                    "banner": banner,
                },
            )
            time.sleep(0.15)
            ev0 = len(get_json(f"{TG}/score")["recent_events"])
            emr_joints = None
            emr_cursor = None
            lost_ticks = 0

            print(f"  Waiting for [{idx}/9] at ({tx}, {ty})...", flush=True)
            while True:
                st = get_json(f"{SERVER}/state")
                sc = get_json(f"{TG}/score")
                cur = st.get("cursor")
                pen_down = bool(st.get("pen_down", False))

                if cur and not pen_down and math.hypot(cur[0] - tx, cur[1] - ty) <= 110:
                    if emr_joints is None:
                        emr_joints = st["joints"]
                        emr_cursor = list(cur)
                    lost_ticks = 0
                else:
                    lost_ticks += 1
                    if lost_ticks > 6 and not pen_down:
                        emr_joints = None
                        emr_cursor = None

                ev_list = sc.get("recent_events", [])
                if len(ev_list) > ev0:
                    last_ev = ev_list[-1]
                    ev_xy = last_ev["xy"]
                    if math.hypot(ev_xy[0] - tx, ev_xy[1] - ty) <= 140:
                        samples.append({
                            "ts_iso": time.strftime("%Y-%m-%dT%H:%M:%S"),
                            "calib_session_id": calib_session_id,
                            "grid_target": [tx, ty],
                            "cursor": list(ev_xy),
                            "joints": st["joints"],
                            "emr_cursor": emr_cursor,
                            "emr_joints": emr_joints,
                        })
                        print(
                            f"  [{idx}/9] RECORDED touch@{ev_xy} "
                            f"(dist={math.hypot(ev_xy[0]-tx, ev_xy[1]-ty):.1f}px) | lift={st['joints']['shoulder_lift']:.2f}",
                            flush=True,
                        )
                        winsound.Beep(880, 90)
                        wait_pen_up(0.40)
                        break
                    ev0 = len(ev_list)
                time.sleep(0.05)

        # Step 3: 25-second practice & gentle human click demonstration at center
        post_json(
            f"{TG}/reset",
            {
                "dots": [{"x": 640, "y": 540, "required": "left"}],
                "bg_image": "",
                "radius": 22,
                "banner": f"PRACTICE & DEMO ({int(demo_seconds)}s): Feel cursor 2-3x, then 1 gentle Left-Click & 1 Right-Click hold",
            },
        )
        time.sleep(0.15)
        winsound.Beep(784, 120)
        print(f"\n[manual_cal] Recording {demo_seconds:.0f}s human click demonstration...", flush=True)
        t_demo0 = time.time()
        while (time.time() - t_demo0) < demo_seconds:
            st = get_json(f"{SERVER}/state")
            demo_trace.append({
                "t": round(time.time() - t_demo0, 3),
                "joints": st["joints"],
                "cursor": st.get("cursor"),
                "pen_down": bool(st.get("pen_down", False)),
            })
            time.sleep(0.05)

        demo_score = get_json(f"{TG}/score")
        DEMO_PATH.write_text(
            json.dumps({"samples": demo_trace, "events": demo_score.get("recent_events", [])}, indent=2) + "\n",
            encoding="utf-8",
        )
        winsound.Beep(1046, 110)
        winsound.Beep(1318, 150)

        # Step 4: Audible 3-second countdown before locking holding torque back on
        post_json(
            f"{TG}/reset",
            {
                "dots": [],
                "bg_image": GAME_BG_PATH,
                "banner": "HOLD ARM STILL — Locking motors back ON in 3... 2... 1...",
            },
        )
        print("[manual_cal] HOLD ARM STILL — re-enabling motor hold in 3..2..1...")
        for freq in (660, 660, 990):
            winsound.Beep(freq, 200)
            time.sleep(0.8)

        post_json(f"{SERVER}/set_torque", {"enabled": True})
        torque_disabled = False
        print("[manual_cal] Motor holding torque RE-ENABLED (gripper stays OFF).")
    finally:
        if torque_disabled:
            try:
                post_json(f"{SERVER}/set_torque", {"enabled": True})
            except Exception:
                pass
        try:
            post_json(f"{TG}/close")
        except Exception:
            pass

    SAMPLES_PATH.write_text(json.dumps(samples, indent=2) + "\n", encoding="utf-8")
    fit_and_report(samples, demo_trace, calib_session_id=calib_session_id)


def fit_and_report(samples: list[dict], demo_trace: list[dict] | None = None, calib_session_id: str = "") -> None:
    kin = fit_physical_model(samples)
    kin.p["model_version"] = 1
    kin.p["calib_session_id"] = calib_session_id or (samples[0].get("calib_session_id", "") if samples else "")
    kin.p["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    kin.p["h_left_mm"] = -0.5
    kin.p["h_right_mm"] = -1.1
    kin.save(CALIB_3D_PATH)
    print(f"\nSaved {len(samples)} manual samples -> {SAMPLES_PATH}")
    print(f"Saved fitted 3D model -> {CALIB_3D_PATH}")
    print(json.dumps({k: v for k, v in kin.p.items() if k != "schema_version"}, indent=2))
    if demo_trace:
        demo_summary = kin.evaluate_demo_trace(demo_trace)
        print("\n=== HUMAN DEMO TRACE CHECK ===")
        print(json.dumps(demo_summary, indent=2))


if __name__ == "__main__":
    if "--fit-only" in sys.argv:
        s_data = json.loads(SAMPLES_PATH.read_text(encoding="utf-8"))
        d_data = json.loads(DEMO_PATH.read_text(encoding="utf-8")).get("samples") if DEMO_PATH.exists() else None
        fit_and_report(s_data, d_data)
    else:
        run_manual_calibration()
