"""Autonomous 9-Zone Warm-Up Check & Cross-Validated Compliance Recalibrator for SO-101.

Runs a standardized 3x3 full-screen Test Ground check (4 corners, 4 mid-edges, center;
no retries) via `POST /click`, evaluates registered pointer accuracy, drag rate, and button
events, and—when drift appears—re-calculates ONLY the learned compliance weights in
`kinematics_3d_calib.json`:
  - `servo_drop_model` (5 universal Formula F4 downward compliance constants)
  - `servo_lift_model` (3 universal Formula F5 upward motor tracking ratios)

Zero heuristics, zero hardcoded joint angles, zero per-dot overrides. Updates are accepted
ONLY when Leave-One-Zone-Out (LOZO) cross-validation improves or a drag-related lift refit
succeeds, with automatic backup to `kinematics_3d_calib.backup.json`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import statistics
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

_REPO_ROOT = Path(__file__).resolve().parents[1]
_LEROBOT_ROOT = Path(os.environ.get("LEROBOT_ROOT", _REPO_ROOT.parent))
for _p in (_REPO_ROOT, _LEROBOT_ROOT / ".venv" / "Lib" / "site-packages", _LEROBOT_ROOT / "src"):
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np

from tablet_tools.kinematics_3d import (
    CALIB_3D_PATH,
    SO101Kinematics3D,
    evaluate_drop_lozo,
    fit_cursor_drop_compliance,
    fit_lift_compliance,
)

SERVER_URL = "http://127.0.0.1:8766"
TG_URL = "http://127.0.0.1:8768"
EXPECTED_RECT = [0, 0, 1285, 1040]
PASS_RADIUS_PX = 11.0
DOT_RADIUS_PX = 10

SCREEN1_DOTS = [
    {"id": 1, "zone": "Top-Left", "x": 180, "y": 220, "required": "left"},
    {"id": 2, "zone": "Top-Center", "x": 640, "y": 240, "required": "right"},
    {"id": 3, "zone": "Top-Right", "x": 1060, "y": 250, "required": "left"},
    {"id": 4, "zone": "Mid-Left", "x": 170, "y": 540, "required": "right"},
    {"id": 5, "zone": "Center", "x": 640, "y": 540, "required": "left"},
]

SCREEN2_DOTS = [
    {"id": 6, "zone": "Mid-Right", "x": 1080, "y": 560, "required": "right"},
    {"id": 7, "zone": "Bottom-Left", "x": 160, "y": 930, "required": "left"},
    {"id": 8, "zone": "Bottom-Center", "x": 640, "y": 920, "required": "right"},
    {"id": 9, "zone": "Bottom-Right", "x": 1060, "y": 950, "required": "left"},
]


def _get_json(url: str, timeout: float = 10.0) -> dict[str, Any]:
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _post_json(url: str, payload: dict[str, Any] | None = None, timeout: float = 30.0) -> dict[str, Any]:
    data = json.dumps(payload or {}).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=data,
        method="POST",
        headers={"Content-Type": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _ensure_test_ground() -> dict[str, Any]:
    try:
        st = _get_json(f"{TG_URL}/score", timeout=2.0)
        if st.get("window_rect") == EXPECTED_RECT:
            return st
    except Exception:
        pass
    _post_json(f"{SERVER_URL}/launch_test_ground", {}, timeout=10.0)
    for _ in range(25):
        time.sleep(0.3)
        try:
            st = _get_json(f"{TG_URL}/score", timeout=2.0)
            if st.get("window_rect") == EXPECTED_RECT:
                return st
        except Exception:
            continue
    raise RuntimeError(f"Test Ground did not come up with expected window_rect={EXPECTED_RECT}")


def _run_screen(dots: list[dict[str, Any]]) -> dict[str, Any]:
    tg_dots = [{"x": d["x"], "y": d["y"], "required": d["required"]} for d in dots]
    _post_json(
        f"{TG_URL}/reset",
        {"dots": tg_dots, "radius": DOT_RADIUS_PX, "banner": "SO-101 Pure-Formula Warm-Up Grid"},
        timeout=5.0,
    )
    time.sleep(0.4)
    results: list[dict[str, Any]] = []
    for d in dots:
        # Strict cold one-try click: only (x, y, button)
        cr = _post_json(
            f"{SERVER_URL}/click",
            {"x": d["x"], "y": d["y"], "button": d["required"]},
            timeout=35.0,
        )
        time.sleep(0.25)
        sc = _get_json(f"{TG_URL}/score", timeout=5.0)
        matched = next(
            (x for x in sc["dots"] if x["x"] == d["x"] and x["y"] == d["y"]),
            None,
        )
        hit_xy = matched["hit_xy"] if matched else None
        passed = bool(matched and matched["passed"])
        dist_px = round(math.hypot(hit_xy[0] - d["x"], hit_xy[1] - d["y"]), 2) if hit_xy else None
        results.append({
            "id": d["id"],
            "zone": d["zone"],
            "x": d["x"],
            "y": d["y"],
            "button": d["required"],
            "tg_passed": passed,
            "tg_hit_xy": hit_xy,
            "tg_dist_px": dist_px,
            "click_raw": cr,
        })
    final_score = _get_json(f"{TG_URL}/score", timeout=5.0)
    return {"dots": results, "score": final_score}


def run_live_grid9() -> dict[str, Any]:
    health = _get_json(f"{SERVER_URL}/health", timeout=5.0)
    if not health.get("ok"):
        raise RuntimeError(f"Controller /health not OK: {health}")
    if health.get("cursor") is None:
        raise RuntimeError(f"Live cursor readback unavailable on /health: {health}")

    _ensure_test_ground()
    try:
        s1 = _run_screen(SCREEN1_DOTS)
        s2 = _run_screen(SCREEN2_DOTS)
    finally:
        try:
            _post_json(f"{TG_URL}/close", {}, timeout=3.0)
        except Exception:
            pass
        try:
            _post_json(f"{SERVER_URL}/release", {}, timeout=15.0)
        except Exception:
            pass
    return {"screen1": s1, "screen2": s2}


def summarize_benchmark(payload: dict[str, Any]) -> dict[str, Any]:
    all_dots = payload["screen1"]["dots"] + payload["screen2"]["dots"]
    s1_sc = payload["screen1"]["score"]
    s2_sc = payload["screen2"]["score"]
    passed = sum(1 for d in all_dots if d.get("tg_passed"))
    drags = int(s1_sc["drag_faults"]) + int(s2_sc["drag_faults"])
    wrong_btns = int(s1_sc["wrong_button_faults"]) + int(s2_sc["wrong_button_faults"])
    aborts = sum(1 for d in all_dots if not d["click_raw"].get("ok"))

    # Collect per-dot registered/touch error magnitudes to detect gross plane shift
    errs: list[float] = []
    for d in all_dots:
        if d.get("tg_dist_px") is not None:
            errs.append(float(d["tg_dist_px"]))
        elif d["click_raw"].get("land_err_px") is not None:
            errs.append(float(d["click_raw"]["land_err_px"]))
    med_err = round(statistics.median(errs), 2) if errs else None

    if aborts >= 2 or (med_err is not None and med_err > 35.0):
        verdict = "MANUAL_PLANE_CALIB_NEEDED"
    elif passed >= 7 and drags == 0 and wrong_btns == 0 and aborts == 0:
        verdict = "READY"
    else:
        verdict = "REFIT_RECOMMENDED"

    return {
        "total": len(all_dots),
        "passed": passed,
        "drag_faults": drags,
        "wrong_button_faults": wrong_btns,
        "aborts": aborts,
        "median_err_px": med_err,
        "verdict": verdict,
    }


def extract_drop_pairs(payloads: list[dict[str, Any]], max_h_mm: float = 9.5) -> list[dict[str, Any]]:
    """Extract clean registered Test Ground click shifts (`tg_xy - hover_cursor`) for Formula F4 fitting."""
    pairs: list[dict[str, Any]] = []
    for data in payloads:
        for sc_key in ("screen1", "screen2"):
            sc = data[sc_key]
            raws = sc["score"]["raw_events"]
            for dot in sc["dots"]:
                cr = dot["click_raw"]
                if not cr.get("ok") or cr.get("h_cur_mm", 99.0) > max_h_mm or not cr.get("hover_cursor"):
                    continue
                btn = dot["button"]
                want_ev = "L_DOWN" if btn == "left" else "R_DOWN"
                best: tuple[float, list[int]] | None = None
                for ev in raws:
                    if ev["ev"] == want_ev:
                        dist = math.hypot(ev["xy"][0] - dot["x"], ev["xy"][1] - dot["y"])
                        if dist < 35.0 and (best is None or dist < best[0]):
                            best = (dist, ev["xy"])
                if best is not None:
                    pairs.append({
                        "x": float(dot["x"]),
                        "y": float(dot["y"]),
                        "button": btn,
                        "hover_joints": cr["hover_joints"],
                        "hover_cursor": cr["hover_cursor"],
                        "drop_dx_px": float(best[1][0] - cr["hover_cursor"][0]),
                        "drop_dy_px": float(best[1][1] - cr["hover_cursor"][1]),
                    })
    return pairs


def extract_lift_obs(calib: dict[str, Any], payloads: list[dict[str, Any]]) -> tuple[list[dict[str, Any]], list[float]]:
    """Extract Formula F5 release lift observations (`s5_touch -> s6_rel`) for `fit_lift_compliance`."""
    kin = SO101Kinematics3D(calib)
    h_rel_mm = float(calib["h_release_mm"])
    obs: list[dict[str, Any]] = []
    dsys: list[float] = []
    for data in payloads:
        for sc_key in ("screen1", "screen2"):
            for dot in data[sc_key]["dots"]:
                cr = dot["click_raw"]
                tj = cr.get("touch_joints")
                if not cr.get("ok") or not tj or not cr.get("stage_trace"):
                    continue
                traces = {s[1]: s for s in cr["stage_trace"]}
                s5 = traces.get("s5_touch")
                s6 = traces.get("s6_rel")
                if not s5 or not s6 or s5[4] is None or s6[4] is None:
                    continue
                rj = cr.get("cmd_rel_joints")
                if not rj:
                    rj = kin.compensated_vertical_lift_joints(tj, dh_mm=h_rel_mm, shoulder_droop_deg=3.0)
                dsy = float(s6[4][1] - s5[4][1])
                dsys.append(dsy)
                entry: dict[str, Any] = {
                    "touch_joints": tj,
                    "dL_cmd": float(rj["shoulder_lift"]) - float(tj["shoulder_lift"]),
                    "dE_cmd": float(rj["elbow_flex"]) - float(tj["elbow_flex"]),
                    "dW_cmd": float(rj["wrist_flex"]) - float(tj["wrist_flex"]),
                    "dh_meas": float(s6[3]) - float(s5[3]),
                    "dsy_meas": dsy,
                }
                if cr.get("rel_joints"):
                    entry["rel_joints"] = cr["rel_joints"]
                obs.append(entry)
    return obs, dsys


def _verify_math_roundtrip(calib: dict[str, Any]) -> None:
    k = SO101Kinematics3D(calib)
    q_home = k.screen_to_joints(*calib["home_screen_xyz"])
    xyz = k.forward_kinematics_mm(q_home)
    q_back = k.inverse_kinematics_mm(xyz)
    max_diff = max(abs(q_back[j] - q_home[j]) for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"))
    if max_diff >= 0.01:
        raise RuntimeError(f"Updated calibration failed IK(FK(q)) check: max_diff={max_diff:.4f} deg")


def main() -> int:
    parser = argparse.ArgumentParser(description="SO-101 9-zone warm-up & LOZO-validated compliance recalibrator.")
    parser.add_argument("--check-only", action="store_true", help="Run 9-zone check and print readiness verdict without modifying calib.")
    parser.add_argument("--apply-refit", action="store_true", help="Refit compliance parameters with LOZO gate if drift/drag appears.")
    parser.add_argument("--from-results", nargs="+", default=[], help="Analyze saved warm-up/grid9 JSON file(s) offline without hardware.")
    parser.add_argument("--dry-run", action="store_true", help="Compute refit & LOZO gate without writing calib JSON or restarting server.")
    parser.add_argument("--write", action="store_true", help="Allow writing calib JSON when running --from-results --apply-refit.")
    parser.add_argument("--calib", default=str(CALIB_3D_PATH), help="Path to kinematics_3d_calib.json.")
    parser.add_argument("--save", default="", help="Optional output JSON path when running live 9-zone check.")
    args = parser.parse_args()

    if not args.check_only and not args.apply_refit:
        args.check_only = True

    calib_path = Path(args.calib)
    calib = json.loads(calib_path.read_text(encoding="utf-8"))

    if args.from_results:
        payloads = [json.loads(Path(p).read_text(encoding="utf-8")) for p in args.from_results]
        live_mode = False
    else:
        payload = run_live_grid9()
        if args.save:
            Path(args.save).write_text(json.dumps(payload, indent=2), encoding="utf-8")
        else:
            ts = time.strftime("%Y%m%d_%H%M%S")
            out_path = Path(__file__).resolve().parent / f"warmup_results_{ts}.json"
            out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        payloads = [payload]
        live_mode = True

    latest_summary = summarize_benchmark(payloads[-1])
    print("=== Warm-Up Summary (latest run) ===")
    print(json.dumps(latest_summary, indent=2))

    if latest_summary["verdict"] == "MANUAL_PLANE_CALIB_NEEDED":
        print("ACTION: Gross shift or acquisition failures detected; run `python tablet_tools/manual_calibrate_3d.py` first.")
        return 2

    if args.check_only and not args.apply_refit:
        return 0 if latest_summary["verdict"] == "READY" else 1

    # Refit Formula F4 downward compliance using LOZO cross-validation
    drop_pairs = extract_drop_pairs(payloads)
    print(f"\n=== Formula F4 Refit Check (n={len(drop_pairs)} clean registered clicks) ===")
    if len(drop_pairs) < 5:
        print("Skipped drop refit: need at least 5 clean registered clicks across >= 2 zones.")
        return 1

    lozo = evaluate_drop_lozo(calib, drop_pairs, pass_radius_px=PASS_RADIUS_PX)
    new_sdm, drop_stats = fit_cursor_drop_compliance(calib, drop_pairs)
    print("LOZO comparison:", json.dumps(lozo, indent=2))
    print("Candidate servo_drop_model:", json.dumps(new_sdm, indent=2))

    drop_improved = (
        lozo["lozo_pass_rate"] > lozo["cur_pass_rate"]
        or (lozo["lozo_pass_rate"] == lozo["cur_pass_rate"] and lozo["lozo_mean_px"] + 0.15 < lozo["cur_mean_px"])
    )

    # Refit Formula F5 upward lift efficiencies using latest run observations if drags appeared or encoder-backed Y-drift > 12 px
    lift_obs, dsys = extract_lift_obs(calib, [payloads[-1]])
    med_abs_dsy = round(statistics.median(abs(v) for v in dsys), 1) if dsys else 0.0
    has_rel_enc = sum(1 for o in lift_obs if "rel_joints" in o) >= 6
    need_lift_refit = len(lift_obs) >= 6 and (latest_summary["drag_faults"] > 0 or (med_abs_dsy > 12.0 and has_rel_enc))
    new_slm = None
    lift_stats = None
    if need_lift_refit:
        new_slm, lift_stats = fit_lift_compliance(calib, lift_obs)
        print(f"\n=== Formula F5 Lift Refit (n={len(lift_obs)}, med |dsy|={med_abs_dsy} px, drags={latest_summary['drag_faults']}) ===")
        print("Candidate servo_lift_model:", json.dumps(new_slm, indent=2))
        print("Lift fit stats:", json.dumps(lift_stats, indent=2))

    should_write = (args.write or live_mode) and not args.dry_run
    if not drop_improved and new_slm is None:
        print("\nGATE: Current calibration already matches or beats LOZO candidate with no lift drift/drag; keeping existing file.")
        return 0

    if not should_write:
        print("\nDRY-RUN / OFFLINE: Refit candidate evaluated cleanly; pass `--write` (with `--from-results`) or run live `--apply-refit` to save.")
        return 0

    updated = json.loads(json.dumps(calib))
    if drop_improved:
        updated["servo_drop_model"] = new_sdm
        updated["fit_stats"]["n_drop_pairs"] = drop_stats["n_drop_pairs"]
        updated["fit_stats"]["drop_mean_px"] = drop_stats["drop_mean_px"]
        updated["fit_stats"]["drop_median_px"] = drop_stats["drop_median_px"]
        updated["fit_stats"]["loo_drop_pass_rate"] = lozo["lozo_pass_rate"]
        updated["fit_stats"]["loo_drop_mean_px"] = lozo["lozo_mean_px"]
    if new_slm is not None and lift_stats is not None:
        updated["servo_lift_model"] = new_slm
        updated["fit_stats"]["n_lift_obs"] = lift_stats["n_lift_obs"]
        updated["fit_stats"]["lift_height_rmse_mm"] = lift_stats["lift_height_rmse_mm"]
    updated["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")

    _verify_math_roundtrip(updated)
    backup_path = calib_path.with_name(calib_path.stem + ".backup.json")
    shutil.copy2(calib_path, backup_path)
    calib_path.write_text(json.dumps(updated, indent=2), encoding="utf-8")
    print(f"\nSaved updated calibration -> {calib_path} (backup at {backup_path})")

    if live_mode:
        print("Reloading controller in-place via POST /restart ...")
        _post_json(f"{SERVER_URL}/restart", {}, timeout=10.0)
        time.sleep(4.5)
        h_after = _get_json(f"{SERVER_URL}/health", timeout=5.0)
        print("Post-restart /health:", h_after)
        _post_json(f"{SERVER_URL}/release", {}, timeout=15.0)
        print("Released arm cleanly after reload.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
