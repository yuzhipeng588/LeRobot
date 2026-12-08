"""Separate Test Ground UI + Ground-Truth Verifier Server (`http://127.0.0.1:8768`).

Displays Left-Click (BLUE/YELLOW) and Right-Click (ORANGE) target dots over the full calibrated
game region `[0..1285] x [0..1040]`, records real physical Wacom left/right presses + drag faults
(motion > 18 px), and serves live ground-truth grading over HTTP so the controller can be
benchmarked & calibrated objectively.

Uses OpenCV Win32UI + Win32 user32 (zero tkinter dependency).

Endpoints:
- GET  /score  -> JSON score, remaining dots, hit coordinates, drag count, wrong-button count
- POST /reset  -> resets dots (optional JSON: {"n_left": 3, "n_right": 3, "dots": [...],
                  "bg_image": "...", "radius": 10, "banner": "..."})
- POST /close  -> cleanly closes the Test Ground window and exits
"""

from __future__ import annotations

import ctypes
from ctypes import wintypes
import json
import math
import os
import random
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
_LEROBOT_ROOT = Path(os.environ.get("LEROBOT_ROOT", _REPO_ROOT.parent))
for _p in (_LEROBOT_ROOT / ".venv" / "Lib" / "site-packages", _LEROBOT_ROOT / "src", _REPO_ROOT):
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import cv2
import numpy as np

WIN_NAME = "SO-101 Left/Right Click Test Ground"
GWL_STYLE = -16
WS_POPUP = 0x80000000
WS_VISIBLE = 0x10000000
HWND_TOPMOST = -1
SWP_FRAMECHANGED = 0x0020
SWP_SHOWWINDOW = 0x0040


class _POINT(ctypes.Structure):
    _fields_ = [("x", ctypes.c_long), ("y", ctypes.c_long)]


def _get_cursor_pos(fallback_x: int, fallback_y: int) -> tuple[int, int]:
    pt = _POINT()
    if ctypes.windll.user32.GetCursorPos(ctypes.byref(pt)):
        return int(pt.x), int(pt.y)
    return int(fallback_x), int(fallback_y)


class TestGroundApp:
    def __init__(self, n_left: int = 3, n_right: int = 3, radius: int = 10) -> None:
        self.x_min, self.y_min = 0, 0
        self.x_max, self.y_max = 1285, 1040
        self.w = self.x_max - self.x_min
        self.h = self.y_max - self.y_min
        self.radius = radius
        self.lock = threading.Lock()
        self.dots: list[dict] = []
        self.events: list[dict] = []
        self.raw_events: list[dict] = []
        self.drag_faults = 0
        self.wrong_button_faults = 0
        self.press_start: tuple[int, int] | None = None
        self.drag_counted = False
        self._bg_path: str | None = None
        self._bg_img: np.ndarray | None = None
        self._banner: str | None = None
        self._dirty = True
        self._cached_frame: np.ndarray | None = None
        self.closed = False

        self.reset(n_left=n_left, n_right=n_right)

        cv2.namedWindow(WIN_NAME, cv2.WINDOW_NORMAL)
        frame = self._render_frame()
        cv2.imshow(WIN_NAME, frame)
        cv2.waitKey(1)

        user32 = ctypes.windll.user32
        user32.FindWindowW.argtypes = [wintypes.LPCWSTR, wintypes.LPCWSTR]
        user32.FindWindowW.restype = wintypes.HWND
        user32.FindWindowExW.argtypes = [wintypes.HWND, wintypes.HWND, wintypes.LPCWSTR, wintypes.LPCWSTR]
        user32.FindWindowExW.restype = wintypes.HWND
        user32.SetWindowLongW.argtypes = [wintypes.HWND, ctypes.c_int, ctypes.c_long]
        user32.SetWindowPos.argtypes = [
            wintypes.HWND, wintypes.HWND, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, wintypes.UINT
        ]
        user32.SetWindowPos.restype = wintypes.BOOL
        user32.SetForegroundWindow.argtypes = [wintypes.HWND]
        user32.SetForegroundWindow.restype = wintypes.BOOL

        hwnd = user32.FindWindowW(None, WIN_NAME)
        if hwnd:
            user32.SetWindowLongW(hwnd, GWL_STYLE, WS_POPUP | WS_VISIBLE)
            user32.SetWindowPos(
                hwnd,
                wintypes.HWND(HWND_TOPMOST),
                self.x_min,
                self.y_min,
                self.w,
                self.h,
                SWP_FRAMECHANGED | SWP_SHOWWINDOW,
            )
            user32.SetForegroundWindow(hwnd)
            SWP_NOZORDER = 0x0004
            SWP_NOACTIVATE = 0x0010
            child = user32.FindWindowExW(hwnd, None, None, None)
            if child:
                user32.SetWindowPos(child, None, 0, 0, self.w, self.h, SWP_NOZORDER | SWP_NOACTIVATE)
            cv2.imshow(WIN_NAME, frame)
            cv2.waitKey(1)
        try:
            self.window_rect = list(cv2.getWindowImageRect(WIN_NAME))
        except Exception:
            self.window_rect = None
        print(f"[test_ground] window_rect={self.window_rect}")

        cv2.setMouseCallback(WIN_NAME, self._on_mouse)

    def _set_bg_image(self, bg_image: str | None) -> None:
        if not bg_image:
            self._bg_path = None
            self._bg_img = None
            return
        p = Path(bg_image)
        if not p.exists():
            self._bg_path = None
            self._bg_img = None
            return
        if self._bg_path != str(p) or self._bg_img is None:
            data = np.fromfile(str(p), dtype=np.uint8)
            img = cv2.imdecode(data, cv2.IMREAD_COLOR)
            if img is None:
                self._bg_path = None
                self._bg_img = None
                return
            if img.shape[1] != self.w or img.shape[0] != self.h:
                img = cv2.resize(img, (self.w, self.h), interpolation=cv2.INTER_LINEAR)
            self._bg_img = img
            self._bg_path = str(p)

    def reset(
        self,
        n_left: int = 3,
        n_right: int = 3,
        fixed_dots: list[dict] | None = None,
        bg_image: str | None = None,
        radius: int | None = None,
        banner: str | None = None,
    ) -> None:
        with self.lock:
            self.dots = []
            self.events = []
            self.raw_events = []
            self.drag_faults = 0
            self.wrong_button_faults = 0
            self.press_start = None
            self.drag_counted = False
            if radius is not None:
                self.radius = max(4, int(radius))
            self._banner = banner
            if bg_image is not None:
                self._set_bg_image(bg_image or None)
            if fixed_dots is not None:
                for idx, fd in enumerate(fixed_dots, start=1):
                    self.dots.append({
                        "id": idx,
                        "required": fd["required"],
                        "x": int(fd["x"]),
                        "y": int(fd["y"]),
                        "passed": False,
                        "hit_xy": None,
                        "err_dx": None,
                        "err_dy": None,
                    })
            else:
                types = ["left"] * n_left + ["right"] * n_right
                random.shuffle(types)
                for idx, req_btn in enumerate(types, start=1):
                    for _ in range(100):
                        sx = random.randint(self.x_min + 40, self.x_max - 40)
                        sy = random.randint(self.y_min + 40, self.y_max - 10)
                        if all(math.hypot(sx - d["x"], sy - d["y"]) > 150 for d in self.dots):
                            break
                    self.dots.append({
                        "id": idx,
                        "required": req_btn,
                        "x": sx,
                        "y": sy,
                        "passed": False,
                        "hit_xy": None,
                        "err_dx": None,
                        "err_dy": None,
                    })
            self._dirty = True

    def _render_frame(self) -> np.ndarray:
        with self.lock:
            dots_snap = [dict(d) for d in self.dots]
            radius = self.radius
            drag_faults = self.drag_faults
            wrong_faults = self.wrong_button_faults
            banner = self._banner
            has_bg = self._bg_img is not None
            if has_bg:
                frame = self._bg_img.copy()
            else:
                frame = np.full((self.h, self.w, 3), (31, 22, 18), dtype=np.uint8)
                for gx in range(150, self.w, 150):
                    cv2.line(frame, (gx, 0), (gx, self.h), (54, 39, 31), 1)
                    cv2.putText(frame, str(self.x_min + gx), (gx + 4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (112, 88, 74), 1, cv2.LINE_AA)
                for gy in range(150, self.h, 150):
                    cv2.line(frame, (0, gy), (self.w, gy), (54, 39, 31), 1)
                    cv2.putText(frame, str(self.y_min + gy), (4, gy + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (112, 88, 74), 1, cv2.LINE_AA)
            self._dirty = False

        passed = sum(1 for d in dots_snap if d["passed"])
        if has_bg or banner:
            cv2.rectangle(frame, (0, 0), (self.w, 40), (42, 23, 15), -1)
        header = banner or (
            f"TEST GROUND (r={radius}px): {passed}/{len(dots_snap)} PASSED | "
            f"BLUE=Left  ORANGE=Right | Drags={drag_faults} WrongBtn={wrong_faults} (ESC to close)"
        )
        (tw, th), _ = cv2.getTextSize(header, cv2.FONT_HERSHEY_SIMPLEX, 0.62, 2)
        cv2.putText(
            frame,
            header,
            (max(10, (self.w - tw) // 2), 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (252, 250, 248),
            2,
            cv2.LINE_AA,
        )

        for d in dots_snap:
            cx, cy = int(d["x"] - self.x_min), int(d["y"] - self.y_min)
            r = radius
            if d["passed"]:
                fill_bgr = (105, 150, 5)
                outline_bgr = (94, 197, 34)
                lbl = f"#{d['id']} OK"
            elif d["required"] == "left":
                fill_bgr = (235, 99, 37)
                outline_bgr = (21, 204, 250)
                lbl = f"#{d['id']} L"
            else:
                fill_bgr = (12, 88, 234)
                outline_bgr = (60, 146, 251)
                lbl = f"#{d['id']} R"

            if has_bg:
                cv2.circle(frame, (cx, cy), r, (0, 0, 0), 7, cv2.LINE_AA)
                cv2.circle(frame, (cx, cy), r, outline_bgr, 4, cv2.LINE_AA)
                for (x1, y1, x2, y2) in (
                    (cx - r - 10, cy, cx - r - 1, cy),
                    (cx + r + 1, cy, cx + r + 10, cy),
                    (cx, cy - r - 10, cx, cy - r - 1),
                    (cx, cy + r + 1, cx, cy + r + 10),
                ):
                    cv2.line(frame, (x1, y1), (x2, y2), (0, 0, 0), 5, cv2.LINE_AA)
                    cv2.line(frame, (x1, y1), (x2, y2), outline_bgr, 2, cv2.LINE_AA)
                lbl_y = cy - r - 18 if cy > self.h - 45 else cy + r + 18
                txt = f"{lbl} ({d['x']},{d['y']})"
                cv2.rectangle(frame, (cx - 60, lbl_y - 10), (cx + 60, lbl_y + 10), (42, 23, 15), -1)
                cv2.rectangle(frame, (cx - 60, lbl_y - 10), (cx + 60, lbl_y + 10), outline_bgr, 1)
                (lw, lh), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
                cv2.putText(frame, txt, (cx - lw // 2, lbl_y + lh // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.42, outline_bgr, 1, cv2.LINE_AA)
            else:
                cv2.circle(frame, (cx, cy), r, fill_bgr, -1, cv2.LINE_AA)
                cv2.circle(frame, (cx, cy), r, outline_bgr, 4, cv2.LINE_AA)
                (lw, lh), _ = cv2.getTextSize(lbl, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 2)
                cv2.putText(frame, lbl, (cx - lw // 2, cy + lh // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 2, cv2.LINE_AA)
                lbl_y = cy - r - 14 if cy > self.h - 35 else cy + r + 14
                coord_txt = f"({d['x']},{d['y']})"
                (cw, ch), _ = cv2.getTextSize(coord_txt, cv2.FONT_HERSHEY_SIMPLEX, 0.38, 1)
                cv2.putText(frame, coord_txt, (cx - cw // 2, lbl_y + ch // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (240, 232, 226), 1, cv2.LINE_AA)

        self._cached_frame = frame
        return frame

    def _record_click(self, button: str, rx: int, ry: int) -> None:
        with self.lock:
            hit_dot = None
            best_dist = 9999.0
            for d in self.dots:
                dist = math.hypot(rx - d["x"], ry - d["y"])
                if dist < best_dist:
                    best_dist = dist
                    hit_dot = d

            ev = {"t": round(time.time(), 2), "button": button, "xy": [rx, ry], "dist_nearest": round(best_dist, 1)}
            if hit_dot and best_dist <= self.radius + 1:
                if hit_dot["required"] == button:
                    hit_dot["passed"] = True
                    hit_dot["hit_xy"] = [rx, ry]
                    hit_dot["err_dx"] = hit_dot["x"] - rx
                    hit_dot["err_dy"] = hit_dot["y"] - ry
                    ev["result"] = f"PASS #{hit_dot['id']}"
                else:
                    self.wrong_button_faults += 1
                    ev["result"] = f"WRONG_BUTTON #{hit_dot['id']} (got {button}, need {hit_dot['required']})"
            else:
                ev["result"] = "MISS"
            self.events.append(ev)
            self._dirty = True

    def _on_mouse(self, event: int, x: int, y: int, flags: int, _userdata) -> None:
        rx, ry = int(x + self.x_min), int(y + self.y_min)
        raw_name = {
            cv2.EVENT_LBUTTONDOWN: "L_DOWN",
            cv2.EVENT_LBUTTONUP: "L_UP",
            cv2.EVENT_RBUTTONDOWN: "R_DOWN",
            cv2.EVENT_RBUTTONUP: "R_UP",
        }.get(event)
        if raw_name:
            with self.lock:
                self.raw_events.append({"t": round(time.time(), 2), "ev": raw_name, "xy": [rx, ry]})
        if event == cv2.EVENT_LBUTTONDOWN:
            self.press_start = (rx, ry)
            self.drag_counted = False
            self._record_click("left", rx, ry)
        elif event == cv2.EVENT_MOUSEMOVE:
            if (flags & cv2.EVENT_FLAG_LBUTTON) and self.press_start and not self.drag_counted:
                if math.hypot(rx - self.press_start[0], ry - self.press_start[1]) > 18:
                    with self.lock:
                        self.drag_faults += 1
                        self._dirty = True
                    self.drag_counted = True
        elif event == cv2.EVENT_LBUTTONUP:
            self.press_start = None
            self.drag_counted = False
        elif event == cv2.EVENT_RBUTTONDOWN:
            self._record_click("right", rx, ry)

    def get_score(self) -> dict:
        with self.lock:
            left_dots = [d for d in self.dots if d["required"] == "left"]
            right_dots = [d for d in self.dots if d["required"] == "right"]
            return {
                "ok": True,
                "radius": self.radius,
                "total": len(self.dots),
                "passed": sum(1 for d in self.dots if d["passed"]),
                "left_passed": sum(1 for d in left_dots if d["passed"]),
                "left_total": len(left_dots),
                "right_passed": sum(1 for d in right_dots if d["passed"]),
                "right_total": len(right_dots),
                "drag_faults": self.drag_faults,
                "wrong_button_faults": self.wrong_button_faults,
                "window_rect": self.window_rect,
                "dots": self.dots,
                "recent_events": self.events[-10:],
                "raw_events": self.raw_events[-30:],
            }

    def run(self) -> None:
        while not self.closed:
            if self._dirty or self._cached_frame is None:
                frame = self._render_frame()
                cv2.imshow(WIN_NAME, frame)
            k = cv2.waitKey(20)
            if k == 27:
                self.closed = True
                break
        cv2.destroyAllWindows()


def main() -> None:
    app = TestGroundApp(n_left=3, n_right=3, radius=10)

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            if self.path == "/score":
                body = json.dumps(app.get_score()).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_response(404)
                self.end_headers()

        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(length) if length else b"{}"
            cmd = json.loads(raw.decode("utf-8")) if raw else {}
            if self.path == "/reset":
                app.reset(
                    n_left=int(cmd.get("n_left", 3)),
                    n_right=int(cmd.get("n_right", 3)),
                    fixed_dots=cmd.get("dots", None),
                    bg_image=cmd.get("bg_image", None),
                    radius=cmd.get("radius", None),
                    banner=cmd.get("banner", None),
                )
                time.sleep(0.05)
                body = json.dumps(app.get_score()).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/close":
                body = json.dumps({"ok": True, "closing": True}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
                app.closed = True
            else:
                self.send_response(404)
                self.end_headers()

        def log_message(self, format: str, *args) -> None:
            pass

    server = HTTPServer(("127.0.0.1", 8768), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print("[test_ground] Running on http://127.0.0.1:8768 (ESC to close)")
    try:
        app.run()
    finally:
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
