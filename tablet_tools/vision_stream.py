"""Continuous 1 Hz timestamped vision streamer for OBS screen (idx 3) + overhead cam (idx 2).

Keeps a rolling ring buffer in memory and serves instant latest frames + before/after pixel-diff
metrics over HTTP (`http://127.0.0.1:8767`) with zero camera-reopen latency.

Endpoints:
- GET /status           -> latest timestamps, frame counts, ring size
- GET /frame?cam=screen -> latest OBS 1280x720 JPEG (with X-Timestamp header)
- GET /frame?cam=cam2   -> latest overhead 640x480 JPEG (with X-Timestamp header)
- GET /snapshot         -> saves latest screen + cam2 to disk and returns paths + timestamps
- GET /diff?since_ts=.. -> computes changed pixel ratio & bounding box on left game window since timestamp
"""

import collections
import datetime
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

# Ensure signed base CPython 3.12 can import cv2/numpy from .venv
_REPO_ROOT = Path(__file__).resolve().parents[1]
_LEROBOT_ROOT = Path(os.environ.get("LEROBOT_ROOT", _REPO_ROOT.parent))
for _p in (_LEROBOT_ROOT / ".venv" / "Lib" / "site-packages", _LEROBOT_ROOT / "src", _REPO_ROOT):
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import cv2
import numpy as np

RING_DIR = Path(__file__).resolve().parent / "stream_frames"
RING_DIR.mkdir(parents=True, exist_ok=True)


class VisionStreamer:
    def __init__(self, fps: float = 1.0, max_ring: int = 60) -> None:
        self.fps = fps
        self.lock = threading.Lock()
        self.screen_ring: collections.deque = collections.deque(maxlen=max_ring)
        self.cam1_ring: collections.deque = collections.deque(maxlen=max_ring)
        self.cam2_ring: collections.deque = collections.deque(maxlen=max_ring)
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self) -> None:
        cap_s = cv2.VideoCapture(3, cv2.CAP_DSHOW)
        cap_s.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap_s.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        cap_1 = cv2.VideoCapture(1, cv2.CAP_DSHOW)
        cap_2 = cv2.VideoCapture(2, cv2.CAP_DSHOW)
        period = 1.0 / max(0.2, self.fps)
        try:
            while self.running:
                t0 = time.time()
                ts = datetime.datetime.now().isoformat(timespec="milliseconds")
                ok_s, frame_s = cap_s.read()
                ok_1, frame_1 = cap_1.read()
                ok_2, frame_2 = cap_2.read()
                with self.lock:
                    if ok_s and frame_s is not None:
                        _, jpg_s = cv2.imencode(".jpg", frame_s, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                        self.screen_ring.append((t0, ts, frame_s, jpg_s.tobytes()))
                    if ok_1 and frame_1 is not None:
                        _, jpg_1 = cv2.imencode(".jpg", frame_1, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                        self.cam1_ring.append((t0, ts, frame_1, jpg_1.tobytes()))
                    if ok_2 and frame_2 is not None:
                        _, jpg_2 = cv2.imencode(".jpg", frame_2, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                        self.cam2_ring.append((t0, ts, frame_2, jpg_2.tobytes()))
                elapsed = time.time() - t0
                if elapsed < period:
                    time.sleep(period - elapsed)
        finally:
            cap_s.release()
            cap_1.release()
            cap_2.release()

    def latest(self, cam: str = "screen"):
        with self.lock:
            if cam == "screen":
                ring = self.screen_ring
            elif cam == "cam1":
                ring = self.cam1_ring
            else:
                ring = self.cam2_ring
            return ring[-1] if ring else None

    def save_composite(self, out_path: Path, cursor_label: str = "") -> dict:
        """Instantly compose latest 3 cameras (OBS left + cam1 + cam2) from RAM in < 30 ms."""
        s = self.latest("screen")
        c1 = self.latest("cam1")
        c2 = self.latest("cam2")
        if not s:
            return {"ok": False, "error": "No screen frame yet"}
        p_s = cv2.resize(s[2][:, :860], (560, 460))
        p_1 = cv2.resize(c1[2], (360, 460)) if c1 else np.zeros((460, 360, 3), dtype=np.uint8)
        p_2 = cv2.resize(c2[2], (360, 460)) if c2 else np.zeros((460, 360, 3), dtype=np.uint8)
        comb = np.hstack([p_s, p_1, p_2])
        cv2.putText(comb, f"t={s[1][-12:]} {cursor_label}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imwrite(str(out_path), comb)
        return {"ok": True, "image_path": str(out_path), "screen_ts": s[1], "screen_epoch": s[0]}

    def diff_since(self, since_epoch: float) -> dict:
        """Compare latest left-game-window frame against the closest frame at/before since_epoch."""
        with self.lock:
            if len(self.screen_ring) < 2:
                return {"ok": False, "error": "Not enough frames yet"}
            before = self.screen_ring[0]
            for item in self.screen_ring:
                if item[0] <= since_epoch:
                    before = item
                else:
                    break
            after = self.screen_ring[-1]
        # Compare left game window region (x: 0..845, y: 20..680 in 1280x720)
        b_crop = before[2][20:680, 0:845]
        a_crop = after[2][20:680, 0:845]
        diff = cv2.absdiff(cv2.cvtColor(b_crop, cv2.COLOR_BGR2GRAY), cv2.cvtColor(a_crop, cv2.COLOR_BGR2GRAY))
        mask = (diff > 28).astype(np.uint8)
        changed_ratio = float(mask.mean())
        ys, xs = np.where(mask > 0)
        bbox_screen = None
        if len(xs) > 50:
            # Convert 1280x720 crop coords to 1920x1080 screen coords
            x1, x2 = int(xs.min() * 1.5), int(xs.max() * 1.5)
            y1, y2 = int((ys.min() + 20) * 1.5), int((ys.max() + 20) * 1.5)
            bbox_screen = [x1, y1, x2, y2]
        return {
            "ok": True,
            "before_ts": before[1],
            "after_ts": after[1],
            "changed_ratio": round(changed_ratio, 4),
            "changed_bbox_1920": bbox_screen,
        }

    def save_video(self, out_path: Path, seconds: float = 55.0) -> dict:
        """Export the last `seconds` of 3-camera composites (OBS screen + cam1 + cam2) to an MP4 video."""
        cutoff = time.time() - seconds
        with self.lock:
            s_frames = [f for f in self.screen_ring if f[0] >= cutoff]
            c1_frames = list(self.cam1_ring)
            c2_frames = list(self.cam2_ring)
        if not s_frames:
            return {"ok": False, "error": "No screen frames in window"}

        def nearest(ring, t):
            if not ring:
                return None
            return min(ring, key=lambda x: abs(x[0] - t))

        W, H = 560 + 360 + 360, 460
        out_path.parent.mkdir(parents=True, exist_ok=True)
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        vw = cv2.VideoWriter(str(out_path), fourcc, max(1.0, self.fps), (W, H))
        try:
            for t_s, ts_s, fr_s, _ in s_frames:
                c1 = nearest(c1_frames, t_s)
                c2 = nearest(c2_frames, t_s)
                p_s = cv2.resize(fr_s[:, :860], (560, 460))
                p_1 = cv2.resize(c1[2], (360, 460)) if c1 is not None else np.zeros((460, 360, 3), dtype=np.uint8)
                p_2 = cv2.resize(c2[2], (360, 460)) if c2 is not None else np.zeros((460, 360, 3), dtype=np.uint8)
                comb = np.hstack([p_s, p_1, p_2])
                cv2.putText(comb, f"t={ts_s[-12:]}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                vw.write(comb)
        finally:
            vw.release()
        return {"ok": True, "video_path": str(out_path), "frames": len(s_frames), "fps": self.fps}

    def stop(self) -> None:
        self.running = False
        self.thread.join(timeout=2.0)


def main() -> None:
    streamer = VisionStreamer(fps=3.0, max_ring=240)
    print("[vision_stream] Streaming OBS screen (3) + cam1 (1) + cam2 (2) at 3 Hz on http://127.0.0.1:8767")

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            qs = parse_qs(parsed.query)
            if parsed.path == "/status":
                s = streamer.latest("screen")
                c = streamer.latest("cam2")
                body = json.dumps({
                    "ok": True,
                    "screen_ts": s[1] if s else None,
                    "screen_epoch": s[0] if s else None,
                    "cam2_ts": c[1] if c else None,
                    "ring_len": len(streamer.screen_ring),
                }).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            elif parsed.path == "/frame":
                cam = qs.get("cam", ["screen"])[0]
                item = streamer.latest(cam)
                if not item:
                    self.send_response(503)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("X-Timestamp", item[1])
                self.end_headers()
                self.wfile.write(item[3])
            elif parsed.path == "/composite":
                cur_lbl = qs.get("label", [""])[0]
                out_p = RING_DIR / "latest_composite.jpg"
                body = json.dumps(streamer.save_composite(out_p, cursor_label=cur_lbl)).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            elif parsed.path == "/snapshot":
                s = streamer.latest("screen")
                c = streamer.latest("cam2")
                out = {"ok": True}
                if s:
                    p = RING_DIR / "latest_screen.jpg"
                    p.write_bytes(s[3])
                    out["screen_path"] = str(p)
                    out["screen_ts"] = s[1]
                    out["screen_epoch"] = s[0]
                if c:
                    p = RING_DIR / "latest_cam2.jpg"
                    p.write_bytes(c[3])
                    out["cam2_path"] = str(p)
                    out["cam2_ts"] = c[1]
                body = json.dumps(out).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            elif parsed.path == "/save_video":
                secs = float(qs.get("seconds", ["55"])[0])
                out_str = qs.get("out", [str(RING_DIR / "latest_clip.mp4")])[0]
                body = json.dumps(streamer.save_video(Path(out_str), seconds=secs)).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            elif parsed.path == "/diff":
                since = float(qs.get("since_epoch", [time.time() - 5.0])[0])
                body = json.dumps(streamer.diff_since(since)).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_response(404)
                self.end_headers()

        def log_message(self, format: str, *args) -> None:
            pass

    server = HTTPServer(("127.0.0.1", 8767), Handler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        streamer.stop()


if __name__ == "__main__":
    main()
