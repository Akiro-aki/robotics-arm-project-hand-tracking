"""Web dashboard for the hand-tracking gripper.

    uv run dashboard.py            # then open http://127.0.0.1:8000
    uv run dashboard.py --dry-run  # without the Arduino
    uv run dashboard.py --pi robotarm.local   # arm driven by the Raspberry Pi

Shows the live camera with the tracked hand, the gripper position, a history
chart, and lets you calibrate, tune, drive the gripper manually, and connect the
serial port, all from the browser. Uses only the standard library HTTP server:

    GET  /                 dashboard page
    GET  /stream.mjpg      annotated camera feed (MJPEG)
    GET  /events           live state (Server-Sent Events, ~15 Hz)
    GET  /api/state        current state (JSON)
    GET  /api/ports        Raspberry Pi servo server URL + available serial ports
    GET  /api/cameras      available cameras
    POST /api/camera       {"index": 0}  switch camera
    POST /api/calibrate    {"which": "open" | "closed" | "reset"}
    POST /api/mode         {"mode": "hand" | "manual" | "paused"}
    POST /api/manual       {"angle": 0..180}
    POST /api/settings     {"open_angle", "closed_angle", "smoothing", "deadband"}
    POST /api/serial       {"action": "connect", "port": "/dev/ttyACM0" | "socket://robotarm.local:5005"}
                           | {"action": "disconnect"}
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2

from hand_control import (
    Controller,
    Gripper,
    add_common_args,
    draw_skeleton,
    list_cameras,
    list_serial_ports,
    open_camera,
    pi_url,
    port_from_args,
    settings_from_args,
)

STATIC = Path(__file__).resolve().parent / "static"


class CameraLoop(threading.Thread):
    """Reads the webcam, runs the controller, keeps the latest JPEG."""

    DARK_LEVEL = 8  # mean brightness (0-255) below which the image counts as black

    def __init__(self, cap, index: int, ctl: Controller, mirror: bool):
        super().__init__(daemon=True)
        self.cap, self.index, self.ctl, self.mirror = cap, index, ctl, mirror
        self.cap_lock = threading.Lock()
        self.cond = threading.Condition()
        self.jpeg: bytes | None = None
        self.frame_id = 0
        self.running = True
        self.error: str | None = None
        self.brightness = 255.0

    @property
    def dark(self) -> bool:
        return self.error is None and self.brightness < self.DARK_LEVEL

    def switch(self, index: int) -> str | None:
        """Switch to another camera. Returns an error message, or None on success."""
        if index == self.index and self.error is None:
            return None
        new = open_camera(index)
        if new is None:
            return (f"Cannot open camera {index}. It may be in use by another app; "
                    "for a phone or virtual camera, start streaming from its app first.")
        ok, _ = new.read()
        if not ok:
            new.release()
            return f"Camera {index} opened but gives no frames"
        with self.cap_lock:
            old, self.cap, self.index = self.cap, new, index
        old.release()
        self.brightness = 255.0
        print(f"Switched to camera {index}")
        return None

    def run(self) -> None:
        while self.running:
            with self.cap_lock:
                ok, frame = self.cap.read()
            if not ok:
                self.error = "camera read failed"
                time.sleep(0.5)
                continue
            self.error = None
            self.brightness += 0.2 * (float(frame[::8, ::8].mean()) - self.brightness)
            if self.mirror:
                frame = cv2.flip(frame, 1)
            self.ctl.process(frame)
            draw_skeleton(frame, self.ctl.landmarks)
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                with self.cond:
                    self.jpeg = buf.tobytes()
                    self.frame_id += 1
                    self.cond.notify_all()

    def stop(self) -> None:
        self.running = False


def make_handler(ctl: Controller, cam: CameraLoop, pi: str):
    class Handler(BaseHTTPRequestHandler):
        server_version = "HandGripper/1.0"

        def log_message(self, fmt, *args):  # keep the console quiet
            pass

        # ---------- helpers
        def _json(self, obj, status=HTTPStatus.OK):
            body = json.dumps(obj).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict:
            n = int(self.headers.get("Content-Length") or 0)
            if not n:
                return {}
            data = json.loads(self.rfile.read(n))
            if not isinstance(data, dict):
                raise ValueError("expected a JSON object")
            return data

        def _state(self) -> dict:
            s = ctl.snapshot()
            s["camera"] = {"index": cam.index, "error": cam.error, "dark": cam.dark,
                           "brightness": round(cam.brightness, 1)}
            return s

        # ---------- GET
        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                return self._file(STATIC / "index.html", "text/html; charset=utf-8")
            if path == "/stream.mjpg":
                return self._stream()
            if path == "/events":
                return self._events()
            if path == "/api/state":
                return self._json(self._state())
            if path == "/api/ports":
                return self._json({"ports": [pi, *list_serial_ports()]})
            if path == "/api/cameras":
                return self._json({"cameras": list_cameras(), "current": cam.index})
            self.send_error(HTTPStatus.NOT_FOUND)

        def _file(self, path: Path, ctype: str):
            body = path.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(body)

        def _stream(self):
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = -1
            try:
                while cam.running:
                    with cam.cond:
                        cam.cond.wait_for(lambda: cam.frame_id != last or not cam.running, timeout=1.0)
                        jpeg, last = cam.jpeg, cam.frame_id
                    if jpeg is None:
                        continue
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(jpeg)).encode()
                        + b"\r\n\r\n"
                        + jpeg
                        + b"\r\n"
                    )
            except (BrokenPipeError, ConnectionResetError):
                pass

        def _events(self):
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while cam.running:
                    self.wfile.write(f"data: {json.dumps(self._state())}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(1 / 15)
            except (BrokenPipeError, ConnectionResetError):
                pass

        # ---------- POST
        def do_POST(self):
            path = self.path.split("?", 1)[0]
            try:
                body = self._body()
                if path == "/api/calibrate":
                    if not ctl.calibrate(str(body.get("which"))):
                        return self._json({"error": "No hand in view: hold your hand up to the camera first."},
                                          HTTPStatus.CONFLICT)
                elif path == "/api/camera":
                    err = cam.switch(int(body["index"]))
                    if err:
                        return self._json({"error": err}, HTTPStatus.CONFLICT)
                elif path == "/api/mode":
                    ctl.set_mode(str(body.get("mode")))
                elif path == "/api/manual":
                    ctl.set_manual_angle(int(body["angle"]))
                elif path == "/api/settings":
                    allowed = {"open_angle", "closed_angle", "smoothing", "deadband"}
                    with ctl.lock:
                        ctl.settings.update(**{k: v for k, v in body.items() if k in allowed})
                elif path == "/api/serial":
                    action = body.get("action")
                    if action == "connect":
                        ctl.gripper.connect(body.get("port") or None)
                        with ctl.lock:
                            ctl.sent_angle = None  # resend current position
                    elif action == "disconnect":
                        ctl.gripper.disconnect()
                    else:
                        raise ValueError(f"unknown action {action!r}")
                else:
                    return self.send_error(HTTPStatus.NOT_FOUND)
            except (ValueError, KeyError, TypeError, json.JSONDecodeError) as e:
                return self._json({"error": str(e)}, HTTPStatus.BAD_REQUEST)
            self._json(self._state())

    return Handler


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--host", default="127.0.0.1", help="bind address (use 0.0.0.0 for other devices on your LAN)")
    ap.add_argument("--http-port", type=int, default=8000)
    args = ap.parse_args()

    cap = open_camera(args.camera)
    if cap is None:  # fall back to any other camera
        print(f"Cannot open camera {args.camera}; trying others...")
        for c in list_cameras():
            if c["index"] != args.camera and (cap := open_camera(c["index"])) is not None:
                print(f"Using camera {c['index']} ({c['name']})")
                args.camera = c["index"]
                break
    if cap is None:
        print("No usable camera found")
        return 1
    ctl = Controller(Gripper(port_from_args(args), args.baud, args.dry_run), settings_from_args(args))
    cam = CameraLoop(cap, args.camera, ctl, mirror=not args.no_mirror)
    cam.start()

    server = ThreadingHTTPServer((args.host, args.http_port), make_handler(ctl, cam, pi_url(args.pi)))
    server.daemon_threads = True
    print(f"Dashboard: http://{'127.0.0.1' if args.host == '0.0.0.0' else args.host}:{args.http_port}  (Ctrl+C to stop)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()
        server.server_close()
        cam.join(timeout=2)
        cam.cap.release()
        ctl.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
