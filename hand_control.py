"""Control a robotic-arm gripper with webcam hand tracking.

Close your hand -> gripper closes. Open your hand -> gripper opens.
Partial closure is followed proportionally.

Keys (in the video window):
    c  calibrate: record current hand pose as "closed" (make a fist)
    o  calibrate: record current hand pose as "open"   (spread fingers)
    r  reset calibration to defaults
    q  quit (Esc also works)

For a browser UI instead of this window, run dashboard.py.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import sys
import threading
import time
import urllib.request
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

HERE = Path(__file__).resolve().parent
MODEL_PATH = HERE / "hand_landmarker.task"
MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
    "hand_landmarker/float16/latest/hand_landmarker.task"
)
CALIB_PATH = HERE / "calibration.json"
DEFAULT_CALIB = {"closed": 1.0, "open": 1.8}

WRIST, MIDDLE_MCP = 0, 9
FINGERTIPS = (8, 12, 16, 20)  # index, middle, ring, pinky
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]


# --------------------------------------------------------------------------- model
def ensure_model() -> Path:
    if not MODEL_PATH.exists():
        print(f"Downloading hand landmark model to {MODEL_PATH} ...")
        tmp = MODEL_PATH.with_suffix(".part")
        urllib.request.urlretrieve(MODEL_URL, tmp)
        tmp.rename(MODEL_PATH)
    return MODEL_PATH


def make_landmarker() -> vision.HandLandmarker:
    opts = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=str(ensure_model())),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    return vision.HandLandmarker.create_from_options(opts)


# --------------------------------------------------------------------------- metric
def _dist(a, b) -> float:
    return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))


def hand_ratio(world_landmarks) -> float:
    """Mean fingertip-to-wrist distance divided by palm length.

    Uses MediaPipe's metric 3D world landmarks, so the value does not depend on
    how far the hand is from the camera or how it is rotated.
    Roughly ~1.0 for a fist and ~1.8 for an open hand.
    """
    lm = world_landmarks
    palm = _dist(lm[WRIST], lm[MIDDLE_MCP]) or 1e-6
    tips = sum(_dist(lm[WRIST], lm[i]) for i in FINGERTIPS) / len(FINGERTIPS)
    return tips / palm


def ratio_to_openness(ratio: float, calib: dict) -> float:
    lo, hi = calib["closed"], calib["open"]
    if hi - lo < 1e-3:
        return 0.0
    return min(1.0, max(0.0, (ratio - lo) / (hi - lo)))


def load_calib() -> dict:
    try:
        data = json.loads(CALIB_PATH.read_text())
        return {"closed": float(data["closed"]), "open": float(data["open"])}
    except Exception:
        return dict(DEFAULT_CALIB)


def save_calib(calib: dict) -> None:
    CALIB_PATH.write_text(json.dumps(calib, indent=2))


# --------------------------------------------------------------------------- serial
def list_serial_ports() -> list[str]:
    ports = set(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    try:
        from serial.tools import list_ports

        # skip legacy on-board /dev/ttyS* ports, which have no USB hardware id
        ports.update(p.device for p in list_ports.comports() if p.hwid and p.hwid != "n/a")
    except Exception:
        pass
    return sorted(ports)


def find_port() -> str | None:
    ports = list_serial_ports()
    return ports[0] if ports else None


class Gripper:
    """Sends "G<angle>\\n" commands to the Arduino (USB) or the Raspberry Pi
    servo server (socket://host:5005); works without either too."""

    def __init__(self, port: str | None = None, baud: int = 115200, dry_run: bool = False):
        self.baud = baud
        self.ser = None
        self.port: str | None = None
        self.status = "dry run"
        self.last_reply = ""
        self._buf = b""
        self._lock = threading.Lock()
        if not dry_run:
            self.connect(port)

    @property
    def connected(self) -> bool:
        return self.ser is not None

    def connect(self, port: str | None = None) -> bool:
        self.disconnect()
        port = port or find_port()
        if not port:
            self.status = "no serial port found"
            print("No serial port found; continuing without the arm. Use --port, or --pi for a Raspberry Pi.")
            return False
        import serial

        try:
            # serial_for_url takes both device paths and socket://host:port (Raspberry Pi)
            ser = serial.serial_for_url(port, self.baud, timeout=0)
        except serial.SerialException as e:
            self.status = f"cannot open {port}"
            print(f"Could not open {port}: {e}")
            if "Permission" in str(e):
                self.status += " (permission denied)"
                print("Hint: add yourself to the serial group:  sudo usermod -aG uucp $USER"
                      "  (dialout on Debian/Raspberry Pi OS; then log out/in)")
            return False
        if not port.startswith("socket://"):
            time.sleep(2.0)  # Uno resets when the port opens; wait for bootloader
            ser.reset_input_buffer()
        with self._lock:
            self.ser, self.port = ser, port
        self.status = f"connected {port}"
        print(f"Connected to {port} @ {self.baud}")
        return True

    def disconnect(self) -> None:
        with self._lock:
            if self.ser:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser, self.port = None, None
        self.status = "disconnected"

    def _lost(self, err: Exception) -> None:
        print(f"Serial error: {err}")
        port = self.port
        self.disconnect()
        self.status = f"lost {port}"

    def send(self, angle: int) -> None:
        with self._lock:
            if not self.ser:
                return
            try:
                self.ser.write(f"G{angle}\n".encode())
            except Exception as e:  # unplugged
                err = e
            else:
                return
        self._lost(err)

    def poll(self) -> None:
        """Read any replies from the Arduino (non-blocking)."""
        with self._lock:
            if not self.ser:
                return
            try:
                # socket:// reports in_waiting as 0/1 only; with timeout=0 a big read is non-blocking
                n = 4096 if self.port and self.port.startswith("socket://") else self.ser.in_waiting
                self._buf += self.ser.read(n or 0)
            except Exception as e:
                err = e
            else:
                *lines, self._buf = self._buf.split(b"\n")
                if lines:
                    self.last_reply = lines[-1].decode(errors="replace").strip()
                return
        self._lost(err)

    def close(self) -> None:
        self.disconnect()


# --------------------------------------------------------------------------- controller
@dataclass
class Settings:
    open_angle: int = 150
    closed_angle: int = 60
    smoothing: float = 0.3  # EMA factor 0..1 (lower = smoother)
    deadband: int = 2  # min angle change (deg) before sending
    max_rate: float = 30.0  # max commands per second

    LIMITS = {
        "open_angle": (0, 180, int),
        "closed_angle": (0, 180, int),
        "smoothing": (0.01, 1.0, float),
        "deadband": (0, 20, int),
        "max_rate": (1.0, 100.0, float),
    }

    def update(self, **values) -> None:
        for k, v in values.items():
            if k not in self.LIMITS:
                raise ValueError(f"unknown setting {k!r}")
            lo, hi, typ = self.LIMITS[k]
            setattr(self, k, typ(min(hi, max(lo, typ(v)))))


class Controller:
    """Hand tracking -> gripper angle. Thread-safe; one camera thread calls process()."""

    MODES = ("hand", "manual", "paused")

    def __init__(self, gripper: Gripper, settings: Settings | None = None):
        self.lock = threading.RLock()
        self.landmarker = make_landmarker()
        self.gripper = gripper
        self.settings = settings or Settings()
        self.calib = load_calib()
        self.mode = "hand"
        self.manual_angle = self.settings.open_angle
        self.openness = 1.0  # start open
        self.ratio = 0.0
        self.hand_seen = False
        self.landmarks = None  # normalized image landmarks of the current frame
        self.sent_angle: int | None = None
        self._last_send = 0.0
        self._t0 = time.monotonic()
        self._last_ts = -1
        self._last_frame_t = None
        self.fps = 0.0

    # -- mapping
    def angle_for(self, openness: float) -> int:
        s = self.settings
        return round(s.closed_angle + openness * (s.open_angle - s.closed_angle))

    @property
    def target_angle(self) -> int:
        return self.manual_angle if self.mode == "manual" else self.angle_for(self.openness)

    # -- per frame
    def process(self, frame_bgr) -> None:
        now = time.monotonic()
        ts = max(int((now - self._t0) * 1000), self._last_ts + 1)  # strictly increasing
        self._last_ts = ts
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        result = self.landmarker.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), ts)

        with self.lock:
            if self._last_frame_t is not None:
                dt = now - self._last_frame_t
                if dt > 0:
                    self.fps += 0.1 * (1.0 / dt - self.fps)
            self._last_frame_t = now

            self.hand_seen = bool(result.hand_world_landmarks)
            self.landmarks = result.hand_landmarks[0] if result.hand_landmarks else None
            if self.hand_seen:
                self.ratio = hand_ratio(result.hand_world_landmarks[0])
                target = ratio_to_openness(self.ratio, self.calib)
                self.openness += self.settings.smoothing * (target - self.openness)
            # else: hold last openness
            self._maybe_send(now)
        self.gripper.poll()

    def _maybe_send(self, now: float) -> None:
        if self.mode == "paused" or (self.mode == "hand" and not self.hand_seen):
            return
        angle = self.target_angle
        threshold = self.settings.deadband if self.mode == "hand" else 1
        if self.sent_angle is not None and abs(angle - self.sent_angle) < threshold:
            return
        if now - self._last_send < 1.0 / self.settings.max_rate:
            return
        self.gripper.send(angle)
        self.sent_angle, self._last_send = angle, now

    # -- commands
    def calibrate(self, which: str) -> bool:
        with self.lock:
            if which == "reset":
                self.calib = dict(DEFAULT_CALIB)
            elif which in ("open", "closed"):
                if not self.hand_seen:
                    return False
                self.calib[which] = self.ratio
            else:
                raise ValueError(which)
            save_calib(self.calib)
            print(f"Calibration: {self.calib}")
            return True

    def set_mode(self, mode: str) -> None:
        if mode not in self.MODES:
            raise ValueError(mode)
        with self.lock:
            if mode == "manual" and self.mode != "manual":
                self.manual_angle = self.target_angle  # no jump when switching
            self.mode = mode
            self.sent_angle = None  # force a fresh send

    def set_manual_angle(self, angle: int) -> None:
        with self.lock:
            self.manual_angle = int(min(180, max(0, angle)))

    def snapshot(self) -> dict:
        with self.lock:
            g = self.gripper
            return {
                "t": time.time(),
                "mode": self.mode,
                "hand_seen": self.hand_seen,
                "openness": round(self.openness, 4),
                "ratio": round(self.ratio, 4),
                "angle": self.target_angle,
                "sent_angle": self.sent_angle,
                "manual_angle": self.manual_angle,
                "calib": dict(self.calib),
                "settings": {k: v for k, v in asdict(self.settings).items()},
                "fps": round(self.fps, 1),
                "serial": {
                    "connected": g.connected,
                    "port": g.port,
                    "status": g.status,
                    "last_reply": g.last_reply,
                },
            }

    def close(self) -> None:
        self.landmarker.close()
        self.gripper.close()


# --------------------------------------------------------------------------- drawing
def draw_skeleton(frame, lm_img) -> None:
    if lm_img is None:
        return
    h, w = frame.shape[:2]
    pts = [(int(p.x * w), int(p.y * h)) for p in lm_img]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], (255, 255, 255), 2, cv2.LINE_AA)
    for i, p in enumerate(pts):
        cv2.circle(frame, p, 5 if i in FINGERTIPS else 3, (0, 200, 255), -1, cv2.LINE_AA)


def draw_hud(frame, snap: dict) -> None:
    h = frame.shape[0]
    openness = snap["openness"]
    x0, y0, bw, bh = 20, 60, 30, h - 120
    cv2.rectangle(frame, (x0, y0), (x0 + bw, y0 + bh), (80, 80, 80), 2)
    fill = int(bh * openness)
    cv2.rectangle(frame, (x0 + 2, y0 + bh - fill), (x0 + bw - 2, y0 + bh - 2), (0, 220, 0), -1)
    cv2.putText(frame, "OPEN", (x0 - 5, y0 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(frame, "CLOSED", (x0 - 12, y0 + bh + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    def text(s, y, color=(255, 255, 255)):
        cv2.putText(frame, s, (70, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(frame, s, (70, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 1)

    c = snap["calib"]
    text(f"Gripper: {snap['angle']} deg   openness {openness * 100:3.0f}%", 30)
    text(snap["serial"]["status"].upper(), 55, (0, 255, 255))
    text(f"ratio {snap['ratio']:.2f}  calib closed={c['closed']:.2f} open={c['open']:.2f}", 80)
    if not snap["hand_seen"]:
        text("No hand - holding position", 105, (0, 0, 255))
    text("c=calib closed  o=calib open  r=reset  q=quit", h - 15, (200, 200, 200))


# --------------------------------------------------------------------------- CLI
PI_PORT = 5005
DEFAULT_PI_HOST = "robotarm.local"


def pi_url(host: str | None = None) -> str:
    """'robotarm.local' or 'host:port' -> 'socket://host:port' for the Pi servo server."""
    host = host or DEFAULT_PI_HOST
    if host.startswith("socket://"):
        return host
    if ":" not in host:
        host = f"{host}:{PI_PORT}"
    return f"socket://{host}"


def add_common_args(ap: argparse.ArgumentParser) -> None:
    ap.add_argument("--port", help="serial port (default: auto-detect /dev/ttyACM*, /dev/ttyUSB*)")
    ap.add_argument("--pi", metavar="HOST[:PORT]",
                    help=f"Raspberry Pi servo server to connect to, e.g. {DEFAULT_PI_HOST} (port {PI_PORT})")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--camera", type=int, default=0, help="camera index (default 0)")
    ap.add_argument("--open-angle", type=int, default=150, help="servo angle for fully open gripper")
    ap.add_argument("--closed-angle", type=int, default=60, help="servo angle for fully closed gripper")
    ap.add_argument("--smoothing", type=float, default=0.3, help="EMA factor 0..1 (lower = smoother)")
    ap.add_argument("--deadband", type=int, default=2, help="min angle change (deg) before sending")
    ap.add_argument("--max-rate", type=float, default=30.0, help="max commands per second")
    ap.add_argument("--dry-run", action="store_true", help="don't talk to the Arduino or Pi")
    ap.add_argument("--no-mirror", action="store_true", help="don't mirror the preview")


def port_from_args(args) -> str | None:
    """--port wins; else the --pi server; else None (auto-detect USB)."""
    return args.port or (pi_url(args.pi) if args.pi else None)


def settings_from_args(args) -> Settings:
    return Settings(args.open_angle, args.closed_angle, args.smoothing, args.deadband, args.max_rate)


def list_cameras() -> list[dict]:
    """Available cameras as [{"index", "name", "device"}]."""
    cams = []
    base = Path("/sys/class/video4linux")
    if base.is_dir():  # Linux: read names, skip metadata-only nodes
        def num(p):
            return int(p.name[5:]) if p.name[5:].isdigit() else 10**6

        for d in sorted(base.glob("video*"), key=num):
            if num(d) == 10**6:
                continue
            try:
                if (d / "index").read_text().strip() != "0":
                    continue  # secondary node of the same camera (metadata)
            except OSError:
                pass
            try:
                raw = (d / "name").read_text().strip()
            except OSError:
                raw = d.name
            name = raw.split(":")[0].replace("_", " ").strip() or raw
            cams.append({"index": num(d), "name": name, "device": f"/dev/{d.name}"})
        return cams
    for i in range(5):  # other OSes: probe the first few indices
        cap = cv2.VideoCapture(i)
        if cap.isOpened():
            cams.append({"index": i, "name": f"Camera {i}", "device": str(i)})
        cap.release()
    return cams


def open_camera(index: int):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return cap


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    args = ap.parse_args()

    cap = open_camera(args.camera)
    if cap is None:
        print(f"Cannot open camera {args.camera}")
        return 1
    ctl = Controller(Gripper(port_from_args(args), args.baud, args.dry_run), settings_from_args(args))

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("Camera read failed")
                break
            if not args.no_mirror:
                frame = cv2.flip(frame, 1)
            ctl.process(frame)
            draw_skeleton(frame, ctl.landmarks)
            draw_hud(frame, ctl.snapshot())
            cv2.imshow("Hand -> Gripper", frame)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("c"):
                ctl.calibrate("closed")
            elif key == ord("o"):
                ctl.calibrate("open")
            elif key == ord("r"):
                ctl.calibrate("reset")
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()
        ctl.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
