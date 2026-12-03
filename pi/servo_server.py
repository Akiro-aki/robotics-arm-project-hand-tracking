"""Servo server for the Raspberry Pi: the arm's servo controller over WiFi.

Speaks the same line protocol as the Arduino sketch (arduino/gripper), over TCP
instead of USB serial, so the laptop's hand_control.py / dashboard.py can
drive it by connecting to socket://<pi>:5005:

    on connect      -> "READY"
    "G120"          -> gripper to 120 deg (clamped to its safe range) -> "OK G120"
    anything else   -> "ERR <line>"

Joints, safe ranges and the servo driver are set in joints.toml. Backends:

    pca9685   PCA9685 16-channel I2C servo board (enable I2C in raspi-config)
    gpio      Pi hardware PWM on GPIO18/GPIO19 (needs dtoverlay=pwm-2chan)
    mock      prints moves; for testing without hardware

    python3 servo_server.py                    # uses joints.toml next to this file
    python3 servo_server.py --backend mock     # try it on any computer

When a client disconnects, the servos hold their position.
"""

from __future__ import annotations

import argparse
import socket
import socketserver
import sys
import threading
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError:  # Python < 3.11
    sys.exit("Python 3.11+ is required (for tomllib).")

HERE = Path(__file__).resolve().parent
LINE_MAX = 15  # characters kept per command line, like the Arduino's 16-byte buffer


# --------------------------------------------------------------------------- backends
class MockBackend:
    def setup(self, channel: int, min_us: int, max_us: int) -> None:
        print(f"[mock] channel {channel}: pulse range {min_us}-{max_us} us")

    def move(self, channel: int, angle: int) -> None:
        print(f"[mock] channel {channel} -> {angle} deg", flush=True)


class PCA9685Backend:
    def __init__(self):
        from adafruit_servokit import ServoKit

        self.kit = ServoKit(channels=16)

    def setup(self, channel: int, min_us: int, max_us: int) -> None:
        self.kit.servo[channel].set_pulse_width_range(min_us, max_us)

    def move(self, channel: int, angle: int) -> None:
        self.kit.servo[channel].angle = angle


class GPIOBackend:
    """Kernel hardware PWM: channel 0 = GPIO18 (pin 12), channel 1 = GPIO19 (pin 35)."""

    PERIOD_US = 20_000  # 50 Hz

    def __init__(self, chip: int = 0):  # chip 0 on a Pi 4 (a Pi 5 uses 2)
        from rpi_hardware_pwm import HardwarePWM

        self._HardwarePWM, self.chip = HardwarePWM, chip
        self.pwm: dict[int, object] = {}
        self.ranges: dict[int, tuple[int, int]] = {}
        self.started: set[int] = set()

    def setup(self, channel: int, min_us: int, max_us: int) -> None:
        if channel not in (0, 1):
            raise ValueError(f"gpio backend has PWM channels 0 and 1 only, not {channel}")
        self.ranges[channel] = (min_us, max_us)
        self.pwm[channel] = self._HardwarePWM(pwm_channel=channel, hz=50, chip=self.chip)

    def move(self, channel: int, angle: int) -> None:
        lo, hi = self.ranges[channel]
        duty = (lo + (hi - lo) * angle / 180) / self.PERIOD_US * 100
        if channel in self.started:
            self.pwm[channel].change_duty_cycle(duty)
        else:
            self.pwm[channel].start(duty)
            self.started.add(channel)


def make_backend(name: str, cfg: dict):
    if name == "mock":
        return MockBackend()
    if name == "pca9685":
        return PCA9685Backend()
    if name == "gpio":
        return GPIOBackend(chip=int(cfg.get("pwm_chip", 0)))
    raise SystemExit(f"unknown backend {name!r} (use pca9685, gpio or mock)")


# --------------------------------------------------------------------------- arm
def atoi(s: str) -> int:
    """Parse like C's atoi(): leading spaces, optional sign, digits; else 0."""
    s = s.lstrip()
    i = 1 if s[:1] in "+-" else 0
    j = i
    while j < len(s) and s[j].isdigit():
        j += 1
    return int(s[:j]) if j > i else 0


class Arm:
    def __init__(self, backend, joints: dict, min_us: int, max_us: int):
        self.backend = backend
        self.joints = {}
        self.lock = threading.Lock()
        for letter, j in joints.items():
            letter = letter.upper()
            if len(letter) != 1 or not letter.isalpha():
                raise SystemExit(f"joint name {letter!r} must be a single letter")
            j = {
                "channel": int(j["channel"]),
                "min": int(j.get("min", 0)),
                "max": int(j.get("max", 180)),
                "boot": int(j.get("boot", j.get("max", 90))),
            } | {k: int(j.get(k, d)) for k, d in (("min_us", min_us), ("max_us", max_us))}
            if not 0 <= j["min"] <= j["max"] <= 180:
                raise SystemExit(f"joint {letter}: need 0 <= min <= max <= 180")
            self.joints[letter] = j
            backend.setup(j["channel"], j["min_us"], j["max_us"])
            self._move(letter, j["boot"])

    def _move(self, letter: str, angle: int) -> int:
        j = self.joints[letter]
        angle = min(j["max"], max(j["min"], angle))
        with self.lock:
            self.backend.move(j["channel"], angle)
        return angle

    def handle_line(self, line: str) -> str | None:
        if not line:
            return None
        letter = line[0].upper()
        if letter not in self.joints:
            return f"ERR {line}"
        return f"OK {letter}{self._move(letter, atoi(line[1:]))}"


# --------------------------------------------------------------------------- server
def make_handler(arm: Arm):
    class Handler(socketserver.StreamRequestHandler):
        def setup(self):
            super().setup()
            self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

        def handle(self):
            peer = "%s:%d" % self.client_address[:2]
            print(f"client connected: {peer}", flush=True)
            try:
                self.wfile.write(b"READY\n")
                for raw in self.rfile:
                    line = raw.decode(errors="replace").strip("\r\n")[:LINE_MAX]
                    reply = arm.handle_line(line)
                    if reply:
                        self.wfile.write(reply.encode() + b"\n")
            except (ConnectionResetError, BrokenPipeError):
                pass
            print(f"client disconnected: {peer} (holding position)", flush=True)

    return Handler


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=HERE / "joints.toml")
    ap.add_argument("--backend", choices=("pca9685", "gpio", "mock"), help="override the config's backend")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, help="override the config's TCP port")
    args = ap.parse_args()

    cfg = tomllib.loads(args.config.read_text())
    backend_name = args.backend or cfg.get("backend", "pca9685")
    port = args.port or int(cfg.get("port", 5005))
    if not cfg.get("joints"):
        raise SystemExit(f"{args.config}: no [joints.X] sections")

    arm = Arm(make_backend(backend_name, cfg), cfg["joints"],
              int(cfg.get("min_us", 544)), int(cfg.get("max_us", 2400)))
    with Server((args.host, port), make_handler(arm)) as srv:
        print(f"Servo server ({backend_name}) on {args.host}:{port}, joints {''.join(arm.joints)}", flush=True)
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
