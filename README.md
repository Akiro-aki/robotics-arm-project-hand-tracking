# Hand → Gripper

Webcam hand tracking (Google MediaPipe Hand Landmarker, pretrained) drives the
gripper of the 5-DOF robotic arm: close your hand and the gripper closes, open
it and the gripper opens, with partial positions followed smoothly.

```
Webcam → MediaPipe (21 landmarks) → openness 0..1 → angle ─┬→ WiFi  "G<angle>" → Raspberry Pi → servo
                                                           └→ USB   "G<angle>" → Arduino      → servo
```

The laptop does the camera, tracking and dashboard. The servos are driven by a
**Raspberry Pi over WiFi** (see [Raspberry Pi](#raspberry-pi-servo-controller-over-wifi)),
or by an **Arduino Uno over USB** (sections 1–2). Both speak the same protocol.

## How to run

**Try it without any hardware.** Use two terminals in this folder:

```bash
python3 pi/servo_server.py --backend mock   # terminal 1: stand-in Pi, prints servo moves
uv run dashboard.py --pi 127.0.0.1          # terminal 2: the dashboard, pointed at it
```

Open http://127.0.0.1:8000. Move your hand or the manual slider, and terminal 1
prints lines like `channel 0 -> 95 deg`.

**With the real Pi.** Do the [one-time Pi setup](#raspberry-pi-servo-controller-over-wifi)
first. After that, power on the Pi (its servo server starts on boot) and on the laptop run:

```bash
uv run dashboard.py --pi robotarm.local     # or the Pi's IP: --pi 192.168.1.42
```

You can also start `uv run dashboard.py` with no options, choose
`socket://robotarm.local:5005` in the port list and press *Connect*.

**With the Arduino over USB:** plug it in and run `uv run dashboard.py`. It finds
`/dev/ttyACM*` by itself.

## 1. Wiring (Arduino Uno)

| Gripper servo wire | Connect to |
|---|---|
| Signal (orange/yellow) | Arduino **pin 9** |
| + (red) | External **5–6 V supply, ≥ 3 A** |
| – (brown/black) | Supply **GND**, and also Arduino **GND** (common ground) |

Don't power the servos from the Arduino's 5 V pin: MG996R-class servos pull
2 A+ under load and will reset the board.

## 2. Flash the firmware

Open `arduino/gripper/gripper.ino` in the Arduino IDE → board *Arduino Uno* → Upload.
(Or, with arduino-cli: `arduino-cli compile --upload --fqbn arduino:avr:uno -p /dev/ttyACM0 arduino/gripper`)

**Tune the safe range first.** For the first test, take the horn off the gripper
servo. Open Serial Monitor (115200 baud, "Newline"), send `G90`, then fit the horn
with the jaws half open. Send angles like `G60`, `G150` to find the angle that
just closes the jaws and the one that fully opens them, without straining. Put those in
`GRIP_MIN` / `GRIP_MAX` at the top of the sketch and re-upload.

## 3. Run

```bash
uv sync                                    # once: installs Python 3.12 + deps
uv run hand_control.py --dry-run           # webcam only, no Arduino
uv run hand_control.py                     # auto-detects /dev/ttyACM*
uv run hand_control.py --closed-angle 70 --open-angle 140   # match your GRIP_MIN/MAX
```

Keys in the window: **c** = record "closed" (make a fist), **o** = record "open"
(spread your fingers), **r** = reset calibration, **q** = quit. Calibrate once with c/o;
it's saved to `calibration.json`.

If you see "Permission denied" on the serial port:
`sudo usermod -aG uucp $USER` (`dialout` on Debian/Ubuntu), then log out and back in.

## Raspberry Pi: servo controller over WiFi

The Pi replaces the Arduino. It runs `pi/servo_server.py`, which listens on TCP
port 5005 and speaks the Arduino's protocol (`READY`, `G120` → `OK G120`,
clamped to the safe range). The laptop keeps the webcam, tracking and dashboard.
Tested for a Pi 4; the Pi needs no mediapipe or camera.

### 1. Set up the Pi

Flash **Raspberry Pi OS Lite (64-bit)** with Raspberry Pi Imager. In its settings, set
the hostname to `robotarm`, your WiFi, user `pi`, and enable SSH. Then
`ssh pi@robotarm.local`.

### 2. Wire the servo (pick one)

**PCA9685 servo board** (recommended; 16 jitter-free channels, enough for the whole arm):

| PCA9685 | Connect to |
|---|---|
| VCC | Pi **3.3 V** (pin 1) |
| GND | Pi **GND** (pin 6) |
| SDA / SCL | Pi **GPIO2** (pin 3) / **GPIO3** (pin 5) |
| V+ terminal | External **5–6 V supply, ≥ 3 A** (never the Pi's 5 V) |
| Channel 0 | Gripper servo |

Enable I2C: `sudo raspi-config` → *Interface Options* → *I2C*. `sudo i2cdetect -y 1` should show `40`.

**Direct GPIO** (no extra board; 2 channels: GPIO18 and GPIO19):

| Gripper servo wire | Connect to |
|---|---|
| Signal | Pi **GPIO18** (pin 12) |
| + | External **5–6 V supply, ≥ 3 A** |
| – | Supply GND **and** Pi GND (pin 14) |

Add `dtoverlay=pwm-2chan` to `/boot/firmware/config.txt`, reboot, and set
`backend = "gpio"` in `pi/joints.toml`. (This uses the hardware PWM that the
analog audio jack normally uses.)

### 3. Install

```bash
# on the Pi
sudo apt install -y git python3-venv netcat-openbsd
git clone <this repo> ~/hand_gripper            # or: scp -r hand_gripper pi@robotarm.local:
python3 -m venv ~/arm-venv
~/arm-venv/bin/pip install -r ~/hand_gripper/pi/requirements.txt
~/arm-venv/bin/python ~/hand_gripper/pi/servo_server.py      # try it; Ctrl+C to stop
```

### 4. Tune the safe range

With the horn off the gripper servo, and the server running, connect from the laptop:

```bash
nc robotarm.local 5005      # prints READY; type G90, G60, G150 …
```

Fit the horn with the jaws half open at `G90`. Find the angles that just close and
fully open the jaws, then put them in `min` / `max` in `pi/joints.toml`. The Pi
uses the Arduino Servo library's pulse range (544–2400 µs), so angles you already
tuned on the Arduino stay the same.

### 5. Start on boot

```bash
sudo cp ~/hand_gripper/pi/servo-server.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now servo-server
journalctl -u servo-server -f         # logs; restart after editing joints.toml:
sudo systemctl restart servo-server
```

### 6. Drive it from the laptop

```bash
uv run dashboard.py --pi robotarm.local
uv run hand_control.py --pi robotarm.local
```

Or start the dashboard normally, choose `socket://robotarm.local:5005` in the port
list, and press *Connect*. If `robotarm.local` doesn't resolve, use the Pi's IP
address (`--pi 192.168.1.42`).

If the laptop disconnects or loses the hand, the gripper holds its position.
Adding a joint is one `[joints.X]` section in `pi/joints.toml`, and it is commanded with `X<angle>`.

**No hardware?** `python3 pi/servo_server.py --backend mock` runs the server on any
computer and prints the moves. Point the dashboard at it with `--pi 127.0.0.1`.

## Web dashboard

```bash
uv run dashboard.py        # then open http://127.0.0.1:8000
```

You get the live camera with the tracked hand, an animated gripper with the angle
being sent, a 20-second history chart (hand openness vs gripper position),
one-click calibration, tuning sliders, a manual mode with a slider, Pause (Space), and
arm connect/disconnect (Raspberry Pi or Arduino).

**No arm yet?** It works without one. When no Arduino is found it runs in
simulation: everything on screen shows exactly what would be sent to the arm. Plug
the Arduino in later and press *Connect*. You don't need to restart.

## Options

| Flag | Default | Meaning |
|---|---|---|
| `--port` | auto | serial port, or `socket://host:5005` |
| `--pi` | — | Raspberry Pi servo server, e.g. `robotarm.local` (port 5005) |
| `--camera` | 0 | webcam index |
| `--open-angle` / `--closed-angle` | 150 / 60 | servo angles at open / closed hand |
| `--smoothing` | 0.3 | lower = smoother but slower |
| `--deadband` | 2 | degrees of change before a new command is sent |
| `--dry-run` | off | don't talk to the Arduino or Pi |

If no hand is visible, the gripper holds its last position.
