# Hand → Gripper

Webcam hand tracking (Google MediaPipe Hand Landmarker, pretrained) drives the
gripper of the 5-DOF robotic arm: close your hand and the gripper closes, open
it and the gripper opens, with partial positions followed smoothly.

```
Webcam → MediaPipe (21 landmarks) → openness 0..1 → angle → USB serial "G<angle>" → Arduino → servo
```

## How to run

**Try it without the arm:**

```bash
uv run dashboard.py          # then open http://127.0.0.1:8000
```

With no Arduino plugged in, it runs in simulation and shows the angle that would
be sent.

**With the arm:** wire the servo and flash the firmware once (sections 1–2 below).
Then plug the Arduino in over USB and run the same command. It finds
`/dev/ttyACM*` by itself. If you plugged it in after starting, press *Connect*.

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
`sudo usermod -aG uucp $USER`, then log out and back in.

## Web dashboard

```bash
uv run dashboard.py        # then open http://127.0.0.1:8000
```

You get the live camera with the tracked hand, an animated gripper with the angle
being sent, a 20-second history chart (hand openness vs gripper position),
one-click calibration, tuning sliders, a manual mode with a slider, Pause (Space), and
Arduino connect/disconnect.

**No arm yet?** It works without one. When no Arduino is found it runs in
simulation: everything on screen shows exactly what would be sent to the arm. Plug
the Arduino in later and press *Connect*. You don't need to restart.

## Options

| Flag | Default | Meaning |
|---|---|---|
| `--port` | auto | serial port |
| `--camera` | 0 | webcam index |
| `--open-angle` / `--closed-angle` | 150 / 60 | servo angles at open / closed hand |
| `--smoothing` | 0.3 | lower = smoother but slower |
| `--deadband` | 2 | degrees of change before a new command is sent |
| `--dry-run` | off | don't talk to the Arduino |

If no hand is visible, the gripper holds its last position.
