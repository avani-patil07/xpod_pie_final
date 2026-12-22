# xpod_pie_final

Control software for a six-legged (hexapod) walking robot. You drive it from a laptop with a keyboard or joystick and watch a live video feed from its camera. It can walk in any direction and turn, lean and raise or lower its body, wave a leg, sit down on the ground and stand back up, and (experimentally) keep itself level using an IMU.

## How it works

```
 LAPTOP                          RASPBERRY PI                         ARDUINO MEGA
 teleop.py  ── UDP :5001 ──▶  RasPi/robot_setup.py  ── USB serial ──▶  arduino/arduino_robot.ino
 (keyboard/joystick)          gait, kinematics, IK,     115200 baud      18 servos (6 legs × 3)
            ◀── UDP :5002 ──  state machine, balance
            ◀── TCP :8485 ──  RasPi/rpi_camera_sender.py (Pi camera, JPEG stream)
```

1. **Laptop:** [teleop.py](teleop.py) reads input through [controller.py](controller.py) and sends a command packet to the Pi 50 times a second. It also shows the camera stream in a window.
2. **Raspberry Pi:** [RasPi/robot_setup.py](RasPi/robot_setup.py) turns the commands into foot positions (gait, body pose, wave, sit). It runs inverse kinematics to get joint angles, converts those to servo degrees, and sends one frame to the Arduino every 5 ms.
3. **Arduino:** [arduino/arduino_robot.ino](arduino/arduino_robot.ino) parses each frame, applies per-servo trim offsets and drives the 18 servos.

If the Pi receives no command for 0.5 s, the robot stops walking and levels out.

## Repository layout

| Path | Runs on | Purpose |
|---|---|---|
| [teleop.py](teleop.py) | Laptop | Main remote control: input → UDP, plus the camera viewer |
| [controller.py](controller.py) | Laptop | Keyboard / joystick input (pygame + `keyboard`) |
| [RasPi/robot_setup.py](RasPi/robot_setup.py) | Pi | **Main robot program**: `Robot` class, UDP drive loop, sit/wave state machine, balance mode |
| [RasPi/kinematics.py](RasPi/kinematics.py) | Pi | Leg forward/inverse kinematics, body ↔ leg frame transforms, roll/pitch/yaw |
| [RasPi/gait.py](RasPi/gait.py) | Pi | Tripod gait generator with omnidirectional walking and turning |
| [RasPi/calibration.py](RasPi/calibration.py) | Pi | Link lengths, mapping from kinematic angles to servo angles, sit heights |
| [RasPi/backends.py](RasPi/backends.py) | Pi / PC | Output targets: `SerialBackend` (Arduino) and `PlotBackend` (live 3D matplotlib view) |
| [RasPi/wave_motion.py](RasPi/wave_motion.py) | Pi | Wave sequence for one leg |
| [RasPi/imu.py](RasPi/imu.py) | Pi | ICM-20948 IMU reader with Mahony AHRS filter |
| [RasPi/balance.py](RasPi/balance.py) | Pi | PID roll/pitch balance controller |
| [RasPi/wifi_communication.py](RasPi/wifi_communication.py) | Both | `UDPNode`: small UDP send/receive helper |
| [RasPi/rpi_camera_sender.py](RasPi/rpi_camera_sender.py) | Pi | Streams the Pi camera as JPEG frames over TCP |
| [RasPi/camera_view.py](RasPi/camera_view.py) | Laptop | Receives and shows the camera stream (used by `teleop.py`, also runs on its own) |
| [RasPi/multi_leg.py](RasPi/multi_leg.py) | Pi / PC | Scripted test: walk a fixed number of steps over serial |
| [RasPi/sim_gait.py](RasPi/sim_gait.py) | PC | Gait in the 3D plot only, no hardware |
| [arduino/arduino_robot.ino](arduino/arduino_robot.ino) | Arduino | **Main firmware**: 18-servo driver with per-servo offsets |
| [arduino/set_servo_angle.ino](arduino/set_servo_angle.ino) | Arduino | Utility: set one servo to an angle typed in the Serial Monitor (for zeroing and calibration) |
| [arduino/_hexapod.ino](arduino/_hexapod.ino), [arduino/_IK.ino](arduino/_IK.ino) | Arduino | Early single-leg IK test sketch (uses old link lengths) |
| [obsolete/](obsolete/) | — | Old prototypes kept for reference; not used |

## Hardware

- **Controller boards:** a Raspberry Pi (runs the robot code; needs Wi-Fi) and an **Arduino Mega**. The servo pins go up to 52, so an Uno will not work.
- **Servos:** 18 hobby servos, 3 per leg (J1 coxa/hip yaw, J2 femur, J3 tibia/knee), driven with 500–2500 µs pulses for 0–180°.
- **Leg geometry** (mm, in [RasPi/calibration.py](RasPi/calibration.py)): body radius 111.9, coxa 80, femur 152.4, tibia 203.2.
- **Pi Camera** (Picamera2) for the video feed.
- **SparkFun ICM-20948** IMU on the Pi's I²C bus (Qwiic). Only balance mode uses it.

### Leg numbering

```
          FRONT (+y)
   Leg 3 ─┐     ┌─ Leg 2
   Leg 4 ─┤ body├─ Leg 1      (+x = right)
   Leg 5 ─┘     └─ Leg 6
```

Legs 1, 3 and 5 form one tripod; legs 2, 4 and 6 form the other.

## Setup

### 1. Arduino

1. Open [arduino/arduino_robot.ino](arduino/arduino_robot.ino) in the Arduino IDE and upload it to the Mega.
   The IDE compiles every `.ino` in a folder into one sketch, and the sketches in `arduino/` each have their own `setup()`/`loop()`. Copy the sketch you want into a folder with the same name (for example `arduino_robot/arduino_robot.ino`) before you open it.
2. Check `LEG_PINS` against your wiring. Use `-1` for a servo that is not connected. Never use pins 0 and 1: they are the USB serial pins.
3. Tune `LEG_OFFSETS` (in degrees) so that every leg sits correctly at the start pose. [arduino/set_servo_angle.ino](arduino/set_servo_angle.ino) can help you find each servo's true zero.

When it starts, the firmware moves every servo to `START_ANGLES` (plus the offsets) and prints `READY`.

### 2. Python environment

Python 3.8 or newer is needed. Install the dependencies on both the laptop and the Pi:

```bash
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

On the Pi, also install the camera library (it is not listed in `requirements.txt`):

```bash
sudo apt install python3-picamera2
```

Notes:
- `RasPi/robot_setup.py` imports the IMU module at startup, so `ahrs` and `sparkfun_qwiic_icm20948` must be installed even if you never use balance mode.
- On Linux, the `keyboard` package needs root to read keys. On the laptop, a joystick or running as administrator/root avoids this.

### 3. Network

The laptop and the Pi must be on the same network.

- Set `TARGET_IP` in [teleop.py](teleop.py) to the Pi's IP address, or pass `--ip` each time you run it.
- Ports: UDP **5001** (laptop → Pi commands), UDP **5002** (Pi → laptop status), TCP **8485** (camera).

## Running the robot

**On the Pi**, start these from inside `RasPi/` (the modules import each other by bare name):

```bash
cd RasPi
python rpi_camera_sender.py &                     # optional: camera stream
python robot_setup.py --port /dev/ttyACM0         # main robot program
```

**On the laptop**, start this from the repository root:

```bash
python teleop.py --ip <pi-ip>
```

Press Ctrl+C in `teleop.py` to send a stop. Press Ctrl+C in `robot_setup.py` to ease the robot back to its home stance (or leave it where it is if it is sitting) and exit.

### `robot_setup.py` options

| Flag | Meaning |
|---|---|
| `--port`, `--baud` | Arduino serial port (default `/dev/ttyACM0`, 115200) |
| `--sim` | No serial port: show the live 3D plot instead (for testing on a PC) |
| `--plot` | Show the 3D plot as well as driving the hardware (needs a display; slow) |
| `--debug` | Print every serial frame |
| `--ip` | Where status replies go (default: broadcast, or `127.0.0.1` with `--sim`) |
| `--balance` | Static IMU balancing instead of remote control |
| `--wave-leg N` | Which leg waves (default 2, front right) |
| `--ground-height MM`, `--sit-settle MM` | Sit-mode calibration (see below) |
| `--demo` | Old yaw-wobble demo (prints only) |

### `teleop.py` options

| Flag | Meaning |
|---|---|
| `--ip` | Pi address (`127.0.0.1` for local testing) |
| `--no-camera` | Don't open the camera window |
| `--cam-ip`, `--cam-port` | Camera stream address (defaults to `--ip`, port 8485) |
| `--cam-rotate DEG` | Rotate the image clockwise (default 180) |

### Testing without hardware

Run both programs on one computer:

```bash
# terminal 1
cd RasPi && python robot_setup.py --sim
# terminal 2
python teleop.py --ip 127.0.0.1 --no-camera
```

Or watch the gait on its own: `cd RasPi && python sim_gait.py`.

## Controls

If no joystick is plugged in, `controller.py` falls back to the keyboard.

| Action | Keyboard | Joystick |
|---|---|---|
| Walk forward / back | `W` / `S` | Stick forward / back |
| Walk left / right | `A` / `D` | Stick left / right |
| Turn left / right | `Q` / `E` | Stick twist (axis 2) |
| Speed | fixed at 50% | Throttle (axis 3) |
| Lean body | `I` `J` `K` `L` | D-pad |
| Raise / lower body | `↑` / `↓` | Buttons 2 / 3 |
| Wave | `F` | Button 1 |
| Sit down / stand up | `R` | Button 0 |

The body springs back to level when you release a lean input. A height change stays until you change it again. While the robot is waving, sitting down or standing up, it ignores all other input.

## Calibration

- **Servo trim:** `LEG_OFFSETS` in [arduino/arduino_robot.ino](arduino/arduino_robot.ino) holds per-servo offsets in degrees. The Arduino also mirrors J1 (`180 - angle`).
- **Kinematic → servo mapping:** `CALIBRATION` in [RasPi/calibration.py](RasPi/calibration.py) gives `(center, direction, trim)` for each joint. A pose is rejected (and the robot holds its last pose) if any servo would leave 0–180°.
- **Home stance:** `x_home`, `z_home` in [RasPi/kinematics.py](RasPi/kinematics.py) (220 mm out, hips 275 mm above the ground).
- **Gait:** `OFFSET`, `LIFT`, `SWING_FRACTION` and `CYCLE_TIME` in [RasPi/gait.py](RasPi/gait.py).
- **Sit height:** `GROUND_HIP_HEIGHT` and `SIT_SETTLE_DEPTH` in [RasPi/calibration.py](RasPi/calibration.py). To find the right value, start high and lower it run by run with `--ground-height N` until the body just touches the ground.
- **IMU:** bias and scale matrices in [RasPi/imu.py](RasPi/imu.py) are specific to one sensor. Re-calibrate them for a different board. `python RasPi/imu.py` prints live roll, pitch and yaw.

## Protocols

**Laptop → Pi (UDP, 50 Hz):**
```
teleop: x,y,yaw,wave,lean_fwd,lean_right,z,sit
```
`x`, `y` and `yaw` are −1 to 1. `wave` and `sit` are 1 while held, and the Pi acts on the 0 → 1 edge. `lean_fwd`, `lean_right` and `z` are −1, 0 or 1.

**Pi → Arduino (serial, 115200 baud, newline-terminated):**
```
L1:a,b,c;L2:a,b,c;L3:a,b,c;L4:a,b,c;L5:a,b,c;L6:a,b,c
```
`a`, `b` and `c` are servo degrees for J1, J2 and J3, with one decimal place.

**Pi → laptop (TCP 8485):** each frame is an 8-byte big-endian length followed by a JPEG image.
