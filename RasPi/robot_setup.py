"""
Definition of the robot
"""
import math as m
import numpy as np
import serial
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import argparse
import threading
import time
import kinematics
from calibration import LENGTHS, thetas_to_servo, GROUND_HIP_HEIGHT, SIT_SETTLE_DEPTH
from gait import Gait, CYCLE_TIME, smoothen
from wave_motion import Wave, WAVE_LEG
from wifi_communication import UDPNode
from imu import IMUReader
from balance import BalanceController

from backends import *

class Robot:
    def __init__(self, kin, backends=(), enforce_servo_limits=True):
        self.kin = kin
        self.backends = list(backends)
        self.enforce_servo_limits = enforce_servo_limits # reject poses a servo can't reach (0-180)
        self.feet = kin.leg_xyz_home_in_body.copy()      # body frame, 6x3
        self.angles = np.zeros((6, 3))                   # radians, kinematic zero

    def set_pose(self, roll=0, pitch=0, yaw=0):
        """Body rotates, feet stay planted at home."""
        return self.set_feet(self.kin.leg_xyz_home_in_body, rpy=(roll, pitch, yaw))

    def set_feet(self, feet_body, rpy=(0, 0, 0), xyz=(0, 0, 0)):
        """
        General entry point (used by the gait): six foot targets in the body frame,
        optionally with the body rotated / shifted. Returns False and changes nothing
        if any leg can't reach or a servo would leave 0-180.
        """
        leg_xyz = self.kin.feet_body_to_leg(feet_body, rpy, xyz)   # 6x3, leg frames
        angles = self.kin.IK_array(leg_xyz)
        if angles is None:
            return False                                 # reject whole pose, don't half-apply
        if self.enforce_servo_limits and any(
                thetas_to_servo(i + 1, a) is None for i, a in enumerate(angles)):
            return False
        self.feet = np.array(feet_body, dtype=float)
        self.angles = angles
        for b in self.backends:
            b.update(self)
        return True

    def close(self):
        for b in self.backends:
            if hasattr(b, "close"):
                b.close()


# ---------------------------------------------------------------------------
# Remote control: [x, y, yaw] arrives over UDP from teleop.py on the laptop
# ---------------------------------------------------------------------------
TICK = 0.005          # seconds between updates (200 per second)
CMD_TIMEOUT = 0.5    # no packet for this long -> robot stops (failsafe)
CMD_SLEW = 3.0       # max change of the command per second (stops the feet jumping)

# body pose: [lean_forward, lean_right, z], driven by the D-pad / IJKL and the height buttons / arrows
LEAN_MAX = np.radians(12)        # tilt while a lean direction is held; springs back to level on release
LEAN_RATE = np.radians(40)       # how fast the tilt eases in and out, rad per second
Z_RATE = 60.0                    # body height change per second while a height input is held, mm
Z_MIN, Z_MAX = -120.0, 40.0      # body height range relative to home, mm (+ = up)
POSE_RATES = np.array([LEAN_RATE, LEAN_RATE, Z_RATE])

# sit mode: body lowered onto the ground (heights are calibrated in calibration.py)
SIT_SLOW_ZONE = 30.0             # within this many mm above ground contact, move slowly
SIT_SLOW_RATE = 15.0             # mm per second near the ground (lowering and lifting off)


class CommandLink:
    """
    Latest teleop packet received over UDP, safe to read from the main loop:
    [x, y, yaw] walking command, [lean_forward, lean_right, z] pose inputs, and the
    wave / sit buttons (turned into one request per press).
    """
    BUTTONS = ("wave", "sit")

    def __init__(self):
        self._lock = threading.Lock()
        self._cmd = np.zeros(3)
        self._pose_in = np.zeros(3)
        self._stamp = -np.inf
        self._held = dict.fromkeys(self.BUTTONS, False)      # button state in the last packet
        self._requests = dict.fromkeys(self.BUTTONS, False)  # set on a 0 -> 1 edge

    def on_message(self, text, addr):
        # packets look like "teleop: x,y,yaw,wave,lean_fwd,lean_right,z,sit" (UDPNode puts the
        # sender name in front). Shorter packets from older teleops (3, 4 or 7 fields) still work.
        try:
            values = [float(v) for v in text.split(":", 1)[1].split(",")]
        except (IndexError, ValueError):
            return                       # ignore anything that isn't a command
        if len(values) not in (3, 4, 7, 8):
            return
        buttons = {"wave": len(values) >= 4 and values[3] > 0.5,
                   "sit": len(values) >= 8 and values[7] > 0.5}
        pose_in = values[4:7] if len(values) >= 7 else [0.0, 0.0, 0.0]
        with self._lock:
            self._cmd = np.array(values[:3])
            self._pose_in = np.clip(pose_in, -1, 1)
            self._stamp = time.monotonic()
            for name, pressed in buttons.items():
                if pressed and not self._held[name]:
                    self._requests[name] = True
                self._held[name] = pressed

    def latest(self):
        """(walking command, pose inputs, seconds since they arrived)"""
        with self._lock:
            return self._cmd.copy(), self._pose_in.copy(), time.monotonic() - self._stamp

    def take_request(self, name):
        """True once per press of button `name`."""
        with self._lock:
            requested, self._requests[name] = self._requests[name], False
            return requested

    def clear_requests(self):
        """Throw away every press made so far (used when a no-input phase ends)."""
        with self._lock:
            self._requests = dict.fromkeys(self.BUTTONS, False)


def controller_to_body(cmd):
    """
    Controller frame (x forward, y left, yaw counter-clockwise)
    -> robot body frame (x right, y front, yaw counter-clockwise).
    """
    x, y, yaw = np.clip(cmd, -1, 1)
    lin = np.hypot(x, y)
    if lin > 1:                          # diagonal on a keyboard would be 1.41
        x, y = x / lin, y / lin
    return np.array([-y, x, yaw])


def pose_to_rpy_xyz(pose):
    """
    [lean_forward, lean_right, z] -> (rpy, xyz) for Robot.set_feet.
    In the body frame (x right, y front) a + rotation about x lifts the nose and a + rotation
    about y drops the right side, so leaning forward is a NEGATIVE x rotation.
    """
    lean_fwd, lean_right, z = pose
    return (-lean_fwd, lean_right, 0.0), (0.0, 0.0, z)


def pose_reachable(kin, feet_body, pose):
    """True if Robot.set_feet would accept these feet with this body pose."""
    angles = kin.IK_array(kin.feet_body_to_leg(feet_body, *pose_to_rpy_xyz(pose)))
    return angles is not None and all(
        thetas_to_servo(i + 1, a) is not None for i, a in enumerate(angles))


def ease_to_home(robot, home_feet, pose, duration=1.0):
    """Blend from the current feet / body pose to the home stance instead of jumping (used on exit)."""
    start_feet, start_pose = robot.feet.copy(), np.array(pose, dtype=float)
    t0 = time.monotonic()
    while True:
        u = min((time.monotonic() - t0) / duration, 1.0)
        s = smoothen(u)
        robot.set_feet(start_feet + (home_feet - start_feet) * s,
                       *pose_to_rpy_xyz(start_pose * (1 - s)))
        if u >= 1.0:
            return
        time.sleep(0.02)


def drive_from_udp(robot, broadcast_ip='255.255.255.255', send_port=5002, listen_port=5001,
                   wave_leg=WAVE_LEG, ground_hip_height=GROUND_HIP_HEIGHT,
                   sit_settle_depth=SIT_SETTLE_DEPTH):
    """
    Walk the robot from UDP commands until Ctrl+C.

    States:
      drive    normal control (walk, lean, height); wave / sit presses start the modes below
      stop     walking ramps to zero, feet return home, body levels (to default height for a
               wave, at the current height for sitting); then -> wave or lowering
      wave     timed Wave sequence, then -> drive (body eases back to the previous height)
      lowering body goes down onto the ground, slowly over the last SIT_SLOW_ZONE mm
      sitting  resting on the ground; a sit press -> rising
      rising   body lifts off slowly, then rises to the height it had before -> drive
    Outside "drive" every command is ignored; the only input accepted is a sit press while
    "sitting". Presses made while busy are thrown away.

    Body pose: lean springs back to level when released; height is incremental and stays put.
    If a pose can't be reached, the pose stops at the last reachable value.
    """
    gait = Gait(robot.kin)
    wave = Wave(robot.kin, wave_leg)
    link = CommandLink()

    # sit heights as body z offsets (pose z); the hips are -z_home = 275 mm up at z = 0
    home_hip_height = -robot.kin.z_home
    z_contact = ground_hip_height - home_hip_height       # body just touching the ground
    z_sit = z_contact - sit_settle_depth                   # resting with the weight on the body
    if not pose_reachable(robot.kin, gait.home_body, [0.0, 0.0, z_sit]):
        raise ValueError(f"Can't lower the hips to {ground_hip_height - sit_settle_depth:.0f} mm "
                         f"above ground (servo / reach limit, about 25 mm at the home stance); "
                         f"raise GROUND_HIP_HEIGHT or reduce SIT_SETTLE_DEPTH")

    def ground_step(z, target, dt):
        """move z toward target; slow within SIT_SLOW_ZONE of the ground"""
        rate = SIT_SLOW_RATE if z < z_contact + SIT_SLOW_ZONE else Z_RATE
        return z + float(np.clip(target - z, -rate * dt, rate * dt))

    node = UDPNode(broadcast_ip, send_port, listen_port, "robot", on_message=link.on_message)
    node.start_listening()

    robot.set_feet(gait.home_body)
    node.broadcast("ready")
    print(f"Listening for commands on UDP port {listen_port}. Ctrl+C to stop.")

    def announce(text):
        print(text)
        node.broadcast(text)

    cmd = np.zeros(3)            # smoothed command actually driving the gait
    pose = np.zeros(3)           # smoothed body pose actually applied [lean_fwd, lean_right, z]
    z_set = 0.0                  # height the user asked for; kept through wave / sit and restored
    phase = 0.0
    state = "drive"
    pending = None               # what "stop" leads to: "wave" or "sit"
    wave_start = 0.0
    last_warn = 0.0
    last = next_tick = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            dt, last = now - last, now

            if state == "drive":
                if link.take_request("wave"):
                    state, pending = "stop", "wave"
                    announce("waving - input ignored until done")
                elif link.take_request("sit"):
                    state, pending = "stop", "sit"
                    announce("sitting down - input ignored")
            elif state == "sitting" and link.take_request("sit"):
                state = "rising"
                announce("standing up - input ignored until done")

            if state == "wave":                       # body is level at default height here
                t = now - wave_start
                ok = robot.set_feet(wave.feet_at(t))
                if t >= wave.duration:
                    state = "drive"
                    link.clear_requests()             # drop presses made during the wave
                    announce("wave done - accepting input")
            elif state in ("lowering", "sitting", "rising"):
                z_target = z_set if state == "rising" else z_sit
                new_pose = np.array([0.0, 0.0, ground_step(pose[2], z_target, dt)])
                ok = robot.set_feet(gait.home_body, *pose_to_rpy_xyz(new_pose))
                if ok:
                    pose = new_pose
                if state == "lowering" and pose[2] == z_sit:
                    state = "sitting"
                    link.clear_requests()             # a press made while lowering must not stand up
                    announce("sitting - press sit again to stand up")
                elif state == "rising" and pose[2] == z_set:
                    state = "drive"
                    link.clear_requests()
                    announce("standing - accepting input")
            else:
                cmd_in, pose_in, age = link.latest()
                live = state == "drive" and age <= CMD_TIMEOUT
                target = controller_to_body(cmd_in) if live else np.zeros(3)
                step = CMD_SLEW * dt
                cmd = cmd + np.clip(target - cmd, -step, step)

                if live:
                    z_set = float(np.clip(z_set + pose_in[2] * Z_RATE * dt, Z_MIN, Z_MAX))
                    pose_target = np.array([pose_in[0] * LEAN_MAX, pose_in[1] * LEAN_MAX, z_set])
                elif state == "stop" and pending == "wave":
                    pose_target = np.zeros(3)         # level at default height for the wave
                else:
                    # sitting prep or link lost: level out, keep the height
                    pose_target = np.array([0.0, 0.0, z_set])
                pose_step = POSE_RATES * dt
                new_pose = pose + np.clip(pose_target - pose, -pose_step, pose_step)

                phase = (phase + dt / CYCLE_TIME) % 1.0
                feet = gait.walk_feet(phase, cmd)     # cmd == 0 gives exactly the home pose

                ok = robot.set_feet(feet, *pose_to_rpy_xyz(new_pose))
                if not ok:
                    # pose limit: keep the last pose that worked instead of moving further
                    ok = robot.set_feet(feet, *pose_to_rpy_xyz(pose))
                    if ok:
                        new_pose = pose
                    else:
                        # even that pose fails with this gait frame: ease toward level/home height
                        new_pose = pose + np.clip(-pose, -pose_step, pose_step)
                        ok = robot.set_feet(feet, *pose_to_rpy_xyz(new_pose))
                    if state == "drive":
                        z_set = new_pose[2]           # don't let the height setpoint run away
                pose = new_pose

                if state == "stop" and not cmd.any() and (pose == pose_target).all():
                    if pending == "wave":
                        state, wave_start = "wave", now
                    else:
                        state = "lowering"

            if not ok and now - last_warn > 1.0:
                last_warn = now
                print("Pose rejected (unreachable / servo limit) - holding last pose")
                node.broadcast("pose rejected")

            next_tick += TICK
            time.sleep(max(0, next_tick - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        if state in ("lowering", "sitting", "rising"):
            print("Stopped near the ground - leaving the body where it is")
        else:
            ease_to_home(robot, gait.home_body, pose)
        robot.close()


def balance_static(robot):
    """
    Static roll/pitch balancing.

    The robot remains in its neutral standing foot configuration.
    The IMU measures body orientation and the PID generates a
    corrective desired body orientation.
    """

    imu = IMUReader()
    balance = BalanceController()

    imu.start()

    try:
        # Establish the neutral standing pose.
        if not robot.set_feet(robot.kin.leg_xyz_home_in_body):
            raise RuntimeError("Cannot reach home pose")

        print("Robot in neutral standing position.")
        print("Keep the robot stationary and level.")

        time.sleep(1.0)

        # Establish IMU zero reference.
        imu.calibrate_level(duration=2.0)

        print("Static balance controller active.")
        print("Press Ctrl+C to stop.")

        TICK = 0.02  # 50 Hz

        last = time.monotonic()
        next_tick = last

        last_print = 0.0

        while True:

            now = time.monotonic()
            dt = now - last
            last = now

            # ------------------------------------
            # 1. Read IMU
            # ------------------------------------

            (
                roll,
                pitch,
                yaw,
                roll_rate,
                pitch_rate,
                age
            ) = imu.get_orientation()

            # Stop updating if IMU measurements become stale.
            if age > 0.2:
                raise RuntimeError(
                    f"IMU data stale ({age:.2f} seconds)"
                )

            # ------------------------------------
            # 2. Calculate desired body orientation
            # ------------------------------------

            roll_target, pitch_target = balance.update(
                roll,
                pitch,
                roll_rate,
                pitch_rate,
                dt
            )

            # ------------------------------------
            # 3. Keep feet in their neutral positions
            # ------------------------------------

            success = robot.set_feet(
                robot.kin.leg_xyz_home_in_body,
                rpy=(
                    roll_target,
                    pitch_target,
                    0.0
                )
            )

            if not success:
                print(
                    "Balance pose rejected - "
                    "holding previous servo position"
                )

            # ------------------------------------
            # 4. Display diagnostic information
            # ------------------------------------

            if now - last_print >= 0.1:

                print(
                    f"Measured: "
                    f"Roll {np.degrees(roll):+6.2f}° | "
                    f"Pitch {np.degrees(pitch):+6.2f}°  "
                    f"Target: "
                    f"Roll {np.degrees(roll_target):+6.2f}° | "
                    f"Pitch {np.degrees(pitch_target):+6.2f}°",
                    end="\r"
                )

                last_print = now

            # ------------------------------------
            # 5. Maintain 50 Hz loop
            # ------------------------------------

            next_tick += TICK
            time.sleep(max(0, next_tick - time.monotonic()))

    except KeyboardInterrupt:
        print("\nStatic balancing stopped.")

    finally:
        imu.close()
        balance.reset()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Hexapod: remote control over UDP (default) or yaw demo")
    parser.add_argument("--port", default="/dev/ttyACM0", help="serial port of the servo controller")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--plot", action="store_true", help="also show the live 3D plot (needs a display)")
    parser.add_argument("--debug", action="store_true", help="print every serial frame that is sent")
    parser.add_argument("--ip", default=None, help="where status replies go (default: 127.0.0.1 with --sim, else broadcast)")
    parser.add_argument("--sim", action="store_true", help="no serial port: show the live 3D plot only (local testing)")
    parser.add_argument("--demo", action="store_true", help="original yaw-wobble demo (no serial, prints only)")
    parser.add_argument("--balance",action="store_true",help="static IMU roll/pitch balancing")
    parser.add_argument("--wave-leg", type=int, default=WAVE_LEG, choices=range(1, 7),
                        help=f"leg that waves on the wave button (default {WAVE_LEG}; 2 = front right, 3 = front left)")
    parser.add_argument("--ground-height", type=float, default=GROUND_HIP_HEIGHT,
                        help=f"sit mode: hip height above ground (mm) at which the body touches the ground "
                             f"(default {GROUND_HIP_HEIGHT:g}, from calibration.py)")
    parser.add_argument("--sit-settle", type=float, default=SIT_SETTLE_DEPTH,
                        help=f"sit mode: mm to lower past ground contact (default {SIT_SETTLE_DEPTH:g})")
    args = parser.parse_args()

    lengths = LENGTHS
    my_kinematics = kinematics.Kinematics(lengths)

    if args.demo:
        my_plotter = PlotBackend(limits=[-300, 300])
        my_serial = SerialBackend(None, 115200, True)
        my_robot = Robot(my_kinematics, backends=[my_serial])

        for i in range(1, 1000):
            my_robot.set_pose(roll=0, pitch=0.0, yaw=1/3*np.sin(2*i / 180 * 2 * np.pi))
            # my_robot.set_pose(roll=0, pitch=0.0, yaw=0)
    else:
        backends = [] if args.sim else [
            SerialBackend(args.port, args.baud, args.debug)
        ]

        if args.plot or args.sim:
            backends.append(PlotBackend(limits=[-300, 300]))

        robot = Robot(my_kinematics, backends=backends)

        if args.balance:
            try:
                balance_static(robot)
            finally:
                robot.close()

        else:
            reply_ip = args.ip or (
                "127.0.0.1" if args.sim else "255.255.255.255"
            )

            drive_from_udp(
                robot,
                broadcast_ip=reply_ip,
                wave_leg=args.wave_leg,
                ground_hip_height=args.ground_height,
                sit_settle_depth=args.sit_settle
            )