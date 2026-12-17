
"""
ICM-20948 IMU interface for hexapod.

Provides:
    - Accelerometer, gyroscope and magnetometer calibration
    - Mahony AHRS orientation estimation
    - IMU-to-hexapod coordinate transformation
    - Background IMUReader class for robot balancing
    - Standalone run_imu() diagnostic mode
"""

import time
import threading
import numpy as np
import qwiic_icm20948

from ahrs.filters import Mahony as MahonyFilter


# ============================================================
# CONFIGURATION
# ============================================================

PRINT_INTERVAL = 0.1

MAHONY_SAMPLE_RATE = 33.33

MAHONY_KP = 1.0
MAHONY_KI = 1e-10

# Boston magnetic declination: 13.9 degrees west
MAG_DECLINATION = -13.9

GYRO_SENSITIVITY = 131
GYRO_SCALE = np.pi / (180 * GYRO_SENSITIVITY)


# ============================================================
# CALIBRATION
# ============================================================

GYRO_BIAS = np.array([-66.2, -40.7, 20.1])

ACCEL_BIAS = np.array([
    -994.05692197,
    314.80739138,
    258.83413021
])

ACCEL_MATRIX = np.array([
    [0.06268748, -0.00334708, 0.00120823],
    [-0.00334708, 0.05975217, 0.00088190],
    [0.00120823, 0.00088190, 0.06027415]
])

MAG_BIAS = np.array([
    -92.70602138,
    38.12359643,
    0.24545757
])

MAG_MATRIX = np.array([
    [3.93283234, -0.01223472, -0.06931350],
    [-0.01223472, 3.74386252, -0.02312276],
    [-0.06931350, -0.02312276, 3.46175082]
])


# ============================================================
# COORDINATE TRANSFORMATIONS
# ============================================================

# IMU:
# X = Forward
# Y = Left
# Z = Up
#
# Hexapod:
# X = Right
# Y = Forward
# Z = Up

AHRS_TO_HEX = np.array([
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
    [0.0,  0.0, 1.0]
])


def ahrs_to_hexapod(v):
    return AHRS_TO_HEX @ v


# ============================================================
# SENSOR CALIBRATION FUNCTIONS
# ============================================================

def normalize(vector):

    magnitude = np.linalg.norm(vector)

    if magnitude < 1e-12:
        raise ValueError("Cannot normalize zero-length vector")

    return vector / magnitude


def calibrate_accel(raw):

    return normalize(
        ACCEL_MATRIX @ (raw - ACCEL_BIAS)
    )


def calibrate_mag(raw):

    return normalize(
        MAG_MATRIX @ (raw - MAG_BIAS)
    )


def calibrate_gyro(raw):

    return (raw - GYRO_BIAS) * GYRO_SCALE


def transform_mag(mag):
    """
    Match magnetometer coordinate system to NWU.
    """

    mag = mag.copy()

    mag[1] *= -1.0
    mag[2] *= -1.0

    return mag


# ============================================================
# ORIENTATION FUNCTIONS
# ============================================================

def get_gravity_vector(q):
    """
    Estimated Up vector in IMU coordinates.

    Quaternion order: [w, x, y, z].
    """

    w, x, y, z = q

    return np.array([
        2.0 * (x*z - w*y),
        2.0 * (w*x + y*z),
        w*w - x*x - y*y + z*z
    ])


def quaternion_to_euler(q):
    """
    Convert scalar-first quaternion [w, x, y, z]
    to roll, pitch and yaw in degrees.

    Magnetic declination is applied once.
    """

    w, x, y, z = q

    roll = np.arctan2(
        2.0 * (w*x + y*z),
        1.0 - 2.0 * (x*x + y*y)
    )

    pitch_argument = 2.0 * (w*y - z*x)

    pitch = np.arcsin(
        np.clip(pitch_argument, -1.0, 1.0)
    )

    yaw = np.arctan2(
        2.0 * (w*z + x*y),
        1.0 - 2.0 * (y*y + z*z)
    )

    roll = np.degrees(roll)
    pitch = np.degrees(pitch)
    yaw = (np.degrees(yaw) + MAG_DECLINATION) % 360.0

    return roll, pitch, yaw


# ============================================================
# IMU READER CLASS
# ============================================================

class IMUReader:
    """
    Runs the IMU in a background thread.

    get_orientation() returns:

        roll       : hexapod roll, radians
        pitch      : hexapod pitch, radians
        yaw        : heading, degrees
        roll_rate  : hexapod roll angular velocity, rad/s
        pitch_rate : hexapod pitch angular velocity, rad/s
        age        : measurement age, seconds

    The robot controller can read these values without
    blocking its main loop.
    """

    def __init__(self):

        self._lock = threading.Lock()

        self._stop_event = threading.Event()
        self._ready_event = threading.Event()

        self._thread = None

        self._error = None

        # Latest measurements
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0

        self._roll_rate = 0.0
        self._pitch_rate = 0.0

        self._stamp = None

        # Level reference offsets
        self._roll_offset = 0.0
        self._pitch_offset = 0.0

    # --------------------------------------------------------
    # START
    # --------------------------------------------------------

    def start(self):

        if self._thread is not None:
            raise RuntimeError("IMU already started")

        self._thread = threading.Thread(
            target=self._run,
            daemon=True
        )

        self._thread.start()

        if not self._ready_event.wait(timeout=5.0):
            self.close()
            raise RuntimeError("IMU initialization timed out")

        if self._error is not None:
            raise RuntimeError(
                f"IMU initialization failed: {self._error}"
            )

    # --------------------------------------------------------
    # BACKGROUND SENSOR LOOP
    # --------------------------------------------------------

    def _run(self):

        try:

            IMU = qwiic_icm20948.QwiicIcm20948()

            if not IMU.connected:
                raise RuntimeError("ICM-20948 not connected")

            IMU.begin()

            mahony = MahonyFilter(
                frequency=MAHONY_SAMPLE_RATE,
                k_P=MAHONY_KP,
                k_I=MAHONY_KI
            )

            q = np.array([1.0, 0.0, 0.0, 0.0])

            previous_time = time.monotonic()

            self._ready_event.set()

            while not self._stop_event.is_set():

                if not IMU.dataReady():
                    time.sleep(0.001)
                    continue

                IMU.getAgmt()

                # ----------------------------------------
                # Read raw sensor measurements
                # ----------------------------------------

                accel_raw = np.array([
                    IMU.axRaw,
                    IMU.ayRaw,
                    IMU.azRaw
                ], dtype=float)

                gyro_raw = np.array([
                    IMU.gxRaw,
                    IMU.gyRaw,
                    IMU.gzRaw
                ], dtype=float)

                mag_raw = np.array([
                    IMU.mxRaw,
                    IMU.myRaw,
                    IMU.mzRaw
                ], dtype=float)

                # ----------------------------------------
                # Calibrate sensors
                # ----------------------------------------

                accel = calibrate_accel(accel_raw)

                gyro = calibrate_gyro(gyro_raw)

                mag = transform_mag(
                    calibrate_mag(mag_raw)
                )

                # ----------------------------------------
                # Calculate timestep
                # ----------------------------------------

                now = time.monotonic()

                dt = now - previous_time

                previous_time = now

                if dt <= 0.0:
                    continue

                # ----------------------------------------
                # Mahony AHRS
                # ----------------------------------------

                q_new = mahony.updateMARG(
                    q,
                    gyr=gyro,
                    acc=accel,
                    mag=mag,
                    dt=dt
                )

                if q_new is None:
                    continue

                if not np.all(np.isfinite(q_new)):
                    continue

                q = q_new

                # ----------------------------------------
                # Extract Euler angles
                # ----------------------------------------

                roll_imu, pitch_imu, yaw = quaternion_to_euler(q)

                # ----------------------------------------
                # Convert to hexapod coordinates
                # ----------------------------------------

                # Small-angle Euler mapping for the
                # stated IMU and hexapod coordinate frames.
                roll_hex = -np.radians(pitch_imu)
                pitch_hex = np.radians(roll_imu)

                gyro_hex = ahrs_to_hexapod(gyro)

                roll_rate = gyro_hex[0]
                pitch_rate = gyro_hex[1]

                # ----------------------------------------
                # Store measurements safely
                # ----------------------------------------

                with self._lock:

                    self._roll = roll_hex
                    self._pitch = pitch_hex
                    self._yaw = yaw

                    self._roll_rate = roll_rate
                    self._pitch_rate = pitch_rate

                    self._stamp = now

        except Exception as exc:

            self._error = exc

        finally:

            self._ready_event.set()

    # --------------------------------------------------------
    # LEVEL CALIBRATION
    # --------------------------------------------------------

    def calibrate_level(self, duration=2.0):
        """
        Establish the current orientation as level.

        The robot must be stationary in its desired
        neutral standing position.
        """

        readings = []

        start = time.monotonic()

        while time.monotonic() - start < duration:

            if self._error is not None:
                raise RuntimeError(
                    f"IMU error: {self._error}"
                )

            roll, pitch, yaw, rr, pr, age = (
                self.get_orientation()
            )

            if age < 0.1:
                readings.append([roll, pitch])

            time.sleep(0.02)

        if len(readings) < 10:
            raise RuntimeError(
                "Not enough valid IMU readings for calibration"
            )

        offsets = np.mean(readings, axis=0)

        self._roll_offset = offsets[0]
        self._pitch_offset = offsets[1]

        print(
            "IMU level reference established: "
            f"roll={np.degrees(offsets[0]):.2f}°, "
            f"pitch={np.degrees(offsets[1]):.2f}°"
        )

    # --------------------------------------------------------
    # GET ORIENTATION
    # --------------------------------------------------------

    def get_orientation(self):
        """
        Returns the latest measurements.

        Raises an exception if the IMU has failed.
        """

        if self._error is not None:
            raise RuntimeError(
                f"IMU error: {self._error}"
            )

        with self._lock:

            if self._stamp is None:
                raise RuntimeError(
                    "No IMU measurements available"
                )

            age = time.monotonic() - self._stamp

            return (
                self._roll - self._roll_offset,
                self._pitch - self._pitch_offset,
                self._yaw,
                self._roll_rate,
                self._pitch_rate,
                age
            )

    # --------------------------------------------------------
    # STOP
    # --------------------------------------------------------

    def close(self):

        self._stop_event.set()

        if self._thread is not None:
            self._thread.join(timeout=2.0)


# ============================================================
# STANDALONE IMU DIAGNOSTIC
# ============================================================

def run_imu():

    print("\nICM-20948 Hexapod AHRS")
    print("======================")

    imu = IMUReader()

    try:

        imu.start()

        print("IMU initialized.")
        print("Starting AHRS...\n")

        previous_print = 0.0

        while True:

            roll, pitch, yaw, rr, pr, age = (
                imu.get_orientation()
            )

            now = time.monotonic()

            if now - previous_print >= PRINT_INTERVAL:

                print(
                    f"Roll: {np.degrees(roll):+7.2f}° | "
                    f"Pitch: {np.degrees(pitch):+7.2f}° | "
                    f"Yaw: {yaw:7.2f}° | "
                    f"Age: {age:.3f}s"
                )

                previous_print = now

            time.sleep(0.01)

    except KeyboardInterrupt:

        print("\nStopping IMU.")

    finally:

        imu.close()

        print("AHRS terminated.")


if __name__ == "__main__":
    run_imu()
