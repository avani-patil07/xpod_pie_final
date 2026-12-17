"""
Gyro offsets  x, y, z: -66.2, -40.7, 20.1

Accel:
Data normalized to  1000
Soft iron transformation matrix:
 [[ 0.06268748 -0.00334708  0.00120823]
 [-0.00334708  0.05975217  0.0008819 ]
 [ 0.00120823  0.0008819   0.06027415]]
Hard iron bias:
 [[-994.05692197]
 [ 314.80739138]
 [ 258.83413021]]

Mag:
Data normalized to  1000
Soft iron transformation matrix:
 [[ 3.93283234 -0.01223472 -0.0693135 ]
 [-0.01223472  3.74386252 -0.02312276]
 [-0.0693135  -0.02312276  3.46175082]]
Hard iron bias:
 [[-92.70602138]
 [ 38.12359643]
 [  0.24545757]]
"""

from __future__ import print_function
import qwiic_icm20948
import time
import sys
import numpy as np
from ahrs.filters import Mahony as MahonyFilter
import threading

class IMUReader:
    """
    Background ICM-20948 reader.

    Provides:
        roll: hexapod roll (radians)
        pitch: hexapod pitch (radians)
        yaw: heading (degrees)
        roll_rate: hexapod roll angular velocity (rad/s)
        pitch_rate: hexapod pitch angular velocity (rad/s)
        age: age of most recent measurement (seconds)
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._ready_event = threading.Event()

        self._thread = None
        self._error = None

        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0

        self._roll_rate = 0.0
        self._pitch_rate = 0.0

        self._stamp = None

        # Level reference offsets, in radians.
        self._roll_offset = 0.0
        self._pitch_offset = 0.0

    def start(self):
        self._thread = threading.Thread(
            target=self._run,
            daemon=True
        )
        self._thread.start()

        if not self._ready_event.wait(timeout=5.0):
            raise RuntimeError("IMU initialization timed out")

        if self._error is not None:
            raise RuntimeError(
                f"IMU initialization failed: {self._error}"
            )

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

                accel = calibrate_accel(accel_raw)
                gyro = calibrate_gyro(gyro_raw)
                mag = transform_mag(calibrate_mag(mag_raw))

                now = time.monotonic()
                dt = now - previous_time
                previous_time = now

                if dt <= 0:
                    continue

                q_new = mahony.updateMARG(
                    q,
                    gyr=gyro,
                    acc=accel,
                    mag=mag,
                    dt=dt
                )

                if q_new is None or not np.all(np.isfinite(q_new)):
                    continue

                q = q_new

                roll_imu, pitch_imu, yaw = quaternion_to_euler(q)

                # Convert IMU Euler angles into hexapod
                # roll and pitch coordinates.
                #
                # IMU X = forward, Y = left
                # Hex X = right, Y = forward

                roll_hex = -np.radians(pitch_imu)
                pitch_hex = np.radians(roll_imu)

                # Convert gyro measurements to hexapod frame.
                gyro_hex = ahrs_to_hexapod(gyro)

                roll_rate = gyro_hex[0]
                pitch_rate = gyro_hex[1]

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

    def calibrate_level(self, duration=2.0):
        """
        Establish the current orientation as level.

        Keep the robot stationary and physically level while
        this function runs.
        """

        readings = []
        start = time.monotonic()

        while time.monotonic() - start < duration:

            roll, pitch, yaw, rr, pr, age = self.get_orientation()

            if age < 0.1:
                readings.append([roll, pitch])

            time.sleep(0.02)

        if len(readings) < 10:
            raise RuntimeError("Not enough valid IMU readings")

        offsets = np.mean(readings, axis=0)

        self._roll_offset = offsets[0]
        self._pitch_offset = offsets[1]

        print(
            "IMU level reference established: "
            f"roll={np.degrees(offsets[0]):.2f}°, "
            f"pitch={np.degrees(offsets[1]):.2f}°"
        )

    def get_orientation(self):

        with self._lock:

            if self._stamp is None:
                raise RuntimeError("No IMU measurements available")

            age = time.monotonic() - self._stamp

            return (
                self._roll - self._roll_offset,
                self._pitch - self._pitch_offset,
                self._yaw,
                self._roll_rate,
                self._pitch_rate,
                age
            )

    def close(self):

        self._stop_event.set()

        if self._thread is not None:
            self._thread.join(timeout=2.0)
