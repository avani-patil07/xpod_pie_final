
import numpy as np


class PID:
    """
    Attitude controller.

    Input:
        measurement: measured body angle (radians)
        angular_rate: measured angular velocity (rad/s)

    Output:
        desired body angle (radians)
    """

    def __init__(
        self,
        kp,
        ki,
        kd,
        output_limit=np.radians(8),
        integral_limit=np.radians(5)
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.output_limit = output_limit
        self.integral_limit = integral_limit

        self.integral = 0.0

    def update(self, measurement, angular_rate, dt):

        if dt <= 0:
            return 0.0

        # Desired orientation is level (zero radians).
        error = -measurement

        # Integral with anti-windup limiting.
        self.integral += error * dt
        self.integral = np.clip(
            self.integral,
            -self.integral_limit,
            self.integral_limit
        )

        # Derivative on measurement.
        derivative = -angular_rate

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        return float(np.clip(
            output,
            -self.output_limit,
            self.output_limit
        ))

    def reset(self):
        self.integral = 0.0


class BalanceController:
    """
    Independent roll and pitch controllers.

    All angles are in radians.
    """

    def __init__(self):

        self.roll_pid = PID(
            kp=0.5,
            ki=0.0,
            kd=0.05
        )

        self.pitch_pid = PID(
            kp=0.5,
            ki=0.0,
            kd=0.05
        )

    def update(self, roll, pitch, roll_rate, pitch_rate, dt):

        roll_target = self.roll_pid.update(
            roll,
            roll_rate,
            dt
        )

        pitch_target = self.pitch_pid.update(
            pitch,
            pitch_rate,
            dt
        )

        return roll_target, pitch_target

    def reset(self):
        self.roll_pid.reset()
        self.pitch_pid.reset()
