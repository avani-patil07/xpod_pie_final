"""
Wave motion: one leg lifts up like an arm and swings side to side, the other five stay planted.

The motion is planned in JOINT space (hip, femur, knee) and turned into foot positions with FK,
so every frame is reachable by construction and still goes through Robot.set_feet (IK + servo
limit checks) like the gait does.
"""

import numpy as np
from calibration import LENGTHS, thetas_to_servo
from gait import smoothen

WAVE_LEG = 2  # default waving leg (2 = front right, 3 = front left)

# raised "arm" pose, kinematic angles in degrees
RAISE_FEMUR_DEG = 60  # femur up (servo 90 - 60 = 30)
RAISE_KNEE_DEG = -2  # tibia ends up ~10 deg above horizontal
SWING_DEG = 25  # hip (coxa) swing each side of straight out

# timing, seconds
RAISE_TIME = 0.8  # home -> raised
WAVE_COUNT = 3  # full left-right-left swings
WAVE_PERIOD = 0.7  # seconds per swing
LOWER_TIME = 0.8  # raised -> home


class Wave:
    """
    Timed wave sequence. feet_at(t) gives all six feet (body frame) t seconds after the start;
    t >= duration means the sequence is done and the robot is back home.
    """

    def __init__(self, kin, leg_id=WAVE_LEG):
        if leg_id not in range(1, 7):
            raise ValueError(f"wave leg must be 1-6, got {leg_id}")
        self.kin = kin
        self.leg_id = leg_id
        self.home_body = kin.leg_xyz_home_in_body.astype(float)
        self.home = np.array(kin.home_angles, dtype=float)
        self.raised = np.radians([0.0, RAISE_FEMUR_DEG, RAISE_KNEE_DEG])
        self.swing = np.radians(SWING_DEG)

        self.wave_time = WAVE_COUNT * WAVE_PERIOD
        self.duration = RAISE_TIME + self.wave_time + LOWER_TIME

        # servo angles are linear in the joint angles, so checking the extremes covers every frame.
        # Also run the pose through FK -> IK, the way Robot.set_feet will: a fully straight knee
        # (RAISE_KNEE_DEG = 0) is at the edge of reach and rounding makes IK reject it.
        for hip in (-self.swing, self.swing):
            angles = self.raised + [hip, 0, 0]
            back = kin.IK(*kin.FK(*angles))
            if thetas_to_servo(leg_id, angles) is None or back is None or thetas_to_servo(leg_id, back) is None:
                raise ValueError("wave pose is outside the servo limits or fully stretched; "
                                 "adjust the RAISE_/SWING_ constants (knee must be bent at least ~1 deg)")

    def leg_angles(self, t):
        """joint angles (radians) of the waving leg at time t"""
        if t < RAISE_TIME:
            return self.home + (self.raised - self.home) * smoothen(t / RAISE_TIME)
        t -= RAISE_TIME
        if t < self.wave_time:
            hip = self.swing * np.sin(2 * np.pi * t / WAVE_PERIOD)  # starts and ends at 0
            return self.raised + [hip, 0.0, 0.0]
        t -= self.wave_time
        u = min(t / LOWER_TIME, 1.0)
        return self.raised + (self.home - self.raised) * smoothen(u)

    def feet_at(self, t):
        """all six feet in the body frame at time t"""
        feet = self.home_body.copy()
        foot_leg = np.array(self.kin.FK(*self.leg_angles(t)))
        feet[self.leg_id - 1] = self.kin.leg_to_body(self.leg_id, foot_leg)
        return feet


if __name__ == "__main__":
    # dry run: make sure every frame of the wave passes the same checks Robot.set_feet does
    from kinematics import Kinematics

    kin = Kinematics(LENGTHS)
    for leg in range(1, 7):
        wave = Wave(kin, leg)
        bad = 0
        for t in np.arange(0, wave.duration + 0.02, 0.02):
            angles = kin.IK_array(kin.feet_body_to_leg(wave.feet_at(t)))
            if angles is None or any(thetas_to_servo(i + 1, a) is None for i, a in enumerate(angles)):
                bad += 1
        print(f"leg {leg}: {wave.duration:.1f}s, rejected frames: {bad}")
