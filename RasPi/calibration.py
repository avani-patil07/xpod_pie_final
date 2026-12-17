"""
Shared robot constants and the kinematic-angle -> servo-angle mapping.
Lives in its own module so gait.py, backends.py and robot_setup.py can all use it
without importing each other (robot_setup imports backends, so backends can't import robot_setup).
"""
import numpy as np

LENGTHS = np.array([111.9, 80, 152.4, 203.2])  # radius, coxa, femur, tibia

DEFAULT_CAL = [(90, -1, 0),  # J1 hip straight out at 90
               (90, -1, 0),  # J2 femur horizontal
               (0, -1, 0)]   # J3 knee

CALIBRATION = {leg: list(DEFAULT_CAL) for leg in range(1, 7)}

# Sit-down calibration (sit mode in robot_setup.py). Both values are about the HIP height: the
# height of the coxa/femur joints (the leg-frame origin) above the ground, in mm. Standing at home
# it is 275. The legs can lower the hips to about 25 mm with the feet at the home stance.
# To calibrate: measure the hip height when the body's underside rests on the ground, or start
# high and lower it run by run with  robot_setup.py --ground-height N  until the body just touches.
# Too high only means the body stops above the ground; too low means the feet lift off once the
# body is down, which is harmless on flat ground.
GROUND_HIP_HEIGHT = 60.0   # hip height at which the body's underside just touches flat ground
SIT_SETTLE_DEPTH = 10.0    # lower this much further after contact so the body takes the weight


def thetas_to_servo(leg_id, thetas, clamp=False):
    """
    Kinematic joint angles (radians) -> servo degrees for one leg.

    Returns None if any angle is outside 0-180 (unless clamp=True, which limits
    each angle to 0-180 instead).
    """
    angles = [center + direction * np.degrees(theta) + trim
              for theta, (center, direction, trim) in zip(thetas, CALIBRATION[leg_id])]
    if clamp:
        return [min(180.0, max(0.0, a)) for a in angles]
    if any(a < 0 or a > 180 for a in angles):
        return None
    return angles