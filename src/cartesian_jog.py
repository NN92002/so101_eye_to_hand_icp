"""Shared SO-101 Cartesian jog solver and keyboard bindings."""

import numpy as np
from scipy.optimize import least_squares

TOOL = "gripper_frame_link"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
MAX_JOINT_STEP_DEG = 3.0
KEYS = {"w": (0, 1), "s": (0, -1), "a": (1, 1), "d": (1, -1),
        "r": (2, 1), "f": (2, -1)}


def position(robot, angles):
    return robot.link_poses(angles, [TOOL])[TOOL][:3, 3]


def jog(robot, angles, axis, distance_m):
    target = position(robot, angles).copy()
    target[axis] += distance_m
    current = np.array([angles[name] for name in JOINTS])
    lower, upper = np.array([robot.movable[name] for name in JOINTS]).T
    step = np.deg2rad(MAX_JOINT_STEP_DEG)
    lower = np.maximum(lower, current - step)
    upper = np.minimum(upper, current + step)
    if np.any(lower >= upper):
        return None

    def residual(candidate):
        updated = {**angles, **dict(zip(JOINTS, candidate))}
        error = position(robot, updated) - target
        return np.r_[error, 0.002 * (candidate - current)]

    result = least_squares(residual, np.clip(current, lower, upper),
                           bounds=(lower, upper), max_nfev=40)
    tolerance_m = min(0.0005, abs(distance_m) * 0.25)
    if np.linalg.norm(result.fun[:3]) > tolerance_m:
        return None
    return dict(zip(JOINTS, result.x))
