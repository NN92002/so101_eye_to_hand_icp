"""Fixed camera geometry shared by synthetic data and USD export."""

import numpy as np
from scipy.spatial.transform import Rotation

from robot import pose


def fixed_camera(camera):
    eye = np.asarray(camera["position_base_m"])
    forward = np.asarray(camera["target_base_m"]) - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    return pose(eye, Rotation.from_matrix(np.column_stack((right, down, forward))))
