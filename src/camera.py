"""Fixed camera geometry shared by synthetic data and USD export."""

import numpy as np
from scipy.spatial.transform import Rotation

from robot import pose


def fixed_camera(camera):
    eye = np.asarray(camera["position_base_m"])
    forward = np.asarray(camera["target_base_m"]) - eye
    distance = np.linalg.norm(forward)
    if distance < 1e-9:
        raise ValueError("Camera position and target must be distinct")
    forward /= distance
    right = np.cross(forward, camera.get("image_up_base", [0, 0, 1]))
    right_norm = np.linalg.norm(right)
    if right_norm < 1e-9:
        raise ValueError("image_up_base must not be parallel to the camera viewing direction")
    right /= right_norm
    down = np.cross(forward, right)
    return pose(eye, Rotation.from_matrix(np.column_stack((right, down, forward))))


def frustum_mask(points, camera):
    """Test camera-frame points against the configured pinhole image bounds."""
    width, height = camera["resolution_px"]
    focal = width * camera["focal_length_mm"] / camera["horizontal_aperture_mm"]
    depth = points[:, 2]
    return (
        (depth > 0)
        & (np.abs(points[:, 0]) * focal < width * depth / 2)
        & (np.abs(points[:, 1]) * focal < height * depth / 2)
    )
