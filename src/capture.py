"""Retain a uniquely named camera-view image beside each calibration result."""

import os
from pathlib import Path
from tempfile import mkstemp

import numpy as np
from PIL import Image, ImageDraw

from camera import frustum_mask


def capture_path(result, suffix):
    result.parent.mkdir(parents=True, exist_ok=True)
    descriptor, filename = mkstemp(
        prefix=f"{result.stem}_{suffix}_", suffix=".png", dir=result.parent,
    )
    os.close(descriptor)
    return Path(filename)


def save_cloud_view(result, points, camera):
    width, height = camera["resolution_px"]
    focal = width * camera["focal_length_mm"] / camera["horizontal_aperture_mm"]
    visible = points[frustum_mask(points, camera)]
    pixels = visible[:, :2] / visible[:, 2, None] * focal + np.array([width, height]) / 2
    image = Image.new("RGB", (width, height), (26, 31, 35))
    draw = ImageDraw.Draw(image)
    for x, y in pixels:
        draw.ellipse((x - 1, y - 1, x + 1, y + 1), fill=(107, 211, 190))
    draw.text((8, 8), "Training frame 1 - camera point cloud", fill=(242, 243, 245))
    path = capture_path(result, "camera")
    image.save(path)
    return path
