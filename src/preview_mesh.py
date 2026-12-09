"""CPU depth rendering for the synthetic calibration camera preview."""

import numpy as np

from robot import transform


def draw_mesh(image, depth, faces, camera_from_base, intrinsics, color):
    camera_faces = transform(camera_from_base, faces)
    visible = np.all(camera_faces[:, :, 2] > .01, axis=1)
    faces, camera_faces = faces[visible], camera_faces[visible]
    reciprocal_depth = 1 / camera_faces[:, :, 2]
    pixels = (camera_faces @ intrinsics.T)[:, :, :2] * reciprocal_depth[:, :, None]
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    light = np.array([-.32, -.36, .87])
    brightness = .56 + .44 * np.maximum(0, normals @ light / np.maximum(lengths, 1e-15))
    height, width = depth.shape
    xmin, ymin = np.maximum(0, np.floor(pixels.min(axis=1))).astype(int).T
    xmax, ymax = np.minimum([width - 1, height - 1], np.ceil(pixels.max(axis=1))).astype(int).T
    for index in np.flatnonzero((xmin <= xmax) & (ymin <= ymax) & (lengths > 1e-15)):
        (ax, ay), (bx, by), (cx, cy) = pixels[index]
        determinant = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(determinant) < 1e-8:
            continue
        x = np.arange(xmin[index], xmax[index] + 1)[None, :] + .5
        y = np.arange(ymin[index], ymax[index] + 1)[:, None] + .5
        a = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / determinant
        b = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / determinant
        c = 1 - a - b
        z = 1 / np.maximum(a * reciprocal_depth[index, 0] + b * reciprocal_depth[index, 1]
                           + c * reciprocal_depth[index, 2], 1e-10)
        box = np.s_[ymin[index]:ymax[index] + 1, xmin[index]:xmax[index] + 1]
        shown = (a >= 0) & (b >= 0) & (c >= 0) & (z < depth[box])
        depth[box][shown] = z[shown]
        image[box][shown] = np.asarray(color) * brightness[index]
