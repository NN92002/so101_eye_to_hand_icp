"""Fit one camera-to-base transform across registered robot poses."""

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from robot import transform


def rigid_fit(source, target):
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    u, singular, vt = np.linalg.svd(covariance)
    if singular[1] <= np.finfo(float).eps * singular[0]:
        raise ValueError("Correspondences do not constrain a rigid transform")
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(vt.T @ u.T)
    rotation = vt.T @ correction @ u.T
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = target_center - rotation @ source_center
    return matrix


def calibrate(camera, model, initial, options):
    trees = [cKDTree(frame) for frame in model]
    matrix = initial.copy()
    converged = False
    for iteration in range(1, options["max_iterations"] + 1):
        matched_source, matched_target = [], []
        for observed, reference, tree in zip(camera, model, trees):
            source = transform(matrix, observed)
            distances, indices = tree.query(source)
            valid = np.flatnonzero(distances <= options["max_distance_m"])
            count = int(len(valid) * options["trim_fraction"])
            if count >= 3:
                selected = valid[np.argsort(distances[valid])[:count]]
                matched_source.append(source[selected])
                matched_target.append(reference[indices[selected]])
        if not matched_source:
            raise ValueError("ICP found too few correspondences within the distance threshold")
        update = rigid_fit(np.concatenate(matched_source), np.concatenate(matched_target))
        matrix = update @ matrix
        translation = np.linalg.norm(update[:3, 3])
        rotation = Rotation.from_matrix(update[:3, :3]).magnitude()
        if translation < options["tolerance_m"] and rotation < options["tolerance_rad"]:
            converged = True
            break
    return matrix, {"iterations": iteration, "converged": converged}


def evaluate(camera, model, matrix, threshold):
    distances = np.concatenate([
        cKDTree(reference).query(transform(matrix, observed))[0]
        for observed, reference in zip(camera, model)
    ])
    inliers = distances[distances <= threshold]
    return {
        "median_m": float(np.median(distances)),
        "inlier_fraction": float(len(inliers) / len(distances)),
        "inlier_rmse_m": float(np.sqrt(np.mean(inliers**2))) if len(inliers) else None,
    }
