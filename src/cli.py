import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from calibration import calibrate, evaluate
from camera import fixed_camera, frustum_mask
from capture import save_cloud_view
from robot import ROOT, Robot, transform


def synthetic_initial_pose(config):
    matrix = fixed_camera(config["fixed_camera"])
    offsets = config["initial_guess"]
    rotation = Rotation.from_euler("xyz", offsets["rotation_offset_base_rpy_deg"], degrees=True)
    matrix[:3, :3] = rotation.as_matrix() @ matrix[:3, :3]
    matrix[:3, 3] += offsets["translation_offset_base_m"]
    return matrix


def generate(config, path, crop_to_camera=False, joint_poses=None):
    rng = np.random.default_rng(config["seed"])
    robot = Robot()
    model_samples = robot.sample(rng, config["samples_per_link"])
    truth = fixed_camera(config["fixed_camera"])
    camera_from_base = np.linalg.inv(truth)
    camera, model, positions = [], [], []
    frame_count = config["train_frames"] + config["test_frames"]
    joint_names = list(robot.movable)
    if joint_poses is not None:
        with np.load(joint_poses, allow_pickle=False) as data:
            names = data["joint_names"].tolist()
            ordered_poses = data["joint_positions_rad"]
        if (len(names) != len(joint_names) or set(names) != set(joint_names)
                or ordered_poses.shape != (frame_count, len(joint_names))
                or not np.isfinite(ordered_poses).all()):
            raise ValueError("Joint pose archive must match the configured frame count and SO-101 joints")
        ordered_poses = ordered_poses[:, [names.index(name) for name in joint_names]]
    for index in range(frame_count):
        if joint_poses is None:
            angles = {joint: rng.uniform(low * 0.45, high * 0.45) for joint, (low, high) in robot.movable.items()}
        else:
            angles = dict(zip(joint_names, ordered_poses[index]))
        poses = robot.link_poses(angles)
        reference = np.concatenate([transform(poses[name], points) for name, points in model_samples.items()])
        observed_samples = robot.sample(rng, config["samples_per_link"])
        observed_base = np.concatenate([transform(poses[name], points) for name, points in observed_samples.items()])
        observed = transform(camera_from_base, observed_base)
        observed += rng.normal(0, config["noise_std_m"], observed.shape)
        outlier_count = int(len(observed) * config["outlier_fraction"])
        outliers = rng.choice(len(observed), outlier_count, replace=False)
        observed[outliers] = rng.uniform(observed.min(0) - 0.1, observed.max(0) + 0.1, (outlier_count, 3))
        if crop_to_camera:
            observed = observed[frustum_mask(observed, config["fixed_camera"])]
        camera.append(rng.permutation(observed))
        model.append(reference)
        positions.append(list(angles.values()))
    if crop_to_camera:
        # Keep the rectangular NPZ format without biasing which points survive.
        point_count = min(map(len, camera))
        if point_count < 3:
            raise ValueError("At least one pose has too few points in the camera view")
        camera = [frame[:point_count] for frame in camera]
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        path, camera_points_m=camera, model_points_base_m=model, T_base_camera_truth=truth,
        joint_names=list(robot.movable), joint_positions_rad=positions,
        cropped_to_camera=crop_to_camera,
    )


def digest(path):
    with path.open("rb") as stream:
        checksum = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(block)
    return checksum.hexdigest()


def write_json(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    content = json.dumps(document, indent=2, allow_nan=False) + "\n"
    path.write_text(content)
    print(content, end="")


def main():
    parser = argparse.ArgumentParser(description="SO-101 targetless eye-to-hand ICP")
    parser.add_argument("command", choices=["generate", "calibrate", "evaluate"])
    parser.add_argument("--config", type=Path, default=ROOT / "configs/default.yaml")
    parser.add_argument("--dataset", type=Path, default=ROOT / "datasets/synthetic.npz")
    parser.add_argument("--result", type=Path, default=ROOT / "results/calibration.json")
    parser.add_argument("--report", type=Path, default=ROOT / "results/evaluation.json")
    parser.add_argument("--crop-to-camera", action="store_true", help="Crop synthetic observations to the configured image")
    parser.add_argument("--joint-poses", type=Path, help="Use archived SO-101 joint positions when generating data")
    args = parser.parse_args()
    if (args.crop_to_camera or args.joint_poses) and args.command != "generate":
        parser.error("--crop-to-camera and --joint-poses apply only when generating data")
    config = yaml.safe_load(args.config.read_text())
    if args.command == "generate":
        if args.dataset.suffix != ".npz":
            parser.error("--dataset must end in .npz")
        generate(config, args.dataset, args.crop_to_camera, args.joint_poses)
        print(args.dataset)
        return
    with np.load(args.dataset, allow_pickle=False) as data:
        camera, model = data["camera_points_m"], data["model_points_base_m"]
        truth = data.get("T_base_camera_truth")
    for frames in (camera, model):
        if frames.ndim != 3 or frames.shape[2] != 3 or frames.shape[1] < 3 or not np.isfinite(frames).all():
            parser.error("Point clouds must be finite arrays of shape (frames, points, 3)")
    split = config["train_frames"]
    if len(camera) != len(model) or not 0 < split < len(camera):
        parser.error("Camera and model frame counts must match and leave at least one held-out frame")
    options = config["icp"]
    if options["max_iterations"] < 1 or not 0 < options["trim_fraction"] <= 1 or options["max_distance_m"] <= 0:
        parser.error("Invalid ICP iteration count, trim fraction or distance threshold")
    dataset_hash = digest(args.dataset)
    if args.command == "calibrate":
        initial = synthetic_initial_pose(config)
        preview = save_cloud_view(args.result, camera[0], config["fixed_camera"])
        print(f"Camera preview: {preview}", file=sys.stderr)
        matrix, status = calibrate(camera[:split], model[:split], initial, options)
        write_json(args.result, {
            "T_base_camera": matrix.tolist(), "T_base_camera_initial": initial.tolist(),
            "dataset_sha256": dataset_hash, "train_frames": split,
            "camera_preview": preview.name, "camera_preview_frame": 0, **status,
        })
        return
    result = json.loads(args.result.read_text())
    if result["dataset_sha256"] != dataset_hash or result["train_frames"] != split:
        parser.error("Result was produced using a different dataset or training split")
    matrix = np.asarray(result["T_base_camera"])
    initial = np.asarray(result["T_base_camera_initial"])
    threshold = options["max_distance_m"]
    report = {
        "held_out_frames": len(camera) - split,
        "initial": evaluate(camera[split:], model[split:], initial, threshold),
        "calibrated": evaluate(camera[split:], model[split:], matrix, threshold),
    }
    if truth is not None:
        report["truth_error"] = {
            "translation_m": float(np.linalg.norm(matrix[:3, 3] - truth[:3, 3])),
            "rotation_deg": float(np.degrees(Rotation.from_matrix(matrix[:3, :3] @ truth[:3, :3].T).magnitude())),
        }
    write_json(args.report, report)


if __name__ == "__main__":
    main()
