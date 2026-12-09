"""Eye-to-hand calibration with a ChArUco board rigidly mounted on the SO-101 tool."""

import argparse
from pathlib import Path
import subprocess

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

from camera import fixed_camera, frustum_mask
from capture import capture_path
from cli import digest, write_json
from preview_mesh import draw_mesh
from robot import ROOT, Robot, pose, transform

TOOL = "gripper_frame_link"
BOARD_CORNERS = np.array([(x * .025, y * .025, 0) for y in range(1, 4) for x in range(1, 4)])
BOARD_OUTLINE = np.array([(0, 0, 0), (.1, 0, 0), (.1, .1, 0), (0, .1, 0)])


def intrinsics(config):
    width, height = config["resolution_px"]
    focal = width * config["focal_length_mm"] / config["horizontal_aperture_mm"]
    return np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]])


def project(points, matrix):
    return (points @ matrix.T)[..., :2] / points[..., 2:3]


def parameters(matrix):
    return np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]


def unpack(values):
    return pose(values[3:6], Rotation.from_rotvec(values[:3]))


def fit(tool_poses, observations, matrix, camera_initial, split):
    # Initialize the unknown mount using the first observed board pose.
    ok, rotation, translation = cv2.solvePnP(BOARD_CORNERS, observations[0], matrix, None)
    if not ok:
        raise ValueError("Cannot initialize board pose from the first observation")
    mount_initial = np.linalg.inv(tool_poses[0]) @ camera_initial @ pose(
        translation.ravel(), Rotation.from_rotvec(rotation.ravel()),
    )

    def predict(camera, mount, arms):
        mounted = transform(mount, BOARD_CORNERS)
        view = np.linalg.inv(camera)
        return np.array([project(transform(view @ arm, mounted), matrix) for arm in arms])

    def residual(values):
        return (predict(unpack(values[:6]), unpack(values[6:]), tool_poses[:split]) - observations[:split]).ravel()

    result = least_squares(
        residual, np.r_[parameters(camera_initial), parameters(mount_initial)],
        loss="soft_l1", f_scale=1, max_nfev=250,
    )
    if not result.success or np.linalg.matrix_rank(result.jac) < 12:
        raise ValueError("Hand-eye fit failed or the tool poses do not constrain both transforms")
    camera, mount = unpack(result.x[:6]), unpack(result.x[6:])
    errors = np.linalg.norm(predict(camera, mount, tool_poses) - observations, axis=2)
    return camera, mount, errors


def synthetic(config, matrix, count, seed):
    robot = Robot()
    rng = np.random.default_rng(seed)
    truth = fixed_camera(config)
    view = np.linalg.inv(truth)
    home = robot.link_poses(dict.fromkeys(robot.movable, 0.0), [TOOL])[TOOL]
    # Hypothetical gripper mount: at home the board faces up and overlaps the tips.
    mount = np.linalg.inv(home) @ pose(home[:3, 3] + [-.015, -.05, .040], Rotation.identity())
    poses, angles, observations = [], [], []
    for attempt in range(3000):
        joints = dict.fromkeys(robot.movable, 0.0)
        if attempt:
            joints = {name: rng.uniform(low * .65, high * .65) for name, (low, high) in robot.movable.items()}
        arm = robot.link_poses(joints, [TOOL])[TOOL]
        camera_board = view @ arm @ mount
        outline = transform(camera_board, BOARD_OUTLINE)
        toward_camera = -outline.mean(axis=0)
        if camera_board[:3, 2] @ toward_camera < .6 * np.linalg.norm(toward_camera):
            continue
        if not frustum_mask(outline, config).all():
            continue
        pixels = project(transform(camera_board, BOARD_CORNERS), matrix)
        poses.append(arm)
        angles.append(list(joints.values()))
        observations.append(pixels + rng.normal(0, .25, pixels.shape))
        if len(poses) == count:
            return np.asarray(poses), np.asarray(observations), truth, mount, list(robot.movable), angles
    raise ValueError("Insufficient sampled poses keep the mounted board within view")


def save_preview(destination, pdf, config, matrix, camera_from_base, camera_board, angles):
    """Render the robot and mounted PDF at the representative capture pose."""
    robot = Robot()
    png = subprocess.check_output(["pdftoppm", "-r", "220", "-png", "-singlefile", str(pdf)])
    source = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_GRAYSCALE)
    aruco = cv2.aruco
    dictionary = aruco.Dictionary_get(aruco.DICT_4X4_100)
    groups, ids, _ = aruco.detectMarkers(source, dictionary)
    if ids is None or len(set(ids.ravel())) != 8:
        raise ValueError("Expected eight markers in the ChArUco PDF")
    centers = np.float32([group[0].mean(axis=0) for group in groups])
    span = np.ptp(centers, axis=0)
    columns, rows = np.rint(3 * (centers - centers.min(axis=0)) / span).T
    board_xy = np.float32(np.column_stack(((columns + .5) * .025, (3.5 - rows) * .025)))
    mapping, _ = cv2.findHomography(centers, board_xy)
    projection = matrix @ np.column_stack((camera_board[:3, :2], camera_board[:3, 3]))
    width, height = config["resolution_px"]
    scale = 4
    image = cv2.warpPerspective(source, np.diag([scale, scale, 1]) @ projection @ mapping,
                                (width * scale, height * scale), borderValue=255)
    outline = project(transform(camera_board, BOARD_OUTLINE), matrix)
    board_texture = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
    board_mask = np.zeros((height, width), dtype=np.uint8)
    cv2.fillConvexPoly(board_mask, np.rint(outline).astype(np.int32), 255)

    scene = np.full((height, width, 3), (47, 45, 44), dtype=np.uint8)
    scene_depth = np.full((height, width), np.inf)
    table = np.array([[-.19, -.67, .00177], [1.21, -.67, .00177],
                      [1.21, .33, .00177], [-.19, .33, .00177]])
    draw_mesh(scene, scene_depth, table[[[0, 1, 2], [0, 2, 3]], :],
              camera_from_base, matrix, (118, 151, 170))
    links = robot.link_poses(angles)
    for index, (name, mesh) in enumerate(robot.visuals.items()):
        color = [(154, 130, 104), (121, 100, 83)][index % 2]
        draw_mesh(scene, scene_depth, transform(links[name], mesh),
                  camera_from_base, matrix, color)

    # Depth-test the board against the robot, so a link can cover the sheet.
    y, x = np.nonzero(board_mask)
    rays = np.column_stack((x + .5, y + .5, np.ones(len(x)))) @ np.linalg.inv(matrix).T
    normal = camera_board[:3, 2]
    z = (normal @ camera_board[:3, 3]) / (rays @ normal)
    shown = z < scene_depth[y, x]
    scene[y[shown], x[shown]] = board_texture[y[shown], x[shown], None]
    image = scene
    if not cv2.imwrite(str(destination), image):
        raise OSError(f"Unable to write {destination}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "configs/default.yaml")
    parser.add_argument("--pdf", type=Path, default=ROOT / "results/charuco_4x4_25mm_cutline.pdf")
    parser.add_argument("--result", type=Path, default=ROOT / "results/overhead_hand_eye.json")
    parser.add_argument("--dataset", type=Path, default=ROOT / "datasets/overhead_hand_eye.npz")
    parser.add_argument("--observations", type=Path, help="Measured, synchronized tool poses and rectified corners (NPZ)")
    parser.add_argument("--camera-image", type=Path, help="Image of the first measured training pose")
    args = parser.parse_args()
    if bool(args.observations) != bool(args.camera_image):
        parser.error("--observations and --camera-image must be supplied together")
    config = yaml.safe_load(args.config.read_text())
    camera_config = config["fixed_camera"]
    matrix = intrinsics(camera_config)
    split = config["train_frames"]
    if args.observations:
        with np.load(args.observations, allow_pickle=False) as data:
            arms, pixels, matrix = data["T_base_tool"], data["corner_pixels"], data["K"]
        truth = mount_truth = None
        source = "Measured synchronized tool poses and rectified ChArUco corners"
    else:
        arms, pixels, truth, mount_truth, joints, angles = synthetic(
            camera_config, matrix, split + config["test_frames"], config["seed"],
        )
        if args.dataset.suffix != ".npz":
            parser.error("--dataset must end in .npz")
        args.dataset.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.dataset, T_base_tool=arms, corner_pixels=pixels, joint_names=joints,
                            joint_positions_rad=angles, K=matrix)
        source = "Synthetic FK and projected corner observations with 0.25 px Gaussian noise"
    if (arms.ndim != 3 or arms.shape[1:] != (4, 4)
            or pixels.shape != (len(arms), len(BOARD_CORNERS), 2)
            or matrix.shape != (3, 3) or not 3 <= split < len(arms)
            or not all(np.isfinite(values).all() for values in (arms, pixels, matrix))):
        parser.error("Expected finite pose matrices, nine paired corners per frame, intrinsics and a held-out frame")

    initial = fixed_camera(camera_config)
    initial[:3, 3] += config["initial_guess"]["translation_offset_base_m"]
    preview = capture_path(args.result, "camera")
    if args.camera_image:
        image = cv2.imread(str(args.camera_image), cv2.IMREAD_COLOR)
        if image is None or not cv2.imwrite(str(preview), image):
            raise OSError(f"Unable to preserve camera image {args.camera_image}")
    else:
        camera_board = np.linalg.inv(truth) @ arms[0] @ mount_truth
        save_preview(preview, args.pdf, camera_config, matrix, np.linalg.inv(truth),
                     camera_board, dict(zip(joints, angles[0])))
    print(f"Camera preview: {preview}", flush=True)
    fit_camera, fit_mount, errors = fit(arms, pixels, matrix, initial, split)
    report = {
        "source": source,
        "tool_frame": TOOL,
        "train_frames": split,
        "held_out_frames": len(arms) - split,
        "corners_per_frame": len(BOARD_CORNERS),
        "pose_records": [
            {
                "dataset_index": index,
                "used_for_calibration": index < split,
                "reprojection_rmse_px": float(np.sqrt(np.mean(frame_errors**2))),
                "reprojection_max_px": float(frame_errors.max()),
            }
            for index, frame_errors in enumerate(errors)
        ],
        "dataset_sha256": digest(args.observations or args.dataset),
        "camera_preview_dataset_index": 0,
        "T_base_camera": fit_camera.tolist(),
        "T_tool_board": fit_mount.tolist(),
        "train_rmse_px": float(np.sqrt(np.mean(errors[:split]**2))),
        "held_out_rmse_px": float(np.sqrt(np.mean(errors[split:]**2))),
        "camera_preview": preview.name,
    }
    if truth is not None:
        report["board_pdf_sha256"] = digest(args.pdf)
        report["camera_truth_translation_error_m"] = float(np.linalg.norm(fit_camera[:3, 3] - truth[:3, 3]))
        report["camera_truth_rotation_error_deg"] = float(np.degrees(Rotation.from_matrix(
            fit_camera[:3, :3] @ truth[:3, :3].T,
        ).magnitude()))
    write_json(args.result, report)


if __name__ == "__main__":
    main()
