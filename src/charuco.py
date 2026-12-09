"""Calibrate from one simulated image of the project's 4×4 ChArUco PDF."""

import argparse
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np
import yaml

from capture import capture_path
from cli import digest, write_json
from robot import ROOT, transform


def save_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError(f"Unable to write {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pdf", type=Path, default=ROOT / "results/charuco_4x4_25mm_cutline.pdf")
    parser.add_argument("--dataset", type=Path, default=ROOT / "datasets/overhead_cropped.npz")
    parser.add_argument("--config", type=Path, default=ROOT / "configs/default.yaml")
    parser.add_argument("--icp-result", type=Path, default=ROOT / "results/overhead_calibration.json")
    parser.add_argument("--result", type=Path, default=ROOT / "results/overhead_charuco_calibration.json")
    parser.add_argument("--render-scale", type=int, choices=(1, 2, 3, 4), default=1)
    args = parser.parse_args()
    pdf, dataset = args.pdf, args.dataset
    config = yaml.safe_load(args.config.read_text())["fixed_camera"]
    width, height = config["resolution_px"]
    render_scale = args.render_scale
    width, height = width * render_scale, height * render_scale
    focal = width * config["focal_length_mm"] / config["horizontal_aperture_mm"]
    K = np.array([[focal,0,width/2],[0,focal,height/2],[0,0,1.]])
    with np.load(dataset, allow_pickle=False) as data:
        view = np.linalg.inv(data["T_base_camera_truth"])

    aruco = cv2.aruco
    dictionary = aruco.Dictionary_get(aruco.DICT_4X4_100)
    pdf_png = subprocess.check_output(["pdftoppm", "-r", "220", "-png", "-singlefile", str(pdf)])
    source = cv2.imdecode(np.frombuffer(pdf_png, np.uint8), cv2.IMREAD_GRAYSCALE)
    pdf_corners, pdf_ids, _ = aruco.detectMarkers(source,dictionary)
    if pdf_ids is None or len(set(pdf_ids.ravel())) != 8:
        raise ValueError("Expected eight distinct DICT_4X4_100 markers in the PDF")
    pdf_points = np.float32([group[0].mean(0) for group in pdf_corners])
    # Derive the actual printed lattice from the PDF, including its marker parity.
    pixel_x = np.rint((pdf_points[:,0] - pdf_points[:,0].min()) / ((pdf_points[:,0].max()-pdf_points[:,0].min())/3))
    pixel_y = np.rint((pdf_points[:,1] - pdf_points[:,1].min()) / ((pdf_points[:,1].max()-pdf_points[:,1].min())/3))
    board_points = np.float32(np.column_stack(((pixel_x+.5)*.025,(3.5-pixel_y)*.025)))
    mapping, _ = cv2.findHomography(pdf_points, board_points)
    physical_markers = {}
    for group, marker_id, center in zip(pdf_corners,pdf_ids.ravel(),board_points):
        corners_mm = cv2.perspectiveTransform(group,mapping)[0]
        physical_markers[int(marker_id)] = center + np.sign(corners_mm-center)*.009
    origin = np.array([.46,-.22,.001773])
    upscale = 6
    projection = K @ np.column_stack((view[:3,:2], transform(view,origin)))
    pixel_map = np.diag([upscale,upscale,1]) @ projection
    # Preserve the actual PDF ink, including the cutline, within a white paper margin.
    canvas = cv2.warpPerspective(source,pixel_map @ mapping,(width*upscale,height*upscale),borderValue=255)
    page_points = origin + np.array([[-.018,-.018,0],[.118,-.018,0],[.118,.118,0],[-.018,.118,0]])
    page_cam = transform(view,page_points)
    poly = (page_cam @ K.T)[:,:2]/page_cam[:,2,None]
    mask = np.zeros_like(canvas)
    cv2.fillConvexPoly(mask,np.rint(poly*upscale).astype(np.int32),255)
    canvas[mask==0] = 170
    image = cv2.resize(canvas,(width,height),interpolation=cv2.INTER_AREA)
    image = cv2.GaussianBlur(image,(3,3),.4)
    preview = capture_path(args.result, "camera")
    save_image(preview, image)
    print(f"Camera preview: {preview}", flush=True)
    params = aruco.DetectorParameters_create()
    marker_corners, marker_ids, _ = aruco.detectMarkers(image,dictionary,parameters=params)
    print("Detected markers:", None if marker_ids is None else marker_ids.ravel())
    if marker_ids is None or len(marker_ids) < 2:
        raise RuntimeError("Fewer than two markers detected in the camera preview")
    if not set(marker_ids.ravel()).issubset(physical_markers):
        raise RuntimeError("The camera preview contains marker IDs absent from the PDF")
    pixel_markers = np.concatenate([group[0] for group in marker_corners])
    plane_markers = np.concatenate([physical_markers[int(i)] for i in marker_ids.ravel()])
    image_mapping, _ = cv2.findHomography(plane_markers,pixel_markers)
    grid = np.float32([[(x+1)*.025,(y+1)*.025] for y in range(3) for x in range(3)])
    corners = cv2.perspectiveTransform(grid[None,:,:],image_mapping).reshape(-1,1,2)
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER,40,.001)
    corners = cv2.cornerSubPix(image,corners,(2,2),(-1,-1),criteria)
    ids = np.arange(len(grid),dtype=np.int32).reshape(-1,1)
    base_points = np.column_stack((grid,np.zeros(len(grid)))) + origin
    ok,rot,t = cv2.solvePnP(base_points,corners,K,None,flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise RuntimeError("Planar pose estimation failed")
    rot,t = cv2.solvePnPRefineLM(base_points,corners,K,None,rot,t)
    prediction, _ = cv2.projectPoints(base_points,rot,t,K,None)
    matrix = np.eye(4)
    matrix[:3,:3] = cv2.Rodrigues(rot)[0]
    matrix[:3,3] = t.ravel()
    if not np.all(transform(matrix, base_points)[:, 2] > 0):
        raise RuntimeError("Estimated board lies behind the camera")
    icp = json.loads(args.icp_result.read_text())
    dataset_hash = digest(dataset)
    if icp["dataset_sha256"] != dataset_hash:
        raise ValueError("ICP evaluation reference uses a different dataset")
    result = {
        "method":"ChArUco PDF, IPPE and LM refinement",
        "render_resolution_px":[width,height], "board_pdf":pdf.name, "board_pdf_sha256":digest(pdf),
        "T_base_camera":np.linalg.inv(matrix).tolist(),
        "T_base_camera_initial":icp["T_base_camera_initial"],
        "dataset_sha256": dataset_hash, "train_frames": icp["train_frames"],
        "calibration_frames": 1, "camera_preview": preview.name,
        "native_detected_marker_ids":marker_ids.ravel().tolist(),
        "native_detected_charuco_ids":ids.ravel().tolist(),
        "board_reprojection_rmse_px":float(np.sqrt(np.mean(np.sum((prediction-corners)**2,axis=-1)))),
    }
    overlay = cv2.cvtColor(image,cv2.COLOR_GRAY2BGR)
    for marker in marker_corners:
        cv2.polylines(overlay,[np.rint(marker[0]).astype(np.int32)],True,(65,205,30),1)
    for corner in corners[:,0]:
        cv2.circle(overlay,tuple(np.rint(corner).astype(int)),2,(0,120,255),-1)
    save_image(preview, overlay)
    write_json(args.result, result)


if __name__ == "__main__":
    main()
