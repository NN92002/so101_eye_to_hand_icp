"""Export a portable USD scene with the SO-101 at its zero joint pose."""

from pathlib import Path
import argparse

import numpy as np
import yaml

from camera import fixed_camera

from robot import ROOT, Robot


def usd_matrix(matrix):
    rows = ", ".join("(" + ", ".join(f"{value:.16g}" for value in row) + ")" for row in matrix.T)
    return f"({rows})"


def camera_prim(config, name="FixedCamera"):
    optical = fixed_camera(config)
    optical[:3, :3] *= [1, -1, -1]  # USD camera looks along -Z with +Y up.
    width, height = config["resolution_px"]
    horizontal = config["horizontal_aperture_mm"]
    return f'''    def Camera "{name}" {{
        float2 clippingRange = (0.01, 100)
        float focalLength = {config["focal_length_mm"]}
        float horizontalAperture = {horizontal}
        float verticalAperture = {horizontal * height / width}
        matrix4d xformOp:transform = {usd_matrix(optical)}
        uniform token[] xformOpOrder = ["xformOp:transform"]
    }}
'''


def export(destination, config):
    robot = Robot()
    poses = robot.link_poses(dict.fromkeys(robot.movable, 0.0))
    template = (ROOT / "scenes/calibration.usda").read_text().rstrip()
    overview = {
        "position_base_m": [0.60, -0.72, 0.52],
        "target_base_m": [0.10, 0, 0.15],
        "resolution_px": [960, 720],
        "horizontal_aperture_mm": 20.955,
        "focal_length_mm": 25.0,
    }
    with destination.open("w") as stream:
        stream.write(template.removesuffix("}") + camera_prim(config["fixed_camera"]))
        stream.write(camera_prim(overview, "OverviewCamera"))
        stream.write('    def Xform "SO101" {\n')
        for name, faces in robot.visuals.items():
            vertices, indices = np.unique(faces.reshape(-1, 3), axis=0, return_inverse=True)
            stream.write(f'        def Mesh "{name}" {{\n')
            stream.write(f"            matrix4d xformOp:transform = {usd_matrix(poses[name])}\n")
            stream.write('            uniform token[] xformOpOrder = ["xformOp:transform"]\n')
            stream.write('            uniform token subdivisionScheme = "none"\n')
            stream.write("            color3f[] primvars:displayColor = [(0.34, 0.50, 0.65)]\n")
            stream.write("            int[] faceVertexCounts = [" + ", ".join(["3"] * len(faces)) + "]\n")
            stream.write("            int[] faceVertexIndices = [" + ", ".join(map(str, indices)) + "]\n")
            points = ", ".join(f"({x:.8g}, {y:.8g}, {z:.8g})" for x, y, z in vertices)
            stream.write(f"            point3f[] points = [{points}]\n        }}\n")
        stream.write("    }\n}\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("destination", type=Path)
    parser.add_argument("--config", type=Path, default=ROOT / "configs/default.yaml")
    args = parser.parse_args()
    export(args.destination, yaml.safe_load(args.config.read_text()))
