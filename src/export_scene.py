"""Export a portable USD scene with the SO-101 at its zero joint pose."""

from pathlib import Path
import sys

import numpy as np

from robot import ROOT, Robot, transform


def export(destination):
    robot = Robot()
    poses = robot.link_poses(dict.fromkeys(robot.movable, 0.0))
    template = (ROOT / "scenes/calibration.usda").read_text().rstrip()
    with destination.open("w") as stream:
        stream.write(template.removesuffix("}") + '    def Xform "SO101" {\n')
        for name, faces in robot.visuals.items():
            world = transform(poses[name], faces).reshape(-1, 3)
            vertices, indices = np.unique(world, axis=0, return_inverse=True)
            stream.write(f'        def Mesh "{name}" {{\n')
            stream.write('            uniform token subdivisionScheme = "none"\n')
            stream.write("            color3f[] primvars:displayColor = [(0.34, 0.50, 0.65)]\n")
            stream.write("            int[] faceVertexCounts = [" + ", ".join(["3"] * len(faces)) + "]\n")
            stream.write("            int[] faceVertexIndices = [" + ", ".join(map(str, indices)) + "]\n")
            points = ", ".join(f"({x:.8g}, {y:.8g}, {z:.8g})" for x, y, z in vertices)
            stream.write(f"            point3f[] points = [{points}]\n        }}\n")
        stream.write("    }\n}\n")


if __name__ == "__main__":
    export(Path(sys.argv[1]))
