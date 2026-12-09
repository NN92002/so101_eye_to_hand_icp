"""SO-101 visual geometry and forward kinematics from the bundled URDF."""

from functools import lru_cache
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "assets/so101/so101_new_calib.urdf"


def pose(xyz, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation.as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def transform(matrix, points):
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def origin(element):
    return pose(
        np.fromstring(element.get("xyz", "0 0 0"), sep=" "),
        Rotation.from_euler("xyz", np.fromstring(element.get("rpy", "0 0 0"), sep=" ")),
    )


@lru_cache(maxsize=None)
def triangles(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    records = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    if len(data) != 84 + count * records.itemsize:
        raise ValueError(f"Invalid binary STL: {path}")
    return np.frombuffer(data, records, count=count, offset=84)["vertices"]


class Robot:
    def __init__(self):
        tree = ET.parse(URDF)
        self.joints = {joint.find("child").get("link"): joint for joint in tree.findall("joint")}
        self.movable = {
            joint.get("name"): (float(joint.find("limit").get("lower")), float(joint.find("limit").get("upper")))
            for joint in self.joints.values()
            if joint.get("type") == "revolute"
        }
        self.visuals = {}
        for link in tree.findall("link"):
            parts = []
            for visual in link.findall("visual"):
                mesh = visual.find("geometry/mesh")
                if mesh is not None:
                    scale = np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
                    vertices = triangles(URDF.parent / mesh.get("filename")) * scale
                    parts.append(transform(origin(visual.find("origin")), vertices))
            if parts:
                self.visuals[link.get("name")] = np.concatenate(parts)

    def link_poses(self, angles, links=None):
        @lru_cache(maxsize=None)
        def world(link):
            joint = self.joints.get(link)
            if joint is None:
                return np.eye(4)
            matrix = world(joint.find("parent").get("link")) @ origin(joint.find("origin"))
            if joint.get("type") == "revolute":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                rotation = Rotation.from_rotvec(axis / np.linalg.norm(axis) * angles[joint.get("name")])
                matrix = matrix @ pose([0, 0, 0], rotation)
            return matrix

        return {name: world(name) for name in (self.visuals if links is None else links)}

    def sample(self, rng, count):
        samples = {}
        for name, faces in self.visuals.items():
            area = np.linalg.norm(np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]), axis=1)
            faces = faces[rng.choice(len(faces), count, p=area / area.sum())]
            a, b = rng.random((2, count, 1))
            a, b = np.where(a + b > 1, 1 - a, a), np.where(a + b > 1, 1 - b, b)
            samples[name] = faces[:, 0] + a * (faces[:, 1] - faces[:, 0]) + b * (faces[:, 2] - faces[:, 0])
        return samples
