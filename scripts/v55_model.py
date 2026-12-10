"""Continuous process states on the unchanged RAPID reference and CAD assembly."""

import numpy as np
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, population, read, sha

from industrial_cppflow.geometry import matrix_pose, pose_matrix, tool_poses

OUT = ROOT / "results/v55"
V54 = ROOT / "results/v54"
PUBLIC = ROOT / "results/aggregate/v55"
HARD = ("R12_W008", "R22_W019")


def row_data(task):
    row = next(r for r in population() if r["task"] == task)
    path = ROOT / row["target"]
    assert sha(path) == row["target_sha256"]
    return row, load(path)


def rotation_distance(a, b):
    return (np.asarray(a) - np.asarray(b) + 180.0) % 360.0 - 180.0


class Process:
    def __init__(self, task, data):
        self.task = task
        self.data = data
        self.base = data["T_C_B0"]
        meta = read(ROOT / "data/processed/tasks" / task / "metadata.json")
        self.head = meta["tool"].split("_")[1]
        config = read(ROOT / "results/v53/uniform/design.json")
        self.tool_180 = np.array(config["configurations"]["common_" + self.head])
        self.tool_180[:3, 3] += (180 - config["chosen"]["offset_mm"]) * 0.001 * self.tool_180[:3, 2]
        self.tool_tip = self.matrix(0.0)
        self.reference = tool_poses(data["target"], data["T_F_TCP"])
        rotations = Rotation.from_quat(self.reference[:, [4, 5, 6, 3]]).as_matrix()
        axes = rotations[:, :, 2]
        diff = np.gradient(self.reference[:, :3], axis=0)
        tangent = diff - np.einsum("ij,ij->i", diff, axes)[:, None] * axes
        short = np.linalg.norm(tangent, axis=1) < 1e-9
        tangent[short] = rotations[short, :, 0]
        tangent /= np.linalg.norm(tangent, axis=1)[:, None]
        self.tangent = tangent
        self.cross = np.cross(axes, tangent)
        self.frames = np.array([pose_matrix(p) for p in self.reference])
        self.world = self.base @ self.frames
        self.world_tangent = self.tangent @ self.base[:3, :3].T
        self.world_cross = self.cross @ self.base[:3, :3].T

    def matrix(self, distance_mm):
        tool = self.tool_180.copy()
        tool[:3, 3] += (distance_mm - 180.0) * 0.001 * tool[:3, 2]
        return tool

    def reference_frame(self, j, x, world=False):
        d, spin, tilt, drag = x
        F = (self.world if world else self.frames)[j].copy()
        tangent, cross = (self.world_tangent, self.world_cross) if world else (self.tangent, self.cross)
        R = Rotation.from_rotvec(np.deg2rad(tilt * tangent[j] + drag * cross[j])).as_matrix()
        S = Rotation.from_rotvec(np.deg2rad([0.0, 0.0, spin])).as_matrix()
        F[:3, :3] = R @ F[:3, :3] @ S
        return F

    def flange(self, j, x, world=False):
        return self.reference_frame(j, x, world) @ np.linalg.inv(self.matrix(x[0]))

    def virtual_reference(self, j, x):
        """Fixed 180 mm TCP representation for official IKFlow and the Isaac runner."""
        return matrix_pose(self.flange(j, x) @ self.tool_180)
