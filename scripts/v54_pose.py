"""Construct application frames on the original glue line."""

import numpy as np
from scipy.spatial.transform import Rotation

from industrial_cppflow.geometry import pose_matrix


def frames(refs, parameters):
    """Keep the glue line fixed and rotate about active-nozzle or local path axes."""
    spin, tilt, drag = parameters
    matrices = np.array([pose_matrix(pose) for pose in refs])
    original = matrices[:, :3, :3].copy()
    turns = Rotation.from_rotvec(np.deg2rad([0.0, 0.0, spin])).as_matrix()
    if not (tilt or drag):
        matrices[:, :3, :3] = original @ turns
        return matrices
    differences = np.gradient(matrices[:, :3, 3], axis=0)
    axes = original[:, :, 2]
    tangent = differences - np.einsum("ij,ij->i", differences, axes)[:, None] * axes
    norm = np.linalg.norm(tangent, axis=1)
    tangent[norm < 1e-9] = original[norm < 1e-9, :, 0]
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    cross = np.cross(axes, tangent)
    effect = Rotation.from_rotvec(np.deg2rad(tilt * tangent + drag * cross)).as_matrix()
    matrices[:, :3, :3] = effect @ original @ turns
    return matrices
