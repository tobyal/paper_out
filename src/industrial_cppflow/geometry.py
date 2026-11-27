"""Metres, radians, quaternion wxyz. No implicit frame transformations."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def normalize(q):
    q = np.asarray(q, dtype=float)
    norms = np.linalg.norm(q, axis=-1, keepdims=True)
    if not np.isfinite(q).all() or np.any(norms < 1e-12):
        raise ValueError('invalid quaternion')
    return q / norms


def angular_distance(q1, q2):
    # Relative quaternion atan2 is stable both at 0 and pi.
    a, b = normalize(q1), normalize(q2)
    dot = np.clip(np.sum(a * b, axis=-1), -1, 1)
    b = b * np.where(dot < 0, -1., 1.)[..., None]
    return 4 * np.arctan2(np.linalg.norm(a-b, axis=-1), np.linalg.norm(a+b, axis=-1))


def slerp(q1, q2, t):
    a, b = normalize(q1), normalize(q2)
    dot = float(np.dot(a, b))
    if dot < 0:
        b, dot = -b, -dot
    if dot > 1 - 1e-10:
        return normalize((1-t)*a + t*b)
    angle = math.acos(np.clip(dot, -1, 1))
    return normalize((math.sin((1-t)*angle)*a + math.sin(t*angle)*b)/math.sin(angle))


def discretize(poses, position_step_m=.005, rotation_step_rad=math.radians(2)):
    p = np.array(poses, dtype=float, copy=True)
    if p.ndim != 2 or p.shape[1] != 7 or not len(p) or not np.isfinite(p).all():
        raise ValueError('poses must be finite, nonempty [N,7]')
    if position_step_m <= 0 or rotation_step_rad <= 0:
        raise ValueError('sampling steps must be positive')
    p[:,3:] = normalize(p[:,3:])
    out, mapping, original = [p[0]], [[0, 0, 0.]], [0]
    for i, (a, b) in enumerate(zip(p[:-1], p[1:])):
        dp = np.linalg.norm(b[:3]-a[:3])
        dr = float(angular_distance(a[3:], b[3:]))
        # Absorb roundoff only at an exact mathematical interval boundary.
        n = max(1, math.ceil(dp/position_step_m - 1e-12), math.ceil(dr/rotation_step_rad - 1e-12))
        for j in range(1, n+1):
            t = j/n
            out.append(np.r_[(1-t)*a[:3]+t*b[:3], slerp(a[3:], b[3:], t)])
            mapping.append([i, i+1, t])
        original.append(len(out)-1)
    return np.asarray(out), np.asarray(mapping), np.asarray(original, dtype=int)


def pose_matrix(pose):
    pose = np.asarray(pose, float)
    T = np.eye(4)
    T[:3,:3] = Rotation.from_quat(normalize(pose[3:])[[1,2,3,0]]).as_matrix()
    T[:3,3] = pose[:3]
    return T


def matrix_pose(T):
    T = np.asarray(T, float)
    if T.shape != (4,4) or not np.isfinite(T).all() or not np.allclose(T[3], [0,0,0,1]):
        raise ValueError('invalid transform')
    R = T[:3,:3]
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-8) or not np.isclose(np.linalg.det(R), 1):
        raise ValueError('invalid rotation')
    q = Rotation.from_matrix(R).as_quat()
    return np.r_[T[:3,3], q[[3,0,1,2]]]


def flange_targets(tcp_poses, T_C_B0, T_C_O, T_F_TCP):
    # Called AFTER TCP interpolation; no invented identity transforms.
    for T in (T_C_B0, T_C_O, T_F_TCP):
        if T is None:
            raise ValueError('calibration_missing')
        matrix_pose(T)
    left = np.linalg.inv(T_C_B0) @ T_C_O
    right = np.linalg.inv(T_F_TCP)
    return np.array([matrix_pose(left @ pose_matrix(p) @ right) for p in tcp_poses])


def tool_poses(flange_poses, T_F_TCP):
    poses=np.asarray(flange_poses,float)
    if np.array_equal(T_F_TCP,np.eye(4)):return poses.copy()
    matrix_pose(T_F_TCP)
    rotation=Rotation.from_quat(normalize(poses[:,3:])[:,[1,2,3,0]])
    xyz=poses[:,:3]+rotation.apply(np.asarray(T_F_TCP)[:3,3])
    q=(rotation*Rotation.from_matrix(np.asarray(T_F_TCP)[:3,:3])).as_quat()[:,[3,0,1,2]]
    return np.c_[xyz,q]
