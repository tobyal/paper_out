"""Continuous process-space clearance and conservative witness bounds."""

import fcl
import numpy as np
import trimesh
from paper_collision_common import VEHICLE, car_arrays, lod_arrays
from paper_collision_fcl_audit import bvh
from v5_common import load
from v54_geometry import gun_mesh
from v55_model import V54

CAP = 0.045


def rigid(T, vertices):
    return vertices @ T[:3, :3].T + T[:3, 3]


def collision_object(vertices, faces):
    return fcl.CollisionObject(bvh(np.asarray(vertices, float), np.asarray(faces, np.int32)))


class SearchMeshes:
    def __init__(self, processes, max_tilt=20.0, d_range=(40.0, 180.0), parts=tuple(VEHICLE)):
        self.mesh = gun_mesh()
        self.vertices = np.asarray(self.mesh.vertices) * 0.001
        self.faces = np.asarray(self.mesh.faces)
        self.rig = load(V54 / "isaac_gun.npz")["registration"]
        self.gun = collision_object(self.vertices, self.faces)
        self.windows = {p.task: [] for p in processes}
        self.frame_bounds = {}
        self.vertices_tip = {}
        for p in processes:
            tip = rigid(np.linalg.inv(p.tool_tip) @ self.rig, self.vertices)
            self.vertices_tip[p.task] = tip
            radial = np.linalg.norm(tip[:, :2], axis=1).max()
            lo = tip[:, 2].min() - d_range[1] * 0.001
            hi = tip[:, 2].max() - d_range[0] * 0.001
            reach = max(
                np.linalg.norm(tip - np.array([0.0, 0.0, d * 0.001]), axis=1).max() for d in d_range
            )
            padding = radial + 2 * reach * np.sin(np.deg2rad(max_tilt * np.sqrt(2)) * 0.5) + CAP + 1e-6
            em = p.world[:, :3, 3]
            nz = p.world[:, :3, 2]
            line = np.r_[em + lo * nz, em + hi * nz]
            self.frame_bounds[p.task] = (line.min(0) - padding, line.max(0) + padding)
        self.contact = fcl.CollisionRequest(num_max_contacts=8, enable_contact=True)
        self.simple = fcl.CollisionRequest(num_max_contacts=1)
        self.dist = fcl.DistanceRequest(enable_nearest_points=True)
        self.fast_dist = fcl.DistanceRequest()
        # The AABB encloses every feasible gun point plus CAP. Excluded triangles
        # cannot change distances below CAP or suppress any surface intersections.
        for detail, reader in (("source", car_arrays), ("lod", lod_arrays)):
            for part in parts:
                vertices, faces, identity = reader(part)
                triangles = vertices[faces]
                lower = triangles.min(1)
                upper = triangles.max(1)
                for p in processes:
                    lo, hi = self.frame_bounds[p.task]
                    mask = np.all((upper >= lo) & (lower <= hi), axis=1)
                    t = triangles[mask].copy()
                    selected, inv = np.unique(faces[mask].reshape(-1), return_inverse=True)
                    obj = collision_object(vertices[selected], inv.reshape(-1, 3)) if len(t) else None
                    self.windows[p.task].append((detail, part, t, obj))
                    print("CROP", p.task, detail, part, len(t), len(faces), flush=True)
                del vertices, faces, triangles, lower, upper
        self.dist_calls = 0

    def place(self, process, index, x):
        tf = process.flange(index, x, world=True) @ self.rig
        self.gun.setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
        return tf

    def query(self, p, j, x, details=False, doors_only=False):
        tf = self.place(p, j, x)
        values = []
        witnesses = []
        self.dist_calls += 1
        for kind, part, tris, other in self.windows[p.task]:
            if other is None or (doors_only and (part != "doors" or kind != "source")):
                continue
            result = fcl.CollisionResult()
            hit = fcl.collide(self.gun, other, self.contact if details else self.simple, result)
            if hit:
                values.append(0.0)
                if details:
                    inv = rigid(np.linalg.inv(tf), np.asarray([c.pos for c in result.contacts]))
                    for pos, c in zip(inv, result.contacts):
                        if not (0 <= c.b1 < len(self.faces) and 0 <= c.b2 < len(tris)):
                            continue
                        gt = self.vertices[self.faces[c.b1]]
                        nearest = trimesh.triangles.closest_point(gt[None], pos[None])[0]
                        wp = rigid(tf, nearest[None])[0]
                        ct = tris[c.b2]
                        cp = trimesh.triangles.closest_point(ct[None], wp[None])[0]
                        witnesses.append((kind, part, nearest, cp, gt, ct))
                continue
            d = fcl.DistanceResult()
            v = fcl.distance(self.gun, other, self.dist if details else self.fast_dist, d)
            assert np.isfinite(v) and v >= 0.0
            values.append(min(v, CAP))
            if details and v < CAP and 0 <= d.b1 < len(self.faces) and 0 <= d.b2 < len(tris):
                gt = self.vertices[self.faces[d.b1]]
                ct = tris[d.b2]
                wp = np.asarray(d.nearest_points)
                guess = rigid(np.linalg.inv(tf), wp[:1])[0]
                nearest = trimesh.triangles.closest_point(gt[None], guess[None])[0]
                carried = rigid(tf, nearest[None])[0]
                cp = trimesh.triangles.closest_point(ct[None], carried[None])[0]
                witnesses.append((kind, part, nearest, cp, gt, ct))
        return min(values, default=CAP), tf, witnesses

    def active_planes(self, tf, witnesses):
        planes = []
        for _, _, _, _, gt, ct in witnesses:
            n = np.cross(ct[1] - ct[0], ct[2] - ct[0])
            length = np.linalg.norm(n)
            if length <= 1e-12:
                continue
            n /= length
            signed = (rigid(tf, gt) - ct[0]) @ n
            if signed.max() <= 0.0 or signed.min() >= 0.0:
                continue
            # Work toward the nearer half space for this intersecting triangle.
            if signed.max() < -signed.min():
                n = -n
            planes.append((gt, ct[0], n))
        return planes

    def proxy(self, tf, planes):
        return min(((rigid(tf, gt) - p) @ n).min() for gt, p, n in planes) if planes else 0.0

    def bound(self, p, j, x, half, ceiling=0.020):
        d, tf, witnesses = self.query(p, j, x, details=True, doors_only=True)
        if d >= ceiling:
            return d, np.inf, None
        tilt = np.deg2rad(np.linalg.norm(half[2:]))
        spin = np.deg2rad(half[1])
        # SO(3) exponential is 1-Lipschitz in the rotation-vector norm.
        # A carried surface point moves by bounded translation and two chord terms.
        tip = self.vertices_tip[p.task]
        rd = half[0] * 0.001
        reach = max(
            np.linalg.norm(tip - np.array([0.0, 0.0, dd * 0.001]), axis=1).max()
            for dd in (x[0] - half[0], x[0] + half[0])
        )
        radial = np.linalg.norm(tip[:, :2], axis=1).max()
        best = d + rd + 2 * radial * np.sin(min(np.pi, spin) / 2) + 2 * reach * np.sin(min(np.pi, tilt) / 2)
        active = None
        A = np.linalg.inv(p.tool_tip) @ self.rig
        for kind, part, pt, cto, _, _ in witnesses:
            v = rigid(A, pt[None])[0]
            radius = np.linalg.norm(v[:2])
            extent = max(
                np.linalg.norm(v - np.array([0.0, 0.0, dd * 0.001]))
                for dd in (x[0] - half[0], x[0] + half[0])
            )
            vw = rigid(tf, pt[None])[0]
            b = (
                np.linalg.norm(vw - cto)
                + rd
                + 2 * radius * np.sin(min(np.pi, spin) / 2)
                + 2 * extent * np.sin(min(np.pi, tilt) / 2)
            )
            if b < best:
                best = b
                active = (part, pt.tolist(), cto.tolist())
        return d, best + 1e-8, active
