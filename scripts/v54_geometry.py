"""Immutable V5.3 assembly with distance, joint-relative and process-frame queries."""

from types import SimpleNamespace

import fcl
import numpy as np
import trimesh
import v53_uniform_verify as legacy
from paper_collision_common import NAMES, SerialRobot, robot_meshes
from paper_collision_fcl_audit import bvh
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, read, sha

from industrial_cppflow.geometry import pose_matrix, slerp

V53 = ROOT / "results/v53"
OUT = ROOT / "results/v54"
MARGIN = 0.020
SELF_PAIRS = tuple(NAMES[:-1])


def axis_rotation(spin, tilt=0.0, drag=0.0):
    return Rotation.from_euler("xyz", [tilt, drag, spin], degrees=True).as_matrix()


def model_tool(name, distance):
    configuration = read(V53 / "uniform/design.json")
    T = np.array(configuration["configurations"]["common_" + name])
    T[:3, 3] += (distance - configuration["chosen"]["offset_mm"]) * 0.001 * T[:3, 2]
    return T


def history():
    entries = read(V53 / "final_selection.json")["selected"]
    assert len(entries) == 162
    return {entry["task"]: entry for entry in entries}


def original(entry):
    p = ROOT / entry["command"]
    assert sha(p) == entry["reference_sha256"]
    return load(p)


def interpolate(pose, j, alpha):
    return np.r_[
        (1 - alpha) * pose[j, :3] + alpha * pose[j + 1, :3],
        slerp(pose[j, 3:], pose[j + 1, 3:], alpha),
    ]


class Geometry:
    def __init__(self, environment=True):
        if environment:
            legacy.prepare_gun()
            self.scene = legacy.scene
            self.gun = legacy.gun
            self.registration = legacy.registration
            self.reach = legacy.reach
        else:
            self.registration = np.array(read(V53 / "gun/registration.json")["flange_to_cad"])
            mesh = gun_mesh()
            vertices = np.asarray(mesh.vertices) * 0.001
            self.gun = fcl.CollisionObject(bvh(vertices, np.asarray(mesh.faces)))
            robot = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
            meshes, _ = robot_meshes()
            objects = {n: fcl.CollisionObject(bvh(m["vertices"], m["faces"])) for n, m in meshes.items()}
            self.scene = SimpleNamespace(
                robot=robot,
                meshes=meshes,
                objects=objects,
                creq=fcl.CollisionRequest(num_max_contacts=1),
                dreq=fcl.DistanceRequest(),
            )
            joints = robot.joints
            offset = joints[-1][2] @ self.registration
            radius = np.linalg.norm(vertices @ offset[:3, :3].T + offset[:3, 3], axis=1).max()
            self.reach = np.array(
                [1.0]
                + [
                    radius + sum(np.linalg.norm(joints[k][2][:3, 3]) for k in range(j + 1, 7))
                    for j in range(1, 7)
                ]
            )
        self.self_reach = np.repeat(self.reach[None], len(SELF_PAIRS), axis=0)
        for i, row in enumerate(self.self_reach):
            row[: i + 1] = 0.0
        # The final link shares the mounting interface with the gun. Measure separately.
        self.query_count = 0

    def base(self, base):
        self.scene.base(base)

    def place(self, flange):
        tf = flange @ self.registration
        self.gun.setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))

    def distances(self, others):
        self.query_count += 1
        values = []
        for other in others:
            collision = fcl.collide(self.gun, other, self.scene.creq, fcl.CollisionResult())
            distance = (
                0.0 if collision else fcl.distance(self.gun, other, self.scene.dreq, fcl.DistanceResult())
            )
            if distance < 0 or not np.isfinite(distance):
                raise ValueError("invalid FCL distance")
            values.append(distance)
        return np.asarray(values)

    def targets(self, refs, tool, spin=0.0, tilt=0.0, drag=0.0):
        effect = axis_rotation(spin, tilt, drag)
        inverse = np.linalg.inv(tool)
        mats = np.array([pose_matrix(pose) for pose in refs])
        mats[:, :3, :3] = mats[:, :3, :3] @ effect
        flanges = mats @ inverse
        result = []
        for tf in flanges:
            self.place(tf)
            result.append(self.distances(self.scene.cars + self.scene.lods))
        return np.asarray(result)

    def self_state(self, transforms):
        objects = []
        for name in SELF_PAIRS:
            obj = self.scene.objects[name]
            tf = transforms[name] @ self.scene.meshes[name]["origin"]
            obj.setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
            objects.append(obj)
        return self.distances(objects)

    def state(self, q, include_env=True, include_mount=False):
        transforms = self.scene.robot.transforms(q)[0]
        self.place(transforms["flange"])
        env = self.distances(self.scene.cars + self.scene.lods) if include_env else np.empty(0)
        arm = self.self_state(transforms)
        if include_mount:
            obj = self.scene.objects["link_6"]
            tf = transforms["link_6"] @ self.scene.meshes["link_6"]["origin"]
            obj.setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
            return env, arm, float(self.distances([obj])[0])
        return env, arm


def gun_mesh():
    source = next((ROOT / "data/raw/涂装工站").glob("*F2.obj"))
    assert sha(source) == read(V53 / "gun/registration.json")["sha256"]
    return trimesh.load_mesh(source, process=False)
