"""Recover source-mesh closest-point witnesses for the four saved Fig.10 poses."""
import argparse
import hashlib
import itertools
import json
from pathlib import Path

import fcl
import numpy as np

from paper_collision_common import ROOT, NAMES, VEHICLE, car_arrays, load, robot_meshes, sha
from industrial_cppflow.robot import SerialRobot
from paper_collision_fcl_audit import bvh


def main(output):
    result_dir = ROOT / 'results/v42'
    manifest = result_dir / 'render_compare/render_manifest.json'
    frames = json.loads(manifest.read_text())['frames']
    model = SerialRobot(ROOT / 'assets/assumption_robot/robot.urdf')
    meshes, _ = robot_meshes()
    pairs = list(itertools.product(NAMES, VEHICLE))
    cars = {}
    witnesses = {}
    for frame in frames:
        key = frame['key']
        task, version = key.rsplit('_', 1)
        if task not in {'R12_W002', 'R22_W024'}:
            continue
        path = ROOT / frame['source_npz']
        assert sha(path) == frame['source_npz_sha256']
        saved = load(path)
        q = saved['q'][frame['sample_index']]
        assert hashlib.sha256(q.tobytes()).hexdigest() == frame['q_sha256']
        audit_dir = 'audit_flow' if version == 'V41' else 'audit_repairs'
        audit_path = result_dir / audit_dir / f'flow_{task}/queries.npz'
        audit = load(audit_path)
        row = np.flatnonzero(np.all(audit['q'] == q, axis=1))[0]
        assert not audit['intersection'][row, :21].any()
        index = int(audit['distance_m'][row, :21].argmin())
        link, component = pairs[index]
        if component not in cars:
            vertices, faces, identity = car_arrays(component)
            cars[component] = (bvh(vertices, faces), identity)
        geometry, identity = cars[component]
        mesh = meshes[link]
        robot_frame = model.transforms(q.astype(float))[0][link] @ mesh['origin']
        car_frame = np.linalg.inv(saved['T_C_B0'])
        robot = fcl.CollisionObject(bvh(mesh['vertices'], mesh['faces']),
                                    fcl.Transform(robot_frame[:3, :3], robot_frame[:3, 3]))
        car = fcl.CollisionObject(geometry, fcl.Transform(car_frame[:3, :3], car_frame[:3, 3]))
        result = fcl.DistanceResult()
        distance = fcl.distance(robot, car, fcl.DistanceRequest(enable_nearest_points=True), result)
        points = np.asarray(result.nearest_points)
        assert np.isclose(distance, audit['distance_m'][row, index], atol=1e-9, rtol=0)
        assert np.isclose(distance * 1000, frame['source_surface_distance_mm'], atol=1e-6, rtol=0)
        assert np.isclose(distance, np.linalg.norm(points[0] - points[1]), atol=1e-9, rtol=0)
        witnesses[key] = dict(q_sha256=frame['q_sha256'], points_B0_m=points.tolist(),
                              distance_mm=distance * 1000, link=link, car=component,
                              source_mesh=identity, audit_queries_sha256=sha(audit_path),
                              source_npz_sha256=sha(path), link_mesh_sha256=mesh['source_sha256'])
        print(key, round(distance * 1000, 5), flush=True)
    assert len(witnesses) == 4
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(dict(render_manifest_sha256=sha(manifest), witnesses=witnesses),
                                 ensure_ascii=False, indent=2), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    main(parser.parse_args().output)
