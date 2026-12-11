"""Identify constant link-6 contacts against the STEP mounting cylinder."""

import fcl
import numpy as np
from paper_collision_fcl_audit import bvh
from v5_common import ROOT, read, write
from v54_geometry import OUT, Geometry, gun_mesh


def check_mount(g):
    """Recheck the constant mounting pair on the supplied CAD assembly."""
    tf = g.scene.robot.transforms(np.zeros(7))[0]
    g.place(tf["flange"])
    arm = g.scene.objects["link_6"]
    T = tf["link_6"] @ g.scene.meshes["link_6"]["origin"]
    arm.setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))
    # Raw OBJ and STEP-derived registration share the installation origin.
    data = read(ROOT / "results/v52/tool_evidence.json")
    lo = min(x["center"][2] for x in data["base_circles"])
    height = max(x["center"][2] for x in data["base_circles"]) - lo
    radius = min(x["radius_mm"] for x in data["base_circles"])
    request = fcl.CollisionRequest(num_max_contacts=60000, enable_contact=True)
    output = fcl.CollisionResult()
    n = fcl.collide(g.gun, arm, request, output)
    assert n == len(output.contacts) < request.num_max_contacts
    inverse = np.linalg.inv(tf["flange"] @ g.registration)
    positions = np.asarray([c.pos for c in output.contacts]).reshape(-1, 3)
    xyz = (positions @ inverse[:3, :3].T + inverse[:3, 3]) * 1000
    mesh = gun_mesh()
    ids = np.unique([c.b1 for c in output.contacts]).astype(int)
    vertices = mesh.vertices[mesh.faces[ids]].reshape(-1, 3)

    def outside(points, tolerance=0.05):
        return (
            (np.linalg.norm(points[:, :2], axis=1) > radius + tolerance)
            | (points[:, 2] < -tolerance)
            | (points[:, 2] > height + tolerance)
        )

    # Exact mesh check on every triangle not wholly inside the mounting volume.
    # Keep boundary-crossing triangles and test them as non-mounting geometry.
    nonmount = outside(mesh.vertices)[mesh.faces].any(1)
    nonmount_gun = fcl.CollisionObject(bvh(np.array(mesh.vertices) * 0.001, np.array(mesh.faces)[nonmount]))
    G = tf["flange"] @ g.registration
    nonmount_gun.setTransform(fcl.Transform(G[:3, :3], G[:3, 3]))
    nonmount_hits = fcl.collide(nonmount_gun, arm, g.scene.creq, fcl.CollisionResult())
    nonmount_mm = (
        0.0 if nonmount_hits else 1000 * fcl.distance(nonmount_gun, arm, g.scene.dreq, fcl.DistanceResult())
    )
    result = dict(
        relative_constant=True,
        link="link_6",
        step_radius_mm=radius,
        step_height_mm=height,
        observed_contacts=n,
        outside_witness_count=int(outside(xyz).sum()),
        outside_triangle_vertex_count=int(outside(vertices).sum()),
        nonmount_triangles=int(nonmount.sum()),
        nonmount_hit=bool(nonmount_hits),
        nonmount_distance_mm=nonmount_mm,
        passed=bool(nonmount_mm > 0.0),
        contact_radial_max_mm=float(np.max(np.linalg.norm(xyz[:, :2], axis=1), initial=0)),
        contact_axial_min_mm=float(xyz[:, 2].min(initial=0)),
        contact_axial_max_mm=float(xyz[:, 2].max(initial=0)),
        tolerance_mm=0.05,
    )
    return result


def main():
    result = check_mount(Geometry(environment=False))
    write(OUT / "mount_detail.json", result)
    print(result)


if __name__ == "__main__":
    main()
