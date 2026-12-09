"""Bound the best possible link 6 or link 5 clearance at unchanged target nodes."""
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation
import fcl
from v42_audit import AuditScene
from v5_common import ROOT, OUT, population, read, write, load, sha
from industrial_cppflow.geometry import pose_matrix

def distances(scene, link, frame):
    mesh = scene.meshes[link]
    transform = frame @ mesh['origin']
    obj = scene.objects[link]
    obj.setTransform(fcl.Transform(transform[:3, :3], transform[:3, 3]))
    values = []
    for other in scene.cars + scene.lods:
        hit = fcl.collide(obj, other, scene.creq, fcl.CollisionResult())
        dist = 0. if hit else fcl.distance(obj, other, scene.dreq, fcl.DistanceResult())
        if not np.isfinite(dist) or dist < 0:
            raise ValueError('Invalid unsigned FCL distance')
        values.append(1000 * dist)
    return np.array(values)

def xyz(T, vertices):
    return vertices @ T[:3, :3].T + T[:3, 3]

def main():
    out = ROOT/'results/v51/wrist'
    scene = AuditScene()
    joints = scene.robot.joints
    assert joints[-1][1] == 'fixed' and joints[-1][4] == 'flange'
    assert joints[-2][4] == 'link_6' and np.allclose(joints[-2][2], np.eye(4)) and np.allclose(joints[-2][3], [1,0,0])
    fixed = joints[-1][2]
    accepted = {row['task'] for row in read(OUT/'final_selection.json')['selection']}
    for row in population():
        task = row['task']
        if task in accepted: continue
        data = load(ROOT/row['target'])
        assert sha(ROOT/row['target']) == row['target_sha256']
        scene.base(data['T_C_B0'])
        tcp_in_6 = (fixed @ data['T_F_TCP'])[:3,3]
        vertices = {link: xyz(scene.meshes[link]['origin'],scene.meshes[link]['vertices']) for link in ['link_5','link_6']}
        # link 5 rotates about x in frame 6. Triangle vertices bound all material points.
        radius6 = np.linalg.norm(vertices['link_6'] - tcp_in_6,axis=1).max()
        radius5 = np.linalg.norm(vertices['link_5'],axis=1).max() + np.linalg.norm(tcp_in_6)
        axial_radius = np.linalg.norm(vertices['link_5'][:,1:],axis=1).max()
        pose_pad = .1 + 2000*np.sin(np.deg2rad(.1)/2)*np.array([radius6,radius5]) + 1e-5
        nodes = []
        for index, target in enumerate(data['target']):
            frame6 = pose_matrix(target) @ np.linalg.inv(fixed)
            d6 = distances(scene,'link_6',frame6)
            d = dict(node=index,link6_mm=d6.tolist(),link6_upper_mm=float(d6.min()+pose_pad[0]))
            if d['link6_upper_mm'] >= 20:
                # Cover the full revolution, a superset of all admissible joint 6 values.
                sampled = {}
                for count in [16,32,64,128]:
                    span_pad = 2000*axial_radius*np.sin(np.pi/(2*count))
                    complete = True
                    for j in range(count):
                        key = 128*j//count
                        if key not in sampled:
                            spin=np.eye(4)
                            spin[:3,:3]=Rotation.from_rotvec([key*2*np.pi/128,0,0]).as_matrix()
                            sampled[key]=distances(scene,'link_5',frame6@spin).tolist()
                        if min(sampled[key])+pose_pad[1] >= 20:
                            complete=False
                            break
                    if not complete: break
                    best=max(min(sampled[128*j//count]) for j in range(count))
                    if best+span_pad+pose_pad[1] < 20:
                        d.update(link5_upper_mm=float(best+span_pad+pose_pad[1]),angular_grid=count)
                        break
                d['link5_samples']=sampled
            nodes.append(d)
        blocked=[d['node'] for d in nodes if min(d['link6_upper_mm'],d.get('link5_upper_mm',np.inf)) < 20]
        write(out/(task+'.json'),dict(task=task,nodes=nodes,blocked=blocked,pose_pad_mm=pose_pad.tolist(),target_sha256=row['target_sha256'],script_sha256=sha(__file__)))
        print(task,len(nodes),'wrist blockers',blocked,flush=True)

if __name__=='__main__':
    main()
