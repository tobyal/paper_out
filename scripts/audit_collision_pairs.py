"""Audit nonadjacent source meshes, query masks and capsule over-coverage.

Uses explicit geometry pair calls, so WorldCollider enabled-pair omissions do
not silently become a geometry ground truth. No exclusions are changed here.
"""
import argparse,itertools
from pathlib import Path
import numpy as np
import torch
from jrl.config import DEVICE
from industrial_cppflow.robot import jrl_robot,SerialRobot
from industrial_cppflow.collision import attach_capsule_set
from industrial_cppflow.io import write_json,sha256

def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--capsules',required=True)
    p.add_argument('--output-root',required=True);p.add_argument('--path');a=p.parse_args()
    robot=attach_capsule_set(jrl_robot(a.urdf),a.capsules);ind=SerialRobot(a.urdf);kl=robot._klampt_robot
    names=['robot_base']+[f'link_{i}' for i in range(1,7)]
    adjacent={tuple(sorted((j.parent,j.child))) for j in robot._end_effector_kinematic_chain}
    pairs=[(x,y) for x,y in itertools.combinations(names,2) if tuple(sorted((x,y))) not in adjacent]
    # Zero, a wrist-angle sweep, then saved planned states or fixed random probes.
    q=np.zeros((22,7));q[1:,5]=np.linspace(ind.limits[5,0],ind.limits[5,1],21)
    if a.path:
        with np.load(a.path) as data:q=np.r_[q,data['q']]
    else:q=np.r_[q,np.random.default_rng(0).uniform(ind.limits[:,0],ind.limits[:,1],(100,7))]
    distances=robot.self_collision_distances(torch.tensor(q,device=DEVICE,dtype=torch.float32)).cpu().numpy()
    manifest=robot.industrial_collision_manifest;entries=manifest['entries'];proxy_pairs=manifest['pairs']
    records=[];mesh_distance=[];mesh_collision=[];wrapped=[];transform_error=[]
    for row in q:
        robot.set_klampt_robot_config(row);frames=ind.transforms(row)[0]
        terr=[]
        for name in names:
            r,t=kl.link(name).getTransform();actual=np.eye(4);actual[:3,:3]=np.array(r).reshape(3,3).T;actual[:3,3]=t
            terr.append(np.max(np.abs(actual-frames[name])))
        transform_error.append(max(terr));md=[];mc=[]
        for x,y in pairs:
            gx,gy=kl.link(x).geometry(),kl.link(y).geometry()
            mc.append(bool(gx.collides(gy)));md.append(float(gx.distance(gy).d))
        mesh_distance.append(md);mesh_collision.append(mc)
        wrapped.append(robot.config_self_collides(row))
    md=np.array(mesh_distance);mc=np.array(mesh_collision)
    for idx,(x,y) in enumerate(pairs):
        indices=[i for i,(u,v) in enumerate(proxy_pairs) if {entries[u]['link'],entries[v]['link']}=={x,y}]
        pd=distances[:,indices].min(1)
        records.append({'pair':[x,y],'world_pair_enabled':kl.selfCollisionEnabled(kl.link(x).index,kl.link(y).index),
            'zero_mesh_distance_m':float(md[0,idx]),'zero_mesh_collision':bool(mc[0,idx]),
            'zero_proxy_distance_m':float(pd[0]),'mesh_collision_states':int(mc[:,idx].sum()),
            'proxy_collision_states':int((pd<0).sum()),'proxy_false_positive_states':int(((pd<0)&~mc[:,idx]).sum()),
            'proxy_false_negative_states':int(((pd>=0)&mc[:,idx]).sum()),
            'mesh_distance_min_m':float(md[:,idx].min()),'mesh_distance_max_m':float(md[:,idx].max())})
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out/'audit.npz',q=q,mesh_distance=md,mesh_collision=mc,proxy_distance=distances,wrapped_collision=wrapped)
    report={'scope':'source triangle meshes vs conservative proxy; no site/tool/rail/auxiliary collision certificate',
        'sample_count':len(q),'diagnostic_probe_count':22,'path_sample_count':len(q)-22 if a.path else 0,
        'path_colliding_states':int(mc[22:].any(1).sum()) if a.path else None,
        'path_min_mesh_distance_m':float(md[22:].min()) if a.path else None,
        'source_sha256':sha256(__file__),'capsules_sha256':sha256(a.capsules),
        'klampt_vs_independent_transform_max':max(transform_error),
        'world_wrapper_colliding_states':int(sum(wrapped)),'explicit_nonadjacent_mesh_colliding_states':int(mc.any(1).sum()),
        'wrapper_mismatch_states':int((np.array(wrapped)!=mc.any(1)).sum()),'pairs':records,'exclusions_changed':False}
    write_json(out/'audit.json',report);print(report,flush=True)

if __name__=='__main__':main()
