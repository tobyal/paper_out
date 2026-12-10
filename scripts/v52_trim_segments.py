"""Retarget local commands with internal error headroom, using the original process reference."""
import argparse
import numpy as np
from scipy.spatial.transform import Rotation
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.geometry import pose_matrix,angular_distance,tool_poses
from v51_rail_probe import solutions
from v5_common import ROOT,read,write,load,sha,population
from v52_segments import geometry,OUT
def prepare():
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');fixed=model.joints[-1][2];queue=[]
    rows={r['task']:r for r in population()}
    for r in read(OUT/'segments/queue.json')['tasks']:
        p=ROOT/r['reference'];assert sha(p)==r['reference_sha256'];d=load(p);tool=d['T_F_TCP'];limits=model.limits.copy()
        limits[0]=load(ROOT/rows[r['parent_task']]['target'])['rail_limits_m'];offset=np.linalg.inv(tool)@np.linalg.inv(fixed)
        states=[]
        for s,target in zip(d['q'],d['nominal_tcp_target']):
            tcp=pose_matrix(target);old=model.transforms(s)[0]['flange']@tool
            v=old[:3,3]-tcp[:3,3];w=Rotation.from_matrix(old[:3,:3]@tcp[:3,:3].T).as_rotvec()
            tcp[:3,3]+=v/max(1.,np.linalg.norm(v)/.00008)
            tcp[:3,:3]=Rotation.from_rotvec(w/max(1.,np.linalg.norm(w)/np.deg2rad(.097))) .as_matrix()@tcp[:3,:3]
            qs=solutions(tcp@offset,[s[0]],limits);assert len(qs)
            for j in range(1,7):
                lifted=qs[:,j]+2*np.pi*np.rint((s[j]-qs[:,j])/(2*np.pi));ok=(lifted>=limits[j,0])&(lifted<=limits[j,1]);qs[ok,j]=lifted[ok]
            states.append(qs[np.argmin(np.linalg.norm(qs-s,axis=1))])
        q=np.array(states);poses=model.fk(q);actual=tool_poses(poses,tool);ref=d['nominal_tcp_target']
        assert np.linalg.norm(actual[:,:3]-ref[:,:3],axis=1).max()<=.000080001 and np.rad2deg(angular_distance(actual[:,3:],ref[:,3:])).max()<=.097001
        assert np.all(np.abs(np.diff(q,axis=0))<=np.r_[.002,np.repeat(np.deg2rad(.5),6)])
        folder=OUT/'segments_trim'/r['task'];folder.mkdir(exist_ok=True,parents=True);file=folder/'command.npz'
        if not file.exists():np.savez_compressed(file,**{**d,'q':q,'poses':poses})
        else:assert np.array_equal(load(file)['q'],q)
        queue.append(dict(**{**r,'parent_reference_sha256':r['reference_sha256'],'reference':str(file.relative_to(ROOT)),'reference_sha256':sha(file),'output':str((folder/'isaac').relative_to(ROOT))}))
    write(OUT/'segments_trim/queue.json',dict(complete=True,tasks=queue))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('action',choices=['prepare','geometry']);a=p.parse_args()
    if a.action=='prepare':prepare()
    else:geometry(OUT/'segments_trim/queue.json')
