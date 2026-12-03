"""V4.2 frozen cohort selection and conservative serial-joint motion bounds."""
import csv,json,itertools
from pathlib import Path
import numpy as np
from paper_collision_common import ROOT,NAMES,VEHICLE,sha,write,load,robot_meshes,car_arrays,lod_arrays,SerialRobot

OUT=ROOT/'results/v42'

def cohort():
    rows=[]
    with (ROOT/'results/aggregate/v4/collision_tasks.csv').open() as f:
        for r in csv.DictReader(f):
            if r['seed']!='1' or r['variant']!='mesh_on':continue
            folder=('results/v3/' if r['generation']=='V3 reused' else 'results/v4/')+r['cohort']
            p=ROOT/folder/r['task_id']/r['variant']/'path.npz'
            assert sha(p)==r['path_sha256'],str(p)
            rows.append(dict(key=('flow' if r['method']=='Flow' else 'numeric')+'_'+r['task_id'],
                task=r['task_id'],method=r['method'],path=p.relative_to(ROOT).as_posix(),sha256=sha(p),
                old_success=r['success']=='True',old_seconds=float(r['online_seconds']),
                pool=str(p.parent.parent.relative_to(ROOT)/'candidates.npz')))
    assert len(rows)==66 and len({r['task'] for r in rows})==33
    return sorted(rows,key=lambda r:r['key'])

class MotionBounds:
    """Point displacement <= sum |dq_j| R_link,j, valid for linear q interpolation.

    R is a global reach bound from URDF translation norms and all mesh vertices.
    Pair-relative self bounds remove shared ancestor rigid motions exactly.
    No endpoint rigid-body interpolation is substituted for articulated motion.
    """
    def __init__(self,robot,meshes,self_pairs):
        chain=robot.joints;assert robot.types==['prismatic']+['revolute']*6
        assert [j[4] for j in chain[:7]]==NAMES
        assert all(abs(np.linalg.norm(j[3])-1)<1e-12 for j in chain[:7])
        self.link=np.zeros((7,7))
        for i,name in enumerate(NAMES):
            d=meshes[name];v=d['vertices']@d['origin'][:3,:3].T+d['origin'][:3,3]
            radius=float(np.linalg.norm(v,axis=1).max());self.link[i,0]=1.
            for j in range(1,i+1):
                self.link[i,j]=radius+sum(np.linalg.norm(chain[k][2][:3,3]) for k in range(j+1,i+1))
        self.env=np.repeat(self.link,3,axis=0)
        self.self_pairs=[]
        for x,y in self_pairs:
            i,j=sorted([NAMES.index(x),NAMES.index(y)]);b=self.link[j].copy();b[:i+1]=0.;self.self_pairs.append(b)
        self.self_pairs=np.array(self.self_pairs)

    def pair_displacement(self,dq):
        d=np.abs(dq);return np.r_[self.env@d,self.env@d,self.self_pairs@d]
