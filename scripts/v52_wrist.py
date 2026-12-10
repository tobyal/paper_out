"""Whole-population necessary-condition screen; a cleared wrist is not a path."""
import time
import numpy as np
from scipy.spatial.transform import Rotation
from v51_rigid_wrist import AuditScene, distances, xyz
from v5_common import ROOT, OUT, read, write, load, sha, population
from industrial_cppflow.geometry import pose_matrix

NEW=ROOT/'results/v52'
def perturbation(a,b,r):
    theta=Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude()
    return 1000*(np.linalg.norm(a[:3,3]-b[:3,3])+2*r*np.sin(theta/2))+1e-6

def main():
    conf=read(NEW/'sensitivity_config.json')['translation_mm']
    old_index=read(OUT/'audit_initial/index.json')
    scene=AuditScene();fixed=scene.robot.joints[-1][2]
    vertices=[xyz(scene.meshes[k]['origin'],scene.meshes[k]['vertices']) for k in ['link_6','link_5']]
    rad=[np.linalg.norm(v,axis=1).max() for v in vertices]
    axial=np.linalg.norm(vertices[1][:,1:],axis=1).max()
    spins=[]
    for j in range(128):
        spin=np.eye(4);spin[:3,:3]=Rotation.from_rotvec([2*np.pi*j/128,0,0]).as_matrix();spins.append(spin)
    for row in population():
        task=row['task'];data=load(ROOT/row['target'])
        assert sha(ROOT/row['target'])==row['target_sha256']
        scene.base(data['T_C_B0']);entry=old_index[task];folder=ROOT/entry['directory']
        assert sha(folder/'summary.json')==entry['summary_sha256']
        aud=read(folder/'summary.json');assert sha(folder/'queries.npz')==aud['query_sha256']
        a=load(folder/'queries.npz');q=a['q'][a['node']];di=1000*a['distance_m'][a['node']]
        assert len(q)==len(data['target'])
        oldframes=[scene.robot.transforms(qj)[0] for qj in q]
        tcps=[pose_matrix(t)@data['T_F_TCP'] for t in data['target']]
        prior=ROOT/'results/v51/wrist'/(task+'.json')
        first=read(prior)['blocked'] if prior.exists() else []
        order=first+[j for j in range(len(q)) if j not in first]
        for key,tmm in conf.items():
            output=NEW/'wrist'/key/(task+'.json')
            if output.exists():
                assert read(output)['script_sha256']==sha(__file__)
                continue
            start=time.perf_counter();unknown=0;exact=[0,0];skipped=[0,0];witness=None;n=0
            tool=data['T_F_TCP'].copy();tool[:3,3]=np.asarray(tmm)/1000
            tcp6=(fixed@tool)[:3,3];offset=np.linalg.inv(tool)@np.linalg.inv(fixed)
            pads=.10001+2000*np.sin(np.deg2rad(.1)/2)*np.array([np.linalg.norm(vertices[0]-tcp6,axis=1).max(),rad[1]+np.linalg.norm(tcp6)])
            for j in order:
                n+=1;fr=oldframes[j];f6=tcps[j]@offset;f5=f6@np.linalg.inv(fr['link_6'])@fr['link_5']
                def safe(i,ids,frame):
                    return min(di[j,ids])-perturbation(fr[['link_6','link_5'][i]],frame,rad[i])>20.00001
                if safe(0,[18,19,20,39,40,41],f6):skipped[0]+=1
                else:
                    exact[0]+=1;v=distances(scene,'link_6',f6).min()+pads[0]
                    if v<20:
                        witness=dict(node=j,link=6,upper_mm=float(v));break
                if safe(1,[15,16,17,36,37,38],f5):skipped[1]+=1;continue
                exact[1]+=1
                if distances(scene,'link_5',f5).min()+pads[1]>=20:continue
                cache={};stop=False
                for count in [16,32,64,128]:
                    values=[]
                    for h in range(0,128,128//count):
                        if h not in cache:cache[h]=distances(scene,'link_5',f6@spins[h]).min()
                        values.append(cache[h])
                        if cache[h]+pads[1]>=20:stop=True;break
                    if stop:break
                    hi=max(values)+pads[1]+2000*axial*np.sin(np.pi/(2*count))
                    if hi<20:
                        witness=dict(node=j,link=5,upper_mm=float(hi),roll_count=count);break
                if witness:break
                if not stop:unknown+=1
            write(output,dict(task=task,configuration=key,nodes=len(q),examined=n,witness=witness,inconclusive_roll_nodes=unknown,exact_nodes=exact,screened_nodes=skipped,seconds=time.perf_counter()-start,target_sha256=row['target_sha256'],audit_sha256=entry['summary_sha256'],script_sha256=sha(__file__)))
        print(task,flush=True)
if __name__=='__main__':main()
