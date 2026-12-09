"""Measure the best sampled separation at each unresolved window's probed node."""
import time
import numpy as np
from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.robot import jrl_robot
from v51_cached_graph import NEW,inputs
from v5_common import ROOT,read,write,load,sha

def main():
    robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf')
    scene=None
    for p in sorted((NEW/'wrist').glob('*.json')):
        t=p.stem
        if read(p)['blocked'] or t=='R11_W030':continue
        row,q,mask,flags,_=inputs(t)
        data=load(ROOT/row['target'])
        if scene is None:scene=ClearanceScene(robot,data['T_C_B0'],.020)
        inv=np.linalg.inv(data['T_C_B0'])
        for g in scene.geometries+scene.lod:g.setCurrentTransform(inv[:3,:3].T.ravel().tolist(),inv[:3,3].tolist())
        path=NEW/'rail'/t/'result.json'
        if not path.exists():raise RuntimeError(f'Run rail probe first: {t}')
        rec=read(path)['records']
        # Last attempted node, explicitly record which enumeration was complete.
        j=rec[-1]['node'];z=load(path.parent/f'node_{j}.npz')
        cached=q[flags[0,:,j],j]
        candidates=np.concatenate([cached,z['candidates'][:int(z['checked'])]])
        best=0.;best_idx=None;pair=None;epsilon=1e-8;started=time.perf_counter()
        for i,state in enumerate(candidates):
            # A threshold query eliminates states that cannot improve the incumbent.
            # Only this diagnostic search threshold varies; planning still requires 20 mm.
            scene.margin=best+epsilon
            sc,ec,_=scene.state(state)
            if not sc and not ec:
                d=scene.distances(state)
                if d[42:].min()<=0:continue
                index=d[:42].argmin()
                if d[index]>best:
                    best=float(d[index]);best_idx=i;pair=[['source','lod'][index//21],scene.names[index%21//3],['frame','lower','doors'][index%3]]
        result=dict(task=t,node=j,best_sample_lower_mm=best*1000,all_sample_upper_mm=(best+epsilon)*1000,
                    candidate_index=best_idx,closest_pair=pair,cached=len(cached),grid=int(z['checked']),seconds=time.perf_counter()-started,script_sha256=sha(__file__))
        write(NEW/'gap_distance'/(t+'.json'),result)
        print(t,j,best*1000,pair,len(candidates),flush=True)
if __name__=='__main__':main()
