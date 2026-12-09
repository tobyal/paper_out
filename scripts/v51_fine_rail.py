"""Resolve the two nearest sampled gaps with a 1 mm rail grid at their bottleneck."""
import time
import numpy as np
from v51_rail_probe import solutions
from v51_cached_graph import NEW,inputs
from v5_common import ROOT,sha,write,load,read
from industrial_cppflow.robot import jrl_robot,SerialRobot
from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.geometry import pose_matrix,tool_poses,angular_distance

def main():
    ranked=sorted([read(p) for p in (NEW/'gap_distance').glob('*.json')],key=lambda x:-x['best_sample_lower_mm'])
    assert len(ranked)==7
    robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf');model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    scene=None
    for prior in ranked[:2]:
        t=prior['task'];j=prior['node'];base=inputs(t)[0];data=load(ROOT/base['target'])
        if scene is None:scene=ClearanceScene(robot,data['T_C_B0'],.020)
        inv=np.linalg.inv(data['T_C_B0'])
        for g in scene.geometries+scene.lod:g.setCurrentTransform(inv[:3,:3].T.ravel().tolist(),inv[:3,3].tolist())
        lim=model.limits.copy();lim[0]=data['rail_limits_m']
        scene.state(lim.mean(1));scene.distances(lim.mean(1))
        started=time.perf_counter()
        rails=np.linspace(*lim[0],int(np.ceil(np.ptp(lim[0])/.001))+1)
        frame=pose_matrix(data['target'][j])@np.linalg.inv(model.joints[-1][2])
        q=solutions(frame,rails,lim)
        ref=tool_poses(data['target'][j:j+1],data['T_F_TCP'])
        fk=tool_poses(robot.forward_kinematics_klampt(q),data['T_F_TCP'])
        assert np.linalg.norm(fk[:,:3]-ref[:,:3],axis=1).max()<=.0001 and np.rad2deg(angular_distance(fk[:,3:],ref[:,3:])).max()<=.1
        best=prior['best_sample_lower_mm']/1000;best_id=-1;checked=0;free=[]
        for i,state in enumerate(q):
            if time.perf_counter()-started>50:break
            scene.margin=min(best+1e-8,.020)
            sc,ec,_=scene.state(state)
            if not (sc or ec):
                d=scene.distances(state);clear=d[:42].min()
                if d[42:].min()>0:
                    if clear>.020:free.append(i)
                    if clear>best:best=float(clear);best_id=i
            checked+=1
        folder=NEW/'fine_rail'/t;folder.mkdir(parents=True,exist_ok=True)
        np.savez_compressed(folder/'samples.npz',rails=rails,q=q,qualified_indices=free)
        result=dict(task=t,node=j,rail_positions=len(rails),eligible=len(q),checked=checked,complete=checked==len(q),free=len(free),
                    best_including_prior_mm=best*1000,updated_index=best_id,seconds=time.perf_counter()-started,budget_s=50,
                    target_sha256=base['target_sha256'],source_sha256=sha(__file__))
        write(folder/'result.json',result);print(result,flush=True)
if __name__=='__main__':main()
