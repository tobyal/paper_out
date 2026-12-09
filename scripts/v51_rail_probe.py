"""Targeted fixed-rail IK diagnostic for the nominal ABB model, FK-verified at every query."""
import itertools,time
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation
from industrial_cppflow.geometry import pose_matrix, tool_poses, angular_distance
from industrial_cppflow.robot import SerialRobot,jrl_robot
from industrial_cppflow.clearance_scene import ClearanceScene
from v51_cached_graph import NEW, inputs
from v5_common import ROOT, read, write, load, sha

def bounded(angle, limits):
    roots=angle+2*np.pi*np.arange(-2,3)
    eligible=roots[(roots>=limits[0])&(roots<=limits[1])]
    return None if not len(eligible) else min(eligible,key=abs)

def solutions(frame,rails,limits):
    # URDF J5/J6 origins coincide. XYX wrist angles use intrinsic rotations.
    L=np.hypot(1.5,.15);offset=np.arctan2(1.5,.15)
    rows=[]
    for rail in rails:
        x,y,z=frame[:3,3]-np.array([rail,0,.68])
        for flip in [0,1]:
            a1=bounded(np.arctan2(y,x)+flip*np.pi,limits[1])
            if a1 is None:continue
            r=(-1)**flip*np.hypot(x,y)-.2
            c=(r*r+z*z-.89**2-L**2)/(2*.89*L)
            if abs(c)>1:continue
            for delta in [np.arccos(c),-np.arccos(c)]:
                a2=bounded(np.arctan2(r,z)-np.arctan2(L*np.sin(delta),.89+L*np.cos(delta)),limits[2])
                a3=bounded(delta-offset,limits[3])
                if a2 is None or a3 is None:continue
                arm=Rotation.from_euler('ZY',[a1,a2+a3])
                w=(arm.inv()*Rotation.from_matrix(frame[:3,:3])).as_euler('XYX')
                for wrist in [w,[w[0]+np.pi,-w[1],w[2]+np.pi]]:
                    angles=[bounded(v,lim) for v,lim in zip(wrist,limits[4:])]
                    if None not in angles:rows.append([rail,a1,a2,a3,*angles])
    return np.array(rows).reshape(-1,7)

def main():
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf')
    scene=None
    for p in sorted((NEW/'wrist').glob('*.json')):
        task=p.stem
        if read(p)['blocked'] or task=='R11_W030':continue
        row,q,mask,flags,_=inputs(task)
        data=load(ROOT/row['target']);limits=model.limits.copy();limits[0]=data['rail_limits_m']
        tool=data['T_F_TCP'];gaps=np.flatnonzero(~mask.any(0))
        if not len(gaps): continue
        if scene is None:scene=ClearanceScene(robot,data['T_C_B0'],.020)
        inv=np.linalg.inv(data['T_C_B0'])
        for geom in scene.geometries+scene.lod:geom.setCurrentTransform(inv[:3,:3].T.ravel().tolist(),inv[:3,3].tolist())
        scene.state(limits.mean(1));scene.distances(limits.mean(1))
        started=time.perf_counter();records=[];folder=NEW/'rail'/task;folder.mkdir(parents=True,exist_ok=True)
        # Test a central gap node first, proceeding outward only if a witness exists.
        for j in sorted(gaps,key=lambda j:abs(j-np.median(gaps))):
            eligible=flags[0,:,j]
            rails=np.unique(np.r_[np.linspace(*limits[0],int(np.ceil(np.ptp(limits[0])/.010))+1),q[eligible,j,0]])
            frame=pose_matrix(data['target'][j])@np.linalg.inv(model.joints[-1][2])
            candidates=solutions(frame,rails,limits)
            assert len(candidates)
            expected=tool_poses(data['target'][j:j+1],tool)
            actual=tool_poses(robot.forward_kinematics_klampt(candidates),tool)
            pos=float(np.linalg.norm(expected[:,:3]-actual[:,:3],axis=1).max()*1000)
            rot=float(np.rad2deg(angular_distance(expected[:,3:],actual[:,3:])).max())
            assert pos<=.1 and rot<=.1,(task,int(j),pos,rot)
            free=[];hits=Counter();checked=0
            for i,state in enumerate(candidates):
                if time.perf_counter()-started>=50:break
                sc,ec,detail=scene.state(state)
                if not(sc or ec):free.append(i)
                if ec:
                    name,kind,index=detail['environment_pairs'][0]
                    hits[f'{name}/{kind}/{["frame","lower","doors"][index]}']+=1
                if sc:hits['self']+=1
                checked+=1
            np.savez_compressed(folder/f'node_{j}.npz',candidates=candidates,rail_grid=rails,checked=checked,free_indices=free)
            records.append(dict(node=int(j),rails=len(rails),candidates=len(candidates),checked=checked,free=len(free),first_hit_pairs=hits,max_fk_position_mm=pos,max_fk_orientation_deg=rot))
            if not free or time.perf_counter()-started>=50:break
        write(folder/'result.json',dict(task=task,records=records,seconds=time.perf_counter()-started,script_sha256=sha(__file__),target_sha256=row['target_sha256'],budget_s=50))
        print(task,[(x['node'],x['free'],x['checked']) for x in records],flush=True)
if __name__=='__main__':main()
