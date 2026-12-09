"""Compare target-frame wrist bounds with previously measured robot configurations."""
import numpy as np
from v5_common import ROOT,OUT,load,read,sha,write,population
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.geometry import angular_distance,tool_poses

def main():
    new=ROOT/'results/v51'
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    totals=[]
    for task in sorted((new/'wrist').glob('*.json')):
        wrist=read(task);row=next(x for x in population() if x['task']==task.stem)
        target=load(ROOT/row['target']);ref=tool_poses(target['target'],target['T_F_TCP'])
        audits=[ROOT/read(OUT/'audit_initial/index.json')[task.stem]['directory']]
        audits.extend(p for p in sorted((OUT/'supplements').glob('*/audit_initial/'+task.stem)) if (p/'summary.json').exists())
        comparisons=certs=0;max_error=0.
        for folder in audits:
            s=read(folder/'summary.json');z=load(folder/'queries.npz')
            assert sha(folder/'queries.npz')==s['query_sha256']
            q=z['q'][z['node']];d=1000*z['distance_m'][z['node']]
            actual=tool_poses(model.fk(q),target['T_F_TCP'])
            pos=np.linalg.norm(actual[:,:3]-ref[:,:3],axis=1)*1000
            angle=np.rad2deg(angular_distance(actual[:,3:],ref[:,3:]))
            for j in np.flatnonzero((pos<=.1)&(angle<=.1)):
                node=wrist['nodes'][j]
                # FCL pair order: seven robot links x three vehicle components per mesh.
                diff=np.max(np.abs(d[j,[18,19,20,39,40,41]]-node['link6_mm']))
                assert diff<=wrist['pose_pad_mm'][0]+1e-6
                max_error=max(max_error,float(diff));comparisons+=1
                if 'link5_upper_mm' in node:
                    assert np.min(d[j,[15,16,17,36,37,38]])<=node['link5_upper_mm']+1e-6
                    certs+=1
        totals.append(dict(task=task.stem,pose_valid_saved_states=comparisons,link5_comparisons=certs,max_link6_component_difference_mm=max_error))
    write(new/'crosscheck.json',dict(status='PASSED',tasks=totals,compared_states=sum(x['pose_valid_saved_states'] for x in totals),source_sha256=sha(__file__)))
if __name__=='__main__':main()
