"""E1 heldout evaluation. Raw flow, flow+official pose-LM, uniform+same LM.

All targets come from the heldout joint/FK split, never training or RAPID labels.
This is reconstructed-robot kinematic debugging, not industrial success.
"""
import argparse,time,csv,hashlib,os
from pathlib import Path
import numpy as np
from industrial_cppflow.io import write_json,read_json,sha256
from industrial_cppflow.geometry import angular_distance as quaternion_angle
from industrial_cppflow.learning import load_solver,refine_pose
from industrial_cppflow.evaluation import candidate_pose_errors
from industrial_cppflow.quaternion_checks import vectorized_quaternion_checks

def finite_json(value):
    if isinstance(value,dict):return {k:finite_json(v) for k,v in value.items()}
    if isinstance(value,list):return [finite_json(v) for v in value]
    if isinstance(value,float) and not np.isfinite(value):return None
    return value


def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--checkpoint-root',required=True)
    p.add_argument('--output-root',required=True);p.add_argument('--count',type=int,default=1000)
    p.add_argument('--ks',type=int,nargs='+',default=[1,10,175]);p.add_argument('--steps',type=int,default=15)
    p.add_argument('--refinement-batch-size',type=int,default=1024)
    p.add_argument('--seed',type=int,default=20261127);p.add_argument('--resume',action='store_true')
    p.add_argument('--test-data',help='Independent frozen confirmation FK split; default original model test split')
    p.add_argument('--clamp-inset',type=float,default=0.,help='Enforce representable interior bounds during both numerical refinements')
    p.add_argument('--uniform-reference',help='Reuse an identity- and seed-matched uniform baseline without repeating refinement')
    a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    if (out/'metrics.json').exists():
        if a.resume:
            prior=read_json(out/'config.json')
            for key in ('count','ks','steps','seed','refinement_batch_size'):
                if prior[key]!=getattr(a,key):raise ValueError('Resume evaluation configuration mismatch: '+key)
            for key,default in [('test_data',None),('clamp_inset',0.)]:
                if prior.get(key,default)!=getattr(a,key):raise ValueError('Resume evaluation configuration mismatch: '+key)
            if prior['weights_sha256']!=sha256(Path(a.checkpoint_root)/'best_weights.pkl'):raise ValueError('Resume weights mismatch')
            evaluation_data=Path(a.test_data) if a.test_data else Path(a.checkpoint_root)/'dataset.npz'
            if prior['dataset_sha256']!=sha256(evaluation_data):raise ValueError('Resume heldout dataset mismatch')
            return
        raise FileExistsError(out)
    import torch
    from jrl.config import DEVICE
    from jrl.utils import set_seed
    set_seed(a.seed);solver=load_solver(a.urdf,a.checkpoint_root);robot=solver.robot
    evaluation_data=Path(a.test_data) if a.test_data else Path(a.checkpoint_root)/'dataset.npz'
    data=np.load(evaluation_data);target=data['y_test'][:a.count]
    limits=np.asarray(robot.actuated_joints_limits);rows=[]
    control=None
    if a.uniform_reference:
        baseline_root=Path(a.uniform_reference);baseline_config=read_json(baseline_root/'config.json')
        for key in ['count','ks','steps','seed','clamp_inset','refinement_batch_size']:
            if baseline_config.get(key)!=getattr(a,key):raise ValueError('Uniform baseline mismatch: '+key)
        if baseline_config['dataset_sha256']!=sha256(evaluation_data) or baseline_config['urdf_sha256']!=sha256(a.urdf):raise ValueError('Uniform baseline geometry/data mismatch')
        control={r['K']:r for r in read_json(baseline_root/'metrics.json')['results'] if r['method']=='uniform_pose_LM'}
    if a.clamp_inset:
        if not 0<a.clamp_inset<1e-4:raise ValueError('clamp inset outside numerical range')
        def interior_clamp(q,*args,**kwargs):
            lim=torch.as_tensor(limits,device=q.device,dtype=q.dtype)
            return q.clamp(lim[:,0]+a.clamp_inset,lim[:,1]-a.clamp_inset)
        robot.clamp_to_joint_limits=interior_clamp
    write_json(out/'config.json',dict(vars(a),urdf_sha256=sha256(a.urdf),
        weights_sha256=sha256(Path(a.checkpoint_root)/'best_weights.pkl'),
        dataset_sha256=sha256(evaluation_data),training_dataset_sha256=sha256(Path(a.checkpoint_root)/'dataset.npz'),
        source_hash=sha256(__file__),scope='ASSUMPTION heldout kinematics only',formal_eligible=False))
    # Warmup outside measured inference, saved explicitly.
    solver.generate_ik_solutions(torch.as_tensor(target[:10],device=DEVICE))
    chunk=a.refinement_batch_size
    for k in a.ks:
        repeated=np.repeat(target,k,axis=0);T=torch.as_tensor(repeated,device=DEVICE)
        torch.cuda.synchronize();t0=time.perf_counter()
        with torch.inference_mode():
            raw=torch.cat([solver.generate_ik_solutions(T[i:i+2048],clamp_to_joint_limits=False)
                for i in range(0,len(T),2048)])
        torch.cuda.synchronize();inference=time.perf_counter()-t0
        # Save all candidates and independent Klampt FK errors, including failures.
        for method in ('IKFlow_raw','IKFlow_pose_LM'):
            torch.cuda.synchronize();t0=time.perf_counter()
            q=raw if method=='IKFlow_raw' else torch.cat([refine_pose(robot,raw[i:i+chunk].clone(),T[i:i+chunk],a.steps)
                for i in range(0,len(T),chunk)])
            torch.cuda.synchronize();refinement=0. if method=='IKFlow_raw' else time.perf_counter()-t0
            Q=q.detach().cpu().numpy();v0=time.perf_counter();fk,pos,rot,finite=candidate_pose_errors(robot,Q,repeated)
            in_limits=((Q>=limits[:,0])&(Q<=limits[:,1])).all(1)
            valid=(pos<=.1)&(rot<=.1)&in_limits
            # Diversity in separate physical units, no addition of radians/metres.
            shaped=Q.reshape(len(target),k,-1)
            row={'method':method,'K':k,'targets':len(target),'candidate_count':len(Q),
                'target_success_count':int(valid.reshape(-1,k).any(1).sum()),
                'target_success_rate':float(valid.reshape(-1,k).any(1).mean()),
                'candidate_valid_rate':float(valid.mean()),'position_mean_mm':float(pos.mean()),
                'invalid_candidate_count':int((~finite).sum()),'error_statistics_population':'all candidates; undefined nonfinite aggregate is null, not silently excluded',
                'finite_position_mean_mm':float(pos[finite].mean()) if finite.any() else None,
                'finite_rotation_mean_deg':float(rot[finite].mean()) if finite.any() else None,
                'position_max_mm':float(pos.max()),'rotation_mean_deg':float(rot.mean()),
                'rotation_max_deg':float(rot.max()),'limit_violation_count':int((~in_limits).sum()),
                'mean_rail_std_m':float(shaped[:,:,0].std(1).mean()),
                'mean_revolute_std_rad':float(shaped[:,:,1:].std(1).mean()),
                'inference_seconds':inference,'refinement_seconds':refinement,
                'independent_validation_seconds':time.perf_counter()-v0,'collision_status':'NOT_RUN',
                'industrial_success':False}
            rows.append(row);print(row,flush=True)
            np.savez_compressed(out/f'{method}_K{k}.npz',q=Q,target=target,fk=fk,pos_err_mm=pos,rot_err_deg=rot,valid=valid)
        # Uniform numerical seeds use exactly the same candidate count and LM steps.
        t0=time.perf_counter();u=torch.rand((len(T),robot.ndof),device=DEVICE)
        lim=torch.as_tensor(limits,device=DEVICE,dtype=u.dtype);u=lim[:,0]+u*(lim[:,1]-lim[:,0])
        seed_hash=hashlib.sha256(u.cpu().numpy().tobytes()).hexdigest()
        if control is not None:
            if control[k].get('initial_seed_sha256')!=seed_hash:raise ValueError('Uniform random seed arrays differ; cannot reuse')
            row=dict(control[k],reused_from=str(baseline_root));rows.append(row);print(row,flush=True)
            os.link(baseline_root/f'uniform_pose_LM_K{k}.npz',out/f'uniform_pose_LM_K{k}.npz')
            continue
        q=torch.cat([refine_pose(robot,u[i:i+chunk],T[i:i+chunk],a.steps) for i in range(0,len(T),chunk)])
        torch.cuda.synchronize();numerical=time.perf_counter()-t0
        Q=q.cpu().numpy();fk,pos,rot,finite=candidate_pose_errors(robot,Q,repeated)
        valid=(pos<=.1)&(rot<=.1)&((Q>=limits[:,0])&(Q<=limits[:,1])).all(1)
        row={'method':'uniform_pose_LM','K':k,'targets':len(target),'candidate_count':len(Q),
             'target_success_count':int(valid.reshape(-1,k).any(1).sum()),
             'target_success_rate':float(valid.reshape(-1,k).any(1).mean()),
             'candidate_valid_rate':float(valid.mean()),'position_mean_mm':float(pos.mean()),
             'invalid_candidate_count':int((~finite).sum()),
             'rotation_mean_deg':float(rot.mean()),'numerical_seconds':numerical,
             'collision_status':'NOT_RUN','industrial_success':False,'initial_seed_sha256':seed_hash}
        rows.append(row);print(row,flush=True)
        np.savez_compressed(out/f'uniform_pose_LM_K{k}.npz',q=Q,target=target,fk=fk,pos_err_mm=pos,rot_err_deg=rot,valid=valid)
    rows=finite_json(rows);keys=sorted(set().union(*(r.keys() for r in rows)))
    with (out/'metrics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
    write_json(out/'metrics.json',{'status':'PASSED','scope':'evaluation executed, not model acceptance',
        'results':rows,'formal_eligible':False,'timing_scope':'warm inference, refinement and validation separated'})

if __name__=='__main__':
    with vectorized_quaternion_checks():main()
