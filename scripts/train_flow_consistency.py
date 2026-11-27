"""Official IKFlow likelihood plus an explicit differentiable FK consistency term.

Exploratory extension, not attributed to the original IKFlow objective. Keeps
likelihood/SoftFlow to penalize loss of conditional diversity. Uses no RAPID labels.
"""
import argparse,sys,time,pickle,csv,os
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'external/ikflow'))
import torch
from jrl.config import DEVICE
from jrl.utils import set_seed
from jrl.math_utils import quaternion_to_rotation_matrix
from ikflow.model import IkflowModelParameters
from ikflow.training.lt_model import IkfLitModel
from industrial_cppflow.learning import load_solver
from industrial_cppflow.geometry import angular_distance
from industrial_cppflow.io import read_json,write_json,sha256,digest


def main():
    p=argparse.ArgumentParser();p.add_argument('--parent',required=True);p.add_argument('--output-root',required=True)
    p.add_argument('--steps',type=int,default=10000);p.add_argument('--batch-size',type=int,default=512)
    p.add_argument('--fk-weight',type=float,default=10.);p.add_argument('--seed',type=int,default=71);p.add_argument('--resume',action='store_true')
    p.add_argument('--bound-weight',type=float,default=1.)
    a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True);parent=Path(a.parent)
    old=read_json(parent/'weights_manifest.json');identity=dict(vars(a),parent_weights_sha256=sha256(parent/'best_weights.pkl'),
        dataset_sha256=sha256(parent/'dataset.npz'),source_sha256=sha256(__file__),
        objective='official SoftFlow NLL + lambda*(4*position_m_squared + SO3_chordal_half + bound_weight*normalized_bound_penalty)',
        lr=1e-4,weight_decay=1.8e-5,selection='minimum validation combined objective; test split untouched')
    identity.pop('resume');ident=digest(identity)
    if (out/'manifest.json').exists() and read_json(out/'manifest.json')['identity_hash']!=ident:raise ValueError('resume identity mismatch')
    write_json(out/'manifest.json',dict(identity,identity_hash=ident))
    if not (out/'dataset.npz').exists():os.link(parent/'dataset.npz',out/'dataset.npz')
    set_seed(a.seed);solver=load_solver('assets/assumption_robot/robot.urdf',parent);robot=solver.robot
    hp=IkflowModelParameters()
    for key,value in old['network'].items():setattr(hp,key,value)
    model=IkfLitModel(solver,hp,learning_rate=1e-4,checkpoint_every=100,optimizer_name='adamw')
    optimizer=torch.optim.AdamW(solver.nn_model.parameters(),lr=1e-4,weight_decay=1.8e-5)
    with np.load(parent/'dataset.npz') as archive:data={key:torch.tensor(archive[key],device=DEVICE) for key in ['q_train','y_train','q_val','y_val']}
    limits=torch.tensor(robot.actuated_joints_limits,device=DEVICE,dtype=torch.float32);width=limits[:,1]-limits[:,0]
    val_generator=torch.Generator(device=DEVICE).manual_seed(1931)
    val_z=torch.randn((len(data['y_val']),solver.network_width),generator=val_generator,device=DEVICE)
    def physical(y,z):
        c=torch.cat([y,torch.zeros((len(y),1),device=DEVICE)],1)
        generated,_=solver.nn_model(z,c=c,rev=True);q=generated[:,:robot.ndof]
        fk=robot.forward_kinematics(q)
        position=(fk[:,:3]-y[:,:3]).square().sum(1)
        rot=(quaternion_to_rotation_matrix(fk[:,3:])-quaternion_to_rotation_matrix(y[:,3:])).square().sum((1,2))*.5
        bounds=((torch.relu(limits[:,0]-q)+torch.relu(q-limits[:,1]))/width).square().sum(1)
        return (4*position+rot+a.bound_weight*bounds).mean(),fk,q
    start=0;best=float('inf');elapsed_prior=0.;checkpoint=out/'latest.pt'
    if checkpoint.exists():
        if not a.resume:raise FileExistsError(checkpoint)
        state=torch.load(checkpoint,map_location=DEVICE,weights_only=False)
        if state['identity_hash']!=ident:raise ValueError('checkpoint identity mismatch')
        solver.nn_model.load_state_dict(state['model']);optimizer.load_state_dict(state['optimizer'])
        start=state['step'];best=state['best'];elapsed_prior=state['elapsed_s']
        torch.set_rng_state(state['torch_rng'].cpu());torch.cuda.set_rng_state_all([x.cpu() for x in state['cuda_rng']])
    began=time.perf_counter();fields=['step','nll','fk_loss','validation_objective','validation_nll','validation_fk_loss','raw_val_position_mm','raw_val_rotation_deg','elapsed_s']
    with (out/'loss.csv').open('a',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields)
        if start==0:writer.writeheader()
        for step in range(start+1,a.steps+1):
            index=torch.randint(len(data['q_train']),(a.batch_size,),device=DEVICE);q=data['q_train'][index];y=data['y_train'][index]
            optimizer.zero_grad(set_to_none=True)
            nll,_,_=model.ml_loss_fn((q,y));z=torch.randn((len(q),solver.network_width),device=DEVICE)
            fk_loss,_,_=physical(y,z)
            loss=nll if a.fk_weight==0 else nll+a.fk_weight*fk_loss
            if not torch.isfinite(loss):raise RuntimeError('nonfinite loss')
            loss.backward();torch.nn.utils.clip_grad_value_(solver.nn_model.parameters(),1.);optimizer.step()
            if step%100==0 or step==a.steps:
                with torch.no_grad():
                    vnll,_,_=model.ml_loss_fn((data['q_val'],data['y_val']));vfk,fk,generated=physical(data['y_val'],val_z)
                    score=float(vnll+a.fk_weight*vfk);fkn=fk.cpu().numpy();yn=data['y_val'].cpu().numpy()
                elapsed=elapsed_prior+time.perf_counter()-began
                row=dict(step=step,nll=float(nll),fk_loss=float(fk_loss),validation_objective=score,
                    validation_nll=float(vnll),validation_fk_loss=float(vfk),
                    raw_val_position_mm=float(np.linalg.norm(fkn[:,:3]-yn[:,:3],axis=1).mean()*1000),
                    raw_val_rotation_deg=float(np.rad2deg(angular_distance(fkn[:,3:],yn[:,3:])).mean()),elapsed_s=elapsed)
                writer.writerow(row);stream.flush();print(row,flush=True)
                if score<best:
                    best=score
                    with (out/'best_weights.tmp').open('wb') as f:pickle.dump(solver.nn_model.state_dict(),f)
                    (out/'best_weights.tmp').replace(out/'best_weights.pkl')
                    write_json(out/'weights_manifest.json',dict(old,weights_sha256=sha256(out/'best_weights.pkl'),
                        identity_hash=ident,steps=old['steps']+step,additional_steps=step,objective=identity['objective']))
                state=dict(step=step,best=best,identity_hash=ident,model=solver.nn_model.state_dict(),optimizer=optimizer.state_dict(),
                    elapsed_s=elapsed,torch_rng=torch.get_rng_state(),cuda_rng=torch.cuda.get_rng_state_all())
                torch.save(state,out/'latest.tmp');(out/'latest.tmp').replace(checkpoint)
                write_json(out/'status.json',dict(status='COMPLETED' if step==a.steps else 'RUNNING',**row))

if __name__=='__main__':main()
