"""Actual official IKFlow/SoftFlow training on the reconstructed ABB debug model.

Reuses upstream IKFlowSolver and IkfLitModel.ml_loss_fn, with a local resumable
loop instead of the upstream WandB-oriented CLI. No industrial TCP assumptions.
"""
import argparse,csv,pickle,time,random,sys
from pathlib import Path
import numpy as np
# Upstream's package metadata omits its training subdirectory. Use the fixed
# source checkout for training rather than changing the upstream algorithms.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'external/ikflow'))
from industrial_cppflow.io import sha256,digest,write_json,read_json
from industrial_cppflow.robot import jrl_robot

def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--output-root',required=True)
    p.add_argument('--samples',type=int,default=10000);p.add_argument('--steps',type=int,default=2000)
    p.add_argument('--batch-size',type=int,default=512);p.add_argument('--width',type=int,default=512)
    p.add_argument('--blocks',type=int,default=6);p.add_argument('--latent-dim',type=int,default=8)
    p.add_argument('--softflow-scale',type=float,default=.001)
    p.add_argument('--seed',type=int,default=0);p.add_argument('--resume',action='store_true')
    p.add_argument('--dataset-only',action='store_true')
    args=p.parse_args();out=Path(args.output_root);out.mkdir(parents=True,exist_ok=True)
    import torch
    from ikflow.model import IkflowModelParameters
    from ikflow.ikflow_solver import IKFlowSolver
    from ikflow.training.lt_model import IkfLitModel
    from jrl.config import DEVICE
    from jrl.utils import set_seed
    set_seed(args.seed);robot=jrl_robot(args.urdf)
    hp=IkflowModelParameters();hp.nb_nodes=args.blocks;hp.dim_latent_space=args.latent_dim
    hp.coeff_fn_internal_size=args.width;hp.coeff_fn_config=3;hp.softflow_noise_scale=args.softflow_scale
    identity={'urdf_sha256':sha256(args.urdf),'samples':args.samples,'seed':args.seed,
              'network':vars(hp),'batch_size':args.batch_size,'learning_rate':1e-4,
              'scope':'ASSUMPTION debug, no collision filter, no site calibration',
              'collision_filter_status':'NOT_RUN','model_type':'official IKFlow conditional normalizing flow + SoftFlow'}
    ident=digest(identity)
    manifest=out/'manifest.json'
    if manifest.exists() and read_json(manifest)['identity_hash']!=ident:
        raise ValueError('Model/data mismatch; use a new output directory')
    write_json(manifest,dict(identity,identity_hash=ident))
    data_path=out/'dataset.npz'
    if not data_path.exists():
        rng=np.random.default_rng(args.seed)
        limits=np.asarray(robot.actuated_joints_limits)
        q=rng.uniform(limits[:,0]+1e-5,limits[:,1]-1e-5,size=(args.samples+2000,robot.ndof)).astype('float32')
        ys=[]
        with torch.inference_mode():
            for i in range(0,len(q),2048):
                ys.append(robot.forward_kinematics(torch.as_tensor(q[i:i+2048],device=DEVICE)).cpu().numpy())
        y=np.concatenate(ys)
        np.savez_compressed(data_path,q_train=q[:args.samples],y_train=y[:args.samples],
            q_val=q[args.samples:args.samples+1000],y_val=y[args.samples:args.samples+1000],
            q_test=q[-1000:],y_test=y[-1000:])
        write_json(out/'dataset_manifest.json',{'sha256':sha256(data_path),'split_counts':[args.samples,1000,1000],
            'source':'uniform joint sampling -> shared JRL FK, no RAPID labels','collision_filter':'NOT_RUN debug only',
            'identity_hash':ident,'seed':args.seed})
    if args.dataset_only:
        print('Dataset available:',data_path,'sha256=',sha256(data_path));return
    # NpzFile indexing decompresses an entire member on every access. Materialize
    # each split once; batching must not repeatedly decompress 100k training rows.
    with np.load(data_path) as archive:data={key:archive[key] for key in archive.files}
    solver=IKFlowSolver(hp,robot)
    model=IkfLitModel(solver,hp,learning_rate=1e-4,checkpoint_every=250,optimizer_name='adamw')
    optimizer=torch.optim.AdamW(solver.nn_model.parameters(),lr=1e-4,weight_decay=1.8e-5)
    scheduler=torch.optim.lr_scheduler.StepLR(optimizer,step_size=10000,gamma=.9794578299341784)
    rng=np.random.default_rng(args.seed+1);start=0;best=float('inf');elapsed_prior=0.
    checkpoint=out/'latest.pt'
    if checkpoint.exists():
        if not args.resume:raise FileExistsError('checkpoint exists; pass --resume')
        state=torch.load(checkpoint,map_location=DEVICE,weights_only=False)
        if state['identity_hash']!=ident:raise ValueError('checkpoint model mismatch')
        solver.nn_model.load_state_dict(state['model']);optimizer.load_state_dict(state['optimizer']);scheduler.load_state_dict(state['scheduler'])
        start=state['step'];best=state['best'];elapsed_prior=state['elapsed_s']
        rng.bit_generator.state=state['numpy_rng'];torch.set_rng_state(state['torch_rng'].cpu())
        torch.cuda.set_rng_state_all([x.cpu() for x in state['cuda_rng']])
    if start>=args.steps:
        print('Already completed requested steps',start);return
    t0=time.perf_counter()
    with (out/'loss.csv').open('a',newline='') as log:
        writer=csv.writer(log)
        if start==0:writer.writerow(['step','train_nll','validation_nll','elapsed_s'])
        for step in range(start+1,args.steps+1):
            ix=rng.integers(0,args.samples,args.batch_size)
            q=torch.as_tensor(data['q_train'][ix],device=DEVICE);y=torch.as_tensor(data['y_train'][ix],device=DEVICE)
            optimizer.zero_grad(set_to_none=True);loss,_,_=model.ml_loss_fn((q,y))
            if not torch.isfinite(loss):raise RuntimeError('nonfinite training loss')
            loss.backward();torch.nn.utils.clip_grad_value_(solver.nn_model.parameters(),1.)
            optimizer.step();scheduler.step()
            if step%100==0 or step==args.steps:
                with torch.no_grad():
                    val,_,_=model.ml_loss_fn((torch.as_tensor(data['q_val'],device=DEVICE),torch.as_tensor(data['y_val'],device=DEVICE)))
                torch.cuda.synchronize();elapsed=elapsed_prior+time.perf_counter()-t0
                writer.writerow([step,loss.item(),val.item(),elapsed]);log.flush()
                print(f'step={step} train_nll={loss.item():.6f} val_nll={val.item():.6f} elapsed_s={elapsed:.2f}',flush=True)
                if val.item()<best:
                    best=val.item()
                    with (out/'best_weights.pkl').open('wb') as f:pickle.dump(solver.nn_model.state_dict(),f)
                state={'step':step,'best':best,'identity_hash':ident,'model':solver.nn_model.state_dict(),
                    'optimizer':optimizer.state_dict(),'scheduler':scheduler.state_dict(),'elapsed_s':elapsed,
                    'numpy_rng':rng.bit_generator.state,'torch_rng':torch.get_rng_state(),'cuda_rng':torch.cuda.get_rng_state_all()}
                torch.save(state,out/'latest.tmp');(out/'latest.tmp').replace(checkpoint)
                write_json(out/'status.json',{'status':'RUNNING' if step<args.steps else 'PASSED',
                    'step':step,'target_steps':args.steps,'best_validation_nll':best,'elapsed_s':elapsed,
                    'formal_eligible':False,'scope':'engineering debug training, convergence not asserted'})
    write_json(out/'weights_manifest.json',{'weights_sha256':sha256(out/'best_weights.pkl'),
        'dataset_sha256':sha256(data_path),'urdf_sha256':sha256(args.urdf),'network':vars(hp),'identity_hash':ident,
        'steps':args.steps,'formal_eligible':False,'gpu':torch.cuda.get_device_name(),'torch':torch.__version__})

if __name__=='__main__':main()
