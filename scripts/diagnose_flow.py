"""Audit trained flow conventions and conditional dependence before retraining."""
import argparse,time
from pathlib import Path
import numpy as np
import torch
from industrial_cppflow.io import write_json,sha256
from industrial_cppflow.learning import load_solver
from industrial_cppflow.geometry import angular_distance
from jrl.config import DEVICE
from jrl.utils import set_seed

def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--checkpoint-root',required=True)
    p.add_argument('--output-root',required=True);a=p.parse_args();set_seed(0)
    solver=load_solver(a.urdf,a.checkpoint_root);robot=solver.robot
    with np.load(Path(a.checkpoint_root)/'dataset.npz') as archive:
        data={key:archive[key] for key in archive.files}
    records={};arrays={}
    with torch.inference_mode():
        for split in ('train','val','test'):
            q=torch.tensor(data['q_'+split][:1000],device=DEVICE);y=torch.tensor(data['y_'+split][:1000],device=DEVICE)
            c=torch.cat([y,torch.zeros(len(y),1,device=DEVICE)],dim=1)
            x=torch.cat([q,torch.zeros(len(q),solver.network_width-robot.ndof,device=DEVICE)],dim=1)
            z,logdet=solver.nn_model(x,c=c);xr,_=solver.nn_model(z,c=c,rev=True)
            def nll(cond):
                zz,jj=solver.nn_model(x,c=cond);return float((.5*zz.square().sum(1)-jj).mean())
            perm=torch.roll(torch.arange(len(y),device=DEVICE),17)
            cq=c.clone();cq[:,3:7]=c[perm,3:7]
            cp=c.clone();cp[:,:3]=c[perm,:3]
            sign=c.clone();sign[:,3:7]*=-1
            fk=robot.forward_kinematics(q).cpu().numpy();kl=robot.forward_kinematics_klampt(q.cpu().numpy())
            yn=y.cpu().numpy();latent=torch.randn_like(z)
            sampled,_=solver.nn_model(latent,c=c,rev=True);qs=sampled[:,:robot.ndof]
            generated=robot.forward_kinematics(qs).cpu().numpy()
            limits=np.asarray(robot.actuated_joints_limits);qn=qs.cpu().numpy()
            records[split]={'n':len(q),'roundtrip_q_max':float((xr[:,:robot.ndof]-q).abs().max()),
                'cache_fk_position_max_mm':float(np.linalg.norm(fk[:,:3]-yn[:,:3],axis=1).max()*1000),
                'cache_fk_rotation_max_deg':float(np.rad2deg(angular_distance(fk[:,3:],yn[:,3:])).max()),
                'klampt_fk_position_max_mm':float(np.linalg.norm(kl[:,:3]-yn[:,:3],axis=1).max()*1000),
                'klampt_fk_rotation_max_deg':float(np.rad2deg(angular_distance(kl[:,3:],yn[:,3:])).max()),
                'quat_norm_max_error':float(np.abs(np.linalg.norm(yn[:,3:],axis=1)-1).max()),
                'negative_qw_fraction':float((yn[:,3]<0).mean()),
                'nll_actual':nll(c),'nll_quaternion_shuffled':nll(cq),'nll_position_shuffled':nll(cp),'nll_quaternion_sign_flipped':nll(sign),
                'encoded_latent_mean':z.mean(0).cpu().tolist(),'encoded_latent_std':z.std(0).cpu().tolist(),
                'raw_position_mean_mm':float(np.linalg.norm(generated[:,:3]-yn[:,:3],axis=1).mean()*1000),
                'raw_rotation_mean_deg':float(np.rad2deg(angular_distance(generated[:,3:],yn[:,3:])).mean()),
                'out_of_limits_fraction':float(((qn<limits[:,0])|(qn>limits[:,1])).any(1).mean())}
            arrays.update({split+'_encoded_latent':z.cpu().numpy(),split+'_generated_q':qn})
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    write_json(out/'diagnostics.json',{'scope':'existing official flow model, no LM; zero padding/no SoftFlow noise for audit',
        'weights_sha256':sha256(Path(a.checkpoint_root)/'best_weights.pkl'),'source_sha256':sha256(__file__),'splits':records})
    np.savez_compressed(out/'diagnostics.npz',**arrays)
    print(records,flush=True)

if __name__=='__main__':main()
