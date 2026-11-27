"""Multiple link-local capsules using official JRL differentiable kernels."""
from types import MethodType
from .io import read_json


def attach_capsule_set(robot,filename):
    import torch
    from jrl.config import DEVICE
    model=read_json(filename)
    links=['rail_base']+[j.child for j in robot._end_effector_kinematic_chain]
    entries=model['entries'];caps=torch.tensor([e['capsule'] for e in entries],device=DEVICE)
    link_indices=torch.tensor([links.index(e['link']) for e in entries],device=DEVICE,dtype=torch.long)
    adjacent={tuple(sorted((j.parent,j.child))) for j in robot._end_effector_kinematic_chain}
    pairs=[(i,j) for i in range(len(entries)) for j in range(i+1,len(entries))
           if entries[i]['link']!=entries[j]['link'] and tuple(sorted((entries[i]['link'],entries[j]['link']))) not in adjacent]
    idx0=torch.tensor([p[0] for p in pairs],device=DEVICE);idx1=torch.tensor([p[1] for p in pairs],device=DEVICE)
    def self_distance(self,x,use_qpth=False):
        from jrl.geometry import capsule_capsule_distance_batch
        rows=[]
        for batch in x.split(128):
            frames=self.forward_kinematics(batch,return_full_link_fk=True,dtype=x.dtype)
            t=frames[:,link_indices]
            c0=caps[idx0].expand(len(batch),-1,-1).reshape(-1,7);c1=caps[idx1].expand(len(batch),-1,-1).reshape(-1,7)
            distance=capsule_capsule_distance_batch(c0,t[:,idx0].reshape(-1,4,4),c1,t[:,idx1].reshape(-1,4,4),use_qpth)
            rows.append(distance.reshape(len(batch),-1))
        return torch.cat(rows)
    def env_distance(self,x,cuboid,Tcuboid):
        from jrl.geometry import capsule_cuboid_distance_batch
        t=self.forward_kinematics(x,return_full_link_fk=True,dtype=x.dtype)[:,link_indices]
        b=len(x)*len(caps)
        return capsule_cuboid_distance_batch(caps.expand(len(x),-1,-1).reshape(-1,7),t.reshape(-1,4,4),
            cuboid.expand(b,6),Tcuboid.expand(b,4,4)).reshape(len(x),-1)
    robot.self_collision_distances=MethodType(self_distance,robot)
    robot.env_collision_distances=MethodType(env_distance,robot)
    robot.industrial_collision_manifest=dict(model,pairs=pairs,pair_count=len(pairs))
    return robot
