"""Independent NumPy metrics. Never consumes a planner success flag."""
import numpy as np
from .geometry import angular_distance


def candidate_pose_errors(robot, q, reference):
    """Invalid candidates remain failures in the original denominator."""
    q,reference=np.asarray(q),np.asarray(reference)
    fk=np.full((len(q),7),np.nan);pos=np.full(len(q),np.inf);rot=np.full(len(q),np.inf)
    good_q=np.isfinite(q).all(1)
    if good_q.any():fk[good_q]=robot.forward_kinematics_klampt(q[good_q])
    good=good_q&np.isfinite(fk).all(1)&(np.linalg.norm(fk[:,3:],axis=1)>1e-12)
    pos[good]=np.linalg.norm(fk[good,:3]-reference[good,:3],axis=1)*1000
    rot[good]=np.rad2deg(angular_distance(fk[good,3:],reference[good,3:]))
    return fk,pos,rot,good


def evaluate_path(q, reference, actual, limits, prismatic_indices=(0,),
                  self_collisions=None, env_collisions=None, scene='self_only',
                  position_mm=.1, rotation_deg=.1, revolute_step_deg=7., prismatic_step_mm=20.,
                  continuous_indices=(),formal_eligible=False):
    q,reference,actual,limits=map(lambda a:np.asarray(a,float),(q,reference,actual,limits))
    if q.ndim!=2 or reference.shape!=actual.shape or reference.shape!=(len(q),7) or limits.shape!=(q.shape[1],2) or len(q)==0:
        raise ValueError('invalid_input: shapes')
    if not all(np.isfinite(a).all() for a in (q,reference,actual,limits)):
        return {'status':'FAILED','success':False,'failure_reason':'invalid_input','finite':False}
    if scene not in ('self_only','vehicle_env','kinematics_debug'):
        raise ValueError('unknown collision scope')
    prism=list(prismatic_indices); rev=[i for i in range(q.shape[1]) if i not in prism]
    dq=np.diff(q,axis=0)
    if set(continuous_indices)&set(prism):raise ValueError('prismatic joint cannot wrap')
    for i in continuous_indices:dq[:,i]=(dq[:,i]+np.pi)%(2*np.pi)-np.pi
    pos=np.linalg.norm(reference[:,:3]-actual[:,:3],axis=1)*1000
    rot=np.rad2deg(angular_distance(reference[:,3:],actual[:,3:]))
    max_rev=float(np.rad2deg(np.abs(dq[:,rev]).max(initial=0)))
    max_prism=float(1000*np.abs(dq[:,prism]).max(initial=0))
    violated=(q<limits[:,0])|(q>limits[:,1])
    self_missing=self_collisions is None and scene!='kinematics_debug'
    env_missing=env_collisions is None and scene=='vehicle_env'
    sc=None if self_collisions is None else np.asarray(self_collisions,bool)
    ec=None if env_collisions is None else np.asarray(env_collisions,bool)
    for v in (sc,ec):
        if v is not None and v.shape!=(len(q),):raise ValueError('collision mask must have one value per state')
    conditions={'pose':bool(pos.max()<=position_mm and rot.max()<=rotation_deg),
                'limits':not bool(violated.any()),'continuity':max_rev<=revolute_step_deg and max_prism<=prismatic_step_mm,
                'self_collision':not self_missing and (sc is None or not bool(sc.any())),
                'environment_collision':not env_missing and (ec is None or not bool(ec.any()))}
    passed=all(conditions.values())
    return {'status':'BLOCKED' if self_missing or env_missing else ('PASSED' if passed else 'FAILED'),
            'success':passed,'scene':scene,'industrial_success':passed and scene=='vehicle_env' and formal_eligible,
            'finite':True,'conditions':conditions,'pos_err_mm':{'mean':float(pos.mean()),'max':float(pos.max()),'p95':float(np.percentile(pos,95))},
            'rot_err_deg':{'mean':float(rot.mean()),'max':float(rot.max())},
            'mjac_revolute_deg':max_rev,'mjac_prismatic_mm':max_prism,
            'motion_revolute_rad':float(np.abs(dq[:,rev]).sum()),'motion_prismatic_m':float(np.abs(dq[:,prism]).sum()),
            'limit_violating_states':int(violated.any(axis=1).sum()),
            'self_colliding_states':None if sc is None else int(sc.sum()),
            'env_colliding_states':None if ec is None else int(ec.sum()),
            'min_clearance_m':None,'per_sample_pos_err_mm':pos.tolist(),'per_sample_rot_err_deg':rot.tolist(),
            'thresholds':dict(position_mm=position_mm,rotation_deg=rotation_deg,revolute_step_deg=revolute_step_deg,prismatic_step_mm=prismatic_step_mm),
            'continuous_indices':list(continuous_indices),'collision_count_basis':'states'}
