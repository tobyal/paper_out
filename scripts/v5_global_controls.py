"""Synthetic controls for conservative threshold refusal and interval collision."""
from pathlib import Path
import numpy as np
from v5_common import OUT,write
from v5_audit_global import audit
from v42_audit import audit as original
class Bounds:
    def pair_displacement(self,dq):return np.r_[np.full(42,abs(dq[0])),np.zeros(15)]
class Scene:
    def __init__(self,mode):self.bounds=Bounds();self.pairs=[('test_body','test_obstacle')]*57;self.mode=mode
    def base(self,T):pass
    def query(self,q):
        d=.0100000000001 if self.mode=='environment_band' else 1.
        self_d=5e-10 if self.mode=='self_band' else 1.
        if self.mode=='crossing':d=max(0.,abs(q[0])-.1)
        distance=np.r_[np.full(42,d),np.full(15,self_d)];hits=np.zeros(57,bool)
        if self.mode=='crossing' and abs(q[0])<=.1:hits[:42]=True
        return distance,hits
out=OUT/'global_controls';out.mkdir(parents=True,exist_ok=True);results=[]
for mode in ['environment_band','self_band','crossing']:
    q=np.zeros((2,7));q[:,0]=[-.001,.001] if mode!='crossing' else [-1.,1.]
    data=dict(q=q,T_C_B0=np.eye(4));identity=dict(key=mode,scope='SYNTHETIC_CONTROL_ONLY')
    old=original(Scene(mode),data,out/(mode+'_original'),identity,max_depth=4)
    new=audit(Scene(mode),data,out/(mode+'_guarded'),identity,max_depth=4)
    assert all(old['results'][kind]['margins']==new['results'][kind]['margins'] for kind in ['source','lod','self'])
    if mode=='crossing':assert new['results']['source']['node_intersections']==0 and new['results']['source']['intermediate_intersections']>0
    else:assert new['queries']==2 and old['queries']>new['queries'] and new['numerical_guard_leaves']>0
    results.append(dict(control=mode,old_queries=old['queries'],new_queries=new['queries'],margin_decisions_identical=True))
data=dict(q=np.array([[-1.,0,0,0,0,0,0],[1.,0,0,0,0,0,0]]),T_C_B0=np.eye(4))
limited=audit(Scene('crossing'),data,out/'bounded_unknown',dict(key='bounded_unknown',scope='SYNTHETIC_CONTROL_ONLY'),max_seconds=0)
assert limited['unresolved_leaves']==1 and not limited['results']['source']['margins']['0'] and limited['results']['source']['intermediate_intersections']==0
results.append(dict(control='exhausted_budget_is_unknown_not_pass_or_collision',passed=True))
class Shifted(Scene):
    def query(self,q):
        return np.r_[np.full(42,abs(q[0]-.013)+.006),np.ones(15)],np.zeros(57,bool)
data=dict(q=np.array([[-.04,0,0,0,0,0,0],[.04,0,0,0,0,0,0]]),T_C_B0=np.eye(4))
old=original(Shifted('shifted'),data,out/'shifted_old',dict(key='shifted'),max_depth=12)
new=audit(Shifted('shifted'),data,out/'shifted_global',dict(key='shifted'),max_depth=12)
assert all(old['results'][kind]['margins']==new['results'][kind]['margins'] for kind in ['source','lod','self'])
assert new['queries']<old['queries']
results.append(dict(control='whole_path_threshold_witness_reuse',old_queries=old['queries'],new_queries=new['queries'],margin_decisions_identical=True))
write(out/'verification.json',dict(status='PASSED',controls=results,scope='Synthetic diagnostics, not industrial outcomes'))
print('FIVE GLOBAL WITNESS CONTROLS PASSED',flush=True)
