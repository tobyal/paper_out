"""Build scalar V4.2 evidence from saved audits; never publish CAD or joint paths."""
import csv,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from v42_common import *
from industrial_cppflow.geometry import tool_poses,angular_distance

PUBLIC=ROOT/'results/aggregate/v42'
def read(p):return json.loads(Path(p).read_text())
def table(name,rows):
    with (PUBLIC/(name+'.csv')).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
def no_containment(r):return not (r['closed_inside'] or r['open_inside'] or r.get('unresolved_ambiguous',r['ambiguous']))
def clear(r,margin=20):
    return r['results']['source']['margins'][str(margin)] and r['results']['lod']['margins'][str(margin)] and r['results']['self']['margins']['0']

def main():
    PUBLIC.mkdir(parents=True,exist_ok=True);cohorts={};containment={};inputs={};audit_rows=[];witness=[]
    resolution_path=OUT/'containment_resolutions.json';resolutions=read(resolution_path)['results'];inputs[str(resolution_path.relative_to(ROOT))]=sha(resolution_path)
    table('containment_resolutions',[dict(key=r['original']['key'],sample=r['original']['sample'],link=r['original']['link'],car=r['original']['car'],
        component_vertices=r['component_vertices'],separating_plane_min_gap_mm=r['separating_plane_min_gap_mm'],resolved=r['resolved_disjoint_by_supporting_plane']) for r in resolutions])
    for method in ['flow','numeric','repairs']:
        p=OUT/('audit_'+method)/'audit.json';c=OUT/('containment_'+method+('_b' if method=='numeric' else ''))/'audit.json'
        cohorts[method]=read(p)['paths'];containment[method]=read(c)['paths'];inputs[str(p.relative_to(ROOT))]=sha(p);inputs[str(c.relative_to(ROOT))]=sha(c)
        for key,ct in containment[method].items():
            resolved=sum(r['original']['key']==key and r['query_sha256']==ct['query_sha256'] and r['resolved_disjoint_by_supporting_plane'] for r in resolutions)
            assert resolved<=ct['ambiguous'];ct['unresolved_ambiguous']=ct['ambiguous']-resolved
        for r in cohorts[method]:
            key=r['identity']['key'];ct=containment[method][key];rs=r['results'];assert ct['query_sha256']==r['query_sha256']
            audit_rows.append(dict(cohort=method,key=key,old_success=r['identity']['old_success'],nodes=r['nodes'],queries=r['queries'],
                source_node_hits=rs['source']['node_intersections'],source_intermediate_hits=rs['source']['intermediate_intersections'],
                lod_node_hits=rs['lod']['node_intersections'],lod_intermediate_hits=rs['lod']['intermediate_intersections'],
                self_node_hits=rs['self']['node_intersections'],self_intermediate_hits=rs['self']['intermediate_intersections'],
                source_sampled_min_mm=rs['source']['sampled_min_mm'],source_interval_lower_mm=rs['source']['interval_lower_mm'],
                lod_sampled_min_mm=rs['lod']['sampled_min_mm'],lod_interval_lower_mm=rs['lod']['interval_lower_mm'],
                self_sampled_min_mm=rs['self']['sampled_min_mm'],self_interval_lower_mm=rs['self']['interval_lower_mm'],
                source_lod_hit_disagreements=r['source_lod_hit_disagreements'],unresolved_leaves=r['unresolved_leaves'],
                closed_component_inclusion=ct['closed_inside'],open_inside_indication=ct['open_inside'],ambiguous_parity=ct['ambiguous'],unresolved_ambiguous=ct['unresolved_ambiguous'],
                valid_surface_interval_20mm=clear(r),containment_diagnostic_clear=no_containment(ct),audit_seconds=r['seconds'],path_sha256=r['identity']['sha256']))
            d=load(OUT/('audit_'+method)/key/'queries.npz');assert sha(OUT/('audit_'+method)/key/'queries.npz')==r['query_sha256']
            for i in np.flatnonzero(d['intersection'][:,:21].any(1)):
                pairs=[NAMES[j//3]+'/'+list(VEHICLE)[j%3] for j in np.flatnonzero(d['intersection'][i,:21])]
                witness.append(dict(cohort=method,key=key,query_record=int(i),saved_node=bool(d['node'][i]),segment_or_node_zero_based=int(d['segment'][i]),alpha=float(d['alpha'][i]),pairs=';'.join(pairs)))
    assert len(cohorts['flow'])==len(cohorts['numeric'])==33
    table('path_audit',audit_rows)
    if witness:table('intersection_witnesses',witness)
    repaired={r['identity']['key']:r for r in cohorts['repairs'] if not r['identity']['key'].endswith('_dense')}
    pool_rows={r['key']:r for r in cohort()};final=[];repairs=[];versions={}
    for folder in ['replan20_fast','replan20_remaining']:
        for p in sorted((OUT/folder).glob('*/metrics.json')):
            m=read(p);key=p.parent.name;versions[key]=(p,m);assert m['success']
            assert key in repaired and sha(p.parent/'path.npz')==repaired[key]['identity']['sha256']
            original=load(ROOT/pool_rows[key]['path']);new=load(p.parent/'path.npz')
            for field in ['target','T_C_B0','T_C_O','T_F_TCP']:assert np.array_equal(original[field],new[field]),(key,field)
            assert not np.array_equal(original['q'],new['q'])
    sensitivity=[]
    for method in ['flow','numeric']:
        for margin in [0,5,10,20]:
            passed=sum(r['identity']['old_success'] and clear(r,margin) and no_containment(containment[method][r['identity']['key']]) for r in cohorts[method])
            sensitivity.append(dict(method=method,nominal_margin_mm=margin,attempts=33,accepted=passed))
        for old in cohorts[method]:
            key=old['identity']['key'];new=repaired.get(key,old);ct=containment['repairs' if key in repaired else method][key]
            passed=bool((read(versions[key][0])['success'] if key in repaired else old['identity']['old_success']) and clear(new) and no_containment(ct))
            final.append(dict(key=key,method=method,old_success=old['identity']['old_success'],replanned=key in repaired,final_20mm_accepted=passed,
                old_source_sampled_min_mm=old['results']['source']['sampled_min_mm'],source_sampled_min_mm=new['results']['source']['sampled_min_mm'],
                source_interval_lower_mm=new['results']['source']['interval_lower_mm'],lod_interval_lower_mm=new['results']['lod']['interval_lower_mm'],
                source_path= new['identity']['path'],source_sha256=new['identity']['sha256']))
            if key in repaired:
                p,m=versions[key];repairs.append(dict(key=key,old_source_min_mm=old['results']['source']['sampled_min_mm'],new_source_min_mm=new['results']['source']['sampled_min_mm'],
                    new_interval_lower_mm=new['results']['source']['interval_lower_mm'],new_lod_min_mm=new['results']['lod']['sampled_min_mm'],
                    incremental_seconds=m['measured_incremental_seconds'],mask_seconds=m['mask_seconds'],interval_seconds=m['interval']['seconds'],
                    first_valid_incremental_seconds=m['first_valid_incremental_seconds'],kinematic_position_mm=m['pos_err_mm']['max'],
                    kinematic_rotation_deg=m['rot_err_deg']['max'],independently_accepted=passed,source_path_sha256=sha(p.parent/'path.npz')))
    table('clearance_sensitivity',sensitivity);table('final_selection',final);table('necessary_repairs',repairs)
    sims=[]
    for key in sorted(repaired):
        folder=OUT/'validation'/key;d=read(folder/'dense/dense_validation.json');v=read(folder/'isaac/validation.json')
        ref=load(folder/'dense/reference.npz');sim=load(folder/'isaac/measurements.npz');assert np.array_equal(ref['q'],sim['q'])
        assert d['source_sha256']==repaired[key]['identity']['sha256']
        assert np.array_equal(ref['poses'],sim['reference'])
        queue=read(OUT/'isaac_queue.json');entry=next(r for r in queue if r['key']==key)
        assert entry['reference_sha256']==sha(folder/'dense/reference.npz') and entry['exit_code']==0
        dense=next(r for r in cohorts['repairs'] if r['identity']['key']==key+'_dense');assert dense['identity']['sha256']==sha(folder/'dense/reference.npz')
        actual=tool_poses(sim['actual'],ref['T_F_TCP']);target=ref['nominal_tcp_target']
        pos=float(np.linalg.norm(actual[:,:3]-target[:,:3],axis=1).max()*1000);rot=float(np.rad2deg(angular_distance(actual[:,3:],target[:,3:])).max())
        okay=pos<=.1 and rot<=.1 and d['pose_status']=='PASSED' and clear(dense) and no_containment(containment['repairs'][key+'_dense'])
        sims.append(dict(key=key,original_nodes=d['original_samples'],dense_states=len(ref['q']),tcp_position_max_mm=pos,tcp_rotation_max_deg=rot,
            dense_source_min_mm=dense['results']['source']['sampled_min_mm'],dense_source_interval_lower_mm=dense['results']['source']['interval_lower_mm'],
            passed=okay,commanded_q_bitwise_equal=True,reference_sha256=sha(folder/'dense/reference.npz'),measurement_sha256=sha(folder/'isaac/measurements.npz')))
        assert okay,(key,sims[-1])
    table('simulation_results',sims)
    summary=dict(status='COMPLETED_WITH_MODEL_SCOPE_LIMITS',old_paths=66,unique_tasks=33,replanned_paths=len(repaired),simulations=len(sims),
        old_queries={k:sum(r['queries'] for r in cohorts[k]) for k in ['flow','numeric']},
        old_nodes={k:sum(r['nodes'] for r in cohorts[k]) for k in ['flow','numeric']},
        final_success={m:sum(r['final_20mm_accepted'] for r in final if r['method']==m) for m in ['flow','numeric']},
        containment={k:dict(tested=sum(r['candidate_pairs'] for r in c.values()),closed_inside=sum(r['closed_inside'] for r in c.values()),
            open_inside=sum(r['open_inside'] for r in c.values()),ambiguous=sum(r['ambiguous'] for r in c.values()),unresolved_ambiguous=sum(r['unresolved_ambiguous'] for r in c.values())) for k,c in containment.items()},
        old_success_surface_misses=[r['identity']['key'] for method in ['flow','numeric'] for r in cohorts[method] if r['identity']['old_success'] and not clear(r,0)],
        inputs=inputs,scope='Nominal main-chain and three vehicle surface meshes; open CAD semantics and absent hardware remain limitations; cached-pool repair times are incremental')
    write(PUBLIC/'summary.json',summary)
    plt.rcParams.update({'font.size':9,'pdf.fonttype':42,'svg.fonttype':'none','axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(1,2,figsize=(10.5,4.0))
    for method,color in [('flow','#426C96'),('numeric','#B67A49')]:
        r=[r for r in sensitivity if r['method']==method];axes[0].plot([x['nominal_margin_mm'] for x in r],[x['accepted'] for x in r],'o-',label=method,color=color)
    axes[0].set(xlabel='Required environment separation (mm)',ylabel='Accepted saved paths / 33',xticks=[0,5,10,20],ylim=(0,34));axes[0].legend();axes[0].grid(alpha=.2)
    x=np.arange(len(repairs));axes[1].bar(x-.18,[r['old_source_min_mm'] for r in repairs],.36,label='V4.1 saved',color='#B67A49')
    axes[1].bar(x+.18,[r['new_source_min_mm'] for r in repairs],.36,label='V4.2 repaired',color='#426C96');axes[1].axhline(20,color='black',ls=':',lw=1)
    axes[1].set(xticks=x,xticklabels=[r['key'].replace('flow_','') for r in repairs],ylabel='Sampled minimum source distance (mm)');axes[1].tick_params(axis='x',rotation=20);axes[1].legend()
    axes[0].set_title('(a) Full saved cohort, interval + inclusion audit',loc='left',fontsize=10)
    axes[1].set_title('(b) Necessary geometric repairs',loc='left',fontsize=10)
    fig.tight_layout()
    for ext in ['png','pdf','svg']:fig.savefig(PUBLIC/('clearance_results.'+ext),dpi=300)
    plt.close(fig);print(json.dumps(summary,indent=2),flush=True)

if __name__=='__main__':main()
