"""V5 paths and identity checks; historical arrays are read-only."""
import json,time,os
from pathlib import Path
from v42_common import ROOT,sha,write,load
OUT=ROOT/'results/v5'
def read(p):
    for retry in range(20):
        try:return json.loads(Path(p).read_text())
        except json.JSONDecodeError:
            if retry==19:raise
            time.sleep(.05)
def write(p,data):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True);temp=p.with_name(p.name+'.tmp.'+str(os.getpid()))
    temp.write_text(json.dumps(data,ensure_ascii=False,indent=2));temp.replace(p)
def population():return read(OUT/'manifest.json')['tasks']
def initial(row):
    if row['reused']:return dict(row)
    root=OUT/'initial'/row['task'];hashes=read(root/'artifacts.json')
    for name,digest in hashes.items():assert sha(root/name)==digest,(row['task'],name)
    m=read(root/'mesh_on/metrics.json');p=root/'mesh_on/path.npz';pool=root/'candidates.npz'
    return dict(row,initial_path=str(p.relative_to(ROOT)),initial_sha256=sha(p),initial_success=m['success'],
        initial_seconds=m['measured_online_seconds'],pool=str(pool.relative_to(ROOT)),pool_sha256=sha(pool))
def clear(summary,margin=20):
    r=summary['results']
    # A lower margin can be certified even if a different threshold is unresolved.
    return bool(r['source']['margins'][str(margin)] and r['lod']['margins'][str(margin)] and r['self']['margins']['0'])
def wait_initial(row):
    if row['reused']:return initial(row)
    while not (OUT/'initial'/row['task']/'artifacts.json').exists():
        state=read(OUT/'initial_execution.json')
        if state['status']!='RUNNING':raise RuntimeError('Initial queue stopped before '+row['task'])
        time.sleep(3)
    return initial(row)
def historical_containment(folder):
    folder=Path(folder)
    if folder.parent.name not in ['audit_flow','audit_repairs'] or folder.parent.parent.name!='v42':return None
    group='flow' if folder.parent.name=='audit_flow' else 'repairs'
    path=ROOT/'results/v42'/('containment_'+group)/'audit.json';ct=read(path)['paths'][folder.name]
    summary=read(folder/'summary.json');assert ct['query_sha256']==summary['query_sha256']
    resolutions=read(ROOT/'results/v42/containment_resolutions.json')['results']
    resolved=sum(r['original']['key']==folder.name and r['query_sha256']==ct['query_sha256'] and r['resolved_disjoint_by_supporting_plane'] for r in resolutions)
    return dict(reused=True,source=str(path.relative_to(ROOT)),source_sha256=sha(path),key=folder.name,query_sha256=ct['query_sha256'],
        passed=not(ct['closed_inside'] or ct['open_inside'] or ct['ambiguous']-resolved),raw_ambiguous=ct['ambiguous'],resolved=resolved)
