"""Freeze the complete V5 population and verify every reused source identity."""
import csv,json,shutil,subprocess
from collections import Counter
from pathlib import Path
from v42_common import ROOT,cohort,sha,write,load

OUT=ROOT/'results/v5'

def main():
    OUT.mkdir(parents=True,exist_ok=True);(OUT/'logs').mkdir(exist_ok=True)
    prior={r['task']:r for r in cohort() if r['key'].startswith('flow_')}
    with (ROOT/'results/aggregate/v42/final_selection.csv').open() as f:
        final={r['key'][5:]:r for r in csv.DictReader(f) if r['method']=='flow'}
    targets=sorted((ROOT/'results/industrial_nominal/targets/tool_offset_0.59').glob('R*_W*/target.npz'))
    assert len(targets)==162 and len(prior)==33
    rows=[]
    for p in targets:
        task=p.parent.name;d=load(p)
        assert abs(float(d['T_F_TCP'][2,3])-.59)<1e-9
        row=dict(task=task,robot=task[:3],target=str(p.relative_to(ROOT)),target_sha256=sha(p),nodes=len(d['target']),reused=task in prior)
        if task in prior:
            r=prior[task];f=final[task];pool=ROOT/r['pool'];candidate=json.loads((pool.parent/'candidate_summary.json').read_text())
            configuration=json.loads((pool.parent.parent/'manifest.json').read_text())
            assert candidate['k']==64 and configuration['refine_steps']==40 and configuration['seed']==1
            assert sha(ROOT/f['source_path'])==f['source_sha256']
            row.update(initial_path=r['path'],initial_sha256=r['sha256'],initial_success=r['old_success'],initial_seconds=r['old_seconds'],
                pool=r['pool'],pool_sha256=sha(pool),prior_final_path=f['source_path'],prior_final_sha256=f['source_sha256'],
                prior_final_accepted=f['final_20mm_accepted']=='True',prior_replanned=f['replanned']=='True')
        rows.append(row)
    assert dict(Counter(r['robot'] for r in rows))==dict(R11=57,R12=24,R21=57,R22=24)
    assert dict(Counter(r['robot'] for r in rows if not r['reused']))==dict(R11=54,R21=54,R22=21)
    code=OUT/'code_initial'
    if not code.exists():
        shutil.copytree(ROOT/'src',code/'src',ignore=shutil.ignore_patterns('__pycache__','*.pyc','*.egg-info'))
        (code/'scripts').mkdir();shutil.copy2(ROOT/'scripts/v4_collision_plan.py',code/'scripts/v4_collision_plan.py')
    assert sha(code/'scripts/v4_collision_plan.py')==sha(ROOT/'scripts/v4_collision_plan.py')
    protected={}
    for item,digest in json.loads((ROOT/'results/v42/geometry_source_verification.json').read_text())['files'].items():
        assert sha(ROOT/item)==digest,item;protected[item]=digest
    for folder in ['results/paper_submission_8fig','results/paper_final_v3','results/paper_ori2_11fig_private']:
        for p in (ROOT/folder).rglob('*'):
            if p.is_file():protected[str(p.relative_to(ROOT))]=sha(p)
    base_commit=json.loads((OUT/'manifest.json').read_text())['base_commit'] if (OUT/'manifest.json').exists() else subprocess.check_output(['git','-C',str(ROOT),'rev-parse','HEAD']).decode().strip()
    manifest=dict(base_commit=base_commit,
        tasks=rows,configuration=dict(k=64,refine_steps=40,seed=1,initial_budget_s=50,reselection_budget_s=50,
            margins_mm=[0,5,10,20],final_margin_mm=20,tcp_position_mm=.1,tcp_rotation_deg=.1),
        protected_files=protected,initial_code={str(p.relative_to(code)):sha(p) for p in code.rglob('*') if p.is_file()})
    if (OUT/'manifest.json').exists():assert json.loads((OUT/'manifest.json').read_text())==manifest
    else:write(OUT/'manifest.json',manifest)
    print('PREPARED',len(rows),'REUSED',len(prior),'NEW',sum(not r['reused'] for r in rows),'PROTECTED',len(protected),flush=True)

if __name__=='__main__':main()
