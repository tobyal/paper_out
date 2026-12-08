"""Check fixed inputs, historical figures, reused results and frozen planner code."""
import subprocess
from v5_common import *
manifest=read(OUT/'manifest.json');checks={}
for name,digest in manifest['protected_files'].items():
    assert sha(ROOT/name)==digest,name;checks[name]=digest
for row in manifest['tasks']:
    for field,hashfield in [('target','target_sha256'),('initial_path','initial_sha256'),('pool','pool_sha256'),('prior_final_path','prior_final_sha256')]:
        if field in row:
            assert sha(ROOT/row[field])==row[hashfield],row[field];checks[row[field]]=row[hashfield]
for name,digest in manifest['initial_code'].items():assert sha(OUT/'code_initial'/name)==digest,name
upstream={}
for name in ['cppflow','ikflow','jrl']:
    path=ROOT/'external'/name;status=subprocess.check_output(['git','-C',str(path),'status','--porcelain']).decode();assert not status,(name,status)
    upstream[name]=subprocess.check_output(['git','-C',str(path),'rev-parse','HEAD']).decode().strip()
write(OUT/'source_verification.json',dict(status='PASSED',checked_files=len(checks),protected_history_files=len(manifest['protected_files']),
    target_count=162,frozen_initial_code_files=len(manifest['initial_code']),upstream=upstream,files=checks))
print('V5 SOURCE VERIFICATION PASSED',len(checks),flush=True)
