"""Correct acceptance-scope metadata, preserving every original artifact."""
import shutil
from pathlib import Path
from industrial_cppflow.io import read_json,write_json,sha256

changes=[]
for file in Path('results/E0').rglob('sensitivity_1mm.json'):
    m=read_json(file)
    if m.get('industrial_success'):
        backup=file.with_name('sensitivity_1mm.original.json')
        if backup.exists():raise FileExistsError(backup)
        before=sha256(file);shutil.copy2(file,backup);m['industrial_success']=False
        m['scope_correction']='E0 is an official benchmark, not a calibrated ABB industrial acceptance run; numerical metrics unchanged'
        write_json(file,m);changes.append({'path':str(file),'original_sha256':before,'original_backup':str(backup),'new_sha256':sha256(file),'changed_field':'industrial_success: true -> false'})
if changes:write_json('results/environment/acceptance_scope_corrections.json',changes)
print('Corrected scope metadata for',len(changes),'artifacts; numerical results unchanged')
