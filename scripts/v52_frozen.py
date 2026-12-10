"""Verify private V5/V5.1 results against the frozen delivery manifests."""
from v5_common import ROOT,read,write,sha
def main():
    old=ROOT/'deliveries';records=[]
    for version,path in [('v5',old/'industrial_cppflow_v5_20261209.manifest.json'),('v51',old/'v51_failure_study_20261209.manifest.json')]:
        entries=read(path)['files']
        if isinstance(entries,dict):entries=[dict(path=p,sha256=d) for p,d in entries.items()]
        rows=[r for r in entries if r['path'].startswith(f'results/{version}/')]
        for r in rows:assert sha(ROOT/r['path'])==r['sha256'],r['path']
        records.append(dict(version=version,verified=len(rows),manifest_sha256=sha(path)))
    write(ROOT/'results/v52/frozen.json',dict(status='PASSED',records=records))
if __name__=='__main__':main()
