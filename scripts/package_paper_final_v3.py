"""Package final figures and provenance with explicit public/private separation."""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT=Path(__file__).resolve().parents[1]


def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--tag',required=True);a=p.parse_args()
    assert a.tag and all(c.isalnum() or c in '_-' for c in a.tag)
    public=ROOT/'results/paper_final_v3';private=ROOT/'results/paper_final_v3_private'
    verify=json.loads((public/'delivery_verification.json').read_text());assert verify['status']=='PASSED'
    assert verify['figure_format_files']==48
    for item in verify['artifacts']:assert sha(ROOT/item['path'])==item['sha256']
    review=json.loads((private/'combined_pdf_manifest.json').read_text())
    assert review['status']=='PASSED' and len(review['pages'])==16
    assert sha(private/'PAPER_FINAL_V3_FIGURES.pdf')==review['combined_sha256']
    allowed={'.png','.pdf','.svg','.csv','.json','.md','.py','.log'}
    public_files=[f for f in sorted(public.iterdir()) if f.is_file() and f.suffix in allowed and not f.name.startswith('review_')]
    scripts=['paper_final_v3.py','render_paper_final_v3.py','verify_paper_final_v3.py','review_paper_final_v3.py','package_paper_final_v3.py',
             'final_paper_experiments.py','final_paper_diagrams.py','paper_final_v2_data.py','paper_final_v2.py','paper_collision_figures.py']
    public_files += [ROOT/'scripts'/s for s in scripts]+[ROOT/'docs/PROGRESS.md']
    # No original CAD, NPZ commands, weights, or runtime files in either figure ZIP.
    # The private archive holds figure-derived CSVs, raw render frames and hashes.
    private_files=[f for f in sorted(private.rglob('*')) if f.is_file() and not f.is_symlink()
                   and f.suffix in allowed and '__pycache__' not in f.parts and 'pdf_review' not in f.parts]
    outputs=[];destination=ROOT/'deliveries';destination.mkdir(exist_ok=True)
    commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    for label,files,scope in [('public',public_files,'PUBLIC: 8 figure groups, scalar tables, captions and plotting code'),
                             ('private',public_files+private_files,'PRIVATE: all 16 figure groups, source render frames, captions, code and derived TCP/joint tables; authorized local/server only')]:
        name=f'CppFlow_paper_final_v3_{label}_{a.tag}.zip';archive=destination/name
        assert not archive.exists(),'Preserve previous archive: '+name
        paths={f.relative_to(ROOT).as_posix():sha(f) for f in files}
        assert len(paths)==len(files),'Duplicate archive members'
        for file in files:assert not file.is_symlink() and file.resolve().is_relative_to(ROOT)
        manifest=dict(scope=scope,source_commit=commit,frozen_research_commit='b478fd1b7ae8bf5c695618f6539ffab57784f11c',
                      files=paths,new_algorithm_experiments=False,new_physics_replays=False,
                      requires='Existing private V3/V4.1/V4.2 evidence, CAD and runtime for full source reproduction')
        with ZipFile(archive,'x',compression=ZIP_DEFLATED,compresslevel=6) as z:
            for file in files:z.write(file,'industrial_cppflow/'+file.relative_to(ROOT).as_posix())
            z.writestr('PACKAGE_MANIFEST.json',json.dumps(manifest,ensure_ascii=False,indent=2))
            z.writestr('README.txt','Open industrial_cppflow/results/paper_final_v3/FIGURE_INDEX.md.\n'+scope+'\n')
        with ZipFile(archive) as z:
            assert z.testzip() is None
            for path,digest in paths.items():assert hashlib.sha256(z.read('industrial_cppflow/'+path)).hexdigest()==digest
        outputs.append(dict(file=name,bytes=archive.stat().st_size,sha256=sha(archive),verified_files=len(files),scope=scope))
    receipt=dict(status='PASSED',source_commit=commit,archives=outputs)
    (destination/f'paper_final_v3_archives_{a.tag}.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(receipt,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':main()
