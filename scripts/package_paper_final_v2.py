"""Package approved figure outputs; never include raw CAD, q files, or weights."""
import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED

ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--tag',required=True);a=p.parse_args()
    public=ROOT/'results/paper_final_v2';private=ROOT/'results/paper_final_v2_private'
    verification=json.loads((public/'delivery_verification.json').read_text());assert verification['status']=='PASSED'
    delivery=json.loads((private/'DELIVERY.json').read_text());render=private/delivery['reused_node_directory'];scene=private/delivery['selected_scene_directory']
    manifest=json.loads((render/'render_manifest.json').read_text())
    allowed={'.png','.pdf','.svg','.csv','.json','.md'}
    public_files=[f for f in sorted(public.iterdir()) if f.is_file() and f.suffix in allowed and not f.name.startswith('review_')]
    # Explicit code list; no broad copy of the source/asset directories.
    scripts=['final_paper_experiments.py','render_final_paper.py','final_paper_diagrams.py',
        'verify_final_paper.py','package_final_paper.py','paper_figures.py',
        'paper_final_v2.py','paper_final_v2_data.py','render_paper_final_v2_scene.py','verify_paper_final_v2.py','package_paper_final_v2.py']
    public_files += [ROOT/'scripts'/s for s in scripts]+[ROOT/'docs/PROGRESS.md']
    private_files=[]
    for name in delivery['private_figures']:
        private_files += [private/(name+'.'+ext) for ext in ['pdf','svg','png']]
    private_files += [private/s for s in ['DELIVERY.json','revision_geometry_verification.json','E5_04_joint_path_values.csv','README.md']]
    private_files += [render/f['image'] for f in manifest['frames']]+[render/'render_manifest.json']
    scene_manifest=json.loads((scene/'render_manifest.json').read_text())
    private_files += [scene/f['image'] for f in scene_manifest['frames']]+[scene/'render_manifest.json',scene/'reference_path_audit.json']
    for item in verification['artifacts']:assert sha(ROOT/item['path'])==item['sha256']
    for f in manifest['frames']:assert sha(render/f['image'])==f['image_sha256']
    archive_dir=ROOT/'deliveries';archive_dir.mkdir(exist_ok=True)
    outputs=[]
    for suffix,files,scope in [('公开',public_files,'PUBLIC: scalar figures, method framework, captions and plotting scripts'),
            ('私有完整版',public_files+private_files,'PRIVATE: all 39 figure files, scalar tables, saved joint values, captions, code and 13 source render frames; local/server only')]:
        name='CppFlow_论文最终图表V2_'+suffix+'_'+a.tag+'.zip';archive=archive_dir/name
        assert not archive.exists(),'Preserve existing archive: '+name
        sources={f.relative_to(ROOT).as_posix():sha(f) for f in files}
        proof=dict(scope=scope,files=sources,new_experiments=False)
        with ZipFile(archive,'x',compression=ZIP_DEFLATED,compresslevel=6) as z:
            for f in files:z.write(f,'industrial_cppflow/'+f.relative_to(ROOT).as_posix())
            z.writestr('PACKAGE_MANIFEST.json',json.dumps(proof,ensure_ascii=False,indent=2))
            z.writestr('README.txt','Open industrial_cppflow/results/paper_final_v2/FIGURE_INDEX.md for figures, captions, data scope and reproduction.\n'+scope+'\n')
        with ZipFile(archive) as z:
            assert z.testzip() is None
            for path,digest in sources.items():assert hashlib.sha256(z.read('industrial_cppflow/'+path)).hexdigest()==digest
        outputs.append(dict(name=name,bytes=archive.stat().st_size,sha256=sha(archive),source_file_count=len(files),archive_file_count=len(files)+2,zip_test='PASSED',scope=scope))
    receipt=dict(status='PASSED',archives=outputs)
    (archive_dir/('paper_final_v2_archives_'+a.tag+'.json')).write_text(json.dumps(receipt,ensure_ascii=False,indent=2))
    print(json.dumps(receipt,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
