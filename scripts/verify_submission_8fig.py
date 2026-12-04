"""Verify the frozen eight-figure submission; all checks read saved evidence."""
import argparse
import json
import re
import subprocess
from pathlib import Path
import xml.etree.ElementTree as ET
from PIL import Image
from paper_submission_8fig import ROOT, OUT, PRIVATE, BASE, BASE_PRIVATE, sha, read, write

def main():
    p=argparse.ArgumentParser();p.add_argument('--visual-reviewed',action='store_true');a=p.parse_args()
    data=read(PRIVATE/'figure_sources.json');assert data['script_sha256']==sha(ROOT/'scripts/paper_submission_8fig.py')
    for path,digest in data['sources'].items():assert sha(ROOT/path)==digest,path
    old=read(BASE/'delivery_verification.json')
    for item in old['artifacts']:assert sha(ROOT/item['path'])==item['sha256']
    history=PRIVATE/'history/fig07_intersection_20261204'
    revised=data.get('revision')=='Figure 7 clearance-only comparison'
    if revised:
        previous=read(history/'FREEZE_MANIFEST.json')
        unchanged=[x for x in previous['artifacts'] if '/Fig' in x['path'] and '/Fig07_' not in x['path']]
        assert len(unchanged)==21
        for item in unchanged:assert sha(ROOT/item['path'])==item['sha256']
        for item in previous['artifacts']:
            if '/Fig07_' in item['path']:assert sha(history/Path(item['path']).name)==item['sha256']
        assert data['figures']['7']['title']=='几何间距约束下的机器人构型优化对比'
        assert data['figures']['7']['origin']=='E4-4'
        pairs=data['checks']['configuration_pairs']
        assert [x['key'] for x in pairs]==['R12_W002_V41','R12_W002_V42','R22_W024_V41','R22_W024_V42']
        assert [x['node'] for x in pairs]==[1]*4 and [x['total'] for x in pairs]==[12,12,131,131]
        assert [round(x['node_gap_mm'],2) for x in pairs]==[15.33,279.63,10.10,130.06]
    captions=read(ROOT/'docs/paper_submission_8fig_captions.json');assert set(captions)==set(map(str,range(1,9)))
    artifacts=[]
    for i in range(1,9):
        f=data['figures'][str(i)];base=PRIVATE if f['private'] else OUT
        for ext in ['pdf','svg','png']:
            path=base/(f['name']+'.'+ext);assert path.stat().st_size>1000
            if ext=='png':
                with Image.open(path) as im:
                    assert all(abs(v-600)<.1 for v in im.info['dpi'])
                    assert all(abs(v-mm/25.4*600)<2 for v,mm in zip(im.size,f['size_mm']));im.verify()
            elif ext=='svg':
                svg=ET.parse(path).getroot();ns='{http://www.w3.org/2000/svg}'
                assert svg.findall('.//'+ns+'text')
                assert bool(svg.findall('.//'+ns+'image'))==f['private']
            else:
                info=subprocess.check_output(['pdfinfo',str(path)],text=True)
                assert re.search(r'Pages:\s+1\b',info)
                wh=re.search(r'Page size:\s+([\d.]+) x ([\d.]+) pts',info)
                assert wh and all(abs(float(v)-mm/25.4*72)<.05 for v,mm in zip(wh.groups(),f['size_mm']))
                fonts=subprocess.check_output(['pdffonts',str(path)],text=True).splitlines()[2:]
                assert fonts and all(line.split()[-5]=='yes' for line in fonts if line.strip())
            artifacts.append(dict(path=path.relative_to(ROOT).as_posix(),sha256=sha(path),bytes=path.stat().st_size,privacy='PRIVATE' if f['private'] else 'PUBLIC'))
        assert (PRIVATE/'review'/f'Fig{i:02d}.png').is_file()
    for i,stem,base in [(4,'E3_01_optimization_ablation',BASE),(8,'E5_01_isaac_motion',BASE_PRIVATE)]:
        f=data['figures'][str(i)];dest=PRIVATE if f['private'] else OUT
        for ext in ['pdf','svg','png']:assert sha(base/(stem+'.'+ext))==sha(dest/(f['name']+'.'+ext))
    combined=PRIVATE/('PAPER_SUBMISSION_8_FIGURES_clearance_rev.pdf' if revised else 'PAPER_SUBMISSION_8_FIGURES.pdf')
    assert re.search(r'Pages:\s+8\b',subprocess.check_output(['pdfinfo',str(combined)],text=True))
    assert len(list(OUT.glob('Table??_*.csv')))==5
    for p in sorted(OUT.glob('Table??_*.*')):artifacts.append(dict(path=p.relative_to(ROOT).as_posix(),sha256=sha(p),bytes=p.stat().st_size,privacy='PUBLIC'))
    report=dict(status='FROZEN' if a.visual_reviewed else 'VERIFIED_PENDING_VISUAL_REVIEW',date='2026-12-04',
        figure_groups=8,figure_format_files=24,main_tables=5,public_figure_groups=5,private_figure_groups=3,
        byte_identical_reused_formats=6,visual_PDF_pages_reviewed=8 if a.visual_reviewed else 0,
        original_v3_formats_preserved=48,source_files_unchanged=len(data['sources']),new_training=0,new_planning=0,new_experiments=0,new_CAD_renders=0,
        source_script_sha256=data['script_sha256'],caption_sha256=sha(ROOT/'docs/paper_submission_8fig_captions.json'),
        next_stage='Manuscript drafting under the five-chapter framework',artifacts=artifacts,
        combined_private_pdf_sha256=sha(combined),combined_private_pdf_path=combined.relative_to(ROOT).as_posix())
    if revised:report.update(revision='Figure 7 clearance-only comparison',other_seven_formats_unchanged=21,previous_figure7_preserved=True,previous_freeze_sha256=sha(history/'FREEZE_MANIFEST.json'))
    write(OUT/'FREEZE_MANIFEST.json',report)
    print(json.dumps({k:v for k,v in report.items() if k!='artifacts'},ensure_ascii=False))

if __name__=='__main__':main()
