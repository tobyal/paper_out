"""Render all final PDFs for inspection and assemble a private ordered volume."""
import json, subprocess
from pathlib import Path
from PIL import Image
from paper_final_v3 import ROOT, PUBLIC, PRIVATE, sha

order=['M1_station_single_robot_path','M2_seven_dof_frames','M3_planning_framework','E2_01_budget_success','E2_02_paired_runtime','E3_01_optimization_ablation','E3_02_W004_optimization_trace','E4_01_mesh_performance','E4_02_mesh_configuration_cases','E4_03_clearance_sensitivity','E4_04_clearance_configuration_cases','E5_01_isaac_motion','E5_02_isaac_errors','E5_03_tcp_paths_optional','E5_04_joint_path_optional','E5_04b_R22_joint_comparison_optional']
records=json.loads((PRIVATE/'figure_sources.json').read_text());review=PRIVATE/'pdf_review';review.mkdir(exist_ok=True);pages=[]
for name in order:
    folder=PRIVATE if records['figures'][name]['private'] else PUBLIC
    pdf=folder/(name+'.pdf')
    subprocess.run(['pdftoppm','-r','130','-singlefile','-png',str(pdf),str(review/name)],check=True,stdout=subprocess.DEVNULL)
    with Image.open(review/(name+'.png')) as im:im.verify()
    pages.append(dict(page=len(pages)+1,figure=name,source=str(pdf.relative_to(ROOT)),sha256=sha(pdf)))
combined=PRIVATE/'PAPER_FINAL_V3_FIGURES.pdf'
subprocess.run(['pdfunite',*[str(ROOT/p['source']) for p in pages],str(combined)],check=True)
(PRIVATE/'combined_pdf_manifest.json').write_text(json.dumps(dict(status='PASSED',pages=pages,combined_sha256=sha(combined)),indent=2))
print('Rendered and combined',len(pages),'PDF pages')
