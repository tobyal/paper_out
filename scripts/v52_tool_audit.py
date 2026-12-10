"""Read-only task-to-RAPID audit, STEP/OBJ registration evidence and rail inventory."""
import json, re, collections, xml.etree.ElementTree as ET
import numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from v5_common import ROOT,read,write,load,sha,population

OUT=ROOT/'results/v52'
def main():
    raw=ROOT/'data/raw/涂装工站';report=[];modules={};mapping=[];rail={}
    manifest=read(ROOT/'data/input_manifest.json')['files']
    for entry in manifest:
        path=raw/entry['path']
        assert sha(path)==entry['expected_sha256']
        report.append(dict(path=entry['path'],sha256=sha(path)))
    for path in raw.iterdir():
        if path.suffix.lower()!='.mod':continue
        code=path.read_text(encoding='utf-8-sig').splitlines()
        lines=[line.split('!')[0] for line in code]
        defs=[i+1 for i,line in enumerate(lines) if re.search(r'\b(tooldata|wobjdata|MOC\.cfg|MECHANICAL_UNIT)\b',line,re.I)]
        names=collections.Counter(n for line in lines for n in re.findall(r'\bECCO_[\w]+',line,re.I))
        modules[path.name]=dict(definition_or_config_lines=defs,tool_occurrences=dict(names),sha256=sha(path))
        observed=[]
        for line in lines:
            if re.search(r'\brobtarget\b',line,re.I):
                ext=re.search(r',\[\s*([-+\d.Ee]+)\s*,[^\]]*\]\s*\]\s*;',line)
                if ext and abs(float(ext.group(1)))<1e8:observed.append(float(ext.group(1)))
        rail[path.name]=dict(observations=len(observed),range_mm=[min(observed),max(observed)])
    for row in population():
        m=read(ROOT/'data/processed/tasks'/row['task']/'metadata.json');p=raw/m['source_file']
        lines=p.read_text(encoding='utf-8-sig').splitlines()
        assert sha(p)==m['source_sha256']
        for move in m['moves']:
            line=lines[move['line']-1].strip()
            assert line==move['raw'].strip() and move['tool']==m['tool'] and move['wobj']==m['wobj']
        data=load(ROOT/row['target']);limits=data['rail_limits_m']*1000
        assert np.allclose(limits,rail[p.name]['range_mm'],atol=.002)
        mapping.append(dict(task=row['task'],robot=row['robot'],tool=m['tool'],wobj=m['wobj'],module=p.name,source_lines=m['source_lines'],target_sha256=row['target_sha256']))
    step=next(raw.glob('*F2.stp'));obj=step.with_suffix('.obj')
    text=step.read_text(errors='replace')
    reader=STEPControl_Reader();reader.ReadFile(str(step));reader.TransferRoots()
    box=Bnd_Box();BRepBndLib.AddOptimal_s(reader.OneShape(),box,False,False)
    verts=np.array([list(map(float,line.split()[1:4])) for line in obj.open(errors='replace') if line.startswith('v ')])
    lo=verts.min(0);hi=verts.max(0);top=verts[verts[:,2]>=hi[2]-.00001]
    end=(top.min(0)+top.max(0))/2
    L={int(i):x.strip() for i,x in re.findall(r'#(\d+)\s*=\s*([^;]+);',text)}
    def refs(s):return list(map(int,re.findall(r'#(\d+)',s)))
    def vec(k):return np.fromstring(L[k].split(',(')[-1].split(')')[0],sep=',')
    circles=[]
    for k,x in L.items():
        if x.startswith('CIRCLE('):
            pid,did,*_=refs(L[refs(x)[0]])
            center=vec(pid);radius=float(x[:-1].split(',')[-1])
            if abs(radius-32)<1e-6 and center[2]<-500:circles.append(dict(id=k,center=center.tolist(),axis=vec(did).tolist(),radius_mm=radius))
    planes=sorted(set(round(c['center'][2],3) for c in circles));assert len(planes)==2
    thickness=planes[1]-planes[0]
    tree=ET.parse(ROOT/'assets/assumption_robot/robot.urdf')
    flange=tree.find(".//joint[@name='flange_frame']")
    extra_files=[e['path'] for e in report if e['path'].lower().endswith(('.cfg','.sys','.backup','.rspag','.rsstn','.eio'))]
    station=next(raw.glob('*说明.txt')).read_text(encoding='utf-8-sig')
    assert '第七轴' in station and 'X方向' in station
    step_box=list(box.Get())
    output=dict(files=report,source_task_mapping=mapping,modules=modules,rail=rail,controller_config_files=extra_files,
                step_bbox_optimal_mm=step_box,obj_bbox_mm=[lo.tolist(),hi.tolist()],obj_distal_envelope_point_mm=end.tolist(),
                base_circles=circles,base_plane_spacing_mm=thickness,tool_step_sha256=sha(step),tool_obj_sha256=sha(obj),
                step_products=re.findall(r"PRODUCT\s*\(\s*'([^']*)'",text),named_placements=sorted(set(re.findall(r"AXIS2_PLACEMENT_3D\s*\(\s*'([^']*)'",text))),
                flange_joint=ET.tostring(flange,encoding='unicode'),station_text=station,script_sha256=sha(__file__))
    write(OUT/'tool_evidence.json',output)
    # The +/- plate dimension is a perturbation scale. No extra plate is presumed.
    configurations={'nominal590':[0.,0.,590.],'minus_plate':[0.,0.,590.-thickness],'plus_plate':[0.,0.,590.+thickness],
                    'axial_envelope':[0.,0.,float(hi[2]-lo[2])],'eccentric_envelope':end.tolist()}
    write(OUT/'sensitivity_config.json',dict(translation_mm=configurations,rotation='identity; nominal flange-to-tool orientation',evidence_sha256=sha(OUT/'tool_evidence.json'),role='Sensitivity only; distal envelope point is not an identified nozzle or controller TCP; OBJ registration to flange is hypothetical'))
    print('Original files',len(report),'mapped windows',len(mapping),collections.Counter(r['tool'] for r in mapping),'STEP extent',step_box[5]-step_box[2],'configs',configurations)
if __name__=='__main__':main()
