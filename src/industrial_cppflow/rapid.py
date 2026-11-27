"""Parser adapted from the supplied analyze_station.py (source SHA256 93cd7ec7ee659acd7dac6ad7f3b2b37ae2fcf12c98af75fb855d1d792249237d). Only write side effects are disabled; parsing semantics preserved."""
from pathlib import Path
import ast, collections, re
import numpy as np

def write(*args):
    pass  # caller owns derived outputs, source inputs remain immutable

def readtext(p):
    raw = p.read_bytes()
    for enc in ('utf-8-sig','gb18030'):
        try: return raw.decode(enc), enc
        except UnicodeDecodeError: pass
    return raw.decode('latin1'), 'latin1'

def stats(a):
    a = np.asarray(a, dtype=float)
    if not len(a): return None
    return dict(min=float(a.min()),median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(a.max()),sum=float(a.sum()))

def rapid(p):
    text, enc = readtext(p)
    targets={}; moves=[]; other=[]; proc=None; declarations=[]
    for no, raw in enumerate(text.splitlines(), 1):
        line=raw.split('!')[0].strip()
        m=re.match(r'(?:LOCAL\s+)?(?:CONST|PERS|VAR)\s+(\w+)\s+(\w+)\s*:=\s*(.*?)\s*;',line,re.I)
        if m:
            declarations.append({'type':m[1],'name':m[2],'line':no})
            if m[1].lower()=='robtarget':
                v=ast.literal_eval(m[3]); assert list(map(len,v))==[3,4,4,6]
                assert m[2] not in targets
                targets[m[2]]=dict(name=m[2],line=no,xyz=v[0],quaternion_wxyz=v[1],confdata=v[2],extax=v[3])
            continue
        m=re.match(r'PROC\s+(\w+)',line,re.I)
        if m: proc=m[1]; continue
        if line.upper().startswith('ENDPROC'): proc=None; continue
        m=re.match(r'(MoveJ|MoveL|MoveAbsJ|DispL)(.*);$',line,re.I)
        if m:
            cmd=m[1]; args=m[2].strip(); switch=None
            sm=re.match(r'\\(ON|OFF)\s*,\s*',args,re.I)
            if sm: switch=sm[1].upper(); args=args[sm.end():]
            parts=[a.strip() for a in args.split(',')]
            target=parts[0].split('\\')[0]
            toolarg=parts[-1]
            wm=re.search(r'\\WObj\s*:=\s*(\w+)',toolarg,re.I)
            moves.append(dict(line=no,proc=proc,cmd=cmd,switch=switch,target=target,speed=parts[1],
                              bead=parts[2] if cmd.lower()=='displ' else None,
                              zone=parts[-2],tool=toolarg.split('\\')[0],wobj=wm[1] if wm else None,raw=line))
        elif proc and line: other.append(dict(line=no,proc=proc,raw=line))
    path=[m.copy() for m in moves if m['target'] in targets]
    undefined=[m for m in moves if m['target'] not in targets]
    assert all(m['cmd']=='MoveAbsJ' for m in undefined), undefined
    seq=[targets[m['target']] for m in path]
    xyz=np.array([t['xyz'] for t in seq]); q=np.array([t['quaternion_wxyz'] for t in seq]); ext=np.array([t['extax'] for t in seq])
    norm=np.linalg.norm(q,axis=1); qn=q/norm[:,None]
    dot=np.sum(qn[:-1]*qn[1:],axis=1)
    angles=np.degrees(2*np.arccos(np.clip(np.abs(dot),0,1)))
    lengths=np.linalg.norm(np.diff(xyz,axis=0),axis=1)
    ea=np.abs(np.diff(ext[:,0])); toolswitch=[]; windows=[]; issues=[]; active=None
    for i,m in enumerate(path):
        if i:
            m['previous_target']=path[i-1]['target']; m['endpoint_chord_mm']=float(lengths[i-1]); m['orientation_delta_deg']=float(angles[i-1]); m['external_delta_mm']=float(ea[i-1])
            if m['tool']!=path[i-1]['tool']: toolswitch.append(dict(from_target=path[i-1]['target'],to_target=m['target'],line=m['line'],from_tool=path[i-1]['tool'],to_tool=m['tool']))
        if m['switch']=='ON':
            if active is not None: issues.append(dict(kind='nested_on',line=m['line'],target=m['target']))
            active=i
        elif m['switch']=='OFF':
            if active is None: issues.append(dict(kind='off_without_on',line=m['line'],target=m['target']))
            else:
                inside=path[active:i+1]
                windows.append(dict(index=len(windows)+1,start_target=path[active]['target'],end_target=m['target'],start_line=path[active]['line'],end_line=m['line'],
                                    chord_length_mm=float(lengths[active:i].sum()),command_count=i-active+1,
                                    non_displ=[{'line':n['line'],'target':n['target'],'cmd':n['cmd']} for n in inside if n['cmd']!='DispL'],
                                    tools=sorted(set(n['tool'] for n in inside))))
                active=None
        elif m['cmd']=='DispL' and active is None: issues.append(dict(kind='displ_outside_on_off',line=m['line'],target=m['target']))
    if active is not None: issues.append(dict(kind='on_without_off',line=path[active]['line']))
    counters={k:dict(collections.Counter(m[k] for m in moves)) for k in ('cmd','speed','zone','tool','wobj','bead')}
    top=lambda a:[dict(from_target=path[i]['target'],to_target=path[i+1]['target'],line=path[i+1]['line'],value=float(a[i]),cmd=path[i+1]['cmd'],tool_change=path[i]['tool']!=path[i+1]['tool']) for i in np.argsort(a)[-8:][::-1]]
    d=dict(file=p.name,encoding=enc,module=re.search(r'^\s*MODULE\s+(\w+)',text,re.M)[1],procedures=re.findall(r'^\s*PROC\s+(\w+)\s*\(',text,re.M),
           target_count=len(targets),move_count=len(moves),targeted_path_move_count=len(path),counts=counters,
           on_count=sum(m['switch']=='ON' for m in path),off_count=sum(m['switch']=='OFF' for m in path),
           unused_targets=sorted(set(targets)-set(m['target'] for m in path)),unresolved_move_targets=undefined,
           xyz_min_mm=xyz.min(0).tolist(),xyz_max_mm=xyz.max(0).tolist(),
           quat_norm_max_error=float(np.max(np.abs(norm-1))),quaternion_negative_dot_pairs=int(np.sum(dot<0)),
           external_min=ext.min(0).tolist(),external_max=ext.max(0).tolist(),external_total_variation_mm=float(ea.sum()),
           external_changes_gt_0_001mm=int(np.sum(ea>0.001)),external_rounded_levels=sorted(set(np.round(ext[:,0],3))),
           endpoint_chord_stats_mm=stats(lengths),orientation_change_stats_deg=stats(angles),external_delta_stats_mm=stats(ea),
           zero_chords_lt_0_001mm=int(np.sum(lengths<0.001)),short_chords_lt_50mm=int(np.sum(lengths<50)),
           orientation_steps_gt_90deg=int(np.sum(angles>90)),configuration_changes=int(np.sum(np.any(np.diff(np.array([t['confdata'] for t in seq]),axis=0)!=0,axis=1))),
           top_chords=top(lengths),top_orientation_changes=top(angles),top_external_changes=top(ea),tool_switches=toolswitch,
           on_off_windows=windows,window_total_chord_mm=sum(w['chord_length_mm'] for w in windows),sequence_issues=issues,
           windows_with_non_displ=[w for w in windows if w['non_displ']],
           crude_sum_chord_over_named_v_s=sum(float(lengths[i-1])/int(path[i]['speed'][1:]) for i in range(1,len(path)) if re.fullmatch(r'v\d+',path[i]['speed'])),
           last_to_first_xyz_mm=float(np.linalg.norm(xyz[-1]-xyz[0])),declarations=declarations,other_procedure_statements=other,
           targets=list(targets.values()),path=path)
    write(p.stem+'_parsed.json',d)
    return d
