import csv
import re
from collections import Counter
from pathlib import Path
import numpy as np
from .io import sha256, read_json, write_json, digest, now
from .geometry import discretize, angular_distance
from .rapid import rapid

EXPECTED = {
    'R11': [452,2,262,188,58,57,184,1954],
    'R12': [191,2,105,84,24,24,84,1001],
    'R21': [437,2,247,188,58,57,184,1884],
    'R22': [192,2,107,83,24,24,83,957],
}


def equivalent(a,b):
    """Exact structure/text, tolerance for platform-dependent float roundoff."""
    if isinstance(a,dict) and isinstance(b,dict):
        return a.keys()==b.keys() and all(equivalent(a[k],b[k]) for k in a)
    if isinstance(a,list) and isinstance(b,list):
        return len(a)==len(b) and all(equivalent(x,y) for x,y in zip(a,b))
    if isinstance(a,float) and isinstance(b,(float,int)):
        return bool(np.isclose(a,b,rtol=1e-12,atol=1e-12))
    return a==b


def inspect_data(data_root, analysis_root, output_root):
    root, analysis, out = Path(data_root), Path(analysis_root), Path(output_root)
    inventory = read_json(analysis/'file_inventory.json')
    files = []
    for expected in inventory['files']:
        rel = expected['path'].replace('\\','/')
        path = root/rel
        row = {'path':rel, 'expected_bytes':expected['bytes'], 'expected_sha256':expected.get('sha256')}
        row.update(bytes=path.stat().st_size if path.is_file() else None,
                   sha256=sha256(path) if path.is_file() else None)
        row['status'] = ('PASSED' if row['bytes'] == row['expected_bytes'] and
                         (not row['expected_sha256'] or row['sha256'] == row['expected_sha256']) else 'FAILED')
        files.append(row)
    report = {'created_at':now(),'source_root':str(root.resolve()),'files':files,
              'file_count':len(files),'total_bytes':sum(x['bytes'] or 0 for x in files),
              'status':'PASSED' if all(x['status']=='PASSED' for x in files) else 'FAILED'}
    write_json(out/'input_manifest.json',report)
    return report


def write_poses(path, poses, external=None):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w',newline='',encoding='utf-8') as f:
        writer = csv.writer(f)
        columns = ['sample_id','x_m','y_m','z_m','qw','qx','qy','qz']
        if external is not None:
            columns += ['observed_external_axis_m']
        writer.writerow(columns)
        for i,p in enumerate(poses):
            writer.writerow([i,*p]+([] if external is None else [external]))


def prepare_paths(data_root, analysis_root, output_root, resume=False):
    root, analysis, out = Path(data_root), Path(analysis_root), Path(output_root)
    sources = sorted(x for x in root.iterdir() if x.suffix.lower()=='.mod')
    identity = {'source_hashes':{p.name:sha256(p) for p in sources},'position_step_m':.005,
                'rotation_step_deg':2.,'parser_sha256':sha256(Path(__file__).with_name('rapid.py')),
                'geometry_sha256':sha256(Path(__file__).with_name('geometry.py')),
                'preprocessing_sha256':sha256(__file__)}
    key = digest(identity)
    manifest_path = out/'manifest.json'
    if manifest_path.exists():
        old = read_json(manifest_path)
        if resume and old['input_digest']==key and all((out/x['npz']).exists() for x in old['tasks']):
            return old
        raise FileExistsError('processed output already exists; use matching --resume or new --output-root')
    tasks, exclusions, robots, metadata = [], [], {}, {}
    tools = Counter()
    for source in sources:
        robot = re.search(r'R[12][12]',source.name)[0]
        parsed = rapid(source)
        saved = read_json(analysis/(source.stem+'_parsed.json'))
        for field in ('targets','path','on_off_windows','unresolved_move_targets'):
            if not equivalent(parsed[field],saved[field]):
                raise ValueError(f'{robot}: independent RAPID reparse differs in {field}')
        if parsed['sequence_issues']:
            raise ValueError(parsed['sequence_issues'])
        targets = {t['name']:t for t in parsed['targets']}
        if len(targets) != len(parsed['targets']):
            raise ValueError('duplicate targets')
        cmds = Counter(m['cmd'] for m in parsed['path'])
        count_original = count_samples = count_regular = 0
        total_chord = 0.
        dwell = []
        for win in parsed['on_off_windows']:
            task_id = f"{robot}_W{win['index']:03d}"
            moves = [m for m in parsed['path'] if win['start_line']<=m['line']<=win['end_line']]
            records = [targets[m['target']] for m in moves]
            ext = np.asarray([r['extax'] for r in records],float)
            if np.ptp(ext[:,0]) > .001 or not np.all(ext[:,1:] == 9e9):
                raise ValueError(f'{task_id}: unexpected external axis semantics')
            dwell.append(float(ext[0,0]))
            if win['non_displ']:
                exclusions.append({'task_id':task_id,'status':'EXCLUDED','reason':'mixed_process_semantics_unconfirmed','window':win,'moves':moves})
                continue
            if len(set(m['tool'] for m in moves))!=1 or len(set(m['wobj'] for m in moves))!=1:
                raise ValueError('mixed frame/tool window')
            raw = np.asarray([r['xyz']+r['quaternion_wxyz'] for r in records],float)
            raw[:,:3] *= .001
            sampled, mapping, original = discretize(raw)
            if np.max(np.linalg.norm(np.diff(sampled[:,:3],axis=0),axis=1)) > .005+1e-10:
                raise ValueError('position sampling bound violated')
            if np.max(angular_distance(sampled[:-1,3:],sampled[1:,3:])) > np.deg2rad(2)+1e-10:
                raise ValueError('orientation sampling bound violated')
            if not np.allclose(sampled[original,:3], raw[:,:3]):
                raise ValueError('original waypoint lost')
            directory = out/'tasks'/task_id
            directory.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(directory/'path.npz',poses=sampled,raw_poses=raw,
                                sample_mapping=mapping,original_sample_indices=original,
                                external_axis_m=ext[0,0]*.001)
            write_poses(directory/'raw_tcp_path.csv',raw,float(ext[0,0]*.001))
            write_poses(directory/'nominal_cartesian_path.csv',sampled,float(ext[0,0]*.001))
            chord=float(np.linalg.norm(np.diff(raw[:,:3],axis=0),axis=1).sum())
            item = {'task_id':task_id,'robot_id':robot,'window_index':win['index'],
                    'tool':moves[0]['tool'],'wobj':moves[0]['wobj'], 'frame':'RAPID_WObj',
                    'path_kind':'nominal_cartesian_path','source_file':source.name,
                    'source_sha256':identity['source_hashes'][source.name],
                    'source_lines':[m['line'] for m in moves], 'original_target_count':len(raw),
                    'sample_count':len(sampled),'chord_length_m':chord,
                    'observed_external_axis_m':float(ext[0,0]*.001),
                    'npz':f'tasks/{task_id}/path.npz','status':'PASSED',
                    'world_path_status':'BLOCKED','blocker':'calibration_missing'}
            write_json(directory/'metadata.json',dict(item,targets=records,moves=moves,window=win,
                                                       original_sample_indices=original.tolist(),sample_mapping=mapping.tolist()))
            tasks.append(item)
            count_original += len(raw); count_samples += len(sampled); count_regular += 1
            total_chord += chord; tools[moves[0]['tool']] += 1
        actual = [len(targets),cmds['MoveJ'],cmds['MoveL'],cmds['DispL'],len(parsed['on_off_windows']),count_regular,count_original,count_samples]
        if actual!=EXPECTED[robot]:
            raise ValueError(f'{robot} regression mismatch actual={actual} expected={EXPECTED[robot]}')
        robots[robot] = dict(zip(['targets','MoveJ','MoveL','DispL','windows','regular_windows','regular_targets','samples'],actual))
        robots[robot].update(chord_length_m=total_chord,quat_norm_max_error=parsed['quat_norm_max_error'],
                            observed_external_range_m=[parsed['external_min'][0]*.001,parsed['external_max'][0]*.001],
                            contiguous_dwell_value_groups=1+sum(abs(a-b)>.001 for a,b in zip(dwell[:-1],dwell[1:])))
        metadata[robot] = {'path':parsed['path'],'unresolved_move_targets':parsed['unresolved_move_targets'],
                           'other_procedure_statements':parsed['other_procedure_statements']}
    if {x['task_id'] for x in exclusions}!={'R11_W056','R21_W028'}:
        raise ValueError('unexpected excluded windows')
    report = {'created_at':now(),'status':'PASSED','input_digest':key,'input':identity,'robots':robots,
              'tasks':tasks,'excluded':exclusions,'regular_windows':len(tasks),'sample_count':sum(x['sample_count'] for x in tasks),
              'regular_target_count':sum(x['original_target_count'] for x in tasks),'tool_window_counts':dict(tools),
              'chord_length_m':sum(x['chord_length_m'] for x in tasks),
              'contiguous_dwell_value_groups':sum(r['contiguous_dwell_value_groups'] for r in robots.values()),
              'world_transform_status':'BLOCKED','world_transform_reason':'unconfirmed TCP/WObj/rail calibration'}
    write_json(out/'program_metadata.json',metadata)
    write_json(out/'excluded_windows.json',exclusions)
    write_json(manifest_path,report)
    return report
