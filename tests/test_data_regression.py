from pathlib import Path
import numpy as np
from industrial_cppflow.preprocessing import prepare_paths


def test_original_rapid_regression(tmp_path):
    analysis=Path(__file__).resolve().parents[1]/'data/analysis'
    result=prepare_paths(analysis/'原始小文件',analysis,tmp_path)
    assert (result['regular_windows'],result['sample_count'],result['regular_target_count'])==(162,5796,535)
    assert result['contiguous_dwell_value_groups']==32
    assert result['tool_window_counts']=={'ECCO_0_50_NEW':116,'ECCO_45_50_NEW':18,'ECCO_75_50_NEW':28}
    counts={x['task_id']:x['sample_count'] for x in result['tasks']}
    assert [counts[x] for x in ('R12_W009','R12_W014','R12_W016','R12_W005')]==[29,50,108,174]
    assert {x['task_id'] for x in result['excluded']}=={'R11_W056','R21_W028'}
    for x in result['tasks']:
        p=np.load(tmp_path/x['npz'])
        assert np.isfinite(p['poses']).all()
    assert prepare_paths(analysis/'原始小文件',analysis,tmp_path,resume=True)['input_digest']==result['input_digest']
