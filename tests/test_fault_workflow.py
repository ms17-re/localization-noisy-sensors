import json
from pathlib import Path
import numpy as np
import pytest
from fault_localization.experiment import create_run, run_ab
from fault_localization.settings import load_experiment, load_policy


def test_record_replay_metrics_and_truth_boundary(tmp_path):
    experiment = tmp_path / 'experiment.json'
    experiment.write_text(json.dumps({'name': 'test', 'split': 'tuning', 'seeds': [0, 1],
                                      'simulation': {'duration_s': 2}, 'faults': []}))
    out = create_run(tmp_path / 'run', experiment, 0)
    run_ab(out, plot=True)
    online = json.loads((out / 'online.json').read_text())
    assert set(online) == {'settings', 'policy'}
    assert 'initial_pose' not in online['settings'] and 'faults' not in online
    assert (out / 'dashboard.png').stat().st_size > 1000
    with np.load(out / 'guarded.npz') as data:
        assert np.linalg.eigvalsh(data['covariance']).min() > 0
    with pytest.raises(ValueError, match='overwrite'):
        create_run(out, experiment, 1)


def test_held_out_and_tuning_seeds_do_not_overlap():
    root = Path(__file__).resolve().parents[1] / 'configs/faults'
    seeds = {}
    for split in ('tuning', 'held_out'):
        collected = set()
        for name in json.loads((root / f'{split}.json').read_text()):
            data, config = load_experiment(root / name)
            assert data['split'] == split
            collected.update(data['seeds'])
        seeds[split] = collected
    assert seeds['tuning'].isdisjoint(seeds['held_out'])


def test_negative_or_unknown_policy_is_rejected(tmp_path):
    path = tmp_path / 'bad.json'
    path.write_text('{"history_s": -1}')
    with pytest.raises(ValueError):
        load_policy(path)
    path.write_text('{"future_truth": 1}')
    with pytest.raises(ValueError):
        load_policy(path)
