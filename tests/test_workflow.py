"""Small end-to-end checks of the public recording/replay/artifact workflow."""

import json
import numpy as np
import pytest
from PIL import Image
from localization.cli import make_run, replay_run, evaluate_run, main
from localization.config import load_config
from localization.plotting import animate_run


def test_replay_needs_no_truth_and_ignores_simulator_initial_pose(tmp_path):
    c = load_config()
    c['duration_s'] = 1
    run = make_run(c, 3, tmp_path / 'run')
    _, first = replay_run(run)
    (run / 'truth.npz').rename(run / 'hidden_truth.npz')
    c['initial_pose'] = [100, -200, 2]
    (run / 'config.json').write_text(json.dumps(c))
    _, second = replay_run(run)
    np.testing.assert_array_equal(first.ekf, second.ekf)
    np.testing.assert_array_equal(first.odometry, second.odometry)


def test_evaluation_and_animation_artifacts(tmp_path):
    c = load_config()
    c['duration_s'] = 1
    run = make_run(c, 1, tmp_path / 'run')
    metrics = evaluate_run(run)
    assert metrics['ekf']['position_rmse_m'] >= 0
    assert (run / 'metrics.json').is_file()
    assert (run / 'trajectory.png').stat().st_size > 1000
    _, result = replay_run(run)
    with np.load(run / 'truth.npz') as data:
        animate_run(result, data['poses'], run / 'animation.gif', stride=10, fps=5)
    with Image.open(run / 'animation.gif') as image:
        assert image.n_frames == 6
    with pytest.raises(ValueError, match='empty'):
        make_run(c, 1, run)


def test_cli_reports_bad_configuration_cleanly(tmp_path, capsys):
    config = tmp_path / 'bad.json'
    config.write_text('{"heading_hz": 7}')
    with pytest.raises(SystemExit) as exc:
        main(['simulate', '--config', str(config), '--out', str(tmp_path / 'run')])
    assert exc.value.code == 2
    assert 'must divide encoder_hz' in capsys.readouterr().err
