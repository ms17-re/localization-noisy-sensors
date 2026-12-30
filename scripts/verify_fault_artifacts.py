"""Audit recorded evidence without rerunning or changing an estimator."""
import argparse
import json
from pathlib import Path
import re
import sqlite3
import sys
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fault_localization.events import load_packets
from fault_localization.replay import Engine

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--root', required=True)
parser.add_argument('--replay-check', action='store_true', help='Compare current standalone kernels with every saved causal trajectory')
args = parser.parse_args()
runs = sorted(Path(args.root).glob('*/seed_*'))
frozen_policy = json.loads((ROOT / 'configs/faults/policy.json').read_text())
for run in runs:
    packets = load_packets(run / 'inputs.jsonl')
    assert len({(p.kind, round(p.stamp, 9)) for p in packets}) == len(packets)
    online = json.loads((run / 'online.json').read_text())
    assert set(online) == {'settings', 'policy'}
    assert set(online['settings']) == {'wheel_base', 'initial_estimate', 'initial_std', 'noise'}
    assert online['policy'] == frozen_policy
    assert (run / 'ros_run.json').exists()
    ros = json.loads((run / 'ros_run.json').read_text())
    assert ros['output_messages']['original'] == len(packets), run
    assert ros['output_messages']['guarded'] == len(packets), run
    with np.load(run / 'truth.npz') as data:
        times = data['times']
    if args.replay_check:
        for name, guarded in [('original', False), ('guarded', True)]:
            engine = Engine(online['settings'], online['policy'], guarded=guarded)
            cursor = 0
            with np.load(run / f'{name}.npz') as expected:
                expected_poses = expected['poses']
                expected_covariance = expected['covariance']
                for index, now in enumerate(times):
                    engine.clock(float(now))
                    while cursor < len(packets) and packets[cursor].arrival <= now + 1e-8:
                        engine.receive(packets[cursor], now=float(packets[cursor].arrival))
                        cursor += 1
                    np.testing.assert_allclose(engine.filter.mean, expected_poses[index], atol=1e-10, rtol=1e-10)
                    np.testing.assert_allclose(engine.filter.covariance, expected_covariance[index], atol=1e-10, rtol=1e-10)
    for method in ('original', 'guarded', 'ros_original', 'ros_guarded', 'robot_localization'):
        with np.load(run / f'{method}.npz') as data:
            np.testing.assert_array_equal(data['times'], times)
            assert np.all(np.isfinite(data['poses']))
            assert np.all(np.isfinite(data['covariance']))
            assert np.linalg.eigvalsh(data['covariance']).min() >= -1e-9
    database = next((run / 'input_bag').glob('*.db3'))
    with sqlite3.connect(f'file:{database.as_posix()}?mode=ro', uri=True) as db:
        topics = {name: ident for ident, name in db.execute('SELECT id, name FROM topics')}
        assert set(topics) == {'/clock', '/sensors/wheel', '/sensors/heading', '/sensors/position'}
        count = db.execute('SELECT count(*) FROM messages WHERE topic_id != ?', (topics['/clock'],)).fetchone()[0]
        assert count == len(packets)
for document in [ROOT / 'README.md', *sorted((ROOT / 'docs').glob('*.md'))]:
    text = document.read_text(encoding='utf-8')
    assert text.count('```') % 2 == 0, document
    for link in re.findall(r'\]\(([^)]+)\)', text):
        if not link.startswith(('http://', 'https://', '#')):
            assert (document.parent / link.split('#', 1)[0]).exists(), (document, link)
with Image.open(ROOT / 'docs/figures/fault_heading_bias.gif') as gif:
    assert gif.n_frames > 1
    gif.seek(gif.n_frames - 1)
    gif.load()
    print(f'Animation validated: {gif.n_frames} frames')
print(f'Audited {len(runs)} ROS A/B/C recordings: all input messages delivered to A/B, no truth topics, finite estimates, PSD covariance.')
print('Documentation links and code fences validated.')
if args.replay_check:
    print('Current standalone A/B kernels reproduce all saved trajectories/covariances within 1e-10 across environments.')
