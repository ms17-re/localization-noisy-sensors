"""Uniformly recompute the full-duration recovery criterion from saved causal poses.

No estimator rerun or threshold fitting: the original definition requires a full
two seconds between window endpoints, not just ceil(2/dt) samples.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from localization.metrics import pose_errors

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--root', required=True)
args = parser.parse_args()
count = 0
for run in sorted(Path(args.root).glob('*/seed_*')):
    with np.load(run / 'truth.npz') as data:
        times, truth = data['times'], data['poses']
    hold = int(np.ceil(2 / np.median(np.diff(times)))) + 1
    for path in run.glob('*_metrics.json'):
        trajectory = run / (path.name.replace('_metrics.json', '.npz'))
        if not trajectory.exists():
            continue
        metric = json.loads(path.read_text())
        if path.name == 'robot_localization_metrics.json':
            metric['replay_events'], metric['healthy_measurements'] = None, None
        with np.load(trajectory) as data:
            error = pose_errors(data['poses'], truth)
        good = (np.linalg.norm(error[:, :2], axis=1) < .5) & (np.abs(error[:, 2]) < np.deg2rad(10))
        for f in metric['faults']:
            f['pose_recovery_s'] = None
            for i in np.flatnonzero(times >= f['end_s']):
                if i + hold <= len(times) and np.all(good[i:i + hold]):
                    f['pose_recovery_s'] = float(times[i] - f['end_s'])
                    break
        path.write_text(json.dumps(metric, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        count += 1
print(f'Recovery endpoint criterion verified/recomputed in {count} metric files')
