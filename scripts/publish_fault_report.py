"""Build compact portfolio evidence from executed experiment artifacts only."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import shutil
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fault_localization.experiment import summarize

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--root', required=True)
parser.add_argument('--followup', help='Optional separate longer recovery run')
args = parser.parse_args()
root = Path(args.root)
docs = ROOT / 'docs'
runs = sorted(root.glob('*/seed_*'))
if not runs or any(not (p / 'ros_run.json').exists() for p in runs):
    raise RuntimeError('Report requires completed ROS runs for every recording')
summary = summarize(root)
index = {(r['experiment'], r['method']): r for r in summary}
methods = [('ros_original', 'A: original'), ('ros_guarded', 'B: guarded'), ('robot_localization', 'C: established')]
experiments = sorted({r['experiment'] for r in summary})
for source, target in [('per_run.csv', 'fault_per_run.csv'), ('fault_metrics.csv', 'fault_episodes.csv'),
                       ('summary.json', 'fault_summary.json')]:
    shutil.copy2(root / source, docs / target)
sha = hashlib.sha256((ROOT / 'configs/faults/policy.json').read_bytes().replace(b'\r\n', b'\n')).hexdigest()
assert sha == '23800dbf058a129cb453834bdd3aa8421bb3bde3e6d4b9a90ecd6b0356e32837', 'Policy changed after freeze'
frozen_policy = json.loads((ROOT / 'configs/faults/policy.json').read_text())
assert all(json.loads((run / 'online.json').read_text())['policy'] == frozen_policy for run in runs)

lines = ['# Fault-tolerant localization: executed results', '',
         f'The held-out benchmark contains **{len(runs)} recordings**, each replayed through three ROS estimators.',
         'Ten scenarios use seeds 100, 101, and 102, with 20-second trajectories and a 20 Hz encoder clock.',
         'Six separate tuning simulations used seeds 0, 1, and 2. The frozen policy was not adjusted to improve held-out outcomes.', '',
         'A is the original EKF wrapped as a ROS node; B is the guarded node; C is installed `robot_localization` 3.8.4.',
         'The tables below use **ROS receipt-time trajectories for all three**, not smoothed historical poses.',
         'Standalone A/B metrics are preserved separately in the downloadable data.', '',
         'Values are mean +/- sample standard deviation of per-run RMSE across three seeds.', '']
for metric, unit, title in [('position_rmse_m', 'm', 'Position accuracy'), ('heading_rmse_deg', 'deg', 'Heading accuracy')]:
    lines += ['## ' + title, '', f'| Scenario | A [{unit}] | B [{unit}] | C [{unit}] |', '|---|---:|---:|---:|']
    for scenario in experiments:
        values = []
        for method, _ in methods:
            r = index[(scenario, method)]
            values.append(f"{r[metric + '_mean']:.3f} +/- {r[metric + '_std']:.3f}")
        lines.append('| ' + scenario + ' | ' + ' | '.join(values) + ' |')
    lines.append('')
lines += ['## Acceptance and consistency', '',
          'B statistics below include pre-gate innovations, including rejected observations. They do not use only the accepted subset.',
          'False alarms count rejected healthy absolute samples / delivered healthy absolute samples; post-fault contamination can therefore cause false alarms.', '',
          '| Scenario | B false alarms [%] | B rejected [%] | B mean NIS/dimension | B mean NEES | B fraction NEES <= 7.815 |',
          '|---|---:|---:|---:|---:|---:|']
for scenario in experiments:
    r = index[(scenario, 'ros_guarded')]
    lines.append(f"| {scenario} | {100*r['false_alarm_rate_mean']:.2f} | {100*r['rejection_rate_mean']:.2f} | "
                 f"{r['mean_nis_per_dof_mean']:.3f} | {r['mean_nees_mean']:.3f} | {r['nees_fraction_below_95pct_upper_mean']:.3f} |")
lines += ['', 'The nominal mean NEES reference is 3 for a calibrated three-dimensional Gaussian pose error.',
          'These are diagnostic references, not independent-sample confidence tests; time correlation, fixed initial error, gating, and model mismatch matter.',
          'A/C NEES and NIS where exposed, along with all individual outcomes, are in [the full metrics](fault_per_run.csv).', '',
          '## Detection and recovery', '',
          'The table reports B. Counts are detected/observed fault episodes or recovered/observed episodes.',
          'Times are conditional medians **only among episodes with a result**; missing episodes are retained in the counts, not treated as zero.',
          'Pose recovery requires error below 0.5 m and 10 degrees for a full two seconds after fault end.',
          'Sensor return requires three consecutive accepted post-fault observations. Slip alarms indicate system disagreement, not reliable wheel-fault isolation.', '',
          '| Scenario / fault / sensor | Alarms | Delay [s] | Sensor returns | Return [s] | Pose recoveries | Recovery [s] |',
          '|---|---:|---:|---:|---:|---:|---:|']
groups = defaultdict(list)
for run in runs:
    meta = json.loads((run / 'experiment.json').read_text())
    metric = json.loads((run / 'ros_guarded_metrics.json').read_text())
    for fault in metric['faults']:
        groups[(meta['name'], fault['type'], fault['sensor'])].append(fault)
def conditional(rows, key):
    values = [r[key] for r in rows if r[key] is not None]
    return f'{len(values)}/{len(rows)}', f'{float(np.median(values)):.2f}' if values else 'n/a'
for (scenario, kind, sensor), rows in sorted(groups.items()):
    dc, dv = conditional(rows, 'detection_delay_s')
    sc, sv = conditional(rows, 'sensor_return_s')
    pc, pv = conditional(rows, 'pose_recovery_s')
    if sensor == 'wheel':
        sc, sv = 'n/a', 'n/a'
    lines.append(f'| {scenario} / {kind} / {sensor} | {dc} | {dv} | {sc} | {sv} | {pc} | {pv} |')
lines += ['', 'A/B/C per-episode recovery values are preserved in [fault metrics](fault_episodes.csv).',
          'C does not expose per-observation NIS, accept/reject decisions, or sensor quarantine through its public API.',
          'Its detection, sensor-return, rejection, and inner-computation metrics are unavailable (`null`), not perfect zeros.',
          'C pose recovery, NEES, RMSE, and black-box latency are measured.', '',
          '## Processing and ROS latency', '',
          'Values below are means of the three per-run medians/p95s. They are measured on the documented WSL host during replay at requested 2x speed.',
          'A/B receive time includes validation, covariance work, checkpoints, and any delayed replay. C inner compute time is not observable here.',
          'Batch-to-output time includes timers, ROS transport, and scheduling; it must not be compared as if it were inner algorithm computation.', '',
          '| Scenario | Method | Receive median [ms] | Receive p95 [ms] | Batch-to-output median [ms] | Batch-to-output p95 [ms] |',
          '|---|---|---:|---:|---:|---:|']
for scenario in ('healthy', 'delayed_position'):
    for method, label in methods:
        r = index[(scenario, method)]
        values = []
        for key in ('processing_ms_median', 'processing_ms_p95', 'sensor_batch_to_output_ms_median', 'sensor_batch_to_output_ms_p95'):
            value = r.get(key + '_mean')
            values.append(f'{value:.3f}' if value is not None else 'n/a')
        lines.append('| ' + scenario + ' | ' + label + ' | ' + ' | '.join(values) + ' |')
future_rejections = 0
for run in runs:
    for name in ('ros_original', 'ros_guarded'):
        future_rejections += sum(r['reason'] == 'future_stamp' for r in json.loads((run / f'{name}_audit.json').read_text()))
lines += ['', 'Actual wall playback durations and message counts are saved in each run\'s `ros_run.json`.',
          'The machine was not an isolated real-time benchmarking host; ROS scheduling and host load contribute to variability.', '',
          f'The raw A/B ROS audits include {future_rejections} strict `future_stamp` rejections. Clock callback ordering can contribute to these even for valid recordings; eligible rejections remain in the reported rates.', '',
          '## What the results demonstrate', '',
          '- Abrupt heading bias and large position outliers are favorable cases for innovation rejection: B avoids many damaging corrections.',
          '- Healthy operation pays a cost for conservative process uncertainty and rejection policies. B is not uniformly more accurate.',
          '- Encoder slip is a motion-model fault. It can make healthy absolute observations look inconsistent, leading to harmful quarantine.',
          '- Gradual drift can be assimilated before it becomes conspicuous; later rejection and re-entry can struggle to recover. Detecting disagreement is not identifying bias.',
          '- Delay/reordering tests exercise causal bounded replay. A good wheel/heading combination can make discarding some delayed position data look competitive in these particular trajectories.',
          '- Quarantine is not a permanent disabled flag: probes continue, but re-entry is not guaranteed before the 20-second horizon. A failed recovery remains a failed recovery.', '',
          'Figures below use seed 100. The tables retain all three seeds, including failures not visible in a selected figure.', '',
          '![Heading-bias comparison](figures/fault_heading_bias.png)', '',
          '![Encoder-slip failure case](figures/fault_encoder_slip.png)', '',
          '![Gradual-drift failure case](figures/fault_heading_drift.png)', '',
          '## Reproduction and evidence', '',
          'See [the design guide](FAULT_TOLERANCE.md) for equations, message/frame conventions, observability, thresholds, and exact metric definitions.',
          'The README provides standalone and ROS commands. Full recordings and logs remain in `outputs/fault_held_out_20261229/`.',
          'Compact committed evidence: [summary JSON](fault_summary.json), [per-run CSV](fault_per_run.csv), [fault episodes](fault_episodes.csv), and [environment](fault_environment.json).', '',
          f'Frozen policy SHA256 (LF-normalized UTF-8): `{sha}`.', '',
          'No hardware validation, exhaustive baseline tuning, inner C latency measurement, safety certification, or general superiority claim is made.']
if args.followup:
    followup = Path(args.followup)
    followup_data = {name: json.loads((followup / f'{name}_metrics.json').read_text()) for name, _ in methods}
    (docs / 'fault_recovery_followup.json').write_text(json.dumps(followup_data, indent=2) + '\n', encoding='utf-8')
    lines += ['', '## Separate longer recovery follow-up', '',
              'A separate 40-second circle with seed 200 used the same heading-drift timing (5-14 s) and unchanged policy.',
              'This is not another seed of the primary 20-second experiment: extending circle duration also changes its commanded angular speed.',
              'It tests a practical return-to-service path over a longer horizon, not universal recovery or an unchanged-trajectory continuation.', '',
              '| Method | Position RMSE [m] | Sensor return after fault [s] | Pose recovery after fault [s] |',
              '|---|---:|---:|---:|']
    for method, label in methods:
        m = followup_data[method]
        f = m['faults'][0]
        values = ['n/a' if f[k] is None else f'{f[k]:.2f}' for k in ('sensor_return_s', 'pose_recovery_s')]
        lines.append(f"| {label} | {m['position_rmse_m']:.3f} | {values[0]} | {values[1]} |")
    lines += ['', 'The guarded node returns the recovered heading stream to service in this follow-up, but its whole-run RMSE remains worse than A.',
              'The follow-up is excluded from the three-seed primary tables. [Raw follow-up metrics](fault_recovery_followup.json).']
(docs / 'FAULT_RESULTS.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
a = index[('heading_bias', 'ros_original')]['position_rmse_m_mean']
b = index[('heading_bias', 'ros_guarded')]['position_rmse_m_mean']
resume = f'''# Measured resume bullets and contribution scope

Use these only after reviewing and reproducing the work you intend to discuss.

- Extended a differential-drive NumPy EKF with innovation gating, persistent-disagreement monitoring, sensor recovery, and bounded delayed-measurement replay; evaluated {len(runs)} held-out recordings across ten scenarios using ROS 2 Jazzy and robot_localization.
- Reduced mean position RMSE under the specified abrupt heading-bias scenario from {a:.3f} m to {b:.3f} m across three held-out seeds; documented healthy-run tradeoffs and failure cases involving slip and gradual bias drift.
- Built ROS 2 sensor/covariance adapters, input-only rosbag2 recording, diagnostic publishing, causal A/B/C comparison, and reproducible accuracy, recovery, consistency, and latency reports.

Project-specific implemented work includes the recording/evaluation boundary,
guarded filter and return-to-service policy, replay engine, ROS adapters, experiment
suite, and failure analysis. The original EKF/simulator are reused; robot_localization
is an external established comparison. This extension was developed with AI
assistance. Personal authorship claims should describe the portions independently
implemented, derived, reproduced, or analyzed by the person presenting it.

These bullets describe a synthetic CPU-only experiment, not a deployed robot or
a demonstrated improvement over all baselines in all conditions. No unimplemented
bias-state estimator or unavailable C diagnostic metric is claimed.
'''
(docs / 'FAULT_RESUME.md').write_text(resume, encoding='utf-8')
print(f'Built report from {len(runs)} completed ROS A/B/C recordings')
