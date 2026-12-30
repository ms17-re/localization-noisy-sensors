"""Generate once, then run causal A/B replay on the identical recording."""
import argparse
import csv
import json
import platform
from pathlib import Path
import numpy as np
from .events import load_packets, save_packets
from .evaluation import evaluate
from .injector import generate
from .replay import Engine
from .settings import load_experiment, load_policy, online_settings


def write_json(path, data):
    Path(path).write_text(json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def create_run(path, experiment_path, seed, policy_path=None):
    out = Path(path)
    if out.exists() and any(out.iterdir()):
        raise ValueError(f'Refusing to overwrite {out}')
    data, simulation = load_experiment(experiment_path)
    policy = load_policy(policy_path)
    times, truth, packets = generate(simulation, data.get('faults', []), seed)
    out.mkdir(parents=True, exist_ok=True)
    save_packets(out / 'inputs.jsonl', packets)
    np.savez_compressed(out / 'truth.npz', times=times, poses=truth)
    write_json(out / 'experiment.json', {**data, 'seed': seed, 'resolved_simulation': simulation})
    write_json(out / 'online.json', {'settings': online_settings(simulation), 'policy': policy})
    write_json(out / 'host.json', {'platform': platform.platform(), 'python': platform.python_version(),
                                 'numpy': np.__version__, 'processor': platform.processor(),
                                 'timing': 'perf_counter_ns around complete receive(), including replay and snapshots'})
    return out


def run_ab(path, plot=False):
    out = Path(path)
    online = json.loads((out / 'online.json').read_text())
    meta = json.loads((out / 'experiment.json').read_text())
    packets = load_packets(out / 'inputs.jsonl')
    with np.load(out / 'truth.npz') as data:
        times, truth = data['times'], data['poses']
    results = {}
    series = {}
    for name, guarded in [('original', False), ('guarded', True)]:
        engine = Engine(online['settings'], online['policy'], guarded=guarded)
        poses, covariances, statuses, audit = [], [], [], []
        cursor = 0
        for now in times:
            engine.clock(float(now))
            while cursor < len(packets) and packets[cursor].arrival <= now + 1e-8:
                decision = engine.receive(packets[cursor], now=float(packets[cursor].arrival))
                audit.append(decision)
                audit.extend(decision.get('released_decisions', []))
                cursor += 1
            poses.append(engine.filter.mean.copy())
            covariances.append(engine.filter.covariance.copy())
            statuses.append(engine.diagnostics(float(now)))
        # Delayed tail packets are not allowed to improve already published poses.
        poses, covariances = np.array(poses), np.array(covariances)
        metrics, nees = evaluate(times, truth, poses, covariances, audit, statuses, meta.get('faults', []))
        np.savez_compressed(out / f'{name}.npz', times=times, poses=poses, covariance=covariances, nees=nees)
        write_json(out / f'{name}_audit.json', audit)
        write_json(out / f'{name}_status.json', statuses)
        write_json(out / f'{name}_metrics.json', metrics)
        results[name], series[name] = metrics, (poses, covariances)
    if plot:
        from .visualization import dashboard
        dashboard(out)
    return results


def summarize(root):
    root = Path(root)
    rows = []
    fault_rows = []
    for run in sorted(root.glob('*/seed_*')):
        metadata = json.loads((run / 'experiment.json').read_text())
        for method in ('original', 'guarded', 'ros_original', 'ros_guarded', 'robot_localization'):
            path = run / f'{method}_metrics.json'
            if not path.exists():
                continue
            metrics = json.loads(path.read_text())
            rows.append({'experiment': metadata['name'], 'split': metadata['split'], 'seed': metadata['seed'],
                         'method': method, **{k: v for k, v in metrics.items() if not isinstance(v, (dict, list))}})
            for f in metrics.get('faults', []):
                fault_rows.append({'experiment': metadata['name'], 'seed': metadata['seed'], 'method': method, **f})
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with (root / 'per_run.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    if fault_rows:
        with (root / 'fault_metrics.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(fault_rows[0]))
            writer.writeheader()
            writer.writerows(fault_rows)
    summary = []
    for experiment, method in sorted({(r['experiment'], r['method']) for r in rows}):
        selected = [r for r in rows if r['experiment'] == experiment and r['method'] == method]
        row = {'experiment': experiment, 'split': selected[0]['split'], 'method': method, 'runs': len(selected)}
        for key in fields:
            values = [r.get(key) for r in selected]
            if key not in ('seed', 'experiment', 'split', 'method') and all(isinstance(v, (int, float)) for v in values):
                row[key + '_mean'] = float(np.mean(values))
                row[key + '_std'] = float(np.std(values, ddof=1)) if len(values) > 1 else None
        summary.append(row)
    write_json(root / 'summary.json', summary)
    lines = ['# Fault-handling benchmark', '', 'Mean +/- sample standard deviation across seeds.', '',
             '| Experiment | Split | Method | Runs | Position RMSE [m] | Heading RMSE [deg] |',
             '|---|---|---|---:|---:|---:|']
    for r in summary:
        pstd, hstd = r.get('position_rmse_m_std'), r.get('heading_rmse_deg_std')
        lines.append(f"| {r['experiment']} | {r['split']} | {r['method']} | {r['runs']} | "
                     f"{r['position_rmse_m_mean']:.3f} +/- {pstd or 0:.3f} | "
                     f"{r['heading_rmse_deg_mean']:.3f} +/- {hstd or 0:.3f} |")
    (root / 'summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    run = sub.add_parser('run')
    run.add_argument('--experiment', required=True)
    run.add_argument('--seed', type=int, default=0)
    run.add_argument('--policy')
    run.add_argument('--out', required=True)
    bench = sub.add_parser('benchmark')
    bench.add_argument('--manifest', required=True)
    bench.add_argument('--out', required=True)
    bench.add_argument('--policy')
    summary = sub.add_parser('summarize')
    summary.add_argument('--root', required=True)
    for command in ('plot', 'animate'):
        p = sub.add_parser(command)
        p.add_argument('--run', required=True)
    args = parser.parse_args(argv)
    if args.command == 'run':
        create_run(args.out, args.experiment, args.seed, args.policy)
        print(json.dumps(run_ab(args.out, plot=True), indent=2))
    elif args.command == 'benchmark':
        destination = Path(args.out)
        if destination.exists() and any(destination.iterdir()):
            parser.error('Benchmark output must be empty')
        manifest = Path(args.manifest)
        entries = json.loads(manifest.read_text())
        for relative in entries:
            path = manifest.parent / relative
            data, _ = load_experiment(path)
            for index, seed in enumerate(data['seeds']):
                out = destination / data['name'] / f'seed_{seed:03d}'
                create_run(out, path, seed, args.policy)
                run_ab(out, plot=(index == 0))
            print(f"Completed {data['name']}: {len(data['seeds'])} seeds", flush=True)
        summarize(destination)
    elif args.command == 'summarize':
        summarize(args.root)
    else:
        from .visualization import dashboard, animate
        (dashboard if args.command == 'plot' else animate)(Path(args.run))


if __name__ == '__main__':
    main()
