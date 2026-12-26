"""Reproducible command-line simulation, replay, evaluation, and animation."""

import argparse
import csv
import json
import platform
from importlib.metadata import version
from pathlib import Path
import numpy as np
from .config import load_config
from .metrics import score
from .recording import load_measurements, save_measurements
from .replay import replay
from .simulator import simulate


def _write_json(path, data):
    Path(path).write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def make_run(config, seed, directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    # Refuse accidental overwrites of a previously recorded experiment.
    if any(directory.iterdir()):
        raise ValueError(f"Output directory must be empty: {directory}")
    times, truth, packets = simulate(config, seed)
    save_measurements(directory / "sensors.jsonl", packets)
    np.savez_compressed(directory / "truth.npz", times=times, poses=truth)
    _write_json(directory / "config.json", config)
    _write_json(directory / "run.json", {
        "seed": seed, "python": platform.python_version(), "numpy": np.__version__,
        "matplotlib": version("matplotlib"), "sensor_packets": len(packets),
    })
    return directory


def replay_run(directory):
    directory = Path(directory)
    c = load_config(directory / "config.json")
    packets = load_measurements(directory / "sensors.jsonl")
    result = replay(packets, c["wheel_base_m"], c["initial_estimate"], c["initial_std"], c["filter"])
    np.savez_compressed(directory / "estimates.npz", times=result.times, odometry=result.odometry,
                        ekf=result.ekf, covariance=result.covariance)
    return c, result


def evaluate_run(directory, plot=True):
    directory = Path(directory)
    c, result = replay_run(directory)
    with np.load(directory / "truth.npz", allow_pickle=False) as data:
        times, truth = data["times"], data["poses"]
    metrics = score(result, times, truth)
    _write_json(directory / "metrics.json", metrics)
    if plot:
        from .plotting import plot_run
        plot_run(result, truth, c, directory / "trajectory.png")
    return metrics


def run_suite(config_paths, seeds, out):
    if seeds < 2:
        raise ValueError("A variability summary needs at least two seeds")
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise ValueError(f"Suite output directory must be empty: {out}")
    configs = [(Path(p).stem, load_config(p)) for p in config_paths]
    if len({name for name, _ in configs}) != len(configs):
        raise ValueError("Configuration file stems must be unique")
    rows = []
    for stem, c in configs:
        for seed in range(seeds):
            directory = make_run(c, seed, out / stem / f"seed_{seed:03d}")
            metrics = evaluate_run(directory, plot=(seed == 0))
            for method, values in metrics.items():
                rows.append({"experiment": stem, "seed": seed, "method": method, **values})
        print(f"Completed {stem}: {seeds} seeds", flush=True)
    with (out / "per_seed.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = []
    for name, _ in configs:
        for method in ("odometry", "ekf"):
            selected = [r for r in rows if r["experiment"] == name and r["method"] == method]
            row = {"experiment": name, "method": method, "seeds": seeds}
            for metric in ("position_rmse_m", "heading_rmse_rad", "heading_rmse_deg"):
                values = np.array([r[metric] for r in selected])
                row.update({f"{metric}_mean": float(values.mean()),
                            f"{metric}_std": float(values.std(ddof=1)),
                            f"{metric}_min": float(values.min()),
                            f"{metric}_max": float(values.max())})
            summary.append(row)
    with (out / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    _write_json(out / "summary.json", summary)
    lines = ["# Executed experiment summary", "",
             f"Seeds 0–{seeds - 1}; mean ± sample standard deviation across seeds.", "",
             "| Experiment | Method | Position RMSE [m] | Heading RMSE [deg] |",
             "|---|---|---:|---:|"]
    for r in summary:
        lines.append(f"| {r['experiment']} | {r['method']} | "
                     f"{r['position_rmse_m_mean']:.3f} ± {r['position_rmse_m_std']:.3f} | "
                     f"{r['heading_rmse_deg_mean']:.3f} ± {r['heading_rmse_deg_std']:.3f} |")
    (out / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("simulate", help="Generate separate truth and sensor recordings")
    sim.add_argument("--config", required=True)
    sim.add_argument("--seed", type=int, default=0)
    sim.add_argument("--out", required=True)
    for name in ("replay", "evaluate", "animate"):
        cmd = sub.add_parser(name)
        cmd.add_argument("--run", required=True)
        if name == "animate":
            cmd.add_argument("--stride", type=int, default=10)
            cmd.add_argument("--fps", type=int, default=20)
    suite = sub.add_parser("suite", help="Paired comparisons and variability across random seeds")
    suite.add_argument("--configs", nargs="+", required=True)
    suite.add_argument("--seeds", type=int, default=10, help="Run seeds 0 through N-1")
    suite.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == "simulate":
            path = make_run(load_config(args.config), args.seed, args.out)
            print(f"Recorded sensor packets and separate truth in {path}")
        elif args.command == "replay":
            _, result = replay_run(args.run)
            print(f"Replayed {len(result.times) - 1} wheel packets; truth was not loaded")
        elif args.command == "evaluate":
            print(json.dumps(evaluate_run(args.run), indent=2))
        elif args.command == "suite":
            run_suite(args.configs, args.seeds, args.out)
        else:
            from .plotting import animate_run
            _, result = replay_run(args.run)
            with np.load(Path(args.run) / "truth.npz", allow_pickle=False) as data:
                truth = data["poses"]
                # Match timestamps before displaying a comparison.
                score(result, data["times"], truth)
            output = Path(args.run) / "animation.gif"
            animate_run(result, truth, output, args.stride, args.fps)
            print(f"Saved {output}")
    except (ValueError, KeyError, OSError) as exc:
        parser.exit(2, f"error: {exc}\n")


if __name__ == "__main__":
    main()
