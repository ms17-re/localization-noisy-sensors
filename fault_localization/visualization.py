"""Static dashboard and animation of causal estimates during faults."""
import json
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR', str(Path(__file__).resolve().parent.parent / '.mplconfig'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
from localization.metrics import pose_errors

COLORS = {'truth': '#192e45', 'original': '#d46c2b', 'guarded': '#008b80', 'robot_localization': '#875bb1'}


def _load(path):
    path = Path(path)
    with np.load(path / 'truth.npz') as data:
        t, truth = data['times'], data['poses']
    series = {}
    for name in ('original', 'guarded', 'robot_localization'):
        source = path / f'{name}.npz'
        if name != 'robot_localization' and (path / f'ros_{name}.npz').exists():
            source = path / f'ros_{name}.npz'
        if source.exists():
            with np.load(source) as data:
                series[name] = (data['poses'], data['covariance'])
    return t, truth, series


def dashboard(path):
    path = Path(path)
    t, truth, series = _load(path)
    metadata = json.loads((path / 'experiment.json').read_text())
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    track, position, heading, uncertainty = axes.flat
    track.plot(truth[:, 0], truth[:, 1], color=COLORS['truth'], label='truth')
    for name, (poses, covariance) in series.items():
        error = pose_errors(poses, truth)
        track.plot(poses[:, 0], poses[:, 1], color=COLORS[name], label=name)
        position.plot(t, np.linalg.norm(error[:, :2], axis=1), color=COLORS[name], label=name)
        heading.plot(t, np.rad2deg(error[:, 2]), color=COLORS[name], label=name)
        uncertainty.plot(t, np.sqrt(covariance[:, 0, 0] + covariance[:, 1, 1]), color=COLORS[name], label=name)
    for ax in (position, heading, uncertainty):
        for i, f in enumerate(metadata.get('faults', [])):
            ax.axvspan(f['start_s'], f['end_s'], color='#bd8d31', alpha=.12)
        ax.set_xlabel('arrival-clock time [s]')
    track.set(xlabel='x [m]', ylabel='y [m]', title='Causal trajectories')
    track.set_aspect('equal', adjustable='datalim')
    position.set(title='Actual position error', ylabel='error [m]')
    heading.set(title='Actual wrapped heading error', ylabel='error [deg]')
    uncertainty.set(title='Predicted position uncertainty', ylabel='sqrt(Pxx + Pyy) [m]')
    for ax in axes.flat:
        ax.legend(fontsize=8)
        ax.grid(alpha=.2)
    fig.suptitle(metadata['name'] + ' - shaded intervals are evaluation labels')
    fig.savefig(path / 'dashboard.png', dpi=140)
    plt.close(fig)


def animate(path):
    path = Path(path)
    t, truth, series = _load(path)
    fig, (ax, error_ax) = plt.subplots(1, 2, figsize=(10, 5), constrained_layout=True)
    all_poses = {'truth': truth, **{k: v[0] for k, v in series.items()}}
    xy = np.concatenate([v[:, :2] for v in all_poses.values()])
    ax.set(xlim=(xy[:, 0].min() - .5, xy[:, 0].max() + .5),
           ylim=(xy[:, 1].min() - .5, xy[:, 1].max() + .5), xlabel='x [m]', ylabel='y [m]')
    ax.set_aspect('equal')
    lines = {k: ax.plot([], [], color=COLORS[k], label=k)[0] for k in all_poses}
    errors = {k: np.linalg.norm(v[0][:, :2] - truth[:, :2], axis=1) for k, v in series.items()}
    err_lines = {k: error_ax.plot([], [], color=COLORS[k], label=k)[0] for k in series}
    error_ax.set(xlim=(0, t[-1]), ylim=(0, max(float(v.max()) for v in errors.values()) * 1.1 + .1),
                 xlabel='time [s]', ylabel='actual position error [m]')
    metadata = json.loads((path / 'experiment.json').read_text())
    for fault in metadata.get('faults', []):
        error_ax.axvspan(fault['start_s'], fault['end_s'], alpha=.12, color='orange')
    for panel in (ax, error_ax):
        panel.legend(fontsize=7)
        panel.grid(alpha=.2)
    def draw(i):
        for k, poses in all_poses.items():
            lines[k].set_data(poses[:i + 1, 0], poses[:i + 1, 1])
        for k, error in errors.items():
            err_lines[k].set_data(t[:i + 1], error[:i + 1])
        fig.suptitle(f"{metadata['name']} | t={t[i]:.2f}s")
        return list(lines.values()) + list(err_lines.values())
    frames = list(range(0, len(t), 4))
    if frames[-1] != len(t) - 1:
        frames.append(len(t) - 1)
    FuncAnimation(fig, draw, frames=frames, interval=100).save(path / 'comparison.gif', writer=PillowWriter(fps=10))
    plt.close(fig)
