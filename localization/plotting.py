"""Headless figures and GIFs; plotting never supplies data to the filter."""

import os
from pathlib import Path

# Keep the default font/config cache alongside this self-contained project.
os.environ.setdefault("MPLCONFIGDIR", str(Path(__file__).resolve().parent.parent / ".mplconfig"))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Ellipse
import numpy as np
from .metrics import pose_errors


COLORS = {"truth": "#172b4d", "odometry": "#c76524", "ekf": "#087e8b"}


def ellipse_parameters(covariance):
    """95% joint Gaussian x/y ellipse: chi-square(2) quantile = 5.991."""
    values, vectors = np.linalg.eigh(covariance[:2, :2])
    order = np.argsort(values)[::-1]
    values, vectors = values[order], vectors[:, order]
    width, height = 2 * np.sqrt(5.991 * np.maximum(values, 0))
    angle = np.rad2deg(np.arctan2(vectors[1, 0], vectors[0, 0]))
    return width, height, angle


def _shade(ax, config):
    for index, interval in enumerate(config["slip"]):
        ax.axvspan(interval["start_s"], interval["end_s"], color="#d99c27", alpha=.12,
                   label="slip" if index == 0 else None)
    intervals = sorted({(d["start_s"], d["end_s"]) for d in config["dropouts"]})
    for index, (start, end) in enumerate(intervals):
        ax.axvspan(start, end, color="#8d5ba6", alpha=.1, label="sensor dropout" if index == 0 else None)


def plot_run(estimates, truth, config, output):
    t = estimates.times
    e_odom = pose_errors(estimates.odometry, truth)
    e_ekf = pose_errors(estimates.ekf, truth)
    std = np.sqrt(np.maximum(np.diagonal(estimates.covariance, axis1=1, axis2=2), 0))
    fig, axes = plt.subplots(2, 2, figsize=(13, 9), constrained_layout=True)
    trajectory, position, components, heading = axes.flat
    for label, poses in (("truth", truth), ("odometry", estimates.odometry), ("ekf", estimates.ekf)):
        trajectory.plot(poses[:, 0], poses[:, 1], color=COLORS[label], label=label, lw=1.7)
    trajectory.scatter(*truth[0, :2], color=COLORS["truth"], marker="o", s=30, label="start")
    trajectory.scatter(*truth[-1, :2], color=COLORS["truth"], marker="x", s=45, label="truth end")
    for i in np.linspace(0, len(t) - 1, 13, dtype=int):
        width, height, angle = ellipse_parameters(estimates.covariance[i])
        trajectory.add_patch(Ellipse(estimates.ekf[i, :2], width, height, angle=angle,
                                    edgecolor=COLORS["ekf"], facecolor="none", alpha=.55))
    trajectory.set(title="Trajectory and EKF 95% position ellipses", xlabel="x [m]", ylabel="y [m]")
    trajectory.set_aspect("equal", adjustable="datalim")
    trajectory.legend(fontsize=8)
    position.plot(t, np.linalg.norm(e_odom[:, :2], axis=1), color=COLORS["odometry"], label="odometry")
    position.plot(t, np.linalg.norm(e_ekf[:, :2], axis=1), color=COLORS["ekf"], label="EKF")
    position.set(title="Position error magnitude", ylabel="error [m]")
    for j, (label, color) in enumerate((("x", "#087e8b"), ("y", "#8862a1"))):
        components.plot(t, e_ekf[:, j], color=color, label=f"EKF {label} error")
        components.fill_between(t, -1.96 * std[:, j], 1.96 * std[:, j], color=color, alpha=.12,
                                label=f"{label}: ±1.96 predicted std")
    components.set(title="Position error and marginal uncertainty", ylabel="signed error [m]")
    heading.plot(t, np.rad2deg(e_odom[:, 2]), color=COLORS["odometry"], label="odometry")
    heading.plot(t, np.rad2deg(e_ekf[:, 2]), color=COLORS["ekf"], label="EKF")
    heading.fill_between(t, -np.rad2deg(1.96 * std[:, 2]), np.rad2deg(1.96 * std[:, 2]),
                         color=COLORS["ekf"], alpha=.15, label="±1.96 predicted std")
    heading.set(title="Wrapped heading error", ylabel="signed error [degrees]")
    for ax in (position, components, heading):
        _shade(ax, config)
        ax.set_xlabel("time [s]")
        ax.legend(fontsize=7)
        ax.grid(alpha=.2)
    trajectory.grid(alpha=.2)
    fig.suptitle(f"Robot Localization with Noisy Sensors — {config['name']}", fontsize=15)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def animate_run(estimates, truth, output, stride=10, fps=20):
    if stride < 1 or fps < 1:
        raise ValueError("stride and fps must be positive")
    fig, ax = plt.subplots(figsize=(7, 6), constrained_layout=True)
    all_xy = np.vstack((truth[:, :2], estimates.odometry[:, :2], estimates.ekf[:, :2]))
    low, high = all_xy.min(axis=0) - .6, all_xy.max(axis=0) + .6
    ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), xlabel="x [m]", ylabel="y [m]")
    ax.set_aspect("equal")
    ax.grid(alpha=.2)
    histories = {}
    markers = {}
    for label in COLORS:
        histories[label], = ax.plot([], [], color=COLORS[label], label=label)
        markers[label], = ax.plot([], [], "o", color=COLORS[label], ms=5)
    heading_line, = ax.plot([], [], color=COLORS["ekf"], lw=3)
    ellipse = Ellipse((0, 0), 0, 0, facecolor="none", edgecolor=COLORS["ekf"], alpha=.7)
    ax.add_patch(ellipse)
    ax.legend()
    series = {"truth": truth, "odometry": estimates.odometry, "ekf": estimates.ekf}
    frames = list(range(0, len(truth), stride))
    if frames[-1] != len(truth) - 1:
        frames.append(len(truth) - 1)

    def draw(i):
        for label, poses in series.items():
            histories[label].set_data(poses[:i + 1, 0], poses[:i + 1, 1])
            markers[label].set_data([poses[i, 0]], [poses[i, 1]])
        pose = estimates.ekf[i]
        heading_line.set_data([pose[0], pose[0] + .35 * np.cos(pose[2])],
                              [pose[1], pose[1] + .35 * np.sin(pose[2])])
        ellipse.center = pose[:2]
        ellipse.width, ellipse.height, ellipse.angle = ellipse_parameters(estimates.covariance[i])
        ax.set_title(f"Localization replay • t = {estimates.times[i]:.2f} s\n95% EKF position ellipse")
        return list(histories.values()) + list(markers.values()) + [ellipse, heading_line]

    animation = FuncAnimation(fig, draw, frames=frames, interval=1000 / fps, blit=False)
    animation.save(output, writer=PillowWriter(fps=fps))
    plt.close(fig)
