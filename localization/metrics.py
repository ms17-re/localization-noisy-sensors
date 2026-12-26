"""Evaluation is the only stage that compares estimates with ground truth."""

import numpy as np
from .motion import wrap_angle


def pose_errors(estimate, truth):
    if estimate.shape != truth.shape:
        raise ValueError("Estimate and truth shapes must match")
    errors = estimate - truth
    errors[:, 2] = wrap_angle(errors[:, 2])
    return errors


def rmse(estimate, truth):
    error = pose_errors(estimate, truth)
    return {
        "position_rmse_m": float(np.sqrt(np.mean(np.sum(error[:, :2] ** 2, axis=1)))),
        "heading_rmse_rad": float(np.sqrt(np.mean(error[:, 2] ** 2))),
        "heading_rmse_deg": float(np.rad2deg(np.sqrt(np.mean(error[:, 2] ** 2)))),
    }


def score(estimates, truth_times, truth):
    if estimates.times.shape != truth_times.shape or not np.allclose(estimates.times, truth_times, rtol=0, atol=1e-9):
        raise ValueError("Truth and estimates must share timestamps; no hidden interpolation")
    return {"odometry": rmse(estimates.odometry, truth), "ekf": rmse(estimates.ekf, truth)}
