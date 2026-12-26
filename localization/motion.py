"""Differential-drive motion in metres and radians, with analytic Jacobians."""

import numpy as np


def wrap_angle(angle):
    """Map a scalar or array to [-pi, pi); +pi is represented as -pi."""
    return (np.asarray(angle) + np.pi) % (2 * np.pi) - np.pi


def motion(pose, wheels, wheel_base):
    """Exact constant-curvature step; wheels contains [left, right] distances.

    Returns (new_pose, F, G), where F = df/dpose and G = df/dwheels.
    The sinc factor makes straight travel and in-place rotation well behaved.
    """
    left, right = wheels
    distance = (left + right) / 2
    turn = (right - left) / wheel_base
    half = turn / 2
    # np.sinc uses sin(pi*x)/(pi*x), so divide its argument by pi.
    arc = np.sinc(half / np.pi)
    if abs(half) < 1e-4:
        arc_derivative = -half / 6 + half**3 / 60 - half**5 / 1680
    else:
        arc_derivative = (half * np.cos(half) - np.sin(half)) / (2 * half**2)
    direction = pose[2] + half
    c, s = np.cos(direction), np.sin(direction)
    step = distance * arc * np.array([c, s])
    result = np.asarray(pose, dtype=float).copy()
    result[:2] += step
    result[2] = wrap_angle(result[2] + turn)
    F = np.eye(3)
    F[:2, 2] = [-step[1], step[0]]
    along = 0.5 * arc * np.array([c, s])
    turning = distance * np.array([
        arc_derivative * c - 0.5 * arc * s,
        arc_derivative * s + 0.5 * arc * c,
    ])
    G = np.empty((3, 2))
    G[:2, 0] = along - turning / wheel_base
    G[:2, 1] = along + turning / wheel_base
    G[2] = [-1 / wheel_base, 1 / wheel_base]
    return result, F, G
