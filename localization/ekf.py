"""Three-state EKF. This module has no access to simulation or ground truth."""

import numpy as np
from .motion import motion, wrap_angle


class EKF:
    def __init__(self, initial_estimate, initial_std, wheel_base, noise):
        self.mean = np.array(initial_estimate, dtype=float)
        self.mean[2] = wrap_angle(self.mean[2])
        self.covariance = np.diag(np.square(initial_std))
        self.wheel_base = wheel_base
        self.noise = dict(noise)

    def predict(self, wheel_distances, dt):
        if dt <= 0:
            raise ValueError("Prediction needs a positive time interval")
        wheels = np.asarray(wheel_distances)
        self.mean, F, G = motion(self.mean, wheels, self.wheel_base)
        # White encoder noise accumulates with elapsed time. A distance term
        # allows extra uncertainty while moving; it does not estimate bias.
        variances = (self.noise["encoder_std_m_sqrt_s"] ** 2 * dt
                     + (self.noise["wheel_distance_std_fraction"] * np.abs(wheels)) ** 2)
        Q = G @ np.diag(variances) @ G.T
        self.covariance = F @ self.covariance @ F.T + Q
        self.covariance = (self.covariance + self.covariance.T) / 2

    def update(self, kind, value):
        if kind == "heading":
            H = np.array([[0., 0., 1.]])
            R = np.array([[self.noise["heading_std_rad"] ** 2]])
        elif kind == "position":
            H = np.array([[1., 0., 0.], [0., 1., 0.]])
            R = np.eye(2) * self.noise["position_std_m"] ** 2
        else:
            raise ValueError(f"Unknown measurement type: {kind}")
        innovation = np.asarray(value) - H @ self.mean
        if kind == "heading":
            innovation[0] = wrap_angle(innovation[0])
        P = self.covariance
        S = H @ P @ H.T + R
        # Solve the linear system rather than explicitly inverting S.
        K = np.linalg.solve(S, H @ P).T
        self.mean += K @ innovation
        self.mean[2] = wrap_angle(self.mean[2])
        residual_map = np.eye(3) - K @ H
        # Joseph form is less vulnerable to numerical loss of positive variance.
        self.covariance = residual_map @ P @ residual_map.T + K @ R @ K.T
        self.covariance = (self.covariance + self.covariance.T) / 2
