"""Replay one shared sensor stream through odometry and the EKF."""

from dataclasses import dataclass
import numpy as np
from .ekf import EKF
from .motion import motion, wrap_angle


@dataclass
class Estimates:
    times: np.ndarray
    odometry: np.ndarray
    ekf: np.ndarray
    covariance: np.ndarray


def replay(measurements, wheel_base, initial_estimate, initial_std, filter_noise):
    """Only sensor packets, geometry, an explicit prior, and tuning enter here.

    Absolute packets must follow a wheel packet at the same timestamp. Both
    methods use precisely the same wheel packets and initial pose estimate.
    """
    filter_ = EKF(initial_estimate, initial_std, wheel_base, filter_noise)
    odometry = np.array(initial_estimate, dtype=float)
    odometry[2] = wrap_angle(odometry[2])
    times = [0.0]
    odom_history = [odometry.copy()]
    means = [filter_.mean.copy()]
    covariances = [filter_.covariance.copy()]
    last_packet_time = 0.0
    for packet in measurements:
        if not np.isfinite(packet.time_s) or packet.time_s < last_packet_time:
            raise ValueError("Sensor packets must have ordered finite timestamps")
        last_packet_time = packet.time_s
        if packet.kind == "wheel":
            dt = packet.time_s - times[-1]
            filter_.predict(packet.value, dt)
            odometry = motion(odometry, packet.value, wheel_base)[0]
            times.append(packet.time_s)
            odom_history.append(odometry.copy())
            means.append(filter_.mean.copy())
            covariances.append(filter_.covariance.copy())
        else:
            if len(times) == 1 or not np.isclose(packet.time_s, times[-1], rtol=0, atol=1e-9):
                raise ValueError("Absolute packet must follow a wheel packet at the same time")
            filter_.update(packet.kind, packet.value)
            means[-1] = filter_.mean.copy()
            covariances[-1] = filter_.covariance.copy()
    if len(times) == 1:
        raise ValueError("No wheel packets to replay")
    return Estimates(np.array(times), np.array(odom_history), np.array(means), np.array(covariances))
