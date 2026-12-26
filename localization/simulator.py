"""Generate truth and sensor packets. No estimator is imported here."""

import numpy as np
from .motion import motion, wrap_angle
from .recording import Measurement


def command(config, time_s):
    """Open-loop trajectories; a closed path is one full circle."""
    speed = config["speed_mps"]
    phase = time_s / config["duration_s"]
    if config["trajectory"] == "straight":
        omega = 0.0
    elif config["trajectory"] == "closed":
        omega = 2 * np.pi / config["duration_s"]
    else:
        omega = (0.0, 0.45, 0.0, -0.55)[min(int(phase * 4), 3)]
    half_difference = omega * config["wheel_base_m"] / 2
    return np.array([speed - half_difference, speed + half_difference])


def _dropout(config, sensor, time_s):
    return any(d["sensor"] == sensor and d["start_s"] <= time_s < d["end_s"]
               for d in config["dropouts"])


def simulate(config, seed):
    """Return (times, truth, packets), with truth kept out of every packet.

    Separate RNG streams make common sensor noise identical across dropout and
    slip ablations. Draw before dropping so missing packets do not shift noise.
    """
    wheel_rng, heading_rng, position_rng = [
        np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(3)
    ]
    hz = config["encoder_hz"]
    dt = 1 / hz
    count = round(config["duration_s"] * hz)
    times = np.arange(count + 1) / hz
    truth = np.zeros((count + 1, 3))
    truth[0] = config["initial_pose"]
    truth[0, 2] = wrap_angle(truth[0, 2])
    packets = []
    sensor = config["sensors"]
    periods = {name: round(hz / config[f"{name}_hz"]) if config[f"{name}_hz"] else None
               for name in ("heading", "position")}
    for k in range(1, count + 1):
        start, end = times[k - 1], times[k]
        wheel_rotation = command(config, (start + end) / 2) * dt
        traction = np.ones(2)
        for slip in config["slip"]:
            if slip["start_s"] <= (start + end) / 2 < slip["end_s"]:
                traction -= [slip["left_fraction"], slip["right_fraction"]]
        truth[k] = motion(truth[k - 1], wheel_rotation * traction, config["wheel_base_m"])[0]
        observed_wheels = wheel_rotation * (1 + np.array(sensor["encoder_scale_bias"]))
        observed_wheels += wheel_rng.normal(0, sensor["encoder_std_m_sqrt_s"] * np.sqrt(dt), 2)
        packets.append(Measurement(float(end), "wheel", tuple(observed_wheels)))
        for name in ("heading", "position"):
            if periods[name] is None or k % periods[name]:
                continue
            if name == "heading":
                value = (float(wrap_angle(truth[k, 2] + sensor["heading_bias_rad"]
                         + heading_rng.normal(0, sensor["heading_std_rad"]))),)
            else:
                value = tuple(truth[k, :2] + sensor["position_bias_m"]
                              + position_rng.normal(0, sensor["position_std_m"], 2))
            if not _dropout(config, name, end):
                packets.append(Measurement(float(end), name, value))
    return times, truth, packets
