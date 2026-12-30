"""Offline sensor fault injection. Fault annotations never enter the estimator."""
from copy import deepcopy
import numpy as np
from localization.motion import wrap_angle
from localization.simulator import simulate
from .events import Packet


def generate(config, faults, seed):
    simulation = deepcopy(config)
    for f in faults:
        if f["type"] == "slip":
            simulation["slip"].append({"start_s": f["start_s"], "end_s": f["end_s"],
                                       "left_fraction": f.get("left_fraction", 0.3),
                                       "right_fraction": f.get("right_fraction", 0.0)})
    from localization.config import validate
    validate(simulation)
    times, truth, source = simulate(simulation, seed)
    packets = []
    n = config["filter"]
    for uid, original in enumerate(source):
        t, kind = original.time_s, original.kind
        value = np.array(original.value, dtype=float)
        arrival, drop = t, False
        for f in faults:
            if f["sensor"] != kind or not f["start_s"] <= t < f["end_s"]:
                continue
            effect = f["type"]
            if effect in ("bias", "outlier", "drift"):
                scale = t - f["start_s"] if effect == "drift" else 1.0
                value += np.array(f["offset"]) * scale
            elif effect == "dropout":
                drop = True
            elif effect == "delay":
                arrival += f["delay_s"]
            elif effect == "reorder" and uid % f.get("every_n", 3) == 0:
                arrival += f["delay_s"]
        if drop:
            continue
        if kind == "heading":
            value[0] = wrap_angle(value[0])
            R = np.array([[n["heading_std_rad"] ** 2]])
        elif kind == "position":
            R = np.eye(2) * n["position_std_m"] ** 2
        else:
            R = np.diag(n["encoder_std_m_sqrt_s"] ** 2 / config["encoder_hz"]
                        + (n["wheel_distance_std_fraction"] * np.abs(value)) ** 2)
        packets.append(Packet(uid, t, arrival, kind, tuple(value), tuple(R.ravel()),
                              1 / config["encoder_hz"] if kind == "wheel" else 0).validate())
    packets.sort(key=lambda p: (p.arrival, p.key))
    return times, truth, packets
