"""JSON experiment configuration, defaults, and explicit input validation."""

from copy import deepcopy
import json
import math
from pathlib import Path


DEFAULTS = {
    "name": "closed", "trajectory": "closed", "duration_s": 40.0,
    "speed_mps": 0.6, "wheel_base_m": 0.4, "encoder_hz": 50,
    "heading_hz": 10, "position_hz": 1,
    "initial_pose": [0.0, 0.0, 0.0], "initial_estimate": [0.0, 0.0, 0.0],
    "initial_std": [0.1, 0.1, 0.08],
    "sensors": {
        "encoder_std_m_sqrt_s": 0.006,
        "encoder_scale_bias": [0.015, -0.01],
        "heading_std_rad": 0.06, "heading_bias_rad": 0.0,
        "position_std_m": 0.25, "position_bias_m": [0.0, 0.0],
    },
    "filter": {
        "encoder_std_m_sqrt_s": 0.012,
        "wheel_distance_std_fraction": 0.03,
        "heading_std_rad": 0.06, "position_std_m": 0.25,
    },
    "slip": [], "dropouts": [],
}


def _merge(base, overrides):
    for key, value in overrides.items():
        if key not in base:
            raise ValueError(f"Unknown configuration key: {key}")
        if isinstance(base[key], dict):
            if not isinstance(value, dict):
                raise ValueError(f"{key} must be an object")
            _merge(base[key], value)
        else:
            base[key] = value


def validate(c):
    def positive(value, label, allow_zero=False):
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{label} must be finite")
        if value < 0 or (value == 0 and not allow_zero):
            raise ValueError(f"{label} must be {'nonnegative' if allow_zero else 'positive'}")

    for key in ("duration_s", "wheel_base_m", "encoder_hz"):
        positive(c[key], key)
    positive(c["speed_mps"], "speed_mps", allow_zero=True)
    if c["trajectory"] not in ("straight", "turns", "closed"):
        raise ValueError("trajectory must be straight, turns, or closed")
    ticks = c["duration_s"] * c["encoder_hz"]
    if not math.isclose(ticks, round(ticks), abs_tol=1e-8):
        raise ValueError("duration_s must be an integer number of encoder ticks")
    for key in ("heading_hz", "position_hz"):
        positive(c[key], key, allow_zero=True)
        if c[key]:
            ratio = c["encoder_hz"] / c[key]
            if ratio < 1 or not math.isclose(ratio, round(ratio), abs_tol=1e-8):
                raise ValueError(f"{key} must divide encoder_hz (or be zero to disable)")
    for key in ("initial_pose", "initial_estimate", "initial_std"):
        if len(c[key]) != 3 or not all(math.isfinite(v) for v in c[key]):
            raise ValueError(f"{key} must contain three finite values")
    if any(v < 0 for v in c["initial_std"]):
        raise ValueError("initial_std must be nonnegative")
    for group in ("sensors", "filter"):
        for key, value in c[group].items():
            if "std" in key:
                positive(value, f"{group}.{key}", allow_zero=(group == "sensors"))
    for key in ("encoder_scale_bias", "position_bias_m"):
        values = c["sensors"][key]
        if len(values) != 2 or not all(math.isfinite(v) for v in values):
            raise ValueError(f"sensors.{key} must contain two finite values")
    if not math.isfinite(c["sensors"]["heading_bias_rad"]):
        raise ValueError("heading_bias_rad must be finite")
    for kind in ("slip", "dropouts"):
        for interval in c[kind]:
            if not 0 <= interval["start_s"] < interval["end_s"] <= c["duration_s"]:
                raise ValueError(f"Invalid {kind} interval")
            for edge in ("start_s", "end_s"):
                tick = interval[edge] * c["encoder_hz"]
                if not math.isclose(tick, round(tick), abs_tol=1e-8):
                    raise ValueError(f"{kind} boundaries must align with encoder ticks")
            if kind == "slip":
                if set(interval) != {"start_s", "end_s", "left_fraction", "right_fraction"}:
                    raise ValueError("slip needs start_s, end_s, left_fraction, right_fraction")
                if not all(0 <= interval[k] <= 1 for k in ("left_fraction", "right_fraction")):
                    raise ValueError("Slip fractions must lie in [0, 1]")
            elif set(interval) != {"start_s", "end_s", "sensor"} or interval["sensor"] not in ("heading", "position"):
                raise ValueError("dropouts need start_s, end_s, and sensor heading or position")
    # Overlapping slip intervals would make traction ambiguous; reject them.
    intervals = sorted(c["slip"], key=lambda i: i["start_s"])
    if any(a["end_s"] > b["start_s"] for a, b in zip(intervals, intervals[1:])):
        raise ValueError("Slip intervals must not overlap")
    return c


def load_config(path=None):
    c = deepcopy(DEFAULTS)
    if path is not None:
        _merge(c, json.loads(Path(path).read_text(encoding="utf-8")))
    return validate(c)
