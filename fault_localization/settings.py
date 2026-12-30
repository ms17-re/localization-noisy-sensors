"""Frozen online policy, separate from simulator and evaluation fault schedules."""
from copy import deepcopy
import json
import math
from pathlib import Path
from localization.config import load_config, _merge

POLICY = {
    # Chi-square 99% upper quantiles, one and two measurement dimensions.
    "heading_nis_limit": 6.634897, "position_nis_limit": 9.210340,
    "reject_streak": 3, "recovery_samples": 3,
    "bias_window": 20, "bias_z_limit": 2.5,
    "reacquire_after_s": 8.0, "reacquire_stability": 1.5,
    "reacquire_R_scale": 25.0,
    "position_process_std": 0.06, "heading_process_std": 0.045,
    "history_s": 2.0, "max_history_events": 2000,
    "heading_timeout_s": 0.5, "position_timeout_s": 2.5,
    "future_tolerance_s": 0.02,
}


def online_settings(config):
    """Allowlist: exclude the complete fault schedule and true initial pose."""
    return {"wheel_base": config["wheel_base_m"],
            "initial_estimate": list(config["initial_estimate"]),
            "initial_std": list(config["initial_std"]), "noise": dict(config["filter"])}


def load_experiment(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    allowed = {"name", "split", "seeds", "simulation", "faults"}
    if set(data) - allowed:
        raise ValueError("Unknown experiment keys")
    if data["split"] not in ("tuning", "held_out") or not data["seeds"]:
        raise ValueError("Experiment needs split and seeds")
    c = load_config()
    _merge(c, {"duration_s": 20.0, "encoder_hz": 20, "heading_hz": 10, "position_hz": 2,
               "sensors": {"encoder_scale_bias": [0.0, 0.0]}})
    _merge(c, data.get("simulation", {}))
    from localization.config import validate
    validate(c)
    for f in data.get("faults", []):
        if f["type"] not in ("bias", "drift", "slip", "outlier", "dropout", "delay", "reorder"):
            raise ValueError("Unknown fault type")
        if f["sensor"] not in ("wheel", "heading", "position"):
            raise ValueError("Unknown fault sensor")
        if not 0 <= f["start_s"] < f["end_s"] <= c["duration_s"]:
            raise ValueError("Fault outside simulation duration")
        if f["type"] == "slip" and f["sensor"] != "wheel":
            raise ValueError("Slip applies to wheels")
        if f["type"] in ("delay", "reorder") and f["delay_s"] < 0:
            raise ValueError("Delay must be nonnegative")
        if f["type"] in ("bias", "drift", "outlier"):
            n = 1 if f["sensor"] == "heading" else 2
            if len(f["offset"]) != n or not all(math.isfinite(v) for v in f["offset"]):
                raise ValueError("Fault offset has wrong dimensions")
    return data, c


def load_policy(path=None):
    result = deepcopy(POLICY)
    if path:
        _merge(result, json.loads(Path(path).read_text(encoding="utf-8")))
    if any(not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0
           for v in result.values()):
        raise ValueError("Policy values must be finite and positive")
    for key in ("reject_streak", "recovery_samples", "bias_window", "max_history_events"):
        if int(result[key]) != result[key]:
            raise ValueError(f"{key} must be an integer")
    return result
