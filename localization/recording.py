"""The estimator's entire input contract: timestamped sensor values only."""

from dataclasses import dataclass
import json
from pathlib import Path
import numpy as np


@dataclass(frozen=True)
class Measurement:
    time_s: float
    kind: str
    value: tuple[float, ...]


def save_measurements(path, measurements):
    with Path(path).open("w", encoding="utf-8") as stream:
        for m in measurements:
            stream.write(json.dumps({"time_s": m.time_s, "kind": m.kind, "value": list(m.value)}) + "\n")


def load_measurements(path):
    """Reject missing, unsorted, nonfinite, or malformed packets on replay."""
    measurements = []
    previous_time = 0.0
    wheel_time = 0.0
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        row = json.loads(line)
        if set(row) != {"time_s", "kind", "value"}:
            raise ValueError("A sensor packet must contain only time_s, kind, value")
        m = Measurement(float(row["time_s"]), row["kind"], tuple(row["value"]))
        sizes = {"wheel": 2, "heading": 1, "position": 2}
        if m.kind not in sizes or len(m.value) != sizes[m.kind]:
            raise ValueError("Unknown sensor or wrong measurement dimension")
        if not np.isfinite(m.time_s) or not np.all(np.isfinite(m.value)) or m.time_s < previous_time:
            raise ValueError("Measurements must be finite and time ordered")
        if m.kind == "wheel":
            if m.time_s <= wheel_time:
                raise ValueError("Wheel timestamps must strictly increase")
            wheel_time = m.time_s
        elif not np.isclose(m.time_s, wheel_time, rtol=0, atol=1e-9):
            raise ValueError("Absolute sensors must follow a wheel packet at their timestamp")
        previous_time = m.time_s
        measurements.append(m)
    if not measurements or not any(m.kind == "wheel" for m in measurements):
        raise ValueError("Recording contains no wheel packets")
    return measurements
