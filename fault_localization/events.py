"""Estimator inputs contain observations, never truth or fault labels."""
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import numpy as np

PRIORITY = {"wheel": 0, "heading": 1, "position": 2}


@dataclass(frozen=True)
class Packet:
    uid: int
    stamp: float
    arrival: float
    kind: str
    value: tuple
    covariance: tuple
    dt: float = 0.0

    @property
    def key(self):
        return (round(self.stamp, 9), PRIORITY[self.kind], self.uid)

    def validate(self):
        n = {"wheel": 2, "heading": 1, "position": 2}.get(self.kind)
        if n is None or len(self.value) != n or len(self.covariance) != n * n:
            raise ValueError("Invalid packet dimensions")
        if not np.all(np.isfinite([self.stamp, self.arrival, self.dt, *self.value, *self.covariance])):
            raise ValueError("Nonfinite packet")
        if self.stamp < 0 or self.arrival < self.stamp - 1e-8 or (self.kind == "wheel" and self.dt <= 0):
            raise ValueError("Invalid acquisition/arrival time or wheel duration")
        R = np.array(self.covariance).reshape(n, n)
        if not np.allclose(R, R.T) or np.linalg.eigvalsh(R).min() <= 0:
            raise ValueError("Packet covariance must be symmetric positive definite")
        return self


def save_packets(path, packets):
    with Path(path).open("w", encoding="utf-8") as stream:
        for packet in packets:
            stream.write(json.dumps(asdict(packet), allow_nan=False) + "\n")


def load_packets(path):
    packets = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        row = json.loads(line)
        row["value"], row["covariance"] = tuple(row["value"]), tuple(row["covariance"])
        packets.append(Packet(**row).validate())
    if len({p.uid for p in packets}) != len(packets):
        raise ValueError("Duplicate packet IDs")
    if any(a.arrival > b.arrival for a, b in zip(packets, packets[1:])):
        raise ValueError("Recording must be in arrival order")
    return packets
