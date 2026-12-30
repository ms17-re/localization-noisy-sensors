"""Bounded acquisition-time replay, with arrival-time causal output and audits."""
from bisect import bisect_right
from copy import deepcopy
import time
import numpy as np
from localization.ekf import EKF
from localization.motion import wrap_angle
from .filter import GuardedEKF


class Engine:
    def __init__(self, settings, policy, guarded=True):
        self.settings, self.policy, self.guarded = deepcopy(settings), dict(policy), guarded
        self.epoch = 0
        self.last_clock = None
        self.reset()

    def reset(self):
        s = self.settings
        self.filter = (GuardedEKF(s, self.policy) if self.guarded else
                       EKF(s["initial_estimate"], s["initial_std"], s["wheel_base"], s["noise"]))
        self.anchor = deepcopy(self.filter)
        self.anchor_key = (-1., -1, -1)
        self.events, self.snapshots = [], []
        self.pending = []
        self.decisions, self.seen, self.seen_stamps = {}, {}, {}
        self.state_stamp = 0.0
        self.latest_wheel = 0.0
        self.last_received = {}
        self.audit = []

    def clock(self, now):
        """Only an external clock jump resets the epoch; old packets do not."""
        if not np.isfinite(now) or now < 0:
            raise ValueError("Clock must be finite and nonnegative")
        if self.last_clock is not None and now < self.last_clock - 1e-8:
            self.epoch += 1
            self.reset()
        self.last_clock = now

    def _apply(self, packet):
        if packet.kind == "wheel":
            if self.guarded:
                self.filter.predict_packet(packet)
            else:
                self.filter.predict(packet.value, packet.dt)
            return {"accepted": True, "reason": "prediction", "status": "active"}
        if self.guarded:
            return self.filter.update_packet(packet)
        H = (np.array([[0., 0., 1.]]) if packet.kind == "heading" else
             np.array([[1., 0., 0.], [0., 1., 0.]]))
        innovation = np.array(packet.value) - H @ self.filter.mean
        if packet.kind == "heading":
            innovation[0] = wrap_angle(innovation[0])
        R = np.array(packet.covariance).reshape(H.shape[0], H.shape[0])
        S = H @ self.filter.covariance @ H.T + R
        nis = float(innovation @ np.linalg.solve(S, innovation))
        self.filter.update(packet.kind, packet.value)
        return {"accepted": True, "reason": "original_update", "status": "unmonitored",
                "nis": nis, "dof": H.shape[0]}

    def _insert(self, packet):
        keys = [p.key for p in self.events]
        index = bisect_right(keys, packet.key)
        replayed = len(self.events) - index
        self.events.insert(index, packet)
        if replayed:
            self.filter = deepcopy(self.anchor if index == 0 else self.snapshots[index - 1])
            self.snapshots = self.snapshots[:index]
        for p in self.events[index:]:
            self.decisions[p.uid] = self._apply(p)
            self.snapshots.append(deepcopy(self.filter))
        self.state_stamp = max(self.state_stamp, packet.stamp)
        self.latest_wheel = max(self.latest_wheel, packet.stamp if packet.kind == "wheel" else 0)
        self._prune()
        return replayed

    def _prune(self):
        cutoff = self.state_stamp - self.policy["history_s"]
        count = 0
        while count < len(self.events) and self.events[count].stamp < cutoff - 1e-9:
            count += 1
        count = max(count, len(self.events) - int(self.policy["max_history_events"]))
        if count > 0:
            self.anchor = self.snapshots[count - 1]
            self.anchor_key = self.events[count - 1].key
            for packet in self.events[:count]:
                self.decisions.pop(packet.uid, None)
                self.seen.pop(packet.uid, None)
                self.seen_stamps.pop((packet.kind, round(packet.stamp, 9)), None)
            self.events, self.snapshots = self.events[count:], self.snapshots[count:]

    def receive(self, packet, now=None):
        started = time.perf_counter_ns()
        now = packet.arrival if now is None else now
        row = {"uid": packet.uid, "kind": packet.kind, "stamp": packet.stamp,
               "arrival": now, "age_s": now - packet.stamp, "epoch": self.epoch,
               "accepted": False, "reason": "invalid", "status": "invalid", "replayed_events": 0}
        try:
            packet.validate()
        except (ValueError, TypeError):
            row["reason"] = "invalid_packet"
        else:
            if packet.uid in self.seen or (packet.kind, round(packet.stamp, 9)) in self.seen_stamps:
                row["reason"] = "duplicate"
            elif packet.stamp > now + self.policy["future_tolerance_s"]:
                row["reason"] = "future_stamp"
            elif packet.key <= self.anchor_key or packet.stamp < self.state_stamp - self.policy["history_s"] - 1e-9:
                row["reason"], row["status"] = "too_old", "stale"
            elif not self.guarded and packet.stamp < self.state_stamp - 1e-9:
                # Legacy EKF requires ordered inputs: explicitly drop late data.
                # Do not silently give A the robust algorithm's history replay.
                row["reason"], row["status"] = "late_unsupported", "stale"
            else:
                self.seen[packet.uid] = packet.stamp
                self.seen_stamps[(packet.kind, round(packet.stamp, 9))] = packet.uid
                self.last_received[packet.kind] = max(packet.stamp, self.last_received.get(packet.kind, 0.))
                if packet.kind != "wheel" and packet.stamp > self.latest_wheel + 1e-8:
                    self.pending.append(packet)
                    row["reason"], row["status"] = "waiting_for_wheel", "buffered"
                else:
                    # Absolute sample stamps must coincide with encoder ticks.
                    has_tick = (packet.kind == "wheel" or any(
                        p.kind == "wheel" and abs(p.stamp - packet.stamp) < 1e-8 for p in self.events))
                    if not has_tick:
                        row["reason"] = "unaligned_stamp"
                    else:
                        row["replayed_events"] = self._insert(packet)
                        row.update(self.decisions.get(packet.uid, {"reason": "history_evicted"}))
                    if packet.kind == "wheel":
                        ready = [p for p in self.pending if p.stamp <= self.latest_wheel + 1e-8]
                        self.pending = [p for p in self.pending if p.stamp > self.latest_wheel + 1e-8]
                        for p in sorted(ready, key=lambda p: p.key):
                            decision = {"accepted": False, "reason": "too_old", "status": "stale"}
                            if p.stamp >= self.state_stamp - self.policy["history_s"] and p.key > self.anchor_key:
                                if any(q.kind == "wheel" and abs(q.stamp - p.stamp) < 1e-8 for q in self.events):
                                    row["replayed_events"] += self._insert(p)
                                    decision = self.decisions.get(p.uid, decision)
                                else:
                                    decision = {"accepted": False, "reason": "unaligned_stamp", "status": "invalid"}
                            resolved = {"uid": p.uid, "kind": p.kind, "stamp": p.stamp, "arrival": now,
                                        "age_s": now - p.stamp, "epoch": self.epoch,
                                        "replayed_events": 0, "processing_ms": None, **decision}
                            row.setdefault('released_decisions', []).append(resolved)
                excess = max(0, len(self.pending) - int(self.policy["max_history_events"]))
                for old in self.pending[:excess]:
                    self.seen.pop(old.uid, None)
                    self.seen_stamps.pop((old.kind, round(old.stamp, 9)), None)
                self.pending = self.pending[excess:]
        row["processing_ms"] = (time.perf_counter_ns() - started) / 1e6
        self.audit.append(row)
        self.audit.extend(row.get('released_decisions', []))
        return row

    def diagnostics(self, now):
        statuses = {}
        for kind in ("wheel", "heading", "position"):
            stamp = self.last_received.get(kind)
            age = None if stamp is None else max(0., now - stamp)
            timeout = self.policy.get(f"{kind}_timeout_s", 0.5)
            mode = self.filter.sensors[kind]["mode"] if self.guarded and kind != "wheel" else "active"
            if stamp is None:
                mode = "unseen"
            elif age > timeout:
                mode = "dropout"
            statuses[kind] = {"status": mode, "age_s": age}
        return {"epoch": self.epoch, "state_stamp": self.state_stamp,
                "state_age_s": max(0., now - self.state_stamp), "sensors": statuses,
                "uncertainty_std": np.sqrt(np.diag(self.filter.covariance)).tolist(),
                "history_events": len(self.events), "pending": len(self.pending)}
