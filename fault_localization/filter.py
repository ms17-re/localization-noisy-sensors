"""NIS gating and persistent-innovation monitoring; no truth/fault imports."""
from collections import deque
import numpy as np
from localization.ekf import EKF
from localization.motion import motion, wrap_angle


class GuardedEKF(EKF):
    def __init__(self, settings, policy):
        super().__init__(settings["initial_estimate"], settings["initial_std"],
                         settings["wheel_base"], settings["noise"])
        self.policy = dict(policy)
        self.sensors = {}
        for kind in ("heading", "position"):
            self.sensors[kind] = {"mode": "healthy", "rejected": 0, "good": 0,
                                  "since": None, "last_stamp": None,
                                  "window": deque(maxlen=int(policy["bias_window"])),
                                  "probes": deque(maxlen=int(policy["recovery_samples"]))}

    def predict_packet(self, packet):
        self.mean, F, G = motion(self.mean, packet.value, self.wheel_base)
        M = np.array(packet.covariance).reshape(2, 2)
        extra = np.diag([self.policy["position_process_std"] ** 2] * 2
                        + [self.policy["heading_process_std"] ** 2]) * packet.dt
        self.covariance = F @ self.covariance @ F.T + G @ M @ G.T + extra
        self._stabilize()

    def _stabilize(self):
        self.covariance = (self.covariance + self.covariance.T) / 2
        if not np.all(np.isfinite(self.mean)) or not np.all(np.isfinite(self.covariance)):
            raise FloatingPointError("Nonfinite filter state")
        smallest = np.linalg.eigvalsh(self.covariance).min()
        if smallest < -1e-8:
            raise FloatingPointError("Covariance lost positive semidefiniteness")
        if smallest < 1e-12:
            self.covariance += np.eye(3) * (1e-12 - smallest)

    def update_packet(self, packet):
        heading = packet.kind == "heading"
        H = np.array([[0., 0., 1.]]) if heading else np.array([[1., 0., 0.], [0., 1., 0.]])
        n = H.shape[0]
        R = np.array(packet.covariance).reshape(n, n)
        innovation = np.array(packet.value) - H @ self.mean
        if heading:
            innovation[0] = wrap_angle(innovation[0])
        S = H @ self.covariance @ H.T + R
        nis = float(innovation @ np.linalg.solve(S, innovation))
        whitened = np.linalg.solve(np.linalg.cholesky(S), innovation)
        track = self.sensors[packet.kind]
        track["last_stamp"] = packet.stamp
        track["window"].append(whitened.copy())
        track["probes"].append(innovation.copy())
        window = np.array(track["window"])
        # A heuristic signed-innovation mean monitor, NOT a chi-square bias proof:
        # innovations become correlated with gating, model mismatch and replay.
        bias_z = float(np.max(np.abs(window.mean(axis=0))) * np.sqrt(len(window)))
        persistent = len(window) == self.policy["bias_window"] and bias_z > self.policy["bias_z_limit"]
        limit = self.policy[f"{packet.kind}_nis_limit"]
        accepted = nis <= limit
        reason = "accepted" if accepted else "nis_gate"
        if persistent and track["mode"] == "healthy":
            accepted, reason = False, "persistent_innovation"
        if accepted:
            track["good"] += 1
            track["rejected"] = 0
        else:
            track["good"] = 0
            track["rejected"] += 1
        if (persistent or track["rejected"] >= self.policy["reject_streak"]) and track["mode"] == "healthy":
            track["mode"], track["since"] = "quarantined", packet.stamp
            track["good"] = 0
        if track["mode"] == "quarantined":
            if accepted and track["good"] >= self.policy["recovery_samples"]:
                track["mode"], reason = "healthy", "recovered"
                track["window"].clear()
                track["since"] = None
            else:
                accepted = False
                reason = "quarantined"
                probes = np.array(track["probes"])
                stable = (len(probes) == self.policy["recovery_samples"]
                          and np.max(np.std(probes, axis=0) / np.sqrt(np.diag(R)))
                          < self.policy["reacquire_stability"])
                if packet.stamp - track["since"] >= self.policy["reacquire_after_s"] and stable:
                    # Bounded, explicitly degraded re-entry. Consistent bad data
                    # can fool this policy: record that limitation, never hide it.
                    observed = [2] if heading else [0, 1]
                    for j, axis in enumerate(observed):
                        self.covariance[axis, axis] += innovation[j] ** 2
                    R *= self.policy["reacquire_R_scale"]
                    accepted, reason = True, "degraded_reacquisition"
                    track["mode"], track["since"] = "healthy", None
                    track["window"].clear()
                    track["good"], track["rejected"] = 0, 0
        if accepted:
            S = H @ self.covariance @ H.T + R
            K = np.linalg.solve(S, H @ self.covariance).T
            self.mean += K @ innovation
            self.mean[2] = wrap_angle(self.mean[2])
            A = np.eye(3) - K @ H
            self.covariance = A @ self.covariance @ A.T + K @ R @ K.T
            self._stabilize()
        return {"nis": nis, "dof": n, "nis_limit": limit, "bias_z": bias_z,
                "accepted": bool(accepted), "reason": reason, "status": track["mode"]}
