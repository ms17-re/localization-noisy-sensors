"""Offline evaluation only: this module is allowed to read truth and labels."""
import numpy as np
from localization.metrics import rmse, pose_errors


def _active(fault, kind, stamp):
    return fault["sensor"] == kind and fault["start_s"] <= stamp < fault["end_s"]


def evaluate(times, truth, poses, covariances, audit, statuses, faults):
    error = pose_errors(poses, truth)
    nees = np.array([e @ np.linalg.solve(P, e) for e, P in zip(error, covariances)])
    observations = [r for r in audit if r["kind"] != "wheel" and r["reason"] != "waiting_for_wheel"]
    healthy = [r for r in observations if not any(_active(f, r["kind"], r["stamp"]) for f in faults)]
    nis_rows = [r for r in observations if "nis" in r]
    latency = np.array([r['processing_ms'] for r in audit if r.get('processing_ms') is not None])
    result = {**rmse(poses, truth), "mean_nees": float(nees.mean()),
              "nees_fraction_below_95pct_upper": float(np.mean(nees <= 7.814728)),
              "mean_nis_per_dof": float(np.mean([r["nis"] / r["dof"] for r in nis_rows])) if nis_rows else None,
              "pre_gate_nis_fraction_below_99pct_upper": float(np.mean([
                  r["nis"] <= (6.634897 if r["dof"] == 1 else 9.210340) for r in nis_rows])) if nis_rows else None,
              "false_alarm_rate": sum(not r["accepted"] for r in healthy) / len(healthy) if healthy else None,
              "healthy_measurements": len(healthy),
              "rejection_rate": sum(not r["accepted"] for r in observations) / len(observations) if observations else None,
              "processing_ms_median": float(np.median(latency)) if len(latency) else None,
              "processing_ms_p95": float(np.percentile(latency, 95)) if len(latency) else None,
              "replay_events": int(sum(r.get("replayed_events", 0) for r in audit)), "faults": []}
    good_pose = (np.linalg.norm(error[:, :2], axis=1) < .5) & (np.abs(error[:, 2]) < np.deg2rad(10))
    dt = float(np.median(np.diff(times)))
    # Include both endpoints: N samples span (N-1)*dt seconds.
    hold = max(2, int(np.ceil(2 / dt)) + 1)
    for f in faults:
        kind, start, end = f["sensor"], f["start_s"], f["end_s"]
        alarms = [r["arrival"] for r in observations if not r["accepted"]
                  and start <= r["stamp"] < end and (kind == "wheel" or r["kind"] == kind)]
        if f["type"] in ("dropout", "delay", "reorder"):
            alarms += [float(t) for t, status in zip(times, statuses) if start <= t < end
                       and status['sensors'][kind]['status'] == 'dropout']
        detection = max(0., min(alarms) - start) if alarms else None
        post = [r for r in observations if r["kind"] == kind and r["stamp"] >= end]
        streak, returned = 0, None
        for row in post:
            streak = streak + 1 if row['accepted'] else 0
            if streak == 3:
                returned = max(0., row['arrival'] - end)
                break
        recovery = None
        for i in np.flatnonzero(times >= end):
            if i + hold <= len(times) and np.all(good_pose[i:i + hold]):
                recovery = float(times[i] - end)
                break
        result['faults'].append({"type": f["type"], "sensor": kind, "start_s": start, "end_s": end,
                                 "detection_delay_s": detection, "sensor_return_s": returned,
                                 "pose_recovery_s": recovery,
                                 "attribution": "system_disagreement_only" if kind == "wheel" else "sensor_stream"})
    return result, nees
