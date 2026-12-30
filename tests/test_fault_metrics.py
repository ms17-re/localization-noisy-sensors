import numpy as np
import pytest
from fault_localization.evaluation import evaluate


def test_recovery_requires_full_two_seconds_not_just_sample_count():
    times = np.arange(0, 3.01, .5)
    truth = np.zeros((len(times), 3))
    estimate = np.zeros_like(truth)
    estimate[times < 1.5, 0] = 1
    covariance = np.tile(np.eye(3), (len(times), 1, 1))
    faults = [{'type': 'bias', 'sensor': 'heading', 'start_s': 0, 'end_s': 1}]
    status = [{'sensors': {'heading': {'status': 'healthy'}}}] * len(times)
    metric, nees = evaluate(times, truth, estimate, covariance, [], status, faults)
    assert metric['faults'][0]['pose_recovery_s'] is None


def test_false_alarm_uses_acquisition_labels_and_explicit_denominator():
    times = np.arange(0, 4.01, .5)
    truth = np.zeros((len(times), 3))
    covariance = np.tile(np.eye(3), (len(times), 1, 1))
    audit = [
        {'kind': 'heading', 'stamp': .5, 'arrival': .5, 'accepted': False, 'reason': 'nis_gate', 'processing_ms': 1},
        {'kind': 'heading', 'stamp': 1.5, 'arrival': 2.5, 'accepted': False, 'reason': 'nis_gate', 'processing_ms': 1},
        {'kind': 'heading', 'stamp': 2.5, 'arrival': 2.5, 'accepted': True, 'reason': 'accepted', 'processing_ms': 1},
    ]
    faults = [{'type': 'bias', 'sensor': 'heading', 'start_s': 1, 'end_s': 2}]
    status = [{'sensors': {'heading': {'status': 'healthy'}}}] * len(times)
    metric, _ = evaluate(times, truth, truth.copy(), covariance, audit, status, faults)
    assert metric['healthy_measurements'] == 2
    assert metric['false_alarm_rate'] == .5
    assert metric['rejection_rate'] == pytest.approx(2 / 3)
    assert metric['faults'][0]['detection_delay_s'] == 1.5
