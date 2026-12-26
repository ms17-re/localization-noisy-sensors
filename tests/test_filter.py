import numpy as np
import pytest
from localization.config import load_config
from localization.ekf import EKF
from localization.metrics import rmse, score
from localization.recording import Measurement
from localization.replay import replay
from localization.simulator import simulate


def run(c, packets):
    return replay(packets, c['wheel_base_m'], c['initial_estimate'], c['initial_std'], c['filter'])


def test_heading_innovation_wraps_across_pi():
    c = load_config()
    f = EKF([0, 0, np.pi - .02], [1, 1, .2], .4, c['filter'])
    f.update('heading', [-np.pi + .02])
    assert abs(abs(f.mean[2]) - np.pi) < .03
    assert f.covariance[2, 2] < .2**2


def test_prediction_uncertainty_and_measurement_correction():
    c = load_config()
    f = EKF([0, 0, 0], [.1, .1, .1], .4, c['filter'])
    before = np.trace(f.covariance)
    f.predict([.1, .1], .1)
    assert np.trace(f.covariance) > before
    f.update('position', [1, 1])
    assert 0.1 < f.mean[0] < 1
    assert 0 < f.mean[1] < 1


def test_wheels_only_matches_odometry_and_covariance_stays_psd():
    c = load_config()
    c.update(duration_s=4, heading_hz=0, position_hz=0)
    _, _, packets = simulate(c, 10)
    result = run(c, packets)
    np.testing.assert_allclose(result.ekf, result.odometry, atol=1e-12)
    np.testing.assert_allclose(result.covariance, result.covariance.transpose(0, 2, 1), atol=1e-12)
    assert np.linalg.eigvalsh(result.covariance).min() >= -1e-12
    assert np.trace(result.covariance[-1]) > np.trace(result.covariance[0])


def test_nominal_filter_improves_over_biased_odometry_across_seeds():
    c = load_config()
    scores = []
    for seed in range(3):
        t, truth, packets = simulate(c, seed)
        result = run(c, packets)
        scores.append(score(result, t, truth))
        assert np.linalg.eigvalsh(result.covariance).min() >= -1e-12
    for metric in ('position_rmse_m', 'heading_rmse_rad'):
        assert np.mean([s['ekf'][metric] for s in scores]) < np.mean([s['odometry'][metric] for s in scores])


def test_noise_free_wheels_match_truth_without_updates():
    c = load_config()
    c.update(duration_s=4, heading_hz=0, position_hz=0)
    c['sensors'].update(encoder_std_m_sqrt_s=0, encoder_scale_bias=[0, 0])
    _, truth, packets = simulate(c, 0)
    result = run(c, packets)
    np.testing.assert_allclose(result.ekf, truth, atol=1e-11)


def test_error_metric_wraps_heading_and_is_euclidean():
    estimate = np.array([[3., 4., -np.pi + .1]])
    truth = np.array([[0., 0., np.pi - .1]])
    metrics = rmse(estimate, truth)
    assert metrics['position_rmse_m'] == 5
    assert metrics['heading_rmse_rad'] == pytest.approx(.2)


def test_replay_rejects_out_of_order_measurements():
    c = load_config()
    with pytest.raises(ValueError):
        run(c, [Measurement(.1, 'wheel', (0., 0.)), Measurement(.05, 'heading', (0.,))])


def test_wrong_absolute_sensor_is_not_silently_accepted():
    c = load_config()
    f = EKF([0, 0, 0], [.1] * 3, .4, c['filter'])
    with pytest.raises(ValueError):
        f.update('not_a_sensor', [0])
