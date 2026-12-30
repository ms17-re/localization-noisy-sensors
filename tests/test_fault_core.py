from dataclasses import replace
import numpy as np
import pytest
from fault_localization.events import Packet, load_packets, save_packets
from fault_localization.filter import GuardedEKF
from fault_localization.injector import generate
from fault_localization.replay import Engine
from fault_localization.settings import load_policy, online_settings
from localization.config import load_config


def config():
    c = load_config()
    c.update(duration_s=3., encoder_hz=20, heading_hz=10, position_hz=2)
    c['sensors']['encoder_scale_bias'] = [0, 0]
    return c


def heading(uid, stamp, value):
    return Packet(uid, stamp, stamp, 'heading', (value,), (.0036,))


def test_chi_square_gating_and_wrapped_innovation():
    c = config()
    f = GuardedEKF(online_settings(c), load_policy())
    row = f.update_packet(heading(1, .1, 2.))
    assert not row['accepted'] and row['nis'] > 6.634897
    f.mean[2] = np.pi - .01
    row = f.update_packet(heading(2, .2, -np.pi + .01))
    assert row['accepted'] and row['nis'] < 1


def test_quarantine_then_recovery_without_fault_schedule():
    f = GuardedEKF(online_settings(config()), load_policy())
    for k in range(5):
        f.update_packet(heading(k, k / 10, 2.))
    assert f.sensors['heading']['mode'] == 'quarantined'
    for k in range(5, 8):
        row = f.update_packet(heading(k, k / 10, 0.))
    assert row['accepted'] and row['reason'] == 'recovered'


def test_consistent_but_far_measurements_get_explicit_degraded_reentry():
    p = load_policy()
    p['reacquire_after_s'] = 1
    f = GuardedEKF(online_settings(config()), p)
    for k in range(20):
        row = f.update_packet(heading(k, k / 10, 1.))
        if row['reason'] == 'degraded_reacquisition':
            assert row['accepted']
            break
    else:
        pytest.fail('Sensor permanently locked out')


def test_delayed_replay_equals_acquisition_order_and_does_not_change_old_outputs():
    c = config()
    _, _, packets = generate(c, [], 4)
    ordered = Engine(online_settings(c), load_policy())
    delayed = Engine(online_settings(c), load_policy())
    for packet in packets:
        ordered.receive(packet)
    held = []
    for packet in packets:
        held.append(replace(packet, arrival=packet.arrival + (.4 if packet.kind == 'position' else 0)))
    first_output = None
    replay_count = 0
    for packet in sorted(held, key=lambda p: (p.arrival, p.key)):
        row = delayed.receive(packet)
        replay_count += row['replayed_events']
        if first_output is None:
            first_output = delayed.filter.mean.copy()
    assert replay_count > 0
    np.testing.assert_allclose(ordered.filter.mean, delayed.filter.mean, atol=1e-12)
    np.testing.assert_allclose(ordered.filter.covariance, delayed.filter.covariance, atol=1e-12)
    assert not np.array_equal(first_output, delayed.filter.mean)


def test_original_engine_equals_existing_filter_for_ordered_recording():
    from localization.ekf import EKF
    c = config()
    _, _, packets = generate(c, [], 3)
    e = Engine(online_settings(c), load_policy(), guarded=False)
    f = EKF(c['initial_estimate'], c['initial_std'], c['wheel_base_m'], c['filter'])
    for p in packets:
        e.receive(p)
        if p.kind == 'wheel':
            f.predict(p.value, p.dt)
        else:
            f.update(p.kind, p.value)
    np.testing.assert_array_equal(e.filter.mean, f.mean)
    np.testing.assert_array_equal(e.filter.covariance, f.covariance)


def test_stale_duplicate_and_external_clock_reset():
    c = config()
    p = load_policy()
    p['history_s'] = .5
    e = Engine(online_settings(c), p)
    _, _, packets = generate(c, [], 1)
    for packet in packets:
        e.clock(packet.arrival)
        e.receive(packet)
    assert e.receive(replace(packets[0], arrival=3.1))['reason'] == 'too_old'
    assert e.receive(packets[-1])['reason'] == 'duplicate'
    assert e.epoch == 0
    e.clock(.1)
    assert e.epoch == 1 and not e.events
    np.testing.assert_allclose(e.filter.mean, c['initial_estimate'])


def test_uncertainty_grows_without_observations_and_remains_psd():
    c = config()
    c.update(heading_hz=0, position_hz=0)
    e = Engine(online_settings(c), load_policy())
    before = np.trace(e.filter.covariance)
    _, _, packets = generate(c, [], 3)
    for packet in packets:
        e.receive(packet)
        assert np.linalg.eigvalsh(e.filter.covariance).min() >= -1e-12
    assert np.trace(e.filter.covariance) > before
    assert e.diagnostics(5)['sensors']['wheel']['status'] == 'dropout'


def test_fault_injection_keeps_truth_out_of_packets_and_common_noise(tmp_path):
    c = config()
    t, truth, normal = generate(c, [], 3)
    fault = [{'type': 'dropout', 'sensor': 'heading', 'start_s': 1, 'end_s': 2}]
    _, other_truth, dropped = generate(c, fault, 3)
    np.testing.assert_array_equal(truth, other_truth)
    assert dropped == [p for p in normal if not (p.kind == 'heading' and 1 <= p.stamp < 2)]
    path = tmp_path / 'packets.jsonl'
    save_packets(path, dropped)
    assert load_packets(path) == dropped
    assert set(vars(dropped[0])) == {'uid', 'stamp', 'arrival', 'kind', 'value', 'covariance', 'dt'}


def test_isolated_and_sustained_outliers_drift_slip_and_reorder():
    c = config()
    faults = [
        {'type': 'outlier', 'sensor': 'position', 'start_s': 1, 'end_s': 1.01, 'offset': [5, -5]},
        {'type': 'drift', 'sensor': 'heading', 'start_s': 1, 'end_s': 2, 'offset': [.2]},
        {'type': 'slip', 'sensor': 'wheel', 'start_s': 1, 'end_s': 2, 'left_fraction': .3},
        {'type': 'reorder', 'sensor': 'heading', 'start_s': 1, 'end_s': 2, 'delay_s': .3, 'every_n': 2},
    ]
    _, nominal, packets = generate(c, [], 0)
    _, slipping, faulty = generate(c, faults, 0)
    assert not np.allclose(nominal, slipping)
    assert any(p.arrival > p.stamp for p in faulty)
    normal = {p.uid: p for p in packets}
    assert any(np.linalg.norm(np.array(p.value) - normal[p.uid].value) > 4 for p in faulty if p.kind == 'position')


def test_history_is_bounded_and_absolute_before_wheel_is_buffered():
    e = Engine(online_settings(config()), load_policy())
    row = e.receive(heading(10, .1, 0))
    assert row['status'] == 'buffered'
    release = e.receive(Packet(11, .1, .1, 'wheel', (.01, .01), (.0001, 0, 0, .0001), .1))
    assert not e.pending and e.decisions[10]['accepted']
    assert release['released_decisions'][0]['uid'] == 10
    assert release['released_decisions'][0]['accepted']
    e.policy['max_history_events'] = 10
    for k in range(12, 100):
        e.receive(Packet(k, k / 10, k / 10, 'wheel', (.01, .01), (.0001, 0, 0, .0001), .1))
    assert len(e.events) <= 10 and len(e.snapshots) <= 10


def test_invalid_covariance_is_rejected_without_state_damage():
    e = Engine(online_settings(config()), load_policy())
    before = e.filter.mean.copy()
    row = e.receive(Packet(1, .1, .1, 'heading', (float('nan'),), (.1,)))
    assert row['reason'] == 'invalid_packet'
    np.testing.assert_array_equal(before, e.filter.mean)


def test_future_timestamp_does_not_reset_clock_or_move_estimate():
    e = Engine(online_settings(config()), load_policy())
    e.clock(.1)
    row = e.receive(heading(1, 1., 0.), now=.1)
    assert row['reason'] == 'future_stamp' and e.epoch == 0
    assert not e.events


def test_duplicate_ros_acquisition_stamp_with_new_callback_id_is_not_fused_twice():
    e = Engine(online_settings(config()), load_policy())
    p = Packet(1, .1, .1, 'wheel', (.01, .01), (.0001, 0, 0, .0001), .1)
    assert e.receive(p)['accepted']
    before = e.filter.mean.copy()
    assert e.receive(replace(p, uid=2))['reason'] == 'duplicate'
    np.testing.assert_array_equal(e.filter.mean, before)


def test_persistent_monitor_can_alarm_without_an_individual_nis_outlier():
    f = GuardedEKF(online_settings(config()), load_policy())
    rows = []
    for k in range(20):
        # Hold the prediction fixed to isolate a persistent innovation sequence.
        f.mean[2] = 0.
        rows.append(f.update_packet(heading(k, k / 10, .15)))
    assert all(r['nis'] < r['nis_limit'] for r in rows)
    assert rows[-1]['bias_z'] > load_policy()['bias_z_limit']
    assert f.sensors['heading']['mode'] == 'quarantined'
