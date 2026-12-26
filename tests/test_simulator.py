from copy import deepcopy
import numpy as np
import pytest
from localization.config import load_config, validate
from localization.recording import save_measurements, load_measurements
from localization.simulator import simulate


def test_closed_truth_and_reproducibility():
    c = load_config()
    t, truth, packets = simulate(c, 7)
    t2, truth2, packets2 = simulate(c, 7)
    np.testing.assert_array_equal(truth, truth2)
    np.testing.assert_array_equal(t, t2)
    assert packets == packets2
    np.testing.assert_allclose(truth[-1], truth[0], atol=1e-10)
    assert sum(p.kind == 'heading' for p in packets) == 400
    assert sum(p.kind == 'position' for p in packets) == 40


def test_recording_round_trip_and_truth_separation(tmp_path):
    c = load_config()
    c['duration_s'] = 1
    _, _, packets = simulate(c, 1)
    path = tmp_path / 'sensors.jsonl'
    save_measurements(path, packets)
    assert load_measurements(path) == packets
    assert set(vars(packets[0])) == {'time_s', 'kind', 'value'}


def test_dropout_keeps_common_noise_identical():
    c = load_config()
    c['duration_s'] = 4
    _, truth, packets = simulate(c, 2)
    c['dropouts'] = [{'sensor': 'heading', 'start_s': 1, 'end_s': 3}]
    _, truth_d, dropped = simulate(c, 2)
    np.testing.assert_array_equal(truth, truth_d)
    assert dropped == [p for p in packets if not (p.kind == 'heading' and 1 <= p.time_s < 3)]


def test_slip_changes_truth_but_not_wheel_observations():
    c = load_config()
    c['duration_s'] = 2
    _, truth, packets = simulate(c, 0)
    c['slip'] = [{'start_s': 0, 'end_s': 2, 'left_fraction': .3, 'right_fraction': 0}]
    _, slipping, slip_packets = simulate(c, 0)
    assert not np.allclose(truth, slipping)
    assert [p for p in packets if p.kind == 'wheel'] == [p for p in slip_packets if p.kind == 'wheel']


@pytest.mark.parametrize('key,value', [('heading_hz', 7), ('wheel_base_m', 0), ('duration_s', .013), ('trajectory', 'unknown')])
def test_config_rejects_invalid_values(key, value):
    c = load_config()
    c[key] = value
    with pytest.raises(ValueError):
        validate(c)


def test_zero_sensor_rates_disable_absolute_packets():
    c = load_config()
    c.update(duration_s=1, heading_hz=0, position_hz=0)
    _, _, packets = simulate(c, 0)
    assert all(p.kind == 'wheel' for p in packets)


@pytest.mark.parametrize('text', [
    '', '{"time_s": 1, "kind": "heading", "value": [0]}',
    '{"time_s": 1, "kind": "wheel", "value": [0]}',
    '{"time_s": -1, "kind": "wheel", "value": [0,0]}',
    '{"time_s": 1, "kind": "wheel", "value": [0,0], "truth": [0,0,0]}',
])
def test_bad_recordings_are_rejected(tmp_path, text):
    path = tmp_path / 'bad.jsonl'
    path.write_text(text)
    with pytest.raises(ValueError):
        load_measurements(path)
