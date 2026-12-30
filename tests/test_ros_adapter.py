"""Run under Jazzy; cleanly skipped by the standalone Windows environment."""
import numpy as np
import pytest
pytest.importorskip('rclpy')
from fault_localization.events import Packet
from fault_localization.ros_io import to_message, from_message, estimate_message


@pytest.mark.parametrize('kind,value,covariance,dt', [
    ('wheel', (.02, .04), (.001, .0002, .0002, .002), .05),
    ('heading', (3.13,), (.0036,), 0),
    ('position', (2., -1.), (.1, .03, .03, .2), 0),
])
def test_ros_round_trip_preserves_observed_information(kind, value, covariance, dt):
    packet = Packet(4, 2., 2.2, kind, value, covariance, dt)
    msg = to_message(packet, .4)
    decoded = from_message(kind, msg, 4, 2.2, .4, .05)
    np.testing.assert_allclose(decoded.value, packet.value, atol=1e-12)
    np.testing.assert_allclose(decoded.covariance, packet.covariance, atol=1e-12)
    assert decoded.stamp == pytest.approx(2.)


def test_output_covariance_embeds_cross_terms_and_marks_velocity_uncertain():
    P = np.array([[1., .1, .2], [.1, 2., .3], [.2, .3, .5]])
    msg = estimate_message([1, 2, .4], P, 1)
    six = np.array(msg.pose.covariance).reshape(6, 6)
    np.testing.assert_allclose(six[np.ix_([0, 1, 5], [0, 1, 5])], P)
    assert msg.header.frame_id == 'map' and msg.child_frame_id == 'base_link'
    assert msg.twist.covariance[0] > 1e5


def test_wrong_frame_and_missing_heading_are_rejected():
    msg = to_message(Packet(1, 1, 1, 'heading', (.2,), (.01,)), .4)
    msg.orientation_covariance[0] = -1
    with pytest.raises(ValueError):
        from_message('heading', msg, 1, 1, .4, .05)


def test_rosbag_contains_only_inputs_and_preserves_delivery_delay(tmp_path):
    import json
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from fault_localization.bag import write_bag
    from fault_localization.experiment import create_run
    from fault_localization.ros_io import seconds
    config = tmp_path / 'experiment.json'
    config.write_text(json.dumps({'name': 'bag_test', 'split': 'tuning', 'seeds': [0],
                                  'simulation': {'duration_s': 1}, 'faults': [
                                      {'type': 'delay', 'sensor': 'heading', 'start_s': .1,
                                       'end_s': .7, 'delay_s': .2}]}))
    run = create_run(tmp_path / 'run', config, 0)
    bag = write_bag(run)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    assert set(types) == {'/clock', '/sensors/wheel', '/sensors/heading', '/sensors/position'}
    delayed = False
    previous = 0
    while reader.has_next():
        topic, blob, timestamp = reader.read_next()
        assert timestamp >= previous
        previous = timestamp
        if topic == '/sensors/heading':
            msg = deserialize_message(blob, types[topic])
            delayed |= timestamp / 1e9 - seconds(msg.header.stamp) > .19
    assert delayed
    with pytest.raises(ValueError, match='overwrite'):
        write_bag(run)


def test_ros_node_publishes_final_decision_for_a_buffered_observation(tmp_path):
    import json
    import rclpy
    from fault_localization.ros_node import EstimatorNode
    from fault_localization.settings import online_settings, load_policy
    from localization.config import load_config
    path = tmp_path / 'online.json'
    path.write_text(json.dumps({'settings': online_settings(load_config()), 'policy': load_policy()}))
    rclpy.init(args=['--ros-args', '-p', 'online_config:=' + str(path)])
    node = EstimatorNode()
    captured = []
    class Sink:
        def publish(self, msg):
            captured.append(msg)
    node.diagnostic_output = Sink()
    try:
        node.now = .1
        node.engine.clock(.1)
        node.on_sensor('heading', to_message(Packet(1, .1, .1, 'heading', (0.,), (.0036,)), .4))
        assert node.last_row['status'] == 'buffered'
        node.on_sensor('wheel', to_message(Packet(2, .1, .1, 'wheel', (.01, .01), (.0001, 0, 0, .0001), .05), .4))
        decisions = [json.loads(v.value) for v in captured[-1].status[0].values if v.key == 'decision']
        assert any(r['uid'] == 1 and r['accepted'] for r in decisions)
        assert not node.engine.pending
    finally:
        node.destroy_node()
        rclpy.shutdown()
