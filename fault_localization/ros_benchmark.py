"""Replay input-only rosbag2 to A/B/C and collect causal ROS outputs on one host.

No truth is published. A collector uses truth only after ROS processes stop.
robot_localization's internal NIS/rejections are not exposed by its public API;
those unavailable diagnostic metrics are null, never inferred from true error.
"""
import argparse
from bisect import bisect_right
import itertools
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from ament_index_python.packages import get_package_share_directory
from .bag import write_bag
from .evaluation import evaluate
from .experiment import write_json, summarize
from .ros_io import TOPICS, CLASSES, TIME_OFFSET, stamp, seconds, yaw


class Collector(Node):
    def __init__(self):
        super().__init__('localization_experiment_collector', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.now = 0.
        self.samples = {name: [] for name in ('original', 'guarded', 'robot_localization')}
        self.audit = {'original': {}, 'guarded': {}}
        self.health = {'original': [], 'guarded': []}
        self.sent = {}
        self.latencies = {name: [] for name in self.samples}
        self.subs = []
        self.publishers_ = {k: self.create_publisher(CLASSES[k], TOPICS[k], 1000) for k in TOPICS}
        self.clock_pub = self.create_publisher(Clock, '/clock', 1000)
        for name in self.samples:
            self.subs.append(self.create_subscription(Odometry, '/estimates/' + name,
                             lambda msg, n=name: self.on_pose(n, msg), 1000))
        for name in self.audit:
            self.subs.append(self.create_subscription(DiagnosticArray, '/diagnostics/' + name,
                             lambda msg, n=name: self.on_diagnostic(n, msg), 1000))

    def on_pose(self, name, msg):
        source_stamp = seconds(msg.header.stamp) - TIME_OFFSET
        # Timestamp available at receipt: never backfill a delayed correction
        # into a previously published trajectory sample.
        received = max(self.now, source_stamp)
        pose = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, yaw(msg.pose.pose.orientation)])
        P = np.array(msg.pose.covariance).reshape(6, 6)[np.ix_([0, 1, 5], [0, 1, 5])]
        self.samples[name].append((received, pose, P))
        sent = self.sent.get(round(source_stamp, 6))
        if sent is not None:
            self.latencies[name].append((time.perf_counter_ns() - sent) / 1e6)

    def on_diagnostic(self, name, msg):
        if not msg.status:
            return
        for value in msg.status[0].values:
            if value.key == 'decision':
                row = json.loads(value.value)
                if 'uid' in row:
                    self.audit[name][(row['epoch'], row['uid'])] = row
            elif value.key == 'health':
                self.health[name].append((self.now, json.loads(value.value)))

    def spin_for(self, seconds_):
        deadline = time.perf_counter() + seconds_
        while time.perf_counter() < deadline:
            rclpy.spin_once(self, timeout_sec=min(.001, max(0., deadline - time.perf_counter())))


def resolved_baseline(run, online):
    share = Path(get_package_share_directory('fault_localization_ros'))
    parameters = yaml.safe_load((share / 'config/robot_localization.yaml').read_text())
    c = parameters['robot_localization_baseline']['ros__parameters']
    s = online['settings']
    initial = np.eye(15) * .1
    for axis, value in zip([0, 1, 5], s['initial_std']):
        initial[axis, axis] = float(value) ** 2
    Q = np.diag([.0036, .0036, .001, .001, .001, .002025,
                 .05, .01, .001, .001, .001, .03, .01, .01, .01])
    c['initial_estimate_covariance'] = initial.ravel().tolist()
    c['process_noise_covariance'] = Q.ravel().tolist()
    state = [0.] * 15
    for axis, value in zip([0, 1, 5], s['initial_estimate']):
        state[axis] = float(value)
    c['initial_state'] = state
    c['imu0_pose_rejection_threshold'] = float(np.sqrt(online['policy']['heading_nis_limit']))
    c['pose0_rejection_threshold'] = float(np.sqrt(online['policy']['position_nis_limit']))
    path = run / 'robot_localization_resolved.yaml'
    path.write_text(yaml.safe_dump(parameters), encoding='utf-8')
    return path


def run_ros(run, rate=2., force=False):
    run = Path(run).resolve()
    if (run / 'ros_run.json').exists() and not force:
        print(f'Skipping completed ROS replay: {run}', flush=True)
        return
    if not (run / 'input_bag').exists():
        write_bag(run)
    online = json.loads((run / 'online.json').read_text())
    experiment = json.loads((run / 'experiment.json').read_text())
    dt = 1 / experiment['resolved_simulation']['encoder_hz']
    if not np.isclose(dt, .05):
        raise ValueError('Configured C output frequency is 20 Hz; this comparison requires encoder_hz=20')
    baseline = resolved_baseline(run, online)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run / 'input_bag'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types()}
    records = []
    while reader.has_next():
        topic, blob, ns = reader.read_next()
        records.append((ns, topic, deserialize_message(blob, types[topic])))
    log = (run / 'ros_process.log').open('w')
    command = ['ros2', 'launch', 'fault_localization_ros', 'comparison.launch.py',
               'online_config:=' + str(run / 'online.json'), 'wheel_dt:=' + str(dt),
               'baseline_config:=' + str(baseline)]
    child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    node = Collector()
    try:
        started = time.perf_counter()
        while min(p.get_subscription_count() for p in node.publishers_.values()) < 3:
            # robot_localization waits for nonzero simulated time before creating
            # all sensor subscriptions. Publish clock during discovery too.
            node.clock_pub.publish(Clock(clock=stamp(TIME_OFFSET)))
            node.spin_for(.1)
            if child.poll() is not None or time.perf_counter() - started > 20:
                raise RuntimeError(f'Estimators did not subscribe; see {run / "ros_process.log"}')
        node.clock_pub.publish(Clock(clock=stamp(TIME_OFFSET)))
        node.spin_for(.1)
        topic_kinds = {v: k for k, v in TOPICS.items()}
        groups = [(ns, list(group)) for ns, group in itertools.groupby(records, key=lambda row: row[0])]
        wall_started = time.perf_counter()
        for index, (ns, group) in enumerate(groups):
            node.now = ns / 1e9 - TIME_OFFSET
            node.sent[round(node.now, 6)] = time.perf_counter_ns()
            node.clock_pub.publish(Clock(clock=stamp(node.now + TIME_OFFSET)))
            node.spin_for(.001)
            for _, topic, message in group:
                if topic != '/clock':
                    node.publishers_[topic_kinds[topic]].publish(message)
            gap = (groups[index + 1][0] - ns) / 1e9 / rate if index + 1 < len(groups) else .05
            node.spin_for(max(.003, gap))
        node.spin_for(.2)
        wall_duration = time.perf_counter() - wall_started
        samples = {k: list(v) for k, v in node.samples.items()}
        audits = {k: list(v.values()) for k, v in node.audit.items()}
        health = {k: list(v) for k, v in node.health.items()}
        latencies = {k: list(v) for k, v in node.latencies.items()}
    finally:
        node.destroy_node()
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=5)
        log.close()
    with np.load(run / 'truth.npz') as data:
        times, truth = data['times'], data['poses']
    for method, source in samples.items():
        if len(source) < int(.7 * len(times)):
            raise RuntimeError(f'Insufficient {method} outputs: {len(source)}; inspect ROS log')
        source.sort(key=lambda row: row[0])
        receipt_times = [r[0] for r in source]
        poses, covariances, statuses = [], [], []
        prior = (np.array(online['settings']['initial_estimate']), np.diag(np.square(online['settings']['initial_std'])))
        health_source = health.get(method, [])
        health_times = [r[0] for r in health_source]
        for t in times:
            i = bisect_right(receipt_times, float(t) + 1e-8) - 1
            pose, covariance = source[i][1:] if i >= 0 else prior
            poses.append(pose)
            covariances.append(covariance)
            h = bisect_right(health_times, float(t) + 1e-8) - 1
            statuses.append(health_source[h][1] if h >= 0 else {'sensors': {k: {'status': 'unseen'} for k in TOPICS}})
        poses, covariances = np.array(poses), np.array(covariances)
        metric, nees = evaluate(times, truth, poses, covariances, audits.get(method, []), statuses, experiment.get('faults', []))
        metric['sensor_batch_to_output_ms_median'] = float(np.median(latencies[method])) if latencies[method] else None
        metric['sensor_batch_to_output_ms_p95'] = float(np.percentile(latencies[method], 95)) if latencies[method] else None
        metric['ros_output_messages'] = len(source)
        if method == 'robot_localization':
            metric['diagnostic_limitation'] = 'Public API exposes neither per-measurement NIS nor accept/reject decisions; these metrics are unavailable.'
            for f in metric['faults']:
                f['detection_delay_s'], f['sensor_return_s'] = None, None
            metric['replay_events'], metric['healthy_measurements'] = None, None
        filename = method if method == 'robot_localization' else 'ros_' + method
        np.savez_compressed(run / f'{filename}.npz', times=times, poses=poses, covariance=covariances, nees=nees)
        write_json(run / f'{filename}_metrics.json', metric)
        if method in audits:
            write_json(run / f'{filename}_audit.json', audits[method])
    write_json(run / 'ros_run.json', {'rate_requested': rate, 'wall_replay_s': wall_duration,
                                    'output_messages': {k: len(v) for k, v in samples.items()},
                                    'clock': 'recorded /clock; causal output indexed by receipt simulation time',
                                    'domain_id': os.environ.get('ROS_DOMAIN_ID'),
                                    'latency': 'sensor_batch_to_output is black-box wall latency, including ROS scheduling, not inner filter compute time'})
    from .visualization import dashboard
    dashboard(run)
    print(f'ROS A/B/C completed: {run.name} ({run.parent.name})', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--run')
    group.add_argument('--root')
    parser.add_argument('--rate', type=float, default=2)
    parser.add_argument('--force', action='store_true')
    args = parser.parse_args()
    if args.rate <= 0:
        parser.error('rate must be positive')
    os.environ.setdefault('ROS_DOMAIN_ID', '73')
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    os.environ.setdefault('ROS_LOG_DIR', str(Path('.ros/log').resolve()))
    rclpy.init()
    try:
        paths = [Path(args.run)] if args.run else sorted(Path(args.root).glob('*/seed_*'))
        for path in paths:
            run_ros(path, args.rate, args.force)
        if args.root:
            summarize(args.root)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
