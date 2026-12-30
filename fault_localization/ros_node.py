"""ROS 2 wrappers around unchanged-original and guarded standalone engines."""
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from .replay import Engine
from .ros_io import CLASSES, TOPICS, TIME_OFFSET, estimate_message, from_message, seconds, stamp


class EstimatorNode(Node):
    def __init__(self):
        super().__init__('fault_estimator')
        self.declare_parameter('online_config', '')
        self.declare_parameter('guarded', True)
        self.declare_parameter('wheel_dt', .05)
        data = json.loads(Path(self.get_parameter('online_config').value).read_text())
        self.engine = Engine(data['settings'], data['policy'], self.get_parameter('guarded').value)
        self.name = 'guarded' if self.engine.guarded else 'original'
        self.uid, self.now = 0, 0.
        self.output = self.create_publisher(Odometry, f'/estimates/{self.name}', 1000)
        self.diagnostic_output = self.create_publisher(DiagnosticArray, f'/diagnostics/{self.name}', 1000)
        self.subscriptions_ = [self.create_subscription(CLASSES[k], TOPICS[k],
                              lambda msg, kind=k: self.on_sensor(kind, msg), 1000) for k in TOPICS]
        self.clock_subscription = self.create_subscription(Clock, '/clock', self.on_clock, 1000)
        self.last_row = {}

    def on_clock(self, msg):
        self.now = max(0., seconds(msg.clock) - TIME_OFFSET)
        self.engine.clock(self.now)
        self.publish_diagnostics()

    def on_sensor(self, kind, msg):
        self.uid += 1
        try:
            packet = from_message(kind, msg, self.uid, self.now, self.engine.settings['wheel_base'],
                                  self.get_parameter('wheel_dt').value)
            self.last_row = self.engine.receive(packet, now=self.now)
        except (ValueError, TypeError) as exc:
            self.last_row = {'accepted': False, 'reason': 'invalid_message', 'kind': kind, 'detail': str(exc)}
        self.output.publish(estimate_message(self.engine.filter.mean, self.engine.filter.covariance,
                                             self.engine.state_stamp))
        self.publish_diagnostics()
        # Audit is published, rather than retained indefinitely in the ROS process.
        if len(self.engine.audit) > 1000:
            del self.engine.audit[:-1000]

    def publish_diagnostics(self):
        message = DiagnosticArray()
        message.header.stamp = stamp(self.now + TIME_OFFSET)
        health = self.engine.diagnostics(self.now)
        overall = DiagnosticStatus()
        overall.name, overall.hardware_id = self.name + '/estimator', 'simulation'
        overall.level = DiagnosticStatus.OK
        overall.message = self.last_row.get('reason', 'waiting')
        overall.values = [KeyValue(key='decision', value=json.dumps(self.last_row)),
                          KeyValue(key='health', value=json.dumps(health))]
        overall.values += [KeyValue(key='decision', value=json.dumps(row))
                           for row in self.last_row.get('released_decisions', [])]
        message.status = [overall]
        for kind, item in health['sensors'].items():
            sensor = DiagnosticStatus()
            sensor.name, sensor.hardware_id, sensor.message = f'{self.name}/{kind}', 'simulation', item['status']
            sensor.level = DiagnosticStatus.OK if item['status'] in ('healthy', 'active') else DiagnosticStatus.WARN
            sensor.values = [KeyValue(key='age_s', value=str(item['age_s']))]
            message.status.append(sensor)
        overall.level = max(status.level for status in message.status)
        self.diagnostic_output.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = EstimatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
