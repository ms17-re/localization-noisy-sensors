"""ROS message conversions; imported only when ROS 2 is available."""
import math
import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from .events import Packet

TIME_OFFSET = 1.0  # Avoid ROS's special zero/uninitialized time.
TOPICS = {'wheel': '/sensors/wheel', 'heading': '/sensors/heading', 'position': '/sensors/position'}
TYPES = {'wheel': 'nav_msgs/msg/Odometry', 'heading': 'sensor_msgs/msg/Imu',
         'position': 'geometry_msgs/msg/PoseWithCovarianceStamped'}
CLASSES = {'wheel': Odometry, 'heading': Imu, 'position': PoseWithCovarianceStamped}


def stamp(seconds):
    nanoseconds = round(seconds * 1e9)
    return Time(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)


def seconds(value):
    return value.sec + value.nanosec / 1e9


def yaw(q):
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if not math.isfinite(norm) or abs(norm - 1) > 1e-3:
        raise ValueError('Orientation must be a normalized quaternion')
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def quaternion(q, angle):
    q.x, q.y, q.z, q.w = 0., 0., math.sin(angle / 2), math.cos(angle / 2)


def covariance6(planar, indices):
    result = np.eye(6) * 1e6
    result[np.ix_(indices, indices)] = planar
    return result.ravel().tolist()


def to_message(packet, wheel_base):
    msg = CLASSES[packet.kind]()
    msg.header.stamp = stamp(packet.stamp + TIME_OFFSET)
    R = np.array(packet.covariance)
    if packet.kind == 'wheel':
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        l, r = packet.value
        msg.twist.twist.linear.x = (l + r) / (2 * packet.dt)
        msg.twist.twist.angular.z = (r - l) / (wheel_base * packet.dt)
        J = np.array([[.5, .5], [-1 / wheel_base, 1 / wheel_base]]) / packet.dt
        V = J @ R.reshape(2, 2) @ J.T
        msg.twist.covariance = covariance6(V, [0, 5])
        # vy=0 is a shared nonholonomic model constraint, not another encoder.
        msg.twist.covariance[7] = 1e-4
        msg.pose.covariance = (np.eye(6) * 1e6).ravel().tolist()
        msg.pose.pose.orientation.w = 1.
    elif packet.kind == 'heading':
        msg.header.frame_id = 'base_link'
        quaternion(msg.orientation, packet.value[0])
        msg.orientation_covariance = np.diag([1e6, 1e6, R[0]]).ravel().tolist()
        msg.angular_velocity_covariance[0] = -1.
        msg.linear_acceleration_covariance[0] = -1.
    else:
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = packet.value
        msg.pose.pose.orientation.w = 1.
        msg.pose.covariance = covariance6(R.reshape(2, 2), [0, 1])
    return msg


def from_message(kind, msg, uid, now, wheel_base, wheel_dt):
    t = seconds(msg.header.stamp) - TIME_OFFSET
    if kind == 'wheel':
        if msg.child_frame_id != 'base_link':
            raise ValueError('Wheel twist must use base_link')
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        value = ((v - wheel_base*w/2) * wheel_dt, (v + wheel_base*w/2) * wheel_dt)
        J = np.array([[1., -wheel_base/2], [1., wheel_base/2]]) * wheel_dt
        V = np.array(msg.twist.covariance).reshape(6, 6)[np.ix_([0, 5], [0, 5])]
        R = J @ V @ J.T
    elif kind == 'heading':
        if msg.header.frame_id != 'base_link' or msg.orientation_covariance[0] == -1:
            raise ValueError('Heading requires base_link orientation in the map/ENU convention')
        value, R = (yaw(msg.orientation),), np.array([[msg.orientation_covariance[8]]])
    else:
        if msg.header.frame_id != 'map':
            raise ValueError('Absolute position must use map')
        value = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        R = np.array(msg.pose.covariance).reshape(6, 6)[:2, :2]
    return Packet(uid, t, max(now, t), kind, tuple(value), tuple(R.ravel()), wheel_dt if kind == 'wheel' else 0)


def estimate_message(mean, covariance, time_s):
    msg = Odometry()
    msg.header.stamp = stamp(time_s + TIME_OFFSET)
    msg.header.frame_id, msg.child_frame_id = 'map', 'base_link'
    msg.pose.pose.position.x, msg.pose.pose.position.y = map(float, mean[:2])
    quaternion(msg.pose.pose.orientation, mean[2])
    msg.pose.covariance = covariance6(covariance, [0, 1, 5])
    # The 3-state filter does not estimate velocity; do not advertise zero certainty.
    msg.twist.covariance = (np.eye(6) * 1e6).ravel().tolist()
    return msg
