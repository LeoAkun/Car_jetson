"""Publish the minimum navigation sensor readiness heartbeat."""

import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from yunle_msgs.msg import VehicleStatus


INPUT_TOPICS = {
    'imu': '/imu',
    'rslidar_pointcloud2': '/rslidar_Pointcloud2',
    'scan_front': '/laser/scan_front',
    'scan_back': '/laser/scan_back',
    'scan_merged': '/laser/scan_merge_laser',
    'scan_merged_filtered': '/laser/scan_merge_laser_filtered',
    'vehicle_status': '/vehicle_status',
}

REQUIRED_CHILD_FRAMES = (
    'imu_link',
    'rslidar',
    'front_laser',
    'rear_laser',
    'laser_link',
)


def _stamp_ns(message) -> int:
    stamp = message.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _finite(*values) -> bool:
    return all(math.isfinite(float(value)) for value in values)


class SensorHealthMonitor(Node):
    """Latch initial input readiness and diagnose runtime freshness."""

    def __init__(self):
        super().__init__('sensor_health_monitor')
        self.declare_parameter('sensor_data_timeout_sec', 1.0)
        self.declare_parameter('heartbeat_hz', 5.0)
        self.declare_parameter('diagnostics_hz', 1.0)
        self.sensor_data_timeout_sec = float(
            self.get_parameter('sensor_data_timeout_sec').value)
        heartbeat_hz = float(self.get_parameter('heartbeat_hz').value)
        diagnostics_hz = float(self.get_parameter('diagnostics_hz').value)
        if self.sensor_data_timeout_sec <= 0.0:
            raise ValueError('sensor_data_timeout_sec must be positive')
        if heartbeat_hz <= 0.0 or diagnostics_hz <= 0.0:
            raise ValueError('heartbeat_hz and diagnostics_hz must be positive')

        self.last_stamp_ns = {}
        self.last_valid_monotonic = {}
        self.last_invalid_reason = {}
        self.advancing_stamp_confirmed = set()
        self.ready_latched = False

        input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        heartbeat_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.ready_pub = self.create_publisher(
            Bool, '/sensors_ready', heartbeat_qos)
        self.diagnostics_pub = self.create_publisher(
            DiagnosticArray, '/diagnostics', 10)

        self.create_subscription(
            Imu, INPUT_TOPICS['imu'], self._imu_callback, input_qos)
        self.create_subscription(
            PointCloud2, INPUT_TOPICS['rslidar_pointcloud2'],
            self._pointcloud_callback, input_qos)
        for name in (
                'scan_front', 'scan_back', 'scan_merged',
                'scan_merged_filtered'):
            self.create_subscription(
                LaserScan, INPUT_TOPICS[name],
                lambda message, input_name=name: self._scan_callback(
                    input_name, message),
                input_qos)
        self.create_subscription(
            VehicleStatus, INPUT_TOPICS['vehicle_status'],
            self._vehicle_callback, input_qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0 / heartbeat_hz, self._publish_ready)
        self.create_timer(1.0 / diagnostics_hz, self._publish_diagnostics)

    def _record(self, name: str, message, valid: bool, reason: str = ''):
        if not valid:
            self.last_invalid_reason[name] = reason
            return
        stamp_ns = _stamp_ns(message)
        if stamp_ns <= 0:
            self.last_invalid_reason[name] = 'header timestamp is zero'
            return
        previous = self.last_stamp_ns.get(name)
        if previous is not None:
            if stamp_ns <= previous:
                self.last_invalid_reason[name] = (
                    'header timestamp is not advancing')
                return
            self.advancing_stamp_confirmed.add(name)
        self.last_stamp_ns[name] = stamp_ns
        self.last_valid_monotonic[name] = time.monotonic()
        self.last_invalid_reason.pop(name, None)

    def _imu_callback(self, message: Imu):
        self._record(
            'imu', message,
            _finite(
                message.orientation.x, message.orientation.y,
                message.orientation.z, message.orientation.w,
                message.angular_velocity.x, message.angular_velocity.y,
                message.angular_velocity.z, message.linear_acceleration.x,
                message.linear_acceleration.y, message.linear_acceleration.z),
            'IMU contains non-finite values')

    def _pointcloud_callback(self, message: PointCloud2):
        valid = (
            message.width > 0 and message.height > 0 and
            message.point_step > 0 and
            message.row_step >= message.width * message.point_step and
            len(message.data) >= message.row_step * message.height)
        self._record(
            'rslidar_pointcloud2', message, valid,
            'PointCloud2 structure is invalid')

    def _scan_callback(self, name: str, message: LaserScan):
        valid = (
            bool(message.ranges) and
            math.isfinite(message.angle_increment) and
            math.isfinite(message.angle_min) and
            math.isfinite(message.angle_max) and
            message.angle_increment > 0.0 and
            message.angle_max > message.angle_min)
        self._record(name, message, valid, 'LaserScan metadata is invalid')

    def _vehicle_callback(self, message: VehicleStatus):
        self._record(
            'vehicle_status', message,
            _finite(message.cur_speed, message.cur_steer),
            'vehicle status speed or steering is non-finite')

    def _tf_reasons(self):
        reasons = []
        for child_frame in REQUIRED_CHILD_FRAMES:
            try:
                self.tf_buffer.lookup_transform(
                    'base_link', child_frame, rclpy.time.Time(),
                    timeout=Duration(seconds=0.0))
            except TransformException:
                reasons.append(f'TF base_link->{child_frame}: unavailable')
        return reasons

    def _header_stamp_reason(self, topic: str, name: str, ros_now_ns: int):
        """Check stamps against production system ROS time."""
        stamp_ns = self.last_stamp_ns.get(name)
        if stamp_ns is None:
            return f'{topic}: no valid header timestamp'

        stamp_age = (ros_now_ns - stamp_ns) / 1_000_000_000.0
        if stamp_age > self.sensor_data_timeout_sec:
            return f'{topic}: header stamp stale for {stamp_age:.2f}s'
        if stamp_age < -self.sensor_data_timeout_sec:
            return (
                f'{topic}: header stamp is {-stamp_age:.2f}s in the future')
        return ''

    def _startup_blockers(self):
        arrival_now = time.monotonic()
        ros_now_ns = self.get_clock().now().nanoseconds
        blockers = []
        for name in INPUT_TOPICS:
            topic = INPUT_TOPICS[name]
            last_valid = self.last_valid_monotonic.get(name)
            if last_valid is None:
                detail = self.last_invalid_reason.get(name, 'no valid message')
                blockers.append(f'{topic}: {detail}')
                continue

            invalid_reason = self.last_invalid_reason.get(name)
            if invalid_reason:
                blockers.append(
                    f'{topic}: latest invalid message: {invalid_reason}')

            if name not in self.advancing_stamp_confirmed:
                blockers.append(
                    f'{topic}: waiting for a second advancing timestamp')

            arrival_age = arrival_now - last_valid
            if (arrival_age < 0.0 or
                    arrival_age > self.sensor_data_timeout_sec):
                blockers.append(
                    f'{topic}: arrival stale for {arrival_age:.2f}s')

            stamp_reason = self._header_stamp_reason(
                topic, name, ros_now_ns)
            if stamp_reason:
                blockers.append(stamp_reason)

        blockers.extend(self._tf_reasons())
        return blockers

    def _diagnostic_reasons(self):
        arrival_now = time.monotonic()
        ros_now_ns = self.get_clock().now().nanoseconds
        reasons = []
        for name in INPUT_TOPICS:
            topic = INPUT_TOPICS[name]
            last_valid = self.last_valid_monotonic.get(name)
            if last_valid is None:
                detail = self.last_invalid_reason.get(name, 'no valid message')
                reasons.append(f'{topic}: {detail}')
                continue

            arrival_age = arrival_now - last_valid
            if (arrival_age < 0.0 or
                    arrival_age > self.sensor_data_timeout_sec):
                reasons.append(
                    f'{topic}: arrival stale for {arrival_age:.2f}s')

            stamp_reason = self._header_stamp_reason(
                topic, name, ros_now_ns)
            if stamp_reason:
                reasons.append(stamp_reason)

            invalid_reason = self.last_invalid_reason.get(name)
            if invalid_reason:
                reasons.append(
                    f'{topic}: latest invalid message: {invalid_reason}')

        reasons.extend(self._tf_reasons())
        return reasons

    def _publish_ready(self):
        if not self.ready_latched:
            blockers = self._startup_blockers()
            if not blockers:
                self.ready_latched = True
                self.get_logger().info(
                    'Initial base-sensor readiness latched; runtime data age '
                    'and TF failures are diagnostic-only and will not clear '
                    '/sensors_ready')
        self.ready_pub.publish(Bool(data=self.ready_latched))

    def _publish_diagnostics(self):
        if self.ready_latched:
            reasons = self._diagnostic_reasons()
            if reasons:
                level = DiagnosticStatus.WARN
                status_message = 'ready_latched; ' + '; '.join(reasons)
            else:
                level = DiagnosticStatus.OK
                status_message = 'ready_latched; inputs currently fresh'
        else:
            reasons = self._startup_blockers()
            if reasons:
                level = DiagnosticStatus.ERROR
                status_message = 'startup_not_ready: ' + '; '.join(reasons)
            else:
                level = DiagnosticStatus.WARN
                status_message = (
                    'startup_conditions_met; waiting for readiness heartbeat')

        status = DiagnosticStatus()
        status.name = 'car_sensors/navigation_inputs'
        status.hardware_id = 'car_sensors'
        status.level = level
        status.message = status_message
        status.values = [
            KeyValue(key='readiness_mode', value='startup_latched'),
            KeyValue(
                key='ready_latched',
                value=str(self.ready_latched).lower()),
            KeyValue(
                key='inputs_currently_healthy',
                value=str(not reasons).lower()),
            KeyValue(
                key='diagnostic_stale_timeout_sec',
                value=str(self.sensor_data_timeout_sec)),
        ]
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.diagnostics_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = SensorHealthMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
