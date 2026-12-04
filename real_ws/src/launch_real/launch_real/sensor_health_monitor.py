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
    """Report freshness of the final inputs consumed by navigation."""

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
        if previous is not None and stamp_ns <= previous:
            self.last_invalid_reason[name] = 'header timestamp is not advancing'
            return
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

    def _missing_reasons(self):
        now = time.monotonic()
        reasons = []
        for name in INPUT_TOPICS:
            last_valid = self.last_valid_monotonic.get(name)
            if last_valid is None:
                detail = self.last_invalid_reason.get(name, 'no valid message')
                reasons.append(f'{INPUT_TOPICS[name]}: {detail}')
            elif now - last_valid > self.sensor_data_timeout_sec:
                reasons.append(
                    f'{INPUT_TOPICS[name]}: stale for {now - last_valid:.2f}s')
        for child_frame in REQUIRED_CHILD_FRAMES:
            try:
                self.tf_buffer.lookup_transform(
                    'base_link', child_frame, rclpy.time.Time(),
                    timeout=Duration(seconds=0.0))
            except TransformException:
                reasons.append(f'TF base_link->{child_frame}: unavailable')
        return reasons

    def _publish_ready(self):
        self.ready_pub.publish(Bool(data=not self._missing_reasons()))

    def _publish_diagnostics(self):
        reasons = self._missing_reasons()
        status = DiagnosticStatus()
        status.name = 'car_sensors/navigation_inputs'
        status.hardware_id = 'car_sensors'
        status.level = (
            DiagnosticStatus.ERROR if reasons else DiagnosticStatus.OK)
        status.message = '; '.join(reasons) if reasons else 'ready'
        status.values = [
            KeyValue(key='sensor_data_timeout_sec',
                     value=str(self.sensor_data_timeout_sec)),
            KeyValue(key='ready', value=str(not reasons).lower()),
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
