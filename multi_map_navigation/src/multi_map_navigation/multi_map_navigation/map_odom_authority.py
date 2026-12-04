#!/usr/bin/env python3
"""Own the single authoritative ``map -> odom`` transform.

The localization worker only publishes a session-bound result.  This node
accepts that result for the currently active localization session and is the
only long-lived broadcaster of ``map -> odom``.  Starting a new session clears
the previous transform immediately, so a delayed result or a stale TF cannot
make a new navigation stack appear initialized.
"""

import math
import threading
import fcntl
import os
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from multi_map_navigation.static_footprint_gate import StaticMapFootprintChecker
from multi_map_navigation_msgs.msg import (
    LioMapOdomCorrection,
    LocalizationResult,
    LocalizationSession,
    StaticMapConstraint,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
import tf2_ros
from tf2_ros import TransformBroadcaster
from yunle_msgs.msg import VehicleStatus


def _normalize_quaternion(quaternion):
    norm = math.sqrt(sum(value * value for value in quaternion))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('invalid quaternion')
    return tuple(value / norm for value in quaternion)


def _quaternion_multiply(left, right):
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return _normalize_quaternion((
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ))


def _rotate_vector(quaternion, vector):
    x, y, z, w = quaternion
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _compose_transform(left, right):
    left_t, left_q = left
    right_t, right_q = right
    rotated = _rotate_vector(left_q, right_t)
    return (
        tuple(left_t[index] + rotated[index] for index in range(3)),
        _quaternion_multiply(left_q, right_q),
    )


def _inverse_transform(transform):
    translation, quaternion = transform
    inverse_q = (-quaternion[0], -quaternion[1],
                 -quaternion[2], quaternion[3])
    inverse_t = _rotate_vector(
        inverse_q, tuple(-value for value in translation))
    return inverse_t, inverse_q


class MapOdomAuthority(Node):
    """Validate localization generations and broadcast their accepted TF."""

    MAX_FITNESS_SCORE = 0.05
    DIRECT_ACCEPT_THRESHOLD = 0.025
    MAX_RESULT_CLOUD_AGE_NS = 120_000_000_000
    VEHICLE_STATUS_MAX_AGE_NS = 500_000_000
    VEHICLE_STOP_SPEED_MPS = 0.01

    def __init__(self):
        super().__init__('map_odom_authority')
        self._acquire_authority_lock()
        self._lock = threading.RLock()
        self._active_session_id = ''
        self._active_map_id = ''
        self._session_start_ns = 0
        self._accepted_pose = None
        self._current_map_odom = None
        self._pending_result = None
        self._latest_map_lio = None
        self._latest_lio_map_odom = None
        self._minimum_constraint_stamp_ns = 0
        self._last_static_constraint_stamp_ns = 0
        self._fixed_map_odom_z = 0.0
        self._last_filter_time_ns = 0
        self._active_lio_identity = None
        self._last_correction_epoch = 0
        self._rejected_correction_epochs = set()
        self._dynamic_fault_latched = False
        self._correction_guard_degraded = False
        self._stationary_relocalization_latched = False
        self._correction_guard_reason = ''
        self._vehicle_speed_mps = math.inf
        self._vehicle_status_received_ns = 0
        self._status_state = 'WAITING'
        self._status_reason = 'waiting for an active localization session'
        self._footprint_checkers = {}
        self._latest_odom_base = None
        self.declare_parameter(
            'map_directory',
            '/home/akun/workspace/Car_jetson/multi_map_navigation/src/map')
        self._map_directory = self.get_parameter('map_directory').value
        self.declare_parameter(
            'static_constraint_topic', '/static_map/constraint')
        self.declare_parameter('map_odom_smoothing_tau_sec', 2.0)
        static_constraint_topic = self.get_parameter(
            'static_constraint_topic').value
        self._map_odom_smoothing_tau_sec = float(self.get_parameter(
            'map_odom_smoothing_tau_sec').value)

        latched_qos = QoSProfile(depth=1)
        latched_qos.reliability = ReliabilityPolicy.RELIABLE
        latched_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._session_sub = self.create_subscription(
            LocalizationSession,
            '/localization_session',
            self.localization_session_callback,
            latched_qos,
        )
        self._result_sub = self.create_subscription(
            LocalizationResult,
            '/localization_result',
            self.localization_result_callback,
            latched_qos,
        )
        self._correction_sub = self.create_subscription(
            LioMapOdomCorrection,
            '/lio_sam/map_odom_correction',
            self.lio_correction_callback,
            20,
        )
        constraint_qos = QoSProfile(depth=1)
        constraint_qos.reliability = ReliabilityPolicy.RELIABLE
        constraint_qos.durability = DurabilityPolicy.VOLATILE
        self._static_constraint_sub = self.create_subscription(
            StaticMapConstraint,
            static_constraint_topic,
            self.static_constraint_callback,
            constraint_qos,
        )
        self._vehicle_status_sub = self.create_subscription(
            VehicleStatus,
            '/vehicle_status',
            self.vehicle_status_callback,
            20,
        )
        self._fault_pub = self.create_publisher(
            String, '/lio_sam/localization_fault', 10)
        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._status_pub = self.create_publisher(
            String, '/lio_sam/map_odom_status', status_qos)
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._timer = self.create_timer(0.1, self.publish_transform)
        self._publish_guard_status_locked(
            self._status_state, self._status_reason)
        self.get_logger().info('map->odom 唯一发布器已启动，等待定位会话')

    def _acquire_authority_lock(self):
        lock_path = '/tmp/multi_map_navigation_map_odom_authority.lock'
        lock_file = open(lock_path, 'a+', encoding='utf-8')
        try:
            fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            lock_file.close()
            raise RuntimeError('另一个 map_odom_authority 已持有 TF 所有权') from exc
        lock_file.seek(0)
        lock_file.truncate()
        lock_file.write(f'{os.getpid()}\n')
        lock_file.flush()
        self._authority_lock_file = lock_file

    @staticmethod
    def _stamp_to_ns(stamp):
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    @staticmethod
    def _valid_pose(pose):
        values = (
            pose.position.x,
            pose.position.y,
            pose.position.z,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        if not all(math.isfinite(value) for value in values):
            return False
        norm_sq = (
            pose.orientation.x * pose.orientation.x
            + pose.orientation.y * pose.orientation.y
            + pose.orientation.z * pose.orientation.z
            + pose.orientation.w * pose.orientation.w
        )
        return 0.5 <= norm_sq <= 1.5

    @staticmethod
    def _pose_to_transform(pose):
        return (
            (pose.position.x, pose.position.y, pose.position.z),
            _normalize_quaternion((
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            )),
        )

    @staticmethod
    def _message_transform_to_tuple(transform):
        translation = (
            transform.translation.x,
            transform.translation.y,
            transform.translation.z,
        )
        if not all(math.isfinite(value) for value in translation):
            raise ValueError('invalid translation')
        quaternion = _normalize_quaternion((
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        ))
        return translation, quaternion

    @staticmethod
    def _transform_distance(left, right):
        relative = _compose_transform(_inverse_transform(left), right)
        translation = math.sqrt(sum(
            value * value for value in relative[0]))
        angle = 2.0 * math.acos(min(1.0, abs(relative[1][3])))
        return translation, angle

    @staticmethod
    def _planar_transform_distance(left, right):
        relative = _compose_transform(_inverse_transform(left), right)
        translation = math.hypot(relative[0][0], relative[0][1])
        qx, qy, qz, qw = relative[1]
        yaw = math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )
        return translation, abs(yaw), abs(relative[0][2])

    @staticmethod
    def _yaw_from_quaternion(quaternion):
        qx, qy, qz, qw = quaternion
        return math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )

    @staticmethod
    def _yaw_quaternion(yaw):
        half = yaw * 0.5
        return (0.0, 0.0, math.sin(half), math.cos(half))

    @classmethod
    def _planarize_transform(cls, transform, fixed_z):
        """Keep global correction in x/y/yaw; local odometry owns 3-D motion."""
        tx, ty, _ = transform[0]
        yaw = cls._yaw_from_quaternion(transform[1])
        return ((tx, ty, fixed_z), cls._yaw_quaternion(yaw))

    @classmethod
    def _se2_interpolate(cls, current, target, alpha, fixed_z):
        current_yaw = cls._yaw_from_quaternion(current[1])
        target_yaw = cls._yaw_from_quaternion(target[1])
        delta_yaw = math.atan2(
            math.sin(target_yaw - current_yaw),
            math.cos(target_yaw - current_yaw),
        )
        return (
            (
                current[0][0] + alpha * (target[0][0] - current[0][0]),
                current[0][1] + alpha * (target[0][1] - current[0][1]),
                fixed_z,
            ),
            cls._yaw_quaternion(current_yaw + alpha * delta_yaw),
        )

    def _footprint_checker_locked(self):
        if not self._active_map_id:
            return None
        checker = self._footprint_checkers.get(self._active_map_id)
        if checker is None:
            yaml_path = os.path.join(
                self._map_directory,
                self._active_map_id,
                f'{self._active_map_id}_clean.yaml',
            )
            checker = StaticMapFootprintChecker(yaml_path)
            self._footprint_checkers[self._active_map_id] = checker
        return checker

    def _candidate_footprint_legal_locked(self, map_odom):
        try:
            odom_base_message = self._tf_buffer.lookup_transform(
                'odom', 'base_link', Time())
            odom_base = self._message_transform_to_tuple(
                odom_base_message.transform)
            self._latest_odom_base = odom_base
        except Exception:
            odom_base = self._latest_odom_base
        if odom_base is None:
            return False, 'odom -> base_link unavailable for footprint gate'
        map_base = _compose_transform(map_odom, odom_base)
        x, y, _ = map_base[0]
        qx, qy, qz, qw = map_base[1]
        yaw = math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )
        try:
            checker = self._footprint_checker_locked()
            if checker is None:
                return False, 'active map is unavailable'
            return checker.check_rectangular_footprint(x, y, yaw)
        except (OSError, ValueError, KeyError) as error:
            return False, f'static footprint checker failed: {error}'

    def _publish_dynamic_fault_locked(self, reason):
        message = String()
        message.data = reason
        self._fault_pub.publish(message)
        self.get_logger().error(reason)

    def _publish_guard_status_locked(self, state, reason=''):
        self._status_state = state
        self._status_reason = reason
        message = String()
        message.data = f'{state}: {reason}' if reason else state
        status_pub = getattr(self, '_status_pub', None)
        if status_pub is not None:
            status_pub.publish(message)
        if state == 'DEGRADED':
            self.get_logger().warning(message.data)
        else:
            self.get_logger().info(message.data)

    def _publish_status_heartbeat_locked(self):
        message = String()
        message.data = (
            f'{self._status_state}: {self._status_reason}'
            if self._status_reason else self._status_state)
        self._status_pub.publish(message)

    def vehicle_status_callback(self, message):
        with self._lock:
            speed_kmh = float(message.cur_speed)
            self._vehicle_speed_mps = (
                abs(speed_kmh) / 3.6 if math.isfinite(speed_kmh) else math.inf)
            self._vehicle_status_received_ns = (
                self.get_clock().now().nanoseconds)

    def _vehicle_is_stopped_locked(self):
        if self._vehicle_status_received_ns <= 0:
            return False
        age_ns = (
            self.get_clock().now().nanoseconds
            - self._vehicle_status_received_ns)
        return (
            0 <= age_ns <= self.VEHICLE_STATUS_MAX_AGE_NS
            and self._vehicle_speed_mps <= self.VEHICLE_STOP_SPEED_MPS
        )

    def lio_correction_callback(self, message):
        with self._lock:
            if not self._active_session_id or self._accepted_pose is None:
                return False
            correction_stamp_ns = self._stamp_to_ns(message.header.stamp)
            if correction_stamp_ns < self._session_start_ns:
                return False
            if correction_stamp_ns <= self._minimum_constraint_stamp_ns:
                return False
            identity = (message.instance_id, int(message.generation))
            if not identity[0] or identity[1] <= 0:
                return False
            if (self._active_lio_identity is not None
                    and identity != self._active_lio_identity):
                self.get_logger().warning(
                    '拒绝非当前 LIO 实例的动态修正: '
                    f'{identity} != {self._active_lio_identity}')
                return False
            epoch = int(message.correction_epoch)
            if epoch <= self._last_correction_epoch:
                return False
            if not message.accepted:
                if epoch not in self._rejected_correction_epochs:
                    self._rejected_correction_epochs.add(epoch)
                    self._publish_dynamic_fault_locked(
                        'MAP_ODOM_CORRECTION_REJECTED: '
                        f'epoch={epoch}; state={message.state}; '
                        f'reason={message.reason}')
                if self._active_lio_identity == identity:
                    self._last_correction_epoch = epoch
                return False

            try:
                lio_map_odom = self._message_transform_to_tuple(
                    message.lio_map_to_odom_target)
            except ValueError as error:
                self._publish_dynamic_fault_locked(
                    f'MAP_ODOM_CORRECTION_INVALID: {error}')
                return False

            if self._active_lio_identity is None:
                self._active_lio_identity = identity
            current_map_odom = (
                self._current_map_odom
                or self._pose_to_transform(self._accepted_pose))
            self._latest_lio_map_odom = lio_map_odom
            if self._latest_map_lio is None:
                self._latest_map_lio = _compose_transform(
                    current_map_odom, _inverse_transform(lio_map_odom))
            self._last_correction_epoch = epoch
            return True

    def static_constraint_callback(self, message):
        with self._lock:
            if not self._active_session_id or self._accepted_pose is None:
                return False
            if (message.session_id != self._active_session_id
                    or message.map_id != self._active_map_id):
                return False
            constraint_stamp_ns = self._stamp_to_ns(message.header.stamp)
            if constraint_stamp_ns < self._session_start_ns:
                return False
            if constraint_stamp_ns <= self._minimum_constraint_stamp_ns:
                return False
            if constraint_stamp_ns <= self._last_static_constraint_stamp_ns:
                return False
            identity = (message.instance_id, int(message.generation))
            if not identity[0] or identity[1] <= 0:
                return False
            if (self._active_lio_identity is not None
                    and identity != self._active_lio_identity):
                return False
            try:
                map_lio = self._message_transform_to_tuple(
                    message.map_to_lio_map)
            except ValueError:
                return False

            if self._active_lio_identity is None:
                self._active_lio_identity = identity
            self._latest_map_lio = map_lio
            self._last_static_constraint_stamp_ns = constraint_stamp_ns
            return True

    def localization_session_callback(self, message):
        with self._lock:
            if not message.active:
                if (not message.session_id
                        or message.session_id == self._active_session_id):
                    self._clear_session_locked()
                    self.get_logger().info('定位会话已关闭，停止发布 map->odom')
                return

            changed = (
                message.session_id != self._active_session_id
                or message.map_id != self._active_map_id
                or int(message.session_start_ns) != self._session_start_ns
            )
            if changed:
                self._accepted_pose = None
                self._current_map_odom = None
                self._latest_map_lio = None
                self._latest_lio_map_odom = None
                self._minimum_constraint_stamp_ns = 0
                self._last_static_constraint_stamp_ns = 0
                self._fixed_map_odom_z = 0.0
                self._last_filter_time_ns = 0
                self._active_lio_identity = None
                self._last_correction_epoch = 0
                self._rejected_correction_epochs.clear()
                self._dynamic_fault_latched = False
                self._correction_guard_degraded = False
                self._stationary_relocalization_latched = False
                self._correction_guard_reason = ''
            self._active_session_id = message.session_id
            self._active_map_id = message.map_id
            self._session_start_ns = int(message.session_start_ns)
            if changed:
                self._publish_guard_status_locked(
                    'WAITING', 'waiting for a valid localization result')
            self.get_logger().info(
                '激活定位会话: '
                f'session={message.session_id}, map={message.map_id}')

            pending = self._pending_result
            self._pending_result = None
            if pending is not None:
                self._accept_result_locked(pending)

    def localization_result_callback(self, message):
        with self._lock:
            if not self._active_session_id:
                # Both topics are transient-local, but DDS discovery does not
                # guarantee callback order.  Hold at most the latest result.
                self._pending_result = message
                return
            self._accept_result_locked(message)

    def _accept_result_locked(self, message):
        if (message.session_id != self._active_session_id
                or message.map_id != self._active_map_id):
            self.get_logger().warning(
                '拒绝旧定位结果: '
                f'session={message.session_id}, map={message.map_id}')
            return False
        if not message.success:
            self.get_logger().error(
                f'本轮重定位失败，不发布 TF: {message.reason}')
            self._accepted_pose = None
            return False
        cloud_stamp_ns = self._stamp_to_ns(message.cloud_stamp)
        if cloud_stamp_ns < self._session_start_ns:
            self.get_logger().error(
                '拒绝使用会话开始前的点云: '
                f'{cloud_stamp_ns} < {self._session_start_ns}')
            return False
        if not math.isfinite(message.fitness_score):
            self.get_logger().error('拒绝非有限定位分数')
            return False
        if float(message.fitness_score) > self.MAX_FITNESS_SCORE:
            self.get_logger().error(
                '拒绝超过硬阈值的定位分数: '
                f'{message.fitness_score:.6f} > {self.MAX_FITNESS_SCORE:.6f}')
            return False
        if int(message.observation_id) <= 0:
            self.get_logger().error('拒绝缺少 observation_id 的定位结果')
            return False
        if int(message.confirmation_count) < 1:
            self.get_logger().error('拒绝缺少确认计数的定位结果')
            return False
        if not math.isfinite(float(message.first_fitness_score)):
            self.get_logger().error('拒绝缺少第一帧有限分数的定位结果')
            return False
        if (max(
                float(message.fitness_score),
                float(message.first_fitness_score),
        ) >= self.DIRECT_ACCEPT_THRESHOLD
                and int(message.confirmation_count) < 2):
            self.get_logger().error('拒绝未经独立点云二次确认的弱定位结果')
            return False
        if int(message.confirmation_count) >= 2:
            first_cloud_ns = self._stamp_to_ns(message.first_cloud_stamp)
            if first_cloud_ns <= 0 or cloud_stamp_ns <= first_cloud_ns:
                self.get_logger().error('拒绝未使用更新点云的二次确认结果')
                return False
        try:
            cloud_age_ns = self.get_clock().now().nanoseconds - cloud_stamp_ns
        except (AttributeError, RuntimeError):
            cloud_age_ns = 0
        if (cloud_age_ns < -500_000_000
                or cloud_age_ns > self.MAX_RESULT_CLOUD_AGE_NS):
            self.get_logger().error(
                f'拒绝时间异常或过期的定位点云: age={cloud_age_ns / 1e9:.3f}s')
            return False
        if not self._valid_pose(message.pose):
            self.get_logger().error('拒绝无效定位位姿')
            return False

        was_guarded = (
            self._correction_guard_degraded
            or self._stationary_relocalization_latched)
        if was_guarded and not self._vehicle_is_stopped_locked():
            self.get_logger().error(
                '拒绝在车辆未确认静止时重基准 map->odom')
            self._publish_guard_status_locked(
                'RELOCALIZATION_REQUIRED',
                'valid relocalization received but fresh stationary vehicle '
                'feedback is required')
            return False
        if was_guarded:
            candidate_map_odom = self._pose_to_transform(message.pose)
            footprint_legal, footprint_reason = (
                self._candidate_footprint_legal_locked(candidate_map_odom))
            if not footprint_legal:
                self.get_logger().error(
                    '拒绝在静止重定位后恢复运动：'
                    f'{footprint_reason}')
                self._publish_guard_status_locked(
                    'RELOCALIZATION_REQUIRED',
                    'stationary relocalization footprint is not legal: '
                    f'{footprint_reason}')
                return False

        replacing_current_result = self._accepted_pose is not None
        preserved_identity = self._active_lio_identity
        preserved_epoch = self._last_correction_epoch
        result_transform = self._pose_to_transform(message.pose)
        self._fixed_map_odom_z = result_transform[0][2]
        self._accepted_pose = message.pose
        self._current_map_odom = self._planarize_transform(
            result_transform, self._fixed_map_odom_z)
        self._latest_map_lio = None
        self._latest_lio_map_odom = None
        self._minimum_constraint_stamp_ns = cloud_stamp_ns
        self._last_static_constraint_stamp_ns = cloud_stamp_ns
        self._last_filter_time_ns = 0
        self._active_lio_identity = (
            preserved_identity if replacing_current_result else None)
        self._last_correction_epoch = (
            preserved_epoch if replacing_current_result else 0)
        self._rejected_correction_epochs.clear()
        self._dynamic_fault_latched = False
        self._correction_guard_degraded = False
        self._stationary_relocalization_latched = False
        self._correction_guard_reason = ''
        self._publish_guard_status_locked(
            'ACTIVE',
            'stationary relocalization accepted'
            if was_guarded else 'initial localization accepted')
        self.get_logger().info(
            '定位结果已成为唯一 map->odom 来源: '
            f'session={message.session_id}, map={message.map_id}, '
            f'fitness={message.fitness_score:.6f}')
        return True

    def _clear_session_locked(self):
        self._active_session_id = ''
        self._active_map_id = ''
        self._session_start_ns = 0
        self._accepted_pose = None
        self._current_map_odom = None
        self._pending_result = None
        self._latest_map_lio = None
        self._latest_lio_map_odom = None
        self._minimum_constraint_stamp_ns = 0
        self._last_static_constraint_stamp_ns = 0
        self._fixed_map_odom_z = 0.0
        self._last_filter_time_ns = 0
        self._active_lio_identity = None
        self._last_correction_epoch = 0
        self._rejected_correction_epochs.clear()
        self._dynamic_fault_latched = False
        self._correction_guard_degraded = False
        self._stationary_relocalization_latched = False
        self._correction_guard_reason = ''
        self._publish_guard_status_locked(
            'INACTIVE', 'localization session is not active')

    def publish_transform(self):
        with self._lock:
            now_ns = time.monotonic_ns()
            if self._last_filter_time_ns == 0:
                self._last_filter_time_ns = now_ns
            dt = (now_ns - self._last_filter_time_ns) / 1e9
            self._last_filter_time_ns = now_ns

            self._publish_status_heartbeat_locked()
            current = self._current_map_odom
            session_id = self._active_session_id
            map_id = self._active_map_id
            if current is None or not session_id:
                return

            if (self._latest_map_lio is not None
                    and self._latest_lio_map_odom is not None):
                target = _compose_transform(
                    self._latest_map_lio, self._latest_lio_map_odom)
                target = self._planarize_transform(
                    target, self._fixed_map_odom_z)
                if self._map_odom_smoothing_tau_sec <= 0.0:
                    alpha = 1.0
                else:
                    alpha = 1.0 - math.exp(
                        -dt / self._map_odom_smoothing_tau_sec)
                current = self._se2_interpolate(
                    current, target, alpha, self._fixed_map_odom_z)
                self._current_map_odom = current

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.translation.x = current[0][0]
        transform.transform.translation.y = current[0][1]
        transform.transform.translation.z = current[0][2]
        transform.transform.rotation.x = current[1][0]
        transform.transform.rotation.y = current[1][1]
        transform.transform.rotation.z = current[1][2]
        transform.transform.rotation.w = current[1][3]
        self._tf_broadcaster.sendTransform(transform)
        self.get_logger().debug(
            f'发布 map->odom: session={session_id}, map={map_id}')


def main(args=None):
    rclpy.init(args=args)
    node = MapOdomAuthority()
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
