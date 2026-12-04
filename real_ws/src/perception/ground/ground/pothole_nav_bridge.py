"""
Bridge detector output into a small, Nav2-facing obstacle stream.

The detector publishes two point clouds and a JSON status independently.  This
node joins them by the detector source timestamp before publishing anything;
an individual source frame is consumed at most once.  It deliberately does
not perform TF transforms or costmap work.  The next integration stage owns
that responsibility.
"""

from __future__ import annotations

from collections import deque
import copy
import json
import math
import time
from typing import Deque, Dict, Iterable, List, Optional, Set, Tuple

from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String


_STAMP_TOLERANCE_NS = 1_000  # one microsecond; only float JSON round-off
_CACHE_DEPTH = 8
_PROCESSED_DEPTH = 32


class PotholeNavBridge(Node):
    """Validate and pair detector messages for a future Nav2 costmap layer."""

    def __init__(self) -> None:
        super().__init__('pothole_nav_bridge')

        self.declare_parameter('pit_topic', '/pothole_detections')
        self.declare_parameter('dropoff_topic', '/dropoff_detections')
        self.declare_parameter('status_topic', '/pothole_status')
        self.declare_parameter('marking_topic', '/pothole_nav/marking')
        self.declare_parameter('clearing_topic', '/pothole_nav/clearing')
        self.declare_parameter('ready_topic', '/pothole_navigation_ready')
        self.declare_parameter('health_timeout_sec', 0.5)
        self.declare_parameter('x_min', 0.6)
        self.declare_parameter('x_max', 1.8)
        self.declare_parameter('y_min', -0.6)
        self.declare_parameter('y_max', 0.6)
        self.declare_parameter('virtual_obstacle_height', 0.08)

        self._health_timeout_sec = float(
            self.get_parameter('health_timeout_sec').value)
        if (not math.isfinite(self._health_timeout_sec) or
                self._health_timeout_sec <= 0.0):
            raise ValueError('health_timeout_sec must be finite and positive')
        self._x_min = float(self.get_parameter('x_min').value)
        self._x_max = float(self.get_parameter('x_max').value)
        self._y_min = float(self.get_parameter('y_min').value)
        self._y_max = float(self.get_parameter('y_max').value)
        self._virtual_z = float(
            self.get_parameter('virtual_obstacle_height').value)

        if not self._x_min < self._x_max or not self._y_min < self._y_max:
            raise ValueError('navigation ROI limits are invalid')
        if not math.isfinite(self._virtual_z):
            raise ValueError('virtual_obstacle_height must be finite')

        ready_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._pit_cache: Deque[Tuple[int, PointCloud2, float]] = deque(
            maxlen=_CACHE_DEPTH)
        self._dropoff_cache: Deque[Tuple[int, PointCloud2, float]] = deque(
            maxlen=_CACHE_DEPTH)
        self._status_cache: Deque[Tuple[int, Dict, float]] = deque(
            maxlen=_CACHE_DEPTH)
        self._processed_source_ns: Deque[int] = deque(maxlen=_PROCESSED_DEPTH)
        self._processed_source_set: Set[int] = set()
        self.last_processed_source_ns: Optional[int] = None
        self._last_complete_monotonic: Optional[float] = None
        self._ready = False
        self._last_invalid_reason = ''

        self._marking_pub = self.create_publisher(
            PointCloud2,
            str(self.get_parameter('marking_topic').value),
            output_qos,
        )
        self._clearing_pub = self.create_publisher(
            PointCloud2,
            str(self.get_parameter('clearing_topic').value),
            output_qos,
        )
        self._ready_pub = self.create_publisher(
            Bool,
            str(self.get_parameter('ready_topic').value),
            ready_qos,
        )

        self.create_subscription(
            PointCloud2,
            str(self.get_parameter('pit_topic').value),
            self._pit_callback,
            8,
        )
        self.create_subscription(
            PointCloud2,
            str(self.get_parameter('dropoff_topic').value),
            self._dropoff_callback,
            8,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('status_topic').value),
            self._status_callback,
            8,
        )

        # The first tick publishes false immediately; subsequent ticks are
        # both the health timeout check and the periodic ready heartbeat.
        self._health_timer = self.create_timer(0.2, self._health_tick)

        self._last_marking_points: List[Tuple[float, float, float]] = []
        self._last_marking_header: Optional[Header] = None

    @staticmethod
    def _stamp_ns(message: PointCloud2) -> int:
        return int(message.header.stamp.sec) * 1_000_000_000 + int(
            message.header.stamp.nanosec)

    @staticmethod
    def _source_ns(status: Dict) -> Optional[int]:
        value = status.get('source_stamp_seconds')
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            return None
        value = float(value)
        if not math.isfinite(value) or value < 0.0:
            return None
        # round() is intentional: source_stamp_seconds was serialized as JSON
        # float and can differ from sec+nsec by a few hundred nanoseconds.
        return int(round(value * 1_000_000_000.0))

    @staticmethod
    def _valid_cloud_layout(cloud: PointCloud2) -> bool:
        if cloud.width < 0 or cloud.height < 0 or cloud.point_step <= 0:
            return False
        if cloud.row_step < cloud.width * cloud.point_step:
            return False
        if len(cloud.data) < cloud.row_step * cloud.height:
            return False
        names = {field.name for field in cloud.fields}
        return {'x', 'y', 'z'}.issubset(names)

    @classmethod
    def _read_xyz(
            cls,
            cloud: PointCloud2,
    ) -> Optional[List[Tuple[float, float, float]]]:
        """Read only xyz fields after an O(1) layout check."""
        if not cls._valid_cloud_layout(cloud):
            return None
        try:
            points = point_cloud2.read_points_numpy(
                cloud,
                field_names=['x', 'y', 'z'],
                skip_nans=False,
            )
        except (AssertionError, IndexError, TypeError, ValueError):
            return None
        result: List[Tuple[float, float, float]] = []
        for row in points:
            try:
                x, y, z = (float(row[0]), float(row[1]), float(row[2]))
            except (IndexError, TypeError, ValueError):
                return None
            if not all(math.isfinite(value) for value in (x, y, z)):
                # A malformed point is not a valid empty observation.  Do not
                # silently clear a previous obstacle on this input.
                return None
            result.append((x, y, z))
        return result

    def _pit_callback(self, message: PointCloud2) -> None:
        if not self._valid_cloud_layout(message):
            self._invalidate('invalid_pothole_cloud')
            return
        self._pit_cache.append(
            (self._stamp_ns(message), message, time.monotonic()))
        self._try_process()

    def _dropoff_callback(self, message: PointCloud2) -> None:
        if not self._valid_cloud_layout(message):
            self._invalidate('invalid_dropoff_cloud')
            return
        self._dropoff_cache.append(
            (self._stamp_ns(message), message, time.monotonic()))
        self._try_process()

    def _status_callback(self, message: String) -> None:
        try:
            status = json.loads(message.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            self._invalidate('invalid_status_json')
            return
        if not isinstance(status, dict):
            self._invalidate('invalid_status_object')
            return

        state = status.get('state')
        source_ns = self._source_ns(status)
        # unavailable is an explicit detector failure.  It must not wait for
        # clouds because the timeout cloud carries a different current stamp.
        if state == 'unavailable':
            if source_ns is not None:
                self._remember_processed(source_ns)
            self._invalidate('detector_unavailable')
            return
        if source_ns is None:
            self._invalidate('invalid_source_stamp')
            return
        if self._already_processed(source_ns):
            return
        self._status_cache.append((source_ns, status, time.monotonic()))
        self._try_process()

    def _already_processed(self, source_ns: int) -> bool:
        if source_ns in self._processed_source_set:
            return True
        # Processing is monotonic.  A late older frame must not roll the
        # obstacle stream back after a newer source frame was published.
        return (
            self.last_processed_source_ns is not None and
            source_ns <= self.last_processed_source_ns + _STAMP_TOLERANCE_NS
        )

    def _remember_processed(self, source_ns: int) -> None:
        if source_ns in self._processed_source_set:
            return
        if len(self._processed_source_ns) == self._processed_source_ns.maxlen:
            old = self._processed_source_ns.popleft()
            self._processed_source_set.discard(old)
        self._processed_source_ns.append(source_ns)
        self._processed_source_set.add(source_ns)
        if (self.last_processed_source_ns is None or
                source_ns > self.last_processed_source_ns):
            self.last_processed_source_ns = source_ns

    @staticmethod
    def _closest(
        source_ns: int,
        cache: Iterable[Tuple[int, object, float]],
    ) -> Optional[Tuple[int, object, float]]:
        candidates = [item for item in cache
                      if abs(item[0] - source_ns) <= _STAMP_TOLERANCE_NS]
        if not candidates:
            return None
        return min(candidates, key=lambda item: abs(item[0] - source_ns))

    def _try_process(self) -> None:
        # Process each status in arrival order.  If either cloud is still in
        # flight, leave the status cached for a later callback.
        for source_ns, status, _received in list(self._status_cache):
            if self._already_processed(source_ns):
                self._remove_status(source_ns)
                continue
            pit_item = self._closest(source_ns, self._pit_cache)
            drop_item = self._closest(source_ns, self._dropoff_cache)
            if pit_item is None or drop_item is None:
                continue

            pit_points = self._read_xyz(pit_item[1])
            drop_points = self._read_xyz(drop_item[1])
            if pit_points is None or drop_points is None:
                self._remember_processed(source_ns)
                self._remove_matching(source_ns)
                self._invalidate('invalid_detection_cloud')
                continue
            if not self._status_clouds_are_consistent(
                    status, pit_points, drop_points):
                self._remember_processed(source_ns)
                self._remove_matching(source_ns)
                self._invalidate('status_cloud_mismatch')
                continue

            self._remember_processed(source_ns)
            self._remove_matching(source_ns)
            self._publish_valid_frame(
                status, pit_points, drop_points, pit_item[1], drop_item[1])

    def _remove_status(self, source_ns: int) -> None:
        self._status_cache = deque(
            (item for item in self._status_cache if item[0] != source_ns),
            maxlen=_CACHE_DEPTH)

    def _remove_matching(self, source_ns: int) -> None:
        self._remove_status(source_ns)
        self._pit_cache = deque(
            (item for item in self._pit_cache
             if abs(item[0] - source_ns) > _STAMP_TOLERANCE_NS),
            maxlen=_CACHE_DEPTH)
        self._dropoff_cache = deque(
            (item for item in self._dropoff_cache
             if abs(item[0] - source_ns) > _STAMP_TOLERANCE_NS),
            maxlen=_CACHE_DEPTH)

    @staticmethod
    def _status_clouds_are_consistent(
            status: Dict,
            pit_points: List[Tuple[float, float, float]],
            drop_points: List[Tuple[float, float, float]]) -> bool:
        state = status.get('state')
        try:
            pit_count = int(status.get('pit_count', 0))
            edge_count = int(status.get('edge_count', 0))
        except (TypeError, ValueError):
            return False
        if pit_count < 0 or edge_count < 0:
            return False
        if state == 'observing':
            return (
                pit_count == 0 and edge_count == 0 and
                not pit_points and not drop_points
            )
        if state == 'detected_pothole':
            return (
                pit_count > 0 and bool(pit_points) and
                edge_count == 0 and not drop_points
            )
        if state == 'suspected_dropoff':
            pit_consistent = (
                (pit_count == 0 and not pit_points) or
                (pit_count > 0 and bool(pit_points))
            )
            return edge_count > 0 and bool(drop_points) and pit_consistent
        return False

    def _filter_points(
            self,
            points: Iterable[Tuple[float, float, float]],
    ) -> List[Tuple[float, float, float]]:
        result = []
        for x, y, _z in points:
            if (self._x_min <= x <= self._x_max and
                    self._y_min <= y <= self._y_max):
                result.append((x, y, self._virtual_z))
        return result

    def _publish_valid_frame(
            self,
            status: Dict,
            pit_points: List[Tuple[float, float, float]],
            drop_points: List[Tuple[float, float, float]],
            pit_cloud: PointCloud2,
            drop_cloud: PointCloud2,
    ) -> None:
        if status.get('state') == 'suspected_dropoff':
            source_points = pit_points + drop_points
        else:
            source_points = pit_points
        current_points = self._filter_points(source_points)
        current_header = copy.deepcopy(
            pit_cloud.header if pit_points else drop_cloud.header)

        # A clearing message is the previous actual marking, with its original
        # frame and source stamp.  It is not retimestamped to the current scan.
        clear_header = copy.deepcopy(
            self._last_marking_header if self._last_marking_header is not None
            else current_header)
        self._clearing_pub.publish(
            point_cloud2.create_cloud_xyz32(
                clear_header, self._last_marking_points))
        self._marking_pub.publish(
            point_cloud2.create_cloud_xyz32(current_header, current_points))
        self._last_marking_points = list(current_points)
        self._last_marking_header = current_header
        self._last_complete_monotonic = time.monotonic()
        # Healthy state is reported by the fixed 5 Hz heartbeat.  Faults are
        # additionally published immediately by _invalidate().
        self._set_ready(True)

    def _invalidate(self, reason: str) -> None:
        self._last_invalid_reason = reason
        self._set_ready(False, publish=True)

    def _set_ready(self, ready: bool, *, publish: bool = False) -> None:
        self._ready = bool(ready)
        if publish:
            self._publish_ready()

    def _publish_ready(self) -> None:
        message = Bool()
        message.data = self._ready
        self._ready_pub.publish(message)

    def _health_tick(self) -> None:
        if (
            self._last_complete_monotonic is None or
            time.monotonic() - self._last_complete_monotonic >
            self._health_timeout_sec
        ):
            self._ready = False
        self._publish_ready()


def main(args=None) -> None:
    import rclpy

    rclpy.init(args=args)
    node = None
    try:
        node = PotholeNavBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
