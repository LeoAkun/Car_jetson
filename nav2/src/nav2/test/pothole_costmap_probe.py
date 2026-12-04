"""Manual/integration probe for the standalone pothole costmap test launch.

Run with ``--mode static`` for layer isolation and ray clearing, or
``--mode tf-history`` with ``static_base_tf:=false autostart:=false`` for
recent/expired TF.
The probe publishes only synthetic PointCloud2 and LaserScan messages; it never
starts a controller or vehicle command publisher.
"""

import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster


class CostmapProbe(Node):
    def __init__(self):
        super().__init__('pothole_costmap_probe')
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            # Nav2 ObservationBuffer subscribes with sensor-data QoS.
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.grids = {'local': None, 'global': None}
        self.grid_counts = {'local': 0, 'global': 0}
        self.create_subscription(
            OccupancyGrid, '/local_costmap/costmap',
            lambda msg: self._grid_callback('local', msg), map_qos)
        self.create_subscription(
            OccupancyGrid, '/global_costmap/costmap',
            lambda msg: self._grid_callback('global', msg), map_qos)
        self.marking_pub = self.create_publisher(
            PointCloud2, '/pothole_nav/marking', sensor_qos)
        self.clearing_pub = self.create_publisher(
            PointCloud2, '/pothole_nav/clearing', sensor_qos)
        self.local_scan_pub = self.create_publisher(
            LaserScan, '/laser/scan_merge_laser', sensor_qos)
        self.global_scan_pub = self.create_publisher(
            LaserScan, '/laser/scan_merge_laser_filtered', sensor_qos)
        self.tf_broadcaster = TransformBroadcaster(self)

    def _grid_callback(self, name, message):
        self.grids[name] = message
        self.grid_counts[name] += 1

    def publish_cloud(self, topic, points, stamp=None, repeats=3):
        publisher = (
            self.marking_pub if topic == 'marking' else self.clearing_pub)
        message = None
        for _ in range(repeats):
            message_stamp = stamp or self.get_clock().now().to_msg()
            header = Header(stamp=message_stamp, frame_id='base_link')
            message = point_cloud2.create_cloud_xyz32(header, points)
            publisher.publish(message)
            self.pump(0.05)
        return message

    def publish_scan(self, repeats=3):
        message = LaserScan()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.angle_min = 5.0 * math.pi / 4.0
        message.angle_max = message.angle_min + 0.01
        message.angle_increment = 0.01
        message.time_increment = 0.0
        message.scan_time = 0.05
        message.range_min = 0.05
        message.range_max = 8.0
        message.ranges = [1.0, 1.0]
        message.intensities = [0.0, 0.0]
        for _ in range(repeats):
            message.header.stamp = self.get_clock().now().to_msg()
            self.local_scan_pub.publish(message)
            self.global_scan_pub.publish(message)
            self.pump(0.05)

    def publish_scan_point(self, x, y, repeats=3):
        message = LaserScan()
        message.header.frame_id = 'base_link'
        message.angle_min = math.atan2(y, x)
        message.angle_max = message.angle_min + 0.01
        message.angle_increment = 0.01
        message.time_increment = 0.0
        message.scan_time = 0.05
        message.range_min = 0.05
        message.range_max = 8.0
        distance = math.hypot(x, y)
        message.ranges = [distance, distance]
        message.intensities = [0.0, 0.0]
        for _ in range(repeats):
            message.header.stamp = self.get_clock().now().to_msg()
            self.local_scan_pub.publish(message)
            self.global_scan_pub.publish(message)
            self.pump(0.05)

    def publish_base_tf(self, x, y=0.0, stamp=None):
        if stamp is None:
            stamp = self.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(transform)
        return stamp

    def change_lifecycle_state(self, node_name, transition_id, tf_x=0.0):
        client = self.create_client(
            ChangeState, f'{node_name}/change_state')
        deadline = time.monotonic() + 10.0
        while not client.wait_for_service(timeout_sec=0.1):
            self.publish_base_tf(tf_x)
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.monotonic() >= deadline:
                raise AssertionError(
                    f'lifecycle service unavailable: {node_name}')
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = client.call_async(request)
        while not future.done() and time.monotonic() < deadline:
            self.publish_base_tf(tf_x)
            rclpy.spin_once(self, timeout_sec=0.02)
        if not future.done() or not future.result().success:
            raise AssertionError(
                f'lifecycle transition {transition_id} failed: {node_name}')
        self.destroy_client(client)

    def set_pothole_layer_enabled(self, node_name, enabled):
        client = self.create_client(
            SetParameters, f'{node_name}/set_parameters')
        deadline = time.monotonic() + 10.0
        while not client.wait_for_service(timeout_sec=0.1):
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.monotonic() >= deadline:
                raise AssertionError(
                    f'parameter service unavailable: {node_name}')
        request = SetParameters.Request()
        request.parameters = [Parameter(
            'pothole_layer.enabled', value=enabled).to_parameter_msg()]
        future = client.call_async(request)
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        if not future.done():
            raise AssertionError(
                f'timed out setting pothole layer on {node_name}')
        response = future.result()
        if not response.results or not all(
                result.successful for result in response.results):
            reasons = '; '.join(result.reason for result in response.results)
            raise AssertionError(
                f'failed setting pothole layer on {node_name}: {reasons}')
        self.destroy_client(client)

    def pump(self, duration=0.1, tf_x=None):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if tf_x is not None:
                self.publish_base_tf(tf_x)
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_for(self, predicate, timeout=8.0, message='condition timed out',
                 tf_x=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if tf_x is not None:
                self.publish_base_tf(tf_x)
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError(message)

    def cost(self, name, x, y):
        grid = self.grids[name]
        if grid is None:
            raise AssertionError(f'{name} costmap has not published')
        origin = grid.info.origin.position
        mx = int(math.floor((x - origin.x) / grid.info.resolution))
        my = int(math.floor((y - origin.y) / grid.info.resolution))
        if mx < 0 or my < 0 or mx >= grid.info.width or my >= grid.info.height:
            raise AssertionError(f'({x}, {y}) lies outside {name} costmap')
        return int(grid.data[my * grid.info.width + mx])

    def wait_cost(self, name, x, y, expected, timeout=8.0, tf_x=None):
        self.wait_for(
            lambda: self.cost(name, x, y) == expected,
            timeout=timeout,
            message=(
                f'{name} cost at ({x:.2f}, {y:.2f}) did not become '
                f'{expected}; latest={self.cost(name, x, y)}'
            ),
            tf_x=tf_x,
        )

    def wait_cost_at_least(self, name, x, y, expected, timeout=8.0,
                           tf_x=None):
        self.wait_for(
            lambda: self.cost(name, x, y) >= expected,
            timeout=timeout,
            message=(
                f'{name} cost at ({x:.2f}, {y:.2f}) did not reach '
                f'{expected}; latest={self.cost(name, x, y)}'
            ),
            tf_x=tf_x,
        )

    def assert_lethal_both(self, x, y, timeout=8.0, tf_x=None):
        for name in ('local', 'global'):
            self.wait_cost_at_least(
                name, x, y, 99, timeout=timeout, tf_x=tf_x)

    def publish_and_count_rates(self, duration=2.0):
        before = dict(self.grid_counts)
        self.pump(duration)
        return {
            name: (self.grid_counts[name] - before[name]) / duration
            for name in before
        }


def static_layer_probe(node):
    node.wait_for(
        lambda: all(node.grids.values()),
        timeout=20.0,
        message='both lifecycle costmaps did not become active')

    for name in ('/local_costmap/local_costmap',
                 '/global_costmap/global_costmap'):
        node.set_pothole_layer_enabled(name, True)

    unknown = (1.7, 0.0)
    static_obstacle = (-1.1, 0.5)
    static_obstacle_near_toggle = (1.5, 1.3)
    laser_obstacle_global = (-0.7, -0.7)
    laser_obstacle_local = (-0.725, -0.725)
    laser_obstacle_near_toggle = (0.15, 1.25)
    node.wait_cost('global', *unknown, -1)
    node.wait_cost_at_least('global', *static_obstacle, 99)
    node.wait_cost_at_least('global', *static_obstacle_near_toggle, 99)

    node.publish_scan()
    node.wait_cost_at_least('local', *laser_obstacle_local, 100)
    node.wait_cost_at_least('global', *laser_obstacle_global, 100)
    node.publish_scan_point(*laser_obstacle_near_toggle)
    node.wait_cost_at_least('local', *laser_obstacle_near_toggle, 99)
    node.wait_cost_at_least('global', *laser_obstacle_near_toggle, 99)

    # Two existing pothole-layer cells lie on the same +x clearing ray.
    node.publish_cloud('marking', [
        (0.70, 0.0, 0.08),
        (0.90, 0.0, 0.08),
    ])
    node.assert_lethal_both(0.70, 0.0)
    node.assert_lethal_both(0.90, 0.0)

    # One clearing endpoint traces through both pothole cells and the unknown
    # map cell. The empty current marking leaves no pothole point to rewrite.
    node.publish_cloud('clearing', [(1.90, 0.0, 0.08)])
    node.pump(0.10)
    node.publish_cloud('marking', [])
    node.wait_cost('global', *unknown, -1, timeout=15.0)
    node.wait_cost('global', 0.70, 0.0, 0, timeout=15.0)
    node.wait_cost('global', 0.90, 0.0, 0, timeout=15.0)
    node.wait_cost('local', 0.70, 0.0, 0, timeout=15.0)
    node.wait_cost('local', 0.90, 0.0, 0, timeout=15.0)
    cleared_a = node.cost('global', 0.70, 0.0)
    cleared_b = node.cost('global', 0.90, 0.0)
    node.wait_cost_at_least('global', *static_obstacle, 99)
    node.wait_cost_at_least('global', *static_obstacle_near_toggle, 99)
    node.wait_cost_at_least('local', *laser_obstacle_local, 100)
    node.wait_cost_at_least('global', *laser_obstacle_global, 100)
    node.wait_cost_at_least('local', *laser_obstacle_near_toggle, 99)
    node.wait_cost_at_least('global', *laser_obstacle_near_toggle, 99)

    # With persistence=0 the latest clearing observation is still consumed on
    # each update. A later mark on that ray disappears after the marking source
    # is replaced by an empty cloud, even though no new clearing is published.
    node.publish_cloud('marking', [(1.30, 0.0, 0.08)])
    node.assert_lethal_both(1.30, 0.0)
    node.publish_cloud('marking', [])
    node.wait_cost('global', 1.30, 0.0, 0, timeout=15.0)
    node.wait_cost('local', 1.30, 0.0, 0, timeout=15.0)
    cached_clear_cost = node.cost('global', 1.30, 0.0)

    # Once a clearing ray is active, a fresh marking point outside that ray
    # remains lethal. This does not assert cross-topic delivery ordering.
    node.publish_cloud('clearing', [(0.70, 0.0, 0.08)])
    node.pump(0.10)
    node.publish_cloud('marking', [(1.10, -0.7, 0.08)])
    node.assert_lethal_both(1.10, -0.7)

    rates = node.publish_and_count_rates(2.0)

    # A layer disable must clear its historical marking and inflation locally,
    # without moving the robot or clearing the other costmap layers.
    toggle_point = (1.10, 0.40)
    toggle_inflation_point = (1.40, 0.40)
    node.publish_cloud('marking', [(*toggle_point, 0.08)])
    node.assert_lethal_both(*toggle_point)
    node.wait_for(
        lambda: all(node.cost(name, *toggle_inflation_point) > 0
                    for name in ('local', 'global')),
        timeout=10.0,
        message='pothole inflation did not appear in both costmaps')
    toggle_started = time.monotonic()
    for name in ('/local_costmap/local_costmap',
                 '/global_costmap/global_costmap'):
        node.set_pothole_layer_enabled(name, False)
    for name in ('local', 'global'):
        node.wait_cost(name, *toggle_point, 0, timeout=20.0)
        node.wait_cost(name, *toggle_inflation_point, 0, timeout=20.0)
    toggle_clear_sec = time.monotonic() - toggle_started

    result = {
        'unknown_before': -1,
        'unknown_after_clearing_ray': node.cost('global', *unknown),
        'same_ray_old_pothole_a_after_clearing': cleared_a,
        'same_ray_old_pothole_b_after_clearing': cleared_b,
        'later_marking_on_cached_clearing_ray_after_empty_marking':
            cached_clear_cost,
        'pothole_and_inflation_after_layer_disable': {
            name: {
                'marking': node.cost(name, *toggle_point),
                'inflation': node.cost(name, *toggle_inflation_point),
            }
            for name in ('local', 'global')
        },
        'layer_disable_clear_elapsed_sec': toggle_clear_sec,
        'known_static_obstacle_after': node.cost(
            'global', *static_obstacle),
        'known_static_obstacle_inside_cleared_region_after': node.cost(
            'global', *static_obstacle_near_toggle),
        'laser_obstacle_local_after': node.cost(
            'local', *laser_obstacle_local),
        'laser_obstacle_global_after': node.cost(
            'global', *laser_obstacle_global),
        'laser_obstacle_inside_cleared_region_local_after': node.cost(
            'local', *laser_obstacle_near_toggle),
        'laser_obstacle_inside_cleared_region_global_after': node.cost(
            'global', *laser_obstacle_near_toggle),
        'costmap_publish_hz_during_probe': rates,
    }
    print(json.dumps(result, indent=2))
    assert result['unknown_after_clearing_ray'] == -1
    assert result['same_ray_old_pothole_a_after_clearing'] == 0
    assert result['same_ray_old_pothole_b_after_clearing'] == 0
    assert (
        result['later_marking_on_cached_clearing_ray_after_empty_marking']
        == 0)
    assert result['known_static_obstacle_after'] >= 99
    assert result['known_static_obstacle_inside_cleared_region_after'] >= 99
    assert result['laser_obstacle_local_after'] == 100
    assert result['laser_obstacle_global_after'] == 100
    assert result['laser_obstacle_inside_cleared_region_local_after'] >= 99
    assert result['laser_obstacle_inside_cleared_region_global_after'] >= 99
    assert all(
        costs['marking'] == 0 and costs['inflation'] == 0
        for costs in result['pothole_and_inflation_after_layer_disable'].values())
    if rates['local'] < 16.0:
        print(
            'WARNING: configured local costmap publish rate is 20 Hz, '
            f'but this isolated test host observed {rates["local"]:.1f} Hz.'
        )


def historical_tf_probe(node):
    node.pump(1.0, tf_x=0.0)
    for node_name in ('/map_server',):
        node.change_lifecycle_state(
            node_name, Transition.TRANSITION_CONFIGURE, tf_x=0.0)
        node.change_lifecycle_state(
            node_name, Transition.TRANSITION_ACTIVATE, tf_x=0.0)
    for node_name in (
            '/local_costmap/local_costmap',
            '/global_costmap/global_costmap'):
        node.change_lifecycle_state(
            node_name, Transition.TRANSITION_CONFIGURE, tf_x=0.0)
        node.change_lifecycle_state(
            node_name, Transition.TRANSITION_ACTIVATE, tf_x=0.0)
    node.wait_for(
        lambda: all(node.grids.values()),
        timeout=20.0,
        message='both lifecycle costmaps did not become active', tf_x=0.0)
    for node_name in ('/local_costmap/local_costmap',
                      '/global_costmap/global_costmap'):
        node.set_pothole_layer_enabled(node_name, True)

    old_stamp = node.get_clock().now().to_msg()
    node.publish_cloud('marking', [(1.20, 0.0, 0.08)], old_stamp)
    node.assert_lethal_both(1.20, 0.0, tf_x=0.0)

    # Move the base while retaining a short, valid history in the TF buffer.
    node.pump(1.0, tf_x=0.30)
    node.publish_cloud('clearing', [(1.20, 0.0, 0.08)], old_stamp)
    node.publish_cloud('marking', [])
    node.wait_cost('global', 1.20, 0.0, 0, tf_x=0.30)

    # Mark another old point, then age its TF beyond the default 10 s cache.
    long_gap_stamp = node.get_clock().now().to_msg()
    node.publish_cloud(
        'marking', [(1.20, 0.0, 0.08)], long_gap_stamp)
    old_world_x = 1.50
    node.assert_lethal_both(old_world_x, 0.0, tf_x=0.30)
    node.pump(11.0, tf_x=0.60)

    # The old-time clear cannot be transformed after its TF history expires.
    # The new empty marking replaces the observation but does not erase the
    # already written layer cell, so the obstacle remains until layer reset.
    current_stamp = node.get_clock().now().to_msg()
    node.publish_cloud(
        'clearing', [(1.20, 0.0, 0.08)], long_gap_stamp)
    node.publish_cloud('marking', [], current_stamp)
    node.wait_cost_at_least(
        'global', old_world_x, 0.0, 99, timeout=3.0, tf_x=0.60)
    result = {
        'short_gap_cleared_world_x': 1.20,
        'long_gap_clear_source_stamp': {
            'sec': long_gap_stamp.sec,
            'nanosec': long_gap_stamp.nanosec,
        },
        'long_gap_old_world_x_retained': old_world_x,
        'costmap_cell_after_old_tf_expired': node.cost(
            'global', old_world_x, 0.0),
    }
    print(json.dumps(result, indent=2))
    assert node.cost('global', old_world_x, 0.0) >= 99


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--mode', choices=('static', 'tf-history'), default='static')
    args = parser.parse_args()
    rclpy.init()
    node = CostmapProbe()
    try:
        if args.mode == 'static':
            static_layer_probe(node)
        else:
            historical_tf_probe(node)
    finally:
        # Tear down lifecycle nodes while the probe executor is still alive;
        # this lets the costmap plugin loaders destroy their plugins cleanly.
        for node_name in (
                '/local_costmap/local_costmap',
                '/global_costmap/global_costmap',
                '/map_server'):
            try:
                node.change_lifecycle_state(
                    node_name, Transition.TRANSITION_DEACTIVATE)
            except Exception:
                pass
            try:
                node.change_lifecycle_state(
                    node_name, Transition.TRANSITION_CLEANUP)
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
