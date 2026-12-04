"""Validate the O(1) message checks used by the sensor heartbeat."""

from types import SimpleNamespace

from sensor_msgs.msg import LaserScan, PointCloud2

from launch_real.sensor_health_monitor import SensorHealthMonitor


def _monitor():
    monitor = SensorHealthMonitor.__new__(SensorHealthMonitor)
    monitor.last_stamp_ns = {}
    monitor.last_valid_monotonic = {}
    monitor.last_invalid_reason = {}
    monitor.sensor_data_timeout_sec = 1.0
    monitor.tf_buffer = SimpleNamespace(
        lookup_transform=lambda *_args, **_kwargs: object())
    return monitor


def test_pointcloud_allows_row_padding(monkeypatch):
    monitor = _monitor()
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 4.0)
    message = PointCloud2()
    message.header.stamp.sec = 1
    message.width = 2
    message.height = 2
    message.point_step = 16
    message.row_step = 40
    message.data = bytes(80)

    SensorHealthMonitor._pointcloud_callback(monitor, message)

    assert monitor.last_valid_monotonic['rslidar_pointcloud2'] == 4.0


def test_scan_does_not_reject_inf_or_nan_ranges(monkeypatch):
    monitor = _monitor()
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 5.0)
    message = LaserScan()
    message.header.stamp.sec = 1
    message.angle_min = -1.0
    message.angle_max = 1.0
    message.angle_increment = 0.1
    message.ranges = [float('inf'), float('nan')]

    SensorHealthMonitor._scan_callback(monitor, 'scan_front', message)

    assert monitor.last_valid_monotonic['scan_front'] == 5.0


def test_non_advancing_stamp_does_not_refresh_last_valid_time(monkeypatch):
    monitor = _monitor()
    values = iter([1.0, 2.0])
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic',
        lambda: next(values))
    message = LaserScan()
    message.header.stamp.sec = 1
    message.angle_min = -1.0
    message.angle_max = 1.0
    message.angle_increment = 0.1
    message.ranges = [1.0]

    SensorHealthMonitor._scan_callback(monitor, 'scan_front', message)
    SensorHealthMonitor._scan_callback(monitor, 'scan_front', message)

    assert monitor.last_valid_monotonic['scan_front'] == 1.0
    assert 'not advancing' in monitor.last_invalid_reason['scan_front']
