"""Validate the startup latch and runtime sensor diagnostics."""

from types import SimpleNamespace

from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticStatus
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from tf2_ros import TransformException

from launch_real.sensor_health_monitor import (
    INPUT_TOPICS,
    REQUIRED_CHILD_FRAMES,
    SensorHealthMonitor,
)


def _monitor():
    monitor = SensorHealthMonitor.__new__(SensorHealthMonitor)
    monitor.last_stamp_ns = {}
    monitor.last_valid_monotonic = {}
    monitor.last_invalid_reason = {}
    monitor.advancing_stamp_confirmed = set()
    monitor.ready_latched = False
    monitor.sensor_data_timeout_sec = 1.0
    monitor.ros_now_ns = 10_000_000_000
    monitor.tf_buffer = SimpleNamespace(
        lookup_transform=lambda *_args, **_kwargs: object())
    monitor.ready_messages = []
    monitor.ready_pub = SimpleNamespace(
        publish=monitor.ready_messages.append)
    monitor.diagnostic_messages = []
    monitor.diagnostics_pub = SimpleNamespace(
        publish=monitor.diagnostic_messages.append)
    logger = SimpleNamespace(
        info=lambda *_args, **_kwargs: None,
        warning=lambda *_args, **_kwargs: None,
        error=lambda *_args, **_kwargs: None,
    )
    monitor.get_logger = lambda: logger
    monitor.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(
            nanoseconds=monitor.ros_now_ns,
            to_msg=lambda: Time(
                sec=monitor.ros_now_ns // 1_000_000_000,
                nanosec=monitor.ros_now_ns % 1_000_000_000)))
    return monitor


def _set_all_inputs_current(monitor, now=10.0):
    monitor.last_valid_monotonic = {
        name: now for name in INPUT_TOPICS
    }
    monitor.last_stamp_ns = {
        name: monitor.ros_now_ns for name in INPUT_TOPICS
    }
    monitor.advancing_stamp_confirmed = set(INPUT_TOPICS)


def _missing_tf(*_args, **_kwargs):
    raise TransformException('missing transform')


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


def test_first_message_does_not_confirm_advancing_timestamp(monkeypatch):
    monitor = _monitor()
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 1.0)
    message = LaserScan()
    message.header.stamp.sec = 1
    message.angle_min = -1.0
    message.angle_max = 1.0
    message.angle_increment = 0.1
    message.ranges = [1.0]

    SensorHealthMonitor._scan_callback(monitor, 'scan_front', message)

    assert 'scan_front' not in monitor.advancing_stamp_confirmed


def test_second_advancing_message_confirms_timestamp(monkeypatch):
    monitor = _monitor()
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 1.0)
    message = LaserScan()
    message.header.stamp.sec = 1
    message.angle_min = -1.0
    message.angle_max = 1.0
    message.angle_increment = 0.1
    message.ranges = [1.0]
    SensorHealthMonitor._scan_callback(monitor, 'scan_front', message)

    message.header.stamp.sec = 2
    SensorHealthMonitor._scan_callback(monitor, 'scan_front', message)

    assert 'scan_front' in monitor.advancing_stamp_confirmed


def test_stale_input_blocks_initial_latch(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monitor.last_valid_monotonic['rslidar_pointcloud2'] = 8.0
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is False
    assert monitor.ready_messages[-1].data is False


def test_missing_timestamp_confirmation_blocks_initial_latch(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monitor.advancing_stamp_confirmed.remove('scan_front')
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is False
    assert monitor.ready_messages[-1].data is False


def test_current_inputs_and_tf_latch_readiness(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is True
    assert monitor.ready_messages[-1].data is True


def test_latest_invalid_imu_blocks_initial_latch(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    invalid = Imu()
    invalid.header.stamp.sec = 11
    invalid.angular_velocity.x = float('nan')
    SensorHealthMonitor._imu_callback(monitor, invalid)
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is False
    blockers = monitor._startup_blockers()
    assert sum('latest invalid message' in item for item in blockers) == 1
    assert any('IMU contains non-finite values' in item for item in blockers)


def test_latest_invalid_pointcloud_blocks_initial_latch(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    invalid = PointCloud2()
    invalid.header.stamp.sec = 11
    SensorHealthMonitor._pointcloud_callback(monitor, invalid)
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is False
    assert any(
        'PointCloud2 structure is invalid' in item
        for item in monitor._startup_blockers())


def test_invalid_reason_and_advancing_wait_are_distinct(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monitor.advancing_stamp_confirmed.remove('scan_front')
    monitor.last_invalid_reason['scan_front'] = (
        'header timestamp is not advancing')
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    blockers = monitor._startup_blockers()

    front_blockers = [
        item for item in blockers if item.startswith('/laser/scan_front:')]
    assert front_blockers == [
        '/laser/scan_front: latest invalid message: '
        'header timestamp is not advancing',
        '/laser/scan_front: waiting for a second advancing timestamp',
    ]


def test_fresh_arrival_with_stale_header_blocks_initial_latch(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monitor.last_stamp_ns['rslidar_pointcloud2'] = 8_000_000_000
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is False
    assert any(
        '/rslidar_Pointcloud2: header stamp stale for 2.00s' in item
        for item in monitor._startup_blockers())


def test_fresh_arrival_with_future_header_blocks_initial_latch(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monitor.last_stamp_ns['imu'] = 12_000_000_000
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is False
    assert any(
        '/imu: header stamp is 2.00s in the future' in item
        for item in monitor._startup_blockers())


def test_stale_input_does_not_clear_existing_latch(monkeypatch):
    monitor = _monitor()
    monitor.ready_latched = True
    _set_all_inputs_current(monitor, now=1.0)
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 20.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is True
    assert monitor.ready_messages[-1].data is True
    assert any(
        '/rslidar_Pointcloud2' in reason
        for reason in monitor._diagnostic_reasons())


def test_missing_tf_blocks_initial_latch(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monitor.tf_buffer = SimpleNamespace(lookup_transform=_missing_tf)
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)

    assert monitor.ready_latched is False
    assert monitor.ready_messages[-1].data is False


def test_missing_tf_after_latch_only_warns(monkeypatch):
    monitor = _monitor()
    monitor.ready_latched = True
    _set_all_inputs_current(monitor)
    monitor.tf_buffer = SimpleNamespace(lookup_transform=_missing_tf)
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)
    SensorHealthMonitor._publish_diagnostics(monitor)

    assert monitor.ready_messages[-1].data is True
    status = monitor.diagnostic_messages[-1].status[0]
    assert status.level == DiagnosticStatus.WARN
    values = {value.key: value.value for value in status.values}
    assert values['ready_latched'] == 'true'
    assert values['inputs_currently_healthy'] == 'false'


def test_startup_diagnostics_use_startup_blockers(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monitor.advancing_stamp_confirmed.remove('scan_front')
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_diagnostics(monitor)

    status = monitor.diagnostic_messages[-1].status[0]
    assert status.level == DiagnosticStatus.ERROR
    assert 'waiting for a second advancing timestamp' in status.message
    values = {value.key: value.value for value in status.values}
    assert values['ready_latched'] == 'false'
    assert values['inputs_currently_healthy'] == 'false'


def test_startup_diagnostics_query_each_tf_once(monkeypatch):
    monitor = _monitor()
    _set_all_inputs_current(monitor)
    monitor.advancing_stamp_confirmed.remove('scan_front')
    queried = []
    monitor.tf_buffer = SimpleNamespace(
        lookup_transform=lambda _parent, child, *_args, **_kwargs:
        queried.append(child))
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_diagnostics(monitor)

    assert queried == list(REQUIRED_CHILD_FRAMES)


def test_stale_header_after_latch_only_warns(monkeypatch):
    monitor = _monitor()
    monitor.ready_latched = True
    _set_all_inputs_current(monitor)
    monitor.last_stamp_ns['rslidar_pointcloud2'] = 8_000_000_000
    monkeypatch.setattr(
        'launch_real.sensor_health_monitor.time.monotonic', lambda: 10.0)

    SensorHealthMonitor._publish_ready(monitor)
    SensorHealthMonitor._publish_diagnostics(monitor)

    assert monitor.ready_messages[-1].data is True
    status = monitor.diagnostic_messages[-1].status[0]
    assert status.level == DiagnosticStatus.WARN
    assert 'header stamp stale for 2.00s' in status.message


def test_new_monitor_instance_starts_unlatched():
    first = _monitor()
    first.ready_latched = True

    restarted = _monitor()

    assert restarted.ready_latched is False
