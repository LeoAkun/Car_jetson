"""Unit tests for pairing and safety semantics in the Nav2 bridge."""

import copy
import json
from pathlib import Path
import sys

import pytest
import rclpy
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

import ground.pothole_nav_bridge as bridge_module  # noqa: E402
from ground.pothole_nav_bridge import PotholeNavBridge  # noqa: E402


class CapturedPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(copy.deepcopy(message))

    @property
    def latest(self):
        return self.messages[-1]


class MonotonicClock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


@pytest.fixture
def node(monkeypatch):
    assert not rclpy.ok()
    monkeypatch.setenv('ROS_DOMAIN_ID', '231')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    clock = MonotonicClock()
    monkeypatch.setattr(bridge_module.time, 'monotonic', clock)
    rclpy.init(args=['--ros-args', '--log-level', 'error'])
    value = PotholeNavBridge()
    value._marking_pub = CapturedPublisher()
    value._clearing_pub = CapturedPublisher()
    value._ready_pub = CapturedPublisher()
    yield value, clock
    value.destroy_node()
    rclpy.try_shutdown()


def header(stamp_ns, frame_id='base_link'):
    value = Header()
    value.frame_id = frame_id
    value.stamp.sec = stamp_ns // 1_000_000_000
    value.stamp.nanosec = stamp_ns % 1_000_000_000
    return value


def cloud(stamp_ns, points=(), frame_id='base_link'):
    return point_cloud2.create_cloud_xyz32(
        header(stamp_ns, frame_id), list(points))


def status(stamp_ns, state, *, pit_count=0, edge_count=0,
           rounding_ns=0):
    payload = {
        'state': state,
        'reason': 'test',
        'pit_count': pit_count,
        'edge_count': edge_count,
        'source_stamp_seconds': (stamp_ns + rounding_ns) * 1e-9,
    }
    return String(data=json.dumps(payload))


def send_complete(node, stamp_ns, state, pits=(), dropoffs=(),
                  pit_count=0, edge_count=0, rounding_ns=0,
                  order=('dropoff', 'status', 'pit')):
    messages = {
        'pit': cloud(stamp_ns, pits),
        'dropoff': cloud(stamp_ns, dropoffs),
        'status': status(
            stamp_ns,
            state,
            pit_count=pit_count,
            edge_count=edge_count,
            rounding_ns=rounding_ns,
        ),
    }
    callbacks = {
        'pit': node._pit_callback,
        'dropoff': node._dropoff_callback,
        'status': node._status_callback,
    }
    for name in order:
        callbacks[name](messages[name])
    return messages


def xyz(message):
    rows = point_cloud2.read_points_numpy(
        message, field_names=['x', 'y', 'z'], skip_nans=False)
    return [tuple(float(value) for value in row) for row in rows]


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def test_float_stamp_tolerance_and_duplicate_frame_is_processed_once(node):
    bridge, _clock = node
    source_ns = 12_345_678_901
    messages = send_complete(
        bridge,
        source_ns,
        'detected_pothole',
        pits=[(1.2, -0.1, -0.67)],
        pit_count=1,
        rounding_ns=383,
    )

    assert len(bridge._marking_pub.messages) == 1
    assert len(bridge._clearing_pub.messages) == 1
    assert bridge._ready

    # Repeated messages and a different callback order must not republish the
    # same source frame or update the remembered obstacle.
    bridge._pit_callback(messages['pit'])
    bridge._dropoff_callback(messages['dropoff'])
    bridge._status_callback(messages['status'])
    assert len(bridge._marking_pub.messages) == 1
    assert len(bridge._clearing_pub.messages) == 1


def test_stamp_outside_one_microsecond_does_not_match(node):
    bridge, _clock = node
    source_ns = 5_000_000_000
    bridge._status_callback(status(
        source_ns, 'detected_pothole', pit_count=1, rounding_ns=1_001))
    bridge._pit_callback(cloud(source_ns, [(1.0, 0.0, -0.67)]))
    bridge._dropoff_callback(cloud(source_ns))

    assert not bridge._marking_pub.messages
    assert not bridge._clearing_pub.messages
    assert not bridge._ready


def test_unavailable_is_immediate_and_never_clears_old_obstacle(node):
    bridge, _clock = node
    send_complete(
        bridge,
        1_000_000_000,
        'detected_pothole',
        pits=[(1.0, 0.0, -0.67)],
        pit_count=1,
    )
    output_count = len(bridge._marking_pub.messages)

    # No same-stamp clouds are sent.  Detector timeout messages intentionally
    # have this shape in the real implementation.
    bridge._status_callback(status(1_000_000_000, 'unavailable'))

    assert not bridge._ready
    assert not bridge._ready_pub.latest.data
    assert len(bridge._marking_pub.messages) == output_count
    assert len(bridge._clearing_pub.messages) == output_count


def test_health_timeout_uses_local_monotonic_receive_time(node):
    bridge, clock = node
    # The source stamp is deliberately ancient and must not affect health age.
    send_complete(bridge, 1, 'observing')
    assert bridge._ready
    # Success is reported on the fixed-period heartbeat, not once per detector
    # frame.  Explicit failures still publish false immediately.
    assert not bridge._ready_pub.messages

    clock.now += 0.49
    bridge._health_tick()
    assert bridge._ready_pub.latest.data

    clock.now += 0.02
    bridge._health_tick()
    assert not bridge._ready_pub.latest.data


def test_suspected_dropoff_uses_dropoff_cloud_and_merges_pit_points(node):
    bridge, _clock = node
    send_complete(
        bridge,
        2_000_000_000,
        'suspected_dropoff',
        pits=[(1.1, -0.1, -0.72)],
        dropoffs=[(1.3, 0.2, -0.67)],
        pit_count=1,
        edge_count=1,
    )

    points = xyz(bridge._marking_pub.latest)
    assert len(points) == 2
    assert [point[2] for point in points] == pytest.approx([0.08, 0.08])


@pytest.mark.parametrize('state,pit_count,edge_count', [
    ('detected_pothole', 1, 0),
    ('suspected_dropoff', 0, 1),
])
def test_state_cloud_contradiction_is_immediate_and_does_not_clear(
        node, state, pit_count, edge_count):
    bridge, _clock = node
    send_complete(
        bridge,
        1_000_000_000,
        'detected_pothole',
        pits=[(1.0, 0.0, -0.67)],
        pit_count=1,
    )
    count = len(bridge._marking_pub.messages)

    send_complete(
        bridge,
        2_000_000_000,
        state,
        pit_count=pit_count,
        edge_count=edge_count,
    )

    assert not bridge._ready
    assert len(bridge._marking_pub.messages) == count
    assert len(bridge._clearing_pub.messages) == count


def test_observing_empty_clears_previous_marking_with_original_header(node):
    bridge, _clock = node
    first_stamp = 7_000_000_123
    first_points = [(1.25, -0.07, -0.67)]
    send_complete(
        bridge,
        first_stamp,
        'detected_pothole',
        pits=first_points,
        pit_count=1,
    )
    previous_marking = copy.deepcopy(bridge._marking_pub.latest)

    send_complete(bridge, 8_000_000_456, 'observing')

    clearing = bridge._clearing_pub.latest
    assert clearing.header == previous_marking.header
    assert stamp_ns(clearing) == first_stamp
    assert xyz(clearing) == pytest.approx(xyz(previous_marking))
    assert bridge._marking_pub.latest.width == 0
    assert bridge._ready


def test_nonempty_detection_filtered_outside_roi_is_valid_empty_frame(node):
    bridge, _clock = node
    send_complete(
        bridge,
        1_000_000_000,
        'detected_pothole',
        pits=[(1.0, 0.0, -0.67)],
        pit_count=1,
    )
    send_complete(
        bridge,
        2_000_000_000,
        'detected_pothole',
        pits=[(3.0, 0.0, -0.67)],
        pit_count=1,
    )

    assert bridge._clearing_pub.latest.width == 1
    assert bridge._marking_pub.latest.width == 0
    assert bridge._ready


def test_empty_cloud_without_matching_status_does_not_clear(node):
    bridge, _clock = node
    send_complete(
        bridge,
        1_000_000_000,
        'detected_pothole',
        pits=[(1.0, 0.0, -0.67)],
        pit_count=1,
    )
    count = len(bridge._clearing_pub.messages)

    bridge._pit_callback(cloud(2_000_000_000))
    bridge._dropoff_callback(cloud(2_000_000_000))

    assert len(bridge._clearing_pub.messages) == count
    assert len(bridge._marking_pub.messages) == count


def test_malformed_cloud_fails_ready_without_publishing_or_clearing(node):
    bridge, _clock = node
    send_complete(bridge, 1_000_000_000, 'observing')
    count = len(bridge._clearing_pub.messages)
    broken = cloud(2_000_000_000, [(1.0, 0.0, -0.67)])
    broken.row_step = 0

    bridge._pit_callback(broken)

    assert not bridge._ready
    assert not bridge._ready_pub.latest.data
    assert len(bridge._clearing_pub.messages) == count
    assert len(bridge._marking_pub.messages) == count


def test_late_older_complete_frame_cannot_roll_obstacle_stream_back(node):
    bridge, _clock = node
    send_complete(bridge, 2_000_000_000, 'observing')
    count = len(bridge._marking_pub.messages)

    send_complete(
        bridge,
        1_000_000_000,
        'detected_pothole',
        pits=[(1.0, 0.0, -0.67)],
        pit_count=1,
    )

    assert len(bridge._marking_pub.messages) == count
    assert len(bridge._clearing_pub.messages) == count
