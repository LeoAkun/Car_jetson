import math
import threading

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose
from multi_map_navigation.map_odom_authority import MapOdomAuthority
from multi_map_navigation_msgs.msg import (
    LioMapOdomCorrection,
    LocalizationResult,
    LocalizationSession,
)


class FakeLogger:
    def info(self, _message):
        pass

    def warning(self, _message):
        pass

    def error(self, _message):
        pass

    def debug(self, _message):
        pass


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeTime:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    def to_msg(self):
        message = Time()
        message.sec = self.nanoseconds // 1_000_000_000
        message.nanosec = self.nanoseconds % 1_000_000_000
        return message


class FakeClock:
    def __init__(self, nanoseconds):
        self._nanoseconds = nanoseconds

    def now(self):
        return FakeTime(self._nanoseconds)


class FakeBroadcaster:
    def __init__(self):
        self.transforms = []

    def sendTransform(self, transform):
        self.transforms.append(transform)


def make_authority():
    node = MapOdomAuthority.__new__(MapOdomAuthority)
    node._lock = threading.RLock()
    node._active_session_id = ''
    node._active_map_id = ''
    node._session_start_ns = 0
    node._accepted_pose = None
    node._current_map_odom = None
    node._pending_result = None
    node._map_lio_transform = None
    node._target_map_odom = None
    node._active_lio_identity = None
    node._last_correction_epoch = 0
    node._rejected_correction_epochs = set()
    node._dynamic_fault_latched = False
    node._correction_guard_degraded = False
    node._stationary_relocalization_latched = False
    node._correction_guard_reason = ''
    node._footprint_checkers = {}
    node._latest_odom_base = None
    node._vehicle_speed_mps = math.inf
    node._vehicle_status_received_ns = 0
    node._status_state = 'WAITING'
    node._status_reason = 'test'
    node._map_directory = '/tmp'
    node._fault_pub = FakePublisher()
    node._status_pub = FakePublisher()
    node.get_logger = lambda: FakeLogger()
    return node


def make_session(session_id='new-session', map_id='map-a', start=100):
    message = LocalizationSession()
    message.session_id = session_id
    message.map_id = map_id
    message.session_start_ns = start
    message.active = True
    return message


def make_result(session_id='new-session', map_id='map-a', stamp=101):
    message = LocalizationResult()
    message.session_id = session_id
    message.map_id = map_id
    message.success = True
    message.fitness_score = 0.01
    message.first_fitness_score = 0.01
    message.observation_id = 1
    message.confirmation_count = 1
    message.cloud_stamp.sec = stamp // 1_000_000_000
    message.cloud_stamp.nanosec = stamp % 1_000_000_000
    message.pose = Pose()
    message.pose.position.x = 1.0
    message.pose.position.y = 2.0
    message.pose.orientation.w = 1.0
    return message


def make_correction(
        epoch=1, x=0.0, accepted=True, translation_residual=0.0,
        state=None, yaw=0.0, stamp_ns=200):
    message = LioMapOdomCorrection()
    message.instance_id = 'lio-instance'
    message.generation = 7
    message.correction_epoch = epoch
    message.header.stamp.sec = stamp_ns // 1_000_000_000
    message.header.stamp.nanosec = stamp_ns % 1_000_000_000
    message.lio_map_to_odom_target.translation.x = x
    message.lio_map_to_odom_target.rotation.z = math.sin(yaw / 2.0)
    message.lio_map_to_odom_target.rotation.w = math.cos(yaw / 2.0)
    message.translation_residual = translation_residual
    message.state = (
        message.STATE_SMALL_ACCEPTED if state is None else state)
    message.accepted = accepted
    message.reason = 'test'
    return message


def test_old_session_result_cannot_replace_current_transform():
    node = make_authority()
    node.localization_session_callback(make_session())

    node.localization_result_callback(
        make_result(session_id='old-session', stamp=150))

    assert node._accepted_pose is None


def test_cloud_from_before_session_is_rejected():
    node = make_authority()
    node.localization_session_callback(make_session(start=200))

    node.localization_result_callback(make_result(stamp=199))

    assert node._accepted_pose is None


def test_matching_result_becomes_authoritative_pose():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))

    result = make_result(stamp=101)
    node.localization_result_callback(result)

    assert node._accepted_pose is result.pose


def test_new_session_immediately_clears_previous_pose():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node._accepted_pose is not None

    node.localization_session_callback(
        make_session(session_id='next-session', start=300))

    assert node._accepted_pose is None


def test_result_received_first_is_checked_after_session_discovery():
    node = make_authority()
    result = make_result(stamp=101)
    node.localization_result_callback(result)
    assert node._accepted_pose is None

    node.localization_session_callback(make_session(start=100))

    assert node._accepted_pose is result.pose


def test_inactive_current_session_stops_tf_publication():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))

    inactive = make_session(start=100)
    inactive.active = False
    node.localization_session_callback(inactive)

    assert node._accepted_pose is None
    assert node._active_session_id == ''


def test_valid_pose_rejects_non_unit_or_non_finite_quaternion():
    valid = Pose()
    valid.orientation.w = 1.0
    assert MapOdomAuthority._valid_pose(valid)

    invalid = Pose()
    invalid.orientation.w = float('nan')
    assert not MapOdomAuthority._valid_pose(invalid)

    zero = Pose()
    zero.orientation.w = 0.0
    assert not MapOdomAuthority._valid_pose(zero)


def test_hard_fitness_threshold_is_enforced_by_tf_authority():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    result = make_result(stamp=101)
    result.fitness_score = 0.050001

    node.localization_result_callback(result)

    assert node._accepted_pose is None


def test_weak_result_requires_a_newer_independent_observation():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    result = make_result(stamp=300)
    result.fitness_score = 0.02
    result.first_fitness_score = 0.032
    result.confirmation_count = 1

    node.localization_result_callback(result)
    assert node._accepted_pose is None

    result.confirmation_count = 2
    result.observation_id = 2
    result.first_cloud_stamp.sec = 0
    result.first_cloud_stamp.nanosec = 200
    node.localization_result_callback(result)
    assert node._accepted_pose is result.pose


def test_weak_final_score_cannot_hide_behind_strong_first_score():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    result = make_result(stamp=300)
    result.fitness_score = 0.03
    result.first_fitness_score = 0.01
    result.confirmation_count = 1

    node.localization_result_callback(result)

    assert node._accepted_pose is None


def test_first_lio_correction_establishes_map_lio_without_tf_jump():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))

    assert node.lio_correction_callback(make_correction(epoch=2, x=0.3))

    assert node._target_map_odom is None
    assert node._current_map_odom[0][0] == 1.0
    assert node._active_lio_identity == ('lio-instance', 7)


def test_small_next_epoch_becomes_direct_target():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.3))

    assert node.lio_correction_callback(make_correction(epoch=3, x=0.34))

    assert abs(node._target_map_odom[0][0] - 1.04) < 1e-9


def test_publish_transform_applies_target_in_one_step():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.0))
    assert node.lio_correction_callback(make_correction(epoch=3, x=1.0))
    node.get_clock = lambda: FakeClock(1_000_000_000)
    node._candidate_footprint_legal_locked = lambda _target: (True, '')
    node._tf_broadcaster = FakeBroadcaster()

    node.publish_transform()

    assert abs(node._current_map_odom[0][0] - 2.0) < 1e-9
    assert node._target_map_odom is None
    assert abs(
        node._tf_broadcaster.transforms[-1].transform.translation.x - 2.0
    ) < 1e-9


def test_publish_transform_applies_only_the_latest_pending_target():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.0))
    assert node.lio_correction_callback(make_correction(epoch=3, x=0.4))
    assert node.lio_correction_callback(make_correction(epoch=4, x=0.8))
    node.get_clock = lambda: FakeClock(1_000_000_000)
    node._candidate_footprint_legal_locked = lambda _target: (True, '')
    node._tf_broadcaster = FakeBroadcaster()

    node.publish_transform()

    assert abs(node._current_map_odom[0][0] - 1.8) < 1e-9
    assert node._target_map_odom is None


def test_direct_target_is_rejected_when_final_footprint_is_illegal():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.0))
    assert node.lio_correction_callback(make_correction(epoch=3, x=1.0))
    node.get_clock = lambda: FakeClock(1_000_000_000)
    node._candidate_footprint_legal_locked = (
        lambda _target: (False, 'occupied static footprint'))
    node._tf_broadcaster = FakeBroadcaster()

    node.publish_transform()

    assert abs(node._current_map_odom[0][0] - 1.0) < 1e-9
    assert node._target_map_odom is None
    assert node._dynamic_fault_latched
    assert node._fault_pub.messages[-1].data.startswith(
        'MAP_ODOM_CORRECTION_FOOTPRINT_REJECTED:')


def test_accepted_medium_dynamic_correction_becomes_direct_target():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.0))

    correction = make_correction(
        epoch=3, x=0.08, translation_residual=0.08,
        state=LioMapOdomCorrection.STATE_MEDIUM_QUARANTINED)
    assert node.lio_correction_callback(correction)

    assert abs(node._target_map_odom[0][0] - 1.08) < 1e-9
    assert not node._dynamic_fault_latched
    assert not node._fault_pub.messages


def test_cumulative_target_backlog_is_accepted_without_guarding_navigation():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.0))

    assert node.lio_correction_callback(make_correction(
        epoch=19, x=0.3431, translation_residual=0.042856))

    assert abs(node._target_map_odom[0][0] - 1.3431) < 1e-9
    assert not node._correction_guard_degraded
    assert not node._dynamic_fault_latched
    assert not node._fault_pub.messages


def test_rotation_step_over_five_degrees_is_accepted_as_direct_target():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(epoch=2))

    assert node.lio_correction_callback(make_correction(
        epoch=3, yaw=math.radians(5.1)))

    _, rotation, _ = node._planar_transform_distance(
        node._current_map_odom, node._target_map_odom)
    assert abs(rotation - math.radians(5.1)) < 1e-9
    assert not node._correction_guard_degraded
    assert not node._dynamic_fault_latched
    assert not node._fault_pub.messages


def test_correction_older_than_half_second_is_dropped_into_degraded():
    node = make_authority()
    node.get_clock = lambda: FakeClock(1_000_000_000)
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))

    assert not node.lio_correction_callback(make_correction(
        epoch=2, stamp_ns=400_000_000))

    assert node._correction_guard_degraded
    assert node._target_map_odom is None
    assert not node._dynamic_fault_latched
    assert not node._fault_pub.messages
    assert 'age' in node._correction_guard_reason


def test_correction_age_guard_requires_stationary_relocalization():
    node = make_authority()
    node.get_clock = lambda: FakeClock(1_000_000_000)
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert not node.lio_correction_callback(make_correction(
        epoch=2, x=0.31, stamp_ns=400_000_000))
    assert node._correction_guard_degraded

    assert not node.lio_correction_callback(make_correction(
        epoch=3, x=0.05, stamp_ns=1_000_000_000))
    assert not node.lio_correction_callback(make_correction(
        epoch=4, x=0.05, stamp_ns=1_000_000_000))

    assert node._correction_guard_degraded
    assert node._target_map_odom is None
    assert node._stationary_relocalization_latched


def test_guarded_map_odom_only_recovers_from_stationary_relocalization():
    node = make_authority()
    node.get_clock = lambda: FakeClock(1_000_000_000)
    node._candidate_footprint_legal_locked = lambda _target: (True, '')
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(
        epoch=2, x=0.0, stamp_ns=1_000_000_000))
    assert not node.lio_correction_callback(make_correction(
        epoch=3, x=0.31, stamp_ns=400_000_000))

    node._vehicle_speed_mps = 0.2
    node._vehicle_status_received_ns = 1_000_000_000
    node.localization_result_callback(make_result(stamp=201))
    assert node._correction_guard_degraded
    assert node._status_pub.messages[-1].data.startswith(
        'RELOCALIZATION_REQUIRED:')

    node._vehicle_speed_mps = 0.0
    node.localization_result_callback(make_result(stamp=301))
    assert not node._correction_guard_degraded
    assert node._status_pub.messages[-1].data.startswith('ACTIVE:')


def test_fresh_targets_do_not_release_correction_age_guard():
    node = make_authority()
    node.get_clock = lambda: FakeClock(1_000_000_000)
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert not node.lio_correction_callback(make_correction(
        epoch=2, x=1.0, stamp_ns=400_000_000))

    for epoch in (3, 4, 5):
        assert not node.lio_correction_callback(
            make_correction(
                epoch=epoch, x=1.0, stamp_ns=1_000_000_000))

    assert node._correction_guard_degraded
    assert node._target_map_odom is None


def test_large_rejected_correction_fault_is_cleared_by_new_localization():
    node = make_authority()
    node.localization_session_callback(make_session(start=100))
    node.localization_result_callback(make_result(stamp=101))
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.0))

    assert not node.lio_correction_callback(make_correction(
        epoch=3, x=0.31, accepted=False,
        translation_residual=0.31,
        state=LioMapOdomCorrection.STATE_LARGE_REJECTED))
    assert node._dynamic_fault_latched
    assert node._fault_pub.messages

    node.localization_result_callback(make_result(stamp=201))
    assert not node._dynamic_fault_latched
