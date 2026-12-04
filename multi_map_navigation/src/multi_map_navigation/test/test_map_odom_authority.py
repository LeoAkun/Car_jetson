import math
import threading

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose
import multi_map_navigation.map_odom_authority as authority_module
from multi_map_navigation.map_odom_authority import MapOdomAuthority
from multi_map_navigation_msgs.msg import (
    LioMapOdomCorrection,
    LocalizationResult,
    LocalizationSession,
    StaticMapConstraint,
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
    node._latest_map_lio = None
    node._latest_lio_map_odom = None
    node._minimum_constraint_stamp_ns = 0
    node._last_static_constraint_stamp_ns = 0
    node._fixed_map_odom_z = 0.0
    node._last_filter_time_ns = 0
    node._map_odom_smoothing_tau_sec = 2.0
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
    node._tf_broadcaster = FakeBroadcaster()
    node.get_clock = lambda: FakeClock(1_000_000_000)
    node.get_logger = lambda: FakeLogger()
    return node


def make_session(session_id='new-session', map_id='map-a', start=100):
    message = LocalizationSession()
    message.session_id = session_id
    message.map_id = map_id
    message.session_start_ns = start
    message.active = True
    return message


def make_result(
        session_id='new-session', map_id='map-a', stamp=101,
        x=1.0, y=2.0, z=0.0, yaw=0.0):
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
    message.pose.position.x = x
    message.pose.position.y = y
    message.pose.position.z = z
    message.pose.orientation.z = math.sin(yaw / 2.0)
    message.pose.orientation.w = math.cos(yaw / 2.0)
    return message


def make_correction(
        epoch=1, x=0.0, accepted=True, state=None, yaw=0.0,
        stamp_ns=200, instance_id='lio-instance', generation=7):
    message = LioMapOdomCorrection()
    message.instance_id = instance_id
    message.generation = generation
    message.correction_epoch = epoch
    message.header.stamp.sec = stamp_ns // 1_000_000_000
    message.header.stamp.nanosec = stamp_ns % 1_000_000_000
    message.lio_map_to_odom_target.translation.x = x
    message.lio_map_to_odom_target.rotation.z = math.sin(yaw / 2.0)
    message.lio_map_to_odom_target.rotation.w = math.cos(yaw / 2.0)
    message.state = (
        message.STATE_SMALL_ACCEPTED if state is None else state)
    message.accepted = accepted
    message.reason = 'test'
    return message


def make_constraint(
        stamp_ns=300, x=0.0, yaw=0.0, session_id='new-session',
        map_id='map-a', instance_id='lio-instance', generation=7,
        fitness=0.01):
    message = StaticMapConstraint()
    message.header.stamp.sec = stamp_ns // 1_000_000_000
    message.header.stamp.nanosec = stamp_ns % 1_000_000_000
    message.session_id = session_id
    message.map_id = map_id
    message.instance_id = instance_id
    message.generation = generation
    message.map_to_lio_map.translation.x = x
    message.map_to_lio_map.rotation.z = math.sin(yaw / 2.0)
    message.map_to_lio_map.rotation.w = math.cos(yaw / 2.0)
    message.fitness_score = fitness
    return message


def activate(node, result=None):
    node.localization_session_callback(make_session())
    node.localization_result_callback(result or make_result())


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


def test_matching_result_is_planarized_and_becomes_authoritative():
    node = make_authority()
    node.localization_session_callback(make_session())
    result = make_result(stamp=101, z=1.25, yaw=0.4)
    node.localization_result_callback(result)
    assert node._accepted_pose is result.pose
    assert node._current_map_odom[0] == (1.0, 2.0, 1.25)
    assert node._current_map_odom[1][0] == 0.0
    assert node._current_map_odom[1][1] == 0.0


def test_result_received_first_is_checked_after_session_discovery():
    node = make_authority()
    result = make_result(stamp=101)
    node.localization_result_callback(result)
    assert node._accepted_pose is None
    node.localization_session_callback(make_session())
    assert node._accepted_pose is result.pose


def test_new_or_inactive_session_clears_transform_and_constraints():
    node = make_authority()
    activate(node)
    assert node.lio_correction_callback(make_correction(epoch=2))
    assert node.static_constraint_callback(make_constraint())

    node.localization_session_callback(
        make_session(session_id='next-session', start=500))
    assert node._accepted_pose is None
    assert node._current_map_odom is None
    assert node._latest_map_lio is None
    assert node._latest_lio_map_odom is None
    assert node._active_lio_identity is None

    inactive = make_session(session_id='next-session', start=500)
    inactive.active = False
    node.localization_session_callback(inactive)
    assert node._active_session_id == ''


def test_hard_fitness_threshold_is_enforced_by_tf_authority():
    node = make_authority()
    node.localization_session_callback(make_session())
    result = make_result()
    result.fitness_score = 0.050001
    node.localization_result_callback(result)
    assert node._accepted_pose is None


def test_weak_result_requires_a_newer_independent_observation():
    node = make_authority()
    node.localization_session_callback(make_session())
    result = make_result(stamp=300)
    result.first_fitness_score = 0.032
    node.localization_result_callback(result)
    assert node._accepted_pose is None

    result.confirmation_count = 2
    result.observation_id = 2
    result.first_cloud_stamp.nanosec = 200
    node.localization_result_callback(result)
    assert node._accepted_pose is result.pose


def test_first_correction_bootstraps_b_without_changing_map_odom():
    node = make_authority()
    activate(node)
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.3))
    assert node._latest_map_lio is not None
    assert node._latest_lio_map_odom is not None
    assert node._current_map_odom[0][0] == 1.0
    target = authority_module._compose_transform(
        node._latest_map_lio, node._latest_lio_map_odom)
    assert abs(target[0][0] - 1.0) < 1e-9
    assert node._active_lio_identity == ('lio-instance', 7)


def test_static_constraint_can_bind_identity_before_correction():
    node = make_authority()
    activate(node)
    assert node.static_constraint_callback(make_constraint(x=0.5))
    assert node._active_lio_identity == ('lio-instance', 7)
    assert node._latest_map_lio[0][0] == 0.5
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.2))


def test_static_constraint_does_not_apply_second_fitness_gate():
    node = make_authority()
    activate(node)
    assert node.static_constraint_callback(make_constraint(fitness=0.5))


def test_constraints_require_current_session_map_identity_and_new_stamp():
    node = make_authority()
    activate(node)
    assert node.static_constraint_callback(make_constraint(stamp_ns=300))
    first_b = node._latest_map_lio
    assert not node.static_constraint_callback(
        make_constraint(stamp_ns=301, session_id='old-session'))
    assert not node.static_constraint_callback(
        make_constraint(stamp_ns=301, map_id='map-b'))
    assert not node.static_constraint_callback(
        make_constraint(stamp_ns=301, instance_id='other-lio'))
    assert not node.static_constraint_callback(make_constraint(stamp_ns=299))
    assert node._latest_map_lio == first_b
    assert node.static_constraint_callback(make_constraint(stamp_ns=302, x=1.0))


def test_result_stamp_is_strict_lower_bound_for_b_and_c():
    node = make_authority()
    activate(node, make_result(stamp=500))
    assert not node.lio_correction_callback(
        make_correction(epoch=2, stamp_ns=500))
    assert not node.static_constraint_callback(make_constraint(stamp_ns=500))
    assert node.lio_correction_callback(
        make_correction(epoch=2, stamp_ns=501))
    assert node.static_constraint_callback(make_constraint(stamp_ns=502))


def test_old_correction_age_is_not_a_continuous_path_gate():
    node = make_authority()
    activate(node)
    node.get_clock = lambda: FakeClock(20_000_000_000)
    assert node.lio_correction_callback(
        make_correction(epoch=2, stamp_ns=200))
    assert not node._correction_guard_degraded


def test_rejected_correction_reports_fault_but_does_not_latch_path():
    node = make_authority()
    activate(node)
    rejected = make_correction(
        epoch=2, accepted=False,
        state=LioMapOdomCorrection.STATE_LARGE_REJECTED)
    assert not node.lio_correction_callback(rejected)
    assert node._fault_pub.messages[-1].data.startswith(
        'MAP_ODOM_CORRECTION_REJECTED:')
    assert not node._dynamic_fault_latched
    assert node.lio_correction_callback(make_correction(epoch=3, x=0.2))
    assert node.static_constraint_callback(make_constraint(stamp_ns=301, x=0.8))


def test_invalid_correction_reports_fault_but_later_valid_c_is_accepted():
    node = make_authority()
    activate(node)
    invalid = make_correction(epoch=2)
    invalid.lio_map_to_odom_target.translation.x = float('nan')
    assert not node.lio_correction_callback(invalid)
    assert node._fault_pub.messages[-1].data.startswith(
        'MAP_ODOM_CORRECTION_INVALID:')
    assert node.lio_correction_callback(make_correction(epoch=3, x=0.2))


def test_explicit_relocalization_clears_b_c_but_preserves_identity_and_epoch():
    node = make_authority()
    activate(node)
    assert node.lio_correction_callback(
        make_correction(epoch=9, stamp_ns=200))
    assert node.static_constraint_callback(make_constraint(stamp_ns=300))

    node.localization_result_callback(make_result(stamp=400, x=5.0))
    assert node._current_map_odom[0][0] == 5.0
    assert node._latest_map_lio is None
    assert node._latest_lio_map_odom is None
    assert node._minimum_constraint_stamp_ns == 400
    assert node._active_lio_identity == ('lio-instance', 7)
    assert node._last_correction_epoch == 9
    assert not node.lio_correction_callback(
        make_correction(epoch=9, stamp_ns=401))
    assert node.lio_correction_callback(
        make_correction(epoch=10, stamp_ns=401))


def test_filter_first_cycle_has_zero_dt_and_time_advances_without_b_c(monkeypatch):
    node = make_authority()
    activate(node)
    times = iter((1_000_000_000, 2_000_000_000))
    monkeypatch.setattr(authority_module.time, 'monotonic_ns', lambda: next(times))

    node.publish_transform()
    assert node._last_filter_time_ns == 1_000_000_000
    assert node._current_map_odom[0][0] == 1.0
    node.publish_transform()
    assert node._last_filter_time_ns == 2_000_000_000
    assert node._current_map_odom[0][0] == 1.0


def test_final_map_odom_is_smoothed_instead_of_applied_in_one_step(monkeypatch):
    node = make_authority()
    activate(node)
    assert node.lio_correction_callback(make_correction(epoch=2, x=0.0))
    assert node.static_constraint_callback(make_constraint(x=2.0))
    times = iter((1_000_000_000, 3_000_000_000))
    monkeypatch.setattr(authority_module.time, 'monotonic_ns', lambda: next(times))

    node.publish_transform()
    assert node._current_map_odom[0][0] == 1.0
    node.publish_transform()
    alpha = 1.0 - math.exp(-1.0)
    assert abs(node._current_map_odom[0][0] - (1.0 + alpha)) < 1e-9
    assert node._current_map_odom[0][0] < 2.0


def test_se2_interpolation_uses_shortest_yaw_across_pi():
    current = (
        (0.0, 0.0, 0.0),
        MapOdomAuthority._yaw_quaternion(math.radians(179.0)),
    )
    target = (
        (0.0, 0.0, 0.0),
        MapOdomAuthority._yaw_quaternion(math.radians(-179.0)),
    )
    halfway = MapOdomAuthority._se2_interpolate(
        current, target, 0.5, 0.0)
    halfway_yaw = MapOdomAuthority._yaw_from_quaternion(halfway[1])
    assert abs(abs(halfway_yaw) - math.pi) < 1e-9


def test_continuous_output_keeps_fixed_z_and_zero_roll_pitch(monkeypatch):
    node = make_authority()
    activate(node, make_result(z=1.5))
    assert node.lio_correction_callback(make_correction(epoch=2))
    constraint = make_constraint(x=2.0, yaw=0.3)
    constraint.map_to_lio_map.translation.z = 4.0
    constraint.map_to_lio_map.rotation.x = 0.2
    constraint.map_to_lio_map.rotation.w = math.sqrt(1.0 - 0.2 * 0.2)
    assert node.static_constraint_callback(constraint)
    node._last_filter_time_ns = 1_000_000_000
    monkeypatch.setattr(
        authority_module.time, 'monotonic_ns', lambda: 3_000_000_000)
    node.publish_transform()
    assert node._current_map_odom[0][2] == 1.5
    assert node._current_map_odom[1][0] == 0.0
    assert node._current_map_odom[1][1] == 0.0


def test_guarded_explicit_relocalization_still_requires_stopped_vehicle():
    node = make_authority()
    activate(node)
    node._correction_guard_degraded = True
    node._stationary_relocalization_latched = True
    node._vehicle_speed_mps = 0.2
    node._vehicle_status_received_ns = 1_000_000_000
    node._candidate_footprint_legal_locked = lambda _target: (True, '')

    node.localization_result_callback(make_result(stamp=201, x=3.0))
    assert node._current_map_odom[0][0] == 1.0
    assert node._status_pub.messages[-1].data.startswith(
        'RELOCALIZATION_REQUIRED:')

    node._vehicle_speed_mps = 0.0
    node.localization_result_callback(make_result(stamp=202, x=3.0))
    assert node._current_map_odom[0][0] == 3.0
    assert not node._correction_guard_degraded


def test_guarded_explicit_relocalization_keeps_footprint_gate():
    node = make_authority()
    activate(node)
    node._correction_guard_degraded = True
    node._stationary_relocalization_latched = True
    node._vehicle_speed_mps = 0.0
    node._vehicle_status_received_ns = 1_000_000_000
    node._candidate_footprint_legal_locked = (
        lambda _target: (False, 'occupied static footprint'))

    node.localization_result_callback(make_result(stamp=201, x=3.0))
    assert node._current_map_odom[0][0] == 1.0
    assert node._status_pub.messages[-1].data.startswith(
        'RELOCALIZATION_REQUIRED:')
