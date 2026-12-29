# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure unit tests for the semantic navigation bridge's graph-free half (R4).

``semantic_nav.py`` wraps rclpy, but the two rules with real content in them --
"copy a ``robot_skills.Pose`` into a ``geometry_msgs/Pose`` field by field" and
"look a location name up in the world document" -- are deliberately pure
functions, unit-testable with no graph, the same split
``omni_base_controller.body_to_wheel`` and
``static_map.occupancy_grid_from_document`` use.

The pose copy is the one that silently ruins a drive if it is wrong: swapping
``z`` and ``w`` (or ``y`` and ``z``) turns a yaw into a pitch, and the base then
drives to a mirrored pose with no error anywhere.  So the test pins each of the
seven components to a *distinct* value -- a copy that dropped or reordered one
cannot pass by symmetry.

The resolution test pins R2: a known name yields the document's pose, an unknown
one yields ``None``, and the refusal names every location (mirroring the store's
wording).
"""

import threading
from types import SimpleNamespace

from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import Pose as RosPose
from robot_nav.semantic_nav import (
    pose_from_robot_pose,
    resolve_location,
    SemanticNavNode,
    unknown_location_error,
    WaitBudget,
)
from robot_skills import Point, Pose, Quaternion
from robot_world import WorldDocument


def _distinct_pose():
    """Return a Pose whose seven components are all distinct (no symmetry pass)."""
    return Pose(
        position=Point(x=1.5, y=-2.25, z=0.75),
        orientation=Quaternion(x=0.1, y=0.2, z=0.3, w=0.9),
    )


def test_pose_from_robot_pose_copies_every_component():
    """Each position/orientation component lands in its own field, unreordered."""
    message = pose_from_robot_pose(_distinct_pose())

    assert isinstance(message, RosPose)
    assert message.position.x == 1.5
    assert message.position.y == -2.25
    assert message.position.z == 0.75
    assert message.orientation.x == 0.1
    assert message.orientation.y == 0.2
    assert message.orientation.z == 0.3
    assert message.orientation.w == 0.9


def test_pose_from_robot_pose_keeps_the_quaternion_convention():
    """A pure yaw about ``z`` stays a yaw (a ``z``/``w`` swap would fail this)."""
    pose = Pose(
        position=Point(0.0, 0.0, 0.0),
        orientation=Quaternion(x=0.0, y=0.0, z=0.7071067811865476, w=0.7071067811865476),
    )
    message = pose_from_robot_pose(pose)
    assert message.orientation.z == 0.7071067811865476
    assert message.orientation.w == 0.7071067811865476
    assert message.orientation.x == 0.0
    assert message.orientation.y == 0.0


def test_pose_from_robot_pose_is_the_identity_for_an_identity_pose():
    """The identity pose copies to the identity message (the common case)."""
    message = pose_from_robot_pose(Pose())
    assert (message.position.x, message.position.y, message.position.z) == (0.0, 0.0, 0.0)
    assert message.orientation.w == 1.0
    assert message.orientation.x == 0.0
    assert message.orientation.y == 0.0
    assert message.orientation.z == 0.0


def test_resolve_location_finds_a_known_location():
    """A known name resolves to the document's own pose."""
    document = WorldDocument(
        locations={'kitchen': Pose.from_xyz(2.0, 0.0, 0.0)},
        start_location='kitchen',
    )
    assert resolve_location(document, 'kitchen') == Pose.from_xyz(2.0, 0.0, 0.0)


def test_resolve_location_returns_none_for_an_unknown_location():
    """An unknown name resolves to ``None`` (the caller builds the refusal)."""
    document = WorldDocument(
        locations={'kitchen': Pose.from_xyz(2.0, 0.0, 0.0)},
        start_location='kitchen',
    )
    assert resolve_location(document, 'attic') is None


def test_unknown_location_error_mirrors_the_store_wording():
    """The refusal names the location and lists the known ones, sorted."""
    document = WorldDocument(
        locations={
            'table': Pose.from_xyz(0.0, 2.0, 0.0),
            'charger': Pose.from_xyz(0.0, 0.0, 0.0),
            'kitchen': Pose.from_xyz(2.0, 0.0, 0.0),
        },
        start_location='charger',
    )
    message = unknown_location_error('attic', document)
    assert message == "unknown location 'attic'; known locations: charger, kitchen, table"


def test_the_shipped_world_resolves_kitchen():
    """Against the real seed scene, ``kitchen`` is the reference pose PR3 drives to."""
    from robot_world import default_seed_document

    document = default_seed_document()
    pose = resolve_location(document, 'kitchen')
    assert pose is not None
    assert pose.position.x == 2.0
    assert pose.position.y == 0.0
    # The message the bridge would send keeps the identity orientation.
    message = pose_from_robot_pose(pose)
    assert message.orientation.w == 1.0


class _FakeTime:

    def __init__(self, ns):
        self.ns = ns

    def __sub__(self, other):
        return SimpleNamespace(nanoseconds=self.ns - other.ns)

    def to_msg(self):
        return RosTime()


class _FakeClock:

    def __init__(self, active=False):
        self.ns = 0
        self.active = active

    def now(self):
        return _FakeTime(self.ns)

    def advance(self, seconds):
        self.ns += int(seconds * 1e9)

    @property
    def ros_time_is_active(self):
        # Match real rclpy Clock.ros_time_is_active (a bool @property).
        return self.active


class _FakeMonotonic:

    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t

    def advance(self, seconds):
        self.t += seconds


def _budget(timeout_s=120.0, use_sim_time=True, clock_active=True):
    clock = _FakeClock(active=clock_active)
    mono = _FakeMonotonic()
    return WaitBudget(clock, timeout_s, use_sim_time, monotonic=mono), clock, mono


def test_wait_budget_measures_sim_seconds_when_sim_time_is_active():
    budget, clock, mono = _budget(timeout_s=120.0)

    # 120 wall seconds pass while sim only advances 50s: must NOT time out.
    mono.advance(120.0)
    clock.advance(50.0)
    assert not budget.expired()

    # Now reach 120 simulated seconds: expires.
    mono.advance(0.0)
    clock.advance(70.0)
    assert budget.expired()


def test_wait_budget_wall_ceiling_stops_a_frozen_sim_clock():
    budget, clock, mono = _budget(timeout_s=10.0)
    # Ceiling = 10 * 3 + 30 = 60 wall seconds; clock stays frozen at 0.
    mono.advance(30.0)
    assert not budget.expired()
    mono.advance(31.0)
    assert budget.expired()
    assert 'wall elapsed 61.0s' in budget.timeout_reason()


def test_wait_budget_supports_legacy_method_style_ros_time_active():
    """Duck-typed clocks exposing ``ros_time_is_active()`` method also work."""
    class _MethodClock:
        def __init__(self):
            self.ns = 0
            self.t = _FakeTime(0)

        def now(self):
            return self.t

        def ros_time_is_active(self):
            return True

    clock = _MethodClock()
    mono = _FakeMonotonic()
    budget = WaitBudget(clock, 20.0, True, monotonic=mono)
    mono.advance(30.0)
    assert not budget.expired()
    clock.t = _FakeTime(21 * 10**9)
    assert budget.expired()


def test_wait_budget_uses_wall_clock_without_active_sim_time():
    # use_sim_time=False: plain wall budget regardless of clock advances.
    budget, clock, mono = _budget(timeout_s=20.0, use_sim_time=False)
    clock.advance(500.0)
    assert not budget.expired()
    mono.advance(20.1)
    assert budget.expired()

    # use_sim_time=True but sim clock inactive: falls back to wall budget.
    budget2, _, mono2 = _budget(
        timeout_s=20.0, use_sim_time=True, clock_active=False)
    mono2.advance(20.1)
    assert budget2.expired()


def _drive_node_stub(wait_results, send_future=None):
    results = iter(wait_results)

    def _fake_wait(predicate, what, timeout):
        return next(results)

    clock = _FakeClock(active=True)
    client = SimpleNamespace(
        server_is_ready=lambda: True,
        send_goal_async=lambda goal: send_future,
    )
    return SimpleNamespace(
        _wait_for=_fake_wait,
        _navigate_client=client,
        _navigate_action='/navigate_to_pose',
        get_clock=lambda: clock,
    ), client


def test_drive_to_cancels_nav2_goal_when_result_times_out():
    cancels = []
    goal_handle = SimpleNamespace(
        accepted=True,
        get_result_async=lambda: SimpleNamespace(done=lambda: False),
        cancel_goal_async=lambda: cancels.append('goal_cancel'),
    )
    send_future = SimpleNamespace(result=lambda: goal_handle)
    node, _ = _drive_node_stub(
        [True, True, False], send_future=send_future)

    ok, message = SemanticNavNode._drive_to(node, RosPose(), 120.0)

    assert not ok
    assert '120' in message
    assert cancels == ['goal_cancel']


def test_drive_to_cancels_send_future_when_accept_times_out():
    cancels = []
    send_future = SimpleNamespace(
        cancel=lambda: cancels.append('send_cancel'))
    node, _ = _drive_node_stub(
        [True, False], send_future=send_future)

    ok, message = SemanticNavNode._drive_to(node, RosPose(), 120.0)

    assert not ok
    assert 'accept' in message
    assert cancels == ['send_cancel']


def test_record_arrival_cancels_world_write_future_on_timeout():
    cancels = []
    future = SimpleNamespace(cancel=lambda: cancels.append('write_cancel'))
    results = iter([True, False])
    client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: future,
    )
    node = SimpleNamespace(
        _wait_for=lambda predicate, what, timeout: next(results),
        _set_start_client=client,
        _set_start_service='/world_query/set_start_location',
    )

    error = SemanticNavNode._record_arrival(node, 'kitchen', 30.0)

    assert 'did not answer' in error
    assert cancels == ['write_cancel']


def test_execute_internal_exception_returns_nonempty_reason():
    calls = []
    logs = []
    handle = SimpleNamespace(
        request=SimpleNamespace(location='kitchen'),
        abort=lambda: calls.append('abort'),
        succeed=lambda: calls.append('succeed'),
    )
    node = SimpleNamespace(
        _goal_lock=threading.Lock(),
        _execute_inner=lambda gh, res: (_ for _ in ()).throw(
            RuntimeError('boom inside bridge')),
        get_logger=lambda: SimpleNamespace(error=lambda msg: logs.append(msg)),
    )

    result = SemanticNavNode._execute(node, handle)

    assert result.success is False
    assert 'RuntimeError' in result.error and 'boom inside bridge' in result.error
    assert calls == ['abort'] and 'succeed' not in calls
    assert logs and 'Traceback' in logs[0]


def _nav_goal_handle(location='kitchen'):
    calls = []
    handle = SimpleNamespace(
        request=SimpleNamespace(location=location),
        abort=lambda: calls.append('abort'),
        succeed=lambda: calls.append('succeed'),
    )
    return handle, calls


def test_semantic_nav_rejects_second_goal_as_busy_without_calling_nav():
    lock = threading.Lock()
    lock.acquire()
    try:
        handle, calls = _nav_goal_handle('kitchen')
        node = SimpleNamespace(_goal_lock=lock)
        result = SemanticNavNode._execute(node, handle)
        assert result.success is False
        assert 'busy' in result.error
        assert calls == ['abort']
        assert lock.locked()
    finally:
        lock.release()
    assert not lock.locked()


def test_semantic_nav_busy_lock_released_on_success_and_exception():
    import threading
    from robot_skills import Pose

    lock = threading.Lock()
    handle, calls = _nav_goal_handle('kitchen')
    document = SimpleNamespace(locations={'kitchen': Pose()})

    node = SimpleNamespace(
        _goal_lock=lock,
        get_parameter=lambda name: SimpleNamespace(
            get_parameter_value=lambda: SimpleNamespace(double_value=1.0)),
        get_logger=lambda: SimpleNamespace(error=lambda msg: None),
        _read_world=lambda timeout: document,
        _drive_to=lambda pose, timeout: (True, 4),
        _record_arrival=lambda location, timeout: '',
    )
    node._execute_inner = lambda gh, res: SemanticNavNode._execute_inner(
        node, gh, res)
    result = SemanticNavNode._execute(node, handle)
    assert result.success is True
    assert calls == ['succeed']
    assert not lock.locked()

    def _boom(pose, timeout):
        raise RuntimeError('simulated drive crash')

    node._drive_to = _boom
    result2 = SemanticNavNode._execute(node, handle)
    assert result2.success is False
    assert 'simulated drive crash' in result2.error
    assert not lock.locked()
