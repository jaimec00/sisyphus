# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""PR2 — the base DRIVES under wheel commands (issue #124).

This is PR2's integration claim (RULING 6), **re-scoped to the open-loop
claim**.  It composes the full bringup -- the sim/control stack, the world query
service, and the whole Nav2 layer (localization + planning + the omni
``/cmd_vel`` bridge) -- via the *shipped* ``mujoco.launch.py`` on a ROS domain
of its own, and then:

1. waits for the navigation stack to come up (``bt_navigator`` ACTIVE, the
   ``/odom`` + ``/map`` topics live, ``controller_server`` ACTIVE, and the
   ``base_velocity_controller`` accepting commands) -- proving the full stack
   composes cleanly;
2. publishes a body ``geometry_msgs/Twist`` **directly** on ``/cmd_vel`` and
   asserts the ground-truth base pose (``GetBodyState('base_link')``) moves in
   the **commanded direction**: pure ``+vx`` translates the base ``+x``
   (and holds ``|yaw|`` small), pure ``+wz`` rotates the base ``+yaw`` (the
   sign-split fix).

The claim here is **open-loop direction only** — NOT speed.  Since #125 the sim
models the omniwheels with **rim rollers**, so the wheel/floor contact no longer
scrubs and the base delivers the commanded speed (~1.0×, measured in
``docs/features/rim-roller-omniwheel/implementation.md``); the direction claim
stays deliberately minimal (direction, not speed), while the closed-loop
``NavigateToPose`` acceptance is covered by the closed-loop test later in this
file.  Nav2 is still brought fully up here — no goal is sent, so the controller
/ smoother stay quiet and the direct ``/cmd_vel`` publication is
uncontested — because keeping it up proves the stack composes.

It lives in ``robot_bringup`` for the same reason PR1's acceptance does: it
composes the bringup (``robot_bringup`` already ``exec_depend``s ``robot_nav``,
so the reverse ``test_depend`` would be a colcon cycle) and it shells out to
``ros2 launch robot_bringup ...``.  ROS imports are lazy, inside the test.

The test is *conditional* like ``test_joint_command_moves_sim_state``: without
the source-built ``mujoco_ros2_control`` (D33) the sim cannot spawn, so the test
skips with the build command rather than failing on an uninstalled dependency.
"""
import math
import os
import re
import signal
import subprocess
import tempfile
import threading
import time

import pytest
from test_mujoco_launch import SingleFlight

# Full Nav2 + MuJoCo drive. Deselected by `pixi run test`; run with
# `pixi run test-nightly`.
pytestmark = pytest.mark.nightly

#: A base ROS domain of this suite's own (121 is PR1's nav test in this
#: package, 122 the mujoco launch test, 123 the tf tree test).  Each drive
#: session gets its **own** domain (base + its index) so the two launches in
#: this process never share a FastDDS shared-memory port namespace -- see
#: ``_drive_probe`` and the shm-cleanup note below.
NAV2_DOMAIN_ID = 124
#: How long the whole sim + Nav2 stack gets to come up and answer.
LAUNCH_READY_TIMEOUT_S = 120.0
#: Bringup attempts per probe.  The Nav2 lifecycle manager can hit a transient
#: DDS-discovery race on a loaded host ("bt_navigator/get_state ...
#: async_send_request failed" -> "Aborting bringup"); it does not retry, so the
#: probe relaunches on a fresh domain.  A real defect still fails every attempt.
_BRINGUP_ATTEMPTS = 3
#: Pure +vx drive check: commanded 0.3 m/s, held for this long.
VX_DRIVE_S = 5.0
VX_COMMAND = 0.3
#: Pure +wz rotation check: commanded 0.6 rad/s, held for this long.
WZ_DRIVE_S = 8.0
WZ_COMMAND = 0.6
#: Open-loop DIRECTION thresholds (not speed).  These assert only that the base
#: moves in the commanded direction, a deliberately minimal claim (no speed
#: bound either way); the response is still only reproducible from a **fresh**
#: sim (a second command in the same session slips), so each probe gets its own
#: session.  Thresholds keep comfortable margin against the sign/direction and
#: assert no teleport: require an intermediate pose en route.
MIN_VX_DX = 0.15
MIN_WZ_DYAWM = 0.5
#: When driving +x the base may yaw somewhat (a residual lateral/roller-passing
#: effect, a #125 NOTE-level residual); assert only that it stays under a
#: quarter turn, i.e. the base is clearly translating rather than spinning in
#: place.  This is a direction check, not a heading-hold check (heading control
#: is the closed-loop test's claim).
MAX_VX_YAWR = 1.4
MIN_INTERMEDIATE_DELTA = 0.10

#: Closed-loop ``NavigateToPose`` acceptance (issue #125, RULING 8).  The goal
#: pose is chosen to exercise the **lateral (vy) + rotational (wz)** channels:
#: it is *not* straight ahead of the start (which would be reachable with a pure
#: ``vx`` plan), so the controller must use the freed lateral channel, and it
#: carries a nonzero yaw.  The start is the charger at the origin, heading +x.
GOAL_X = 0.60
GOAL_Y = -0.45
GOAL_YAW = -1.0
#: The Nav2 goal checker tolerances this test holds the base to (nav2.yaml
#: ``general_goal_checker``): the acceptance is *convergence within them*.
GOAL_XY_TOLERANCE = 0.10
GOAL_YAW_TOLERANCE = 0.15
#: The base must settle (stop moving) after the goal before the assertion, so a
#: still-transiting base is not measured: waits for the pose to hold still.
SETTLE_PERIOD_S = 1.0
#: How long the whole NavigateToPose goal gets to converge.
GOAL_TIMEOUT_S = 120.0

#: The **direction** regression check for #127 (the re-scoped closed-loop claim).
#: The bug drove the base *backwards*: under a trivially straight-ahead, un-yawed
#: +x goal MPPI pinned ``vx`` at its reverse limit and the base ended at
#: x ~= -3.3 m.  The fix (the vendored XSIMD-off ``nav2_mppi_controller`` plus the
#: two ``nav2.yaml`` values) makes the base drive **forward** instead.  A straight
#: +x goal measured dx = +0.62 .. +1.11 across 5 runs, while the bug measured
#: dx ~= -3.3, so this threshold cleanly separates forward from backwards.
#:
#: This asserts DIRECTION only -- deliberately NOT ``succeeded`` / xy-convergence
#: / yaw-convergence.  Full closed-loop convergence is NOT reliable yet (~8 %: 1/12
#: standalone probes, 0/3 pytest invocations; red-team ruling R2) and is deferred
#: to the follow-ups (MPPI convergence tuning; the vx rim-roller plant slip).
MIN_FORWARD_DX = 0.30
#: The straight +x goal the direction regression uses (goal yaw 0.0 = no turn):
#: it is the #127 repro -- trivially reachable by a pure ``vx`` plan, so a
#: *backwards* drive is unambiguously the bug.  The lateral goal constants above
#: stay for the (deferred) full-convergence follow-up.
STRAIGHT_GOAL_X = 1.0
STRAIGHT_GOAL_Y = 0.0
STRAIGHT_GOAL_YAW = 0.0


def _require_tool(name):
    """Return the path to an executable on PATH, failing loudly if absent."""
    import shutil
    path = shutil.which(name)
    assert path is not None, (
        '%s is not on PATH; pin it in pixi.toml / package.xml and run inside '
        '`pixi run`.' % name)
    return path


def _have_package(pkg):
    """Return True iff ``pkg`` is registered in the ament index."""
    from ament_index_python.packages import PackageNotFoundError
    from ament_index_python.packages import get_package_prefix
    try:
        get_package_prefix(pkg)
    except PackageNotFoundError:
        return False
    return True


#: FastDDS leaves its POSIX shared-memory segments in ``/dev/shm`` named
#: ``fastrtps_<...>`` (the SHM transport's port segments and per-participant
#: files) plus a ``sem.fastrtps_<...>_mutex`` lock per port.  It does not
#: always unlink them on teardown (observed: the domain-derived
#: ``fastrtps_port<...>`` files survive an ungraceful exit), and when they
#: accumulate a *later* launch dies at startup with
#: ``RTPS_TRANSPORT_SHM Error: Failed init_port fastrtps_port7003:
#: open_and_lock_file failed`` -- ``bt_navigator`` never activates and the
#: test reports a misleading ``<no output>`` (a false negative unrelated to
#: the code under test).
_SHm_NAME_RE = re.compile(r'^(?:fastrtps_|sem\.fastrtps_)')


def _shm_inventory():
    """Return the set of names currently in ``/dev/shm`` (missing dir -> empty)."""
    try:
        return set(os.listdir('/dev/shm'))
    except OSError:
        return set()


def _held_by_a_live_process(path):
    """Return True iff some live process still holds ``path`` open or mapped.

    ``fuser`` exits 0 when at least one process holds the file.  Used to make
    the cleanup safe on a **shared** host: a concurrent, unrelated ROS process'
    segments are held, so we never remove them.  If ``fuser`` is unavailable we
    fail safe (report "held") and leave the file alone.
    """
    try:
        result = subprocess.run(
            ['fuser', path], stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return True
    return result.returncode == 0


def _worktree_marker():
    """Return the root path identifying THIS worktree."""
    prefix = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return prefix.rsplit('/src/', 1)[0]


def _node_path_markers():
    """Path markers that appear only in THIS worktree's launched nodes.

    Two launch spaces: our ament ``install/`` packages and the pixi/conda env's
    ``lib/`` executables (upstream Nav2).  Neither appears in the pytest driver
    (relative ``src/``) nor the ``pixi run`` wrapper (``pixi.toml``/``bin/``).
    """
    root = _worktree_marker()
    return (os.path.join(root, 'install'),
            os.path.join(root, '.pixi', 'envs', 'default', 'lib'))


def _is_our_process(pid):
    """Return True iff ``pid`` is one of THIS worktree's ROS processes.

    Scoped to this worktree's own paths (see :func:`_node_path_markers`), which
    appear in the cmdline of every node this checkout launches; a stray node
    from another checkout, an unrelated ROS user's process, the pytest driver
    (relative ``src/`` cmdline) and the ``pixi run`` wrapper never match.
    Returns False for our own process and any PID we cannot read.
    """
    if pid == os.getpid():
        return False
    try:
        with open('/proc/%d/cmdline' % pid, 'rb') as handle:
            cmdline = handle.read().decode('utf-8', 'replace')
    except OSError:
        return False
    return any(marker in cmdline for marker in _node_path_markers())


def _stray_our_processes():
    """Return the PIDs of every live process of THIS worktree (minus us)."""
    strays = set()
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if _is_our_process(pid):
            strays.add(pid)
    return strays


def _reap_orphans():
    """Kill this worktree's launch children that escaped the process group.

    Some ``ros2 launch`` children are re-parented to the user systemd session
    and survive the group kill.  They then linger in the ROS domain (a stale
    node corrupts the next bringup -- e.g. a duplicate ``map_node``) and hold
    FastDDS SHM segments, breaking the next launch with
    ``open_and_lock_file failed``.  They may be from THIS session or a much
    earlier crashed run, so we scan every process, not just this session's.

    Safe on a node shared with other ROS users: a PID is reaped only if its
    cmdline names THIS worktree's own paths (see :func:`_is_our_process`) --
    i.e. it is one of *our* escaped children, never another user's node.
    Waits (bounded) for them to exit, so their SHM segments are freed for the
    sweep that follows.  Returns the count reaped.
    """
    culprits = _stray_our_processes()
    for pid in culprits:
        try:
            os.kill(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
    if culprits:
        # Wait for them to actually exit (they hold their SHM segments until
        # then, and the sweep below skips held files).
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline and _stray_our_processes():
            time.sleep(0.2)
    return len(culprits)


def _sweep_stale_shm():
    """Remove *all* unheld FastDDS SHM artifacts before a launch.

    Unlike :func:`_cleanup_shm` this is not time-scoped -- it also clears
    orphans left by an earlier crashed run, because the FastDDS SHM
    meta-traffic ports are host-global (not domain-scoped) and a stale lock
    there breaks the next launch.  Safe on a shared node: any file held by a
    live process is skipped (``fuser``), so a concurrent ROS user's segments
    are never touched.  Returns the number removed.
    """
    removed = 0
    for name in sorted(_shm_inventory()):
        if not _SHm_NAME_RE.match(name):
            continue
        path = os.path.join('/dev/shm', name)
        if _held_by_a_live_process(path):
            continue
        try:
            os.unlink(path)
            removed += 1
        except OSError:
            pass
    return removed


def _cleanup_shm(before):
    """Remove only the fastrtps SHM artifacts *this* session created.

    Scoped and guarded, so it is safe on a node shared with other ROS users:

    * **Scoped by time** -- only names that appeared since the pre-launch
      ``before`` inventory are candidates, so a file present before this
      session (someone else's, or a live process') is never touched.
    * **Guarded by liveness** -- a candidate still held open by a live process
      is skipped (``fuser``); we never yank a segment out from under a running
      peer.

    Returns the number of files removed (for the caller to log).
    """
    removed = 0
    # A few passes: a child that died just after the liveness probe releases
    # its segment late, so one sweep can miss files a later sweep reclaims.
    for _ in range(10):
        pending = 0
        for name in _shm_inventory() - before:
            if not _SHm_NAME_RE.match(name):
                continue
            path = os.path.join('/dev/shm', name)
            if _held_by_a_live_process(path):
                pending += 1
                continue
            try:
                os.unlink(path)
                removed += 1
            except OSError:
                pass
        if pending == 0:
            break
        time.sleep(0.5)
    return removed


def _spawn_launch(env, world_state_path):
    """Start ``mujoco.launch.py`` headless as its own process group.

    Output is streamed (line by line) into a log file *and* an in-memory list,
    so a launch that hangs or dies still leaves a readable trace: the earlier
    ``''.join([process.stdout.read()])`` only produced text at EOF, which is why
    a non-activating stack surfaced as a bare ``<no output>``.
    """
    log_path = os.path.join(os.path.dirname(world_state_path), 'launch.log')
    process = subprocess.Popen(
        [_require_tool('ros2'), 'launch', 'robot_bringup', 'mujoco.launch.py',
         'use_sim_time:=true', 'world_state_path:=%s' % world_state_path],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        env=env, start_new_session=True)
    group = os.getpgid(process.pid)
    output = []

    def _pump():
        with open(log_path, 'w') as handle:
            for line in process.stdout:
                output.append(line)
                handle.write(line)
                handle.flush()

    reader = threading.Thread(target=_pump, daemon=True)
    reader.start()
    return process, group, output, reader


def _group_alive(group):
    """Return True iff any process is still in process group ``group``."""
    try:
        os.killpg(group, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _terminate_group(process, group):
    try:
        os.killpg(group, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(group, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            pass
    # Wait for the whole group (sim + Nav2 children) to actually exit: they
    # hold their FastDDS SHM segments until they die, and the cleanup below is
    # liveness-guarded, so it can only reclaim them once they are gone.
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline and _group_alive(group):
        time.sleep(0.2)


def _write_world_file(path):
    from robot_world import default_seed_document, write_document
    write_document(path, default_seed_document())


def _yaw_from_quaternion(quat):
    """Return the yaw of a geometry_msgs Quaternion."""
    siny = 2.0 * (quat.w * quat.z + quat.x * quat.y)
    cosy = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z)
    return math.atan2(siny, cosy)


def _pitch_from_quaternion(quat):
    """Return the pitch (rad) of a geometry_msgs Quaternion.

    Standard pitch extraction ``asin(2*(w*y - z*x))``, with the argument
    clamped to [-1, 1] so float error at the poles cannot raise ``ValueError``.
    The issue #141 tip-over shows up here as the free base pitching 0 -> ~1.21
    rad; a healthy drive stays within ~0.006 rad.
    """
    return math.asin(max(-1.0, min(1.0, 2.0 * (quat.w * quat.y - quat.z * quat.x))))


def _run_probe_in_subprocess(queue, vx, wz, duration, domain_id):
    """Child-process entry point: run one probe and put its result on ``queue``.

    Runs in a freshly spawned interpreter (FastDDS' process-global SHM
    transport starts from a clean slate).  On any exception, the traceback (and
    the sim log the worker already embedded) is sent back for the parent to
    re-raise.
    """
    import traceback

    try:
        result = _drive_probe_worker(vx, wz, duration, domain_id)
        queue.put(('ok', result))
    except BaseException:  # noqa: BLE001 - relay everything to the parent
        queue.put(('error', traceback.format_exc()))


def _drive_probe(vx, wz, duration, domain_id):
    """Run one drive probe in its **own process** and return its result.

    Each probe needs a clean DDS process: FastDDS' shared-memory transport is a
    process-global singleton, so two rclpy sessions in one interpreter leave the
    second launch unable to publish (the sim aborts with "cannot publish data").
    A spawned child per probe isolates both hazards (own process *and* own
    ROS_DOMAIN_ID).

    The bringup is retried on a **fresh domain** (up to ``_BRINGUP_ATTEMPTS``)
    to ride out the Nav2 lifecycle DDS-discovery race (see ``_BRINGUP_ATTEMPTS``
    and ``_is_transient_bringup_failure``).  The last failure is re-raised.
    """
    import multiprocessing

    last_error = None
    for attempt in range(_BRINGUP_ATTEMPTS):
        context = multiprocessing.get_context('spawn')
        queue = context.Queue()
        child = context.Process(
            target=_run_probe_in_subprocess,
            args=(queue, vx, wz, duration, domain_id + attempt))
        child.start()
        try:
            kind, payload = queue.get(
                timeout=duration + LAUNCH_READY_TIMEOUT_S + 60)
        finally:
            child.join(timeout=30)
            if child.is_alive():
                child.terminate()
                child.join(timeout=10)
        if kind == 'ok':
            return payload
        last_error = payload
        if not _is_transient_bringup_failure(payload):
            break
        if attempt + 1 < _BRINGUP_ATTEMPTS:
            print('[pr2-nav] bringup attempt %d/%d failed transiently; '
                  'relaunching on a fresh domain' % (attempt + 1,
                                                     _BRINGUP_ATTEMPTS))
    raise AssertionError(last_error)


def _is_transient_bringup_failure(text):
    """Return True iff ``text`` shows the Nav2 lifecycle DDS-discovery abort.

    These are the (VERIFIED) transient signatures the manager emits when a
    ``get_state`` call races DDS discovery on a loaded host; they say nothing
    about the code under test, so they are worth a relaunch.  Anything else
    (a real drive/sign/assert failure) is not retried.
    """
    if text is None:
        return False
    markers = (
        # Nav2 lifecycle DDS-discovery abort (the manager gives up, not us).
        'bt_navigator/get_state service client: async_send_request failed',
        'Failed to bring up all requested nodes. Aborting bringup',
        # FastDDS SHM port contention (host-global meta-traffic ports).
        'Failed init_port fastrtps_port',
        'open_and_lock_file failed',
        # Readiness timeouts: the stack did not reach ACTIVE in time.  These
        # are the retryable assertions -- a genuine drive/sign failure is
        # reported by the *other* asserts ('rotated', 'drove', 'not a drive',
        # 'spun rather than'), which are deliberately NOT matched here.
        'map_node never became ACTIVE',
        'planner_server never became ACTIVE',
        'bt_navigator never became ACTIVE',
        'controller_server never became ACTIVE',
        'map->base_link TF never became available',
        'base_velocity_controller never became active',
        '/mujoco_get_body_state not available',
        'GetBodyState(base_link) failed',
        '<no output>',
    )
    return any(marker in text for marker in markers)


def _drive_probe_worker(vx, wz, duration, domain_id):
    """Launch the full bringup once and return the base's motion for one Twist.

    Spawns the *shipped* ``mujoco.launch.py`` (sim + controllers + world + the
    whole Nav2 layer) headless on an isolated ROS domain, waits for the stack to
    be ACTIVE and ``GetBodyState`` to answer (proving the stack composes), then
    publishes the given body Twist **directly** on ``/cmd_vel`` for ``duration``
    seconds and returns ``(dx, dy, dyaw, max_travel, max_pitch)`` of the
    ground-truth base pose over that window (``max_pitch`` is the largest
    absolute base pitch seen -- a tip-over detector, issue #141).

    Each direction gets its **own sim session**: a second command in the same
    session is unreliable, so a fresh start per direction is the reproducible
    configuration (see ``implementation.md`` and #125).
    """
    import rclpy
    from controller_manager_msgs.srv import ListControllers
    from geometry_msgs.msg import Twist
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from mujoco_ros2_control.srv import GetBodyState
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    directory = tempfile.mkdtemp(prefix='pr2_drive_e2e_')
    world_path = os.path.join(directory, 'world.json')
    _write_world_file(world_path)

    # Each session gets its own domain so the two launches never
    # share a FastDDS shared-memory port namespace (see module doc).
    domain = str(domain_id)
    env = dict(os.environ, ROS_DOMAIN_ID=domain,
               FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
    # Clear stale FastDDS SHM first: the meta-traffic ports are host-global
    # (not domain-scoped), so leftover locks from an earlier session/run make
    # this launch fail with 'open_and_lock_file failed'.  Guarded by liveness,
    # so a live peer's segments are untouched.
    _reap_orphans()
    _sweep_stale_shm()
    # Snapshot /dev/shm so the teardown can remove exactly the
    # FastDDS segments *this* session adds (scoped cleanup).
    shm_before = _shm_inventory()
    process, group, output, reader = _spawn_launch(env, world_path)
    os.environ['ROS_DOMAIN_ID'] = domain
    os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'
    context = rclpy.Context()
    rclpy.init(context=context)
    node = Node(
        'pr2_drive_e2e_probe', context=context,
        parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    executor = None
    try:
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        def _logs():
            text = ''.join(output)
            if not text:
                return '<no output>'
            # Keep the tail: the launch is verbose and pytest truncates long
            # assertion messages; the failing lines are at the end.
            return text[-8000:]

        #: Signatures that mean the bringup is already doomed -- waiting the
        #: full timeout cannot help, so the readiness loops bail immediately
        #: (and the probe retries on a fresh domain without a 2-minute stall).
        _ABORT_MARKERS = (
            'Failed to bring up all requested nodes. Aborting bringup',
            'process has died',
        )

        def _bringup_aborted():
            text = ''.join(output)
            return any(marker in text for marker in _ABORT_MARKERS)

        # -- the nav stack is up: bt_navigator + controller_server ACTIVE.
        def _lifecycle_active(node_name):
            client = node.create_client(GetState, '/%s/get_state' % node_name)
            calls = SingleFlight(client, GetState.Request)
            deadline = time.monotonic() + LAUNCH_READY_TIMEOUT_S
            while time.monotonic() < deadline:
                if _bringup_aborted():
                    return False
                response = calls.poll(executor)
                if response is not None and (
                        response.current_state.id == (
                            State.PRIMARY_STATE_ACTIVE)):
                    return True
            return False

        assert _lifecycle_active('bt_navigator'), (
            'bt_navigator never became ACTIVE\n%s' % _logs())
        assert _lifecycle_active('controller_server'), (
            'controller_server never became ACTIVE\n%s' % _logs())

        # The base velocity controller must be accepting wheel commands.
        cm_client = node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        deadline = time.monotonic() + LAUNCH_READY_TIMEOUT_S
        base_active = False
        cm_calls = SingleFlight(cm_client, ListControllers.Request)
        while time.monotonic() < deadline:
            if _bringup_aborted():
                break
            response = cm_calls.poll(executor)
            if response is not None and any(
                    c.name == 'base_velocity_controller' and c.state == 'active'
                    for c in response.controller):
                base_active = True
                break
        assert base_active, (
            'base_velocity_controller never became active\n%s' % _logs())

        # -- ground-truth base pose via the sim's GetBodyState service.
        state_client = node.create_client(GetBodyState, '/mujoco_get_body_state')
        assert state_client.wait_for_service(timeout_sec=30.0), (
            '/mujoco_get_body_state not available\n%s' % _logs())

        def _base_state_request():
            request = GetBodyState.Request()
            request.body_name = 'base_link'
            return request

        state_calls = SingleFlight(state_client, _base_state_request)

        def _base_state():
            response = state_calls.poll(executor, spin_timeout_s=0.05)
            if response is None or not response.success:
                return None
            return response.pose

        cmd_pub = node.create_publisher(Twist, 'cmd_vel', 10)

        def _wrap(angle):
            return math.atan2(math.sin(angle), math.cos(angle))

        twist = Twist()
        twist.linear.x = float(vx)
        twist.angular.z = float(wz)

        start_deadline = time.monotonic() + 30.0
        start = None
        while time.monotonic() < start_deadline and start is None:
            start = _base_state()
        assert start is not None, (
            'GetBodyState(base_link) failed; is the base free?\n%s' % _logs())
        start_xy = (start.position.x, start.position.y)
        # Accumulate the yaw **incrementally** (each per-sample delta is far
        # smaller than pi, so it is unambiguous) instead of wrapping the total
        # ``end - start`` once.  A pure +wz=0.6 rad/s drive over WZ_DRIVE_S
        # turns more than pi, so a single wrap aliases +279 deg to -81 deg and
        # the sign flips -- the #125 "wz inverted in the ROS path" symptom.
        # The plant was rotating +yaw all along; only the measurement wrapped.
        yaw = _yaw_from_quaternion(start.orientation)
        dyaw = 0.0
        # Hold the command for ``duration`` SIM seconds, not wall seconds: the
        # command is integrated by the sim clock, and a loaded full-tier runner
        # can run RTF < 1, which made a correct plant measure as ~0.63x on wall
        # time (run 52899883255).  Wall clock still bounds the wait generously.
        clock_deadline = time.monotonic() + 30.0
        while (node.get_clock().now().nanoseconds == 0
               and time.monotonic() < clock_deadline):
            executor.spin_once(timeout_sec=0.05)
        assert node.get_clock().now().nanoseconds > 0, (
            '/clock never arrived for the sim-time drive window\n%s' % _logs())
        start_sim_time = node.get_clock().now()
        duration_ns = int(float(duration) * 1e9)
        deadline = time.monotonic() + max(float(duration) * 5.0,
                                          float(duration) + 30.0)
        final = start
        max_travel = 0.0
        max_pitch = 0.0
        while (node.get_clock().now() - start_sim_time).nanoseconds < duration_ns \
                and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.0)
            cmd_pub.publish(twist)
            pose = _base_state()
            if pose is not None:
                final = pose
                next_yaw = _yaw_from_quaternion(pose.orientation)
                dyaw += _wrap(next_yaw - yaw)
                yaw = next_yaw
                max_travel = max(max_travel, math.hypot(
                    pose.position.x - start_xy[0],
                    pose.position.y - start_xy[1]))
                max_pitch = max(max_pitch, abs(_pitch_from_quaternion(
                    pose.orientation)))
            time.sleep(0.02)
        return (final.position.x - start.position.x,
                final.position.y - start.position.y,
                dyaw, max_travel, max_pitch)
    finally:
        if executor is not None:
            executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
        _terminate_group(process, group)
        # Remove this session's FastDDS SHM segments (the sim leaves them
        # behind; a later launch then dies on open_and_lock_file).  Scoped to
        # files this session created and skipped if a live process holds them,
        # so it is safe on a node shared with other ROS users.
        _reap_orphans()
        removed = _cleanup_shm(shm_before)
        if removed:
            print('[pr2-shm] reclaimed %d FastDDS /dev/shm segment(s)' % removed)


def _run_goal_probe_in_subprocess(queue, domain_id, goal=(GOAL_X, GOAL_Y, GOAL_YAW)):
    """Child-process entry point: run one NavigateToPose probe onto ``queue``."""
    import traceback

    try:
        result = _goal_probe_worker(domain_id, goal)
        queue.put(('ok', result))
    except BaseException:  # noqa: BLE001 - relay everything to the parent
        queue.put(('error', traceback.format_exc()))


def _goal_probe(domain_id, goal=(GOAL_X, GOAL_Y, GOAL_YAW)):
    """Run the closed-loop goal probe in its **own process** and return it.

    ``goal`` is ``(x, y, yaw)`` in the map frame (default: the lateral + yawed
    acceptance pose); the direction regression passes the straight +x goal.
    Same isolation contract as :func:`_drive_probe` (own process + own
    ``ROS_DOMAIN_ID``, bounded bringup retry on a fresh domain).
    """
    import multiprocessing

    last_error = None
    for attempt in range(_BRINGUP_ATTEMPTS):
        context = multiprocessing.get_context('spawn')
        queue = context.Queue()
        child = context.Process(
            target=_run_goal_probe_in_subprocess,
            args=(queue, domain_id + attempt, goal))
        child.start()
        try:
            kind, payload = queue.get(
                timeout=GOAL_TIMEOUT_S + LAUNCH_READY_TIMEOUT_S + 60)
        finally:
            child.join(timeout=30)
            if child.is_alive():
                child.terminate()
                child.join(timeout=10)
        if kind == 'ok':
            return payload
        last_error = payload
        if not _is_transient_bringup_failure(payload):
            break
        if attempt + 1 < _BRINGUP_ATTEMPTS:
            print('[pr2-nav] goal bringup attempt %d/%d failed transiently; '
                  'relaunching on a fresh domain' % (attempt + 1,
                                                     _BRINGUP_ATTEMPTS))
    raise AssertionError(last_error)


def _goal_probe_worker(domain_id, goal=(GOAL_X, GOAL_Y, GOAL_YAW)):
    """Launch the bringup, send a ``NavigateToPose`` goal, return the base pose.

    Spawns the *shipped* ``mujoco.launch.py`` headless on an isolated domain
    (the same DDS / ``/dev/shm`` hardening and readiness gates as
    :func:`_drive_probe_worker`), then sends a real ``nav2_msgs/action/
    NavigateToPose`` goal on ``/navigate_to_pose`` (``goal`` = ``(x, y, yaw)``
    in the map frame) and waits for the action to succeed (or the timeout).
    Returns ``(dx, dy, dyaw, succeeded)`` of the ground-truth base pose relative
    to the start.
    """
    import rclpy
    import geometry_msgs.msg
    from nav2_msgs.action import NavigateToPose
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from mujoco_ros2_control.srv import GetBodyState
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    directory = tempfile.mkdtemp(prefix='pr2_goal_e2e_')
    world_path = os.path.join(directory, 'world.json')
    _write_world_file(world_path)

    domain = str(domain_id)
    env = dict(os.environ, ROS_DOMAIN_ID=domain,
               FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
    _reap_orphans()
    _sweep_stale_shm()
    shm_before = _shm_inventory()
    process, group, output, reader = _spawn_launch(env, world_path)
    os.environ['ROS_DOMAIN_ID'] = domain
    os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'
    context = rclpy.Context()
    rclpy.init(context=context)
    node = Node('pr2_goal_e2e_probe', context=context)
    executor = None
    try:
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        def _logs():
            text = ''.join(output)
            if not text:
                return '<no output>'
            return text[-8000:]

        _ABORT_MARKERS = (
            'Failed to bring up all requested nodes. Aborting bringup',
            'process has died',
        )

        def _bringup_aborted():
            text = ''.join(output)
            return any(marker in text for marker in _ABORT_MARKERS)

        def _lifecycle_active(node_name):
            client = node.create_client(GetState, '/%s/get_state' % node_name)
            calls = SingleFlight(client, GetState.Request)
            deadline = time.monotonic() + LAUNCH_READY_TIMEOUT_S
            while time.monotonic() < deadline:
                if _bringup_aborted():
                    return False
                response = calls.poll(executor)
                if response is not None and (
                        response.current_state.id == (
                            State.PRIMARY_STATE_ACTIVE)):
                    return True
            return False

        # The localization map_node runs its own configure/activate events and
        # publishes /map + map->odom on activation.  Waiting only for the Nav2
        # lifecycle manager can race it: the goal is then accepted and aborted
        # instantly with zero motion (full-tier run 52844739740) because the
        # planner has no map/TF yet.  Wait for the whole readiness ladder:
        # map_node + planner/controller/bt active, then map->base_link TF.
        assert _lifecycle_active('map_node'), (
            'map_node never became ACTIVE\n%s' % _logs())
        assert _lifecycle_active('planner_server'), (
            'planner_server never became ACTIVE\n%s' % _logs())
        assert _lifecycle_active('controller_server'), (
            'controller_server never became ACTIVE\n%s' % _logs())
        assert _lifecycle_active('bt_navigator'), (
            'bt_navigator never became ACTIVE\n%s' % _logs())

        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
        tf_buffer = Buffer()
        TransformListener(tf_buffer, node)
        tf_deadline = time.monotonic() + LAUNCH_READY_TIMEOUT_S
        tf_ready = False
        while time.monotonic() < tf_deadline:
            if _bringup_aborted():
                break
            executor.spin_once(timeout_sec=0.05)
            try:
                tf_ready = tf_buffer.can_transform(
                    'map', 'base_link', Time())
            except Exception:  # noqa: BLE001 - TF not ready yet
                tf_ready = False
            if tf_ready:
                break
        assert tf_ready, (
            'map->base_link TF never became available\n%s' % _logs())

        state_client = node.create_client(GetBodyState, '/mujoco_get_body_state')
        assert state_client.wait_for_service(timeout_sec=30.0), (
            '/mujoco_get_body_state not available\n%s' % _logs())

        def _base_state_request():
            request = GetBodyState.Request()
            request.body_name = 'base_link'
            return request

        state_calls = SingleFlight(state_client, _base_state_request)

        def _base_state():
            response = state_calls.poll(executor, spin_timeout_s=0.05)
            if response is None or not response.success:
                return None
            return response.pose

        start_deadline = time.monotonic() + 30.0
        start = None
        while time.monotonic() < start_deadline and start is None:
            start = _base_state()
        assert start is not None, (
            'GetBodyState(base_link) failed; is the base free?\n%s' % _logs())

        action_client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        assert action_client.wait_for_server(timeout_sec=60.0), (
            '/navigate_to_pose action server not available\n%s' % _logs())

        goal_x, goal_y, goal_yaw = goal
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y
        goal.pose.pose.orientation = (
            geometry_msgs.msg.Quaternion(
                w=math.cos(goal_yaw / 2.0), z=math.sin(goal_yaw / 2.0)))

        send_future = action_client.send_goal_async(goal)
        executor.spin_until_future_complete(send_future, timeout_sec=30.0)
        assert send_future.done() and send_future.result() is not None, (
            'NavigateToPose goal was not accepted\n%s' % _logs())
        goal_handle = send_future.result()
        assert goal_handle.accepted, (
            'NavigateToPose goal rejected\n%s' % _logs())

        def _wrap(angle):
            return math.atan2(math.sin(angle), math.cos(angle))

        # Accumulate the yaw **incrementally** across the whole goal run, exactly
        # like ``_drive_probe_worker``: each per-sample delta is far below pi, so
        # it is unambiguous.  Wrapping the total ``end - start`` once aliases any
        # turn beyond half a revolution (the #125 pitfall: +279 deg -> -81 deg),
        # which is what made a correct plant look like it rotated the wrong way.
        # The rotation that matters happens while the base drives to the goal, so
        # the accumulation must start here, not at the settle loop.
        tracked_yaw = _yaw_from_quaternion(start.orientation)
        dyaw = 0.0

        def _accumulate(pose):
            """Fold one pose's yaw into the running total (incremental wrap)."""
            nonlocal dyaw, tracked_yaw
            if pose is None:
                return
            nxt = _yaw_from_quaternion(pose.orientation)
            dyaw += _wrap(nxt - tracked_yaw)
            tracked_yaw = nxt

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + GOAL_TIMEOUT_S
        while time.monotonic() < deadline and not result_future.done():
            executor.spin_once(timeout_sec=0.1)
            _accumulate(_base_state())
        succeeded = result_future.done()
        if succeeded:
            status = result_future.result().status
            succeeded = int(status) == 4  # STATUS_SUCCEEDED

        # Let the base settle before measuring: wait for the pose to hold still.
        final = _base_state()
        _accumulate(final)
        stable_since = time.monotonic()
        settle_deadline = time.monotonic() + SETTLE_PERIOD_S * 5.0
        previous = None
        while time.monotonic() < settle_deadline:
            executor.spin_once(timeout_sec=0.1)
            pose = _base_state()
            if pose is None:
                continue
            _accumulate(pose)
            if previous is not None:
                moved = math.hypot(
                    pose.position.x - previous.position.x,
                    pose.position.y - previous.position.y)
                if moved < 1e-3:
                    if time.monotonic() - stable_since >= SETTLE_PERIOD_S:
                        final = pose
                        break
                else:
                    stable_since = time.monotonic()
            previous = pose
            final = pose

        return (final.position.x - start.position.x,
                final.position.y - start.position.y,
                dyaw,
                succeeded)
    finally:
        if executor is not None:
            executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
        _terminate_group(process, group)
        _reap_orphans()
        removed = _cleanup_shm(shm_before)
        if removed:
            print('[pr2-shm] reclaimed %d FastDDS /dev/shm segment(s)' % removed)


def test_base_drives_under_wheel_commands():
    """The base DRIVES under ``/cmd_vel`` wheel commands (open-loop, direction).

    Composes the full bringup (sim + controllers + world + the whole Nav2 layer)
    via the *shipped* ``mujoco.launch.py`` on an isolated ROS domain, twice --
    once per direction, each from a fresh sim session -- and asserts the
    ground-truth base pose moves in the **commanded direction**:

    * pure ``+vx`` -> the base translates ``+x`` (dx clearly positive) and does
      not spin in place (``|dyaw|`` under a quarter turn);
    * pure ``+wz`` -> the base rotates ``+yaw`` (dyaw clearly positive) -- the
      sign-split fix (a global ``-1.0`` rotated it ``-yaw``).

    Each probe also proves the stack composes: it waits for ``bt_navigator`` and
    ``controller_server`` ACTIVE, ``base_velocity_controller`` active, and
    ``GetBodyState`` live before driving.

    **Direction only, NOT speed** -- a deliberately minimal claim.  Since #125
    the rim-roller plant delivers the commanded speed (~1.0×), but this test
    still asserts only direction; the closed-loop ``NavigateToPose`` convergence
    acceptance is covered by the closed-loop test later in this file.  No
    ``NavigateToPose`` goal is sent here: the controller/smoother stay quiet, so
    the direct ``/cmd_vel`` publication is uncontested.
    """
    if not _have_package('mujoco_ros2_control'):
        pytest.skip(
            'mujoco_ros2_control (dfki-ric, source-build via robot.repos, D33) '
            'is not installed; the drive acceptance needs the live sim. '
            'Build it with: `vcs import src < robot.repos && pixi run build`.')

    # -- 2a. pure +wz: the base rotates +yaw (the sign-split fix).
    _, _, dyaw_wz, _, _ = _drive_probe(
        0.0, WZ_COMMAND, WZ_DRIVE_S, NAV2_DOMAIN_ID)
    assert dyaw_wz >= MIN_WZ_DYAWM, (
        'pure +wz=%.2f rotated dyaw=%.3f rad (expected >= %.2f) -- the base did '
        'not rotate +yaw (the wz sign split is the fix for this)'
        % (WZ_COMMAND, dyaw_wz, MIN_WZ_DYAWM))

    # -- 2b. pure +vx: the base translates +x, not a spin or a teleport.
    dx_vx, _, dyaw_vx, max_travel, _ = _drive_probe(
        VX_COMMAND, 0.0, VX_DRIVE_S, NAV2_DOMAIN_ID + 1)
    assert dx_vx >= MIN_VX_DX, (
        'pure +vx=%.2f drove dx=%.3f m (expected >= %.2f) -- base did not '
        'translate +x' % (VX_COMMAND, dx_vx, MIN_VX_DX))
    assert abs(dyaw_vx) <= MAX_VX_YAWR, (
        'pure +vx=%.2f turned dyaw=%.3f rad (expected |dyaw| <= %.2f) -- the '
        'base spun rather than translating' % (VX_COMMAND, dyaw_vx, MAX_VX_YAWR))
    assert max_travel >= MIN_INTERMEDIATE_DELTA, (
        'pure +vx=%.2f: base never displaced (max travel %.3f m) -- not a drive'
        % (VX_COMMAND, max_travel))


# -- Issue #137: rim-roller plant velocity fidelity THROUGH the ROS chain ------
#
# The #137 defect: a pure ``+vx`` command at or above ~0.14 m/s made the base
# *stall* a few tenths of a metre in -- the wheels kept spinning at the full
# commanded rate while the base body sat still (pure roller-against-floor
# contact slip, NOT a command drop).  The cause was pinned to the vendored
# MuJoCo 3.9.0 the ROS sim links: with the original 0.01 kg rim-roller mass the
# 3.9 solver wedges the light-roller-between-heavy-bodies contact at the
# nominal 0.002 s timestep, while MuJoCo 3.12 (the direct/Python path) holds
# the same model.  Raising the roller mass (``_ROLLER_MASS`` 0.01 -> 0.16 kg,
# ``robot_description.mjcf_model``) makes 3.9 deliver the commanded speed too.
#
# These thresholds are the post-fix empirical delivery through the *shipped*
# chain (``/cmd_vel`` -> omni bridge -> ``base_velocity_controller`` ->
# ``mujoco_ros2_control`` -> MuJoCo 3.9): measured 0.996x / 1.008x / 1.005x at
# 0.10 / 0.14 / 0.20 m/s over 3 s, |dyaw| < 0.01 rad.  The floor of 0.85x
# leaves margin below the measured ~1.0x while still failing the pre-fix stall
# (which delivered ~0.2x and then froze).

#: The speeds the #137 acceptance drives THROUGH the ROS chain (m/s).
VX_FIDELITY_COMMANDS = (0.10, 0.14, 0.20)
#: How long each fidelity drive is held (s).  >= 3 s so the pre-fix stall
#: (which set in after ~1.5-2 s) is unambiguously inside the window.
VX_FIDELITY_DRIVE_S = 3.0
#: Minimum delivered fraction of the commanded speed (post-fix measured
#: ~1.0x; the pre-fix stall delivered ~0.2x, so 0.85x separates them).
MIN_VX_FIDELITY_RATIO = 0.85
#: Bounded-yaw ceiling for the fidelity drives (rad).  A faithful drive is
#: straight (|dyaw| < 0.01 measured); the pre-fix contact slip whirled the
#: base, so this must stay well under a quarter turn.
MAX_VX_FIDELITY_DYAWR = 0.30
#: Max absolute base pitch allowed over a fidelity drive (rad, issue #141).
#: The #141 failure is a base *tip-over*: a STEP cmd_vel pitches the free base
#: 0 -> ~1.21 rad (~69 deg) and parks it on its nose.  A healthy drive stays
#: within ~0.006 rad, so 0.15 rad separates them with ~25x / ~8x margin.
MAX_VX_FIDELITY_PITCH = 0.15


@pytest.mark.parametrize('vx', VX_FIDELITY_COMMANDS)
def test_base_delivers_commanded_vx_through_the_ros_chain(vx):
    """Pure ``+vx`` delivers ~1.0x through the shipped chain (#137, R4).

    Drives ``+vx`` at 0.10 / 0.14 / 0.20 m/s for >= 3 s **through the full ROS
    chain** (the shipped ``mujoco.launch.py``: sim + controllers + Nav2 layer)
    from a **fresh sim session per speed** (each probe gets its own process and
    ROS domain -- the same isolation contract as ``_drive_probe``), and asserts
    the ground-truth ``GetBodyState('base_link')`` displacement delivers the
    commanded speed (>= ``MIN_VX_FIDELITY_RATIO`` x) with bounded yaw.

    This is the #137 regression: the pre-fix vendored-3.9 plant stalled at
    ~0.14 m/s and above (dx ~= 0.2x of commanded, then frozen while the wheels
    spun), and the roller-mass fix makes 3.9 deliver ~1.0x.  Asserting speed
    (not just direction) is what ``test_base_drives_under_wheel_commands``
    deliberately does not do.
    """
    if not _have_package('mujoco_ros2_control'):
        pytest.skip(
            'mujoco_ros2_control (dfki-ric, source-build via robot.repos, D33) '
            'is not installed; the drive acceptance needs the live sim. '
            'Build it with: `vcs import src < robot.repos && pixi run build`.')

    # Its own domain per speed (base + 4 + index): the open-loop test holds
    # NAV2_DOMAIN_ID and +1, the direction regression +2, the convergence test
    # +3, and each launch needs its own FastDDS shared-memory port namespace.
    domain = NAV2_DOMAIN_ID + 4 + VX_FIDELITY_COMMANDS.index(vx)
    dx, _, dyaw, max_travel, max_pitch = _drive_probe(
        vx, 0.0, VX_FIDELITY_DRIVE_S, domain)
    delivered = dx / (vx * VX_FIDELITY_DRIVE_S)
    print('[pr2-nav] vx fidelity +vx=%.2f: dx=%.3f delivered=%.3fx dyaw=%.3f '
          'max_travel=%.3f max_pitch=%.3f'
          % (vx, dx, delivered, dyaw, max_travel, max_pitch))

    assert delivered >= MIN_VX_FIDELITY_RATIO, (
        '#137 regression: pure +vx=%.2f over %.0f s through the ROS chain '
        'delivered only %.3fx of the commanded speed (dx=%.3f m, expected '
        '>= %.2fx) -- the base stalled (rim-roller contact slip in the vendored '
        'MuJoCo 3.9, wheels spinning while the body sits still)'
        % (vx, VX_FIDELITY_DRIVE_S, delivered, dx, MIN_VX_FIDELITY_RATIO))
    assert abs(dyaw) <= MAX_VX_FIDELITY_DYAWR, (
        '#137 regression: pure +vx=%.2f turned dyaw=%.3f rad (expected '
        '|dyaw| <= %.2f) -- the base is whirling rather than driving straight'
        % (vx, dyaw, MAX_VX_FIDELITY_DYAWR))
    assert max_travel >= MIN_INTERMEDIATE_DELTA, (
        '#137 regression: pure +vx=%.2f never displaced (max travel %.3f m) -- '
        'not a drive' % (vx, max_travel))
    assert max_pitch <= MAX_VX_FIDELITY_PITCH, (
        '#141 regression: pure +vx=%.2f tipped the base (max pitch %.3f rad, '
        'expected <= %.2f) -- the STEP cmd_vel pitches the free base onto its '
        'nose; the max_accel ramp in omni_base_controller must prevent this'
        % (vx, max_pitch, MAX_VX_FIDELITY_PITCH))


def test_navigate_to_pose_drives_forward():
    """#127 DIRECTION regression: a straight-ahead goal drives the base FORWARD.

    The #127 defect: under a ``NavigateToPose`` goal the base drove **exactly
    backwards** -- even a trivially straight-ahead, un-yawed +x goal pinned MPPI
    ``vx`` at its reverse limit and drove the base to x ~= -3.3 m.  This test
    sends that straight +x goal ``(STRAIGHT_GOAL_X, STRAIGHT_GOAL_Y,
    STRAIGHT_GOAL_YAW)`` on ``/navigate_to_pose`` and asserts only that the
    ground-truth ``GetBodyState('base_link')`` pose moved **forward**:
    ``dx > MIN_FORWARD_DX`` (0.30 m).  Measured forward dx is +0.62 .. +1.11
    across 5 runs, while the bug measured dx ~= -3.3, so the threshold cleanly
    separates forward from backwards.

    This is the claim the #127 fix actually delivers, and it is **VERIFIED**:
    the vendored XSIMD-off ``nav2_mppi_controller`` 1.3.12
    (``src/nav2_mppi_controller`` -- the conda 1.3.12 binary was built against a
    mismatched xtensor/xsimd pair and steered opposite the goal) plus the two
    ``nav2.yaml`` fixes (``min_y_velocity_threshold``, ``PreferForwardCritic``)
    make the base drive forward (5/5, ``vx`` never negative).

    Deliberately NOT asserted: ``succeeded``, xy-convergence, yaw-convergence.
    FULL closed-loop convergence is **not yet reliable** (~8 %: 1/12 standalone
    probes, 0/3 pytest invocations -- red-team ruling R2) and is **deferred** to
    two follow-ups: (1) MPPI convergence tuning (the ``wz`` oscillation/stall
    that aborts via the progress checker/timeout), and (2) the vx rim-roller
    plant slip (an open-loop ``vx`` command delivers only ~0.2x).  This test must
    not claim the stack "converges"; it claims direction, which is what #127
    fixed.
    """
    if not _have_package('mujoco_ros2_control'):
        pytest.skip(
            'mujoco_ros2_control (dfki-ric, source-build via robot.repos, D33) '
            'is not installed; the closed-loop probe needs the live sim. '
            'Build it with: `vcs import src < robot.repos && pixi run build`.')

    # Its own domain (base + 2): the open-loop test in this module already
    # holds NAV2_DOMAIN_ID and +1, and each launch needs its own FastDDS
    # shared-memory port namespace (see NAV2_DOMAIN_ID above).
    dx, dy, dyaw, succeeded = _goal_probe(
        NAV2_DOMAIN_ID + 2, (STRAIGHT_GOAL_X, STRAIGHT_GOAL_Y, STRAIGHT_GOAL_YAW))
    print('[pr2-nav] straight-goal direction probe: dx=%.3f dy=%.3f dyaw=%.3f '
          'succeeded=%s (forward requires dx > %.2f)'
          % (dx, dy, dyaw, succeeded, MIN_FORWARD_DX))

    assert dx > MIN_FORWARD_DX, (
        '#127 regression: goal (%.2f, %.2f, yaw %.2f) should drive the base '
        'FORWARD, but ground-truth dx = %.3f m (expected > %.2f); the base drove '
        'backwards (the pre-fix XSIMD-mismatched MPPI symptom). '
        'dy=%.3f dyaw=%.3f succeeded=%s'
        % (STRAIGHT_GOAL_X, STRAIGHT_GOAL_Y, STRAIGHT_GOAL_YAW, dx,
           MIN_FORWARD_DX, dy, dyaw, succeeded))


#: The closed-loop convergence acceptance (issue #131, RULING 5).  The plant
#: is verified correct (#132, closed -- every channel ~1.0x, no stiction), so
#: this claim is purely controller-side: the MPPI critic/noise tuning in
#: nav2.yaml (GoalCritic w10, GoalAngleCritic w7 t1.8, PreferForwardCritic /
#: PathAngleCritic OFF, reduced velocity limits + noise, see
#: ``docs/features/mppi-convergence-tuning/implementation.md``) must stop the
#: base within the goal-checker tolerance instead of overshooting / oscillating
#: the yaw.  This test was added as ``xfail(strict=False)`` in #133 while #131
#: was open, and is flipped to a real pass now that #131 converges the loop.
def test_navigate_to_pose_converges_within_tolerance():
    """Closed-loop acceptance: the base reaches the goal AND succeeds (#132 R6).

    Sends the lateral + yawed acceptance goal ``(GOAL_X, GOAL_Y, GOAL_YAW)`` =
    ``(0.60, -0.45, -1.0)`` -- chosen because it is NOT straight ahead of the
    start, so the controller must use the lateral (``vy``) channel as well as
    ``vx``/``wz`` -- and asserts the ground-truth base pose converges within the
    Nav2 goal-checker tolerances (``xy < GOAL_XY_TOLERANCE``) with the action
    reporting ``succeeded=True``.

    Its own domain (base + 3): the open-loop test holds NAV2_DOMAIN_ID and +1,
    the direction regression +2, and each launch needs its own FastDDS
    shared-memory port namespace (see NAV2_DOMAIN_ID).

    Convergence is the #131 claim: the nav2.yaml critic/noise tuning stops
    the base within the goal-checker tolerance instead of overshooting or
    oscillating the yaw.  Verified >= 10/10 with ~0.04 m worst-case xy error.
    """
    if not _have_package('mujoco_ros2_control'):
        pytest.skip(
            'mujoco_ros2_control (dfki-ric, source-build via robot.repos, D33) '
            'is not installed; the closed-loop probe needs the live sim. '
            'Build it with: `vcs import src < robot.repos && pixi run build`.')

    dx, dy, dyaw, succeeded = _goal_probe(NAV2_DOMAIN_ID + 3)
    error_xy = math.hypot(dx - GOAL_X, dy - GOAL_Y)
    print('[pr2-nav] convergence probe: dx=%.3f dy=%.3f dyaw=%.3f '
          'succeeded=%s xy_err=%.3f (goal %.2f, %.2f, yaw %.2f)'
          % (dx, dy, dyaw, succeeded, error_xy, GOAL_X, GOAL_Y, GOAL_YAW))

    assert succeeded, (
        'closed-loop goal (%.2f, %.2f, yaw %.2f) did not report success '
        '(xy_err=%.3f, dyaw=%.3f, pose dx=%.3f dy=%.3f)'
        % (GOAL_X, GOAL_Y, GOAL_YAW, error_xy, dyaw, dx, dy))
    assert error_xy < GOAL_XY_TOLERANCE, (
        'closed-loop goal (%.2f, %.2f, yaw %.2f): xy error %.3f m exceeds the '
        '%.2f tolerance (dx=%.3f dy=%.3f)'
        % (GOAL_X, GOAL_Y, GOAL_YAW, error_xy, GOAL_XY_TOLERANCE, dx, dy))
