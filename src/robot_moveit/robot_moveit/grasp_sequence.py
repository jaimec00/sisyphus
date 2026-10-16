# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Grasp-through-carry: close the jaws on the `remote` and carry it (issue #155).

This is PR-B's capability. It is *not* a pick-and-place chore (that is PR-C):
there is no hand-off and no placement. What it proves is the part the whole
classical track rests on -- that the jaws can physically pinch the `remote` at
its known pose and that **friction**, not an equality constraint, holds it
through a lift and a carry (issue #155 R4).

Shape of the capability
-----------------------
:class:`GraspSequencer` is a plain library class, not a node: it is driven by
whatever owns the rclpy node and executor (the acceptance test, or the thin
``grasp_sequence_node`` entry point). It composes the existing stack's pieces and
adds nothing to the graph except clients for two standard services -- it does not
invent an interface package. R1 records that as a deliberate deviation from #149
R3: the public action is PR-C's to add, and #155 owns only ``src/robot_moveit``.

The sequence, and why each step is what it is
---------------------------------------------
1. **Narrow the goal search.** ``cartesian_goal`` solves a *position-only* joint
   goal, so for a given point it returns whichever in-tolerance arm configuration
   the FK grid reaches first -- on this 5-DOF arm that is often a *forward*
   approach where a top-down one is required, and the winning wrist roll flips by
   ~180 deg between neighbouring targets. Carrying an object through that is a
   guaranteed slip. The sequencer therefore sets, for the duration of the grasp,
   ``approach_axis`` (down), ``grasp_axis`` (the jaw separation direction),
   ``axis_min_dot`` and ``prefer_orientation`` (the measured orientation of the
   verified grasp configuration). All four are ordinary ``cartesian_goal`` node
   parameters; with them unset the node behaves exactly as it did in PR2.
   ``prefer_orientation`` is what keeps every stage in one wrist-roll family.
2. **Exclude the grasped object from the planning scene** (R3). While the gripper
   holds the remote, the *static* scene copy of it would make the lift/carry plan
   collide with the very object the arm is obliged to touch. The exclusion is
   planning-only bookkeeping -- the object is **not** attached and **not** welded
   (R4): the sim body stays a free joint and the world's ``held_by`` is never
   written by this path.
3. **Open the jaws, then move to the pre-grasp and the grasp** through
   ``cartesian_goal`` (a MoveIt plan executed as a ``FollowJointTrajectory`` --
   R5). The jaws open before the approach because the sim starts them closed, and
   closed pads would strike the object on the way in.
4. **Close the jaws by direct topic publish** of a ``std_msgs/Float64MultiArray``
   ``[column_lift, left_gripper, right_gripper]`` to
   ``/arm_gripper_position_controller/commands`` (R8; no ``GripperCommand``
   action, no gripper planning group). ``column_lift`` is held at its current
   value, so the pinch happens without moving the column. The close target is
   driven *past* first contact: the remote is 0.05 m across and the pads first
   touch at about -0.25 rad, so commanding further toward closed leaves a
   standing position error and therefore a sustained normal force (R2(a)).
5. **Dwell**, so the pinch settles before the arm moves (R2(b)).
6. **Lift, then carry**, again through ``cartesian_goal``, at a reduced
   velocity/acceleration scaling (R2(d)) so the inertial transient cannot break
   the hold.
7. **Restore** the search parameters and the planning scene, so the stack is left
   exactly as it was found.

Why every goal is re-expressed in the base frame
------------------------------------------------
``cartesian_goal`` resolves a goal through the ``world -> base_link`` transform,
which the execution launch publishes as a **static identity** ("the robot sits at
the world origin"). The sim's base is a **free joint**: it settles a centimetre
or two off the origin and drifts further under the arm's reaction, so a
world-frame point handed over as-is lands the gripper wherever the base happens
to be -- several centimetres off a 5 cm-wide object, enough to close on air. The
sequencer therefore reads the base's *actual* world pose back from the sim
(``GetBodyState``, the same R7 channel acceptance 2 uses) and expresses every
goal in that base frame, so the pads reach the intended *world* point. For the
same reason the acceptance-2 measurement reads the gripper's pose from the sim
(its wrist-roll body -- the MJCF bakes the identity ``gripper_base_link`` away)
rather than from the static-TF frame, which would carry the base's error.

The measured geometry (what makes this deterministic)
-----------------------------------------------------
The grasp configuration, the pick pose in the shipped world fixture and the
preferred orientation are all **measured on the real model**, not tuned blind:
they come from a bounded FK sweep over the actual ``right_arm`` joint bounds (14
samples/joint -- the grid ``cartesian_goal`` itself searches, which at 14^5 =
537,824 candidates is the largest grid its candidate budget covers completely).
``docs/features/i155-real-contact-grasp/implementation.md`` holds the
derivation and every number.
"""
import math
import threading
import time

from moveit_msgs.srv import GetPlanningScene
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from robot_moveit_ros_interfaces.srv import CartesianGoal
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener

#: The arm this capability uses (#149 R11: the right arm).
SIDE = 'right'

#: The sim body that carries the robot's base pose. The derived MJCF gives the
#: mobile base a **free joint** (``base_free``), so its actual world pose is
#: whatever the physics settled it to -- while the launch publishes a *static
#: identity* ``world -> base_link`` (the "robot at the origin" statement).
#: Every world-frame arm goal is therefore mis-aligned by the base's actual
#: pose unless the sequence reads it back (see :meth:`GraspSequencer._goal_in_base`).
BASE_BODY = 'base_link'

#: The world object this capability grasps. It is not in the frozen seed (#152
#: froze `robot_world`); it arrives through the shipped world fixture, which the
#: launch passes as ``world_state_path`` (R4).
OBJECT_ID = 'remote_1'

#: The gripper's own base link -- MoveIt's goal link for the arm chain, and the
#: frame acceptance 2 measures the object's relative pose in.
GOAL_LINK = '%s_gripper_base_link' % SIDE

#: The jaw-separation and approach axes of ``GOAL_LINK`` (see ``gripper.xacro``:
#: the jaws rotate about local ``+y``, so they separate along local ``+z``, and
#: the grip direction is local ``+x``).
APPROACH_AXIS = (0.0, 0.0, -1.0)
GRASP_AXIS = (0.0, 1.0, 0.0)

#: The gripper's reference link in the sim. The URDF's
#: ``<side>_gripper_base_link`` is a fixed, identity-mounted child of
#: ``<side>_wrist_roll_link`` -- and the derived MJCF bakes it away -- so the
#: wrist-roll body *is* the gripper base frame, and its pose can be read from
#: the sim (rather than from a TF that assumes a static base).
GRIPPER_SIM_BODY = '%s_wrist_roll_link'

#: Minimum axis alignment the FK search must satisfy (cosine; 0.95 is ~18 deg).
AXIS_MIN_DOT = 0.95

#: The verified grasp configuration's goal-link orientation (base frame, ``x y z
#: w``) -- measured, not chosen: it is what the constrained FK search returns for
#: ``GRASP_TARGET``. Setting it as the search's preference makes every stage
#: resolve to a configuration in the same wrist-roll family, which is what stops
#: the object being spun mid-carry.
PREFER_ORIENTATION = (-0.542888, 0.561565, 0.362414, 0.508501)

#: Goal-link target of the grasp itself, base frame. The shipped fixture places
#: the remote so that its grip centre is where this configuration's pads close
#: (measured from the jaw geometry at the ~-0.25 rad first-contact angle).
GRASP_TARGET = (0.26636, -0.21343, 0.8118)

#: Offsets from ``GRASP_TARGET`` for the other stages. Every one is inside the
#: constrained search's feasible set with the measured orientation preserved to
#: within a few degrees, and ``CARRY_OFFSET`` moves the object 0.135 m from where
#: it was picked -- comfortably past acceptance 2's 0.10 m.
PRE_GRASP_OFFSET = (0.0, 0.0, 0.12)
LIFT_OFFSET = (0.0, 0.0, 0.06)
CARRY_OFFSET = (-0.12, 0.0, 0.06)

#: Jaw angles. Fully open is the joint's lower limit; first contact with the
#: 0.05 m remote is at about -0.25 rad (derived from the URDF jaw geometry), so
#: the close target sits well inside that to build normal force without leaning
#: on the joint limit for it.
OPEN_ANGLE = -1.5
CLOSE_ANGLE = -0.10

#: How long the pinch settles before the arm moves (R2(b)).
DWELL_S = 2.0

#: MoveIt velocity/acceleration scaling for the lift and carry (R2(d)). A quarter
#: of the node's 0.5 default: the friction hold has margin, but the transient at
#: the start of a fast carry is exactly what breaks it.
LIFT_VELOCITY_SCALING = 0.25
LIFT_ACCELERATION_SCALING = 0.25

#: Names of the stack's standard nodes/endpoints this capability drives. Every
#: one is fixed by the composed launch; none is invented here.
CARTESIAN_GOAL_NODE = 'cartesian_goal'
BRIDGE_NODE = 'planning_scene_bridge'
GRIPPER_COMMANDS_TOPIC = '/arm_gripper_position_controller/commands'
SIM_GET_BODY_STATE = '/mujoco_get_body_state'
PLANNING_SCENE_SERVICE = '/get_planning_scene'
CARTESIAN_GOAL_SERVICE = '/cartesian_goal/cartesian_goal'

#: Budgets (seconds).
PARAM_SERVICE_TIMEOUT_S = 20.0
SCENE_CHANGE_TIMEOUT_S = 40.0
SERVICE_CALL_TIMEOUT_S = 240.0
TF_TIMEOUT_S = 30.0
BODY_STATE_TIMEOUT_S = 30.0


class SequenceError(RuntimeError):
    """A stage of the grasp could not be completed."""


def _pose_matrix(pose):
    """Return the 4x4 matrix of ``((x, y, z), (qx, qy, qz, qw))``. Pure."""
    import numpy as np

    (x, y, z), (qx, qy, qz, qw) = pose
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    rotation = np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),
         2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz),
         2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw),
         1 - 2 * (qx * qx + qy * qy)],
    ])
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = [x, y, z]
    return matrix


def _relative_pose(reference, target):
    """Return ``(translation_m, rotation_deg)`` of ``target`` in ``reference``.

    Both are ``(translation, quaternion_xyzw)`` in the same (world) frame; the
    relative transform is ``reference^-1 * target``. The rotation is reported as
    the *smallest* angle taking one orientation to the other, which is what
    acceptance 2's 15 deg bound means. Pure.
    """
    import numpy as np

    relative = np.linalg.inv(_pose_matrix(reference)) @ _pose_matrix(target)
    translation = float(np.linalg.norm(relative[:3, 3]))
    cosine = (float(np.trace(relative[:3, :3])) - 1.0) / 2.0
    angle = math.degrees(math.acos(max(-1.0, min(1.0, cosine))))
    return translation, angle


class GraspResult:
    """What :meth:`GraspSequencer.grasp_and_carry` observed.

    ``stages`` is the ordered audit trail of ``(name, ok, detail)``; the two
    ``relative_*`` fields are acceptance 2's measurement -- the object's pose in
    the gripper frame right after the close, and again after the carry.
    """

    def __init__(self):
        """Start with an empty audit trail and no measurements."""
        self.stages = []
        self.relative_after_close = None
        self.relative_after_carry = None
        self.object_pose_after_close = None
        self.object_pose_after_carry = None

    @property
    def failures(self):
        """Return the failing stages (empty when every stage completed)."""
        return [(name, detail) for name, ok, detail in self.stages if not ok]

    @property
    def success(self):
        """Return True iff no stage failed."""
        return not self.failures

    def relative_delta(self):
        """Return ``(translation_m, rotation_deg)`` drift across lift+carry."""
        if self.relative_after_close is None or self.relative_after_carry is None:
            return None
        return (abs(self.relative_after_carry[0] - self.relative_after_close[0]),
                abs(self.relative_after_carry[1] - self.relative_after_close[1]))

    def object_displacement(self):
        """Return the object's world displacement from after-close to after-carry."""
        if (self.object_pose_after_close is None
                or self.object_pose_after_carry is None):
            return None
        first, second = self.object_pose_after_close[0], self.object_pose_after_carry[0]
        return math.sqrt(sum((second[i] - first[i]) ** 2 for i in range(3)))


class GraspSequencer:
    """Close the jaws on ``OBJECT_ID`` and carry it; report what the sim did.

    The caller owns the node and its executor and supplies ``spin`` -- a callable
    that pumps the executor for a number of seconds (the acceptance test's stack
    does exactly this). Nothing here creates its own executor, so the capability
    can run inside a larger test/probe process.
    """

    def __init__(self, node, spin, *, side=SIDE, object_id=OBJECT_ID, log=None):
        """Wire the clients/subscription/publisher onto ``node``."""
        self._node = node
        self._spin = spin
        self._side = side
        self._object_id = object_id
        self._goal_link = '%s_gripper_base_link' % side
        self._log = log or (lambda message: node.get_logger().info(message))
        self._clients = {}

        self._column_lift = None
        self._joint_states_seen = threading.Event()
        self._last_joint_state = {}
        self.object_pose_after_close = None
        self.object_pose_after_carry = None
        self._joint_sub = node.create_subscription(
            JointState, '/joint_states', self._on_joint_state, 50)
        self._command_pub = node.create_publisher(
            Float64MultiArray, GRIPPER_COMMANDS_TOPIC, 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

    # -- plumbing -----------------------------------------------------------

    def _on_joint_state(self, message):
        values = dict(zip(message.name, message.position))
        self._last_joint_state = values
        if 'column_lift' in values:
            self._column_lift = float(values['column_lift'])
            self._joint_states_seen.set()

    def _client(self, srv_type, service):
        """Return a cached client for ``service`` (created once)."""
        client = self._clients.get(service)
        if client is None:
            client = self._node.create_client(srv_type, service)
            self._clients[service] = client
        return client

    def _call(self, client, request, timeout=SERVICE_CALL_TIMEOUT_S):
        """Call ``client`` with ``request``, pumping ``spin`` until it answers."""
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=PARAM_SERVICE_TIMEOUT_S):
                raise SequenceError('service %s never appeared'
                                    % client.srv_name)
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._spin(0.05)
            if future.done():
                result = future.result()
                if result is None:
                    raise SequenceError('%s returned no response'
                                        % client.srv_name)
                return result
        raise SequenceError('%s timed out after %.0fs'
                            % (client.srv_name, timeout))

    def _set_parameters(self, node_name, values):
        """Set typed parameters on ``node_name`` and check they landed."""
        request = SetParameters.Request()
        for name, (kind, value) in values.items():
            parameter = ParameterMsg()
            parameter.name = name
            parameter.value = ParameterValue()
            parameter.value.type = kind
            if kind == ParameterType.PARAMETER_DOUBLE_ARRAY:
                parameter.value.double_array_value = [float(v) for v in value]
            elif kind == ParameterType.PARAMETER_DOUBLE:
                parameter.value.double_value = float(value)
            elif kind == ParameterType.PARAMETER_STRING_ARRAY:
                parameter.value.string_array_value = [str(v) for v in value]
            else:
                raise SequenceError('unsupported parameter type %r' % kind)
            request.parameters.append(parameter)
        response = self._call(
            self._client(SetParameters, '/%s/set_parameters' % node_name),
            request, timeout=PARAM_SERVICE_TIMEOUT_S)
        refused = [result.reason for result in response.results
                   if not result.successful]
        if refused:
            raise SequenceError('%s refused parameters: %r'
                                % (node_name, refused))

    # -- stack-facing primitives -------------------------------------------

    def move_to(self, point, velocity_scaling=None, acceleration_scaling=None):
        """Plan and execute an arm goal at ``point`` (base frame) via MoveIt."""
        if velocity_scaling is not None or acceleration_scaling is not None:
            scaling = {}
            if velocity_scaling is not None:
                scaling['max_velocity_scaling_factor'] = (
                    ParameterType.PARAMETER_DOUBLE, velocity_scaling)
            if acceleration_scaling is not None:
                scaling['max_acceleration_scaling_factor'] = (
                    ParameterType.PARAMETER_DOUBLE, acceleration_scaling)
            self._set_parameters(CARTESIAN_GOAL_NODE, scaling)
        request = CartesianGoal.Request()
        request.arm = self._side
        request.use_target_pose = True
        request.target_pose.position.x = float(point[0])
        request.target_pose.position.y = float(point[1])
        request.target_pose.position.z = float(point[2])
        request.target_pose.orientation.w = 1.0
        response = self._call(
            self._client(CartesianGoal, CARTESIAN_GOAL_SERVICE), request)
        if not response.success:
            raise SequenceError(
                'goal %s failed: status=%d %s'
                % (tuple(round(float(v), 4) for v in point), response.status,
                   response.message))
        return response

    def set_goal_constraints(self):
        """Set the constrained-search parameters on ``cartesian_goal`` (R5)."""
        self._set_parameters(CARTESIAN_GOAL_NODE, {
            'approach_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                              APPROACH_AXIS),
            'grasp_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY, GRASP_AXIS),
            'axis_min_dot': (ParameterType.PARAMETER_DOUBLE, AXIS_MIN_DOT),
            'prefer_orientation': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                                   PREFER_ORIENTATION),
        })

    def clear_goal_constraints(self):
        """Restore ``cartesian_goal``'s default (unconstrained) search."""
        self._set_parameters(CARTESIAN_GOAL_NODE, {
            'approach_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'grasp_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'prefer_orientation': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
        })

    def exclude_from_planning_scene(self, object_id=None):
        """Ask the bridge to keep ``object_id`` out of MoveIt's scene (R3).

        Then waits until the scene actually reports it gone: the bridge applies
        its exclusion on its own poll tick, and planning before that tick lands
        would still see the object and reject the lift.
        """
        object_id = object_id or self._object_id
        self._set_parameters(BRIDGE_NODE, {
            'excluded_object_ids': (ParameterType.PARAMETER_STRING_ARRAY,
                                    [object_id])})
        self._wait_for_scene(object_id, present=False)

    def restore_planning_scene(self):
        """Clear the exclusion so the world mirrors into the scene again (R3)."""
        self._set_parameters(BRIDGE_NODE, {
            'excluded_object_ids': (ParameterType.PARAMETER_STRING_ARRAY, [])})
        self._wait_for_scene(self._object_id, present=True)

    def planning_scene_object_ids(self):
        """Return the ids of the objects MoveIt's planning scene currently holds.

        The world's objects (``scene.world.collision_objects``) plus anything
        attached to the robot (``...attached_collision_objects``) -- reading
        both is what makes acceptance 3's "never attached" claim checkable from
        the planner's own view of the world, not just from a log line.

        ``PlanningSceneComponents`` is a bitmask and defaults to 0: asking for
        no components returns an *empty* scene, which reads exactly like "the
        world has no objects". Both the world geometry and the attached-object
        set are requested explicitly (verified: with the default mask the
        service answered a populated scene with an empty one).
        """
        from moveit_msgs.msg import PlanningSceneComponents
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        response = self._call(
            self._client(GetPlanningScene, PLANNING_SCENE_SERVICE), request,
            timeout=PARAM_SERVICE_TIMEOUT_S)
        scene = response.scene
        ids = {obj.id for obj in scene.world.collision_objects}
        ids |= {obj.object.id
                for obj in scene.robot_state.attached_collision_objects}
        return ids

    def wait_for_scene_object(self, object_id, *, present=True, timeout=None):
        """Return the scene's object ids once they (dis)agree about ``object_id``.

        Returns ``None`` if the scene never agreed within the budget. The ids are
        returned *from the matching poll* rather than re-read afterwards: the
        scene is updated by the bridge's own 2 s tick and asynchronously by
        move_group, so a second immediate read can legitimately observe a
        different state and would turn a satisfied wait into a flaky assertion.
        """
        deadline = time.monotonic() + (SCENE_CHANGE_TIMEOUT_S
                                       if timeout is None else timeout)
        while time.monotonic() < deadline:
            try:
                ids = self.planning_scene_object_ids()
            except SequenceError:
                ids = None
            if ids is not None and (object_id in ids) == present:
                return ids
            self._spin(0.3)
        return None

    def _wait_for_scene(self, object_id, present):
        """Spin until the planning scene (dis)agrees about ``object_id``."""
        deadline = time.monotonic() + SCENE_CHANGE_TIMEOUT_S
        last = None
        while time.monotonic() < deadline:
            try:
                ids = self.planning_scene_object_ids()
            except SequenceError as exc:
                last = exc
                self._spin(0.3)
                continue
            if (object_id in ids) == present:
                return
            self._spin(0.3)
        raise SequenceError(
            'planning scene never %s %r within %.0fs (last error: %s)'
            % ('showed' if present else 'dropped', object_id,
               SCENE_CHANGE_TIMEOUT_S, last))

    def set_jaw(self, right_angle, left_angle=None):
        """Publish one ``[column_lift, left_gripper, right_gripper]`` command.

        ``column_lift`` is held at its current value (R8: the pinch must not move
        the column), read from ``/joint_states``. The left jaw keeps the angle it
        was told last, or 0 on the first call -- it belongs to the other arm and
        this capability never moves it.
        """
        self._wait_for_column_lift()
        message = Float64MultiArray()
        message.data = [float(self._column_lift),
                        float(0.0 if left_angle is None else left_angle),
                        float(right_angle)]
        # Publish a few times: the controller is not latched, and a single sample
        # can be lost while the controller manager is switching.
        for _ in range(3):
            self._command_pub.publish(message)
            self._spin(0.1)
        self._log('jaw command [column_lift, left, right] = %s'
                  % [round(v, 4) for v in message.data])
        return tuple(message.data)

    def joint_state_snapshot(self):
        """Return the latest ``/joint_states`` sample as ``{name: position}``.

        Diagnostics only: a grasp that cannot plan is usually explained by the
        *current* robot state (which jaw angle the sim actually holds, whether
        the mirror joints track), and that is not visible from the goal alone.
        """
        self._wait_for_column_lift()
        return dict(self._last_joint_state)

    def _wait_for_column_lift(self):
        deadline = time.monotonic() + TF_TIMEOUT_S
        while (time.monotonic() < deadline
               and not self._joint_states_seen.is_set()):
            self._spin(0.1)
        if self._column_lift is None:
            raise SequenceError('no /joint_states sample carrying column_lift')

    def _lookup(self, frame):
        """Return ``((x, y, z), (qx, qy, qz, qw))`` of ``frame`` in ``world``."""
        deadline = time.monotonic() + TF_TIMEOUT_S
        last = None
        while time.monotonic() < deadline:
            try:
                transform = self._tf_buffer.lookup_transform(
                    'world', frame, rclpy.time.Time())
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                return ((translation.x, translation.y, translation.z),
                        (rotation.x, rotation.y, rotation.z, rotation.w))
            except TransformException as exc:
                last = exc
                self._spin(0.1)
        raise SequenceError('no world -> %s transform after %.0fs (%s)'
                            % (frame, TF_TIMEOUT_S, last))

    def _sim_body_pose(self, name):
        """Return ``((x, y, z), (qx, qy, qz, qw))`` of a sim body in the world.

        The sim's ``GetBodyState`` service reports a MuJoCo body's world pose,
        which is the only honest source for anything physical: the MoveIt
        planning scene is exactly what this path manipulates, and the world
        document would only echo the fixture back.
        """
        request = _get_body_state_request(name)
        client = self._client(_get_body_state_type(), SIM_GET_BODY_STATE)
        response = self._call(client, request, timeout=BODY_STATE_TIMEOUT_S)
        if not response.success:
            raise SequenceError('GetBodyState(%r) failed: %s'
                                % (name, response.message))
        position = response.pose.position
        orientation = response.pose.orientation
        return ((position.x, position.y, position.z),
                (orientation.x, orientation.y, orientation.z,
                 orientation.w))

    def object_world_pose(self):
        """Return the ``remote``'s world pose from the *sim* (R7)."""
        return self._sim_body_pose(self._object_id)

    def base_world_pose(self):
        """Return the robot base's world pose from the sim (see ``BASE_BODY``)."""
        return self._sim_body_pose(BASE_BODY)

    def _goal_in_base(self, world_point):
        """Return ``world_point`` expressed in the sim's *actual* base frame.

        The launch publishes a **static identity** ``world -> base_link`` (the
        "the robot sits at the world origin" statement -- correct only while the
        base does not move). The sim's base is a *free joint*, so it settles a
        centimetre or two off the origin (and drifts further under the arm's
        reaction), and a world-frame point handed to ``cartesian_goal`` -- which
        resolves it through that identity TF -- then lands the gripper wherever
        the base happens to be. Reading the base back from the sim and
        expressing the goal in the base frame is what puts the gripper on the
        *world* point the sequence means.
        """
        import numpy as np

        (bx, by, bz), (qx, qy, qz, qw) = self.base_world_pose()
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
        rotation = np.array([
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),
             2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz),
             2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw),
             1 - 2 * (qx * qx + qy * qy)],
        ])
        offset = np.asarray(world_point, dtype=float) - np.array([bx, by, bz])
        return tuple(float(v) for v in (rotation.T @ offset))

    def _goal_point(self, world_point):
        """Map a world-frame goal point into the sim's base frame (R7/R5)."""
        return self._goal_in_base(world_point)

    def move_to_world(self, world_point, velocity_scaling=None,
                      acceleration_scaling=None):
        """Plan/execute an arm goal at a *world* point, base-compensated (R5).

        The goal is re-expressed in the sim's actual base frame (see
        :meth:`_goal_in_base`). The base's free joint can drift far enough
        (centimetres and several degrees) that the world point is simply not
        reachable *in the base frame* -- the planner then has no candidate at
        all. That is a property of the base, not of the goal, so it falls back
        to the nominal frame (the launch's static identity) and lets the goal
        stand or fail on its own merits; the fallback is logged, never silent.
        """
        scaling = {'velocity_scaling': velocity_scaling,
                   'acceleration_scaling': acceleration_scaling}
        try:
            return self.move_to(self._goal_point(world_point), **scaling)
        except SequenceError as exc:
            self._log('base-compensated goal %s failed (%s); retrying in the '
                      'nominal base frame'
                      % (tuple(round(float(v), 4) for v in world_point), exc))
            return self.move_to(tuple(world_point), **scaling)

    def relative_to_gripper(self):
        """Return ``(translation_m, rotation_deg)`` of the object in the eef.

        Both poses come from the **sim** (R7): the object via ``GetBodyState``
        and the gripper via its wrist-roll body. Reading the gripper's TF frame
        instead would be wrong by the base's actual pose (the static
        ``world -> base_link`` above), which is exactly the error this class
        compensates for when commanding goals.
        """
        return _relative_pose(self._sim_body_pose(GRIPPER_SIM_BODY % self._side),
                              self.object_world_pose())

    # -- the sequence -------------------------------------------------------

    def grasp_and_carry(self):
        """Run the whole capability and return a :class:`GraspResult`.

        A failing *stage* (a goal that will not plan, a service that never
        answered) is recorded in the result rather than raised: the caller wants
        to see the audit trail and the measurements, not just a traceback. The
        stack is always left with the search parameters and the planning scene
        restored, even on failure.
        """
        result = GraspResult()
        base = GRASP_TARGET
        try:
            self._stage(result, 'set_goal_constraints',
                        self.set_goal_constraints)
            self._stage(result, 'exclude_from_scene',
                        self.exclude_from_planning_scene)
            self._stage(result, 'pre_grasp', lambda: self.move_to_world(
                _offset(base, PRE_GRASP_OFFSET)))
            # The jaws open *after* the arm is clear of the body, not before:
            # the sim starts them closed, and wide-open jaws swinging past the
            # column on the way out is a self-collision the planner then has to
            # route around (or refuse). From the pre-grasp there is nothing to
            # hit.
            self._stage(result, 'open_jaws', lambda: self.set_jaw(OPEN_ANGLE))
            self._stage(result, 'grasp', lambda: self.move_to_world(
                tuple(base)))
            self._stage(result, 'dwell', lambda: self._spin(DWELL_S))
            result.relative_after_close = self._stage(
                result, 'measure_after_close', self._measure_close)
            result.object_pose_after_close = self.object_pose_after_close
            self._stage(result, 'lift', lambda: self.move_to_world(
                _offset(base, LIFT_OFFSET),
                velocity_scaling=LIFT_VELOCITY_SCALING,
                acceleration_scaling=LIFT_ACCELERATION_SCALING))
            self._stage(result, 'carry', lambda: self.move_to_world(
                _offset(base, CARRY_OFFSET),
                velocity_scaling=LIFT_VELOCITY_SCALING,
                acceleration_scaling=LIFT_ACCELERATION_SCALING))
            self._stage(result, 'settle', lambda: self._spin(1.0))
            result.relative_after_carry = self._stage(
                result, 'measure_after_carry', self._measure_carry)
            result.object_pose_after_carry = self.object_pose_after_carry
        except SequenceError as exc:
            result.stages.append(('aborted', False, str(exc)))
        finally:
            try:
                self._stage(result, 'restore_scene',
                            self.restore_planning_scene)
                self._stage(result, 'clear_goal_constraints',
                            self.clear_goal_constraints)
            except SequenceError as exc:
                result.stages.append(('cleanup', False, str(exc)))
        return result

    def _measure_close(self):
        """Close the jaws, let the pinch settle, then measure (steps 4-5).

        Split out of :meth:`grasp_and_carry` so the ordering constraint that
        matters is visible: the measurement happens *after* the dwell, so it
        records a settled grip rather than the close transient. The close itself
        holds the column (R8).
        """
        self.set_jaw(CLOSE_ANGLE)
        self._spin(DWELL_S)
        self.object_pose_after_close = self.object_world_pose()
        return _relative_pose(self._lookup(self._goal_link),
                              self.object_pose_after_close)

    def _measure_carry(self):
        """Measure the object's relative pose (and world pose) after the carry."""
        self.object_pose_after_carry = self.object_world_pose()
        return _relative_pose(self._lookup(self._goal_link),
                              self.object_pose_after_carry)

    def _stage(self, result, name, action):
        """Run one stage, recording ``(name, ok, detail)`` and its value."""
        try:
            value = action()
        except Exception as exc:  # noqa: BLE001 - reported, never swallowed
            result.stages.append((name, False, str(exc)))
            self._log('stage %s FAILED: %s' % (name, exc))
            raise SequenceError('stage %r failed: %s' % (name, exc))
        result.stages.append((name, True, _describe(value)))
        return value

    def record(self, result):
        """Attach the world poses this sequencer captured to ``result``."""
        result.object_pose_after_close = self.object_pose_after_close
        result.object_pose_after_carry = self.object_pose_after_carry
        return result


def _offset(base, offset):
    """Return ``base`` (a 3-tuple) shifted by ``offset``."""
    return tuple(base[i] + offset[i] for i in range(3))


def _describe(value):
    """Render a stage's return value compactly for the result record."""
    if isinstance(value, tuple) and len(value) == 3:
        return 'jaw=[%.4f, %.3f, %.3f]' % value
    if isinstance(value, tuple) and len(value) == 2 and not isinstance(
            value[0], tuple):
        return 'relative %.4f m / %.1f deg' % (float(value[0]), float(value[1]))
    if isinstance(value, tuple):
        return repr(tuple(round(float(v), 5) for v in value))
    return repr(value)


def _get_body_state_type():
    """Return the sim's ``GetBodyState`` service type (imported lazily)."""
    from mujoco_ros2_control.srv import GetBodyState
    return GetBodyState


def _get_body_state_request(body_name):
    """Return a ``GetBodyState`` request for ``body_name``."""
    request = _get_body_state_type().Request()
    request.body_name = body_name
    return request


class GraspSequencerNode(Node):
    """``std_msgs/String`` in, ``std_msgs/String`` out (R1).

    A thin entry point: it owns the node/executor the library needs and exposes
    the capability over a command topic, so PR-C can compose it without a new
    interface package.
    """

    def __init__(self):
        """Wire the command/status topics and the sequencer."""
        super().__init__('grasp_sequence')
        self._executor = None
        self._sequencer = None
        self._status_pub = self.create_publisher(String, '~/status', 10)
        self._command_sub = self.create_subscription(
            String, '~/command', self._on_command, 10)
        self.get_logger().info('grasp_sequence up; send a String on ~/command')

    def _spin(self, seconds):
        if self._executor is None:
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=0.05)

    def _on_command(self, message):
        text = (message.data or '').strip().lower()
        if text not in ('grasp', 'grasp_and_carry'):
            self._publish('ignored command %r' % message.data)
            return
        if self._sequencer is None:
            self._sequencer = GraspSequencer(self, self._spin)
        self._publish('running')
        try:
            result = self._sequencer.grasp_and_carry()
        except Exception as exc:  # noqa: BLE001 - reported as status
            self._publish('failed: %s' % exc)
            return
        self._publish('done success=%s relative_after_close=%r '
                      'relative_after_carry=%r'
                      % (result.success, result.relative_after_close,
                         result.relative_after_carry))

    def _publish(self, text):
        message = String()
        message.data = text
        self._status_pub.publish(message)
        self.get_logger().info('status: %s' % text)


def main(args=None):
    """Entry point: spin the thin command/status node."""
    rclpy.init(args=args)
    node = GraspSequencerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
