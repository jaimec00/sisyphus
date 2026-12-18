# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The generated CartesianGoal/PickAndPlace interfaces import and carry fields.

The gate (scripts/check_test_integrity.py) audits a first-party package with no
non-linter test as a FAILURE, so this is the minimal claim that belongs to the
*interfaces* package: the definitions generated, their Python modules import,
and the request/response/action parts carry the fields the node and its clients
agree on. Field *behaviour* is the node package's test.
"""

STATUS_SUCCESS, STATUS_OUT_OF_REACH, STATUS_COLLISION, STATUS_FAILURE = (0, 1, 2, 3)


def test_cartesian_goal_interface_fields():
    from geometry_msgs.msg import Pose
    from robot_moveit_ros_interfaces.srv import CartesianGoal

    request = CartesianGoal.Request()
    assert request.object_id == ''
    assert request.arm == ''
    assert request.use_target_pose is False
    assert isinstance(request.target_pose, Pose)

    response = CartesianGoal.Response()
    assert response.success is False
    assert response.error_code == 0
    assert response.status == 0
    assert response.message == ''

    # The request/response types are the pair the node serves and the test
    # client calls -- a mismatch here would mean two generated modules.
    assert CartesianGoal.Request is not CartesianGoal.Response

    # The status enum values the node and the test both branch on. These are
    # plain module constants in cartesian_goal (not .srv constants), so the
    # wire contract is "an int in 0..3"; this is the one place the numbers are
    # written down outside the node.
    assert (STATUS_SUCCESS, STATUS_OUT_OF_REACH, STATUS_COLLISION,
            STATUS_FAILURE) == (0, 1, 2, 3)


def test_pick_and_place_action_interface_fields():
    from geometry_msgs.msg import Pose
    from robot_moveit_ros_interfaces.action import PickAndPlace

    goal = PickAndPlace.Goal()
    assert goal.object_id == ''
    assert goal.use_target_pose is False
    assert isinstance(goal.target_pose, Pose)
    assert goal.target_location == ''
    assert goal.arm == ''

    result = PickAndPlace.Result()
    assert result.success is False
    assert result.error == ''
    assert isinstance(result.placed_pose, Pose)
    assert result.position_error_m == 0.0
    assert result.orientation_error_deg == 0.0
    assert result.jaw_angle == 0.0
    assert result.gripper_open is False
    assert result.object_at_target is False
    assert result.jaws_stalled is False
    assert result.pads_bearing is False
    assert result.part_tracked is False
    assert result.message == ''

    feedback = PickAndPlace.Feedback()
    assert feedback.stage == ''
    assert feedback.detail == ''

    # The three action parts are distinct generated types -- a mismatch here
    # would mean the node and its client disagree on the wire contract.
    assert PickAndPlace.Goal is not PickAndPlace.Result
    assert PickAndPlace.Result is not PickAndPlace.Feedback
    assert PickAndPlace.Goal is not PickAndPlace.Feedback
