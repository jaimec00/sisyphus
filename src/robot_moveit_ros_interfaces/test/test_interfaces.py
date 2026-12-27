# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The generated CartesianGoal and PickAndPlace interfaces carry their fields.

``robot_moveit`` owns the behaviour. A renamed or dropped field here would make
the node and its clients disagree on the wire.
"""


def _fields(message_type):
    """Return the generated field names of a request, goal, result, or feedback."""
    return set(message_type.get_fields_and_field_types())


def test_cartesian_goal_fields():
    """The request identifies a target; the response carries the outcome class."""
    from robot_moveit_ros_interfaces.srv import CartesianGoal

    assert _fields(CartesianGoal.Request) == {
        'object_id', 'target_pose', 'use_target_pose', 'arm'}
    assert _fields(CartesianGoal.Response) == {
        'success', 'error_code', 'status', 'message'}


def test_pick_and_place_action_fields():
    """The action goal, result, and feedback match the pick-and-place contract."""
    from robot_moveit_ros_interfaces.action import PickAndPlace

    assert _fields(PickAndPlace.Goal) == {
        'object_id', 'use_target_pose', 'target_pose', 'target_location', 'arm'}
    assert _fields(PickAndPlace.Result) == {
        'success', 'error', 'placed_pose', 'position_error_m',
        'orientation_error_deg', 'jaw_angle', 'gripper_open',
        'object_at_target', 'jaws_stalled', 'pads_bearing', 'part_tracked',
        'message'}
    assert _fields(PickAndPlace.Feedback) == {'stage', 'detail'}
