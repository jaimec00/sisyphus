# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The generated world services carry the fields the node and its clients share.

``robot_world_ros`` owns the behaviour. A renamed or dropped field here would
make the node and its clients disagree on the wire, which the node tests would
only see once a call was made.
"""


def _fields(message_type):
    """Return the generated field names of a request, response, or message."""
    return set(message_type.get_fields_and_field_types())


def test_get_world_is_an_empty_request_and_a_canonical_document():
    """The read path takes no argument and returns the store's JSON."""
    from robot_world_ros_interfaces.srv import GetWorld

    assert _fields(GetWorld.Request) == set()
    assert _fields(GetWorld.Response) == {'world_json'}


def test_update_object_pose_fields():
    """A pose write names the object and the pose, and reports the commit."""
    from robot_world_ros_interfaces.srv import UpdateObjectPose

    assert _fields(UpdateObjectPose.Request) == {'object_id', 'pose'}
    assert _fields(UpdateObjectPose.Response) == {'success', 'error'}


def test_add_object_fields():
    """An add names the object, its label, pose, and whether it is graspable."""
    from robot_world_ros_interfaces.srv import AddObject

    assert _fields(AddObject.Request) == {
        'object_id', 'label', 'pose', 'graspable'}
    assert _fields(AddObject.Response) == {'success', 'error'}


def test_remove_object_fields():
    """A remove names the object and reports the commit."""
    from robot_world_ros_interfaces.srv import RemoveObject

    assert _fields(RemoveObject.Request) == {'object_id'}
    assert _fields(RemoveObject.Response) == {'success', 'error'}


def test_set_start_location_fields():
    """The start-location write names a location, never a pose."""
    from robot_world_ros_interfaces.srv import SetStartLocation

    assert _fields(SetStartLocation.Request) == {'location'}
    assert _fields(SetStartLocation.Response) == {'success', 'error'}
