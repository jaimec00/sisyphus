# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The generated navigate action carries the semantic seam, and only that.

``robot_nav`` owns the behaviour. This package owns the wire shape: a location
name in, a success flag and an error string out, and no pose the brain could
drive to directly.
"""


def test_navigate_to_location_fields_are_the_semantic_seam():
    """The goal names a location; the result reports success and a reason."""
    from robot_nav_interfaces.action import NavigateToLocation

    assert set(NavigateToLocation.Goal.get_fields_and_field_types()) == {
        'location'}
    assert set(NavigateToLocation.Result.get_fields_and_field_types()) == {
        'success', 'error'}
    assert NavigateToLocation.Feedback.get_fields_and_field_types() == {}
