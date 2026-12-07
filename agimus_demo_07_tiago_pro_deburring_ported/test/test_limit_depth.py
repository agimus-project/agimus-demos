"""Depth limit of the tool position reference used when releasing the force."""

import numpy as np
import pinocchio as pin

from agimus_demo_07_tiago_pro_deburring_ported.planner.trajectory_generators.utils import (
    limit_depth,
)

AXIS = np.array([0.988, -0.152, 0.007]) / np.linalg.norm([0.988, -0.152, 0.007])
LIMIT = np.array([0.869, -0.2745, 0.738])
R = pin.rpy.rpyToMatrix(0.1, -0.2, 0.3)


def test_deeper_pose_moved_back_onto_the_limit_plane():
    target = pin.SE3(R, LIMIT + 0.006 * AXIS + np.array([0.0, 0.0, 0.002]))
    limited = limit_depth(target, LIMIT, AXIS)
    assert abs(np.dot(limited.translation - LIMIT, AXIS)) < 1e-12
    # Only moved along the axis, rotation kept.
    depth = np.dot(target.translation - LIMIT, AXIS)
    np.testing.assert_allclose(
        limited.translation, target.translation - depth * AXIS, atol=1e-12
    )
    np.testing.assert_array_equal(limited.rotation, R)


def test_pose_not_deeper_is_returned_unchanged():
    for depth in (0.0, -0.001, -0.05):
        pose = pin.SE3(R, LIMIT + depth * AXIS)
        assert limit_depth(pose, LIMIT, AXIS) is pose


def test_retraction_path_follows_plan_once_outside():
    """A straight retraction from the deep target: clamped while deeper than
    the limit, untouched once it is out."""
    target = LIMIT + 0.006 * AXIS
    depths = []
    for s in np.linspace(0.0, 0.05, 51):
        pose = pin.SE3(R, target - s * AXIS)
        out = limit_depth(pose, LIMIT, AXIS)
        depths.append(np.dot(out.translation - LIMIT, AXIS))
        if s >= 0.006:
            assert out is pose
    assert max(depths) <= 1e-12
    assert np.all(np.diff(depths) <= 1e-12)  # never goes back in
