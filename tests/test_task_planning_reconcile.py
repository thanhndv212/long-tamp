"""Which observations to believe (#140, ADR-0018): held objects follow the
grasp tracker, old observations expire."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from long_tamp.tasks.task_planning import (
    Box,
    FreePoses,
    FreshPoses,
    GeometricState,
    GraspTrackerState,
    ObservedPose,
    Spot,
)
from tests.pose_source_checks import check_pose_source

CUBE = Box((0.02, 0.02, 0.02))
SPOTS = {"left": Spot((0.0, 0.0, 0.02)), "right": Spot((0.3, 0.0, 0.02))}


class Seen(dict):
    def object_poses(self):
        return dict(self)


def cube(x, z=0.02, stamp=0.0):
    return ObservedPose((x, 0.0, z), stamp=stamp)


def geometry(source):
    return GeometricState(source, spots=SPOTS, shapes={"a": CUBE, "b": CUBE})


def atoms(source):
    return {str(atom) for atom in geometry(source)()}


# -- occlusion: held objects follow the grasp tracker ------------------------


def test_a_held_object_is_not_where_it_is_seen():
    tracker = SimpleNamespace(current_grasps={"arm/gripper": None})
    seen = Seen(a=cube(0.0), b=cube(0.0, z=0.06))
    source = FreePoses(seen, GraspTrackerState(tracker))
    check_pose_source(source, {"a", "b"})
    assert atoms(source) == {"at(a, left)", "on(b, a)", "clear(b)"}
    # b is picked but still seen above a: a is clear, b is nowhere but in hand
    tracker.current_grasps["arm/gripper"] = "b/top"
    check_pose_source(source, {"a"})
    assert atoms(source) == {"at(a, left)", "clear(a)"}
    assert geometry(source).unobserved() == {"b"}
    tracker.current_grasps["arm/gripper"] = None  # read on every call
    assert "on(b, a)" in atoms(source)


def test_an_object_hidden_by_the_hand_changes_nothing_else():
    tracker = SimpleNamespace(current_grasps={"arm/gripper": "b/top"})
    source = FreePoses(Seen(a=cube(0.0)), GraspTrackerState(tracker))
    assert atoms(source) == {"at(a, left)", "clear(a)"}


def test_grasps_can_name_objects_instead_of_handles():
    source = FreePoses(Seen(a=cube(0.0), b=cube(0.3)), lambda: ["grasped(arm, b)"])
    check_pose_source(source, {"a"})


# -- staleness ---------------------------------------------------------------


def test_an_old_observation_expires():
    seen = Seen(a=cube(0.0, stamp=10.0), b=cube(0.3, stamp=7.9))
    source = FreshPoses(seen, max_age=2.0)
    check_pose_source(source, {"a"})
    assert atoms(source) == {"at(a, left)", "clear(a)"}
    assert geometry(source).unobserved() == {"b"}
    seen["b"] = cube(0.3, stamp=8.0)  # exactly max_age is still fresh
    assert "at(b, right)" in atoms(source)


def test_a_clock_expires_a_source_that_stopped():
    now = [10.0]
    seen = Seen(a=cube(0.0, stamp=10.0))
    timed = FreshPoses(seen, 2.0, clock=lambda: now[0])
    assert set(timed.object_poses()) == {"a"}
    now[0] = 13.0
    assert timed.object_poses() == {}
    # Without one, the newest stamp is "now".
    assert set(FreshPoses(seen, 2.0).object_poses()) == {"a"}


def test_fresh_poses_accepts_no_poses_and_refuses_a_negative_age():
    assert FreshPoses(Seen(), 1.0).object_poses() == {}
    with pytest.raises(ValueError, match="max_age"):
        FreshPoses(Seen(), -1.0)
