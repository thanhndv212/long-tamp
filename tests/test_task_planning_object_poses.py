"""Geometric predicates from observed object poses (#137, ADR-0014)."""

import math

import pytest

from long_tamp.tasks.task_planning import (
    AtTolerance,
    Box,
    CompositeWorldState,
    GeometricState,
    ObservedPose,
    OnTolerance,
    Spot,
)
from long_tamp.tasks.task_planning.predicates import format_state
from tests.pose_source_checks import check_pose_source

CUBE = Box((0.02, 0.02, 0.02))
TRAY = Box((0.10, 0.05, 0.01))


class Table(dict):
    def object_poses(self):
        return dict(self)


def quat(axis, angle):
    s = math.sin(angle / 2)
    return tuple(s * a for a in axis) + (math.cos(angle / 2),)


def atoms(source, **kwargs):
    return {str(atom) for atom in GeometricState(source, **kwargs)()}


def test_source_contract():
    check_pose_source(Table(a=ObservedPose((0, 0, 0))), ["a"])


def test_stack_atoms():
    table = Table(
        a=ObservedPose((0, 0, 0.02)),
        b=ObservedPose((0.005, 0, 0.06)),
        c=ObservedPose((0, 0.005, 0.10)),
    )
    assert atoms(table, shapes=dict.fromkeys("abc", CUBE)) == {
        "on(b, a)",
        "on(c, b)",
        "clear(c)",
    }


def test_moved_object_changes_the_atoms():
    table = Table(a=ObservedPose((0, 0, 0.02)), b=ObservedPose((0, 0, 0.06)))
    state = GeometricState(table, shapes={"a": CUBE, "b": CUBE})
    assert format_state(state()) == "{clear(b), on(b, a)}"
    table["b"] = ObservedPose((0.15, 0, 0.02))
    assert format_state(state()) == "{clear(a), clear(b)}"


@pytest.mark.parametrize(
    ("gap", "height", "expected"),
    [(0.009, 0.01, True), (0.011, 0.01, False), (0.011, 0.02, True)],
)
def test_on_height_tolerance(gap, height, expected):
    table = Table(a=ObservedPose((0, 0, 0.02)), b=ObservedPose((0, 0, 0.06 + gap)))
    found = atoms(table, shapes={"a": CUBE, "b": CUBE}, on=OnTolerance(height=height))
    assert ("on(b, a)" in found) is expected


@pytest.mark.parametrize(
    ("x", "margin", "expected"),
    [(0.019, 0.0, True), (0.025, 0.0, False), (0.025, 0.01, True)],
)
def test_on_margin(x, margin, expected):
    table = Table(a=ObservedPose((0, 0, 0.02)), b=ObservedPose((x, 0, 0.06)))
    found = atoms(table, shapes={"a": CUBE, "b": CUBE}, on=OnTolerance(margin=margin))
    assert ("on(b, a)" in found) is expected


def test_on_uses_the_supports_yaw():
    """The tray is long in x; turned by 90 degrees it is long in y."""
    shapes = {"tray": TRAY, "b": CUBE}
    cube = ObservedPose((0, 0.08, 0.04))
    straight = Table(tray=ObservedPose((0, 0, 0.01)), b=cube)
    turned = Table(
        tray=ObservedPose((0, 0, 0.01), quat((0, 0, 1), math.pi / 2)), b=cube
    )
    assert "on(b, tray)" not in atoms(straight, shapes=shapes)
    assert "on(b, tray)" in atoms(turned, shapes=shapes)


def test_on_a_support_lying_on_its_side():
    """On its side (rolled by 90 degrees) the tray's top is 5 cm up, 2 cm wide."""
    shapes = {"tray": TRAY, "b": CUBE}
    tray = ObservedPose((0, 0, 0.05), quat((1, 0, 0), math.pi / 2))
    top = Table(tray=tray, b=ObservedPose((0.08, 0, 0.12)))
    assert "on(b, tray)" in atoms(top, shapes=shapes)
    top["b"] = ObservedPose((0.08, 0.03, 0.12))
    assert "on(b, tray)" not in atoms(top, shapes=shapes)


def test_nothing_is_on_a_tilted_support():
    shapes = {"tray": TRAY, "b": CUBE}
    table = Table(
        tray=ObservedPose((0, 0, 0.05), quat((0, 1, 0), 0.4)),
        b=ObservedPose((0, 0, 0.05 + 0.01 / math.cos(0.4) + 0.02)),
    )
    assert "on(b, tray)" not in atoms(table, shapes=shapes)
    assert "on(b, tray)" in atoms(table, shapes=shapes, on=OnTolerance(tilt=0.5))


def test_box_center_offset():
    """A mug modelled from its base: the origin is at the bottom."""
    mug = Box((0.04, 0.04, 0.05), center=(0, 0, 0.05))
    table = Table(mug=ObservedPose((0, 0, 0)), b=ObservedPose((0, 0, 0.12)))
    assert "on(b, mug)" in atoms(table, shapes={"mug": mug, "b": CUBE})


def test_at_position_and_angle():
    turned = quat((0, 0, 1), 0.3)
    table = Table(a=ObservedPose((0.015, 0, 0), turned))
    spots = {"any": Spot((0, 0, 0)), "straight": Spot((0, 0, 0), (0, 0, 0, 1))}
    assert atoms(table, spots=spots) == {"at(a, any)"}
    loose = AtTolerance(angle=0.35)
    assert atoms(table, spots=spots, at=loose) == {"at(a, any)", "at(a, straight)"}
    assert atoms(table, spots=spots, at=AtTolerance(position=0.01)) == set()


def test_at_ignores_the_quaternions_sign():
    table = Table(a=ObservedPose((0, 0, 0), (0, 0, 0, -1)))
    assert atoms(table, spots={"s": Spot((0, 0, 0), (0, 0, 0, 1))}) == {"at(a, s)"}


def test_at_predicate_name():
    table = Table(a=ObservedPose((0, 0, 0)))
    found = atoms(table, spots={"tray": Spot((0, 0, 0))}, at_predicate="placed_at")
    assert found == {"placed_at(a, tray)"}


def test_unseen_and_doubtful_objects_have_no_atoms():
    table = Table(
        a=ObservedPose((0, 0, 0.02)), b=ObservedPose((0, 0, 0.06), confidence=0.3)
    )
    shapes = dict.fromkeys("abc", CUBE)
    state = GeometricState(table, shapes=shapes, spots={"s": Spot((0, 0, 0.06))})
    assert format_state(state()) == "{clear(a)}"
    assert state.unobserved() == {"b", "c"}
    sure = GeometricState(table, shapes=shapes, min_confidence=0.2)
    assert format_state(sure()) == "{clear(b), on(b, a)}"


def test_wrong_frame_raises():
    state = GeometricState(Table(a=ObservedPose((0, 0, 0), frame="camera")))
    with pytest.raises(ValueError, match="'camera'"):
        state()


def test_in_a_composite_world_state():
    table = Table(a=ObservedPose((0, 0, 0)))
    world = CompositeWorldState(
        lambda: ["holds(left, b/h)"],
        GeometricState(table, spots={"s": Spot((0, 0, 0))}),
    )
    assert format_state(world()) == "{at(a, s), holds(left, b/h)}"


@pytest.mark.parametrize(
    "build",
    [
        lambda: ObservedPose((0, 0)),
        lambda: ObservedPose((0, 0, math.nan)),
        lambda: ObservedPose((0, 0, 0), (0, 0, 0, 0)),
        lambda: ObservedPose((0, 0, 0), confidence=1.5),
        lambda: Box((0.1, 0, 0.1)),
        lambda: AtTolerance(position=-1),
        lambda: OnTolerance(height=math.nan),
        lambda: GeometricState(Table(), spots={"two words": Spot((0, 0, 0))}),
    ],
)
def test_invalid_values_raise(build):
    with pytest.raises(ValueError):
        build()
