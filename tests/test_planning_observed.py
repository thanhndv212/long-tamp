"""The planning scene from observed poses (#138): real Pinocchio collision
geometry, no HPP."""

from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")

from long_tamp.mission import (  # noqa: E402
    BaseMissionDomain,
    MissionRunner,
    MissionScene,
)
from long_tamp.planning.observed import (  # noqa: E402
    ObservationRejected,
    PlacementTolerance,
    place_observed,
)
from long_tamp.tasks.task_planning import (  # noqa: E402
    NoisyPoses,
    ObservedPose,
)
from long_tamp.tasks.task_planning.predicates import parse_atom  # noqa: E402

HALF = 0.02  # half the side of a cube [m]; the table's top is at z = 0
CUBES = ("a", "b", "c")
CLEARANCE = PlacementTolerance().clearance
CLOSE = 0.0011  # two settling steps, rounded up


def scene():
    """Three cubes in a row on a table, 0.2 m apart."""
    model, geometry = pin.Model(), pin.GeometryModel()
    geometry.addGeometryObject(
        pin.GeometryObject(
            "table/top_0",
            0,
            pin.SE3(np.eye(3), np.array([0, 0, -0.05])),
            coal.Box(2.0, 2.0, 0.1),
        )
    )
    q = []
    for i, name in enumerate(CUBES):
        joint = model.addJoint(
            0, pin.JointModelFreeFlyer(), pin.SE3.Identity(), f"{name}/root_joint"
        )
        box = coal.Box(2 * HALF, 2 * HALF, 2 * HALF)
        geometry.addGeometryObject(
            pin.GeometryObject(f"{name}/base_link_0", joint, pin.SE3.Identity(), box)
        )
        q += [0.2 * i, 0.0, HALF + CLEARANCE, 0.0, 0.0, 0.0, 1.0]
    model.lowerPositionLimit = np.full(model.nq, -1.01)
    model.upperPositionLimit = np.full(model.nq, 1.01)
    geometry.addAllCollisionPairs()
    return model, geometry, q


class Poses:
    def __init__(self, **poses):
        self.poses = poses

    def object_poses(self):
        return self.poses


def at(x, y=0.0, z=HALF, **kwargs):
    return ObservedPose((x, y, z), **kwargs)


def turned(axis, angle):
    v = np.array(axis, dtype=float) * math.sin(angle / 2)
    return (*v.tolist(), math.cos(angle / 2))


def place(source, **kwargs):
    model, geometry, q = scene()
    return place_observed(model, geometry, q, source, CUBES, **kwargs)


def pose_of(result, name):
    i = 7 * CUBES.index(name)
    return np.array(result.q[i : i + 7])


def test_objects_start_where_they_are_seen():
    yaw = turned((0, 0, 1), 0.7)
    result = place(Poses(a=at(-0.3, 0.1, quaternion=yaw), b=at(0.5)))
    assert result.ok
    assert pose_of(result, "a")[:2] == pytest.approx([-0.3, 0.1])
    assert abs(pose_of(result, "a")[3:] @ yaw) == pytest.approx(1.0)
    assert pose_of(result, "b")[:2] == pytest.approx([0.5, 0.0])
    # c has no pose: it stays where it was planned, and the report says so.
    assert result.unseen == ["c"]
    assert pose_of(result, "c")[:2] == pytest.approx([0.4, 0.0])
    assert "kept c: not observed" in result.report()


@pytest.mark.parametrize("error", [-0.008, -0.001, 0.0, 0.001, 0.008])
def test_height_errors_settle_on_the_support(error):
    result = place(Poses(a=at(0.0, z=HALF + error)))
    assert result.ok and not result.unsupported
    assert pose_of(result, "a")[2] == pytest.approx(HALF + CLEARANCE, abs=CLOSE)


def test_a_small_tilt_is_levelled_and_keeps_the_yaw():
    tilt, yaw = turned((1, 0, 0), 0.05), turned((0, 0, 1), 0.7)
    both = pin.Quaternion(np.array(tilt)) * pin.Quaternion(np.array(yaw))
    result = place(Poses(a=at(0.0, quaternion=tuple(both.coeffs()))))
    assert result.ok
    assert abs(pose_of(result, "a")[3:] @ yaw) == pytest.approx(1.0, abs=1e-3)
    assert pose_of(result, "a")[3:5] == pytest.approx([0, 0], abs=1e-9)


def test_a_stack_settles_from_the_bottom_whatever_the_order():
    # Each cube 1 mm into the one below, as soft contacts leave them.
    stack = Poses(
        a=at(0.5, z=5 * HALF - 0.003),
        b=at(0.5, z=HALF - 0.001),
        c=at(0.5, z=3 * HALF - 0.002),
    )
    result = place(stack)
    assert result.ok, result.report()
    heights = [pose_of(result, n)[2] for n in ("b", "c", "a")]
    assert np.diff(heights) == pytest.approx([2 * HALF + CLEARANCE] * 2, abs=CLOSE)


def test_a_penetrating_observation_is_rejected_with_a_fact():
    result = place(Poses(a=at(0.5), b=at(0.51)))
    assert not result.ok
    (rejection,) = result.rejected
    assert rejection.facts in (("penetrates(a, b)",), ("penetrates(b, a)",))
    assert all(parse_atom(f).name == "penetrates" for f in result.facts)
    assert "is seen inside" in result.report()
    # The refused object keeps its planned pose.
    x = 0.2 * CUBES.index(rejection.object)
    assert pose_of(result, rejection.object)[0] == pytest.approx(x)


def test_deep_in_the_table_or_in_an_unseen_object():
    assert place(Poses(a=at(0.0, z=0.0))).facts == ["penetrates(a, table)"]
    result = place(Poses(a=at(0.21)))
    assert result.facts == ["penetrates(a, b)"]
    assert "b (not observed)" in result.report()


def test_toppled_and_out_of_bounds_are_rejected():
    toppled = at(0.0, quaternion=turned((1, 0, 0), math.pi / 2))
    upside_down = at(0.6, quaternion=turned((1, 0, 0), math.pi))
    result = place(Poses(a=toppled, b=at(3.0), c=upside_down))
    assert sorted(result.facts) == ["out_of_bounds(b)", "tilted(a)", "tilted(c)"]
    anywhere = PlacementTolerance(tilt=math.pi)
    assert place(Poses(a=toppled, c=upside_down), tolerance=anywhere).ok


def test_held_unsure_and_floating_objects():
    source = Poses(a=at(0.21), b=at(0.5, confidence=0.2), c=at(-0.5, z=0.3))
    result = place(source, held={"a"})
    assert result.ok
    assert (result.held, result.unseen, result.unsupported) == (["a"], ["b"], ["c"])
    assert pose_of(result, "a")[0] == 0.0
    assert pose_of(result, "c")[2] == pytest.approx(0.3)


def test_other_frames_and_bad_tolerances_raise():
    with pytest.raises(ValueError, match="frame"):
        place(Poses(a=replace(at(0.0), frame="camera")))
    with pytest.raises(ValueError, match="sink"):
        PlacementTolerance(sink=-1.0)


def test_noisy_poses_always_give_a_collision_free_start():
    model, geometry, _ = scene()
    truth = Poses(a=at(0.0), b=at(0.2), c=at(0.2, z=3 * HALF))
    data, geometry_data = model.createData(), geometry.createData()
    for seed in range(30):
        result = place(NoisyPoses(truth, position=0.002, angle=0.02, seed=seed))
        assert result.ok, result.report()
        q = np.array(result.q)
        assert not pin.computeCollisions(model, data, geometry, geometry_data, q, False)


# -- the mission runner --------------------------------------------------------


def runner(grasps=None):
    model, geometry, q = scene()
    task = SimpleNamespace(
        robot=SimpleNamespace(model=lambda: model, geomModel=lambda: geometry),
        task_config=SimpleNamespace(OBJECTS=list(CUBES)),
        config_gen=SimpleNamespace(configs={"q_init": list(q)}),
        q_init=list(q),
    )
    planner = SimpleNamespace(
        grasp_tracker=SimpleNamespace(current_grasps=dict(grasps or {}))
    )
    refiner = SimpleNamespace(q_scene_init=list(q))
    domain = BaseMissionDomain()
    return MissionRunner(domain, MissionScene(task, planner, list(q)), refiner=refiner)


def test_the_runner_starts_from_the_observed_poses():
    run = runner({"arm/gripper": "c/handle", "left/gripper": None})
    observed = run.observe_start(Poses(a=at(-0.3), c=at(0.9)))
    assert observed.held == ["c"]
    assert pose_of(observed, "a")[0] == pytest.approx(-0.3)
    # Every copy of the scene's initial configuration follows.
    assert run.scene.q_init == observed.q
    assert run.scene.task.q_init == observed.q
    assert run.scene.task.config_gen.configs["q_init"] == observed.q
    assert run.refiner.q_scene_init == observed.q


def test_the_runner_refuses_a_penetrating_observation():
    run = runner()
    before = list(run.scene.q_init)
    with pytest.raises(ObservationRejected, match="is seen inside") as error:
        run.observe_start(Poses(a=at(0.0, z=0.0)))
    assert error.value.facts == ["penetrates(a, table)"]
    assert run.scene.q_init == run.scene.task.q_init == before


def test_the_runner_refuses_a_source_that_sees_nothing():
    run = runner()
    before = list(run.scene.q_init)
    with pytest.raises(ValueError, match="sees none"):
        run.observe_start(Poses(a=at(-0.3, confidence=0.1)))
    assert run.scene.q_init == before
