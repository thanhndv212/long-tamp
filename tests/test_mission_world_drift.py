"""Objects moved mid-mission (#139, ADR-0017): the runner compares them with
where each step's plan assumes them, and replans from where they are seen.
Real Pinocchio collision geometry, no HPP."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("pinocchio")
pytest.importorskip("coal")

from long_tamp.execution import ExecutionStatus, Feedback, MockBackend  # noqa: E402
from long_tamp.mission import MissionRunner, MissionScene  # noqa: E402
from long_tamp.mission.runner import MAX_WORLD_REPLANS  # noqa: E402
from long_tamp.tasks.refiner import Refinement  # noqa: E402
from long_tamp.tasks.task_planning import (  # noqa: E402
    FreshPoses,
    RecordedFacts,
    displaced,
)
from long_tamp.tasks.task_planning.predicates import Literal  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_mission_domain import GRIPPER, PickPlaceDomain  # noqa: E402
from test_mission_runner import FakePath, FakePlanner, FakeTracker  # noqa: E402
from test_planning_observed import CUBES, HALF, Poses, at, scene  # noqa: E402

TRAY_X = -0.5


def xyz(q, name):
    i = 7 * CUBES.index(name)
    return np.array(q[i : i + 3])


class Refiner:
    """Picking lifts the cube, placing puts it at the tray. Each phase puts the
    cubes nobody holds back at ``q_scene_init``, as the planner does."""

    def __init__(self, planner, q):
        self.planner, self.q_scene_init = planner, list(q)
        self.refined: list[tuple[str, list[float]]] = []
        self.fail: set[int] = set()  # calls that find no path
        self.resume: set[int] = set()  # calls that resume first

    def refine(self, step, q_init):
        self.refined.append((step.label, list(q_init)))
        self.planner._call_start = dict(self.planner.grasp_tracker.current_grasps)
        if len(self.refined) in self.resume:
            # As the planner does: a new tracker, the old one is left behind.
            self.planner.grasp_tracker = FakeTracker(self.planner._call_start)
        grasps = self.planner.grasp_tracker.current_grasps
        verb, name = step.label.split()
        ((gripper, handle),) = step.sequence
        if len(self.refined) in self.fail:
            return Refinement(False, step.label, list(q_init), message="stuck")
        grasps[gripper] = handle
        q, i = list(q_init), 7 * CUBES.index(name)
        if verb == "pick":
            q[i + 2] += 0.3
        else:
            q[i], q[i + 2] = TRAY_X - 0.1 * CUBES.index(name), self.q_scene_init[i + 2]
        phase = {
            "gripper": gripper,
            "handle": handle,
            "paths": [FakePath(q_init, q)],
            "edges": ["approach_12" if handle else "release_21"],
        }
        return Refinement(True, step.label, q, phases=[phase], message="ok")


class World(MockBackend):
    """Cubes that go where the executed plan takes them, then where someone
    puts them: ``moves`` is step label -> {cube: pose} once its motion ran."""

    def __init__(self, q, moves=None):
        super().__init__(rtf=1e6)
        self.moves = dict(moves or {})
        self.poses = self._at(q)
        self.on_check = None
        self.started: list[str] = []

    @staticmethod
    def _at(q):
        return {n: at(*(float(v) for v in xyz(q, n))) for n in CUBES}

    def start(self, command):
        self.started.append(command.step_id)
        end, _ = command.payload.eval(command.payload.length())
        self.poses = {**self._at(end), **self.moves.pop(command.step_id, {})}
        return super().start(command)

    def object_poses(self):
        if self.on_check is not None:
            self.on_check(self)
        return dict(self.poses)


def mission(moves=None):
    model, geometry, q = scene()
    task = SimpleNamespace(
        robot=SimpleNamespace(model=lambda: model, geomModel=lambda: geometry),
        task_config=SimpleNamespace(OBJECTS=list(CUBES)),
        config_gen=SimpleNamespace(configs={"q_init": list(q)}),
        q_init=list(q),
    )
    planner = FakePlanner()
    domain = PickPlaceDomain(objects=("a", "b"))
    facts = RecordedFacts(None, predicates=domain.recorded_predicates)
    facts.apply([Literal.parse(f"placed_at({o}, table)") for o in "ab"])
    runner = MissionRunner(
        domain,
        MissionScene(task, planner, list(q)),
        facts,
        refiner=Refiner(planner, q),
    )
    return runner, World(q, moves)


def tray_plan(runner):
    steps = []
    for obj in "ab":
        cube = {"gripper": GRIPPER, "object": obj}
        steps += [
            ("pick", {**cube, "region": "table"}),
            ("place", {**cube, "region": "tray"}),
        ]
    return runner.domain.planned_document(steps, runner.world_atoms())


def run(runner, world, **kwargs):
    events = []
    result = runner.run_mission(
        document=tray_plan(runner),
        backend=world,
        on_event=events.append,
        **{"max_object_drift": 0.02, **kwargs},
    )
    return result, [e for e in events if e["role"] == "world_drift"]


LABELS = ["pick a", "place a", "pick b", "place b"]


def refined(runner):
    return [label for label, _ in runner.refiner.refined]


@pytest.mark.parametrize("plan_ahead", [False, True])
def test_a_moved_object_is_replanned_from_where_it_is_seen(plan_ahead):
    # b is pushed 5 cm while a is being placed.
    runner, world = mission({"place a": {"b": at(0.25)}})
    result, events = run(runner, world, plan_ahead=plan_ahead)
    assert result["success"], result
    assert refined(runner).count("pick b") == 2
    assert world.started == LABELS  # the stale motion never ran
    assert result["timing"]["world_drift_replans"] == 1
    (event,) = events
    assert "pick" in event["name"] and event["status"] == "FAILURE"
    assert event["metrics"]["object_drift"] == pytest.approx(0.05, abs=1e-4)
    q = [q for label, q in runner.refiner.refined if label == "pick b"][-1]
    assert xyz(q, "b")[0] == pytest.approx(0.25)
    assert xyz(q, "a")[0] == pytest.approx(TRAY_X)  # placed, not reset
    # The later phases put the free objects where the scene has them now.
    task = runner.scene.task
    for copy in (
        runner.scene.q_init,
        task.q_init,
        task.config_gen.configs["q_init"],
        runner.refiner.q_scene_init,
    ):
        assert xyz(copy, "b")[0] == pytest.approx(0.25)
        assert xyz(copy, "c")[0] == pytest.approx(0.4)


def test_objects_within_tolerance_held_or_unseen_are_not_moved():
    runner, world = mission(
        {
            # a is in the hand: it goes where the hand does
            "pick a": {"a": at(0.9), "b": at(0.21)},
            "place a": {"b": at(0.5, confidence=0.1)},
        }
    )
    result, events = run(runner, world)
    assert result["success"] and events == []
    assert refined(runner) == LABELS


@pytest.mark.parametrize("plan_ahead", [False, True])
def test_a_held_object_seen_elsewhere_is_a_fact_not_a_move(plan_ahead):
    runner, world = mission({"pick a": {"a": at(0.9)}})
    result, events = run(runner, world, plan_ahead=plan_ahead)
    assert result["success"] and events == []
    assert refined(runner) == LABELS
    (seen,) = result["disagreements"]
    assert seen["step"] == "place a"
    assert seen["facts"] == [f"seen_away(a, {GRIPPER})"]
    assert "held by" in seen["message"]


@pytest.mark.parametrize("hidden", [{}, {"a": at(0.9, confidence=0.1)}])
def test_a_held_object_hidden_or_barely_seen_is_no_disagreement(hidden):
    runner, world = mission()

    def hide(w):
        if w.started == ["pick a"]:
            del w.poses["a"]
            w.poses.update(hidden)

    world.on_check = hide
    result, _ = run(runner, world)
    assert result["success"] and result["disagreements"] == []


def test_an_expired_pose_is_neither_a_move_nor_a_disagreement():
    old = {"a": at(0.9, stamp=1.0), "b": at(0.25, stamp=1.0)}
    for source, moved in ((lambda w: w, True), (lambda w: FreshPoses(w, 2.0), False)):
        runner, world = mission({"pick a": old})
        world.poses["c"] = at(0.4, stamp=9.0)
        world._at = lambda q: {**World._at(q), "c": at(0.4, stamp=9.0)}
        result, events = run(runner, world, object_source=source(world))
        assert result["success"]
        assert bool(events) is moved
        assert bool(result["disagreements"]) is moved


FALLEN = {"a": at(0.0, 0.3)}


@pytest.mark.parametrize("plan_ahead", [False, True])
def test_a_dropped_object_fails_the_step_that_let_go_of_it(plan_ahead):
    # a falls while it is carried, and stays there.
    runner, world = mission({"pick a": FALLEN, "place a": FALLEN})
    result, events = run(runner, world, plan_ahead=plan_ahead)
    failure = failed(result, "not where it was released: a by")
    assert [d["step"] for d in result["disagreements"]] == ["place a"]
    assert failure["step"] == "place a" and failure["capability"] == "place"
    assert failure["parameters"]["object"] == "a"
    assert failure["facts"] == ["world_drift(a)"] and events == []
    assert runner.domain.retry(failure)
    assert world.started == ["pick a", "place a"]
    # The hand is empty, a is where it was seen, and it isn't on the tray:
    # not even if "pick b" was planned meanwhile.
    assert runner.planner.grasp_tracker.current_grasps == {GRIPPER: None}
    for q in (result["final_config"], runner.scene.q_init):
        assert xyz(q, "a")[:2] == pytest.approx([0.0, 0.3])
        assert xyz(q, "b")[2] == pytest.approx(xyz(runner.scene.q_init, "b")[2])
    assert "placed_at(a, tray)" not in runner.world_atoms()


def test_an_object_grasped_after_a_resume_is_held_not_released():
    # Seen away from the hand after "pick a", whose planning resumed: that is
    # a disagreement. Only "place a" lets go of it.
    runner, world = mission({"pick a": FALLEN, "place a": FALLEN})
    runner.refiner.resume = {1}
    result, _ = run(runner, world)
    assert failed(result, "not where it was released: a by")["step"] == "place a"
    assert world.started == ["pick a", "place a"]


@pytest.mark.parametrize("plan_ahead", [False, True])
def test_an_object_dropped_in_the_last_step_is_no_success(plan_ahead):
    runner, world = mission({"place b": {"b": at(0.0, 0.3)}})
    result, _ = run(runner, world, plan_ahead=plan_ahead)
    failure = failed(result, "not where it was released: b by")
    assert failure["step"] == "place b"
    assert "placed_at(a, tray)" in runner.world_atoms()
    assert "placed_at(b, tray)" not in runner.world_atoms()


def test_a_dropped_object_is_picked_up_from_where_it_is_seen():
    runner, world = mission({"place b": {"b": at(0.0, 0.3)}})
    documents = []

    def plan(state=None, *args, **kwargs):
        if not documents:
            documents.append(tray_plan(runner))
        else:  # what a source of region facts would say: it is on the table
            runner.recorded.apply([Literal.parse("placed_at(b, table)")])
            cube = {"gripper": GRIPPER, "object": "b"}
            steps = [
                ("pick", {**cube, "region": "table"}),
                ("place", {**cube, "region": "tray"}),
            ]
            documents.append(
                runner.domain.planned_document(steps, runner.world_atoms())
            )
        return documents[-1]

    runner.plan_from_goal = plan
    options = {"backend": world, "max_object_drift": 0.02}
    result = runner.run_with_repair(None, 3, options)
    assert result["success"], result
    assert result["retries"] == 1 and len(documents) == 2
    q = [q for label, q in runner.refiner.refined if label == "pick b"][-1]
    assert xyz(q, "b")[:2] == pytest.approx([0.0, 0.3])
    assert "placed_at(b, tray)" in runner.world_atoms()


def test_an_object_dropped_into_another_is_refused_with_its_cause():
    runner, world = mission({"place b": {"b": at(0.39)}})
    before = list(runner.scene.q_init)
    result, _ = run(runner, world)
    failure = failed(result, "not where it was released")
    assert failure["facts"][0] == "world_drift(b)"
    assert any(f.startswith("penetrates(") for f in failure["facts"])
    assert runner.scene.q_init == before


@pytest.mark.parametrize("hidden", [None, at(0.0, 0.3, confidence=0.1)])
def test_a_released_object_nobody_sees_is_believed_placed(hidden):
    runner, world = mission()

    def hide(w):
        if w.started == LABELS:
            w.poses.pop("b", None)
            if hidden is not None:
                w.poses["b"] = hidden

    world.on_check = hide
    result, _ = run(runner, world)
    assert result["success"] and result["disagreements"] == []


@pytest.mark.parametrize("plan_ahead", [False, True])
def test_an_object_moved_during_the_last_step_is_reported(plan_ahead):
    runner, world = mission({"place b": {"a": at(0.0, 0.3)}})
    result, events = run(runner, world, plan_ahead=plan_ahead)
    assert result["success"] and events == []
    (seen,) = result["disagreements"]
    assert seen["step"] == "place b" and seen["facts"] == ["world_drift(a)"]
    assert "from where the mission left it" in seen["message"]


def test_a_source_that_breaks_after_the_last_step_is_reported():
    runner, world = mission()
    reads = []

    def unplug(w):
        reads.append(1)
        if len(reads) == 7:  # four steps, two releases, then the end
            raise RuntimeError("camera unplugged")

    world.on_check = unplug
    result, _ = run(runner, world)
    assert result["success"]
    (seen,) = result["disagreements"]
    assert seen["facts"] == [] and "camera unplugged" in seen["message"]


def test_a_source_that_breaks_at_a_release_fails_the_step():
    runner, world = mission()

    def unplug(w):
        if w.started == LABELS:
            raise RuntimeError("camera unplugged")

    world.on_check = unplug
    result, _ = run(runner, world)
    assert not result["success"]
    assert "placed_at(b, tray)" not in runner.world_atoms()


def test_the_supervisor_sees_the_disagreement(tmp_path):
    runner, world = mission({"pick a": {"a": at(0.9)}, "place a": {"b": at(0.39)}})
    # No task planner needed: this is about what the supervisor is told.
    runner.plan_from_goal = lambda *args, **kwargs: tray_plan(runner)
    result = runner.run_supervised(
        None,
        1,
        {"backend": world, "max_object_drift": 0.02},
        "clear the table",
        ["placed_at(a, tray)", "placed_at(b, tray)"],
        [],
        None,
        tmp_path,
    )
    assert not result["success"]
    fact = f"seen_away(a, {GRIPPER})"
    assert [d["facts"] for d in result["disagreements"]] == [[fact]]
    assert fact in (tmp_path / "escalation.md").read_text()


def test_without_the_option_nothing_is_checked():
    runner, world = mission({"place a": {"b": at(0.25)}})
    result, events = run(runner, world, max_object_drift=None)
    assert result["success"] and events == [] and refined(runner) == LABELS


def test_settling_an_object_is_not_a_move():
    # Seen 8 mm low, as placed by observe_start 9 mm higher: with a 5 mm
    # tolerance it would be "moved" at every step.
    runner, world = mission()
    low = Poses(b=at(0.2, z=HALF - 0.008))
    runner.observe_start(low)

    def settle(w):  # until it is picked
        if "pick b" not in w.started:
            w.poses["b"] = low.poses["b"]

    world.on_check = settle
    result, events = run(runner, world, max_object_drift=0.005)
    assert result["success"] and events == []


def failed(result, message):
    failure = result["failure"]
    assert not result["success"]
    assert message in failure["message"]
    return failure


def test_an_object_moved_into_another_stops_the_mission_with_its_cause():
    runner, world = mission({"place a": {"b": at(0.39)}})
    before = list(runner.scene.q_init)
    result, _ = run(runner, world)
    failure = failed(result, "is seen inside")
    assert failure["step"] == "pick b" and failure["capability"] == "pick"
    assert "world_drift(b)" in failure["facts"]
    assert any(f.startswith("penetrates(") for f in failure["facts"])
    # Retried as it was: whoever moved it may fix it.
    assert runner.domain.retry(failure)
    assert runner.scene.q_init == before
    assert world.started == ["pick a", "place a"]
    assert runner.planner.grasp_tracker.current_grasps == {GRIPPER: None}


def test_an_object_that_keeps_moving_stops_the_mission():
    runner, world = mission()

    def push(w):
        if w.started == ["pick a", "place a"]:
            x = w.poses["b"].position[0]
            w.poses["b"] = at(x, w.poses["b"].position[1] + 0.05)

    world.on_check = push
    result, events = run(runner, world)
    failed(result, f"still moving after {MAX_WORLD_REPLANS} replans")
    assert refined(runner).count("pick b") == 1 + MAX_WORLD_REPLANS
    assert len(events) == MAX_WORLD_REPLANS + 1


def test_a_step_that_no_longer_applies_is_not_replanned():
    runner, world = mission({"place a": {"b": at(0.7)}})

    def taken(w):  # perception also says b left the table
        if refined(runner)[-1] == "pick b":  # planned, not started
            runner.recorded.apply([Literal.parse("not placed_at(b, table)")])

    world.on_check = taken
    result, _ = run(runner, world)
    failure = failed(result, "no longer ready: placed_at(b, table)")
    assert failure["facts"] == ["world_drift(b)"]
    assert refined(runner) == LABELS[:3]


def test_a_failed_replan_starts_over_from_the_step_with_the_object_moved():
    runner, world = mission({"place a": {"b": at(0.25)}})
    runner.refiner.fail = {4}  # the replan of "pick b"
    result, _ = run(runner, world)
    assert not result["success"]
    assert world.started == ["pick a", "place a"]
    assert xyz(result["final_config"], "b")[0] == pytest.approx(0.25)
    assert runner.planner.grasp_tracker.current_grasps == {GRIPPER: None}


def test_a_source_without_poses_is_refused():
    runner, _ = mission()
    with pytest.raises(ValueError, match="needs an ObjectPoseSource"):
        run(runner, MockBackend())


def test_poses_can_come_from_another_source():
    runner, world = mission({"place a": {"b": at(0.25)}})
    blind = MockBackend(rtf=1e6)
    blind.start = lambda command: (
        world.start(command),
        MockBackend.start(blind, command),
    )[1]
    result, events = run(runner, blind, object_source=world)
    assert result["success"], result
    assert len(events) == 1


# -- displaced ---------------------------------------------------------------


def test_displaced_reports_distance_and_turn():
    half_turn = (0.0, 0.0, 1.0, 0.0)
    seen = {"a": at(0.03), "b": at(0.0, quaternion=half_turn), "c": at(0.001)}
    moved = displaced(
        {n: at(0.0) for n in ("a", "b", "c", "unseen")}, seen, distance=0.02, angle=0.2
    )
    assert set(moved) == {"a", "b"}
    assert str(moved["a"]) == "30 mm, 0 deg"
    assert moved["b"].angle == pytest.approx(np.pi)
    assert moved["a"].pose is seen["a"]


def test_displaced_ignores_the_quaternion_sign_and_unsure_poses():
    expected = {"a": at(0.0), "b": at(0.0)}
    seen = {"a": at(0.0, quaternion=(0, 0, 0, -1.0)), "b": at(1.0, confidence=0.4)}
    assert displaced(expected, seen, distance=0.02, angle=0.2) == {}


def test_displaced_refuses_to_compare_frames():
    with pytest.raises(ValueError):
        displaced(
            {"a": at(0.0)}, {"a": at(0.0, frame="camera")}, distance=0.02, angle=0.2
        )


# -- after a missed grasp (#263) -------------------------------------------


class Misses(World):
    """The hand closes on nothing at ``pick a``. ``observed_config`` knows
    exactly where a is (``TRUTH``), which no camera does."""

    TRUTH = at(0.0, 0.5)

    def __init__(self, q):
        super().__init__(q)
        self.asked: list[bool] = []

    def poll(self):
        if self.command is not None and self.command.step_id == "pick a":
            facts = (f"grasp_missed({GRIPPER}, a)",)
            return ExecutionStatus.FAILURE, Feedback(message="missed", facts=facts)
        return super().poll()

    def observed_config(self, q, with_objects=False):
        self.asked.append(with_objects)
        q = list(q)
        if with_objects:
            q[0:3] = self.TRUTH.position
        return q


def miss(camera, **kwargs):
    """Miss a, with ``camera`` as the object source."""
    runner, world = mission()
    world = Misses(runner.scene.q_init)
    before = list(runner.scene.q_init)
    result, _ = run(runner, world, object_source=camera, **kwargs)
    assert not result["success"] and runner.domain.retry(result["failure"])
    return runner, world, result, before


class Camera:
    """Sees ``after`` once the hand has missed, and the scene before that."""

    def __init__(self, **after):
        self.after, self.reads = after, 0

    def object_poses(self):
        self.reads += 1
        if self.reads == 1:  # before "pick a"
            return {}
        if "error" in self.after:
            raise RuntimeError(self.after["error"])
        return dict(self.after)


def test_a_retry_aims_where_the_source_saw_the_object():
    runner, world, result, _ = miss(Camera(a=at(0.0, 0.3)))
    # The joints come from the backend, a from the camera.
    assert world.asked == [False]
    for q in (result["final_config"], runner.scene.q_init):
        assert xyz(q, "a")[:2] == pytest.approx([0.0, 0.3])
    assert result["disagreements"] == []


def test_without_a_source_the_backend_says_where_the_object_is():
    _, world, result, _ = miss(None)
    assert world.asked == [True]
    assert xyz(result["final_config"], "a")[1] == pytest.approx(0.5)


def test_a_missed_object_is_moved_by_less_than_a_drift():
    # 1 cm is no drift at a 2 cm tolerance, but enough to miss the grasp; the
    # same centimetre on b, which nobody missed, changes nothing.
    _, _, result, before = miss(Camera(a=at(0.01), b=at(0.21)))
    q = result["final_config"]
    assert xyz(q, "a")[0] == pytest.approx(0.01)
    assert xyz(q, "b") == pytest.approx(xyz(before, "b"))


def test_another_object_seen_elsewhere_is_moved_too():
    _, _, result, _ = miss(Camera(a=at(0.0, 0.3), b=at(0.0, -0.3)))
    assert xyz(result["final_config"], "b")[:2] == pytest.approx([0.0, -0.3])


@pytest.mark.parametrize(
    "camera, said",
    [
        (Camera(b=at(0.2)), "a was missed and is not seen"),
        (Camera(a=at(0.0, 0.3, confidence=0.1)), "a was missed and is not seen"),
        (Camera(error="unplugged"), "can't see the objects after the miss: unplugged"),
    ],
)
def test_a_missed_object_nobody_sees_is_retried_where_it_was(camera, said):
    _, _, result, before = miss(camera)
    assert xyz(result["final_config"], "a") == pytest.approx(xyz(before, "a"))
    (seen,) = result["disagreements"]
    assert seen["step"] == "pick a" and seen["facts"] == []
    assert said in seen["message"]


def test_a_refused_pose_keeps_the_belief_and_adds_its_cause():
    runner, _, result, before = miss(Camera(a=at(0.39)))  # inside c
    assert xyz(result["final_config"], "a") == pytest.approx(xyz(before, "a"))
    assert runner.scene.q_init == before
    facts = result["failure"]["facts"]
    assert facts[0].startswith("grasp_missed(")
    assert "penetrates(a, c)" in facts
    assert "penetrates(a, c)" in [
        f for d in result["disagreements"] for f in d["facts"]
    ]


def test_the_source_is_used_without_the_drift_check():
    camera = Camera(a=at(0.0, 0.3))
    camera.reads = 1  # nothing looks before the step
    _, _, result, _ = miss(camera, max_object_drift=None)
    assert xyz(result["final_config"], "a")[:2] == pytest.approx([0.0, 0.3])
