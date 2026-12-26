import numpy as np
import pytest

from long_tamp.eval.robocerebra_conditions import (
    Condition,
    ObservedObjects,
    Settling,
    ShiftDetector,
    Shifter,
)
from long_tamp.eval.robocerebra_runner import (
    evaluate_case,
    evaluate_cases,
    merge_results,
)
from tests.pose_source_checks import check_pose_source

MOVABLE = {
    "steps": ["cube_1", "cube_1", "cube_1"],
    "unrelated": ["milk_1"],
    "y": {"cube_1": 0.0, "milk_1": 0.4},
}


class World:
    """Three steps on a cube. An action's x is progress; a segment's
    predicate registers at 5. A shift undoes the progress made."""

    def __init__(self):
        self.log = []

    def load(self, case):
        return {
            "case": case,
            "steps": ["pick", "move", "place"],
            "spans": [[0, 10], [10, 20], [20, 30]],
            "goal": {"cube_1": [["pick", "cube_1"], ["in", "cube_1", "a"], ["in", "cube_1", "b"]]},
            "goal_steps": {"cube_1": [0, 1, 2]},
            "objects": ["cube_1", "milk_1"],
            "movable": MOVABLE,
            "num_steps_wait": 15,
        }

    def _reply(self):
        obs = {"robot0_eef_pos": np.zeros(3)}
        for name, y in self.y.items():
            obs[f"{name}_pos"] = np.array([0.5, y, 0.1])
            obs[f"{name}_quat"] = np.array([0.0, 0, 0, 1])
        return {
            "progress": {"cube_1": self.done},
            "total_completed": self.done,
            "total": 3,
            "all_done": self.done == 3,
            "obs": obs,
        }

    def reset(self, step=0, seed=None, settle=None):
        self.log.append(("reset", settle))
        self.done, self.x, self.y = 0, 0.0, dict(MOVABLE["y"])
        return self._reply()

    def resume(self, step):
        self.log.append(("resume", step))
        resumed = list(range(self.done, step))
        self.done, self.x = max(self.done, step), 0.0
        return {**self._reply(), "resumed": resumed}

    def shift_object(self, obj, y):
        self.log.append(("shift", obj, y))
        self.y[obj] = y
        if obj == "cube_1":
            self.x = -1000.0  # the running plan no longer gets there
        return self._reply()

    def step(self, action):
        self.log.append(("step", float(action[6])))
        self.x += action[0]
        if self.x >= 20:
            self.done, self.x = min(self.done + 1, 3), 0.0
        return self._reply()

    def check(self):
        return self._reply()


class Plan:
    """Reaches the predicate in ``steps`` actions, from where it is made."""

    def __init__(self, env, steps=20):
        self.info = {"status": "planned"}
        self.left = steps
        self.rate = (20 - env.x) / steps

    @property
    def done(self):
        return self.left <= 0

    def __call__(self, obs):
        self.left -= 1
        return np.array([self.rate, 0, 0, 0, 0, 0, 0.5])


def planner(calls):
    def policy(env, info, segment, limit):
        calls.append((segment, limit))
        return Plan(env)

    return policy


def run(case, seeds=(0,), **kwargs):
    env, calls = World(), []
    result = evaluate_case(env, case, planner(calls), seeds=seeds, **kwargs)
    return env, calls, result


@pytest.mark.parametrize(
    "case, shifts, lags, first",
    [
        ("Ideal/case1", False, False, 1),
        ("Random_Disturbance/case1", True, False, 1),
        ("Observation_Mismatching/case1", False, True, 2),
        ("Mix/case1", True, True, 2),
    ],
)
def test_condition_of_case(case, shifts, lags, first):
    condition = Condition.of(case)
    assert condition == Condition(shifts, lags)
    assert [condition.resumes(k) for k in range(3)] == [k >= first for k in range(3)]


def test_shifter_is_seeded_alternates_and_shifts_from_the_built_pose():
    draws = [[Shifter(MOVABLE, 3).draw(k) for k in (1,)] for _ in range(2)]
    assert draws[0] == draws[1]
    shifter = Shifter(MOVABLE, 0)
    drawn = [shifter.draw(1) for _ in range(40)]
    assert {d["object"] for d in drawn} == {"cube_1", "milk_1"}
    for k, d in enumerate(drawn):
        assert d["related"] == (d["object"] == "cube_1")
        sign = 1 if k % 2 else -1
        assert d["y"] == pytest.approx(MOVABLE["y"][d["object"]] + sign * 0.15)
    # A step without a movable object always shifts an unrelated one.
    bare = Shifter({**MOVABLE, "steps": [None, "cube_1"]}, 0)
    assert not any(bare.draw(0)["related"] for _ in range(20))


@pytest.mark.parametrize(
    "movable", [None, {**MOVABLE, "unrelated": []}, {**MOVABLE, "steps": [None]}]
)
def test_shifter_disabled_without_both_kinds(movable):
    assert not Shifter(movable, 0).enabled


def poses(**at):
    source = ObservedObjects(at)
    source.update(
        {f"{n}_pos": np.array(p) for n, p in at.items()}
        | {f"{n}_quat": np.array([0.0, 0, 0, 1]) for n in at}
    )
    return source.object_poses()


def test_observed_objects_is_a_pose_source():
    source = ObservedObjects(["a", "unseen"])
    source.update({"a_pos": np.array([1.0, 2, 3]), "a_quat": np.array([0.0, 0, 0, 1])})
    check_pose_source(source, {"a": ((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0))}, "world")


def test_detector_ignores_carried_dropped_and_reset_objects():
    detector = ShiftDetector()
    assert detector(poses(a=(0, 0, 1)), (0, 0, 1)) == []
    assert detector(poses(a=(0, 0.1, 1)), (0, 0.1, 1)) == []  # carried, fast
    assert detector(poses(a=(0, 0.1, 0.8)), (0, 0.1, 1)) == []  # falling
    assert detector(poses(a=(0, 0.1, 0.8)), (0, 0.4, 1)) == []  # the hand left
    assert detector(poses(a=(0, 0.25, 0.8)), (0, 0.4, 1)) == ["a"]
    detector.reset()
    assert detector(poses(a=(0, 0.9, 0.8)), (0, 0.4, 1)) == []


def test_settling_waits_for_rest_but_not_forever():
    rest = Settling(["a"], gripper=0.5)
    seen = []
    for z in (1.0, 0.9, 0.5, 0.1, 0.1, 0.1):
        seen.append(rest.settled(poses(a=(0, 0, z))))
        assert rest.action()[6] == 0.5
    assert seen == [False, False, False, False, True, True]
    rolling = Settling(["a"], gripper=1.0)
    waited = 0
    while not rolling.settled(poses(a=(0, 0.01 * waited, 0))):
        rolling.action()
        waited += 1
    assert waited == rolling.most


@pytest.mark.parametrize("resume", [True, False])
def test_an_object_shifted_after_resume_triggers_a_replan(resume):
    env, calls, result = run("Random_Disturbance/case1", seeds=range(6), resume=resume)
    shifted = [s for r in result["rollouts"] for s in r["segments"] if "shift" in s]
    assert len(shifted) == 12  # segments 1 and 2 of every rollout, never 0
    assert {s["segment"] for s in shifted} == {1, 2}
    assert {s["shift"]["related"] for s in shifted} == {True, False}
    for s in shifted:
        assert s["shift"]["step"] == 10
        assert s["observed"] == [{"step": 10, "objects": [s["shift"]["object"]]}]
        assert [r["after"] for r in s["replans"]] == [[s["shift"]["object"]]]
        assert s["segment_success"]
    assert result["success_rate"] == 1.0


def test_without_replanning_a_shifted_target_fails():
    _, calls, result = run(
        "Random_Disturbance/case1", seeds=range(6), replan_on_shift=False
    )
    segments = [s for r in result["rollouts"] for s in r["segments"] if "shift" in s]
    assert all(s["segment_success"] != s["shift"]["related"] for s in segments)
    assert not any("observed" in s or "replans" in s for s in segments)
    assert result["replan_on_shift"] is False


def test_lagged_start_jumps_settles_open_and_excludes_step_0():
    env, calls, result = run("Observation_Mismatching/case1")
    assert env.log[:2] == [("reset", 0), ("resume", 1)]
    assert env.log[2:17] == [("step", -1.0)] * 15
    # Step 1 follows without a resume: only step 2 is resumed.
    assert [e for e in env.log if e[0] == "resume"] == [("resume", 1), ("resume", 2)]
    assert not any(e[0] == "shift" for e in env.log)
    rollout = result["rollouts"][0]
    first = rollout["segments"][0]
    assert first["lagged"] and first["steps_used"] == 20
    assert rollout["excluded"] == 1


def test_excluded_subtasks_count_neither_way():
    env = World()
    idle = lambda *_: np.empty((0, 7))  # noqa: E731
    out = evaluate_cases(
        env, ["Observation_Mismatching/case1"], idle, seeds=[0], resume=False
    )
    rollout = out["cases"]["Observation_Mismatching/case1"]["rollouts"][0]
    assert (rollout["total_completed"], rollout["excluded"]) == (1, 1)
    assert rollout["completed_share"] == 0.0
    assert out["summary"]["segments"] == 2  # not the lagged one
    assert out["summary"]["completed_share"] == 0.0


def test_mix_shifts_only_resumed_segments_and_summary_counts_them():
    out = evaluate_cases(World(), ["Mix/case1"], planner([]), seeds=range(8))
    segments = [
        s for r in out["cases"]["Mix/case1"]["rollouts"] for s in r["segments"]
    ]
    assert {s["segment"] for s in segments if "shift" in s} <= {2}
    counts = out["summary"]["shifted_segments"]
    shifted = sum("shift" in s for s in segments)
    assert sum(c["segments"] for c in counts.values()) == shifted
    assert sum(c["replanned"] for c in counts.values()) == shifted


def test_failed_replan_keeps_a_plan_the_shift_did_not_touch():
    class Holding:
        done, info = True, {"status": "planning failed"}

        def __call__(self, obs):
            return np.zeros(7)

    made = []

    def policy(env, info, segment, limit):
        made.append(limit)
        return Plan(env) if limit == 150 else Holding()

    result = evaluate_case(World(), "Random_Disturbance/case1", policy, seeds=range(6))
    segments = [s for r in result["rollouts"] for s in r["segments"] if "shift" in s]
    assert all(s["segment_success"] != s["shift"]["related"] for s in segments)


def test_merge_refuses_runs_with_and_without_replanning():
    parts = [
        evaluate_cases(
            World(),
            ["Random_Disturbance/case1"],
            planner([]),
            seeds=[seed],
            replan_on_shift=replan,
        )
        for seed, replan in ((0, None), (1, False))
    ]
    with pytest.raises(ValueError, match="without replanning mixed"):
        merge_results(parts)
