"""RoboCerebra's row B inputs (#162): noisy object poses, written goals."""

import copy
import json
import math

import numpy as np
import pytest

from long_tamp.eval.robocerebra_goals import StepScene, WrittenGoals, write_step_goal
from long_tamp.eval.robocerebra_perception import NoisyClient, PoseNoise
from long_tamp.grasping import xyzquat_to_pose
from long_tamp.tasks.task_planning.language import GoalError

TRAY = [0.1, -0.5, 0.42, 0.0, 0.0, 0.0, 1.0]
MUG = [0.2, 0.3, 0.45, 0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)]


def region(name, body):
    return {
        "region": name,
        "site": {"pos": [0.1, -0.5, 0.43], "size": [1, 1, 1], "body": body},
        "box": {
            "center": [0.1, -0.5, 0.43],
            "half_extents": [0.1, 0.1, 0.01],
            "z_range": [0.40, 0.49],
        },
        "points": [[0.2, -0.4, 0.424], [0.0, -0.6, 0.424]],
        "height": 0.424,
    }


class Env:
    """The env client's surface, two objects at rest."""

    def __init__(self):
        self.obs = {
            "tray_1_pos": np.array(TRAY[:3]),
            "tray_1_quat": np.array(TRAY[3:]),
            "tray_1_to_robot0_eef_pos": np.zeros(3),
            "tray_1_to_robot0_eef_quat": np.zeros(4),
            "mug_1_pos": np.array(MUG[:3]),
            "mug_1_quat": np.array(MUG[3:]),
            "object-state": np.zeros(14),
            "robot0_eef_pos": np.array([0.0, 0.0, 1.0]),
            "robot0_eef_quat": np.array([0.0, 0.0, 0.0, 1.0]),
        }
        self.manifest = {
            "objects": {
                "tray_1": {"body": "tray_1_main", "pose": TRAY},
                "mug_1": {"body": "mug_1_main", "pose": MUG},
            },
            "regions": [region("tray_1_contain_region", "tray_1_main"), region("table_region", "table")],
        }
        self.calls = []

    def reset(self, step=0, seed=None):
        self.calls.append(("reset", step, seed))
        return {"obs": self.obs}

    def step(self, action):
        return {"obs": self.obs, "all_done": False}

    def check(self):
        return {"all_done": False}

    def export_scene(self):
        return {"files": {}, "manifest": self.manifest}


def noisy(noise=PoseNoise(), seed=0):
    env = Env()
    client = NoisyClient(env, noise)
    return env, client, client.reset(step=0, seed=seed)["obs"]


def test_observations_are_noisy_and_leak_no_exact_pose():
    env, client, obs = noisy()
    assert not np.allclose(obs["mug_1_pos"], MUG[:3], atol=1e-6)
    np.testing.assert_allclose(obs["mug_1_pos"], MUG[:3], atol=0.03)
    assert "object-state" not in obs
    assert not any("_to_robot0_eef_" in key for key in obs)
    np.testing.assert_array_equal(obs["robot0_eef_pos"], [0.0, 0.0, 1.0])
    np.testing.assert_array_equal(env.obs["mug_1_pos"], MUG[:3])  # not changed in place
    assert client.check() == {"all_done": False}


def test_noise_repeats_with_the_seed_and_changes_each_step():
    _, client, first = noisy(seed=3)
    second = client.step(np.zeros(7))["obs"]
    assert not np.allclose(first["mug_1_pos"], second["mug_1_pos"])
    np.testing.assert_array_equal(noisy(seed=3)[2]["mug_1_pos"], first["mug_1_pos"])
    assert not np.allclose(noisy(seed=4)[2]["mug_1_pos"], first["mug_1_pos"])


def test_noise_has_the_given_spread():
    _, client, _ = noisy(PoseNoise(0.004, 0.0))
    seen = np.array([client.step(np.zeros(7))["obs"]["mug_1_pos"] for _ in range(1500)])
    np.testing.assert_allclose(seen.std(axis=0), 0.004, rtol=0.1)
    np.testing.assert_allclose(seen.mean(axis=0), MUG[:3], atol=5e-4)


def test_export_agrees_with_the_observation_and_carries_the_objects_regions():
    env, client, obs = noisy()
    before = copy.deepcopy(env.manifest)
    manifest = client.export_scene()["manifest"]
    assert env.manifest == before
    np.testing.assert_allclose(manifest["objects"]["mug_1"]["pose"][:3], obs["mug_1_pos"], atol=1e-9)
    on_tray, on_table = manifest["regions"]
    assert on_table == before["regions"][1]  # a fixture's: known exactly
    # The tray's region stays where it was relative to the tray.
    seen = xyzquat_to_pose(manifest["objects"]["tray_1"]["pose"])
    local = np.linalg.inv(xyzquat_to_pose(TRAY)) @ [0.1, -0.5, 0.43, 1.0]
    np.testing.assert_allclose(on_tray["box"]["center"], (seen @ local)[:3], atol=1e-9)
    rise = on_tray["box"]["center"][2] - 0.43
    assert on_tray["height"] == pytest.approx(0.424 + rise)
    assert on_tray["box"]["z_range"] == pytest.approx([0.40 + rise, 0.49 + rise])


def test_a_motionless_scene_does_not_look_shifted():
    from long_tamp.eval.robocerebra_conditions import ObservedObjects, ShiftDetector

    _, client, obs = noisy(PoseNoise(0.01, 0.02))
    source, found = ObservedObjects(["tray_1", "mug_1"]), []
    detector = ShiftDetector(jump=max(0.05, 10 * client.position_noise))
    for _ in range(1000):
        source.update(obs)
        found += detector(source.object_poses(), obs["robot0_eef_pos"])
        obs = client.step(np.zeros(7))["obs"]
    assert found == []


SCENE = StepScene(
    objects=("butter_1", "chefmate_8_frypan_1"),
    regions=("cabinet_1_top_region", "table_region"),
    joints=("cabinet_1_top_region",),
)


class Writer:
    def __init__(self, *goals):
        self.goals, self.feedback = list(goals), []

    def write_goal(self, instruction, vocabulary, feedback):
        self.feedback.append(list(feedback))
        return self.goals.pop(0)


def test_a_step_goal_comes_back_in_the_benchmarks_terms():
    writer = Writer(["pour(butter_1, chefmate_8_frypan_1)"])
    goal = write_step_goal("Place butter into frypan", writer, SCENE)
    assert goal == ["pour", "butter_1", "chefmate_8_frypan_1"]


@pytest.mark.parametrize(
    "goal",
    [
        ["pick(table_region)"],  # not movable
        ["in(butter_1, chefmate_8_frypan_1)"],  # not a region
        ["open(butter_1)"],  # no joint
        ["pour(butter_1, butter_1)"],
        ["not pick(butter_1)"],
        ["pick(butter_1)", "in(butter_1, table_region)"],
        ["pick(milk_1)"],
        [],
    ],
)
def test_a_goal_the_scene_cannot_have_goes_back_with_the_reason(goal):
    writer = Writer(goal, ["pick(butter_1)"])
    assert write_step_goal("Pick up the butter", writer, SCENE) == ["pick", "butter_1"]
    assert writer.feedback[1]
    with pytest.raises(GoalError):
        write_step_goal("Pick up the butter", Writer(goal, goal, goal), SCENE)


INFO = {
    "case": "Ideal/case1",
    "steps": ["Pick up the butter", "Pour out the milk", "Place it on the table"],
    "goal": {"butter_1": [["pick", "butter_1"], ["in", "butter_1", "table_region"]]},
    "goal_steps": {"butter_1": [0, 2]},
    "spans": [],
}


def goals():
    written = WrittenGoals("test:model")
    answers = {INFO["steps"][0]: ["pick", "butter_1"], INFO["steps"][2]: ["on", "butter_1", "table_region"]}

    def write(text):
        if text not in answers:
            raise GoalError("no such effect")
        return answers[text]

    written.write(INFO["case"], INFO["steps"], write)
    return written


def test_the_policy_gets_the_written_goals_and_the_runner_keeps_its_own(tmp_path):
    goals().save(tmp_path / "goals.json", summary={})
    written = WrittenGoals.load(tmp_path / "goals.json")
    seen = []
    written.policy(lambda env, info, segment, limit: seen.append(info))(None, INFO, 0, 150)
    assert seen[0]["goal"] == {"butter_1": [["pick", "butter_1"], ["on", "butter_1", "table_region"]]}
    assert seen[0]["goal_steps"] == {"butter_1": [0, 2]}
    assert INFO["goal"]["butter_1"][1][0] == "in"
    assert json.loads((tmp_path / "goals.json").read_text())["cases"]["Ideal/case1"][1]["error"]


def test_goals_are_scored_on_the_steps_that_have_one():
    rows = goals().score(INFO)
    assert [(row["step"], row["ok"]) for row in rows] == [(0, True), (2, False)]


def test_goals_of_other_steps_are_refused():
    with pytest.raises(ValueError, match="other steps"):
        goals().info({**INFO, "steps": ["Pick up the milk"]})
    with pytest.raises(KeyError, match="Mix/case1"):
        goals().info({**INFO, "case": "Mix/case1"})
