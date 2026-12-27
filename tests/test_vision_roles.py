"""The roles that look at the scene (#145): contracts, checkers, fallbacks,
and what a mission does with their answers. No model is called."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_mission_domain import GRIPPER, START  # noqa: E402
from test_mission_runner import (  # noqa: E402
    ScriptedBackend,
    _task_planner_or_skip,
    toy_plan,
    toy_runner,
)

from long_tamp.ai import AIConnectionError, Image  # noqa: E402
from long_tamp.execution import PlanExecutor  # noqa: E402
from long_tamp.tasks.task_planning.language import Grounding, Vocabulary  # noqa: E402
from long_tamp.tasks.task_planning.vision import (  # noqa: E402
    Diagnosis,
    FailureRequest,
    StepRequest,
    Verdict,
    VisionRoles,
    check_diagnosis,
    check_verdict,
    diagnose_failure,
    ground_in_scene,
    outcome_facts,
    possible_causes,
    verify_step,
)

PICK = (f"grasped({GRIPPER}, mug)", "not placed_at(mug, table)")
CELL = Vocabulary({"placed_at": 2}, ("cube1", "cube2", "tray"))


def png(n: int) -> Image:
    return Image(b"\x89PNG\r\n\x1a\n" + bytes([n]))


class Model:
    """A client that replays answers (an exception is raised) and keeps what
    it was asked: (role, prompt, images)."""

    def __init__(self, *answers):
        self.answers = list(answers)
        self.asked = []

    def complete_json(self, system, user, schema, role="", images=()):
        self.asked.append((role, user, list(images)))
        answer = self.answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer


def verdict(outcome, *missing):
    return {"outcome": outcome, "missing": list(missing), "reason": "seen"}


class Camera:
    """Numbered views."""

    def __init__(self):
        self.taken = 0

    def __call__(self):
        self.taken += 1
        return png(self.taken)


# -- grounder ------------------------------------------------------------------


def test_the_visual_grounder_sees_the_image_and_is_checked():
    model = Model(
        {"objects": ["the red cube"], "unmatched": []},
        {"objects": ["cube2"], "unmatched": []},
    )
    outcome = ground_in_scene("move the red one", CELL, [png(1)], model)
    assert outcome.value == Grounding(("cube2",))
    assert outcome.fallback is None and len(outcome.attempts) == 2
    assert [images for _, _, images in model.asked] == [[png(1)]] * 2
    assert "unknown object" in model.asked[1][1]


def test_the_visual_grounder_falls_back_to_names():
    broken = Model(AIConnectionError("down"))
    text = Model({"objects": ["cube1"], "unmatched": []})
    outcome = ground_in_scene("move it", CELL, [png(1)], broken, text_client=text)
    assert outcome.value.objects == ("cube1",) and "down" in outcome.fallback
    assert text.asked[0][2] == []
    # no model at all, or no image: names in the instruction
    for images, client in (([png(1)], None), ([], Model())):
        outcome = ground_in_scene("move cube 2", CELL, images, client)
        assert outcome.value.objects == ("cube2",) and outcome.fallback


# -- verifier ------------------------------------------------------------------


@pytest.mark.parametrize(
    "answer, reason",
    [
        (Verdict("maybe"), "unknown outcome"),
        (Verdict("failure"), "must list"),
        (Verdict("failure", ("placed_at(mug, moon)",)), "not an expected effect"),
        (Verdict("success", PICK[:1]), "can't list"),
        (Verdict("unsure", PICK[:1]), "can't list"),
    ],
)
def test_a_verdict_is_checked(answer, reason):
    assert reason in check_verdict(answer, PICK)[0]


def test_the_verifier_compares_before_and_after():
    model = Model(verdict("failure"), verdict("failure", PICK[0]))
    outcome = verify_step(StepRequest("pick mug", PICK, png(1), png(2)), model)
    assert outcome.value == Verdict("failure", PICK[:1], "seen")
    role, prompt, images = model.asked[0]
    assert role == "verify" and images == [png(1), png(2)]
    assert all(effect in prompt for effect in PICK)


def test_the_verifier_is_unsure_without_a_usable_answer():
    request = StepRequest("pick mug", PICK, png(1), png(2))
    assert verify_step(request).value.outcome == "unsure"
    for answers in (
        [AIConnectionError("down")],
        [verdict("failure", "x(y)")] * 2,
        [["not an object"], {}],
    ):
        outcome = verify_step(request, Model(*answers))
        assert outcome.value.outcome == "unsure" and outcome.fallback


def test_missing_effects_become_facts():
    assert outcome_facts([PICK[0], "holds(g, mug/handle)"]) == [
        f"grasp_missed({GRIPPER}, mug)",
        "grasp_missed(g, mug)",
    ]
    assert outcome_facts(["placed_at(mug, tray)", f"not {PICK[0]}"]) == [
        "not_achieved(placed_at, mug, tray)",
        f"still_holds(grasped, {GRIPPER}, mug)",
    ]


# -- diagnoser -----------------------------------------------------------------

FAILED = {
    "step": "pick mug",
    "capability": "pick",
    "parameters": {"gripper": GRIPPER, "object": "mug", "region": "table"},
    "facts": [],
}


def test_the_causes_are_a_closed_list():
    causes = possible_causes(FAILED, PICK, ("mug", "apple"))
    assert list(causes) == [f"grasp_missed({GRIPPER}, mug)", "in_the_way(apple)"]
    # A step that never moved can't have missed; reported facts aren't asked.
    assert list(possible_causes(FAILED, PICK, ("mug", "apple"), False)) == [
        "in_the_way(apple)"
    ]
    known = {**FAILED, "facts": ["in_the_way(apple)"]}
    assert "in_the_way(apple)" not in possible_causes(known, PICK, ("mug", "apple"))
    assert check_diagnosis(Diagnosis("in_the_way(mug)"), causes)
    assert not check_diagnosis(Diagnosis(None), causes)


def test_the_diagnoser_picks_a_listed_cause_or_none():
    causes = possible_causes(FAILED, PICK, ("mug", "apple"))
    request = FailureRequest(FAILED, causes, png(3))
    model = Model(
        {"cause": "gremlins(mug)", "reason": ""},
        {"cause": "in_the_way(apple)", "reason": "in front"},
    )
    outcome = diagnose_failure(request, model)
    assert outcome.value == Diagnosis("in_the_way(apple)", "in front")
    assert model.asked[0][2] == [png(3)] and "not a listed cause" in model.asked[1][1]
    none = diagnose_failure(request, Model({"cause": "none", "reason": ""}))
    assert none.value.cause is None and none.fallback is None
    down = diagnose_failure(request, Model(AIConnectionError("down")))
    assert down.value.cause is None and down.fallback
    assert diagnose_failure(request).fallback == "no model"


# -- in a mission --------------------------------------------------------------


def seeing(runner, **clients):
    runner.vision = VisionRoles(Camera(), clients)
    return runner.vision


def test_roles_are_chosen_per_mission():
    with pytest.raises(ValueError, match="unknown vision roles"):
        VisionRoles(Camera(), {"paint": Model()})
    vision = VisionRoles.from_models(
        Camera(), {"ground": "openai:m", "verify": "openai:m"}, sdk=object()
    )
    assert vision.client("ground") is vision.client("verify")
    assert vision.client("diagnose") is None
    runner, _ = toy_runner()
    vision = seeing(runner)  # none on: nothing is photographed
    assert runner.run_mission(document=toy_plan(runner), backend=ScriptedBackend())[
        "success"
    ]
    assert vision.capture.taken == 0


def test_a_verified_mission_runs_as_before():
    runner, _ = toy_runner()
    model = Model(verdict("success"), verdict("unsure"))
    vision = seeing(runner, verify=model)
    result = runner.run_mission(document=toy_plan(runner), backend=ScriptedBackend())
    assert result["success"]
    assert [entry["outcome"] for entry in vision.log] == ["success", "unsure"]
    assert [images for _, _, images in model.asked] == [
        [png(1), png(2)],
        [png(3), png(4)],
    ]


def test_a_grasp_seen_missing_is_retried():
    _task_planner_or_skip()
    runner, planner = toy_runner()
    model = Model(verdict("failure", PICK[0]), verdict("success"), verdict("success"))
    seeing(runner, verify=model)
    backend = ScriptedBackend()
    result = runner.run_with_repair(
        None, rounds=3, mission={"backend": backend}, goal=["placed_at(mug, tray)"]
    )
    assert result["success"], result
    assert result["retries"] == 1 and result["blocked"] == []
    assert result["failures"][0]["facts"] == [f"grasp_missed({GRIPPER}, mug)"]
    assert backend.started == ["pick mug", "pick mug", "place mug"]
    assert backend.observed == [True]  # the world was observed before the retry


def test_an_effect_seen_missing_is_not_recorded():
    runner, _ = toy_runner()
    missing = "placed_at(mug, tray)"
    seeing(runner, verify=Model(verdict("success"), verdict("failure", missing)))
    result = runner.run_mission(document=toy_plan(runner), backend=ScriptedBackend())
    assert not result["success"]
    failure = result["failure"]
    assert failure["step"] == "place mug" and failure["capability"] == "place"
    assert failure["facts"] == ["not_achieved(placed_at, mug, tray)"]
    assert missing not in runner.world_atoms()


def test_a_broken_camera_does_not_stop_the_mission():
    def broken():
        raise RuntimeError("unplugged")

    runner, _ = toy_runner()
    model = Model()
    runner.vision = VisionRoles(broken, {"verify": model})
    result = runner.run_mission(document=toy_plan(runner), backend=ScriptedBackend())
    assert result["success"] and model.asked == []
    assert runner.vision.log[0] == {"role": "camera", "error": "unplugged"}


def test_a_diagnosis_joins_the_facts_and_can_trigger_the_retry():
    missed = f"grasp_missed({GRIPPER}, mug)"
    runner, planner = toy_runner()
    seeing(runner, diagnose=Model({"cause": missed, "reason": "empty hand"}))
    backend = ScriptedBackend(fail_step="pick mug", facts=("stalled(mug)",))
    result = runner.run_mission(document=toy_plan(runner), backend=backend)
    assert result["failure"]["facts"] == ["stalled(mug)", missed]
    assert backend.observed == [True]  # recovered, as from a reported miss
    assert planner.grasp_tracker.current_grasps == {GRIPPER: None}


def test_the_diagnoser_is_not_asked_when_repair_already_knows():
    runner, _ = toy_runner()
    model = Model()
    seeing(runner, diagnose=model)
    facts = (f"grasp_missed({GRIPPER}, mug)",)
    backend = ScriptedBackend(fail_step="pick mug", facts=facts)
    result = runner.run_mission(document=toy_plan(runner), backend=backend)
    assert result["failure"]["facts"] == list(facts) and model.asked == []


def test_a_planning_failure_is_diagnosed_without_a_missed_grasp():
    runner, _ = toy_runner(fail=["pick mug"], recorded=START)
    model = Model({"cause": "in_the_way(apple)", "reason": ""})
    seeing(runner, diagnose=model)
    result = runner.run_mission(document=toy_plan(runner), backend=ScriptedBackend())
    assert result["failure"]["facts"][-1] == "in_the_way(apple)"
    assert "grasp_missed" not in model.asked[0][1]


def test_verifying_excludes_planning_ahead():
    runner, _ = toy_runner()
    seeing(runner, verify=Model())
    with pytest.raises(ValueError, match="plan_ahead"):
        runner.run_mission(
            document=toy_plan(runner), backend=ScriptedBackend(), plan_ahead=True
        )
    with pytest.raises(ValueError, match="plan_ahead"):
        PlanExecutor(None, plan_ahead=True, after_motion=lambda nodes: None)


def test_an_instruction_is_grounded_in_the_view():
    _task_planner_or_skip()
    runner, _ = toy_runner()
    view = Model({"objects": ["mug"], "unmatched": []})
    seeing(runner, ground=view)
    text = Model(
        {"goal": ["placed_at(mug, tray)"], "unsupported": ""},
        {"avoid": [], "reason": ""},
    )
    text.spec = "openai:fake"
    goal, constraints = runner.understand_instruction(
        "put the blue one on the tray", client=text
    )
    assert goal == ["placed_at(mug, tray)"] and constraints == []
    assert view.asked[0][2] == [png(1)]
    assert "The instruction refers to: mug." in text.asked[0][1]
