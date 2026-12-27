"""The M9 exit test's verdicts (#141): a run completes, or stops with a named
cause and a report; the push must have been noticed either way."""

import json
import sys
from pathlib import Path

import pytest

pytest.importorskip("yaml")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "script/screw_assembly"))
import perception_batch as B  # noqa: E402

SCREWED = [f"screwed(part{p}, part{p}/h_hole{h})" for p in (1, 2) for h in (1, 2)]


def recorded(facts):
    return json.dumps({"predicates": ["screwed"], "facts": facts})


def drift(name):
    return {"role": "world_drift", "message": f"moved: {name} by 41 mm, 1 deg"}


@pytest.fixture
def run_dir(tmp_path):
    (tmp_path / "facts.json").write_text(recorded(SCREWED))
    return tmp_path


def test_pushes_are_seeded_and_go_away_from_the_other_part():
    for seed in range(1, 40):
        part, (dx, dy, dz) = push = B.push_of(seed)
        assert push == B.push_of(seed)
        assert part == ("part1" if seed % 2 else "part2")
        assert -0.015 <= dx <= 0 and dz == 0  # clear of the jig
        assert 0.025 <= (-dy if part == "part1" else dy) <= 0.055


def test_a_completed_run_drove_every_screw_and_noticed_the_push(run_dir):
    done = {"success": True}
    verdict = B.judge(done, [drift("part1")], "part1", run_dir)
    assert verdict["outcome"] == "completed" and verdict["false_world_drift"] == 0
    assert B.judge(done, [], "part1", run_dir)["outcome"] == "unclean"
    (run_dir / "facts.json").write_text(recorded(SCREWED[:3]))
    verdict = B.judge(done, [drift("part1")], "part1", run_dir)
    assert verdict["outcome"] == "unclean" and "3 of 4" in verdict["why"]


def test_a_push_the_camera_missed_may_be_noticed_by_the_grasp(run_dir):
    missed = {"facts": ["grasp_missed(ur10_left/gripper, part1)"]}
    result = {"success": True, "failure": None, "failures": [missed]}
    assert B.judge(result, [], "part1", run_dir)["noticed"] == "grasp_missed"
    assert B.judge(result, [], "part2", run_dir)["outcome"] == "unclean"


def test_seeing_a_missed_part_away_from_the_hand_is_no_false_alarm(run_dir):
    away = {"facts": ["seen_away(part1, ur10_left/gripper)"]}
    result = {"success": True, "failures": [], "disagreements": [away]}
    drifted = B.judge(result, [drift("part1")], "part1", run_dir)
    assert drifted["false_seen_away"] == away["facts"]
    result["failures"] = [{"facts": ["grasp_missed(ur10_left/gripper, part1)"]}]
    assert B.judge(result, [], "part1", run_dir)["false_seen_away"] == []
    result["disagreements"] = [{"facts": ["seen_away(driver, ur10_right/gripper)"]}]
    assert len(B.judge(result, [], "part1", run_dir)["false_seen_away"]) == 1


def test_an_escalation_needs_a_cause_and_a_report(run_dir):
    failure = {"step": "part1 A0: grasp", "facts": ["world_drift(part1)"]}
    result = {
        "success": False,
        "failure": failure,
        "supervisor": {"stopped": "escalate: no model to decide"},
    }
    assert B.judge(result, [], "part1", run_dir)["outcome"] == "unclean"
    (run_dir / "escalation.md").write_text("# Mission stopped")
    assert B.judge(result, [], "part1", run_dir)["outcome"] == "escalated"
    nameless = {**result, "failure": {"step": "x", "facts": []}}
    assert B.judge(nameless, [], "part1", run_dir)["outcome"] == "unclean"
    assert B.judge(None, [], "part1", run_dir)["outcome"] == "unclean"


def test_a_stop_that_has_nothing_to_do_with_the_push_is_unclean(run_dir):
    (run_dir / "escalation.md").write_text("# Mission stopped")
    facts = ["grasp_missed(ur10_right/gripper, driver)"]  # before the push
    result = {
        "success": False,
        "failure": {"step": "ur10_right home (bootstrap)", "facts": facts},
        "supervisor": {"stopped": "escalate: no model to decide"},
    }
    verdict = B.judge(result, [], "part1", run_dir)
    assert verdict["outcome"] == "unclean"
    assert "another reason" in verdict["why"]


def test_false_alarms_are_counted(run_dir):
    away = {"step": "s", "facts": ["seen_away(part2, ur10_left/gripper)"]}
    result = {"success": True, "disagreements": [away]}
    verdict = B.judge(result, [drift("part1"), drift("part2")], "part1", run_dir)
    assert verdict["false_world_drift"] == 1
    assert verdict["false_seen_away"] == away["facts"]
    late = {"step": "s", "facts": ["world_drift(part2)"]}  # after the last step
    result = {"success": True, "disagreements": [late]}
    verdict = B.judge(result, [drift("part1")], "part1", run_dir)
    assert verdict["false_world_drift"] == 1 and verdict["false_seen_away"] == []


def test_the_gate_wants_every_run_and_none_unclean():
    ok, stopped = {"outcome": "completed"}, {"outcome": "escalated"}
    assert B.summarize([ok, stopped], 2)["gate"] == "PASS"
    assert B.summarize([ok], 2)["gate"] == "FAIL"
    assert B.summarize([ok, {"outcome": "unclean"}], 2)["gate"] == "FAIL"


def test_a_miss_goes_away_from_the_other_part_and_needs_a_hand(monkeypatch):
    assert B.miss_of(1) == ("part1", (0.0, -0.10, 0.0))
    assert B.miss_of(2) == ("part2", (0.0, 0.10, 0.0))
    monkeypatch.setattr(sys, "argv", ["perception_batch.py", "--miss"])
    with pytest.raises(SystemExit):
        B.main()


@pytest.mark.parametrize("camera", (False, True))
def test_a_run_watches_noisy_poses_or_images_not_both(monkeypatch, tmp_path, camera):
    ran = []
    monkeypatch.setattr(
        B.subprocess,
        "run",
        lambda cmd, **_: ran.append(cmd) or type("R", (), {"returncode": 1}),
    )
    argv = ["perception_batch.py", "--seeds", "1", "--out", str(tmp_path)]
    monkeypatch.setattr(sys, "argv", argv + ["--camera"] * camera)
    assert B.main() == 1  # no summary: unclean
    assert ("--camera" in ran[0], "--pose-noise" in ran[0]) == (camera, not camera)
    record = json.loads((tmp_path / "seed_001.json").read_text())
    assert record["source"] == ("camera" if camera else "noise")
    assert (record["noise"] is None) == camera
