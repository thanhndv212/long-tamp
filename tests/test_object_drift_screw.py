"""An object moved mid-mission on the screw-assembly cell (#139): the part is
pushed 3 cm in MuJoCo between two steps, the next step is replanned from where
it is seen, and the mission completes.

Needs the PyHPP backend and MuJoCo; skips otherwise. A second seed is tried if
the first fails: the planner's wall-clock budgets make a mission fail now and
then (``test_grasp_release_screw.py``).
"""

import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

try:
    from long_tamp.backends.pyhpp import HAS_PYHPP
except ImportError:
    HAS_PYHPP = False

SCREW_DIR = Path(__file__).resolve().parents[1] / "script" / "screw_assembly"
PUSH = "bootstrap: pick driver:part1:0,-0.03,0"
SEEDS = (1, 2)
TIMEOUT = 600  # s, per mission: about 100 s when nothing goes wrong


@pytest.mark.skipif(not HAS_PYHPP, reason="PyHPP backend not available")
@pytest.mark.slow_planning
def test_the_mission_completes_with_a_part_moved_between_steps(tmp_path):
    pytest.importorskip("mujoco")
    # A copy: building the one-part scene rewrites the generated files.
    cell = tmp_path / "screw_assembly"
    shutil.copytree(
        SCREW_DIR,
        cell,
        ignore=shutil.ignore_patterns("runs*", "results", "__pycache__"),
    )

    arms = "ikea_table_prototype"  # the scene reuses its arms, read only
    (tmp_path / arms).symlink_to(SCREW_DIR.parent / arms)

    def script(*args, **kwargs):
        return subprocess.run([sys.executable, "-u", *args], cwd=cell, **kwargs)

    script("build_scene.py", "--parts", "1", check=True)
    for seed in SEEDS:
        summary, run_dir = tmp_path / f"{seed}.json", tmp_path / f"run-{seed}"
        script(
            *("task_screw_assembly.py", "--no-viewer", "--backend", "mujoco"),
            *("--seed", str(seed), "--inject-move", PUSH),
            *("--summary", str(summary), "--run-dir", str(run_dir)),
            timeout=TIMEOUT,
        )
        result = json.loads(summary.read_text())
        if result["success"]:
            break
    assert result["success"], result["failure"]
    assert result["timing"]["world_drift_replans"] == 1
    assert result["execution"]["screws_driven"] == 2

    events = map(json.loads, (run_dir / "events.jsonl").read_text().splitlines())
    (drift,) = (e for e in events if e["role"] == "world_drift")
    assert "part1" in drift["message"]
    assert drift["metrics"]["object_drift"] == pytest.approx(0.03, abs=0.002)
