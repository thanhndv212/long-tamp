"""The screw-assembly cell planned from observed poses (#138): the driver's
grasp is planned with a part where the source sees it, not where the YAML
puts it, and HPP accepts the settled start.

Needs the PyHPP backend; skips otherwise. The grasp is tried a few times:
the planner's wall-clock budgets make it miss now and then
(``test_grasp_release_screw.py``).
"""

import sys
from pathlib import Path

import numpy as np
import pytest

from long_tamp.mission import MissionRunner, MissionScene
from long_tamp.planning import ObservationRejected
from long_tamp.tasks.task_planning import ObservedPose

try:
    from long_tamp.backends.pyhpp import HAS_PYHPP
except ImportError:
    HAS_PYHPP = False

SCREW_DIR = Path(__file__).resolve().parents[1] / "script" / "screw_assembly"
RIGHT, DRIVER, PART = "ur10_right/gripper", "driver/h_grip", "part1"
SHIFT = (0.0, -0.03)  # m
GRASP_ATTEMPTS = 3


class Seen:
    """The cell's objects as the scene file has them, ``PART`` moved by
    ``offset`` and everything 2 mm low (as soft contacts leave it)."""

    def __init__(self, task, offset):
        self.poses = {}
        for name in task.task_config.OBJECTS:
            x = position_of(task, task.q_init, name)
            p = x[:3] - [0, 0, 0.002]
            if name == PART:
                p = p + offset
            self.poses[name] = ObservedPose(tuple(p), tuple(x[3:]))

    def object_poses(self):
        return self.poses


def position_of(task, q, name):
    model = task.robot.model()
    r = model.idx_qs[model.getJointId(f"{name}/root_joint")]
    return np.array(q[r : r + 7])


@pytest.mark.skipif(not HAS_PYHPP, reason="PyHPP backend not available")
@pytest.mark.slow_planning
def test_the_cell_is_planned_from_observed_poses(tmp_path):
    if str(SCREW_DIR) not in sys.path:
        sys.path.insert(0, str(SCREW_DIR))
    import screw_mission
    import task_screw_assembly as T

    T.seed_everything(1)
    task, planner = T.setup(log_dir=str(tmp_path))
    runner = MissionRunner(
        screw_mission.domain(), MissionScene(task, planner, list(task.q_init))
    )
    planned = position_of(task, task.q_init, PART)

    # Seen 25 mm inside the workbench: refused, and the scene is unchanged.
    with pytest.raises(ObservationRejected) as error:
        runner.observe_start(Seen(task, [0.0, 0.0, -0.025]))
    assert f"penetrates({PART}, workbench)" in error.value.facts
    assert position_of(task, task.q_init, PART) == pytest.approx(planned)

    observed = runner.observe_start(Seen(task, [*SHIFT, 0.0]))
    print(observed.report())
    moved = position_of(task, observed.q, PART)
    assert moved[:2] == pytest.approx(planned[:2] + SHIFT)
    ok, message = task.planner.problem.isConfigValid(np.array(observed.q))
    assert ok, message

    for _ in range(GRASP_ATTEMPTS):
        result = planner.grasp(RIGHT, DRIVER, runner.scene.q_init)
        if result["success"]:
            break
    assert result["success"], result["message"]
    # Nobody touched the part: it is still where it was seen.
    after = position_of(task, result["final_config"], PART)
    assert after == pytest.approx(moved, abs=1e-6)
