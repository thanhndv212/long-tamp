#!/usr/bin/env python3
"""How well the screw cell's camera (``screw_camera.py``) sees the parts (#265).

Replays the configurations of recorded missions (``trajectory.json``) in
MuJoCo, looks for the markers in a rendered image of each, and compares the
poses found with the true ones: at the end of every motion, where the mission
looks, and during the motions, where an arm may pass in front. Then pushes
each part over the range of the exit test (``perception_batch.py``). No planner
is needed.

    python3 build_scene.py --parts 2                  # in a scratch copy
    python3 measure_camera.py perception --json camera.json --image camera.png
"""

from __future__ import annotations

import argparse
import json
import math
import tempfile
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from perception_batch import push_of
from screw_camera import CAMERA, part_markers

from long_tamp.sim import (
    BodyPoses,
    CameraView,
    MarkerPoses,
    add_markers,
    export_mjcf,
)

HERE = Path(__file__).resolve().parent
CONFIG = HERE / "config" / "screw_assembly_config.yaml"
PARTS = ("part1", "part2")
OBJECTS = (*PARTS, "driver")  # their order in a configuration
SURE = 0.5  # the mission ignores a pose below this confidence


class Cell:
    """The cell with its markers, put in a planner configuration by ``put``."""

    def __init__(self, folder: Path) -> None:
        spec = mujoco.MjSpec.from_file(str(export_mjcf(CONFIG, folder).path))
        bodies = {p: f"{p}/base_link" for p in PARTS}
        markers = part_markers(len(PARTS))
        add_markers(spec, markers, bodies)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        joints = [self.model.joint(j) for j in range(self.model.njnt)]
        hinges = [j for j in joints if j.type[0] != mujoco.mjtJoint.mjJNT_FREE]
        self._joints = [int(j.qposadr[0]) for j in hinges]
        self._free = {
            o: int(self.model.joint(f"{o}/root_joint").qposadr[0]) for o in OBJECTS
        }
        self.truth = BodyPoses(self.model, self.data, bodies)
        self.view = CameraView(self.model, self.data, CAMERA)
        self.seen = MarkerPoses(self.view.capture, markers)

    def put(self, q: Any, push: tuple[str, tuple] | None = None) -> None:
        n = len(self._joints)
        if len(q) != n + 7 * len(OBJECTS):
            raise ValueError(f"{len(q)} values: not a configuration of the 2-part cell")
        self.data.qpos[self._joints] = q[:n]
        for k, adr in enumerate(self._free.values()):
            x = q[n + 7 * k : n + 7 * (k + 1)]
            self.data.qpos[adr : adr + 7] = [*x[:3], x[6], *x[3:6]]
        if push is not None:
            adr = self._free[push[0]]
            self.data.qpos[adr : adr + 3] += push[1]
        mujoco.mj_forward(self.model, self.data)


def measure(cell: Cell, states: list[tuple[Any, Any]]) -> dict[str, Any]:
    """Seen or not, and the errors, over ``(configuration, push)`` states."""
    millimetres, degrees, unsure = [], [], 0
    for q, push in states:
        cell.put(q, push)
        truth, seen = cell.truth.object_poses(), cell.seen.object_poses()
        for part in PARTS:
            if part not in seen:
                continue
            if seen[part].confidence < SURE:
                unsure += 1
                continue
            true, pose = truth[part], seen[part]
            millimetres.append(1000 * math.dist(true.position, pose.position))
            turn = np.trace(true.rotation.T @ pose.rotation)
            degrees.append(math.degrees(math.acos(max(-1.0, min(1.0, (turn - 1) / 2)))))

    def spread(values: list[float]) -> dict[str, float] | None:
        if not values:
            return None
        levels = np.percentile(values, [50, 95, 100])
        return {k: round(float(v), 2) for k, v in zip(("median", "p95", "max"), levels)}

    return {
        "states": len(states),
        "looks": len(PARTS) * len(states),
        "seen": len(millimetres),
        "seen_unsurely": unsure,
        "position_mm": spread(millimetres),
        "angle_deg": spread(degrees),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", type=Path, help="folder with trajectory.json files")
    ap.add_argument("--moving", type=int, default=1500, help="states during motions")
    ap.add_argument("--json", type=Path)
    ap.add_argument("--image", type=Path, help="save what the camera sees first")
    args = ap.parse_args()
    found = sorted(args.runs.rglob("trajectory.json"))
    if not found:
        ap.error(f"no trajectory.json below {args.runs}")
    runs = [json.loads(p.read_text())["segments"] for p in found]
    ends = [(s["configs"][-1], None) for run in runs for s in run]
    moving = [(q, None) for run in runs for s in run for q in s["configs"][1:-1]]
    pick = np.linspace(0, len(moving) - 1, min(args.moving, len(moving))).astype(int)
    pushed = [(runs[0][0]["configs"][0], push_of(seed)) for seed in range(1, 101)]
    with tempfile.TemporaryDirectory() as folder:
        cell = Cell(Path(folder))
        cell.put(ends[0][0])
        if args.image:
            args.image.write_bytes(cell.view.capture().png())
        report = {
            "runs": len(runs),
            "after_a_motion": measure(cell, ends),
            "during_motions": measure(cell, [moving[i] for i in pick]),
            "pushed": measure(cell, pushed),
        }
        cell.view.close()
    print(json.dumps(report, indent=2))
    if args.json:
        args.json.write_text(json.dumps(report, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
