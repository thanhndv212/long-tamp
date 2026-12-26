#!/usr/bin/env python3
"""Error of the poses read from ArUco markers in simulated frames, against
MuJoCo's own (#151).

A cube with markers lies on a table, at random places and yaws, and a camera
looks down at 45 degrees from several distances. Prints a Markdown table; the
measured one is in docs/usage/simulation-mujoco.md.

    pip install -e ".[sim,vision]"
    python script/sim_camera/marker_error.py [--poses 200] [--size 0.022]
"""

import argparse
import math

import mujoco
import numpy as np

from long_tamp.sim import (
    BodyPoses,
    Camera,
    CameraView,
    MarkerPoses,
    add_markers,
    box_markers,
)
from long_tamp.tasks.task_planning import Box

FACES = {"top only": ("+z",), "top and sides": ("+z", "+x", "-x", "+y", "-y")}


def scene(markers, half):
    spec = mujoco.MjSpec()
    spec.worldbody.add_light(pos=[0, 0, 2], dir=[0, 0, -1])
    ground = spec.worldbody.add_geom()
    ground.type, ground.size = mujoco.mjtGeom.mjGEOM_PLANE, [2, 2, 0.1]
    ground.rgba = [0.6, 0.55, 0.5, 1]
    body = spec.worldbody.add_body(name="cube")
    body.add_freejoint()
    geom = body.add_geom()
    geom.type, geom.size = mujoco.mjtGeom.mjGEOM_BOX, [half] * 3
    geom.rgba = [0.8, 0.2, 0.2, 1]
    add_markers(spec, markers)
    model = spec.compile()
    return model, mujoco.MjData(model)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--poses", type=int, default=200)
    parser.add_argument("--size", type=float, default=0.022, help="marker width [m]")
    parser.add_argument("--cube", type=float, default=0.03, help="cube width [m]")
    parser.add_argument("--distances", default="0.2,0.3,0.4,0.5,0.6")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    half = args.cube / 2
    print(
        "| Markers | Distance | Seen | Confident | Position, median / p95 "
        "| Angle, median / p95 |\n| --- | --- | --- | --- | --- | --- |"
    )
    for label, faces in FACES.items():
        markers = box_markers("cube", Box((half,) * 3), args.size, 0, faces)
        model, data = scene(markers, half)
        truth = BodyPoses(model, data, {"cube": "cube"})
        for distance in map(float, args.distances.split(",")):
            rng = np.random.default_rng(args.seed)
            s = distance * math.sqrt(0.5)
            camera = Camera.look_at(
                (0, -s, s + half),
                (0, 0, half),
                width=args.width,
                height=args.height,
            )
            seen, errors = 0, []
            with CameraView(model, data, camera) as view:
                source = MarkerPoses(view.capture, markers)
                for _ in range(args.poses):
                    x, y = rng.uniform(-0.2 * distance, 0.2 * distance, 2)
                    yaw = rng.uniform(-math.pi, math.pi)
                    data.qpos[:] = [x, y, half, math.cos(yaw / 2), 0, 0, 0]
                    data.qpos[6] = math.sin(yaw / 2)
                    mujoco.mj_forward(model, data)
                    pose = source.object_poses().get("cube")
                    if pose is None:
                        continue
                    seen += 1
                    if pose.confidence < 0.5:  # GeometricState's default
                        continue
                    true = truth.object_poses()["cube"]
                    offset = np.subtract(pose.position, true.position)
                    dot = abs(float(np.dot(pose.quaternion, true.quaternion)))
                    angle = math.degrees(2 * math.acos(min(1.0, dot)))
                    errors.append((1000 * float(np.linalg.norm(offset)), angle))
            row = f"| {label} | {distance:.1f} m | {seen / args.poses:.0%} "
            row += f"| {len(errors) / args.poses:.0%} "
            if errors:
                mid, high = np.percentile(errors, [50, 95], axis=0)
                row += f"| {mid[0]:.1f} / {high[0]:.1f} mm "
                row += f"| {mid[1]:.1f} / {high[1]:.1f}° |"
            else:
                row += "| – | – |"
            print(row, flush=True)


if __name__ == "__main__":
    main()
