"""RoboCerebra as a camera would see it: noisy object poses (#162, row B).

The benchmark's objects carry no markers, so row B does not detect them: it
reads the simulator's poses through
:class:`~long_tamp.tasks.task_planning.object_poses.NoisyPoses`.
:class:`NoisyClient` wraps the env client, so everything that reads the scene
(the planner's export, the shift detector, the controllers) reads the noisy
one. What stays exact:

- the fixtures and the regions on them (a known, fixed scene);
- the robot's own state, and what its fingers touch;
- the benchmark's checks, which score the true state.
"""

from __future__ import annotations

import os
import re
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from long_tamp.grasping import pose_to_xyzquat, xyzquat_to_pose
from long_tamp.tasks.task_planning.object_poses import NoisyPoses, ObservedPose

from .robocerebra_conditions import CONTROL_PERIOD


@dataclass(frozen=True)
class PoseNoise:
    """Gaussian noise on every object's pose, drawn anew at each control step:
    standard deviations per axis, ``position`` in metres, ``angle`` in
    radians."""

    position: float = 0.005
    angle: float = float(np.radians(1.0))


class _Poses:
    def __init__(self, poses: dict[str, ObservedPose]) -> None:
        self.poses = poses

    def object_poses(self) -> dict[str, ObservedPose]:
        return self.poses


class NoisyClient:
    """A :class:`~long_tamp.eval.robocerebra.RoboCerebraClient` whose object
    poses are noisy, in observations and exported scenes. An export has the
    poses of the latest observation. The noise is that of the ``seed`` given
    to ``reset``, so a rollout can be repeated."""

    def __init__(self, env: Any, noise: PoseNoise) -> None:
        self._env = env
        self.noise = noise
        self._seed = 0
        self._stamp = 0.0

    def __getattr__(self, name: str) -> Any:
        return getattr(self._env, name)

    @property
    def position_noise(self) -> float:
        """The runner widens its motion thresholds by it."""
        return self.noise.position

    def reset(self, *args: Any, seed: int | None = None, **kwargs: Any) -> Any:
        self._seed, self._stamp = int(seed or 0), 0.0
        return self._seen(self._env.reset(*args, seed=seed, **kwargs))

    def resume(self, step: int) -> Any:
        return self._seen(self._env.resume(step))

    def shift_object(self, obj: str, y: float) -> Any:
        return self._seen(self._env.shift_object(obj, y))

    def step(self, actions: Any) -> Any:
        return self._seen(self._env.step(actions))

    def export_scene(self, out_dir: str | os.PathLike[str] | None = None) -> Any:
        export = self._env.export_scene()
        export = {**export, "manifest": self._seen_manifest(export["manifest"])}
        if out_dir is None:
            return export
        from .robocerebra_scene import write_export

        return write_export(export, Path(out_dir))

    def _noisy(self, poses: Mapping[str, Any]) -> dict[str, list[float]]:
        """``{object: xyz + xyzw}`` with the noise of the current instant."""
        source = _Poses(
            {
                name: ObservedPose(tuple(p[:3]), tuple(p[3:]), stamp=self._stamp)
                for name, p in poses.items()
            }
        )
        noisy = NoisyPoses(
            source,
            position=self.noise.position,
            angle=self.noise.angle,
            seed=self._seed,
        )
        return {
            name: [*map(float, pose.position), *map(float, pose.quaternion)]
            for name, pose in noisy.object_poses().items()
        }

    def _seen(self, reply: dict[str, Any]) -> dict[str, Any]:
        obs = reply.get("obs")
        if obs is None:
            return reply
        self._stamp += CONTROL_PERIOD
        exact = {
            name: [*obs[f"{name}_pos"], *obs[f"{name}_quat"]] for name in _objects(obs)
        }
        # robosuite's relative poses and its stacked state repeat the exact ones.
        seen = {
            key: value
            for key, value in obs.items()
            if key != "object-state" and "_to_robot0_eef_" not in key
        }
        for name, pose in self._noisy(exact).items():
            seen[f"{name}_pos"], seen[f"{name}_quat"] = np.array(pose[:3]), np.array(
                pose[3:]
            )
        return {**reply, "obs": seen}

    def _seen_manifest(self, manifest: dict[str, Any]) -> dict[str, Any]:
        objects = manifest["objects"]
        noisy = self._noisy({name: entry["pose"] for name, entry in objects.items()})
        moved = {  # by its body: how far the seen object is from the true one
            entry["body"]: xyzquat_to_pose(noisy[name])
            @ np.linalg.inv(xyzquat_to_pose(entry["pose"]))
            for name, entry in objects.items()
        }
        return {
            **manifest,
            "objects": {
                name: {
                    **entry,
                    "pose": pose_to_xyzquat(xyzquat_to_pose(noisy[name])),
                }
                for name, entry in objects.items()
            },
            "regions": [
                (
                    _carried(region, moved[region["site"]["body"]])
                    if region.get("site", {}).get("body") in moved
                    else region
                )
                for region in manifest.get("regions", [])
            ],
        }


def _objects(obs: Mapping[str, Any]) -> list[str]:
    names = (re.fullmatch(r"(.+)_pos", key) for key in obs)
    return [
        m[1]
        for m in names
        if m
        and not m[1].startswith("robot0_")
        and "_to_robot0_eef" not in m[1]
        and f"{m[1]}_quat" in obs
    ]


def _carried(region: dict[str, Any], by: np.ndarray) -> dict[str, Any]:
    """An object's own region, moved with the object. Its axis-aligned
    extents stay: the turn is small."""

    def move(point: Any) -> list[float]:
        return [float(v) for v in by[:3, :3] @ np.asarray(point, float) + by[:3, 3]]

    center = region["box"]["center"]
    rise = move(center)[2] - center[2]
    out = {
        **region,
        "site": {**region["site"], "pos": move(region["site"]["pos"])},
        "box": {
            **region["box"],
            "center": move(center),
            "z_range": [z + rise for z in region["box"]["z_range"]],
        },
    }
    if region.get("points"):
        out["points"] = [move(point) for point in region["points"]]
    if "height" in region:
        out["height"] = region["height"] + rise
    return out


__all__ = ["NoisyClient", "PoseNoise"]
