"""RoboCerebra's perturbed conditions, and noticing them (#247).

The benchmark runs three conditions that change the scene or the instruction
under the policy (``evaluation/eval_openvla.py``, ``evaluation/episode.py``):

``Random_Disturbance``
    :data:`SHIFT_STEP` steps after a resume, one object is put at its y
    position at build time ±0.15 m (the sign alternates): with probability
    1/2 the step's own object, in the hand or not, else one no step uses.
``Observation_Mismatching``
    the scene starts at step 1's state while the instruction is still step
    0's, and the gripper is opened for the 15 settling steps. Step 1 follows
    without a resume; resumes start at step 2. The subtasks before step 1
    are marked done and not scored.
``Mix``
    both, on its own cases.

:class:`Condition` names what a case's type perturbs and :class:`Shifter`
draws the shifts from the rollout's seed (the benchmark's are unseeded).

:class:`ObservedObjects` is the
:class:`~long_tamp.tasks.task_planning.ObjectPoseSource` over the env's
observations (exact poses), and :class:`ShiftDetector` finds, from any such
source, the objects that jumped: that is what triggers a replan, not the
shift itself.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from long_tamp.tasks.task_planning.object_poses import ObservedPose

SHIFT = 0.15  # metres, along the world's y
SHIFT_STEP = 10  # steps after the resume
CONTROL_PERIOD = 0.05  # seconds: the env runs at 20 Hz


@dataclass(frozen=True)
class Condition:
    """What a case type perturbs: ``shifts`` objects, ``lags`` the instruction."""

    shifts: bool = False
    lags: bool = False

    @classmethod
    def of(cls, case: str) -> Condition:
        """The condition of ``"<task type>/case<N>"``."""
        kind = case.partition("/")[0]
        return cls(
            shifts=kind in ("Random_Disturbance", "Mix"),
            lags=kind in ("Observation_Mismatching", "Mix"),
        )

    def resumes(self, segment: int) -> bool:
        """Whether the benchmark resumes the scene at the start of ``segment``."""
        return segment >= (2 if self.lags else 1)


class Shifter:
    """Draws one rollout's shifts. ``movable`` is ``load``'s: per step its
    movable object (or ``None``) in ``steps``, those no step uses in
    ``unrelated``, and every one's ``y`` at build time. As in the benchmark,
    nothing is shifted when either kind is missing (``enabled``)."""

    def __init__(self, movable: Mapping[str, Any] | None, seed: int) -> None:
        movable = movable or {}
        self.steps = list(movable.get("steps", []))
        self.unrelated = list(movable.get("unrelated", []))
        self.y = dict(movable.get("y", {}))
        self.enabled = any(self.steps) and bool(self.unrelated)
        self._rng = np.random.default_rng(seed)
        self._sign = -1

    def draw(self, segment: int) -> dict[str, Any]:
        """The next shift: the ``object``, its new ``y``, whether it is
        ``related`` to ``segment``."""
        own = self.steps[segment] if segment < len(self.steps) else None
        related = bool(self._rng.random() < 0.5) and own is not None
        name = own if related else str(self._rng.choice(self.unrelated))
        y = float(self.y[name]) + SHIFT * self._sign
        self._sign = -self._sign
        return {"object": name, "y": round(y, 4), "related": related}


class ObservedObjects:
    """The objects' poses in the env's latest observation (exact, in the
    world frame), as an ``ObjectPoseSource``. ``obs`` is set by the caller."""

    def __init__(self, objects: Iterable[str]) -> None:
        self.objects = tuple(objects)
        self.obs: Mapping[str, Any] = {}
        self.stamp = 0.0

    def update(self, obs: Mapping[str, Any] | None) -> None:
        """Take the observation of the next control step."""
        self.obs = obs or {}
        self.stamp += CONTROL_PERIOD

    def object_poses(self) -> dict[str, ObservedPose]:
        return {
            name: ObservedPose(
                tuple(self.obs[f"{name}_pos"]),
                tuple(self.obs[f"{name}_quat"]),
                stamp=self.stamp,
            )
            for name in self.objects
            if f"{name}_pos" in self.obs and f"{name}_quat" in self.obs
        }


@dataclass
class ShiftDetector:
    """Finds the objects that moved in a way the robot did not cause.

    Between two observations an object may move with the hand (carried), fall
    (released) or be pushed slowly. One whose horizontal displacement exceeds
    ``jump`` metres both in the world and relative to the hand did none of
    these. The default is 1 m/s at the env's 20 Hz.
    """

    jump: float = 0.05
    _last: dict[str, np.ndarray] = field(default_factory=dict, init=False)
    _hand: np.ndarray | None = field(default=None, init=False)

    def reset(self) -> None:
        """Forget the last observation: the scene was reset or resumed."""
        self._last, self._hand = {}, None

    def __call__(self, poses: Mapping[str, ObservedPose], hand: Any) -> list[str]:
        """The objects that jumped since the last call; ``hand`` is the end
        effector's position."""
        now = {name: np.array(pose.position) for name, pose in poses.items()}
        hand = np.array(hand, dtype=float)
        carried = np.zeros(3) if self._hand is None else hand - self._hand
        moved = []
        for name, position in now.items():
            if name not in self._last:
                continue
            step = position - self._last[name]
            if (
                np.linalg.norm(step[:2]) > self.jump
                and np.linalg.norm((step - carried)[:2]) > self.jump
            ):
                moved.append(name)
        self._last, self._hand = now, hand
        return moved


@dataclass
class Settling:
    """Holds the hand still until ``objects`` have come to rest, so that a
    plan does not start from an object in the air: at least ``least`` steps,
    at most ``most``. ``gripper`` is the command to keep."""

    objects: list[str]
    gripper: float
    least: int = 3
    most: int = 20
    still: float = 0.002  # metres a step
    steps: int = field(default=0, init=False)
    _last: dict[str, np.ndarray] = field(default_factory=dict, init=False)

    def action(self) -> np.ndarray:
        self.steps += 1
        action = np.zeros(7)
        action[3] = 1e-6  # nonzero: re-anchors OSC's orientation goal
        action[6] = self.gripper
        return action

    def settled(self, poses: Mapping[str, ObservedPose]) -> bool:
        """Whether the objects rest, given the poses after :meth:`action`."""
        now = {n: np.array(poses[n].position) for n in self.objects if n in poses}
        rest = all(
            n in self._last and np.linalg.norm(p - self._last[n]) <= self.still
            for n, p in now.items()
        )
        self._last = now
        return self.steps >= self.most or (rest and self.steps >= self.least)


__all__ = [
    "Condition",
    "ObservedObjects",
    "Settling",
    "ShiftDetector",
    "Shifter",
]
