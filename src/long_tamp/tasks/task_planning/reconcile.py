"""Which observations to believe (ADR-0018).

Observed poses and the grasp tracker can contradict each other: a held object
is hidden by its hand, a tracker keeps reporting where it last saw something.
Two :class:`~long_tamp.tasks.task_planning.object_poses.ObjectPoseSource`
wrappers leave out what must not be believed, so every reader (``GeometricState``,
``MissionRunner.observe_start``, the object drift check) follows the same rules:

- :class:`FreshPoses`: an observation expires after ``max_age`` seconds;
- :class:`FreePoses`: an object in a gripper or fixture is where the grasp
  says, whatever is seen.

An object left out is *not observed*: it has no ``at``, ``on`` or ``clear``
atoms, and planning keeps the pose it believed.

The third rule needs to know where the hand is: ``MissionRunner`` reports a
held object that is clearly seen elsewhere as :func:`seen_away`, for the
supervisor. It doesn't act on it.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable
from typing import Any

from .object_poses import ObjectPoseSource, ObservedPose, _non_negative
from .predicates import Atom, parse_state


class FreshPoses:
    """``source``'s poses that are at most ``max_age`` seconds old.

    ``clock`` gives the current time on the source's clock, the one its
    ``stamp`` uses. Without it, "now" is the newest stamp in each reading:
    enough to drop one object the source lost, but a source that stops
    altogether, or that lost its only object, then never looks old.
    """

    def __init__(
        self,
        source: ObjectPoseSource,
        max_age: float,
        clock: Callable[[], float] | None = None,
    ) -> None:
        _non_negative(max_age=max_age)
        self.source = source
        self.max_age = max_age
        self.clock = clock

    def object_poses(self) -> dict[str, ObservedPose]:
        poses = self.source.object_poses()
        if not poses:
            return {}
        # Read after the poses: they can't be newer than now.
        now = self.clock() if self.clock else max(p.stamp for p in poses.values())
        return {n: p for n, p in poses.items() if now - p.stamp <= self.max_age}


class FreePoses:
    """``source``'s poses of the objects nobody holds.

    ``grasps`` is a world-state source, usually a ``GraspTrackerState``: each
    atom's last argument is the held object or one of its handles
    (``holds(arm/gripper, cube/top)``). It is read on every call.
    """

    def __init__(
        self, source: ObjectPoseSource, grasps: Callable[[], Iterable[Any]]
    ) -> None:
        self.source = source
        self.grasps = grasps

    def object_poses(self) -> dict[str, ObservedPose]:
        held = {atom.args[-1].split("/")[0] for atom in parse_state(self.grasps())}
        return {n: p for n, p in self.source.object_poses().items() if n not in held}


def seen_away(name: str, holder: str) -> Atom:
    """The fact that object ``name``, held by ``holder`` according to the
    grasp tracker, is seen somewhere else."""
    return Atom("seen_away", (name, holder))


__all__ = ["FreePoses", "FreshPoses", "seen_away"]
