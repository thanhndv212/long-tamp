"""The planning scene from observed object poses (#138, ADR-0016).

A scene's objects start where its YAML says. :func:`place_observed` puts them
where an :class:`~long_tamp.tasks.task_planning.object_poses.ObjectPoseSource`
sees them instead: each pose is made level again, moved vertically onto what
the object rests on, and checked against the rest of the scene. An observation
that can't be right (an object inside another, tipped over, or out of the
workspace) is rejected with a fact and a message, never planned from.

It reads the Pinocchio models HPP plans with, and needs no contact surfaces.
"""

from __future__ import annotations

import math
from collections.abc import Collection, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

import numpy as np

if TYPE_CHECKING:  # long_tamp.tasks imports this package
    from long_tamp.tasks.task_planning.object_poses import (
        ObjectPoseSource,
        ObservedPose,
    )

#: Height between two collision checks while an object is settled [m].
STEP = 0.0005


@dataclass(frozen=True)
class PlacementTolerance:
    """How far an observed pose may be from a resting one and still be
    corrected (metres, radians).

    ``sink``: how deep an object may be seen inside its support; ``gap``: how
    far above one it is still lowered onto it; ``tilt``: how far from its
    planned upright; ``clearance``: the height it is left above its support,
    since HPP counts touching bodies as colliding.
    """

    sink: float = 0.01
    gap: float = 0.01
    tilt: float = 0.2
    clearance: float = 0.001

    def __post_init__(self) -> None:
        for name, value in vars(self).items():
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f"{name} must be finite and >= 0, got {value}")


@dataclass(frozen=True)
class Rejection:
    """Why one object's observed pose was refused."""

    object: str
    facts: tuple[str, ...]
    message: str


@dataclass
class ObservedScene:
    """What :func:`place_observed` made of the observed poses.

    ``q`` has every accepted object where it was seen; the others keep the
    pose they had. ``settled``: how much each accepted object was raised (or
    lowered, negative) [m]; ``unsupported``: accepted objects with nothing
    under them within tolerance; ``unseen``: objects without a usable pose;
    ``held``: objects in a gripper or a fixture, whose pose the grasp gives.
    """

    q: list[float]
    settled: dict[str, float] = field(default_factory=dict)
    unsupported: list[str] = field(default_factory=list)
    unseen: list[str] = field(default_factory=list)
    held: list[str] = field(default_factory=list)
    rejected: list[Rejection] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.rejected

    @property
    def facts(self) -> list[str]:
        return [fact for r in self.rejected for fact in r.facts]

    def report(self) -> str:
        """One line per object that is not simply where it was seen."""
        lines = [f"rejected {r.object}: {r.message}" for r in self.rejected]
        lines += [
            f"placed {name}: moved {1000 * dz:+.1f} mm vertically"
            for name, dz in self.settled.items()
            if name not in self.unsupported
        ]
        lines += [
            f"placed {name}: nothing under it, left at the height it was seen"
            for name in self.unsupported
        ]
        lines += [f"kept {name}: not observed" for name in self.unseen]
        lines += [f"kept {name}: held" for name in self.held]
        return "\n".join(lines)


class ObservationRejected(RuntimeError):
    """The observed poses can't be planned from. ``facts`` has the reasons,
    ``observed`` the whole :class:`ObservedScene`."""

    def __init__(self, observed: ObservedScene) -> None:
        super().__init__(
            "observed poses rejected: "
            + "; ".join(f"{r.object} {r.message}" for r in observed.rejected)
        )
        self.observed = observed
        self.facts = observed.facts


def place_observed(
    model: Any,
    geometry: Any,
    q: Sequence[float],
    source: ObjectPoseSource,
    objects: Iterable[str],
    *,
    held: Collection[str] = (),
    tolerance: PlacementTolerance | None = None,
    min_confidence: float = 0.5,
    frame: str = "world",
) -> ObservedScene:
    """``q`` with the ``objects`` where ``source`` sees them.

    ``model`` and ``geometry`` are the scene's Pinocchio models; ``geometry``'s
    active collision pairs decide what may touch. ``q`` gives the robot, each
    object's upright orientation, and the pose of those not observed. A pose
    in another ``frame`` raises ``ValueError``, as in ``GeometricState``.

    Facts of a rejection: ``penetrates(object, body)``, ``tilted(object)``,
    ``out_of_bounds(object)``.
    """
    tolerance = tolerance or PlacementTolerance()
    objects = list(objects)
    scene = _Collisions(model, geometry, q, objects)
    result = ObservedScene(q=[], held=[o for o in objects if o in held])
    poses = _usable(source.object_poses(), min_confidence, frame)
    seen = [o for o in objects if o in poses and o not in held]
    result.unseen = [o for o in objects if o not in poses and o not in held]
    planned = {o: scene.pose(o) for o in seen}

    # Objects not placed yet are no obstacle: a stack is settled bottom up.
    absent = set(seen)
    for name in seen:
        rotation, tilt = _upright(poses[name].rotation, planned[name][1])
        scene.move(name, np.array(poses[name].position), rotation)
        if tilt > tolerance.tilt:
            result.rejected.append(
                Rejection(
                    name,
                    (f"tilted({name})",),
                    f"is seen tilted {math.degrees(tilt):.0f} deg from upright "
                    f"(at most {math.degrees(tolerance.tilt):.0f})",
                )
            )
    refused = {r.object for r in result.rejected}
    for name in sorted(set(seen) - refused, key=scene.bottom):
        absent.discard(name)
        dz, blockers, supported = _settle(scene, name, absent, tolerance)
        if blockers:
            who = ", ".join(
                f"{b} (not observed)" if b in result.unseen else b for b in blockers
            )
            rejection = Rejection(
                name,
                tuple(f"penetrates({name}, {b})" for b in blockers),
                f"is seen inside {who}, by more than "
                f"{1000 * tolerance.sink:.0f} mm of height",
            )
        elif not scene.within_bounds(name, dz):
            rejection = Rejection(
                name, (f"out_of_bounds({name})",), "is seen outside its joint bounds"
            )
        else:
            scene.lift(name, dz)
            result.settled[name] = dz
            if not supported:
                result.unsupported.append(name)
            continue
        absent.add(name)
        result.rejected.append(rejection)
    for rejection in result.rejected:
        scene.move(rejection.object, *planned[rejection.object])
    result.q = [float(v) for v in scene.q]
    return result


def observe_task(
    task: Any,
    source: ObjectPoseSource,
    *,
    q: Sequence[float] | None = None,
    grasps: Mapping[str, str | None] | None = None,
    **options: Any,
) -> ObservedScene:
    """:func:`place_observed` for a built ``ManipulationTask``, from ``q``
    (default: ``task.q_init``). ``grasps`` (gripper -> handle, the grasp
    tracker's ``current_grasps``) says which objects are held."""
    return place_observed(
        task.robot.model(),
        task.robot.geomModel(),
        task.q_init if q is None else q,
        source,
        task.task_config.OBJECTS,
        held={h.split("/")[0] for h in (grasps or {}).values() if h},
        **options,
    )


def object_poses_in(
    model: Any, q: Sequence[float], objects: Iterable[str], frame: str = "world"
) -> dict[str, ObservedPose]:
    """Where configuration ``q`` of ``model`` has the ``objects``, as poses to
    compare observed ones with."""
    from long_tamp.tasks.task_planning.object_poses import ObservedPose

    poses = {}
    for name in objects:
        r = object_rank(model, name)
        x, y, z, qx, qy, qz, qw = (float(v) for v in q[r : r + 7])
        poses[name] = ObservedPose((x, y, z), (qx, qy, qz, qw), frame=frame)
    return poses


def object_rank(model: Any, name: str) -> int:
    """Where the pose of object ``name`` starts in a configuration."""
    if not model.existJointName(f"{name}/root_joint"):
        raise ValueError(f"object {name!r} has no free-flying root joint")
    return int(model.idx_qs[model.getJointId(f"{name}/root_joint")])


def _usable(
    poses: Mapping[str, ObservedPose], min_confidence: float, frame: str
) -> dict[str, ObservedPose]:
    for name, pose in poses.items():
        if pose.frame != frame:
            raise ValueError(
                f"{name} was observed in frame {pose.frame!r}, not {frame!r}"
            )
    return {n: p for n, p in poses.items() if p.confidence >= min_confidence}


def _upright(seen: np.ndarray, planned: np.ndarray) -> tuple[np.ndarray, float]:
    """``seen`` turned by the smallest rotation that makes the object's
    planned vertical axis vertical again, and that rotation's angle."""
    axis = seen @ planned[2]  # planned[2]: world z in the object's frame
    turn = np.array([axis[1], -axis[0], 0.0])  # axis x z
    sine, cosine = float(np.linalg.norm(turn)), float(axis[2])
    angle = math.atan2(sine, cosine)
    if sine < 1e-12:
        if cosine > 0:
            return seen, 0.0
        turn, sine = np.array([1.0, 0.0, 0.0]), 1.0  # upside down: any level axis
    x, y, _ = turn / sine
    k = np.array([[0.0, 0.0, y], [0.0, 0.0, -x], [-y, x, 0.0]])
    level = np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k
    return level @ seen, angle


def _settle(
    scene: _Collisions, name: str, absent: set[str], tolerance: PlacementTolerance
) -> tuple[float, list[str], bool]:
    """How far to move ``name`` vertically onto its support, the bodies it
    can't be raised out of, and whether anything is under it."""

    def heights(limit: float) -> list[float]:
        return [STEP * i for i in range(1, math.floor(limit / STEP + 1e-6) + 1)]

    blockers = scene.touching(name, 0.0, absent)
    dz = 0.0
    if blockers:
        for dz in heights(tolerance.sink):
            blockers = scene.touching(name, dz, absent)
            if not blockers:
                break
        if blockers:
            return 0.0, blockers, True
    else:
        for drop in heights(tolerance.gap):
            if scene.touching(name, -drop, absent):
                dz = STEP - drop
                break
        else:
            return 0.0, [], False
    # Something overhead can leave less room than the clearance.
    raised = dz + tolerance.clearance
    return (dz if scene.touching(name, raised, absent) else raised), [], True


class _Collisions:
    """Collision checks of single objects in a configuration being edited."""

    def __init__(
        self, model: Any, geometry: Any, q: Sequence[float], objects: list[str]
    ) -> None:
        import pinocchio as pin

        self.pin = pin
        self.model, self.geometry = model, geometry
        self.data, self.geometry_data = model.createData(), geometry.createData()
        self.q = np.array(q, dtype=float)
        self.rank: dict[str, int] = {}
        self.joint: dict[str, int] = {}
        body_of: dict[int, str] = {}  # joint -> the object it belongs to
        for name in objects:
            self.rank[name] = object_rank(model, name)
            self.joint[name] = model.getJointId(f"{name}/root_joint")
            body_of[self.joint[name]] = name
        for joint in range(1, model.njoints):  # parents come first
            if model.parents[joint] in body_of:
                body_of.setdefault(joint, body_of[model.parents[joint]])
        owner = [
            body_of.get(g.parentJoint, g.name.split("/")[0])
            for g in geometry.geometryObjects
        ]
        self.shapes: dict[str, list[int]] = {o: [] for o in objects}
        for i, name in enumerate(owner):
            if name in self.shapes:
                self.shapes[name].append(i)
        #: object -> (pair index, the other body) of its collision pairs
        self.pairs: dict[str, list[tuple[int, str]]] = {o: [] for o in objects}
        for k, pair in enumerate(geometry.collisionPairs):
            a, b = owner[pair.first], owner[pair.second]
            if a == b:
                continue
            if a in self.pairs:
                self.pairs[a].append((k, b))
            if b in self.pairs:
                self.pairs[b].append((k, a))

    def pose(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        r = self.rank[name]
        rotation = self.pin.Quaternion(self.q[r + 3 : r + 7]).normalized().matrix()
        return self.q[r : r + 3].copy(), rotation

    def move(self, name: str, position: np.ndarray, rotation: np.ndarray) -> None:
        r = self.rank[name]
        self.q[r : r + 3] = position
        self.q[r + 3 : r + 7] = self.pin.Quaternion(rotation).normalized().coeffs()

    def lift(self, name: str, dz: float) -> None:
        self.q[self.rank[name] + 2] += dz

    def _update(self, q: np.ndarray) -> None:
        self.pin.updateGeometryPlacements(
            self.model, self.data, self.geometry, self.geometry_data, q
        )

    def touching(self, name: str, dz: float, absent: set[str]) -> list[str]:
        """The bodies ``name`` collides with when raised by ``dz``."""
        q = self.q.copy()
        q[self.rank[name] + 2] += dz
        self._update(q)
        found: set[str] = set()
        for k, other in self.pairs[name]:
            if other in absent or other in found:
                continue
            if self.pin.computeCollision(self.geometry, self.geometry_data, k):
                found.add(other)
        return sorted(found)

    def bottom(self, name: str) -> float:
        """The lowest point of the object's bounding boxes."""
        self._update(self.q)
        lowest = [self.pose(name)[0][2]] if not self.shapes[name] else []
        for i in self.shapes[name]:
            shape = self.geometry.geometryObjects[i].geometry
            shape.computeLocalAABB()
            low, high = shape.aabb_local.min_, shape.aabb_local.max_
            placement = self.geometry_data.oMg[i]
            down = placement.rotation[2]
            center = placement.translation[2] + down @ (low + high) / 2
            lowest.append(center - np.abs(down) @ (high - low) / 2)
        return float(min(lowest))

    def within_bounds(self, name: str, dz: float) -> bool:
        r = self.rank[name]
        position = self.q[r : r + 3] + [0.0, 0.0, dz]
        low = self.model.lowerPositionLimit[r : r + 3]
        high = self.model.upperPositionLimit[r : r + 3]
        return bool(np.all(position >= low) and np.all(position <= high))


__all__ = [
    "ObservationRejected",
    "ObservedScene",
    "PlacementTolerance",
    "Rejection",
    "object_poses_in",
    "object_rank",
    "observe_task",
    "place_observed",
]
