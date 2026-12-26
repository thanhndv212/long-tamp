"""Observed object poses, and the geometric predicates read from them (ADR-0014).

An :class:`ObjectPoseSource` says where the objects are: a simulator, a
marker tracker, a pose estimator. :class:`GeometricState` turns its poses
into atoms with tolerances, and is a world-state source to add to a
:class:`~long_tamp.tasks.task_planning.world_state.CompositeWorldState`:

- ``at(object, spot)``: the object's origin is at a named :class:`Spot`;
- ``on(a, b)``: ``a`` rests on top of ``b``, by their :class:`Box` shapes;
- ``clear(b)``: ``b`` was observed and no observed object is on it.

States are closed-world, so an object with no pose (or one below
``min_confidence``) has no atoms at all: it is not ``at`` anywhere and not
``clear`` either. An unseen object can still hide on a ``clear`` one;
:meth:`GeometricState.unobserved` lists what was not seen.
"""

from __future__ import annotations

import math
import zlib
from collections.abc import Mapping
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import Protocol, runtime_checkable

import numpy as np

from .predicates import Atom, parse_atom


def _finite(values: object, size: int, name: str) -> np.ndarray:
    array = np.asarray(values, dtype=float)
    if array.shape != (size,) or not np.isfinite(array).all():
        raise ValueError(f"{name} must be {size} finite numbers, got {values}")
    return array


def _unit(quaternion: object) -> tuple[float, ...]:
    array = _finite(quaternion, 4, "quaternion")
    norm = float(np.linalg.norm(array))
    if norm < 1e-6:
        raise ValueError(f"quaternion must not be zero, got {quaternion}")
    return tuple((array / norm).tolist())


def _non_negative(**values: float) -> None:
    for name, value in values.items():
        if not value >= 0:
            raise ValueError(f"{name} must not be negative, got {value}")


@dataclass(frozen=True)
class ObservedPose:
    """Where an object was seen: ``position`` (metres) and ``quaternion``
    (``x, y, z, w``) in ``frame``, at ``stamp`` seconds on the source's clock,
    with a ``confidence`` from 0 to 1. The quaternion is normalized."""

    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    stamp: float = 0.0
    frame: str = "world"
    confidence: float = 1.0

    def __post_init__(self) -> None:
        position = _finite(self.position, 3, "position")
        object.__setattr__(self, "position", tuple(position.tolist()))
        object.__setattr__(self, "quaternion", _unit(self.quaternion))
        if not np.isfinite(self.stamp):
            raise ValueError(f"stamp must be finite, got {self.stamp}")
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError(f"confidence must be in [0, 1], got {self.confidence}")

    @property
    def rotation(self) -> np.ndarray:
        """The 3x3 rotation matrix."""
        x, y, z, w = self.quaternion
        return np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )


@runtime_checkable
class ObjectPoseSource(Protocol):
    """Reports the latest observed pose of each object, by object name.

    An object that was never seen is absent. One that is no longer seen may
    keep its last pose with its old ``stamp``: the reader decides what is
    stale. Each call returns one consistent snapshot, in one named frame.
    """

    def object_poses(self) -> Mapping[str, ObservedPose]: ...


@dataclass(frozen=True)
class Displacement:
    """How far an object is from where it was expected: ``distance`` metres
    and ``angle`` radians, and the ``pose`` it was seen at."""

    distance: float
    angle: float
    pose: ObservedPose

    def __str__(self) -> str:
        return f"{1000 * self.distance:.0f} mm, {math.degrees(self.angle):.0f} deg"


def displaced(
    expected: Mapping[str, ObservedPose],
    seen: Mapping[str, ObservedPose],
    *,
    distance: float,
    angle: float,
    min_confidence: float = 0.5,
) -> dict[str, Displacement]:
    """The ``expected`` objects ``seen`` more than ``distance`` metres or
    ``angle`` radians away. An object not seen, or below ``min_confidence``,
    is not known to have moved. Poses in two frames raise ``ValueError``."""
    moved = {}
    for name, was in expected.items():
        now = seen.get(name)
        if now is None or now.confidence < min_confidence:
            continue
        if now.frame != was.frame:
            raise ValueError(
                f"{name} was observed in frame {now.frame!r}, not {was.frame!r}"
            )
        dot = abs(float(np.dot(was.quaternion, now.quaternion)))
        found = Displacement(
            math.dist(was.position, now.position), 2 * math.acos(min(1.0, dot)), now
        )
        if found.distance > distance or found.angle > angle:
            moved[name] = found
    return moved


class NoisyPoses:
    """Another source's poses as a noisy detector would report them.

    Each pose moves by Gaussian noise of ``position`` metres on every axis and
    turns by ``angle`` radians about every axis (standard deviations). With
    probability ``dropout`` an object is not seen, so it is absent. The noise
    depends on ``seed``, the object and its ``stamp`` only: reading the same
    instant again gives the same poses, and so does another run.
    """

    def __init__(
        self,
        source: ObjectPoseSource,
        *,
        position: float = 0.0,
        angle: float = 0.0,
        dropout: float = 0.0,
        seed: int = 0,
    ) -> None:
        _non_negative(position=position, angle=angle)
        if not 0.0 <= dropout <= 1.0:
            raise ValueError(f"dropout must be in [0, 1], got {dropout}")
        self.source = source
        self.position = position
        self.angle = angle
        self.dropout = dropout
        self.seed = seed

    def object_poses(self) -> dict[str, ObservedPose]:
        noisy = {}
        for name, pose in self.source.object_poses().items():
            stamp = int(np.float64(pose.stamp).view(np.uint64))
            rng = np.random.default_rng([self.seed, zlib.crc32(name.encode()), stamp])
            missed = rng.random() < self.dropout
            offset = rng.normal(0.0, self.position, 3)
            turn = rng.normal(0.0, self.angle, 3)
            if not missed:
                noisy[name] = replace(
                    pose,
                    position=tuple((pose.position + offset).tolist()),
                    quaternion=_turned(pose.quaternion, turn),
                )
        return noisy


def _turned(quaternion, turn: np.ndarray):
    """``quaternion`` after a rotation by the vector ``turn`` (world axes)."""
    angle = float(np.linalg.norm(turn))
    if angle == 0.0:
        return quaternion
    a = turn / angle * math.sin(angle / 2)
    w, v, u = math.cos(angle / 2), np.array(quaternion[:3]), quaternion[3]
    return (*(w * v + u * a + np.cross(a, v)).tolist(), w * u - float(a @ v))


@dataclass(frozen=True)
class Spot:
    """A named place for an object's origin, in the predicates' frame. With a
    ``quaternion``, ``at`` also checks the orientation."""

    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float] | None = None

    def __post_init__(self) -> None:
        position = _finite(self.position, 3, "position")
        object.__setattr__(self, "position", tuple(position.tolist()))
        if self.quaternion is not None:
            object.__setattr__(self, "quaternion", _unit(self.quaternion))


@dataclass(frozen=True)
class Box:
    """An object's bounding box in its own frame: its ``half_extents`` and
    the ``center`` relative to the object's origin."""

    half_extents: tuple[float, float, float]
    center: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        half = _finite(self.half_extents, 3, "half_extents")
        if not (half > 0).all():
            raise ValueError(f"half_extents must be positive, got {self.half_extents}")
        object.__setattr__(self, "half_extents", tuple(half.tolist()))
        center = _finite(self.center, 3, "center")
        object.__setattr__(self, "center", tuple(center.tolist()))


@dataclass(frozen=True)
class AtTolerance:
    """``at``: at most ``position`` metres from the spot and, for a spot with
    an orientation, ``angle`` radians from it."""

    position: float = 0.02
    angle: float = 0.2

    def __post_init__(self) -> None:
        _non_negative(position=self.position, angle=self.angle)


@dataclass(frozen=True)
class OnTolerance:
    """``on(a, b)``: ``a``'s lowest point is within ``height`` metres of
    ``b``'s top face, ``a``'s centre is over that face or at most ``margin``
    metres outside it, and the face is within ``tilt`` radians of level."""

    height: float = 0.01
    margin: float = 0.0
    tilt: float = 0.2

    def __post_init__(self) -> None:
        _non_negative(height=self.height, margin=self.margin, tilt=self.tilt)


class GeometricState:
    """``at``, ``on`` and ``clear`` atoms from an :class:`ObjectPoseSource`.

    ``spots`` are the places ``at`` can name, ``shapes`` the boxes of the
    objects ``on`` and ``clear`` are about; an object without a shape has
    neither. ``at_predicate`` renames ``at`` (to ``placed_at``, for a mission
    whose goals use it). Poses must be in ``frame``: another one raises.
    """

    def __init__(
        self,
        source: ObjectPoseSource,
        *,
        spots: Mapping[str, Spot] | None = None,
        shapes: Mapping[str, Box] | None = None,
        at: AtTolerance = AtTolerance(),
        on: OnTolerance = OnTolerance(),
        min_confidence: float = 0.5,
        frame: str = "world",
        at_predicate: str = "at",
    ) -> None:
        self.source = source
        self.spots = MappingProxyType(dict(spots or {}))
        self.shapes = MappingProxyType(dict(shapes or {}))
        self.at = at
        self.on = on
        self.min_confidence = min_confidence
        self.frame = frame
        self.at_predicate = at_predicate
        for name in (*self.spots, *self.shapes):
            parse_atom(f"{at_predicate}({name})")  # raises on an unusable name

    def __call__(self) -> frozenset[Atom]:
        poses = self._poses()
        atoms = {
            Atom(self.at_predicate, (name, spot))
            for name, pose in poses.items()
            for spot, where in self.spots.items()
            if is_at(pose, where, self.at)
        }
        solid = {name: pose for name, pose in poses.items() if name in self.shapes}
        for below, support in solid.items():
            above = [
                name
                for name, pose in solid.items()
                if name != below
                and is_on(pose, self.shapes[name], support, self.shapes[below], self.on)
            ]
            atoms.update(Atom("on", (name, below)) for name in above)
            if not above:
                atoms.add(Atom("clear", (below,)))
        return frozenset(atoms)

    def unobserved(self) -> frozenset[str]:
        """The objects with a shape that have no usable pose now."""
        return frozenset(self.shapes) - self._poses().keys()

    def _poses(self) -> dict[str, ObservedPose]:
        poses = {}
        for name, pose in self.source.object_poses().items():
            if pose.frame != self.frame:
                raise ValueError(
                    f"{name} was observed in frame {pose.frame!r}, not {self.frame!r}"
                )
            if pose.confidence >= self.min_confidence:
                poses[name] = pose
        return poses


def is_at(pose: ObservedPose, spot: Spot, tolerance: AtTolerance) -> bool:
    """Whether an object at ``pose`` is at ``spot``."""
    offset = np.subtract(pose.position, spot.position)
    if np.linalg.norm(offset) > tolerance.position:
        return False
    if spot.quaternion is None:
        return True
    dot = min(1.0, abs(float(np.dot(pose.quaternion, spot.quaternion))))
    return 2.0 * float(np.arccos(dot)) <= tolerance.angle


def is_on(
    pose: ObservedPose,
    box: Box,
    support_pose: ObservedPose,
    support_box: Box,
    tolerance: OnTolerance,
) -> bool:
    """Whether a box rests on top of a support box (z is up)."""
    rotation, support = pose.rotation, support_pose.rotation
    # The support's own axis nearest to vertical is normal to its top face.
    up = int(np.argmax(np.abs(support[2])))
    if np.arccos(min(1.0, abs(support[2, up]))) > tolerance.tilt:
        return False
    half = np.array(box.half_extents)
    center = np.array(pose.position) + rotation @ np.array(box.center)
    bottom = center[2] - np.abs(rotation[2]) @ half
    support_half = np.array(support_box.half_extents)
    support_center = np.array(support_pose.position) + support @ np.array(
        support_box.center
    )
    normal = support[:, up] * np.sign(support[2, up])
    face = support_center + normal * support_half[up]
    # The point of the top face's plane straight below the box's centre.
    offset = center - face
    height = float(normal @ offset) / normal[2]
    below = center - np.array([0.0, 0.0, height])
    if abs(bottom - below[2]) > tolerance.height:
        return False
    local = np.abs(support.T @ (below - face))
    return all(
        local[axis] <= support_half[axis] + tolerance.margin
        for axis in range(3)
        if axis != up
    )
