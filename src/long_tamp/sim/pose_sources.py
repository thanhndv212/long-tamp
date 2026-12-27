"""Object poses from the simulation (ADR-0014): exact, or seen by a camera.

- :class:`BodyPoses`: MuJoCo's own poses. Wrap it in
  :class:`~long_tamp.tasks.task_planning.NoisyPoses` for noisy ground truth.
- :class:`MarkerPoses`: ArUco markers detected in rendered frames. The faces
  come from ``MuJoCoBackend(markers=...)`` or :func:`add_markers`. Needs
  OpenCV (``pip install long-tamp[vision]``).
"""

from __future__ import annotations

import math
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from ..tasks.task_planning.object_poses import Box, ObservedPose
from .camera import Frame, quaternion_from_matrix

#: The dictionary of the soarm_tamp cubes: 4x4 cells, the largest at 30 mm.
DICTIONARY = "DICT_4X4_50"
_CELLS = 6  # a 4x4 marker with its black border
_CELL_PIXELS = 32
#: How far the plates stand out of the face: more would make the object look
#: larger, so closer.
_PROUD = 5e-5
#: Standard deviation [pixels] of a detected corner, to tell two poses apart.
_CORNER_NOISE = 0.5


class BodyPoses:
    """The exact poses of ``objects`` (name -> body name) in a simulation."""

    def __init__(self, model: Any, data: Any, objects: Mapping[str, str]) -> None:
        self.data = data
        self._bodies = {name: model.body(body).id for name, body in objects.items()}

    def object_poses(self) -> dict[str, ObservedPose]:
        poses = {}
        for name, body in self._bodies.items():
            w, x, y, z = self.data.xquat[body].tolist()
            position = tuple(self.data.xpos[body].tolist())
            poses[name] = ObservedPose(position, (x, y, z, w), float(self.data.time))
        return poses


# -- markers -----------------------------------------------------------------


@dataclass(frozen=True)
class Marker:
    """Marker ``id``, ``size`` metres wide (its black square), on ``object``.

    ``position`` and ``quaternion`` place its centre in the object's frame: x to
    the marker's right, y to its top, z out of the face."""

    id: int
    object: str
    size: float
    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)

    @property
    def pose(self) -> ObservedPose:
        return ObservedPose(self.position, self.quaternion)

    def corners(self) -> np.ndarray:
        """The corners (4 x 3) in the object's frame, in the order OpenCV
        detects them: top left, top right, bottom right, bottom left."""
        return self.square() @ self.pose.rotation.T + self.pose.position

    def square(self) -> np.ndarray:
        """The same corners in the marker's own frame."""
        h = self.size / 2
        return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])


#: Face -> (its outward normal, the marker's upward direction).
_FACES = {
    "+z": ((0, 0, 1), (0, 1, 0)),
    "-z": ((0, 0, -1), (0, 1, 0)),
    "+x": ((1, 0, 0), (0, 0, 1)),
    "-x": ((-1, 0, 0), (0, 0, 1)),
    "+y": ((0, 1, 0), (0, 0, 1)),
    "-y": ((0, -1, 0), (0, 0, 1)),
}


def box_markers(
    object: str,
    box: Box,
    size: float,
    first_id: int,
    faces: Sequence[str] = ("+z", "+x", "-x", "+y", "-y"),
) -> list[Marker]:
    """One marker in the middle of each of ``box``'s ``faces``, with ids
    counting from ``first_id``."""
    markers = []
    for i, face in enumerate(faces):
        normal, up = (np.array(v, float) for v in _FACES[face])
        rotation = np.column_stack([np.cross(up, normal), up, normal])
        position = np.array(box.center) + normal * box.half_extents
        markers.append(
            Marker(
                first_id + i,
                object,
                size,
                tuple(position.tolist()),
                quaternion_from_matrix(rotation),
            )
        )
    return markers


def _aruco(dictionary: str) -> tuple[Any, Any, Any]:
    try:
        import cv2
    except ImportError as error:  # pragma: no cover - depends on the extra
        raise ImportError(
            "ArUco markers need OpenCV: pip install long-tamp[vision]"
        ) from error
    known = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    return cv2, cv2.aruco, known


def _by_id(markers: Iterable[Marker]) -> dict[int, Marker]:
    markers = list(markers)
    found = {m.id: m for m in markers}
    if len(found) != len(markers):
        raise ValueError("two markers have the same id")
    return found


def add_markers(
    spec: Any,
    markers: Iterable[Marker],
    bodies: Mapping[str, str] | None = None,
    dictionary: str = DICTIONARY,
) -> None:
    """Stick ``markers`` on the bodies of a MuJoCo ``MjSpec``: textured plates
    nearly flush with the face, with a white margin one cell wide, that have
    no mass and touch nothing. ``bodies`` gives an object's body name where it
    isn't the object's."""
    import mujoco

    _, aruco, known = _aruco(dictionary)
    for marker in _by_id(markers).values():
        name = (bodies or {}).get(marker.object, marker.object)
        body = spec.body(name)
        if body is None:
            raise KeyError(f"no body {name!r} for marker {marker.id}")
        label = f"{name}/marker{marker.id}"
        image = aruco.generateImageMarker(known, marker.id, _CELLS * _CELL_PIXELS)
        image = np.pad(image, _CELL_PIXELS, constant_values=255)
        texture = spec.add_texture()
        texture.name = label
        texture.type = mujoco.mjtTexture.mjTEXTURE_2D
        texture.height, texture.width = image.shape
        texture.nchannel = 3
        texture.data = np.repeat(image[:, :, None], 3, axis=2).tobytes()
        material = spec.add_material()
        material.name = label
        material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = label
        # Readable on the faces the light misses, and grey enough not to clip in
        # full light: a clipped white grows into the black at the edges, which
        # moves the corners inwards by half a pixel.
        material.emission = 0.3
        material.rgba = [0.5, 0.5, 0.5, 1.0]
        material.specular = 0.0
        half = marker.size * (_CELLS + 2) / _CELLS / 2
        plate = body.add_geom()
        plate.name = label
        plate.type = mujoco.mjtGeom.mjGEOM_BOX
        plate.size = [half, half, 0.00025]
        sink = marker.pose.rotation[:, 2] * (_PROUD - plate.size[2])
        plate.pos = (np.array(marker.position) + sink).tolist()
        x, y, z, w = marker.pose.quaternion
        plate.quat = [w, x, y, z]
        plate.material = label
        plate.mass = 0.0
        plate.contype = plate.conaffinity = 0
        plate.group = 1  # visual


class MarkerPoses:
    """The poses of the objects whose ``markers`` show in ``capture()``.

    An object is reported when at least one of its markers is detected in the
    frame, otherwise absent. All its markers' corners give one pose. A single
    marker has two poses that look nearly alike, tilted opposite ways: the
    better one is reported, with a ``confidence`` of 0 when the other fits as
    well, near 1 when it fits worse by more than corner noise explains. Two markers or more give confidence 1.
    """

    def __init__(
        self,
        capture: Callable[[], Frame],
        markers: Iterable[Marker],
        dictionary: str = DICTIONARY,
    ) -> None:
        self.capture = capture
        self._markers = _by_id(markers)
        self._cv2, aruco, known = _aruco(dictionary)
        parameters = aruco.DetectorParameters()
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        # Up to 4 (doubled) pixels, but at most a cell: a wider window would
        # reach the next corner.
        parameters.cornerRefinementWinSize = 4
        parameters.relativeCornerRefinmentWinSize = 1.0
        self._detector = aruco.ArucoDetector(known, parameters)

    def object_poses(self) -> dict[str, ObservedPose]:
        return self.locate(self.capture())

    def locate(self, frame: Frame) -> dict[str, ObservedPose]:
        """The object poses in the world, from one frame."""
        grey = self._cv2.cvtColor(frame.rgb, self._cv2.COLOR_RGB2GRAY)
        # Corners are refined on a doubled image: at the size these markers
        # appear, that halves what remains of their inward bias.
        grey = self._cv2.resize(
            grey, None, fx=2, fy=2, interpolation=self._cv2.INTER_CUBIC
        )
        corners, ids, _ = self._detector.detectMarkers(grey)
        seen: dict[str, list[tuple[Marker, np.ndarray]]] = {}
        for pixels, i in zip(corners, [] if ids is None else np.ravel(ids)):
            marker = self._markers.get(int(i))
            if marker is not None:
                pair = (marker, (pixels.reshape(4, 2) + 0.5) / 2 - 0.5)
                seen.setdefault(marker.object, []).append(pair)
        poses = {}
        for name, pairs in seen.items():
            pixels = np.concatenate([p for _, p in pairs])
            if len(pairs) == 1:
                # In the marker's own frame, centred: with the object's origin
                # elsewhere, OpenCV's solver for one square starts tens of
                # pixels off and the refinement can end metres away.
                points = pairs[0][0].square()
            else:
                points = np.concatenate([m.corners() for m, _ in pairs])
            solution = self._solve(points, pixels, frame.camera.matrix)
            if solution is None:
                continue
            rotation, position, confidence = solution
            if len(pairs) == 1:
                face = pairs[0][0].pose
                rotation = rotation @ face.rotation.T
                position = position - rotation @ np.array(face.position)
            camera = frame.camera.pose
            world = camera.rotation @ position + camera.position
            poses[name] = ObservedPose(
                tuple(world.tolist()),
                quaternion_from_matrix(camera.rotation @ rotation),
                frame.stamp,
                confidence=confidence,
            )
        return poses

    def _solve(self, points, pixels, matrix):
        """The object in the camera's frame: rotation, position, confidence."""
        cv2 = self._cv2
        single = len(points) == 4
        method = cv2.SOLVEPNP_IPPE if single else cv2.SOLVEPNP_SQPNP
        found, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            points, pixels, matrix, None, flags=method
        )
        fits = []
        for rvec, tvec in zip(rvecs, tvecs) if found else ():
            rvec, tvec = cv2.solvePnPRefineLM(points, pixels, matrix, None, rvec, tvec)
            projected, _ = cv2.projectPoints(points, rvec, tvec, matrix, None)
            error = float(np.sqrt(np.mean((projected.reshape(-1, 2) - pixels) ** 2)))
            if tvec[2, 0] > 0:
                fits.append((error, rvec, tvec))
        if not fits:
            return None
        fits.sort(key=lambda fit: fit[0])
        confidence = 1.0
        if single and len(fits) > 1:
            # p(best) - p(other), for Gaussian corner noise. What the best
            # pose leaves unexplained (8 coordinates, 6 unknowns) adds to it.
            best, other = fits[0][0] ** 2, fits[1][0] ** 2
            gap = 8 * (other - best) / (_CORNER_NOISE**2 + 4 * best)
            confidence = math.tanh(gap / 4)
        _, rvec, tvec = fits[0]
        return cv2.Rodrigues(rvec)[0], tvec.ravel(), confidence
