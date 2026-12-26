"""A camera in the simulation: RGB views of a MuJoCo scene from a chosen pose.

    camera = Camera.look_at((0.4, -0.3, 0.5), target=(0.2, 0.0, 0.0))
    view = CameraView(backend.model, backend.data, camera)
    frame = view.capture()
    frame.rgb          # height x width x 3, uint8
    frame.png()        # for a file, or a model (``long_tamp.ai``)

The camera isn't part of the model: it can be placed, moved and added without
rebuilding the scene, and it changes nothing in the physics. The same state
gives the same pixels on one machine and GL backend; other GPUs differ in the
last bits.

Rendering needs an OpenGL context. Without a display set ``MUJOCO_GL=egl``
(GPU) or ``osmesa`` (software) before MuJoCo is imported.
"""

from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass
from typing import Any

import numpy as np

from ..tasks.task_planning.object_poses import ObservedPose


@dataclass(frozen=True)
class Camera:
    """A pinhole camera without distortion, at a fixed ``pose`` in the world.

    The camera frame is the optical one (OpenCV, ROS ``*_optical_frame``): x to
    the image's right, y down, z forward. ``fovy`` is the vertical field of view
    in degrees."""

    pose: ObservedPose
    fovy: float = 45.0
    width: int = 640
    height: int = 480

    def __post_init__(self) -> None:
        if not 0.0 < self.fovy < 180.0:
            raise ValueError(f"fovy must be in (0, 180) degrees, got {self.fovy}")
        if self.width < 1 or self.height < 1:
            raise ValueError(f"empty image: {self.width} x {self.height}")

    @classmethod
    def look_at(cls, eye: Any, target: Any, up: Any = (0, 0, 1), **kwargs) -> Camera:
        """A camera at ``eye`` with ``target`` in the middle of the image and
        ``up`` upwards in it."""
        eye = np.asarray(eye, float)
        forward = np.asarray(target, float) - eye
        right = np.cross(forward, np.asarray(up, float))
        if np.linalg.norm(right) < 1e-9:
            raise ValueError("the viewing direction must not be zero or along up")
        forward, right = (v / np.linalg.norm(v) for v in (forward, right))
        rotation = np.column_stack([right, np.cross(forward, right), forward])
        quaternion = quaternion_from_matrix(rotation)
        return cls(ObservedPose(tuple(eye), quaternion), **kwargs)

    @property
    def matrix(self) -> np.ndarray:
        """The 3x3 intrinsic matrix. Pixel centres have integer coordinates."""
        focal = 0.5 * self.height / math.tan(math.radians(self.fovy) / 2)
        cx, cy = (self.width - 1) / 2, (self.height - 1) / 2
        return np.array([[focal, 0, cx], [0, focal, cy], [0, 0, 1]])

    def project(self, points: Any) -> np.ndarray:
        """The pixels (n x 2) where world ``points`` (n x 3) appear; NaN for
        the ones behind the camera."""
        offset = np.atleast_2d(np.asarray(points, float)) - self.pose.position
        local = offset @ self.pose.rotation
        local[local[:, 2] <= 0] = np.nan
        pixels = local @ self.matrix.T
        return pixels[:, :2] / pixels[:, 2:]


@dataclass(frozen=True)
class Frame:
    """An image, the camera that took it, and the simulated time ``stamp``."""

    rgb: np.ndarray
    camera: Camera
    stamp: float

    def png(self) -> bytes:
        """The image as a PNG file."""
        height, width, _ = self.rgb.shape
        rows = np.zeros((height, 1 + 3 * width), np.uint8)  # filter byte 0
        rows[:, 1:] = self.rgb.reshape(height, -1)

        def chunk(kind: bytes, data: bytes) -> bytes:
            body = kind + data
            return struct.pack(">I", len(data)) + body + _crc(body)

        header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
        return (
            b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", header)
            + chunk(b"IDAT", zlib.compress(rows.tobytes(), 6))
            + chunk(b"IEND", b"")
        )


def _crc(data: bytes) -> bytes:
    return struct.pack(">I", zlib.crc32(data))


def quaternion_from_matrix(rotation: Any) -> tuple[float, float, float, float]:
    """The unit quaternion ``(x, y, z, w)``, ``w >= 0``, of a 3x3 rotation."""
    r = np.asarray(rotation, float)
    # The symmetric matrix whose largest eigenvector is the quaternion: no
    # special cases near half turns.
    k = np.array(
        [
            [r[0, 0] - r[1, 1] - r[2, 2], 0, 0, 0],
            [r[0, 1] + r[1, 0], r[1, 1] - r[0, 0] - r[2, 2], 0, 0],
            [r[0, 2] + r[2, 0], r[1, 2] + r[2, 1], r[2, 2] - r[0, 0] - r[1, 1], 0],
            [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)],
        ]
    )
    q = np.linalg.eigh(k)[1][:, -1]
    x, y, z, w = (q if q[3] >= 0 else -q).tolist()
    return x, y, z, w


class CameraView:
    """Takes pictures of a MuJoCo ``model`` in the state of ``data``, which the
    caller keeps stepping. Close it to free the GL context."""

    def __init__(self, model: Any, data: Any, camera: Camera) -> None:
        import mujoco

        self.model, self.data, self.camera = model, data, camera
        size = model.vis.global_
        size.offwidth = max(size.offwidth, camera.width)
        size.offheight = max(size.offheight, camera.height)
        self._renderer = mujoco.Renderer(model, camera.height, camera.width)

    def capture(self) -> Frame:
        """What the camera sees now."""
        self._renderer.update_scene(self.data)
        self._aim(self._renderer.scene)
        rgb = self._renderer.render().copy()
        return Frame(rgb, self.camera, float(self.data.time))

    def _aim(self, scene: Any) -> None:
        rotation = self.camera.pose.rotation
        extent = self.model.stat.extent
        near = float(self.model.vis.map.znear * extent)
        top = near * math.tan(math.radians(self.camera.fovy) / 2)
        for eye in scene.camera:  # left and right eye: the same view
            eye.pos[:] = self.camera.pose.position
            eye.forward[:] = rotation[:, 2]
            eye.up[:] = -rotation[:, 1]
            eye.frustum_center = 0.0
            eye.frustum_width = 0.0  # from the image's aspect ratio
            eye.frustum_top, eye.frustum_bottom = top, -top
            eye.frustum_near = near
            eye.frustum_far = float(self.model.vis.map.zfar * extent)

    def close(self) -> None:
        self._renderer.close()

    def __enter__(self) -> CameraView:
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()
