"""The simulated camera of the screw cell (#265): two ArUco markers on top of
each part, and one camera on the operator's side of the bench.

The driver has no marker: an arm or its rack holds it from start to end, so
its pose never comes from the camera. ``measure_camera.py`` measures what the
camera sees of recorded missions.
"""

from __future__ import annotations

from long_tamp.sim import Camera, Marker

#: Marker width [m]: with its white margin, exactly as wide as the plate.
SIZE = 0.045
#: Marker centres along the plate [m]: clear of the tab the gripper takes
#: (x < -0.11) and of the screw holes (0.05 and 0.15).
ALONG = (-0.04, 0.10)
TOP = 0.01  # the plate's upper face

#: 1.2 m from the middle of the bench, looking down at it from the side, below
#: the arms' elbows: from above, the arms hide the part they work on.
CAMERA = Camera.look_at((0.65, -0.85, 1.25), (0.65, 0.0, 0.41), width=1280, height=960)


def part_markers(parts: int) -> list[Marker]:
    return [
        Marker(4 * (part - 1) + i, f"part{part}", SIZE, (x, 0.0, TOP))
        for part in range(1, parts + 1)
        for i, x in enumerate(ALONG)
    ]


class CameraPoses:
    """What the camera of ``backend`` sees, as an ``ObjectPoseSource``. The
    backend's own ``object_poses`` are the simulator's exact ones."""

    def __init__(self, backend) -> None:
        self._backend = backend

    def object_poses(self):
        return self._backend.seen_poses()
