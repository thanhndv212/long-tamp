"""The simulated camera and its pose sources (#151, ADR-0015)."""

import os
import zlib

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from long_tamp.execution import ProcessBackend, RemoteBackend
from long_tamp.sim import (
    BodyPoses,
    Camera,
    CameraView,
    Marker,
    MarkerPoses,
    MuJoCoBackend,
    add_markers,
    box_markers,
)
from long_tamp.tasks.task_planning import (
    Box,
    GeometricState,
    NoisyPoses,
    ObservedPose,
)
from tests.pose_source_checks import check_pose_source

CUBE = Box((0.015, 0.015, 0.015))
CAMERA = Camera.look_at((0.0, -0.25, 0.3), (0.0, 0.0, 0.02))
MARKERS = box_markers("a", CUBE, 0.022, 0) + box_markers("b", CUBE, 0.022, 5)


def rendering():
    try:
        mujoco.Renderer(mujoco.MjModel.from_xml_string("<mujoco/>"), 8, 8).close()
    except Exception as error:
        if os.environ.get("LONG_TAMP_REQUIRE_RENDERING"):
            raise
        return str(error) or type(error).__name__
    return ""


@pytest.fixture(scope="module")
def gl():
    problem = rendering()
    if problem:
        pytest.skip(f"no OpenGL context: {problem}")


def table(markers=()):
    """Two free cubes side by side on a table, ``b`` turned by 0.4 rad."""
    spec = mujoco.MjSpec()
    spec.worldbody.add_light(pos=[0, 0, 2], dir=[0, 0, -1])
    ground = spec.worldbody.add_geom()
    ground.type, ground.size = mujoco.mjtGeom.mjGEOM_PLANE, [1, 1, 0.1]
    for name, x, yaw in (("a", -0.05, 0.0), ("b", 0.05, 0.4)):
        body = spec.worldbody.add_body(name=name, pos=[x, 0, 0.015])
        body.quat = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        body.add_freejoint()
        geom = body.add_geom()
        geom.type, geom.size = mujoco.mjtGeom.mjGEOM_BOX, [0.015] * 3
    if markers:
        add_markers(spec, markers)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def errors(seen, true):
    """Position (m) and angle (rad) between two poses."""
    dot = min(1.0, abs(float(np.dot(seen.quaternion, true.quaternion))))
    return np.linalg.norm(np.subtract(seen.position, true.position)), 2 * np.arccos(dot)


# -- camera --------------------------------------------------------------------


def test_look_at_puts_the_target_in_the_middle():
    middle = [(CAMERA.width - 1) / 2, (CAMERA.height - 1) / 2]
    assert CAMERA.project([0.0, 0.0, 0.02])[0] == pytest.approx(middle)
    right, up = CAMERA.project([[0.05, 0.0, 0.02], [0.0, 0.0, 0.05]])
    assert right[0] > middle[0] and up[1] < middle[1]
    assert np.isnan(CAMERA.project([0.0, -1.0, 1.0])).all()  # behind it
    with pytest.raises(ValueError, match="along up"):
        Camera.look_at((0, 0, 1), (0, 0, 0))


def test_frames_are_reproducible_and_follow_the_state(gl):
    model, data = table()
    with CameraView(model, data, CAMERA) as view:
        first = view.capture()
        assert first.rgb.shape == (480, 640, 3)
        assert np.array_equal(first.rgb, view.capture().rgb)
        data.qpos[0] += 0.03
        mujoco.mj_forward(model, data)
        assert not np.array_equal(first.rgb, view.capture().rgb)
    with CameraView(*table(), CAMERA) as other:
        assert np.array_equal(first.rgb, other.capture().rgb)


def test_the_picture_agrees_with_the_projection(gl):
    """A small red ball shows where ``project`` says it is."""
    spec = mujoco.MjSpec()
    spec.worldbody.add_light(pos=[0, 0, 2], dir=[0, 0, -1])
    ball = spec.worldbody.add_geom()
    ball.type, ball.size = mujoco.mjtGeom.mjGEOM_SPHERE, [0.004, 0, 0]
    ball.pos, ball.rgba = [0.08, 0.04, 0.03], [1, 0, 0, 1]
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    with CameraView(model, data, CAMERA) as view:
        rgb = view.capture().rgb.astype(int)
    rows, columns = np.nonzero(rgb[:, :, 0] > rgb[:, :, 1] + 40)
    seen = [columns.mean(), rows.mean()]
    assert seen == pytest.approx(CAMERA.project(ball.pos)[0], abs=1.0)


def test_png(gl):
    with CameraView(*table(), CAMERA) as view:
        frame = view.capture()
    png = frame.png()
    assert png.startswith(b"\x89PNG\r\n\x1a\n")
    size = int.from_bytes(png[33:37], "big")
    rows = np.frombuffer(zlib.decompress(png[41 : 41 + size]), np.uint8)
    assert np.array_equal(rows.reshape(480, -1)[:, 1:].reshape(480, 640, 3), frame.rgb)


# -- exact and noisy poses -----------------------------------------------------


def test_body_poses():
    model, data = table()
    source = BodyPoses(model, data, {"a": "a", "b": "b"})
    check_pose_source(source, ["a", "b"])
    pose = source.object_poses()["b"]
    assert pose.position == pytest.approx((0.05, 0, 0.015))
    assert pose.quaternion == pytest.approx((0, 0, np.sin(0.2), np.cos(0.2)))


class Still:
    def __init__(self, count=2000, stamp=0.0):
        turned = (0.0, 0.0, np.sin(0.2), np.cos(0.2))
        self.poses = {
            f"o{i}": ObservedPose((1.0, 2.0, 3.0), turned, stamp) for i in range(count)
        }

    def object_poses(self):
        return self.poses


def test_noise_has_the_size_asked_for():
    still = Still()
    source = NoisyPoses(still, position=0.01, angle=0.05, dropout=0.25, seed=3)
    noisy = source.object_poses()
    assert len(noisy) == pytest.approx(1500, abs=80)
    offsets = np.array([np.subtract(p.position, (1, 2, 3)) for p in noisy.values()])
    assert offsets.std(axis=0) == pytest.approx([0.01] * 3, rel=0.1)
    assert offsets.mean(axis=0) == pytest.approx([0.0] * 3, abs=0.001)
    turns = [errors(p, still.poses["o0"])[1] for p in noisy.values()]
    assert np.sqrt(np.mean(np.square(turns)) / 3) == pytest.approx(0.05, rel=0.1)


def test_noise_depends_on_the_seed_and_the_instant_only():
    def read(stamp=0.0, count=20, **kwargs):
        source = NoisyPoses(Still(count, stamp), position=0.01, dropout=0.3, **kwargs)
        assert source.object_poses() == source.object_poses()
        return source.object_poses()

    assert read(seed=1) == read(seed=1)
    assert read(seed=1) != read(seed=2)
    assert {p.position for p in read(stamp=1.0).values()}.isdisjoint(
        p.position for p in read(stamp=1.1).values()
    )
    more = read(count=40)
    assert all(more[name] == pose for name, pose in read().items())


def test_no_noise_changes_nothing_and_bad_values_raise():
    still = Still(3)
    check_pose_source(NoisyPoses(still), ["o0", "o1", "o2"])
    assert NoisyPoses(still).object_poses() == still.poses
    with pytest.raises(ValueError, match="dropout"):
        NoisyPoses(still, dropout=1.5)
    with pytest.raises(ValueError, match="position"):
        NoisyPoses(still, position=-1)


# -- markers -------------------------------------------------------------------


def test_box_markers_face_outwards():
    for marker, normal in zip(
        box_markers("a", CUBE, 0.02, 4),
        ([0, 0, 1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]),
    ):
        rotation = marker.pose.rotation
        assert rotation[:, 2] == pytest.approx(normal)
        assert np.linalg.det(rotation) == pytest.approx(1.0)
        assert marker.position == pytest.approx(np.multiply(normal, 0.015))


def test_marker_poses_match_the_simulation(gl):
    pytest.importorskip("cv2")
    model, data = table(MARKERS)
    truth = BodyPoses(model, data, {"a": "a", "b": "b"}).object_poses()
    with CameraView(model, data, CAMERA) as view:
        source = MarkerPoses(view.capture, MARKERS)
        check_pose_source(source, ["a", "b"])
        seen = source.object_poses()
        for name, pose in seen.items():
            position, angle = errors(pose, truth[name])
            assert position < 0.003 and angle < 0.05, (name, position, angle)
            assert pose.confidence == 1.0
        # a cube put on the other one, as the predicates see it
        data.qpos[7:10] = [-0.05, 0.0, 0.045]
        data.time = 1.5
        mujoco.mj_forward(model, data)
        state = GeometricState(source, shapes={"a": CUBE, "b": CUBE})
        assert {str(atom) for atom in state()} == {"on(b, a)", "clear(b)"}
        assert source.object_poses()["a"].stamp == 1.5
        # out of view
        data.qpos[7:10] = [0.0, 3.0, 0.015]
        mujoco.mj_forward(model, data)
        assert set(source.object_poses()) == {"a"}


def test_a_single_marker_says_how_sure_it_is(gl):
    """Close and slanted, one marker is enough; far away its tilt is not."""
    pytest.importorskip("cv2")
    markers = box_markers("a", CUBE, 0.022, 0, faces=("+z",))
    model, data = table(markers)
    truth = BodyPoses(model, data, {"a": "a"}).object_poses()["a"]

    def look(eye):
        with CameraView(model, data, Camera.look_at(eye, (-0.05, 0, 0.03))) as view:
            return MarkerPoses(view.capture, markers).object_poses()["a"]

    near = look((-0.05, -0.08, 0.13))
    position, angle = errors(near, truth)
    assert position < 0.003 and angle < 0.1
    assert near.confidence > 0.9
    far = look((-0.05, -0.5, 0.5))
    assert 0.0 <= far.confidence < 0.5  # GeometricState leaves it out


@pytest.mark.parametrize("position", [(0.0, 0.0, 0.0), (0.10, 0.0, 0.01)])
def test_a_single_marker_away_from_the_origin(gl, position):
    """OpenCV's solver for one square went metres wrong, with a high
    confidence, when the object's origin was not at the marker's centre."""
    pytest.importorskip("cv2")
    spec = mujoco.MjSpec()
    spec.worldbody.add_light(pos=[0, 0, 2], dir=[0, 0, -1])
    body = spec.worldbody.add_body(name="plate", pos=[-0.21, -0.05, 0.41])
    geom = body.add_geom()
    geom.type, geom.size = mujoco.mjtGeom.mjGEOM_BOX, [0.18, 0.03, 0.01]
    geom.pos = [0, 0, position[2] - 0.01]
    marker = Marker(0, "plate", 0.045, position)
    add_markers(spec, [marker])
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    truth = BodyPoses(model, data, {"plate": "plate"}).object_poses()["plate"]
    for eye in ((0, 0, 1.55), (0, -0.85, 1.25), (0.3, 0.2, 1.2)):
        camera = Camera.look_at(eye, (0, 0, 0.41), (0, 1, 0), width=1280, height=960)
        with CameraView(model, data, camera) as view:
            seen = MarkerPoses(view.capture, [marker]).object_poses()["plate"]
        # The tilt can be the mirrored one (the confidence says so).
        assert errors(seen, truth)[0] < 0.03, eye


def test_markers_leave_the_physics_alone():
    pytest.importorskip("cv2")
    plain, dressed = table()[0], table(MARKERS)[0]
    assert np.array_equal(plain.body_mass, dressed.body_mass)
    assert np.array_equal(plain.body_inertia, dressed.body_inertia)
    assert dressed.ngeom == plain.ngeom + 10
    assert not dressed.geom_contype[dressed.geom_group == 1].any()


def test_marker_mistakes_raise():
    pytest.importorskip("cv2")
    with pytest.raises(KeyError, match="no body 'cup'"):
        add_markers(mujoco.MjSpec(), [Marker(0, "cup", 0.02, (0, 0, 0))])
    with pytest.raises(ValueError, match="same id"):
        MarkerPoses(lambda: None, [Marker(0, n, 0.02, (0, 0, 0)) for n in "ab"])


# -- the backend ---------------------------------------------------------------


def test_the_backend_reports_poses_and_wears_markers(tmp_path, gl):
    pytest.importorskip("cv2")
    path = tmp_path / "scene.xml"
    path.write_text(
        """<mujoco><worldbody><light pos="0 0 2" dir="0 0 -1"/>
        <body name="box/base_link" pos="0 0 0.015"><freejoint/>
          <geom type="box" size="0.015 0.015 0.015" mass="0.1"/></body>
        </worldbody></mujoco>"""
    )
    markers = box_markers("box", CUBE, 0.022, 0)
    backend = MuJoCoBackend(path, lambda q: np.asarray(q, float), markers=markers)
    backend.reset([0, 0, 0.015, 1, 0, 0, 0])
    check_pose_source(backend, ["box"])
    backend.displace("box", (0.04, 0.02, 0))
    exact = backend.object_poses()["box"]
    assert exact.position == pytest.approx((0.04, 0.02, 0.015))
    with CameraView(backend.model, backend.data, CAMERA) as view:
        seen = MarkerPoses(view.capture, markers).object_poses()["box"]
    assert errors(seen, exact)[0] < 0.003


BOX_SCENE = """<mujoco><worldbody><light pos="0 0 2" dir="0 0 -1"/>
    <body name="box/base_link" pos="0 0 0.015"><freejoint/>
      <geom type="box" size="0.015 0.015 0.015" mass="0.1"/></body>
    </worldbody></mujoco>"""


def as_floats(q):
    return np.asarray(q, float)


def test_a_backend_with_a_camera_reports_what_it_sees(tmp_path, gl):
    pytest.importorskip("cv2")
    path = tmp_path / "scene.xml"
    path.write_text(BOX_SCENE)
    markers = box_markers("box", CUBE, 0.022, 0)
    plain = MuJoCoBackend(path, as_floats, markers=markers)
    assert not hasattr(plain, "seen_poses")
    with pytest.raises(ValueError, match="needs markers"):
        MuJoCoBackend(path, as_floats, camera=CAMERA)
    backend = MuJoCoBackend(path, as_floats, markers=markers, camera=CAMERA)
    assert backend.seen_poses() == {}  # nothing is anywhere yet
    backend.reset([0, 0, 0.015, 1, 0, 0, 0])
    for delta in ((0, 0, 0), (0.04, 0.02, 0)):
        backend.displace("box", delta)
        seen, exact = backend.seen_poses()["box"], backend.object_poses()["box"]
        assert 0 < errors(seen, exact)[0] < 0.003  # an image, not the truth
    backend.displace("box", (3, 0, 0))
    assert backend.seen_poses() == {} and set(backend.object_poses()) == {"box"}


@pytest.mark.parametrize("serve", [ProcessBackend, RemoteBackend.spawn])
def test_the_camera_works_from_another_process(tmp_path, gl, serve):
    pytest.importorskip("cv2")
    path = tmp_path / "scene.xml"
    path.write_text(BOX_SCENE)
    options = {"markers": box_markers("box", CUBE, 0.022, 0), "camera": CAMERA}
    backend = serve(MuJoCoBackend, path, as_floats, **options)
    try:
        assert backend.seen_poses() == {}
        backend.displace("box", (0.04, 0.02, 0))  # computes the kinematics
        seen, exact = backend.seen_poses()["box"], backend.object_poses()["box"]
        assert 0 < errors(seen, exact)[0] < 0.003
    finally:
        backend.close()
