# Simulation (MuJoCo)

`long_tamp.sim.mjcf` exports a task's planning scene to MuJoCo. It reads the same YAML
task config the planner loads and writes one MJCF file whose bodies and joints keep HPP's
names, so a configuration planned by HPP maps straight onto the simulation. The MuJoCo execution
backend (below) runs planned paths in it under tracking control.

```bash
pip install "long-tamp[sim]"
python -m long_tamp.sim.mjcf script/screw_assembly/config/screw_assembly_config.yaml -o mjcf/
# wrote mjcf/screw_assembly.xml: 62 bodies, 29 joints (5 free), 10 mimic equalities, 49 meshes
python -m mujoco.viewer --mjcf=mjcf/screw_assembly.xml
```

```python
from long_tamp.sim.mjcf import export_mjcf, fk_mismatch, qpos_from_pinocchio

export = export_mjcf("config.yaml", "mjcf/", object_poses={"part1": [0.4, 0, 0.41, 0, 0, 0, 1]})
model = export.load()                                    # mujoco.MjModel
qpos = qpos_from_pinocchio(model, hpp_model, q)          # an HPP configuration, as MuJoCo qpos
errors = fk_mismatch(model, hpp_model, q)                # {body: pose error}
```

## What the export does

| In the task config | In MJCF |
|---|---|
| a robot or environment URDF | its links as bodies, fixed at the configured `pose` (identity by default), under `<name>/` |
| an object URDF | the same, with a free joint `<name>/root_joint` at its `initial_pose_xyzquat` (or `object_poses`) |
| `<mimic>` joints (the Robotiq fingers) | joint equality constraints |
| a link named `world` | `world_link` (MuJoCo reserves `world`, and would drop every transform above it) |
| mesh paths | resolved like the planner resolves them, COLLADA converted to STL, copied to `meshes/` next to the MJCF (the folder can move) |
| visual geometry | kept in geom group 1, without contacts; collision geometry is group 0 |

Quaternions are `x, y, z, qx, qy, qz, qw` in the config and in HPP, and `w, x, y, z` in
MuJoCo; `qpos_from_pinocchio` reorders them.

## Kinematics match HPP

`fk_mismatch` sets the same configuration in MuJoCo and in HPP's Pinocchio model and
compares the pose of every body both have. On the screw-assembly cell (60 bodies: both
arms and grippers, the fixtures, every part and the driver) the largest error is below
1e-7 m / rad, at the start configuration and at random ones
(`tests/test_sim_mjcf.py`).

## Executing plans in MuJoCo: `MuJoCoBackend`

`long_tamp.sim.MuJoCoBackend` is an execution backend ([Execution backends](execution.md))
that runs each planned path in the exported scene with a controller in the loop:

```python
from long_tamp.sim import MuJoCoBackend, QposMap, export_mjcf

export = export_mjcf("config.yaml", "run/mjcf")
backend = MuJoCoBackend(export, QposMap(export.load(), hpp_model), speed=math.inf)
executor = PlanExecutor(session, backend=backend)      # or run_command(backend, command)
```

The screw assembly runs on it with `--backend mujoco`:

```bash
python task_screw_assembly.py --seed 1 --no-viewer --backend mujoco --run-dir runs/sim
```

| | |
|---|---|
| Tracking control | a torque motor per driven joint (mimic followers excluded): PD on the path's position and velocity, gains scheduled on the joint's apparent inertia for a critically damped response at `bandwidth` (10 Hz), gravity and Coriolis compensated, torques limited to the URDF effort; damping runs through MuJoCo's implicit integrator |
| Grippers | the planner's finger joint is tracked like any joint; the Robotiq linkage follows through its mimic equalities |
| Grasps | welds by default (`grasp="contact"`: the fingers hold the object by friction, and each step corrects the integration errors that would let it creep as the arm moves). At each command's start every object is welded to what carries it in the plan (a robot link it moves rigidly with, else the world). A new grasp snaps the object into the planner's grasp if it is within `grasp_tolerance` (2 cm); otherwise the command fails, "grasp missed". A release leaves the object where the simulation put it |
| Timing | planned paths keep their geometry but not always a followable timing (they may start at full speed, or turn corners instantly): each is retimed along its own parameter, rest to rest, never faster than planned, within the URDF velocity limits and `max_acceleration` (3 rad/s²), slowing through corners, then stretched until inverse dynamics needs at most `torque_margin` (80 %) of each joint's effort |
| Contacts | off by default (`contacts=True`): paths are collision-free in the planner and grasps are welds |
| Speed | `speed` simulated seconds per wall-clock second; `math.inf` runs each command in one poll |

The simulation starts at the first command's start configuration and then runs
continuously, so each command starts wherever the previous one left the robot and the
objects.

### Metrics

Each command's `motion` event ([Mission events](events.md)) carries what the backend
measured:

| Metric | Meaning |
|---|---|
| `tracking_error` | largest driven-joint error along the command [rad] |
| `drift` | joint error once the command has settled [rad] |
| `start_drift` | how far the robot was from the path's start when the command began [rad] |
| `object_drift` | largest object position error against the plan, at the end [m] |
| `grasp_error` | how far a newly grasped object was from its planned grasp [m] |
| `time_scale` | retimed duration over the planned one |
| `sim_seconds` | simulated time |
| `kinematic_objects` | objects that moved with nothing rigidly and were driven along their plan |

The screw assembly's `--summary` adds an `execution` block with the worst of each.

## Camera and observed poses

`CameraView` renders RGB frames of the scene from any pose, without touching the model or its
physics. The camera frame is the optical one: x right, y down, z forward.

```python
from long_tamp.sim import Camera, CameraView, MarkerPoses, MuJoCoBackend, box_markers
from long_tamp.tasks.task_planning import Box, GeometricState, NoisyPoses

cube = Box((0.015, 0.015, 0.015))
markers = box_markers("cube1", cube, size=0.022, first_id=0)     # ids 0-4: top and sides
backend = MuJoCoBackend(export, to_qpos, markers=markers)

camera = Camera.look_at((0.0, -0.25, 0.3), target=(0.0, 0.0, 0.0), width=640, height=480)
view = CameraView(backend.model, backend.data, camera)
view.capture().png()                                             # for a file, or a model

exact = backend                                                  # MuJoCo's own poses
noisy = NoisyPoses(backend, position=0.005, angle=0.03, dropout=0.05, seed=0)
seen = MarkerPoses(view.capture, markers)                        # detected in the frame
state = GeometricState(seen, shapes={"cube1": cube})             # on / clear / at
```

All three are an `ObjectPoseSource` (ADR-0014), so the predicates don't know which one they
read. `NoisyPoses` wraps any source. Its noise depends on the seed, the object and the
timestamp only, so a run repeats.

When the mission talks to the simulator from another process (`ProcessBackend`,
`RemoteBackend`), give the camera to the backend instead: it renders and detects where the
simulation runs, and only the poses cross over.

```python
backend = MuJoCoBackend(export, to_qpos, markers=markers, camera=camera)
backend.seen_poses()                                             # what the camera sees
backend.object_poses()                                           # still MuJoCo's own poses
```

To plan a mission from what a source sees instead of the poses in the scene file, call
`observe_start` before running it (ADR-0016):

```python
from long_tamp.planning import ObservationRejected

try:
    observed = runner.observe_start(seen)                        # a MissionRunner
except ObservationRejected as error:
    print(error.facts)                                           # ["penetrates(part1, workbench)"]
```

Each object is levelled and moved vertically onto its support, within `PlacementTolerance`
(10 mm and 0.2 rad by default). An object that is not seen keeps its pose from the scene file
and is listed in `observed.unseen`; one that is held stays in its grasp. The simulator has no
poses before `reset(q)` or its first command, and `observe_start` refuses a source that sees
nothing. `run_mission(max_object_drift=0.02)` keeps comparing during the mission, see
[objects that moved](execution.md#objects-that-moved).

- **Extras:** markers need OpenCV (`pip install "long-tamp[sim,vision]"`). The camera alone
  needs only `sim`.
- **No display:** set `MUJOCO_GL=egl` (GPU) or `osmesa` (software) before Python starts.
- **Pixels:** the same state gives the same frame on one machine. Another GPU or GL backend
  may differ in the last bits.

Error of the marker poses against MuJoCo's own: a 30 mm cube with 22 mm markers, 640x480,
45 degree field of view, the camera looking down at 45 degrees, 600 random places and yaws per
row (`script/sim_camera/marker_error.py`). Errors are over the poses with a confidence of at
least 0.5, `GeometricState`'s default:

| Markers | Distance | Seen | Confident | Position, median / p95 | Angle, median / p95 |
| --- | --- | --- | --- | --- | --- |
| top only | 0.2 m | 100% | 100% | 0.4 / 0.8 mm | 0.1 / 0.3° |
| top only | 0.3 m | 100% | 100% | 0.9 / 1.7 mm | 0.2 / 0.4° |
| top only | 0.4 m | 100% | 95% | 1.7 / 3.5 mm | 0.3 / 0.6° |
| top only | 0.5 m | 100% | 38% | 2.4 / 6.3 mm | 0.5 / 1.2° |
| top only | 0.6 m | 99% | 0% | 5.5 / 5.5 mm | 0.6 / 0.6° |
| top and sides | 0.2 m | 100% | 100% | 0.1 / 0.2 mm | 0.1 / 0.2° |
| top and sides | 0.3 m | 100% | 100% | 0.2 / 0.6 mm | 0.1 / 0.3° |
| top and sides | 0.4 m | 100% | 100% | 0.5 / 1.3 mm | 0.2 / 0.6° |
| top and sides | 0.5 m | 100% | 98% | 1.1 / 4.5 mm | 0.6 / 1.5° |
| top and sides | 0.6 m | 100% | 74% | 2.7 / 8.3 mm | 1.1 / 2.5° |

A single small marker can be read as tilted either way. `MarkerPoses` gives such a pose a low
confidence instead of guessing, so put markers on several faces. The frames have no lens
distortion, blur or sensor noise: expect a real camera to do worse.

### In the screw cell

`--camera` watches the parts of the screw assembly in rendered images
(`script/screw_assembly/screw_camera.py`): two 45 mm markers on each part, one 1280x960 camera
1.2 m away. `measure_camera.py` compares it with MuJoCo's poses on the recorded motions of ten
missions:

| When | Seen | Position, median / p95 / max | Angle, median / max |
| --- | --- | --- | --- |
| after a motion, where the mission looks | 420 of 420 | 0.3 / 0.8 / 3.7 mm | 0.3 / 0.5° |
| during the motions | 2896 of 3000 | 0.3 / 0.8 / 17.6 mm | 0.3 / 2.4° |
| a part pushed 25-56 mm | 200 of 200 | 0.3 / 0.8 / 0.9 mm | 0.4 / 0.8° |

A camera above the bench saw the parts in only 190 of the 420 looks: the arms are in the way.
The driver has no marker, because an arm or its rack holds it all the time.

## Not yet

- Contact-rich grasping and screwing: grasps are welds. Contact grasps, and a screwing skill
  with a torque threshold, are #19.
- The arm and gripper models are the planner's URDFs; sourcing them, with their dynamics,
  from the vendors' packages is #67.
- Textures are not carried over (the drill's `.obj` keeps its shape, not its image).
