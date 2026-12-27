# 0015. A simulated camera outside the model, and poses read from it

- Status: Accepted
- Date: 2026-12-26
- Issues/PRs: #151

## Context

M9 to M12 need images and observed poses in simulation before the real camera exists: to
catch an object that moved (#141), to feed vision roles (#145), and to run RoboCerebra with
perceived poses (#162). ADR-0014 defines how poses are reported, but nothing reports them.

Forces:

- The scene is exported from the planner's URDFs, which hold no camera and no textures.
- The real cubes carry ArUco markers. Benchmark objects don't, and get noisy ground truth.
- A run must repeat from its seed.

## Decision

1. **The camera is not in the model.** `CameraView(model, data, camera)` aims MuJoCo's
   renderer at a `Camera` (a world pose in the optical frame, field of view, size). No
   recompiling, and any number of views on a running backend.
2. **Three sources, one interface.** `MuJoCoBackend.object_poses()` is exact, `NoisyPoses`
   perturbs any source (so it also serves simulators outside `sim/`), and `MarkerPoses`
   detects markers in frames.
3. **Noise is a function of seed, object and stamp**, not of the order of the calls. Reading an
   instant twice gives one answer, as reading a frame twice does.
4. **One pose per object**, from the corners of all its visible markers together. A lone
   marker's mirrored solution is reported through `confidence`.
5. **OpenCV is an optional extra**, `vision` (4.9 or later, headless).

## Consequences

- Marker faces are added when the backend builds its model (`markers=`), not to the MJCF file.
- The camera is fixed in the world. A wrist camera needs a new `Camera` per frame, or a body
  to follow: not done.
- `NoisyPoses` has independent errors at each instant. Real trackers also have slow bias,
  which it doesn't model.
- A mission often runs the simulator in another process, where it can't hand out frames
  cheaply. `MuJoCoBackend(camera=)` (#265) renders and detects there and offers the result as
  `seen_poses()`; `object_poses()` stays exact, so a test can compare the two.
- CI renders in software (OSMesa), so the tests need `libosmesa6` on Linux and skip without an
  OpenGL context.
