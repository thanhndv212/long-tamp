# 0014. Observed object poses and geometric predicates

- Status: Accepted
- Date: 2026-12-26
- Issues/PRs: #137

## Context

The world state knows what the grasp tracker and the recorded facts say (ADR-0002). Neither
sees an object that moved by itself: a cube pushed off a stack, or a benchmark that shifts an
object mid-task. Replanning on such a change (#139, #247) needs `at`, `on` and `clear` read
from where the objects are.

Forces:

- **Sources differ.** A simulator gives exact poses, a marker tracker gives late and noisy
  ones, and an estimator adds a confidence. The predicates must not know which one it is.
- **Thresholds belong to the task.** 1 cm is a lot for a stack of cubes and little for a
  book on a shelf.
- **States are closed-world.** An atom that is absent is false, so "not seen" has to be told
  apart from "not there" by something other than the atoms.

## Decision

1. **`ObjectPoseSource`** (`long_tamp.tasks.task_planning.object_poses`,
   `runtime_checkable`) has one method, `object_poses() -> Mapping[str, ObservedPose]`. An
   `ObservedPose` has a position, a quaternion (`x, y, z, w`), a `stamp` in seconds on the
   source's clock, a named `frame` and a `confidence`. A call returns one snapshot. An
   object never seen is absent.
2. **`GeometricState(source, spots=, shapes=)`** is a callable that returns atoms, so it goes
   into `CompositeWorldState` like the other sources. It reads the source once per call.
   - `at(o, spot)`: the origin is within `AtTolerance.position` of a named `Spot` and, if the
     spot has an orientation, within `AtTolerance.angle` of it.
   - `on(a, b)`: with a bounding `Box` for each, `a`'s lowest point is within
     `OnTolerance.height` of `b`'s top face, and `a`'s centre is over that face or at most
     `margin` outside it. A face more than `tilt` from level supports nothing.
   - `clear(b)`: `b` was observed and no observed object is on it.
3. **No usable pose, no atoms.** An object that is absent or below `min_confidence` is not
   `at` anywhere and not `clear`. `unobserved()` lists the objects with a shape that are in
   this case.
4. **Frames are checked, not converted.** A pose in another frame than the state's raises.
   The source knows its calibration and converts before it reports.
5. **It lives in `task_planning/`** and needs only numpy, so the package still imports
   nothing from the motion stack. Sources live with what they read (`sim/`, `eval/`).

## Consequences

- #247 can feed the benchmark's exact poses, and #162 the camera's, through one interface.
- `clear(b)` can be wrong when an unseen object is on `b`. Check `unobserved()` before
  relying on it.
- Staleness is not judged: the source may keep an old pose with its old `stamp`. Rules for
  stale, hidden and held objects are in ADR-0018.
- An object held just above another can read as `on` it. A mission that needs the difference
  checks `holds` as well.
- Shapes are boxes. A bowl's box is closed at the top, so "in the bowl" is not `on`; a
  mission adds its own predicate for it.
- `on` is contact with the support directly below. Chains (`above`) are left to the domain.
