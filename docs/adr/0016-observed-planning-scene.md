# 0016. The planning scene from observed poses

- Status: Accepted
- Date: 2026-12-26
- Issues/PRs: #138

## Context

A scene's objects start where its YAML puts them. With an `ObjectPoseSource` (ADR-0014) the
planner can start from where they are, but an observed pose can't be copied into HPP as it is:

- **HPP refuses contact.** Touching bodies collide, and a resting object is seen up to a few
  millimetres inside its support: soft contacts sink about 1 mm, a camera adds its own error.
- **Some observations are wrong.** Two objects seen in the same place must not become a
  planning failure with no cause.
- **HPP's own checks don't explain it.** `isConfigValid` reports the first collision only, and
  its placement constraints need contact surfaces, which most of our scenes don't declare.
- **Phases reset free objects.** `GraspSequencePlanner` puts every object nobody holds back at
  the scene's initial configuration, so changing only the start is undone at the next phase.

## Decision

1. **`long_tamp.planning.observed.place_observed`** works on the scene's Pinocchio models and
   their active collision pairs, one object at a time. It does not call HPP, so it is tested
   without it.
2. **A stable placement is the planned upright, on whatever is underneath.** The smallest
   rotation makes the object's planned vertical axis vertical again and keeps the yaw. Then the
   object is raised out of, or lowered onto, its support, and left 1 mm above it. `x`, `y` and
   yaw are never corrected. Stacks are settled bottom up.
3. **What can't be corrected is rejected**, within `PlacementTolerance`:
   `penetrates(object, body)` for each body it can't be raised out of, `tilted(object)`,
   `out_of_bounds(object)`. All objects are checked, so one report has every problem.
4. **`MissionRunner.observe_start(source)`** replaces every copy of the initial configuration,
   or raises `ObservationRejected` and changes nothing.
5. **Not seen is not wrong.** An object without a usable pose keeps the pose it had and is
   listed in `unseen`. A held object keeps its grasp. ADR-0018 has the rules for when belief
   and observation disagree.

## Consequences

- Any scene with collision geometry works, without contact surfaces.
- An object lying on another side than planned is rejected, though it may be stable. A mission
  that allows it raises `tilt`, and the object is then turned upright, which is not where it is.
- An object seen in the air is accepted as seen (`unsupported`): some scenes hold objects there.
- Errors sideways are not corrected, so an object seen a millimetre inside a wall is rejected.
- In scenes with contact surfaces, `clearance` has to match the height their placement
  constraint expects.
- It is a start-of-mission step. Objects that move between steps are ADR-0017.
