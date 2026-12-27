# 0017. Objects that move mid-mission

- Status: Accepted
- Date: 2026-12-26
- Issues/PRs: #139

## Context

The drift check (`max_start_drift`) covers the robot's joints. If someone moves an object
during a mission, nothing notices until a hand closes on nothing. By then the wrong motion has
run, and only the object being grasped is noticed: one that now stands in the way of a motion
is not. `observe_start` (ADR-0016) reads the object poses once, before the first step.

## Decision

1. **Compare before every step's motion.** `PlanExecutor` calls `moved_objects(nodes)` after
   planning and before running, so a move made while the step was being planned is seen too.
2. **The reference is the configuration the step was planned from.** Where the last command
   ended is not enough: with plan-ahead, or in a parallel group, the plan is older or newer
   than that.
3. **Only free objects are compared.** A held object goes where its gripper or fixture does;
   whether it is still held is grasp verification's job (ADR-0009). One seen elsewhere is
   reported, not acted on (ADR-0018).
4. **What `place_observed` corrected is not a move.** The runner remembers the seen pose next to
   the placed one, so settling an object on its support doesn't use up the tolerance.
5. **Beyond the tolerance, replan the step from the observation.** The executor emits
   `world_drift` and calls `on_world_drift`. The runner puts the moved objects where they were
   seen, with ADR-0016's rules, in every copy of the initial configuration, and plans the same
   step again. A parallel group is replanned as a whole and then runs one motion after another.
6. **Check again after the replan**, since planning takes time. After three replans of one step
   the runner gives up: someone is still working there.
7. **When the step can't be replanned, it fails with a cause:** `world_drift(object)`, plus
   `penetrates(...)` and the like for a refused pose, or "no longer ready" when the step's
   preconditions stopped holding. The failure is retried like a missed grasp (ADR-0010), without
   blocking the binding: the object moved, the choice was not wrong.

## Consequences

- It is off unless `max_object_drift` is given, and needs an `ObjectPoseSource`.
- The tolerance has to be above the source's noise, and below what a grasp survives. The screw
  assembly uses 20 mm, with MuJoCo's exact poses.
- An object nobody sees counts as not moved. Old observations expire with
  `FreshPoses` (ADR-0018).
- A move during a motion is seen before the next one, not while the robot moves.
- MuJoCo has no poses before its first command, so a mission's first step isn't checked unless
  the backend was reset first.
