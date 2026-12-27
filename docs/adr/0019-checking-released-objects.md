# 0019. Checking what a step released

- Status: Accepted
- Date: 2026-12-27
- Issues/PRs: #262

## Context

The object check runs before each step's motion (ADR-0017). An object dropped while it was
carried or put down was therefore found by the *next* step, after its own step had recorded
effects such as `placed_at(cup, tray)`. After the last step nothing looked, so a mission that
dropped its last object reported success.

## Decision

1. **Check before committing.** `PlanExecutor` calls `before_commit(nodes)` once a step's motion
   has run and before its effects are recorded. The effects of a step that fails there are never
   believed. With plan-ahead this is at the handoff, on the planning thread.
2. **Only what was let go is compared:** the objects held at some point of the step (or of the
   parallel group) and by nothing at its end, with the configuration its plan ends at. A part an
   arm hands to a clamp is still held. When nothing was let go, the source is not read.
3. **A released object seen elsewhere fails the step** with `world_drift(object)`. Its motion has
   run, so the step is not replanned in place. The run stands where the step ended, with the
   object where it was seen, and the repair loop plans the goal again from there. A next step
   planned ahead is forgotten.
4. **After the last step, every free object is compared once more.** One that moved is reported
   in `disagreements` as `world_drift(object)`; the mission still succeeds. No step depends on it
   any more, and whether the goal still holds is for the domain's world state to say.

## Alternatives

- *Allow `after_motion` with plan-ahead.* The verifier behind it takes an image right after the
  motion, which plan-ahead can't promise.
- *Fail the mission when anything moved at the end.* Someone taking the finished work away would
  turn a good mission into a failed one.

## Consequences

- None of a failed step's effects are recorded, also those that did happen.
- Replanning needs to know where the object is now in the domain's terms. With only recorded
  facts, a dropped object is in no region, so repair finds no plan and stops with the cause. A
  geometric source (`GeometricState`) gives it a region again.
- If the goal doesn't say where the object should be, replanning may find the goal already met,
  and the mission succeeds with the failure in its history.
- An object nobody sees counts as released where planned (ADR-0018), and so does one that falls
  after the check, until the next one.
- An object still held at the end of the mission is only reported (`seen_away`).
