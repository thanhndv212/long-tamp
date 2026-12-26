# 0018. When observation and belief disagree

- Status: Accepted
- Date: 2026-12-26
- Issues/PRs: #140

## Context

A mission has two views of its objects: what it believes (the grasp tracker, the pose each plan
ends at) and what an `ObjectPoseSource` sees (ADR-0014). A hand hides what it holds, a tracker
keeps an old pose of something it lost, and a camera can see a "held" object on the table.
Without rules, every reader of the poses decides for itself.

## Decision

1. **Held objects follow the grasp tracker.** Their observed pose is not used for atoms, for the
   planning scene or for drift. A hand hides the object and confuses detectors, and whether a
   grasp succeeded is measured by the hand itself (ADR-0009).
2. **Old observations expire.** Beyond `max_age`, an object counts as not observed: no `at`, `on`
   or `clear` atoms, and planning keeps the pose it believed. Not seen is not wrong (ADR-0016).
   Age is measured on the source's own clock.
3. **A disagreement about a held object is a fact, not a decision.** When it is seen (fresh and
   confident) beyond the drift tolerances from where the step's plan has it, the runner reports
   `seen_away(object, holder)` once per step and goes on. The supervisor gets it in its
   `Situation`, apart from the state, and so does the escalation report.
4. **For a free object, the observation wins:** that is `world_drift` (ADR-0017).
5. **Rules 1 and 2 are pose-source wrappers**, `FreePoses` and `FreshPoses`. All readers take a
   source, so they follow the same rules without options of their own.

## Alternatives

- *Release the object in the tracker when it is seen elsewhere.* One wrong detection would make
  the robot plan with a full hand it believes empty.
- *Fail the step on a disagreement.* The same detection would stop a healthy mission.
- *Put `seen_away` in the world state.* It is no predicate of any domain, so the planner and the
  goal checks would have to ignore it.

## Consequences

- An object dropped in transit is not recovered at once. The mission goes on to "place" it; then
  it is free, seen away from where it should be, and the next step's check reports `world_drift`.
  After the last step nothing checks.
- `seen_away` is only looked for when `max_object_drift` is given.
- `FreshPoses` without a `clock` can't tell when the whole source stopped.
- An expired pose and an object never seen look the same to the reader.
