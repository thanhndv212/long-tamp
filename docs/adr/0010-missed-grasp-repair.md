# 0010. Repairing a missed grasp: retry from the observed world, then escalate

- Status: Accepted
- Date: 2026-10-12
- Issues/PRs: #128

## Context

ADR-0009 makes a missed grasp a fact: the step fails with `grasp_missed(g, o)`. The mission
repair loop (`plan_execute_repair`, ADR-0001) answers a failure by blocking the failed
step's binding and replanning. That is right when the binding can't work (a clamp that
can't reach a seat). It is wrong for a miss. The binding was fine, but the world changed
under it: the object moved after it was seen. Blocking `part1`'s grasp would plan the
mission without the part, or find no plan.

A miss can also repeat. The object may be out of reach, out of view, or not there at all.
The robot must then stop and say so, and a supervisor (ADR-0006) or a human needs more
than the last failure to decide what to do.

## Decision

1. **Retry, don't block.** `plan_execute_repair(..., retry=, max_retries=2)`: when
   `retry(failure)` is true, the loop replans without blocking anything, and does so at most
   `max_retries` times per step. Each retry counts as a round. `retry_missed_grasp` is the
   predicate for `grasp_missed`. Past the limit, the loop stops with
   `"<step>: still failing after N retries (<facts>)"`.
2. **The executor recovers before the retry.** In the screw-assembly example,
   `recover_missed_grasp`:
   - opens the hand (`open_gripper`, ADR-0009);
   - drops the grasps the tracker assumed for the failed step;
   - replans from the *observed* configuration, where the object is now.

   The default repair is therefore: open, re-observe, replan the pick.
3. **The fact history goes up.** `RepairOutcome.failures` lists every round's failure,
   oldest first. `Situation.failures` passes that list to the supervisor's prompt (when
   there is more than one failure), and to `escalation.json` / `escalation.md` ("Fact
   history").
4. **A miss can be injected.** `MuJoCoBackend.displace(obj, delta)` moves a free object that
   isn't gripped. `ProcessBackend` forwards it. `--inject-miss LABEL:OBJECT:DX,DY,DZ` calls
   it just before the step's motion starts.

## Consequences

- A displaced part is picked again where it lies, and the mission completes (test and V2
  smoke). Completed steps are not redone, as before.
- Other failures keep the blocking policy. A failure is retried only when `retry` says it
  is transient.
- Each retry uses a round, so `--replan` must allow for the retries
  (`--grasp-retries`, default 2).
- The replan takes the observed arms, hands and objects, but a hand that carries
  something as planned, and what it carries where it was planned in that hand. A carried
  object observed where it slipped, with a hand closed into it, would start every later
  configuration with a finger inside it. An empty hand is taken as it is: one the retry
  just opened, kept closed as planned, would arrive closed at the object. An object
  resting in a fixture (a part in the rack) is taken where it is, if it is more than 5 mm
  from where it was planned: it may be the one that moved. Within 5 mm the planned pose is
  kept, which the constraint graph projects exactly; the simulated one sits a little off.
  Only a retry asks the backend for the objects (`observed_config(like, True)`; without it
  the objects come back from `like`). The drift replan follows the same rule for the arms
  and hands and keeps the objects as planned.
- A hand the backend can't open (weld grasps: no hand is bound) starts the retry with
  its fingers as in the initial configuration, open: the observed ones are still closed,
  and the grasp edge keeps the fingers where they start.
- "Re-observe" is the backend's configuration, unless the mission has an `object_source`
  (#263, ADR-0014). Then the joints come from the backend and the objects from the source:
  the missed object where it is seen if that is more than 5 mm or 3° from the belief, even if
  a fixture was thought to hold it, and other free objects by the drift tolerances
  (ADR-0017). The belief is the start of the failed step, not the end of its plan, where the
  object is already in the hand. An object that isn't seen keeps it; so does one whose pose
  can't be planned from, which adds `penetrates(...)` and the like to the failure. The retry
  still runs: the drift check before its motion stops it if the object is clearly elsewhere.
