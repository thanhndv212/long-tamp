# Architecture decision records

Short records of design decisions that shape `long_tamp`: the context, the decision,
and its consequences. They explain *why* the code is the way it is, so a later change
can revisit a decision knowingly instead of by accident.

Write an ADR before (or with the first PR of) any change that adds a public interface,
a module boundary, a dependency, or changes the plan IR schema.

- File: `NNNN-short-title.md`, numbered in order, never renumbered.
- Status: `Proposed` → `Accepted` → possibly `Superseded by NNNN` or `Deprecated`.
  Don't rewrite an accepted ADR's decision; write a new one that supersedes it.
- Keep it to a page. Link issues, PRs and docs instead of repeating them.

## Template

```markdown
# NNNN. Title

- Status: Proposed | Accepted | Superseded by NNNN | Deprecated
- Date: YYYY-MM-DD
- Issues/PRs: #…

## Context
What problem, what forces, what we know (with evidence).

## Decision
What we will do.

## Consequences
What becomes easier, harder, or required. What we give up.
```

## Index

| ADR | Title | Status |
|---|---|---|
| [0001](0001-planner-refiner-executor.md) | Split task planner, refiner and executor | Accepted |
| [0002](0002-effects-as-runtime-guards.md) | Capability effects are checked at plan time and at run time | Accepted |
| [0003](0003-screw-assembly-reference-track.md) | Screw assembly is the reference mission for validation | Accepted |
| [0004](0004-execution-contract.md) | The execution contract: polled backends, heartbeats, duration-scaled deadlines | Accepted |
| [0005](0005-partial-order-plans.md) | Partial-order plans and concurrent arms | Accepted |
| [0006](0006-ai-model-integration.md) | AI model integration: one gateway, typed roles, gated tools | Accepted |
| [0007](0007-remote-execution.md) | Remote execution: backends served over TCP, JSON frames, stop on disconnect | Accepted |
| [0008](0008-gripper-models.md) | Gripper models: one protocol, a rotary-jaw model, a preset registry | Accepted |
| [0009](0009-grasp-verification.md) | Grasp verification: a hand interface, measured openings, facts | Accepted |
| [0010](0010-missed-grasp-repair.md) | Repairing a missed grasp: retry from the observed world, then escalate | Accepted |
| [0011](0011-mission-domain.md) | Mission domains: one protocol for any robot and task | Accepted |
| [0012](0012-mission-runner.md) | The generic mission runner | Accepted |
| [0013](0013-splitting-the-two-large-classes.md) | Splitting `grasp_sequence.py` and `pyhpp.py`; exceptions and logging | Accepted |
| [0014](0014-observed-object-poses.md) | Observed object poses and geometric predicates | Accepted |
| [0015](0015-simulated-camera.md) | A simulated camera outside the model, and poses read from it | Accepted |
| [0016](0016-observed-planning-scene.md) | The planning scene from observed poses | Accepted |
| [0017](0017-object-drift.md) | Objects that move mid-mission | Accepted |
| [0018](0018-observation-and-belief.md) | When observation and belief disagree | Accepted |
| [0019](0019-checking-released-objects.md) | Checking what a step released | Accepted |
