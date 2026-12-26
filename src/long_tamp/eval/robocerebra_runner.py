"""Segmented RoboCerebra evaluation, with or without the benchmark's resume.

The policy callback receives the live client and one annotated task segment,
and returns OSC_POSE actions for that segment: an ``(N, 7)`` array (open
loop), or a controller ``controller(obs) -> (7,)`` stepped closed loop from
each observation (an ``info`` dict on it is recorded with the segment). This keeps planning in the
caller (for example, a MissionRunner-backed policy) while this module owns
seeding, the 150-step budget, benchmark resume semantics, and result records.

With ``resume=False`` (row C, the continuous variant) the rollout runs
through: each segment starts where the previous one left the scene, so an
early failure carries into later segments, as in the published rollouts.

The cases of ``Random_Disturbance``, ``Observation_Mismatching`` and ``Mix``
are perturbed as the benchmark does (:mod:`.robocerebra_conditions`): their
objects are shifted under the policy, their instructions lag the scene.
"""

from __future__ import annotations

import time
from collections.abc import Callable, Sequence
from typing import Any

import numpy as np

from .robocerebra import RoboCerebraClient
from .robocerebra_conditions import (
    SHIFT_STEP,
    Condition,
    ObservedObjects,
    Settling,
    ShiftDetector,
    Shifter,
)

Policy = Callable[[RoboCerebraClient, dict[str, Any], int, int], Any]
Controller = Callable[[dict[str, Any]], Any]

DUMMY = np.array([0.0] * 6 + [-1.0])  # LIBERO's dummy action: the gripper opens


def evaluate_case(
    env: RoboCerebraClient,
    case: str,
    policy: Policy,
    *,
    seeds: Sequence[int],
    step_limit: int = 150,
    resume: bool = True,
    max_attempts: int = 3,
    replan_on_shift: bool | None = None,
) -> dict[str, Any]:
    """Evaluate one case over ``seeds``; each policy call is one segment.

    The policy returns an ``(N, 7)`` array of normalized OSC_POSE actions,
    or a controller called with each observation for the next action.
    Actions are applied one at a time so the first successful check stops
    the segment immediately; a controller runs until then or the budget is
    spent. Unused budget is not carried forward. With ``resume``, later
    segments start from the official ``resume(k)`` state; without it, from
    the state the previous segment left, so a controller with a ``done``
    attribute runs on past the success (a place still has to release and
    retreat) until it is done or the budget is spent; one that moved and is
    done without the segment registering is replaced by a new policy call, up to
    ``max_attempts`` calls a segment (recorded as ``replans``).
    ``success_step`` is the step the segment's predicates registered at.

    ``replan_on_shift`` (default: in the conditions that shift objects)
    watches the objects' observed poses: when one jumps before the segment
    registers, the hand holds still until it rests, then the policy is
    called again. The calls after it have ``max_attempts`` of their own, with
    ``resume`` too: a place whose object left the hand is a pick, then a
    place. The segment records the ``shift`` made and the jumps ``observed``.

    Where the instruction lags, segment 0 is ``lagged``: its subtasks are
    done and ``excluded`` from the score, and its policy runs until done.
    Segment 1 then starts, in both variants, from the state it leaves.
    """
    if step_limit <= 0:
        raise ValueError("step_limit must be positive")
    info = env.load(case)
    spans = info["spans"]
    if not spans:
        raise ValueError(f"{case} has no annotated task segments")
    condition = Condition.of(case)
    watch = condition.shifts if replan_on_shift is None else replan_on_shift
    rollouts: list[dict[str, Any]] = []
    for seed in seeds:
        obs, excluded = _start(env, info, condition, int(seed))
        shifter = Shifter(info.get("movable"), int(seed))
        source = ObservedObjects(info.get("objects", ()))
        detector = ShiftDetector()
        segments = []
        for index, span in enumerate(spans):
            started = time.time()
            plan = first = policy(env, info, index, step_limit)
            policy_seconds = time.time() - started
            actions = (
                plan if callable(plan) else _actions(plan, case, index, step_limit)
            )
            used, monitor, replans = 0, [], []
            lagged = condition.lags and index == 0
            chain = not resume or (condition.lags and index == 1)
            attempts, gripper = 1, 1.0
            shift: dict[str, Any] | None = None
            observed: list[dict[str, Any]] = []
            settling: Settling | None = None
            own = _segment_objects(info, index)
            detector.reset()
            source.update(obs)
            if watch:
                _jumps(detector, source)
            moving, offset = _moving(actions), 0
            result = env.check()
            success_step = 0 if _segment_done(info, result, index) else None
            while used < step_limit and not result["all_done"]:
                done = getattr(actions, "done", True)
                if lagged:
                    if getattr(actions, "done", False):
                        break
                elif success_step is not None and (resume or done):
                    break
                if (
                    condition.shifts
                    and shifter.enabled
                    and shift is None
                    and used == SHIFT_STEP
                    and condition.resumes(index)
                ):
                    shift = {**shifter.draw(index), "step": used}
                    obs = env.shift_object(shift["object"], shift["y"]).get("obs", obs)
                    source.update(obs)
                if watch and success_step is None:
                    moved = _jumps(detector, source)
                    if moved:
                        observed.append({"step": used, "objects": moved})
                        before = settling.objects if settling else []
                        settling = Settling(sorted({*before, *moved}), gripper)
                if settling is not None and settling.settled(source.object_poses()):
                    # Plan again from the scene as it now is.
                    started = time.time()
                    plan = policy(env, info, index, step_limit - used)
                    policy_seconds += time.time() - started
                    replans.append(
                        {**getattr(plan, "info", {}), "after": settling.objects}
                    )
                    new = (
                        plan
                        if callable(plan)
                        else _actions(plan, case, index, step_limit - used)
                    )
                    kept = not own & set(settling.objects) and _moving(actions)
                    settling = None
                    if _moving(new) or not kept:
                        actions, offset = new, used
                        moving, attempts, chain = _moving(new), 1, True
                    continue
                if (
                    settling is None
                    and chain
                    and not lagged
                    and success_step is None
                    and moving
                    and done
                    and attempts < max_attempts
                ):
                    # The controller ran out with the segment
                    # not done; plan again from the scene as it now is.
                    started = time.time()
                    plan = policy(env, info, index, step_limit - used)
                    policy_seconds += time.time() - started
                    replans.append(dict(getattr(plan, "info", {})))
                    actions = (
                        plan
                        if callable(plan)
                        else _actions(plan, case, index, step_limit - used)
                    )
                    moving, offset = _moving(actions), used
                    attempts += 1
                    continue
                if settling is not None:
                    action = settling.action()
                elif callable(actions):
                    action = np.asarray(actions(obs), dtype=float)
                elif used - offset < len(actions):
                    action = actions[used - offset]
                else:
                    break
                result = env.step(action)
                obs = result.get("obs", obs)
                source.update(obs)
                gripper = float(action[6])
                monitor.extend(result.get("monitor", []))
                used += 1
                if success_step is None and _segment_done(info, result, index):
                    success_step = used
            segment_done = success_step is not None
            segments.append(
                {
                    "segment": index,
                    "description": info["steps"][index],
                    "demo_span": list(span),
                    "step_limit": step_limit,
                    "steps_used": used,
                    "success_step": success_step,
                    "total_completed": result["total_completed"],
                    "total": result["total"],
                    "all_done": result["all_done"],
                    "segment_success": segment_done,
                    "policy_seconds": round(policy_seconds, 3),
                    "monitor": monitor,
                    **({"policy": first.info} if hasattr(first, "info") else {}),
                    **({"replans": replans} if replans else {}),
                    **({"lagged": True} if lagged else {}),
                    **({"shift": shift} if shift else {}),
                    **({"observed": observed} if observed else {}),
                }
            )
            if result["all_done"]:
                break
            if resume and index + 1 < len(spans) and condition.resumes(index + 1):
                obs = env.resume(index + 1).get("obs", obs)
        final = {**env.check(), "excluded": excluded}
        rollouts.append(
            {
                "seed": int(seed),
                "success": bool(final["all_done"]),
                "total_completed": final["total_completed"],
                "total": final["total"],
                "completed_share": _share(final),
                **({"excluded": excluded} if excluded else {}),
                "segments": segments,
            }
        )
    return {
        "case": case,
        "model": info.get("model", "bddl"),
        "step_limit": step_limit,
        "resume": resume,
        **({"replan_on_shift": watch} if condition.shifts or watch else {}),
        "rollouts": rollouts,
        "success_rate": (
            sum(row["success"] for row in rollouts) / len(rollouts) if rollouts else 0.0
        ),
    }


def _start(
    env: RoboCerebraClient, info: dict[str, Any], condition: Condition, seed: int
) -> tuple[dict[str, Any], int]:
    """Start a rollout: the observation, and how many subtasks do not count.

    Where the instruction lags, the scene jumps to step 1's state, whose
    earlier subtasks are marked done, and only then settles (``eval_openvla.py``
    does when the first step's span starts at 0), the gripper opening.
    """
    if not condition.lags:
        return env.reset(step=0, seed=seed).get("obs"), 0
    env.reset(step=0, seed=seed, settle=0)
    start = env.resume(1)
    obs = start.get("obs")
    if info["spans"][0][0] == 0:
        for _ in range(info.get("num_steps_wait", 15)):
            obs = env.step(DUMMY).get("obs", obs)
    return obs, len(start.get("resumed", ()))


def _jumps(detector: ShiftDetector, source: ObservedObjects) -> list[str]:
    hand = source.obs.get("robot0_eef_pos")
    return [] if hand is None else detector(source.object_poses(), hand)


def _segment_objects(info: dict[str, Any], segment: int) -> set[str]:
    """The objects of the predicates annotated for this task step."""
    return {
        name
        for obj, steps in info.get("goal_steps", {}).items()
        for k, step in enumerate(steps)
        if step == segment
        for name in (obj, *info.get("goal", {}).get(obj, [[]] * len(steps))[k][1:])
    }


def _moving(actions: Any) -> bool:
    """A controller with motion to run (one done from the start holds still:
    planning it again gives the same answer)."""
    return callable(actions) and not getattr(actions, "done", True)


def _share(result: dict[str, Any]) -> float:
    """The share of the case's key transitions that hold (the paper's Eq. 1)."""
    excluded = result.get("excluded", 0)
    total = result["total"] - excluded
    return round((result["total_completed"] - excluded) / total, 4) if total else 0.0


def _actions(raw: Any, case: str, index: int, step_limit: int) -> np.ndarray:
    """An open-loop policy's actions as ``(N, 7)``, within the budget."""
    actions = np.asarray(raw, dtype=float)
    if actions.size == 0:
        return np.empty((0, 7), dtype=float)
    if actions.ndim == 1:
        actions = actions[None, :]
    if actions.ndim != 2 or actions.shape[1] != 7:
        raise ValueError(
            f"policy for {case} segment {index} returned {actions.shape}; expected (N, 7)"
        )
    if len(actions) > step_limit:
        raise ValueError(
            f"policy for {case} segment {index} used {len(actions)} actions; limit is {step_limit}"
        )
    return actions


def _segment_done(info: dict[str, Any], result: dict[str, Any], segment: int) -> bool:
    """Whether every predicate annotated for this task step has registered."""
    goal_steps = info.get("goal_steps", {})
    progress = result.get("progress", {})
    required = {
        obj: sum(task_step <= segment for task_step in steps)
        for obj, steps in goal_steps.items()
        if any(task_step == segment for task_step in steps)
    }
    return bool(required) and all(
        progress.get(obj, 0) >= count for obj, count in required.items()
    )


def evaluate_cases(
    env: RoboCerebraClient,
    cases: Sequence[str],
    policy: Policy,
    *,
    seeds: Sequence[int],
    step_limit: int = 150,
    resume: bool = True,
    replan_on_shift: bool | None = None,
) -> dict[str, Any]:
    """Evaluate multiple cases and report seed records and per-case SR."""
    rows = {
        case: evaluate_case(
            env,
            case,
            policy,
            seeds=seeds,
            step_limit=step_limit,
            resume=resume,
            replan_on_shift=replan_on_shift,
        )
        for case in cases
    }
    return {"cases": rows, "summary": summarize(rows)}


def summarize(rows: dict[str, dict[str, Any]]) -> dict[str, Any]:
    """Per-case rollout success rates, plus segment-level counts.

    Rollout success is the benchmark's metric, but the official resume marks
    earlier steps done, so it says little about the policy; each segment's
    own success (its predicates registered within its budget) does. Segments
    whose policy reported ``status: unsupported`` are counted apart.
    ``completed_share`` is the paper's metric: the share of a case's key
    transitions that hold at the end, averaged over its rollouts. Mission
    rollouts (row D) have no segments, so their summary has no segment
    counts but the mission's.
    """
    segments = [
        segment
        for row in rows.values()
        for rollout in row["rollouts"]
        for segment in rollout["segments"]
        if not segment.get("lagged")
    ]
    unsupported = [
        s for s in segments if s.get("policy", {}).get("status") == "unsupported"
    ]
    supported = [
        s for s in segments if s.get("policy", {}).get("status") != "unsupported"
    ]
    passed = [s for s in supported if s["segment_success"]]
    by_case = {}
    for case, row in rows.items():
        case_supported = [
            segment
            for rollout in row["rollouts"]
            for segment in rollout["segments"]
            if segment.get("policy", {}).get("status") != "unsupported"
            and not segment.get("lagged")
        ]
        case_passed = sum(segment["segment_success"] for segment in case_supported)
        by_case[case] = f"{case_passed}/{len(case_supported)}"
    summary = {
        "cases": len(rows),
        "rollouts_per_case": {case: len(row["rollouts"]) for case, row in rows.items()},
        "success_rate_by_case": {
            case: row["success_rate"] for case, row in rows.items()
        },
        "completed_share": _mean(
            [_share(r) for row in rows.values() for r in row["rollouts"]]
        ),
        "completed_share_by_case": {
            case: _mean([_share(r) for r in row["rollouts"]])
            for case, row in rows.items()
        },
        "segments": len(segments),
        "unsupported_segments": len(unsupported),
        "supported_segments": len(supported),
        "supported_segment_success": len(passed),
        "supported_segment_success_rate": (
            round(len(passed) / len(supported), 4) if supported else 0.0
        ),
        "supported_segment_success_by_case": by_case,
        "mean_steps_used_on_success": (
            round(sum(_success_step(s) for s in passed) / len(passed), 1)
            if passed
            else None
        ),
    }
    summary.update(_shift_summary(segments))
    mission = _mission_summary(rows)
    if mission and not segments:
        summary = {
            k: v
            for k, v in summary.items()
            if "segment" not in k and k != "mean_steps_used_on_success"
        }
    return {**summary, **mission}


def _shift_summary(segments: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """Of the shifted segments, per kind of object (the step's own, or one no
    step uses): how many passed, had the shift observed, and replanned."""
    shifted = [s for s in segments if "shift" in s]
    if not shifted:
        return {}
    kinds = {
        name: [s for s in shifted if s["shift"]["related"] is related]
        for name, related in (("related", True), ("unrelated", False))
    }
    return {
        "shifted_segments": {
            name: {
                "segments": len(kind),
                "passed": sum(s["segment_success"] for s in kind),
                "observed": sum(
                    any(s["shift"]["object"] in o["objects"] for o in s["observed"])
                    for s in kind
                    if "observed" in s
                ),
                "replanned": sum(
                    any("after" in r for r in s.get("replans", ())) for s in kind
                ),
            }
            for name, kind in kinds.items()
        }
    }


def _mission_summary(rows: dict[str, dict[str, Any]]) -> dict[str, Any]:
    """For mission rollouts (row D, no segments): the env steps used of the
    shared budget, the objects given up on, the step retries."""
    missions = [
        rollout["mission"]
        for row in rows.values()
        for rollout in row["rollouts"]
        if "mission" in rollout
    ]
    if not missions:
        return {}
    return {
        "mission_rollouts": len(missions),
        "mean_budget_used": _mean([m["steps_used"] / m["budget"] for m in missions]),
        "objects_given_up": sum(len(m["given_up"]) for m in missions),
        "step_retries": sum(r["retries"] for m in missions for r in m["rounds"]),
    }


def _success_step(segment: dict[str, Any]) -> int:
    step = segment.get("success_step")  # absent from results before row C
    return segment["steps_used"] if step is None else step


def _mean(values: Sequence[float]) -> float:
    return round(sum(values) / len(values), 4) if values else 0.0


def merge_results(parts: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """Join ``evaluate_cases`` results (for example, one per case and seed)
    into one, with each case's rollouts sorted by seed."""
    rows: dict[str, dict[str, Any]] = {}
    for part in parts:
        for case, row in part["cases"].items():
            merged = rows.setdefault(case, {**row, "rollouts": []})
            if merged["step_limit"] != row["step_limit"]:
                raise ValueError(f"{case}: step limits differ")
            if merged.get("resume", True) != row.get("resume", True):
                raise ValueError(f"{case}: resumed and continuous runs mixed")
            if merged.get("replan_on_shift") != row.get("replan_on_shift"):
                raise ValueError(f"{case}: runs with and without replanning mixed")
            if merged.get("protocol") != row.get("protocol"):
                raise ValueError(f"{case}: per-segment and mission runs mixed")
            merged["rollouts"].extend(row["rollouts"])
    for case, row in rows.items():
        seeds = [rollout["seed"] for rollout in row["rollouts"]]
        if len(set(seeds)) != len(seeds):
            raise ValueError(f"{case}: seed repeated in {sorted(seeds)}")
        row["rollouts"].sort(key=lambda rollout: rollout["seed"])
        row["success_rate"] = sum(r["success"] for r in row["rollouts"]) / len(
            row["rollouts"]
        )
    rows = dict(sorted(rows.items(), key=lambda item: _case_key(item[0])))
    return {"cases": rows, "summary": summarize(rows)}


def _case_key(case: str) -> tuple[str, int, str]:
    suite, _, name = case.rpartition("/")
    digits = "".join(ch for ch in name if ch.isdigit())
    return suite, int(digits) if digits else -1, name


__all__ = [
    "Controller",
    "Policy",
    "evaluate_case",
    "evaluate_cases",
    "merge_results",
    "summarize",
]
