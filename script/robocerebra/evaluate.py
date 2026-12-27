#!/usr/bin/env python3
"""Run a policy against RoboCerebra's official segmented episode protocol.

The policy is an importable callback ``module:callable`` with the signature
``policy(env, case_info, segment_index, step_limit)``, returning the
segment's ``(N, 7)`` OSC_POSE actions or a controller ``controller(obs)`` for
the next action. This command handles seeded resets, segment checks,
official ``resume(k)``, and JSON output.

The HPP policy (#159, row A)::

    python script/robocerebra/evaluate.py --rollouts 10 \
        --policy long_tamp.eval.robocerebra_policy:hpp_policy \
        --out script/robocerebra/results/<date>-ideal-hpp.json

Row C, the continuous variant (#163), runs each rollout through without
``resume(k)``: add ``--continuous``.

The perturbed conditions (#247) run by naming their cases; both rows use the
policy that recovers a dropped object::

    python script/robocerebra/evaluate.py Random_Disturbance/case1 \
        --policy long_tamp.eval.robocerebra_policy:hpp_policy_continuous --out ...

``--no-shift-replan`` turns replanning on an observed shift off.

Row B (#162) reads noisy object poses and goals written from the step texts
(``write_goals.py``)::

    python script/robocerebra/evaluate.py Mix/case1 --pose-noise 5 --angle-noise 1 \
        --goals script/robocerebra/results/<date>-goals-<model>.json \
        --policy long_tamp.eval.robocerebra_policy:hpp_policy_continuous --out ...

Row D (#186) hands each case's whole goal to long_tamp's mission loop
instead of a policy per segment, with one budget of ``--step-limit`` env
steps per task step for the rollout: ``--mission`` (no ``--policy``). Each
pick is checked against the place or pour after it, and an object whose
next step would not plan is left for last; ``--no-lookahead`` turns that off.

Long runs can be split, one case and seed per process run in parallel, and
joined afterwards::

    python script/robocerebra/evaluate.py Ideal/case1 --rollouts 1 --seed 3 ... --out parts/case1-s3.json
    python script/robocerebra/evaluate.py --merge parts/*.json --out results/<date>-ideal-hpp.json

``--compact`` with ``--merge`` keeps the file small: no indentation, and no list
of every candidate handle.
"""

from __future__ import annotations

import argparse
import importlib
import json
import math
import os
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(HERE))

from replay_demo import server_command  # noqa: E402

from long_tamp.eval import RoboCerebraClient, evaluate_cases  # noqa: E402
from long_tamp.eval.robocerebra_conditions import Condition  # noqa: E402
from long_tamp.eval.robocerebra_goals import WrittenGoals  # noqa: E402
from long_tamp.eval.robocerebra_perception import NoisyClient, PoseNoise  # noqa: E402
from long_tamp.eval.robocerebra_runner import merge_results  # noqa: E402


def _load_policy(spec: str):
    module_name, separator, name = spec.partition(":")
    if not separator or not module_name or not name:
        raise ValueError("policy must be written as module:callable")
    policy = getattr(importlib.import_module(module_name), name)
    if not callable(policy):
        raise TypeError(f"{spec} is not callable")
    return policy


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("cases", nargs="*", help="cases such as Ideal/case1")
    parser.add_argument("--policy", help="import path module:callable")
    parser.add_argument("--merge", nargs="+", metavar="JSON", help="join earlier results instead of running")
    parser.add_argument(
        "--compact", action="store_true", help="with --merge, leave out each segment's list of candidate handles"
    )
    parser.add_argument("--rollouts", type=int, default=10)
    parser.add_argument("--seed", type=int, default=0, help="first rollout seed")
    parser.add_argument("--step-limit", type=int, default=150)
    parser.add_argument(
        "--continuous",
        action="store_true",
        help="no resume(k) between segments (row C)",
    )
    parser.add_argument(
        "--mission",
        action="store_true",
        help="the whole goal as one mission, MissionRunner.run_with_repair (row D)",
    )
    parser.add_argument(
        "--no-lookahead",
        action="store_true",
        help="with --mission, do not check a pick against the place or pour after it",
    )
    parser.add_argument(
        "--no-shift-replan",
        action="store_true",
        help="do not plan again when an object is seen to jump (Random_Disturbance, Mix)",
    )
    parser.add_argument("--goals", type=Path, help="goals written by write_goals.py, instead of the cases' (row B)")
    parser.add_argument("--pose-noise", type=float, default=0.0, metavar="MM", help="object position noise, std per axis")
    parser.add_argument("--angle-noise", type=float, default=0.0, metavar="DEG", help="object rotation noise, std per axis")
    parser.add_argument("--env-sh", default="~/devel/hpp/robocerebra/env.sh")
    parser.add_argument(
        "--bench", default=os.environ.get("RC_BENCH"), help="RoboCerebra_Bench (default: env.sh's RC_BENCH)"
    )
    parser.add_argument("--out", required=True, help="JSON result path")
    args = parser.parse_args(argv)
    if args.merge:
        parts = [json.loads(Path(path).read_text(encoding="utf-8")) for path in args.merge]
        policies = sorted({part.get("policy") for part in parts})
        if len(policies) != 1:
            parser.error(f"the results come from different policies: {policies}")
        protocols = sorted({part.get("protocol") for part in parts})
        if len(protocols) != 1:
            parser.error(f"the results come from different protocols: {protocols}")
        result = merge_results(parts)
        result["policy"] = policies[0]
        result["seeds"] = sorted({seed for part in parts for seed in part.get("seeds", [])})
        result["protocol"] = parts[0].get("protocol")
        return _write(_without_handles(result) if args.compact else result, Path(args.out), compact=args.compact)
    if args.mission and (args.policy or args.continuous):
        parser.error("--mission takes neither --policy nor --continuous")
    noise = PoseNoise(args.pose_noise / 1000, math.radians(args.angle_noise))
    noisy = noise != PoseNoise(0.0, 0.0)
    if args.mission and (args.goals or noisy):
        parser.error("--mission takes neither --goals nor pose noise")
    perturbed = [case for case in args.cases if Condition.of(case) != Condition()]
    if args.mission and perturbed:
        parser.error(f"--mission does not run the perturbed conditions: {', '.join(perturbed)}")
    if not args.policy and not args.mission:
        parser.error("--policy or --mission is required unless --merge")
    if args.rollouts < 1:
        parser.error("--rollouts must be positive")
    cases = args.cases
    seeds = list(range(args.seed, args.seed + args.rollouts))
    command = server_command(args.env_sh, args.bench, no_render=True)
    with RoboCerebraClient.spawn(command) as env:
        cases = cases or [case for case in env.cases() if case.startswith("Ideal/")]
        if args.mission:
            result = _run_missions(env, cases, seeds, args.step_limit, lookahead=not args.no_lookahead)
        else:
            policy = _load_policy(args.policy)
            goals = WrittenGoals.load(args.goals) if args.goals else None
            result = evaluate_cases(
                NoisyClient(env, noise) if noisy else env,
                cases,
                goals.policy(policy) if goals else policy,
                seeds=seeds,
                step_limit=args.step_limit,
                resume=not args.continuous,
                replan_on_shift=False if args.no_shift_replan else None,
            )
            result["policy"] = args.policy
            between = "no resume" if args.continuous else "resume(k)"
            result["protocol"] = f"reset(seed); per-segment policy; {between}; OSC_POSE"
            if noisy:
                result["protocol"] += f"; object poses +N({args.pose_noise:g} mm, {args.angle_noise:g} deg)"
            if goals:
                result["protocol"] += f"; goals written by {goals.model}"
    result["seeds"] = seeds
    return _write(result, Path(args.out))


def _without_handles(value: Any) -> Any:
    """``value`` without the policies' ``handles``: every candidate of every plan,
    a third of a results file. The ones ``tried`` stay."""
    if isinstance(value, dict):
        return {key: _without_handles(item) for key, item in value.items() if key != "handles"}
    return [_without_handles(item) for item in value] if isinstance(value, list) else value


def _run_missions(
    env: RoboCerebraClient, cases: list[str], seeds: list[int], step_factor: int, lookahead: bool = True
) -> dict[str, Any]:
    from long_tamp.eval.robocerebra_mission import evaluate_mission_case
    from long_tamp.eval.robocerebra_policy import HppPolicy
    from long_tamp.eval.robocerebra_runner import summarize

    policy = HppPolicy()
    rows = {
        case: evaluate_mission_case(env, case, seeds=seeds, policy=policy, step_factor=step_factor, lookahead=lookahead)
        for case in cases
    }
    ahead = "; a pick checked against the place or pour after it" if lookahead else ""
    return {
        "cases": rows,
        "summary": summarize(rows),
        "policy": "long_tamp.eval.robocerebra_mission:evaluate_mission_case",
        "protocol": (
            f"reset(seed); one mission over the whole goal (run_with_repair); "
            f"{step_factor} env steps per task step, shared{ahead}; OSC_POSE"
        ),
    }


def _write(result: dict[str, Any], output: Path, compact: bool = False) -> int:
    output.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(result, separators=(",", ":")) if compact else json.dumps(result, indent=2)
    output.write_text(text + "\n", encoding="utf-8")
    print(json.dumps(result["summary"], indent=2))
    print(f"wrote {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
