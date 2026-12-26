#!/usr/bin/env python3
"""Write RoboCerebra's step goals from the step texts with a model (#162, row B).

First, once, in the container: the names in every case's scene, and its steps::

    python script/robocerebra/write_goals.py scenes --out script/robocerebra/results/goal-scenes.json

Then, with any model of the gateway (docs/usage/ai-models.md), no simulator::

    python script/robocerebra/write_goals.py write --scenes .../goal-scenes.json \
        --model openai:my-model --out script/robocerebra/results/<date>-goals-<model>.json

``write`` asks once per distinct step and scene, and scores the goals against
the cases' ``goal.json`` (which the model never sees). ``evaluate.py --goals``
runs the policy on them.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "src"))
sys.path.insert(0, str(HERE))

from long_tamp.eval.robocerebra_goals import (  # noqa: E402
    StepScene,
    WrittenGoals,
    write_step_goal,
)

KEPT = ("case", "task", "steps", "goal", "goal_steps")


def scenes(args: argparse.Namespace) -> int:
    from replay_demo import server_command

    from long_tamp.eval import RoboCerebraClient

    found = {}
    with RoboCerebraClient.spawn(server_command(args.env_sh, args.bench, no_render=True)) as env:
        for case in args.cases or env.cases():
            info = env.load(case)
            env.reset(step=0, seed=0)
            with tempfile.TemporaryDirectory() as folder:
                names = StepScene.of(info, env.export_scene(folder).manifest)
            found[case] = {**{key: info[key] for key in KEPT}, **vars(names)}
            print(case, len(info["steps"]), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(found, indent=1) + "\n", encoding="utf-8")
    return 0


def write(args: argparse.Namespace) -> int:
    from long_tamp.ai import configure, make_client
    from long_tamp.tasks.task_planning.language import GoalError, ModelGoalWriter

    configure(args.ai_env)
    data = json.loads(args.scenes.read_text(encoding="utf-8"))
    data = {case: data[case] for case in args.cases or data}
    client = make_client(args.model, timeout=args.timeout)
    asked: dict[tuple[StepScene, str], None] = {}
    for entry in data.values():
        for text in entry["steps"]:
            asked.setdefault((_scene(entry), text))
    keys = list(asked)[: args.limit]

    def answer(key: tuple[StepScene, str]) -> list[str] | GoalError:
        try:
            return write_step_goal(key[1], ModelGoalWriter(client), key[0])
        except GoalError as error:
            return error

    start = time.time()
    with ThreadPoolExecutor(args.jobs) as pool:
        answers = dict(zip(keys, pool.map(answer, keys)))
    seconds = time.time() - start

    goals = WrittenGoals(str(client.spec))
    rows = []
    for case, entry in data.items():
        scene = _scene(entry)
        if any((scene, text) not in answers for text in entry["steps"]):
            continue  # --limit

        def lookup(text: str, scene: StepScene = scene) -> list[str]:
            found = answers[scene, text]
            if isinstance(found, GoalError):
                raise found
            return found

        goals.write(case, entry["steps"], lookup)
        rows += [{"case": case, **row} for row in goals.score(entry)]
    wrong = [row for row in rows if not row["ok"]]
    records = client.records
    summary = {
        "distinct_steps": len(keys),
        "steps_scored": len(rows),
        "steps_right": len(rows) - len(wrong),
        "steps_without_goal": sum(row["goal"] is None for row in rows),
        "cases_all_right": len(goals.cases) - len({row["case"] for row in wrong}),
        "cases": len(goals.cases),
        "calls": len(records),
        "failed_calls": dict(Counter(r.error.split(":")[0] for r in records if r.error)),
        "input_tokens": sum(r.input_tokens or 0 for r in records),
        "output_tokens": sum(r.output_tokens or 0 for r in records),
        "median_call_seconds": round(sorted(r.seconds for r in records)[len(records) // 2], 2),
        "wall_seconds": round(seconds, 1),
        "wrong": wrong,
    }
    goals.save(args.out, summary=summary)
    print(json.dumps(summary, indent=1))
    return 0


def _scene(entry: dict) -> StepScene:
    return StepScene(*(tuple(entry[key]) for key in ("objects", "regions", "joints")))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    dump = commands.add_parser("scenes", help="list every case's steps and scene names (needs the benchmark)")
    dump.add_argument("cases", nargs="*")
    dump.add_argument("--env-sh", default="~/devel/hpp/robocerebra/env.sh")
    dump.add_argument("--bench", default=os.environ.get("RC_BENCH"))
    dump.set_defaults(run=scenes)
    ask = commands.add_parser("write", help="write and score the goals (needs a model)")
    ask.add_argument("cases", nargs="*")
    ask.add_argument("--scenes", type=Path, required=True)
    ask.add_argument("--model", help="<api>:<model> (default: the env file's)")
    ask.add_argument("--ai-env", help="env file with keys and endpoints")
    ask.add_argument("--jobs", type=int, default=4)
    ask.add_argument("--timeout", type=float, default=120.0)
    ask.add_argument("--limit", type=int, help="ask only the first N distinct steps")
    ask.set_defaults(run=write)
    for command in (dump, ask):
        command.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    return args.run(args)


if __name__ == "__main__":
    raise SystemExit(main())
