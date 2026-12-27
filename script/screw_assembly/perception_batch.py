#!/usr/bin/env python3
"""The M9 exit test (#141): an object moved mid-mission is noticed and handled.

For each seed, ``task_screw_assembly.py`` runs in MuJoCo and watches the
objects through a simulated camera (MuJoCo's poses with noise and misses,
``--pose-noise``). Once the driver is picked, one part is pushed 25-56 mm to a
place drawn from the seed (part 1 on odd seeds, part 2 on even ones).

Each run is classified:

- **completed**: the mission succeeded, every screw is driven, and the push
  was noticed (``world_drift``, or ``grasp_missed`` if the camera missed it);
- **escalated**: it stopped with a named cause and ``escalation.md``;
- **unclean**: anything else (a crash, a timeout, a stop without a cause, a
  push nobody noticed, a stop that has nothing to do with the push).

With ``--miss`` the part is moved 10 cm just as its grasp starts instead, too
late for the camera check: the hand closes on nothing, and the retry has to
find the part through the camera (#263). It needs ``--grasp contact``.

With ``--camera`` the poses come from ArUco markers in rendered images instead
(``screw_camera.py``, #265): real occlusion and real detection errors.

The gate passes when no run is unclean. The runs also measure false alarms:
``world_drift`` for an object nobody pushed, and ``seen_away`` for an object
that is in its gripper (true only for the pushed part, when its grasp missed).

    python3 build_scene.py --parts 2                  # in a scratch copy
    python3 perception_batch.py --seeds 10 --par 2 --out perception
    python3 perception_batch.py --collect perception --json results.json

``--collect`` only gathers the ``seed_*.json`` records that runs left, e.g.
one per CI job (``.github/workflows/pypi.yml``, input ``m9_seeds``).
"""

from __future__ import annotations

import argparse
import json
import random
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
AFTER = "bootstrap: pick driver"
#: Std per axis [mm, deg] and misses: about the marker camera's error at 0.5 m
#: (docs/usage/simulation-mujoco.md), or worse.
NOISE = "2,0.6,0.05"
PARTS = 2


def push_of(seed: int) -> tuple[str, tuple[float, float, float]]:
    """The part ``seed`` pushes and by how much [m]: away from the other part,
    and up to 15 mm away from the jig, which is 10 mm from its end."""
    part = 1 if seed % 2 else 2
    rng = random.Random(seed)
    away = -1.0 if part == 1 else 1.0  # part 1 lies at -y, part 2 at +y
    dy = away * rng.uniform(0.025, 0.055)
    return f"part{part}", (round(rng.uniform(-0.015, 0.0), 4), round(dy, 4), 0.0)


def miss_of(seed: int) -> tuple[str, tuple[float, float, float]]:
    """The part ``seed`` takes away from a closing hand, and by how much [m]:
    sideways and clear of the open fingers, away from the other part."""
    part = 1 if seed % 2 else 2
    return f"part{part}", (0.0, -0.10 if part == 1 else 0.10, 0.0)


def run_seed(seed: int, args: argparse.Namespace) -> dict[str, Any]:
    out = Path(args.out).resolve()
    run_dir = out / f"run{seed:03d}"
    summary = out / f"summary_{seed:03d}.json"
    part, delta = miss_of(seed) if args.miss else push_of(seed)
    if args.push:
        delta = tuple(float(v) for v in args.push.split(","))
    option, label = "--inject-move", AFTER
    if args.miss:
        option, label = "--inject-miss", f"{part} A0: grasp"
    move = f"{label}:{part}:{','.join(str(v) for v in delta)}"
    cmd = [
        *(sys.executable, "-u", str(HERE / "task_screw_assembly.py")),
        *("--seed", str(seed), "--no-viewer", "--backend", "mujoco"),
        *("--planner", "up", "--replan", "3", "--supervise"),
        *(("--camera",) if args.camera else ("--pose-noise", args.noise)),
        *(option, move, "--grasp", args.grasp),
        *("--run-dir", str(run_dir), "--summary", str(summary)),
    ]
    summary.unlink(missing_ok=True)
    t0 = time.monotonic()
    timed_out = False
    with open(out / f"seed_{seed:03d}.log", "w") as log:
        try:
            code = subprocess.run(
                cmd,
                stdout=log,
                stderr=subprocess.STDOUT,
                cwd=HERE,
                timeout=args.timeout,
            ).returncode
        except subprocess.TimeoutExpired:
            code, timed_out = None, True
    try:
        result = json.loads(summary.read_text())
    except (OSError, json.JSONDecodeError):
        result = None
    record = {
        "seed": seed,
        "pushed": part,
        "push_mm": [round(1000 * v, 1) for v in delta],
        "injected": "miss" if args.miss else "move",
        "source": "camera" if args.camera else "noise",
        "noise": None if args.camera else args.noise,
        "grasp": args.grasp,
        "exit": code,
        "wall_s": round(time.monotonic() - t0, 1),
        **judge(result, read_events(run_dir / "events.jsonl"), part, run_dir),
    }
    if timed_out:
        record["why"] = f"timed out after {args.timeout} s"
    (out / f"seed_{seed:03d}.json").write_text(json.dumps(record, indent=2))
    return record


def read_events(path: Path) -> list[dict[str, Any]]:
    try:
        return [json.loads(line) for line in path.read_text().splitlines() if line]
    except OSError:
        return []


def facts_named(path: Path, predicate: str) -> int:
    """How many recorded facts say ``predicate``."""
    try:
        facts = json.loads(path.read_text())["facts"]
    except OSError:
        return 0
    return sum(fact.startswith(f"{predicate}(") for fact in facts)


def judge(
    result: dict[str, Any] | None,
    events: list[dict[str, Any]],
    pushed: str,
    run_dir: Path,
    parts: int = PARTS,
) -> dict[str, Any]:
    """How a run ended, and what the camera made it do."""
    if result is None:
        return {"outcome": "unclean", "why": "no summary"}
    failure = result.get("failure") or {}
    failures = result.get("failures") or []
    facts = [f for x in [*failures, failure] for f in x.get("facts", [])]
    drifts = [e["message"] for e in events if e["role"] == "world_drift"]
    seen = [f for d in result.get("disagreements", []) for f in d["facts"]]
    held = [f for f in seen if f.startswith("seen_away(")]
    # Moved once the last step had run: nothing is replanned, so no event.
    late = [f for f in seen if f.startswith("world_drift(")]
    noticed = None
    if any(pushed in m for m in drifts):
        noticed = "world_drift"
    elif any(f.startswith("grasp_missed(") and pushed in f for f in facts):
        noticed = "grasp_missed"
        # The hand closed on nothing: seeing the part elsewhere is right.
        held = [f for f in held if pushed not in f]
    # The recorded facts, not the last plan's count: a repaired mission ran
    # several plans.
    screws = facts_named(run_dir / "facts.json", "screwed")
    stopped = (result.get("supervisor") or {}).get("stopped")
    outcome, why = "unclean", None
    if result.get("success"):
        if screws != 2 * parts:
            why = f"{screws} of {2 * parts} screws driven"
        elif noticed is None:
            why = "the push was not noticed"
        else:
            outcome = "completed"
    elif not facts:
        why = "stopped without a named cause"
    elif not stopped or not (run_dir / "escalation.md").exists():
        why = "stopped without an escalation report"
    else:
        why = f"{failure.get('step')}: {', '.join(facts)}"
        # A stop over something else, or before the push, tests nothing here.
        if noticed or any(pushed in f for f in facts):
            outcome = "escalated"
        else:
            why = f"stopped for another reason: {why}"
    return {
        "outcome": outcome,
        "why": why,
        "noticed": noticed,
        "world_drift_events": drifts,
        "false_world_drift": sum(pushed not in m for m in [*drifts, *late]),
        "false_seen_away": held,
        "screws_driven": screws,
        "screws_expected": 2 * parts,
        "steps": len(result.get("blocks", [])),
        "task_replans": result.get("task_replans"),
        "retries": result.get("retries"),
        "facts": facts,
        "mission_s": result.get("seconds"),
    }


def summarize(records: list[dict[str, Any]], expected: int) -> dict[str, Any]:
    by = {
        k: sum(r["outcome"] == k for r in records)
        for k in ("completed", "escalated", "unclean")
    }
    noticed = [r.get("noticed") for r in records]
    return {
        "runs": len(records),
        "expected": expected,
        **by,
        "noticed": {k: noticed.count(k) for k in ("world_drift", "grasp_missed")},
        "steps": sum(r.get("steps", 0) for r in records),
        "false_world_drift": sum(r.get("false_world_drift", 0) for r in records),
        "false_seen_away": sum(len(r.get("false_seen_away", [])) for r in records),
        "gate": "PASS" if len(records) == expected and not by["unclean"] else "FAIL",
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--first", type=int, default=1)
    ap.add_argument("--par", type=int, default=1)
    ap.add_argument("--noise", default=NOISE, help="--pose-noise of every run")
    ap.add_argument(
        "--camera",
        action="store_true",
        help="watch the parts in rendered images instead of noisy poses",
    )
    ap.add_argument("--push", metavar="DX,DY,DZ", help="this push [m] on every seed")
    ap.add_argument("--grasp", choices=("weld", "contact"), default="weld")
    ap.add_argument(
        "--miss", action="store_true", help="make a grasp miss instead of a push"
    )
    ap.add_argument("--timeout", type=float, default=1800, help="s, per run")
    ap.add_argument("--out", type=Path, default=Path("perception"))
    ap.add_argument("--collect", type=Path, help="gather this folder's records")
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()
    if args.miss and args.grasp != "contact":
        ap.error("--miss needs --grasp contact: a weld has no hand to close")
    if args.collect:
        # seed_NNN.json anywhere below: one folder per CI artifact.
        found = args.collect.rglob("seed_*.json")
        records = [json.loads(p.read_text()) for p in found]
    else:
        args.out.mkdir(parents=True, exist_ok=True)
        seeds = range(args.first, args.first + args.seeds)
        with ThreadPoolExecutor(args.par) as pool:
            records = list(pool.map(lambda s: run_seed(s, args), seeds))
    records.sort(key=lambda r: r["seed"])
    for r in records:
        print(
            f"seed {r['seed']:3d} ({r['pushed']} by {r['push_mm']} mm): "
            f"{r['outcome']:9s} noticed by {r.get('noticed')}, "
            f"screws {r.get('screws_driven')}/{r.get('screws_expected')}, "
            f"{r['wall_s']} s" + (f"  ({r['why']})" if r.get("why") else ""),
            flush=True,
        )
    summary = summarize(records, args.seeds)
    print(json.dumps(summary, indent=2))
    if args.json:
        args.json.write_text(
            json.dumps({"summary": summary, "runs": records}, indent=2) + "\n"
        )
    return 0 if summary["gate"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
