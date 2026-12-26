"""RoboCerebra step goals written from the step's text (#162, row B).

Rows A and C read each step's goal from the case's ``goal.json``. Row B gives
the step's text to the goal writer
(:func:`~long_tamp.tasks.task_planning.language.goal_from_instruction`), with
the names in the scene as its vocabulary, and checks what it writes.

The goals are written once per case, before the rollouts, into a
:class:`WrittenGoals` file: the rollouts then need no model, and two models
can be compared on the same steps. ``goal.json`` is only read to score them
(:meth:`WrittenGoals.score`).
"""

from __future__ import annotations

import json
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from long_tamp.tasks.task_planning.language import (
    GoalError,
    GoalWriter,
    Vocabulary,
    goal_from_instruction,
)
from long_tamp.tasks.task_planning.predicates import Literal

from .robocerebra_policy import segment_specs

PREDICATES = {
    "pick": 1,
    "in": 2,
    "on": 2,
    "pour": 2,
    "open": 1,
    "close": 1,
    "turnon": 1,
    "turnoff": 1,
}


@dataclass(frozen=True)
class StepScene:
    """The names one case's goals may use."""

    objects: tuple[str, ...]
    regions: tuple[str, ...]
    joints: tuple[str, ...]  # what opens, closes or turns on

    @classmethod
    def of(cls, info: Mapping[str, Any], manifest: Mapping[str, Any]) -> StepScene:
        """From ``load``'s info and an exported scene's manifest (its regions
        include the fixtures' and objects' own, ``load``'s do not)."""
        return cls(
            tuple(sorted(info["objects"])),
            tuple(sorted(region["region"] for region in manifest["regions"])),
            tuple(sorted(info.get("articulations", {}))),
        )

    def vocabulary(self) -> Vocabulary:
        def names(values: tuple[str, ...]) -> str:
            return ", ".join(values) or "(none)"

        return Vocabulary(
            predicates=PREDICATES,
            objects=tuple(sorted({*self.objects, *self.regions, *self.joints})),
            notes=_NOTES.format(
                objects=names(self.objects),
                regions=names(self.regions),
                joints=names(self.joints),
            ),
        )

    def problem(self, goal: list[str]) -> str | None:
        """Why the step can't have this goal (``None``: it can)."""
        if len(goal) != 1:
            return "a step has exactly one literal"
        literal = Literal.parse(goal[0])
        if not literal.positive:
            return "a step's literal is positive"
        name, args = literal.atom.name, literal.atom.args
        kinds: dict[str, tuple[tuple[str, tuple[str, ...]], ...]] = {
            "pick": (("a movable object", self.objects),),
            "in": (("a movable object", self.objects), ("a region", self.regions)),
            "on": (
                ("a movable object", self.objects),
                ("a movable object or a region", (*self.objects, *self.regions)),
            ),
            "pour": (
                ("a movable object", self.objects),
                ("a movable object", self.objects),
            ),
        }
        expected = kinds.get(name, (("something that moves by a joint", self.joints),))
        for position, (arg, (kind, allowed)) in enumerate(zip(args, expected), 1):
            if arg not in allowed:
                return f"argument {position} of {name} must be {kind}, not {arg}"
        if len(set(args)) != len(args):
            return f"{name} takes two different things"
        return None


_NOTES = """\
The instruction is ONE step of a longer task: write exactly one positive literal, \
the step's own effect.
- pick(o): movable object o was grasped and lifted.
- in(o, r): object o was put into or onto region r. For a place on a table, r is the \
table's region; for a place in or on a container, shelf, stove or tray, the region \
of it the step names.
- on(o, b): object o was put on top of movable object b, when b has no region.
- pour(o, b): the content of o was poured into or onto movable object b. A step that \
puts food into a pan, pot, mug or bowl while the package stays in the hand is a pour.
- open(j), close(j), turnon(j), turnoff(j): the door, drawer or knob j was moved. For \
a drawer or door of a fixture, j is its region.
Movable objects: {objects}
Regions: {regions}
Things that move by a joint: {joints}"""


def write_step_goal(text: str, writer: GoalWriter, scene: StepScene) -> list[str]:
    """The step's goal in ``goal.json``'s terms, e.g. ``["in", obj, region]``.
    Raises :class:`~long_tamp.tasks.task_planning.language.GoalError`."""
    goal = goal_from_instruction(text, writer, scene.vocabulary(), scene.problem)
    atom = Literal.parse(goal[0]).atom
    return [atom.name, *atom.args]


@dataclass
class WrittenGoals:
    """The goals one model wrote: per case, one entry per step with its
    ``text`` and its ``goal`` (``None`` with an ``error`` when none passed
    the checks)."""

    model: str
    cases: dict[str, list[dict[str, Any]]] = field(default_factory=dict)

    @classmethod
    def load(cls, path: str | Path) -> WrittenGoals:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(data["model"], data["cases"])

    def save(self, path: str | Path, **extra: Any) -> None:
        data = {"model": self.model, **extra, "cases": self.cases}
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8")

    def write(
        self,
        case: str,
        steps: list[str],
        write: Callable[[str], list[str]],
    ) -> None:
        """Write the goal of every step of ``case`` with ``write(text)``."""
        entries: list[dict[str, Any]] = []
        for text in steps:
            try:
                entries.append({"text": text, "goal": write(text)})
            except GoalError as error:
                entries.append({"text": text, "goal": None, "error": str(error)})
        self.cases[case] = entries

    def info(self, info: Mapping[str, Any]) -> dict[str, Any]:
        """``load``'s info as the policy gets it: the written goals in place
        of the case's. A step without one has no goal, so its segment holds
        still."""
        case = info["case"]
        if case not in self.cases:
            raise KeyError(f"no goals written for {case}")
        entries = self.cases[case]
        if [entry["text"] for entry in entries] != list(info["steps"]):
            raise ValueError(f"the goals of {case} were written for other steps")
        goal: dict[str, list[list[str]]] = {}
        steps: dict[str, list[int]] = {}
        for index, entry in enumerate(entries):
            if entry["goal"]:
                goal.setdefault(entry["goal"][1], []).append(list(entry["goal"]))
                steps.setdefault(entry["goal"][1], []).append(index)
        return {**info, "goal": goal, "goal_steps": steps}

    def policy(self, policy: Callable[..., Any]) -> Callable[..., Any]:
        """``policy`` planning for the written goals. The runner still scores
        the case's own."""

        def written(env: Any, info: dict[str, Any], segment: int, limit: int) -> Any:
            return policy(env, self.info(info), segment, limit)

        return written

    def score(self, info: Mapping[str, Any]) -> list[dict[str, Any]]:
        """Per step of the case that has a goal in ``goal.json``: what was
        written, what was expected, and whether they agree."""
        rows = []
        for index, entry in enumerate(self.cases[info["case"]]):
            expected = segment_specs(dict(info), index)
            if expected:
                rows.append(
                    {
                        "step": index,
                        "text": entry["text"],
                        "goal": entry["goal"],
                        "expected": expected[0],
                        "ok": entry["goal"] == expected[0],
                    }
                )
        return rows


__all__ = ["PREDICATES", "StepScene", "WrittenGoals", "write_step_goal"]
