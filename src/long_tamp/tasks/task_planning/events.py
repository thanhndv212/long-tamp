"""Mission event stream: one JSON object per status transition (JSONL).

The Python executor (``run_plan(..., on_event=...)``, ``PlanExecutor``) and the
BehaviorTree.CPP host (``agimus_taskplan_bt --events <path>``) write the same
schema, so a mission can be traced, replayed or visualized the same way
whichever runs it. Schema: ``docs/usage/events.md``.

Every event names the TaskPlan IR node it belongs to (``ir_id``) and its
``role`` within that node. A transaction compiles to several BT elements (see
``compiler.py``), each with its own role; other IR nodes have one element, its
role being the node's type. The compiler stamps ``_ir_id`` and ``_ir_role`` on
every BT element it emits for an IR node, which is how the C++ host maps BT
nodes back to the plan.

Transitions follow BehaviorTree.CPP: composites go ``RUNNING`` then
``SUCCESS``/``FAILURE``; leaves go straight to their result; transitions back to
``IDLE`` are not events. ``previous`` is the status before the transition.
"""

from __future__ import annotations

import json
import time
from collections.abc import Callable
from pathlib import Path
from typing import IO, Any

SCHEMA = "long-tamp.events/1"

# Roles of the BT elements a transaction compiles to, and the element names.
TRANSACTION_ROLES = {
    "transaction": "{label} transaction",  # Fallback
    "complete": "{label} complete",  # TaskStepComplete
    "ready": "{label} ready",  # Sequence
    "precondition": "{label} precondition",  # TaskStepReady
    "attempts": "{label} retry",  # RetryUntilSuccessful
    "execute": "{label}",  # ExecuteTaskStep
}
#: Python executor only: one command executed on an execution backend.
MOTION_ROLE = "motion"
#: Python executor only: before a step's motion, the robot was too far from
#: where the plan starts (``FAILURE``, with ``start_drift``); it is replanned.
DRIFT_ROLE = "drift"
#: Python executor only: before a step's motion, an object was not where the
#: plan assumes it (``FAILURE``, with ``object_drift``); it is replanned.
WORLD_DRIFT_ROLE = "world_drift"
#: Opt-in (``plan_event``): the plan about to run, its IR document in the
#: event's ``plan`` field, so a viewer can draw it; emitted again when a new
#: plan replaces it (a replan, a chat edit).
PLAN_ROLE = "plan"
#: Python executor only: execution paused at a step boundary (``RUNNING``),
#: then resumed (``SUCCESS``) or stopped (``FAILURE``); ``metrics.when`` is
#: ``"before"`` or ``"after"`` the step.
PAUSE_ROLE = "pause"

STATUSES = ("RUNNING", "SUCCESS", "FAILURE", "SKIPPED")

EventSink = Callable[[dict[str, Any]], None]


def element_name(label: str, role: str) -> str:
    """The BT element name for ``role`` of a transaction labelled ``label``."""
    return TRANSACTION_ROLES[role].format(label=label)


def make_event(
    ir_id: str,
    role: str,
    name: str,
    status: str,
    previous: str = "IDLE",
    *,
    source: str = "python",
    t: float | None = None,
    message: str | None = None,
    metrics: dict[str, Any] | None = None,
    plan: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """An event dict in the stream's schema (optional fields left out)."""
    event: dict[str, Any] = {
        "schema": SCHEMA,
        "t": time.time() if t is None else t,
        "source": source,
        "ir_id": ir_id,
        "role": role,
        "name": name,
        "status": status,
        "previous": previous,
    }
    if message:
        event["message"] = message
    if metrics:
        event["metrics"] = metrics
    if plan is not None:
        event["plan"] = plan
    return event


def plan_event(
    plan: Any, message: str = "", *, source: str = "python"
) -> dict[str, Any]:
    """A ``plan`` event carrying ``plan`` (a ``TaskPlan`` or an IR document).

    Not part of ``run_plan``'s stream: emit it before running a plan when a
    viewer should draw the plan (``long_tamp.viewer``). Without one, a viewer
    infers the tree from the transitions.
    """
    document = plan.document if hasattr(plan, "document") else plan
    root = document["root"]
    metrics = {}
    if getattr(plan, "plan_fingerprint", None):
        metrics["fingerprint"] = plan.plan_fingerprint
    if getattr(plan, "effective_attempts", None):
        metrics["attempts"] = dict(plan.effective_attempts)
    return make_event(
        root["id"],
        PLAN_ROLE,
        str(document.get("mission_id", root["id"])),
        "SUCCESS",
        source=source,
        message=message,
        metrics=metrics or None,
        plan=document,
    )


class JsonlEventWriter:
    """An event sink writing one line per event, flushed immediately, so a
    killed mission keeps every event up to the kill."""

    def __init__(self, target: str | Path | IO[str]) -> None:
        if isinstance(target, (str, Path)):
            # A run killed mid-write leaves a line without its newline: start
            # on a fresh one, so only that line is lost (#219).
            torn = _ends_mid_line(Path(target))
            self._file: IO[str] = open(target, "a", encoding="utf-8")
            self._owned = True
            if torn:
                self._file.write("\n")
        else:
            self._file, self._owned = target, False

    def __call__(self, event: dict[str, Any]) -> None:
        self._file.write(json.dumps(event, sort_keys=True) + "\n")
        self._file.flush()

    def close(self) -> None:
        if self._owned:
            self._file.close()

    def __enter__(self) -> JsonlEventWriter:
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


def read_events(path: str | Path) -> list[dict[str, Any]]:
    """The events in a JSONL file. Blank lines are ignored, and so is a line
    that is not JSON: what a killed run leaves of its last event."""
    events = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            if not line.strip():
                continue
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return events


def _ends_mid_line(path: Path) -> bool:
    try:
        with open(path, "rb") as f:
            f.seek(-1, 2)
            return f.read(1) != b"\n"
    except OSError:  # missing or empty
        return False


__all__ = [
    "MOTION_ROLE",
    "PAUSE_ROLE",
    "PLAN_ROLE",
    "SCHEMA",
    "STATUSES",
    "TRANSACTION_ROLES",
    "EventSink",
    "JsonlEventWriter",
    "element_name",
    "make_event",
    "plan_event",
    "read_events",
]
