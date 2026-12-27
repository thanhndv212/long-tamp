"""The Python TaskPlan executor (issue #9): plan steps, then execute their motion
on a backend under the execution contract, with step-boundary control."""

import threading

import pytest

from long_tamp.execution import (
    ExecutionCommand,
    ExecutionControl,
    ExecutionPolicy,
    MockBackend,
)
from long_tamp.execution.executor import PlanExecutor
from long_tamp.tasks.task_planning import (
    CapabilityDescriptor,
    CapabilityRegistry,
    TaskPlan,
    TaskPlanningSession,
)


def _transaction(node_id, capability, **parameters):
    return {
        "type": "transaction",
        "id": node_id,
        "label": node_id,
        "restart_state": ["q_current"],
        "children": [
            {
                "type": "operation",
                "id": f"{node_id}.execute",
                "capability": capability,
                "parameters": parameters,
            }
        ],
    }


def _executor(world, backend=None, control=None, motions=1, fail_plan=False):
    """grasp/release capabilities that 'plan' by updating ``world`` and submit
    ``motions`` commands each to the executor."""
    holder = {}
    planned = []

    def grasp(p):
        if fail_plan:
            raise RuntimeError("no path")
        planned.append(("grasp", p["handle"]))
        world.add(f"holds({p['gripper']}, {p['handle']})")
        for i in range(motions):
            holder["executor"].submit(ExecutionCommand(f"grasp-{i}", duration=1.0))
        return {}

    def release(p):
        planned.append(("release", p["gripper"]))
        world.difference_update(
            {a for a in world if a.startswith(f"holds({p['gripper']},")}
        )
        holder["executor"].submit(ExecutionCommand("release", duration=1.0))
        return {}

    registry = CapabilityRegistry()
    registry.register(
        CapabilityDescriptor(
            "grasp",
            "1.0",
            {"gripper": str, "handle": str},
            preconditions=("not holds(?gripper, _)",),
            effects=("holds(?gripper, ?handle)",),
            restartable=True,
        ),
        grasp,
    )
    registry.register(
        CapabilityDescriptor(
            "release",
            "1.0",
            {"gripper": str},
            preconditions=("holds(?gripper, _)",),
            effects=("not holds(?gripper, _)",),
            restartable=True,
        ),
        release,
    )
    document = {
        "schema_version": "1.0",
        "mission_id": "exec-demo",
        "scene": {"id": "fake"},
        "provenance": {"kind": "human", "generator": "test"},
        "root": {
            "type": "sequence",
            "id": "root",
            "children": [
                _transaction("grasp-1", "grasp", gripper="left", handle="ball"),
                _transaction("release-1", "release", gripper="left"),
            ],
        },
    }
    plan = TaskPlan.from_dict(document, registry)
    session = TaskPlanningSession(plan, registry, world_state=lambda: set(world))
    executor = PlanExecutor(
        session,
        backend=backend,
        policy=ExecutionPolicy(poll_interval=0.001, busy_backoff=0.001),
        control=control,
    )
    holder["executor"] = executor
    return executor, planned


def test_without_a_backend_it_only_plans():
    executor, planned = _executor(set())
    run = executor.run()
    assert run.success
    assert planned == [("grasp", "ball"), ("release", "left")]
    assert run.executions == []  # submitted commands are dropped, not run


def test_each_step_executes_its_motion_on_the_backend():
    backend = MockBackend(rtf=1000.0)  # fast: 1 s of motion in 1 ms
    executor, _ = _executor(set(), backend=backend, motions=2)
    run = executor.run()
    assert run.success
    assert [e.step_id for e in run.executions] == ["grasp-1", "grasp-1", "release-1"]
    assert all(e.result.status == "success" for e in run.executions)


def test_a_failed_execution_fails_its_step_and_stops_the_plan():
    backend = MockBackend(rtf=1.0, fail_at=0.0, message="collision detected")
    executor, planned = _executor(set(), backend=backend)
    run = executor.run()
    assert not run.success
    assert run.failed_step == "grasp-1"
    assert "collision detected" in run.message
    assert planned == [("grasp", "ball")]  # release never planned


def test_a_failed_executions_facts_are_in_the_message_and_its_result():
    backend = MockBackend(
        fail_at=0.0, message="grasp missed", facts=("grasp_missed(left, ball)",)
    )
    executor, _ = _executor(set(), backend=backend)
    run = executor.run()
    assert not run.success
    assert "grasp missed [grasp_missed(left, ball)]" in run.message
    assert run.executions[-1].result.facts == ("grasp_missed(left, ball)",)


def test_a_skipped_step_executes_nothing():
    backend = MockBackend(rtf=1000.0)
    executor, planned = _executor({"holds(left, ball)"}, backend=backend)
    run = executor.run()
    assert run.success and run.skipped == ["grasp-1"]
    assert [e.step_id for e in run.executions] == ["release-1"]


def test_commands_from_a_failed_planning_attempt_are_discarded():
    backend = MockBackend(rtf=1000.0)
    executor, _ = _executor(set(), backend=backend, fail_plan=True)
    run = executor.run()
    assert not run.success and run.executions == []


def test_breakpoint_pauses_between_steps_and_resume_continues():
    control = ExecutionControl()
    control.add_breakpoint("release-1", "before")
    backend = MockBackend(rtf=1000.0)
    executor, planned = _executor(set(), backend=backend, control=control)
    result = {}
    thread = threading.Thread(target=lambda: result.setdefault("run", executor.run()))
    thread.start()
    for _ in range(200):
        if control.waiting_at == ("release-1", "before"):
            break
        thread.join(0.01)
    assert control.waiting_at == ("release-1", "before")
    assert planned == [("grasp", "ball")]  # paused before release was planned
    control.resume()
    thread.join(5.0)
    assert result["run"].success
    assert planned == [("grasp", "ball"), ("release", "left")]


def test_stop_at_a_boundary_ends_the_run():
    control = ExecutionControl()
    control.add_breakpoint("release-1", "before")
    executor, planned = _executor(
        set(), backend=MockBackend(rtf=1000.0), control=control
    )
    result = {}
    thread = threading.Thread(target=lambda: result.setdefault("run", executor.run()))
    thread.start()
    for _ in range(200):
        if control.waiting_at is not None:
            break
        thread.join(0.01)
    control.stop()
    thread.join(5.0)
    run = result["run"]
    assert not run.success and run.failed_step == "release-1"
    assert run.message == "stopped"
    assert planned == [("grasp", "ball")]


def _screw_plan(backend):
    """One step whose effect is a recorded fact, with one motion."""
    from long_tamp.tasks.task_planning import RecordedFacts

    holder = {}

    def screw(p):
        holder["executor"].submit(ExecutionCommand("screw", duration=1.0))
        return {}

    registry = CapabilityRegistry()
    registry.register(
        CapabilityDescriptor(
            "screw",
            "1.0",
            {"part": str},
            effects=("screwed(?part)",),
            restartable=True,
        ),
        screw,
    )
    document = {
        "schema_version": "1.0",
        "mission_id": "screw-demo",
        "scene": {"id": "fake"},
        "provenance": {"kind": "human", "generator": "test"},
        "root": {
            "type": "sequence",
            "id": "root",
            "children": [_transaction("screw-1", "screw", part="p1")],
        },
    }
    recorded = RecordedFacts(None, predicates={"screwed"})
    session = TaskPlanningSession(
        TaskPlan.from_dict(document, registry), registry, recorded=recorded
    )
    executor = PlanExecutor(
        session, backend=backend, policy=ExecutionPolicy(poll_interval=0.001)
    )
    holder["executor"] = executor
    return executor, recorded


def test_recorded_facts_wait_for_the_motion_to_execute():
    executor, recorded = _screw_plan(MockBackend(rtf=1000.0))
    assert executor.run().success
    assert {str(a) for a in recorded()} == {"screwed(p1)"}


def test_a_failed_execution_records_nothing():
    executor, recorded = _screw_plan(MockBackend(fail_at=0.0, message="stripped"))
    run = executor.run()
    assert not run.success
    assert recorded() == frozenset()  # planned, but the screw was never driven


# ------------------------------------------------------- drift, plan-ahead


class _DriftingBackend(MockBackend):
    """A mock whose robot is ``drift`` rad from every command's start, until
    a replanned command (payload "replanned") arrives."""

    def __init__(self, drift, **kw):
        super().__init__(**kw)
        self.drift = drift

    def start_error(self, command):
        return 0.0 if command.payload == "replanned" else self.drift

    def observed_config(self, like=None):
        return "observed-q"


def _drift_plan(backend, on_drift=None, plan_ahead=False):
    executor, planned = _executor(set(), backend=backend)
    executor.policy.max_start_drift = 0.05
    executor.on_drift = on_drift
    executor.plan_ahead = plan_ahead
    return executor, planned


def test_a_drifted_robot_replans_the_step_from_where_it_is():
    replans = []

    def on_drift(node, observe):
        replans.append((node["id"], observe()))
        return [ExecutionCommand(node["id"], duration=1.0, payload="replanned")]

    executor, _ = _drift_plan(_DriftingBackend(0.2, rtf=1000.0), on_drift)
    run = executor.run()
    assert run.success
    assert replans == [("grasp-1", "observed-q"), ("release-1", "observed-q")]
    assert [e.command.payload for e in run.executions] == ["replanned", "replanned"]
    assert run.timing["drift_replans"] == 2


def test_drift_without_a_replanner_fails_the_step():
    executor, _ = _drift_plan(_DriftingBackend(0.2, rtf=1000.0))
    run = executor.run()
    assert not run.success
    assert run.failed_step == "grasp-1"
    assert "drift" in run.message


def test_small_drift_runs_the_cached_plan():
    executor, _ = _drift_plan(_DriftingBackend(0.01, rtf=1000.0))
    run = executor.run()
    assert run.success
    assert run.timing["drift_replans"] == 0


def test_plan_ahead_plans_the_next_step_while_the_motion_runs():
    events = []

    class Backend(MockBackend):
        def start(self, command):
            events.append(("start", command.step_id))
            return super().start(command)

    backend = Backend(rtf=20.0)  # 1 s of motion takes 50 ms
    executor, planned = _executor(set(), backend=backend)
    executor.plan_ahead = True
    run = executor.run()
    assert run.success
    assert [e.step_id for e in run.executions] == ["grasp-1", "release-1"]
    assert planned == [("grasp", "ball"), ("release", "left")]
    # release was planned while grasp's 50 ms motion ran; the executor then
    # waited for that motion before starting release's.
    assert run.timing["waited_for_motion"] > 0.0
    assert set(run.timing) >= {"wall", "execution", "idle_between_motions"}


def test_plan_ahead_stops_on_a_failed_motion():
    backend = MockBackend(rtf=1.0, fail_at=0.0, message="stalled")
    executor, planned = _executor(set(), backend=backend)
    executor.plan_ahead = True
    run = executor.run()
    assert not run.success
    assert run.failed_step == "grasp-1"
    assert "stalled" in run.message


class _CrashingBackend(MockBackend):
    """Raises from ``poll`` instead of reporting a failure, as a
    ``RemoteBackend`` does when the served backend's ``poll`` raised."""

    def poll(self):
        raise RuntimeError("remote backend: poll: ValueError: bad state")


def test_a_motion_that_crashes_under_plan_ahead_records_nothing():
    # The worker thread dies of the exception: the step must not be committed
    # as if its motion had run (#219).
    backend = _CrashingBackend()
    executor, recorded = _screw_plan(backend)
    executor.plan_ahead = True
    run = executor.run()
    assert not run.success
    assert run.failed_step == "screw-1"
    assert "backend error" in run.message and "bad state" in run.message
    assert recorded() == frozenset()
    assert backend.cancelled  # whatever it was doing, it is told to stop


def test_a_step_planned_ahead_sees_its_predecessors_pending_effects():
    from long_tamp.tasks.task_planning import RecordedFacts

    holder, order = {}, []

    def screw(p):
        order.append(("screw", p["part"]))
        holder["executor"].submit(ExecutionCommand("screw", duration=1.0))
        return {}

    def release(p):
        order.append(("release", p["part"]))
        holder["executor"].submit(ExecutionCommand("release", duration=1.0))
        return {}

    registry = CapabilityRegistry()
    registry.register(
        CapabilityDescriptor(
            "screw", "1.0", {"part": str}, effects=("screwed(?part)",), restartable=True
        ),
        screw,
    )
    registry.register(
        CapabilityDescriptor(
            "release",
            "1.0",
            {"part": str},
            preconditions=("screwed(?part)",),
            effects=("released(?part)",),
            restartable=True,
        ),
        release,
    )
    document = {
        "schema_version": "1.0",
        "mission_id": "ahead",
        "scene": {"id": "fake"},
        "provenance": {"kind": "human", "generator": "test"},
        "root": {
            "type": "sequence",
            "id": "root",
            "children": [
                _transaction("screw-1", "screw", part="p1"),
                _transaction("release-1", "release", part="p1"),
            ],
        },
    }
    recorded = RecordedFacts(None, predicates={"screwed", "released"})
    session = TaskPlanningSession(
        TaskPlan.from_dict(document, registry),
        registry,
        world_state=recorded,
        recorded=recorded,
    )
    executor = PlanExecutor(
        session,
        backend=MockBackend(rtf=20.0),
        policy=ExecutionPolicy(poll_interval=0.001),
        plan_ahead=True,
    )
    holder["executor"] = executor
    run = executor.run()
    assert run.success, run.message
    assert order == [("screw", "p1"), ("release", "p1")]
    assert {str(a) for a in recorded()} == {"screwed(p1)", "released(p1)"}


def test_a_backend_can_run_in_its_own_process():
    from long_tamp.execution import ProcessBackend

    backend = ProcessBackend(MockBackend, rtf=1000.0)
    try:
        executor, _ = _executor(set(), backend=backend, motions=2)
        executor.plan_ahead = True
        run = executor.run()
        assert run.success
        assert len(run.executions) == 3
        assert not hasattr(backend, "start_error")  # MockBackend has none
    finally:
        backend.close()


# -- objects that moved (#139) -------------------------------------------------


class _Moved:
    distance, angle = 0.03, 0.0

    def __str__(self):
        return "30 mm"


def _world_drift(executor, answers, replan=None):
    """``answers``: what each check finds, then nothing."""
    answers, events = list(answers), []
    executor.moved_objects = lambda nodes: answers.pop(0) if answers else {}
    executor.on_world_drift = replan
    executor.on_event = events.append
    return executor.run(), [e for e in events if e["role"] == "world_drift"]


def test_moved_objects_are_replanned_until_nothing_moves():
    backend = MockBackend(rtf=1000.0)
    executor, _ = _executor(set(), backend=backend)
    nodes_seen = []

    def replan(nodes, moved):
        nodes_seen.append([n["id"] for n in nodes])
        return [ExecutionCommand(f"replanned-{len(nodes_seen)}", duration=1.0)]

    run, events = _world_drift(executor, [{"ball": _Moved()}] * 2, replan)
    assert run.success, run.message
    assert nodes_seen == [["grasp-1"]] * 2
    assert [e.command.step_id for e in run.executions] == ["replanned-2", "release"]
    assert run.timing["world_drift_replans"] == 2
    assert events[0]["metrics"] == {
        "objects": 1,
        "object_drift": 0.03,
        "object_turn": 0.0,
    }


def test_moved_objects_without_a_replan_fail_the_step():
    executor, _ = _executor(set(), backend=MockBackend(rtf=1000.0))
    run, events = _world_drift(executor, [{"ball": _Moved()}])
    assert not run.success and run.executions == []
    assert "world_drift" in run.message and "ball by 30 mm" in run.message
    assert len(events) == 1


def test_a_failing_check_or_replan_fails_the_step():
    def broken(*_):
        raise RuntimeError("camera unplugged")

    executor, _ = _executor(set(), backend=MockBackend(rtf=1000.0))
    run, _ = _world_drift(executor, [{"ball": _Moved()}], broken)
    assert not run.success and "replanning failed: camera unplugged" in run.message

    executor, _ = _executor(set(), backend=MockBackend(rtf=1000.0))
    executor.moved_objects = broken
    run = executor.run()
    assert not run.success and "can't check: camera unplugged" in run.message


@pytest.mark.parametrize("plan_ahead", [False, True])
def test_a_check_before_commit_can_still_fail_the_step(plan_ahead):
    executor, _ = _executor(set(), backend=MockBackend(rtf=1000.0))
    executor.plan_ahead = plan_ahead
    checked = []

    def check(nodes):
        checked.extend(n["id"] for n in nodes)
        return "ball fell" if checked[-1] == "release-1" else None

    executor.before_commit = check
    run = executor.run()
    assert not run.success and "ball fell" in run.message
    assert run.failed_step == "release-1"
    assert checked == ["grasp-1", "release-1"]
    assert len(run.executions) == 2  # its motion did run


def test_a_broken_check_before_commit_fails_the_step():
    def broken(nodes):
        raise RuntimeError("camera unplugged")

    executor, _ = _executor(set(), backend=MockBackend(rtf=1000.0))
    executor.before_commit = broken
    run = executor.run()
    assert not run.success and "can't check: camera unplugged" in run.message
