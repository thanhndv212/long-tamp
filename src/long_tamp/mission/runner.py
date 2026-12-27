"""The generic mission runner (ADR-0012, #132).

The planner -> refiner -> executor -> repair -> supervisor loop, for any
:class:`~long_tamp.mission.MissionDomain`. It was written once, against the
screw assembly (``script/screw_assembly/task_screw_assembly.py``); this is
the same loop with every screw fact moved behind the domain:

- :meth:`MissionRunner.run_mission` runs one TaskPlan: each step is refined
  (a grasp sequence on the ``refiner``, or the domain's ``plan_move``) and
  its motion executed on the backend, with drift replanning and missed-grasp
  recovery;
- :meth:`MissionRunner.run_with_repair` plans a goal, runs it, and replans
  around failures (``plan_execute_repair``);
- :meth:`MissionRunner.run_supervised` puts repair loops under the execution
  supervisor;
- :meth:`MissionRunner.plan_from_goal` and
  :meth:`MissionRunner.understand_instruction` plan from a goal or an
  operator's instruction.

The run folder (``MissionCheckpoint``: ``mission.json``, ``checkpoint.json``,
the per-phase dumps, ``trajectory.json``), the event stream and the result
dicts are those of the screw runner. Nothing here imports HPP: the scene's
planner and the refiner are duck-typed, so a test domain runs on a fake
planner and the ``MockBackend``.
"""

from __future__ import annotations

import json
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from functools import partial
from pathlib import Path
from types import SimpleNamespace
from typing import Any

from long_tamp.execution import ExecutionCommand, ExecutionPolicy, PlanExecutor
from long_tamp.tasks.mission_checkpoint import MissionCheckpoint
from long_tamp.tasks.refiner import RefinementStep
from long_tamp.tasks.task_planning import (
    CapabilityRegistry,
    RecordedFacts,
    TaskPlan,
    TaskPlanningSession,
    parallelize,
)
from long_tamp.tasks.task_planning.events import plan_event
from long_tamp.tasks.task_planning.object_poses import Displacement, displaced
from long_tamp.tasks.task_planning.predicates import holds, parse_atom, parse_state
from long_tamp.tasks.task_planning.reconcile import seen_away
from long_tamp.tasks.task_planning.repair import retry_world_drift
from long_tamp.tasks.task_planning.vision import (
    VisionRoles,
    ground_in_scene,
    outcome_facts,
    possible_causes,
)

from .domain import MissionDomain, MissionScene, Move

#: How often one step is replanned because objects moved before it gives up:
#: someone is still working there.
MAX_WORLD_REPLANS = 3

#: How far from its believed pose [m, rad] the object a hand missed is taken
#: where it is seen. Tighter than a drift tolerance: a small error may be why
#: it was missed. Within it, the pose the plan's constraints gave it is kept.
MISSED_BY = (0.005, 0.05)

#: Seconds of path time between two samples of ``trajectory.json``.
TRAJECTORY_DT = 0.05


@dataclass
class MissionRun:
    """One ``run_mission`` call's running state. ``session`` and ``refine``
    take one too, so a caller can refine steps outside a plan (a scenario's
    setup) or bind a plan it runs itself (a BT host)."""

    q: list[float]
    trajectory: list[dict[str, Any]] | None = None
    checkpoint: MissionCheckpoint | None = None
    live_viewer: Any = None
    backend_displays: bool = False
    inject: list[dict[str, Any]] = field(default_factory=list)
    concurrent: bool = False
    records: list[dict[str, Any]] = field(default_factory=list)
    #: label -> the grasps held when the step started (to replan it from).
    step_start: dict[str, dict[str, str]] = field(default_factory=dict)
    #: label -> the configuration the step was planned from: where its plan
    #: assumes the objects are.
    step_q: dict[str, list[float]] = field(default_factory=dict)
    #: label -> where the step's plan ends: the configuration and the grasps.
    step_end: dict[str, tuple[list[float], dict[str, str]]] = field(
        default_factory=dict
    )
    #: label -> every object the step held at some point.
    step_held: dict[str, set[str]] = field(default_factory=dict)
    #: label -> how often it was replanned because objects moved.
    world_replans: dict[str, int] = field(default_factory=dict)
    #: label -> (capability, binding), for failures execution reports later.
    steps: dict[str, tuple[str, dict[str, Any]]] = field(default_factory=dict)
    #: What was seen against the belief, in the shape failures have: held
    #: objects away from their gripper (``seen_away``), and free ones not where
    #: they belong after the last step (``world_drift``). The run doesn't act
    #: on them.
    disagreements: list[dict[str, Any]] = field(default_factory=list)
    block_index: int = 0
    failure: dict[str, Any] | None = None
    last_phases: list[dict[str, Any]] = field(default_factory=list)
    executor: PlanExecutor | None = None
    #: The view before the motion being executed (the outcome verifier's).
    before: Any = None


class MissionRunner:
    """Runs missions of ``domain`` in ``scene`` (``domain.setup()``).

    ``recorded`` holds the facts only completed execution writes (default:
    empty, for the domain's ``recorded_predicates``); it persists across
    calls, as the world does. ``refiner`` refines grasp sequences (default:
    the scene's ``extras["refiner"]``, else a ``GraspSequenceRefiner`` on
    ``scene.planner``, built per step). ``vision`` chooses the roles that look
    at the scene (``task_planning.vision``; default: none).
    """

    def __init__(
        self,
        domain: MissionDomain,
        scene: MissionScene,
        recorded: RecordedFacts | None = None,
        refiner: Any = None,
        max_replans: int = 10,
        verbose: bool = True,
        vision: VisionRoles | None = None,
    ) -> None:
        self.vision = vision
        self.domain = domain
        self.scene = scene
        self.recorded = (
            recorded
            if recorded is not None
            else RecordedFacts(None, predicates=domain.recorded_predicates)
        )
        self.refiner = refiner
        self.max_replans = max_replans
        self.verbose = verbose
        #: ``observe_start``'s options, for the replans too.
        self._observe_options: dict[str, Any] = {}
        #: object -> (the pose it was given, the pose it was seen at): settling
        #: an object on its support is not a move.
        self._placed: dict[str, tuple[Any, Any]] = {}

    @property
    def planner(self) -> Any:
        return self.scene.planner

    # -- world and plans -----------------------------------------------------

    def world(self) -> Callable[[], Any]:
        """The world state (the domain's ``world_state``: by default the
        grasp tracker plus the recorded facts)."""
        return self.domain.world_state(self.scene, self.recorded)

    def world_atoms(self) -> list[str]:
        """The world state as sorted ground atoms."""
        return sorted(str(atom) for atom in parse_state(self.world()()))

    def observe_start(self, source: Any, **options: Any) -> Any:
        """Start the mission with the objects where ``source`` (an
        ``ObjectPoseSource``) sees them instead of where the scene file puts
        them (#138, ADR-0016). Call it before the mission runs.

        Returns the :class:`~long_tamp.planning.observed.ObservedScene`;
        ``options`` go to ``place_observed``. An observation that can't be
        planned from raises ``ObservationRejected`` and changes nothing; so
        does a source that sees none of the objects (``ValueError``).
        """
        from long_tamp.planning.observed import ObservationRejected, observe_task

        # One snapshot: what is accepted is what the objects are compared with.
        seen = dict(source.object_poses())
        observed = observe_task(
            self.scene.task,
            SimpleNamespace(object_poses=lambda: seen),
            q=self.scene.q_init,
            grasps=self.planner.grasp_tracker.current_grasps,
            **options,
        )
        print(f"\n=== observed start ===\n{observed.report()}", flush=True)
        if not observed.ok:
            raise ObservationRejected(observed)
        if observed.unseen and not observed.settled:
            raise ValueError(
                "the pose source sees none of the scene's objects "
                f"({', '.join(observed.unseen)}): has it started?"
            )
        self._observe_options = dict(options)
        self._put_objects(observed.q, {name: seen[name] for name in observed.settled})
        return observed

    def _put_objects(self, q: Sequence[float], seen: dict[str, Any]) -> None:
        """The objects of ``seen`` (name -> observed pose) are where ``q`` has
        them now. Every phase puts the objects nobody holds back at the
        scene's initial configuration, so each copy of it has to change."""
        from long_tamp.planning.observed import object_poses_in, object_rank

        model = self.scene.task.robot.model()

        def updated(old: Sequence[float]) -> list[float]:
            new = [float(v) for v in old]
            for name in seen:
                r = object_rank(model, name)
                new[r : r + 7] = [float(v) for v in q[r : r + 7]]
            return new

        self.scene.q_init = updated(self.scene.q_init)
        self.scene.task.q_init = updated(self.scene.task.q_init)
        configs = getattr(getattr(self.scene.task, "config_gen", None), "configs", None)
        if configs and "q_init" in configs:
            configs["q_init"] = updated(configs["q_init"])
        for refiner in (self.refiner, self.scene.extras.get("refiner")):
            if refiner is not None and getattr(refiner, "q_scene_init", None):
                refiner.q_scene_init = updated(refiner.q_scene_init)
        frame = self._observe_options.get("frame", "world")
        placed = object_poses_in(model, q, seen, frame)
        self._placed.update({name: (placed[name], seen[name]) for name in seen})

    def plan_from_goal(
        self,
        state: list[str] | None = None,
        engine: str = "auto",
        blocked: list[tuple[str, dict[str, str]]] | None = None,
        goal: list[str] | None = None,
    ) -> dict[str, Any]:
        """Plan ``goal`` (default: the domain's) from ``state`` (default: the
        world) with a task planner, as a TaskPlan document."""
        from long_tamp.tasks.task_planning.skeleton import default_planner, planner_name

        state = self.world_atoms() if state is None else state
        t0 = time.time()
        task_planner = default_planner(engine)
        name = planner_name(task_planner)
        steps = task_planner.solve(self.domain.pddl_problem(state, blocked or [], goal))
        print(
            f"task planner ({name}): {len(steps)} steps in {time.time() - t0:.2f}s",
            flush=True,
        )
        return self.domain.planned_document(steps, state, generator=name)

    def understand_instruction(
        self,
        instruction: str,
        state: list[str] | None = None,
        model: str | None = None,
        on_call: Callable[..., Any] | None = None,
        client: Any = None,
    ) -> tuple[list[str], list[tuple[str, dict[str, str]]]]:
        """The goal and the constraints in an operator's ``instruction``
        (#22, #87), through three model roles on one client (``model``:
        ``"<api>:<model>"``):

        1. the grounder finds the objects the instruction refers to, in the
           camera's view too if ``vision`` has a ``ground`` role;
        2. the goal writer writes the goal, checked against the domain's
           vocabulary and reachable by the task planner from ``state``;
        3. the plan reviewer turns what the instruction rules out into
           blocked bindings, kept only if the planner still reaches the goal.

        No role writes steps. ``on_call`` receives each model call's record.
        """
        from long_tamp.ai import make_client
        from long_tamp.tasks.task_planning.language import (
            ModelGoalWriter,
            goal_from_instruction,
            ground_instruction,
            with_grounding,
        )
        from long_tamp.tasks.task_planning.review import (
            ReviewRequest,
            review_constraints,
        )
        from long_tamp.tasks.task_planning.skeleton import default_planner

        state = self.world_atoms() if state is None else state
        task_planner = default_planner("auto")

        def solve(goal, blocked=None):
            return task_planner.solve(
                self.domain.pddl_problem(state, blocked or [], goal)
            )

        def why_not(goal, blocked=None) -> str | None:
            return _verdict(lambda: solve(goal, blocked))

        client = client or make_client(model, on_call=on_call)
        vocabulary = self.domain.goal_vocabulary(state)
        t0 = time.time()
        if self._sees("ground"):
            assert self.vision is not None
            view = self.vision.look()
            grounding = ground_in_scene(
                instruction,
                vocabulary,
                [view] if view is not None else [],
                self.vision.client("ground"),
                text_client=client,
            )
        else:
            grounding = ground_instruction(instruction, vocabulary, client)
        vocabulary = with_grounding(vocabulary, grounding.value)
        goal = goal_from_instruction(
            instruction, ModelGoalWriter(client), vocabulary, lambda g: why_not(g)
        )
        plan = tuple(
            f"{cap}({', '.join(f'{k}={v}' for k, v in params.items() if k != 'block')})"
            for cap, params in solve(goal)
        )
        review = review_constraints(
            ReviewRequest(instruction, vocabulary, self.domain.descriptors(), plan),
            client,
            replannable=lambda blocked: why_not(goal, blocked),
        )
        print(
            f"instruction {instruction!r} ({client.spec}, {time.time() - t0:.1f}s):\n"
            f"  refers to: {', '.join(grounding.value.objects) or '-'}"
            + (f" (fallback: {grounding.fallback})" if grounding.fallback else "")
            + "\n  goal:\n    "
            + "\n    ".join(goal)
            + "\n  constraints: "
            + (
                "; ".join(f"no {c}{b}" for c, b in review.value)
                if review.value
                else "none"
                + (f" (fallback: {review.fallback})" if review.fallback else "")
            ),
            flush=True,
        )
        for name, outcome in (("grounder", grounding), ("plan reviewer", review)):
            if outcome.fallback and outcome.attempts:
                print(f"  {name} attempts rejected:", flush=True)
                for attempt in outcome.attempts:
                    print(f"    {attempt}", flush=True)
        return goal, list(review.value)

    # -- one plan ------------------------------------------------------------

    def run_mission(
        self,
        q_start: Sequence[float] | None = None,
        document: dict[str, Any] | None = None,
        backend: Any = None,
        trajectory: list[dict[str, Any]] | None = None,
        checkpoint: MissionCheckpoint | None = None,
        live_viewer: Any = None,
        on_event: Callable[[dict[str, Any]], None] | None = None,
        inject: list[dict[str, Any]] | None = None,
        plan_ahead: bool = False,
        max_drift: float | None = None,
        max_object_drift: float | None = None,
        max_object_turn: float = 0.2,
        object_source: Any = None,
        concurrent: bool = False,
        control: Any = None,
    ) -> dict[str, Any]:
        """Run the TaskPlan ``document`` (default: the domain's hand-written
        ``plan_document()``) from ``q_start`` (default: the scene's start).

        Each step refines its transaction, then its motion executes on
        ``backend`` (None: planning only). A step whose effect already holds
        in the world is skipped, which is how a resume continues a run. With
        ``trajectory`` (a list), each completed step's motion is sampled into
        it (and written to ``checkpoint``'s ``trajectory.json``); with
        ``checkpoint``, every step is logged to the run folder. ``on_event``
        receives the event stream; ``inject`` holds ``--inject-failure``
        specs (``parse_injection``); ``control`` (an ``ExecutionControl``)
        pauses, resumes or stops the run between steps.

        With ``max_object_drift`` [m], the objects nobody holds are compared
        before each step's motion with where its plan assumes them (ADR-0017).
        One further than that, or turned by more than ``max_object_turn``
        [rad], makes the step plan again from where ``object_source`` (an
        ``ObjectPoseSource``; default: ``backend``) sees it. The objects a
        step let go of are compared once its motion ran, too: one seen
        elsewhere fails the step with ``world_drift(object)`` before its
        effects are recorded. After the last step every free object is
        compared again, and one that moved is reported. A held object is
        believed to be in its gripper: one seen further away than that is only
        reported, in the result's ``disagreements`` (ADR-0018).

        A grasp that missed is retried with the objects where
        ``object_source`` sees them; without one, where ``backend``'s
        ``observed_config`` has them.
        """
        source = object_source if object_source is not None else backend
        away = None
        if max_object_drift is not None and backend is not None:
            # hasattr: a backend in its own process forwards its methods
            if not hasattr(source, "object_poses"):
                raise ValueError(
                    "max_object_drift needs an ObjectPoseSource: pass "
                    "object_source, or a backend with object_poses()"
                )
            away = partial(
                self._away,
                source=source,
                distance=max_object_drift,
                angle=max_object_turn,
            )
        verifies = backend is not None and self._sees("verify")
        if verifies and plan_ahead:
            raise ValueError(
                "the verify role can't run with plan_ahead: the next step is "
                "planned before this one is checked"
            )
        run = MissionRun(
            q=[
                float(v)
                for v in (q_start if q_start is not None else self.scene.q_init)
            ],
            trajectory=trajectory,
            checkpoint=checkpoint,
            live_viewer=live_viewer,
            backend_displays=getattr(backend, "display", None) is not None,
            inject=inject if inject is not None else [],
            concurrent=concurrent,
        )
        session = self.session(run, document)
        config_gen = getattr(self.planner, "config_gen", None)
        executor = PlanExecutor(
            session,
            backend=backend,
            policy=ExecutionPolicy(max_start_drift=max_drift),
            control=control,
            on_skip=lambda label, why: print(f"\n=== {label} === skipped ({why})"),
            on_event=on_event,
            on_drift=lambda node, observe: self._on_drift(run, node, observe),
            moved_objects=(
                partial(self._moved_objects, run, away) if away is not None else None
            ),
            before_commit=(
                partial(self._check_released, run, away) if away is not None else None
            ),
            on_world_drift=lambda nodes, moved: self._on_world_drift(run, nodes, moved),
            plan_ahead=plan_ahead,
            concurrent=concurrent,
            # merged motion of two lanes: checked for collisions as a whole
            validate_config=(
                (lambda q: config_gen.is_config_valid(list(q))[0])
                if config_gen is not None
                else None
            ),
            before_motion=(lambda _: self._look_before(run)) if verifies else None,
            after_motion=(
                (lambda nodes: self._verify(run, nodes)) if verifies else None
            ),
        )
        run.executor = executor
        if on_event is not None:
            on_event(plan_event(session.plan))  # the viewer draws this plan
        t_mission = time.time()
        result = executor.run()
        if result.success and result.executions and away is not None:
            self._check_end(run, away)
        if not result.success:
            print(f"\n=== {result.failed_step} stopped the mission: {result.message}")
        failure = None
        if not result.success:
            failure = (
                run.failure
                or execution_failure(result, run.steps)
                or stopped_failure(result, session)
            )
        if failure and self._sees("diagnose") and not self.domain.retry(failure):
            self._diagnose(failure, executed=run.failure is None)
        # After a world drift the step hadn't moved: nothing to recover.
        if (
            failure
            and backend is not None
            and self.domain.retry(failure)
            and not retry_world_drift(failure)
        ):
            self.recover_missed_grasp(run, backend, failure, object_source, away)
        return {
            "success": result.success,
            "seconds": round(time.time() - t_mission, 2),
            "blocks": run.records,
            "skipped": result.skipped,
            "executed": len(result.executions),
            "execution": execution_summary(result.executions, self.domain),
            "timing": result.timing or None,
            "final_config": run.q,
            "failure": failure,
            "disagreements": run.disagreements,
        }

    def session(
        self, run: MissionRun, document: dict[str, Any] | None = None
    ) -> TaskPlanningSession:
        """``document`` bound to this scene: guards evaluated on the world,
        every other capability refined and executed by ``_run_step``."""
        domain = self.domain
        world = self.world()

        def runner(capability: str):
            def run_it(parameters: dict[str, Any]) -> dict[str, Any]:
                return self._run_step(run, capability, parameters)

            return run_it

        def check(descriptor):
            """A guard condition: true when its literals hold in the world."""

            def evaluate(parameters: dict[str, Any]) -> bool:
                state = parse_state(world())
                return all(
                    holds(literal.ground(parameters), state)
                    for literal in descriptor.precondition_literals
                )

            return evaluate

        registry = CapabilityRegistry()
        guards = domain.guards()
        for name, descriptor in domain.descriptors().items():
            registry.register(
                descriptor, check(descriptor) if name in guards else runner(name)
            )
        document = document or domain.plan_document()
        if document is None:
            raise ValueError(
                f"{domain.name}: no hand-written plan; plan one from a goal "
                "(plan_from_goal) and pass it as the document"
            )
        if run.concurrent:
            # Independent steps (another arm's) in parallel lanes (#21).
            document = parallelize(document, registry)
        plan = TaskPlan.from_dict(document, registry)
        return TaskPlanningSession(
            plan, registry, world_state=world, recorded=self.recorded
        )

    def _run_step(
        self, run: MissionRun, capability: str, parameters: dict[str, Any]
    ) -> dict[str, Any]:
        """Refine one transaction and submit its motion; a failure raises,
        leaving ``run.q`` and the grasps as they were (the transaction
        contract)."""
        step = self.domain.step_for(capability, parameters)
        label = step.label
        tracker = self.planner.grasp_tracker
        run.step_start[label] = {g: h for g, h in tracker.current_grasps.items() if h}
        run.step_q[label] = list(run.q)
        index = run.block_index
        run.block_index = index + 1
        binding = {k: v for k, v in parameters.items() if k != "block"}
        run.steps[label] = (capability, binding)
        if _injected(run.inject, capability, binding):
            # --inject-failure: fail as if its first phase couldn't be
            # reached, without planning (the M3 exit test).
            facts = [f"refinement_failed({label.replace(' ', '_')})"]
            reached = ""
            if isinstance(step, RefinementStep) and step.sequence:
                gripper, handle = step.sequence[0]
                facts.append(f"cannot_reach({gripper}, {handle})")
                reached = f": cannot_reach({gripper}, {handle})"
            run.failure = {
                "step": label,
                "capability": capability,
                "parameters": binding,
                "facts": facts,
            }
            print(f"\n=== {label} === INJECTED FAILURE{reached}")
            raise RuntimeError(f"{label}: injected failure")
        r = self.refine(run, index, step)
        if not r["success"]:
            # Undo whatever the step's phases committed to the grasp tracker.
            reset = getattr(self.planner, "reset_grasp_tracker_to_call_start", None)
            if reset is not None and isinstance(step, RefinementStep):
                reset()
            run.failure = {
                "step": label,
                "capability": capability,
                "parameters": binding,
                "facts": list(r.get("facts", [])),
            }
            raise RuntimeError(f"{label}: {r['message']}")
        # Read the tracker again: a resume replaces the planner's.
        tracker = self.planner.grasp_tracker
        grasps = {g: h for g, h in tracker.current_grasps.items() if h}
        run.step_end[label] = (list(run.q), grasps)
        touched = [p.get("handle") for p in run.last_phases]
        run.step_held[label] = {
            handle.split("/")[0]
            for handle in (*run.step_start[label].values(), *touched, *grasps.values())
            if handle
        }
        if run.executor is not None:
            for command in self.step_commands(label, run.last_phases):
                run.executor.submit(command)
        return {"replans": r["replans"], "resumes": r["resumes"]}

    def refine(
        self, run: MissionRun, index: int, step: RefinementStep | Move
    ) -> dict[str, Any]:
        """Plan one step from ``run.q``, then log and record it (``run.q``
        advances only on success)."""
        label = step.label
        checkpoint = run.checkpoint
        if checkpoint is not None:
            checkpoint.phase_dump_dir(index, label)
        t0 = time.time()
        print(f"\n=== {label} ===", flush=True)
        is_move = isinstance(step, Move)
        if isinstance(step, Move):
            r = self.domain.plan_move(self.scene, step, run.q, verbose=self.verbose)
            phases = r.get("phase_results", [])
        else:
            refined = self._refiner().refine(step, run.q)
            r = refined.as_dict()
            phases = refined.phases
        record = {
            "label": label,
            "success": r["success"],
            "replans": r["replans"],
            "resumes": r["resumes"],
            "seconds": round(time.time() - t0, 2),
            "message": r["message"],
        }
        run.records.append(record)
        if is_move:
            detail = f"{r['resumes']} retries) {r['message']}"
        else:
            detail = f"{r['resumes']} resumes, {r['replans']} replans)"
        print(
            f"--- {label}: {'ok' if r['success'] else 'FAILED'} "
            f"({record['seconds']}s, {detail}",
            flush=True,
        )
        if checkpoint is not None:
            checkpoint.record(
                index,
                label,
                r,
                record["seconds"],
                r["final_config"],
                self.planner.grasp_tracker.current_grasps,
            )
        if r["success"]:
            if run.trajectory is not None:
                run.trajectory += sample_phases(phases, label, self.get_path)
                # After every step, like the run log, so a killed run keeps
                # its motion and a resume can append to it.
                if checkpoint is not None:
                    write_trajectory(
                        checkpoint.dir / "trajectory.json",
                        run.trajectory,
                        self.domain.scene_info(),
                    )
            if run.live_viewer is not None:
                # With a playback backend the backend drives the viewer.
                run.live_viewer.completed(phases, play=not run.backend_displays)
            run.q = list(r["final_config"])
            run.last_phases = phases
        return r

    def _refiner(self) -> Any:
        if self.refiner is not None:
            return self.refiner
        if self.scene.extras.get("refiner") is not None:
            return self.scene.extras["refiner"]
        from long_tamp.tasks.refiner import GraspSequenceRefiner

        return GraspSequenceRefiner(
            self.planner,
            q_scene_init=self.scene.q_init,
            max_replans=self.max_replans,
            verbose=self.verbose,
        )

    def get_path(self, path: Any) -> Any:
        """A phase's path: an HPP path, or its index in the planner's store."""
        if isinstance(path, int):
            store = getattr(self.scene.task, "planner", None) or self.planner
            return store.get_path(path)
        return path

    def step_commands(
        self, label: str, phases: list[dict[str, Any]]
    ) -> list[ExecutionCommand]:
        """The motion a step produced, one command per completed path; the
        domain's ``execution_payload`` decides what each path is sent as (the
        path, or a skill command around it)."""
        commands = []
        for phase in phases:
            if not phase.get("complete", True) or phase.get("skipped"):
                continue
            paths = [p for p in phase.get("paths", []) if p is not None]
            edges = list(phase.get("edges", []))
            # A resumed phase planned only its last edges: align from the end.
            edges = (
                [None] * (len(paths) - len(edges)) + edges[-len(paths) :]
                if paths
                else []
            )
            for path, edge in zip(paths, edges):
                path = self.get_path(path)
                payload = self.domain.execution_payload(phase, edge, path)
                commands.append(
                    ExecutionCommand(
                        step_id=label, duration=path.length(), payload=payload
                    )
                )
        return commands

    # -- looking at the scene ------------------------------------------------

    def _sees(self, role: str) -> bool:
        return self.vision is not None and self.vision.client(role) is not None

    def _look_before(self, run: MissionRun) -> None:
        assert self.vision is not None
        run.before = self.vision.look()

    def _effects(self, capability: str, parameters: dict[str, Any]) -> list[str]:
        """The ground effects ``capability`` declares."""
        descriptor = self.domain.descriptors().get(capability)
        if descriptor is None:
            return []
        return [str(e.ground(parameters)) for e in descriptor.effect_literals]

    def _verify(self, run: MissionRun, nodes: list[dict[str, Any]]) -> str | None:
        """Ask the verifier about each step whose motion just ran; a step it
        saw fail becomes the run's failure."""
        assert self.vision is not None
        for node in nodes:
            capability, parameters, label = self._operation(node)
            verdict = self.vision.verify(
                label, self._effects(capability, parameters), run.before
            )
            if verdict.outcome == "failure":
                message = f"seen to fail: {verdict.reason}"
                run.failure = {
                    "step": label,
                    "capability": capability,
                    "parameters": {k: v for k, v in parameters.items() if k != "block"},
                    "facts": outcome_facts(verdict.missing),
                    "message": message,
                }
                return message
        return None

    def _diagnose(self, failure: dict[str, Any], executed: bool) -> None:
        """Add the cause the camera shows to ``failure``'s facts."""
        assert self.vision is not None
        if "capability" not in failure:
            return  # stopped by an operator, or a guard: nothing to see
        causes = possible_causes(
            failure,
            self._effects(failure["capability"], failure.get("parameters", {})),
            self.domain.objects(),
            executed,
        )
        cause = self.vision.diagnose(failure, causes)
        if cause is not None:
            failure["facts"] = [*failure.get("facts", []), cause]

    # -- recovery ------------------------------------------------------------

    def _on_drift(
        self, run: MissionRun, node: dict[str, Any], observe: Any
    ) -> list[ExecutionCommand]:
        """The robot drifted before this step's motion: plan the step again
        from where it is (the grasps it started with, the observed config)."""
        capability, parameters, label = self._operation(node)
        MissionCheckpoint.restore_grasps(
            self.planner.grasp_tracker, run.step_start[label]
        )
        observed = observe(run.q) if observe is not None else None
        if observed is None:
            raise RuntimeError("the backend can't report the observed configuration")
        run.q = self.domain.observed_start(self.scene, run.q, observed)
        print(f"\n=== {label} === the robot drifted: replanning from where it is")
        return self._replan(run, [(capability, parameters)])

    def _operation(self, node: dict[str, Any]) -> tuple[str, dict[str, Any], str]:
        """A plan node's (capability, parameters, step label)."""
        operation = node["children"][0] if node["type"] == "transaction" else node
        capability = operation["capability"]
        parameters = dict(operation.get("parameters", {}))
        return (
            capability,
            parameters,
            self.domain.step_for(capability, parameters).label,
        )

    def _replan(
        self, run: MissionRun, steps: list[tuple[str, dict[str, Any]]]
    ) -> list[ExecutionCommand]:
        """The motion of ``steps``, planned again from ``run.q``."""
        executor = run.executor
        assert executor is not None
        submitted = len(executor._pending)
        for capability, parameters in steps:
            self._run_step(run, capability, parameters)
        commands = executor._pending[submitted:]
        del executor._pending[submitted:]
        return commands

    def _away(
        self, q: Sequence[float], source: Any, distance: float, angle: float
    ) -> dict[str, Displacement]:
        """The objects ``source`` sees away from where ``q`` has them."""
        from long_tamp.planning.observed import object_poses_in

        options = self._observe_options
        expected = object_poses_in(
            self.scene.task.robot.model(),
            q,
            self.scene.task.task_config.OBJECTS,
            options.get("frame", "world"),
        )
        for name, (placed, seen) in self._placed.items():
            if name in expected and _same_pose(expected[name], placed):
                expected[name] = seen
        return displaced(
            expected,
            source.object_poses(),
            distance=distance,
            angle=angle,
            min_confidence=options.get("min_confidence", 0.5),
        )

    def _free_away(
        self,
        run: MissionRun,
        away: Mapping[str, Displacement],
        label: str,
        grasps: Mapping[str, str | None],
    ) -> dict[str, Displacement]:
        """The objects of ``away`` nobody holds. A held object goes where its
        gripper or fixture does: one seen elsewhere is a disagreement to
        report, not a move."""
        holders = {h.split("/")[0]: g for g, h in grasps.items() if h}
        for name, by in away.items():
            if name in holders:
                holder = holders[name]
                self._disagree(
                    run,
                    label,
                    str(seen_away(name, holder)),
                    f"{name} is held by {holder}, but seen {by} from there",
                )
        return {name: by for name, by in away.items() if name not in holders}

    def _moved_objects(
        self,
        run: MissionRun,
        away: Callable[[Sequence[float]], dict[str, Displacement]],
        nodes: list[dict[str, Any]],
    ) -> dict[str, Displacement]:
        """The free objects not where the plan of ``nodes`` assumes them."""
        label = self._operation(nodes[0])[2]
        return self._free_away(
            run, away(run.step_q[label]), label, run.step_start[label]
        )

    def _check_released(
        self,
        run: MissionRun,
        away: Callable[[Sequence[float]], dict[str, Displacement]],
        nodes: list[dict[str, Any]],
    ) -> str | None:
        """Why ``nodes``, whose motion ran, failed: an object they let go of
        is not where they put it. The run then stands where they ended, with
        that object where it was seen."""
        steps = [self._operation(node) for node in nodes]
        ran = [step for step in steps if step[2] in run.step_end]
        if not ran:
            return None
        # Planned in this order, each from where the one before it ends.
        q, grasps = run.step_end[ran[-1][2]]
        held = {h.split("/")[0] for h in grasps.values()}
        released = set().union(*(run.step_held[s[2]] for s in ran)) - held
        if not released:
            return None
        dropped = {n: d for n, d in away(q).items() if n in released}
        if not dropped:
            return None
        # The step that had it last, to blame and to retry.
        capability, parameters, label = next(
            s for s in reversed(ran) if run.step_held[s[2]] & set(dropped)
        )
        what = ", ".join(f"{name} by {d}" for name, d in dropped.items())
        message = f"not where it was released: {what}"
        print(f"\n=== {label} === {message}", flush=True)
        # With plan-ahead the next step is planned already: forget it.
        MissionCheckpoint.restore_grasps(self.planner.grasp_tracker, grasps)
        observed = self._place_seen(q, dropped)
        run.q = list(observed.q if observed.ok else q)
        run.failure = {
            "step": label,
            "capability": capability,
            "parameters": {k: v for k, v in parameters.items() if k != "block"},
            "facts": [*(f"world_drift({n})" for n in dropped), *observed.facts],
            "message": message,
        }
        return message

    def _check_end(
        self,
        run: MissionRun,
        away: Callable[[Sequence[float]], dict[str, Displacement]],
    ) -> None:
        """Report what is not where the finished mission leaves it. No step
        depends on it any more, so nothing is replanned."""
        label = list(run.steps)[-1]
        try:
            moved = self._free_away(
                run, away(run.q), label, self.planner.grasp_tracker.current_grasps
            )
        except Exception as error:  # noqa: BLE001 - perception boundary
            message = f"can't check the objects after the last step: {error}"
            self._disagree(run, label, None, message)
            return
        for name, by in moved.items():
            message = f"{name} is seen {by} from where the mission left it"
            self._disagree(run, label, f"world_drift({name})", message)

    def _place_seen(self, q: Sequence[float], moved: Mapping[str, Displacement]) -> Any:
        """``q`` with the ``moved`` objects where they were seen, by the rules
        of ``observe_start``. Accepted, the scene has them there from now on."""
        from long_tamp.planning.observed import place_observed

        seen = {name: d.pose for name, d in moved.items()}
        robot = self.scene.task.robot
        observed = place_observed(
            robot.model(),
            robot.geomModel(),
            q,
            SimpleNamespace(object_poses=lambda: seen),
            list(moved),
            **self._observe_options,
        )
        print(observed.report(), flush=True)
        if observed.ok:
            self._put_objects(observed.q, seen)
        return observed

    def _disagree(
        self, run: MissionRun, label: str, fact: str | None, message: str
    ) -> None:
        """Report, once per step, what was seen against the belief."""
        if any(d["step"] == label and fact in d["facts"] for d in run.disagreements):
            return
        print(f"\n=== {label} === {message}", flush=True)
        facts = [fact] if fact else []
        run.disagreements.append({"step": label, "facts": facts, "message": message})

    def _on_world_drift(
        self,
        run: MissionRun,
        nodes: list[dict[str, Any]],
        moved: Mapping[str, Displacement],
    ) -> list[ExecutionCommand]:
        """Objects moved before the motion of ``nodes``: plan those steps
        again with them where they were seen. A failure leaves the run where
        the first step started."""
        from long_tamp.planning.observed import ObservationRejected

        steps = [self._operation(node) for node in nodes]
        capability, parameters, label = steps[0]
        tracker = self.planner.grasp_tracker
        MissionCheckpoint.restore_grasps(tracker, run.step_start[label])
        run.q = list(run.step_q[label])
        what = ", ".join(f"{name} by {d}" for name, d in moved.items())
        print(f"\n=== {label} === moved: {what}: replanning", flush=True)

        def give_up(message: str, facts: Sequence[str] = ()) -> RuntimeError:
            run.failure = {
                "step": label,
                "capability": capability,
                "parameters": {k: v for k, v in parameters.items() if k != "block"},
                "facts": [*(f"world_drift({name})" for name in moved), *facts],
                "message": message,
            }
            return RuntimeError(message)

        run.world_replans[label] = run.world_replans.get(label, 0) + 1
        if run.world_replans[label] > MAX_WORLD_REPLANS:
            raise give_up(
                f"objects still moving after {MAX_WORLD_REPLANS} replans of the step"
            )
        observed = self._place_seen(run.q, moved)
        if not observed.ok:
            raise give_up(str(ObservationRejected(observed)), observed.facts)
        run.q = list(observed.q)
        # The step may no longer be the one to take: its object is elsewhere.
        state = parse_state(self.world()())
        descriptor = self.domain.descriptors()[capability]
        unmet = [
            str(literal.ground(parameters))
            for literal in descriptor.precondition_literals
            if not holds(literal.ground(parameters), state)
        ]
        if unmet:
            raise give_up(f"no longer ready: {', '.join(unmet)}")
        try:
            return self._replan(run, [(c, p) for c, p, _ in steps])
        except Exception:
            # A group may have planned some of its steps: none of them ran.
            # A resume replaces the planner's tracker, so don't reuse ours.
            MissionCheckpoint.restore_grasps(
                self.planner.grasp_tracker, run.step_start[label]
            )
            run.q = list(observed.q)
            raise

    def recover_missed_grasp(
        self,
        run: MissionRun,
        backend: Any,
        failure: dict[str, Any],
        source: Any = None,
        away: Callable[[Sequence[float]], dict[str, Displacement]] | None = None,
    ) -> None:
        """After ``grasp_missed`` (#128): open the hand that missed, undo the
        step's grasps and the missed one in the grasp tracker, and take the
        robot and the objects where the backend observes them, so the retry
        picks the object where it is.

        With an object ``source``, only the robot comes from the backend: the
        objects are where the source sees them (#263, ``_see_missed``)."""
        missed = [
            atom.args
            for atom in map(parse_atom, failure.get("facts", []))
            if atom.name == "grasp_missed"
        ]
        unopened = []  # hands the backend can't open: their fingers stay closed
        for gripper, _ in missed:
            if not hasattr(backend, "open_gripper"):
                unopened.append(gripper)
                continue
            try:
                backend.open_gripper(gripper)
            except (KeyError, RuntimeError) as e:
                # No hand bound (weld grasps): nothing to open. In its own
                # process the backend's KeyError comes back as a RuntimeError.
                if "no hand for" not in str(e):
                    raise
                unopened.append(gripper)
        tracker = self.planner.grasp_tracker
        held = dict(run.step_start.get(failure["step"]) or {})
        if not held:
            held = {g: h for g, h in tracker.current_grasps.items() if h}
        for gripper, obj in missed:
            if str(held.get(gripper, "")).startswith(f"{obj}/"):
                del held[gripper]
        MissionCheckpoint.restore_grasps(tracker, held)
        if source is not None:
            # Belief to fall back on: the step's start. ``run.q`` is where its
            # plan ends, with the missed object in the hand.
            run.q = list(run.step_q.get(failure["step"], run.q))
        observe = getattr(backend, "observed_config", None)
        # With the objects: the one the hand missed has moved. A source of
        # their poses goes first: a backend may know what no camera sees.
        observed = observe(run.q, source is None) if observe is not None else None
        if observed is not None:
            run.q = self.domain.observed_start(self.scene, run.q, observed)
        if unopened:
            run.q = self.domain.opened_config(self.scene, run.q, unopened)
        if source is not None:
            self._see_missed(run, failure, {obj for _, obj in missed}, source, away)
        print(
            f"\n=== {failure['step']} === {', '.join(failure['facts'])}: hand opened, "
            f"world {'observed' if observed is not None else 'NOT observed'}",
            flush=True,
        )

    def _see_missed(
        self,
        run: MissionRun,
        failure: dict[str, Any],
        missed: set[str],
        source: Any,
        away: Callable[[Sequence[float]], dict[str, Displacement]] | None,
    ) -> None:
        """Put the objects where ``source`` sees them for the retry of
        ``failure``: the ``missed`` ones, even if a fixture is believed to hold
        them (the hand may have knocked them out), and the free ones ``away``
        finds. What can't be seen or planned from keeps its believed pose, and
        ``run.disagreements`` says so; a refused pose also adds its facts to
        the failure."""
        label = failure["step"]
        distance, angle = MISSED_BY
        try:
            poses = dict(source.object_poses())
            seen = SimpleNamespace(object_poses=lambda: poses)
            moved = {
                name: by
                for name, by in self._away(run.q, seen, distance, angle).items()
                if name in missed
            }
            if away is not None:
                grasps = self.planner.grasp_tracker.current_grasps
                others = {n: d for n, d in away(run.q).items() if n not in missed}
                moved.update(self._free_away(run, others, label, grasps))
        except Exception as error:  # noqa: BLE001 - perception boundary
            message = f"can't see the objects after the miss: {error}"
            self._disagree(run, label, None, message)
            return
        least = self._observe_options.get("min_confidence", 0.5)
        for name in sorted(missed):
            if name not in poses or poses[name].confidence < least:
                message = f"{name} was missed and is not seen: retrying where it was"
                self._disagree(run, label, None, message)
        if not moved:
            return
        observed = self._place_seen(run.q, moved)
        if observed.ok:
            run.q = list(observed.q)
            return
        failure["facts"] = [*failure["facts"], *observed.facts]
        for rejection in observed.rejected:
            message = (
                f"after the miss, {rejection.object} {rejection.message}: "
                "retrying where it was"
            )
            for fact in rejection.facts:
                self._disagree(run, label, fact, message)

    # -- repair and supervision ----------------------------------------------

    def run_with_repair(
        self,
        q_start: Sequence[float] | None,
        rounds: int,
        mission: dict[str, Any],
        goal: list[str] | None = None,
        constraints: list[tuple[str, dict[str, str]]] | None = None,
        retries: int = 2,
    ) -> dict[str, Any]:
        """Plan, run, and replan around failures (#15).

        Every round plans the goal from the current world state with the
        bindings blocked so far, and runs it (``run_mission`` with the
        options in ``mission``) from where the last round stopped. A failure
        the domain retries (a missed grasp) is retried as it was, up to
        ``retries`` times per step (#128).
        """
        from long_tamp.tasks.task_planning.repair import plan_execute_repair

        state: dict[str, Any] = {
            "q": q_start,
            "result": None,
            "seconds": 0.0,
            "blocks": [],
            "skipped": [],
            "disagreements": [],
        }

        def plan(blocked):
            return self.plan_from_goal(
                self.world_atoms(),
                blocked=[*(constraints or []), *blocked],
                goal=goal,
            )

        def execute(document):
            result = self.run_mission(q_start=state["q"], document=document, **mission)
            state["q"] = result["final_config"]
            state["seconds"] += result["seconds"]
            state["blocks"] += result["blocks"]
            state["skipped"] += result["skipped"]
            state["disagreements"] += result.get("disagreements", [])
            state["result"] = result
            return result["failure"]

        def on_replan(failure, blocked):
            if not blocked:
                print(
                    f"\n=== retrying: {failure['step']} failed "
                    f"({', '.join(failure.get('facts', []))}); replanning it "
                    "from the observed world",
                    flush=True,
                )
                return
            print(
                f"\n=== replanning: {failure['step']} failed "
                f"({', '.join(failure.get('facts', [])[1:]) or 'no facts'}); "
                f"blocking {blocked}",
                flush=True,
            )

        outcome = plan_execute_repair(
            plan,
            execute,
            self.domain.repair_policy,
            max_rounds=rounds,
            on_replan=on_replan,
            retry=self.domain.retry,
            max_retries=retries,
        )
        # No first plan at all: nothing ran.
        result = dict(state["result"] or {"failure": None, "final_config": state["q"]})
        result.update(
            success=outcome.success,
            repair_message=outcome.message,
            seconds=round(state["seconds"], 2),
            blocks=state["blocks"],
            skipped=state["skipped"],
            disagreements=state["disagreements"],
            task_replans=len(outcome.rounds) - 1,
            retries=sum(r.retried for r in outcome.rounds),
            blocked=outcome.blocked,
            failures=outcome.failures,
        )
        if not outcome.success:
            print(f"\n=== repair gave up: {outcome.message}")
        return result

    def run_supervised(
        self,
        q_start: Sequence[float] | None,
        rounds: int,
        mission: dict[str, Any],
        instruction: str,
        goal: list[str],
        constraints: list[tuple[str, dict[str, str]]],
        client: Any,
        run_dir: Path,
        retries: int = 2,
    ) -> dict[str, Any]:
        """Repair loops under the execution supervisor (#88).

        Each repair loop (``run_with_repair``) handles what the refiner can
        explain. When one gives up, the supervisor decides: retry, relax the
        goal, abort, or escalate (``escalation.md`` / ``escalation.json`` in
        ``run_dir``).
        """
        from long_tamp.tasks.task_planning.skeleton import default_planner
        from long_tamp.tasks.task_planning.supervisor import (
            Limits,
            Situation,
            supervise,
        )

        where = {"q": q_start}
        #: What every repair loop ran, for the mission's summary.
        total: dict[str, Any] = {
            "seconds": 0.0,
            "blocks": [],
            "skipped": [],
            "disagreements": [],
            "loops": 0,
        }
        task_planner = default_planner("auto")

        def run_repair(current_goal):
            result = self.run_with_repair(
                where["q"], rounds, mission, current_goal, constraints, retries
            )
            where["q"] = result.get("final_config") or where["q"]
            total["seconds"] += result.get("seconds", 0.0)
            total["blocks"] += result.get("blocks", [])
            total["skipped"] += result.get("skipped", [])
            total["disagreements"] += result.get("disagreements", [])
            total["loops"] += 1
            return result

        def situation_of(result, current_goal):
            return Situation(
                instruction=instruction,
                original_goal=goal,
                goal=current_goal,
                failure=result.get("failure"),
                message=result.get("repair_message", ""),
                blocked=result.get("blocked", []),
                vocabulary=self.domain.goal_vocabulary(self.world_atoms()),
                failures=result.get("failures", []),
                disagreements=list(total["disagreements"]),
            )

        def reachable(candidate):
            return _verdict(
                lambda: task_planner.solve(
                    self.domain.pddl_problem(self.world_atoms(), constraints, candidate)
                )
            )

        outcome = supervise(
            run_repair,
            situation_of,
            instruction,
            goal,
            client,
            Limits(max_decisions=3, max_tokens=200_000),
            reachable,
            report_dir=run_dir,
        )
        for i, d in enumerate(outcome.decisions, 1):
            print(
                f"\n=== supervisor decision {i}: {d['action']}"
                + (f" (fallback: {d['fallback']})" if d["fallback"] else "")
                + f"\n    {d['reason']}"
                + (
                    f"\n    goal now: {d['goal']}"
                    if d["action"] == "relax_goal"
                    else ""
                ),
                flush=True,
            )
        if outcome.report is not None:
            print(f"\n=== escalation report: {outcome.report}", flush=True)
        result = dict(outcome.last)
        result.update(
            success=outcome.success,
            seconds=round(total["seconds"], 2),
            blocks=total["blocks"],
            skipped=total["skipped"],
            disagreements=total["disagreements"],
        )
        result["supervisor"] = {
            "original_goal": goal,
            "final_goal": outcome.goal,
            "decisions": outcome.decisions,
            "stopped": outcome.stopped,
            "repair_loops": total["loops"],
            "report": str(outcome.report) if outcome.report else None,
        }
        return result


# -- helpers -------------------------------------------------------------------


def _verdict(solve: Callable[[], Any]) -> str | None:
    """None if ``solve`` finds a plan, else the planner's first line."""
    try:
        solve()
    except Exception as error:  # noqa: BLE001 - the planner's verdict
        return str(error).splitlines()[0][:300] if str(error) else type(error).__name__
    return None


def parse_injection(text: str) -> dict[str, Any]:
    """``capability:key=value,key=value`` -> an ``--inject-failure`` spec."""
    capability, _, rest = text.partition(":")
    match = dict(item.split("=", 1) for item in rest.split(",") if item)
    return {"capability": capability, "match": match, "fired": False}


def _injected(
    inject: list[dict[str, Any]], capability: str, binding: dict[str, Any]
) -> bool:
    """Whether an ``--inject-failure`` spec targets this step (each fires once)."""
    for spec in inject:
        if spec["fired"] or spec["capability"] != capability:
            continue
        if all(str(binding.get(k)) == v for k, v in spec["match"].items()):
            spec["fired"] = True
            return True
    return False


def sample_phases(
    phases: list[dict[str, Any]],
    label: str,
    get_path: Callable[[Any], Any] = lambda path: path,
    dt: float = TRAJECTORY_DT,
) -> list[dict[str, Any]]:
    """The completed phases' paths sampled every ``dt`` seconds of path time
    (paths are time-parameterized), for ``trajectory.json``. ``get_path``
    resolves a path stored by index."""
    segments = []
    for phase in phases:
        if not phase.get("complete", True) or phase.get("skipped"):
            continue
        configs: list[list[float]] = []
        for path in phase.get("paths", []):
            if path is None:
                continue
            path = get_path(path)
            length = path.length()
            t0 = path.timeRange().first if hasattr(path, "timeRange") else 0.0
            n = max(2, int(length / dt) + 1)
            for i in range(n):
                q, ok = path.eval(t0 + length * i / (n - 1))
                if ok:
                    configs.append([round(float(v), 5) for v in q])
        if configs:
            segments.append(
                {
                    "block": label,
                    "gripper": phase.get("gripper"),
                    "handle": phase.get("handle"),
                    "configs": configs,
                }
            )
    return segments


def write_trajectory(
    path: Path, segments: list[dict[str, Any]], header: dict[str, Any]
) -> None:
    """Write the replay input (atomically: it is rewritten after each step).
    ``header`` is the domain's ``scene_info()``."""
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps({**header, "dt": TRAJECTORY_DT, "segments": segments}))
    tmp.replace(path)


def stopped_failure(run: Any, session: TaskPlanningSession) -> dict[str, Any] | None:
    """Where a run ended that neither planning nor execution reported as a
    failure: a step aborted or stopped (#108). ``step`` is its label."""
    if run.failed_step is None:
        return None
    labels, stack = {}, [session.plan.document["root"]]
    while stack:
        node = stack.pop()
        labels[node["id"]] = node.get("label", node["id"])
        stack += node.get("children", []) + ([node["child"]] if "child" in node else [])
    return {
        "step": labels.get(run.failed_step, run.failed_step),
        "facts": [],
        "message": run.message,
    }


def execution_failure(
    run: Any, steps: dict[str, tuple[str, dict[str, Any]]] | None = None
) -> dict[str, Any] | None:
    """The failure facts of a step whose execution failed (a skill reporting
    a misalignment, a grasp ``grasp_missed``), in the shape planning failures
    have; ``steps`` (label -> capability, parameters) adds the binding."""
    failed = [e for e in run.executions if e.result.status.value != "success"]
    if not failed:
        return None
    last = failed[-1]
    failure = {
        "step": last.command.step_id,
        "facts": list(last.result.facts),
        "message": last.result.message,
    }
    if steps and last.command.step_id in steps:
        capability, parameters = steps[last.command.step_id]
        failure.update(capability=capability, parameters=dict(parameters))
    return failure


def metric_max(executions: Sequence[Any], key: str) -> float | None:
    """The largest ``key`` metric the backend reported, if any."""
    values = [e.result.metrics[key] for e in executions if key in e.result.metrics]
    return max(values) if values else None


def _same_pose(a: Any, b: Any) -> bool:
    """Equal but for the planner's rounding."""
    return not displaced({"o": a}, {"o": b}, distance=1e-5, angle=1e-3)


def fact_count(executions: Sequence[Any], prefix: str) -> int:
    """How many reported facts start with ``prefix`` (``"holds("``)."""
    return sum(1 for e in executions for f in e.result.facts if f.startswith(prefix))


def execution_summary(
    executions: Sequence[Any], domain: MissionDomain | None = None
) -> dict[str, Any] | None:
    """What the backend measured over the mission (tracking error, drift,
    grasps), from ``PlanRun.executions``, plus the domain's
    ``execution_metrics``."""
    if not executions:
        return None
    summary = {
        "commands": len(executions),
        "failed": sum(1 for e in executions if e.result.status.value != "success"),
        "sim_seconds": round(
            sum(e.result.metrics.get("sim_seconds", 0.0) for e in executions), 2
        ),
        "max_tracking_error": metric_max(executions, "tracking_error"),
        "max_drift": metric_max(executions, "drift"),
        "max_object_drift": metric_max(executions, "object_drift"),
        "max_start_drift": metric_max(executions, "start_drift"),
        # each close verified against the hand model (#127)
        "grasps_held": fact_count(executions, "holds("),
        "grasps_missed": fact_count(executions, "grasp_missed("),
    }
    if domain is not None:
        summary.update(domain.execution_metrics(executions))
    return summary


__all__ = [
    "TRAJECTORY_DT",
    "MissionRun",
    "MissionRunner",
    "execution_failure",
    "execution_summary",
    "fact_count",
    "metric_max",
    "parse_injection",
    "sample_phases",
    "stopped_failure",
    "write_trajectory",
]
