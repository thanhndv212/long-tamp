# Roadmap

Where `long_tamp` is going after 0.1.0, and how progress is tracked. The design
behind it is in the ADRs ([adr/](../adr/README.md)); the process is in
[development/workflow.md](../development/workflow.md).

**Tracker:** each milestone below is a GitHub milestone, each item a GitHub issue
([issues](https://github.com/thanhndv212/long-tamp/issues),
[milestones](https://github.com/thanhndv212/long-tamp/milestones)). This page is the
overview; issue status on GitHub is authoritative. Tick an item here when its issue
closes.

**Versions:** the version in a milestone's title is a target. Each milestone whose gate
passes is the next minor release, in the order the gates pass; when milestones finish out
of order, the next one released takes the next minor and the targets after it shift
(re-planned on 2026-11-10: M8 finished before M7, so M8 is 0.9.0 and M7 0.10.0, and M11
was split into the benchmark, M11, and the SO-101 sim showcase, M12; and on 2026-12-27: M9's
gate passed first, so M9 is 0.10.0 and M11 0.11.0, and M7, which waits on its real-robot run,
moves to 0.12.0 and M10 to 0.13.0).

## Direction

Today the task level is written by hand and `task_planning/` compiles a hand-written plan
into a BehaviorTree.CPP tree. The target splits the stack into three pluggable roles
([ADR-0001](../adr/0001-planner-refiner-executor.md)):

- a **task planner** decides which discrete actions to take, in what order (hand-written, a
  classical PDDL planner, PDDLStream, or a language model producing the *goal*);
- a **refiner**, long_tamp's core, binds them to continuous grasps, configurations and
  paths on HPP's manipulation constraint graph;
- an **executor** runs the result (Python by default, BehaviorTree.CPP as an export,
  robot or simulator backends), with effects checked against the world so missions skip
  what's already done and resume after a restart
  ([ADR-0002](../adr/0002-effects-as-runtime-guards.md)).

Every milestone is delivered and proven on the screw-assembly mission first
([ADR-0003](../adr/0003-screw-assembly-reference-track.md)). Each milestone gate must
keep the V3 batch gate green ([validation](../development/validation.md)).

## M1 — State model and effect-based resume (0.2.0)

**Released as 0.2.0 on 2026-09-28.**

[Milestone 1](https://github.com/thanhndv212/long-tamp/milestone/1)

Capabilities declare what they need and what they achieve; plans are checked for
feasibility before any geometry runs; missions skip steps whose effect already holds.

- [x] [#2](https://github.com/thanhndv212/long-tamp/issues/2) Typed preconditions and effects on `CapabilityDescriptor`; `TaskPlan.from_dict`
      simulates them and rejects infeasible plans; `TaskStepReady` checks preconditions
- [x] [#3](https://github.com/thanhndv212/long-tamp/issues/3) World-state provider: observed predicates (grasps, poses) and recorded facts
      (written only by completed execution, e.g. `screwed(part, hole)`)
- [x] [#4](https://github.com/thanhndv212/long-tamp/issues/4) Runtime effect guard: a transaction is skipped when its effect already holds
      (replaces the in-memory completed set)
- [x] [#5](https://github.com/thanhndv212/long-tamp/issues/5) Screw-assembly domain and mission expressed as a TaskPlan (`plan_block`,
      `home_move` capabilities)
- [x] [#6](https://github.com/thanhndv212/long-tamp/issues/6) Initial-state scenario harness (V4), ≥4 screw-assembly scenarios, TWIN regrasp
      from ≥3 initial grasp states
- [x] [#7](https://github.com/thanhndv212/long-tamp/issues/7) Static plan diagram: `to_mermaid()` / `to_dot()` for TaskPlans

**Exit test:** the screw-assembly TaskPlan succeeds from ≥4 initial states with no plan
change; the 10-seed batch gate passes.

## M2 — Executor contract and refiner interface (0.3.0)

**Released as 0.3.0 on 2026-09-28.**

[Milestone 2](https://github.com/thanhndv212/long-tamp/milestone/2)

- [x] [#8](https://github.com/thanhndv212/long-tamp/issues/8) Executor contract: statuses `SUCCESS/FAILURE/RUNNING/BUSY`, heartbeats with
      inactivity timeouts, duration-scaled execution timeouts, pause/resume/breakpoints
- [x] [#9](https://github.com/thanhndv212/long-tamp/issues/9) Python executor for TaskPlans (default), with mock and trajectory-playback backends
- [x] [#10](https://github.com/thanhndv212/long-tamp/issues/10) `Refiner` interface over `run_block_with_recovery()` and the phase-target lookahead
- [x] [#11](https://github.com/thanhndv212/long-tamp/issues/11) Structured JSONL event stream from the executor; the BehaviorTree.CPP host emits
      the same stream (IR ids stamped on compiled nodes)
- [x] [#12](https://github.com/thanhndv212/long-tamp/issues/12) Resume from world state after the process is killed mid-mission

**Exit test:** batch gate passes on the Python executor; a mission killed mid-run
resumes from world state, not from a block index.

## M3 — Automatic task planning (0.4.0)

**Released as 0.4.0 on 2026-09-29.**

[Milestone 3](https://github.com/thanhndv212/long-tamp/milestone/3)

- [x] [#13](https://github.com/thanhndv212/long-tamp/issues/13) PDDL domain/problem export from the capability registry and a goal
- [x] [#14](https://github.com/thanhndv212/long-tamp/issues/14) Unified Planning adapter (Fast Downward) producing plan skeletons → TaskPlan
- [x] [#15](https://github.com/thanhndv212/long-tamp/issues/15) Structured refiner failure facts (`CanNotReach`, `IKUnreachable`,
      `ReleaseEdgeInfeasible`, `Blocks`) and a block → replan loop
- [x] [#16](https://github.com/thanhndv212/long-tamp/issues/16) Screw-assembly domain with real choices: clamp slot, part order, driving arm

**Exit test:** an N-part screw-assembly goal is planned automatically; an injected
`CanNotReach` triggers a re-clamp and the mission completes.

## M4 — Execution in simulation and controllers (0.5.0)

**Released as 0.5.0 on 2026-09-30.**

[Milestone 4](https://github.com/thanhndv212/long-tamp/milestone/4)

- [x] [#17](https://github.com/thanhndv212/long-tamp/issues/17) MuJoCo scene export (MJCF from the example's URDFs)
- [x] [#18](https://github.com/thanhndv212/long-tamp/issues/18) MuJoCo execution backend: trajectory tracking controller, gripper actuation
- [x] [#19](https://github.com/thanhndv212/long-tamp/issues/19) Skill capabilities (pre/post conditions, start/end poses) and a screwing skill stub
- [x] [#20](https://github.com/thanhndv212/long-tamp/issues/20) Drift check before executing a cached plan; replan from observed state;
      plan-ahead in a planner process
- [x] [#67](https://github.com/thanhndv212/long-tamp/issues/67) The UR10 from Universal Robots' own description package
- [x] [#71](https://github.com/thanhndv212/long-tamp/issues/71) The Robotiq 2F-85 from PickNik's ros2_robotiq_gripper, with contact grasps in MuJoCo

**Exit test:** a full two-part mission executes in simulation with tracking control;
injected drift triggers a replan and the mission completes.

## M5 — Multi-arm partial-order execution

**Released as 0.6.0 on 2026-10-01.**

[Milestone 5](https://github.com/thanhndv212/long-tamp/milestone/5)

- [x] [#21](https://github.com/thanhndv212/long-tamp/issues/21) Partial-order plan skeletons (precedence constraints); concurrent arm execution
      where the domain allows; BehaviorTree.CPP export lowers to `Parallel` + sync

**Exit test:** the parallel mission beats the sequential baseline's wall-clock time.
Revisit against ScheduleStream before starting.

## M6 — AI model integration

**Released as 0.7.0 on 2026-10-01.**

[Milestone 6](https://github.com/thanhndv212/long-tamp/milestone/6) · Design:
[ADR-0006](../adr/0006-ai-model-integration.md)

Any model, through one gateway; models act through typed, checked roles and gated tools;
interactive and autonomous operation. A model writes the problem, never the plan (ADR-0001).

- [x] [#22](https://github.com/thanhndv212/long-tamp/issues/22) A model writes a mission's
      goal from an instruction, through the same validation gate (PR #85)
- [x] [#86](https://github.com/thanhndv212/long-tamp/issues/86) One model gateway for
      Anthropic- and OpenAI-compatible APIs (`long_tamp.ai`)
- [x] [#87](https://github.com/thanhndv212/long-tamp/issues/87) Typed model roles (contracts,
      checkers, fallbacks); grounder and plan reviewer
- [x] [#88](https://github.com/thanhndv212/long-tamp/issues/88) Execution supervisor role with
      autonomy limits and escalation
- [x] [#89](https://github.com/thanhndv212/long-tamp/issues/89) Interactive mission session:
      gated tools and a terminal chat
- [x] [#91](https://github.com/thanhndv212/long-tamp/issues/91) Exit test

**Exit test:** from one instruction, the screw-assembly mission runs in MuJoCo to the end with
no human input, through an injected failure that needs a goal-level decision, or it stops
within its limits with an escalation report.

## 0.8.0: the mission UI (from the backlog)

**Released as 0.8.0 on 2026-10-02.** Picked from the backlog after M6:

- [x] [#24](https://github.com/thanhndv212/long-tamp/issues/24) Web mission viewer on the event stream (`long_tamp.viewer`)
- [x] [#90](https://github.com/thanhndv212/long-tamp/issues/90) Chat panel in the viewer (`ChatBridge`)
- [x] [#104](https://github.com/thanhndv212/long-tamp/issues/104) Mission UI: launcher, plan card, Start button, one-screen layout
- [x] [#105](https://github.com/thanhndv212/long-tamp/issues/105) Plan monitor: the plan as a live behavior tree
- [x] [#106](https://github.com/thanhndv212/long-tamp/issues/106) The 3D scene in its own process
- [x] [#108](https://github.com/thanhndv212/long-tamp/issues/108) Progress from a step's planning; skip/abort mid-step
- [x] [#109](https://github.com/thanhndv212/long-tamp/issues/109) Step watchdog (model or rule)
- [x] [#114](https://github.com/thanhndv212/long-tamp/issues/114) Reset mission button

## Hardware showcase track (M7–M12)

After 0.8.0, the goal is to show all of long_tamp on a physical robot, a low-cost SO-101
arm (soarm_tamp, [roadmap](https://github.com/thanhndv212/soarm_tamp/blob/main/docs/roadmap.md),
[tracker](https://github.com/thanhndv212/soarm_tamp/issues/32)): instruction → goal → plan →
refinement → execution on the arm, with a camera keeping the world state current, recovery
from disturbances, and open VLM/VLA models adopted wherever they measurably do better.
These six milestones are the library side. Each is built and tested in simulation first,
and none is SO-101-specific; screw assembly stays the reference track (ADR-0003).

M8 is the gate for the missions: M9 and M10 (except #147) can start alongside M7 and M8, and
M12 gives a sim showcase before the real-arm one. The open benchmark (M11, #156–#163) grew
ahead of the rest: its env server needs M7's remote backend (#125), its first runs need M8,
and it brought one new library feature, articulated objects (#161). All six
conditions are in: disturbance, mismatch and mix with privileged state (#247, rows A and C)
needed M9's observed poses (#137), and the runs of all six with noisy poses (#162, row B) also
M9's camera (#151) and M10's goal writer (#145). None of it needed the SO-101 arm.

```mermaid
flowchart LR
  M7[M7 remote backend<br/>#125]
  M8[M8 mission runtime ✓]
  M9[M9 perceived world state]
  M10[M10 open VLM/VLA<br/>incl. #145 goal writer]
  CAM["#151 sim camera (M9)"]
  SIM["#152 SO-101 stacking in sim (M12)"]
  R1["#156 env server ✓"]
  R2["#157 scene exporter ✓"]
  R3["#158 grasps ✓"]
  R4["#159 Ideal subset ✓"]
  R5["#160 pour ✓"]
  R6["#161 articulated objects ✓"]
  R7A["#247 disturbance, mismatch, mix ✓<br/>(rows A and C)"]
  R7["#162 six conditions ✓<br/>noisy poses (row B)"]
  R8["#163 continuous variant + tables ✓<br/>(row C)"]
  R9["#186 mission per rollout ✓<br/>(row D on Ideal)"]
  X["#154 M11 exit ✓"]
  X2["#214 M12 exit"]
  S1[S1 SO-101 backend]
  S2[S2 vision]
  S3[S3 stacking domain]
  S4[S4 AI missions on the arm]
  S5[S5 open models on the arm]
  S6[S6 showcase]
  M7 --> R1
  R1 --> R2
  R2 --> R3
  R3 --> R4
  M8 --> R4
  R4 --> R5
  R4 --> R6
  R4 --> R7A
  CAM --> R7
  M10 --> R7
  R7 --> X
  R5 --> X
  R6 --> X
  R8 --> X
  M8 --> SIM
  SIM --> X2
  M7 --> S1
  S1 --> S3
  S2 --> S3
  M8 --> S3
  SIM --> S3
  M9 --> S4
  S3 --> S4
  S4 --> S5
  M10 --> S5
  S5 --> S6
  X --> S6
  R4 --> R9
  M8 --> R9
  R9 --> X
  CAM --> X2
  X2 --> S6
  M9 --> CAM
  R7A --> R7
  R7A --> R8
  M9 -->|"#137"| R7A
  classDef hw fill:#ffe0b2,stroke:#e65100,stroke-width:2px,color:#000
  classDef bench fill:#bbdefb,stroke:#0d47a1,stroke-width:2px,color:#000
  class S1,S2,S3,S4,S5,S6 hw
  class R1,R2,R3,R4,R5,R6,R7A,R7,R8,R9,X bench
  classDef done fill:#c8e6c9,stroke:#1b5e20,stroke-width:3px,color:#000
  classDef partial fill:#f1f8e9,stroke:#1b5e20,stroke-width:2px,stroke-dasharray:5 3,color:#000
  class M8,R1,R2,R3,R4,R5,R6,R7A,R7,R8,R9,X done
  class M7 partial
  linkStyle 16,17,18,22,23,25 stroke:#e65100,stroke-width:3px
  linkStyle 0,1,2,3,5,6,7,10,11,12,13,26,27,29,33,34 stroke:#0d47a1,stroke-width:3px
```

Orange: the real-hardware path on the SO-101 (soarm_tamp S1–S6, see its
[delivery plan](https://github.com/thanhndv212/soarm_tamp/blob/main/docs/roadmap.md#delivery-plan)).
Blue: the simulated benchmark path (RoboCerebra, #156–#163 and #186, closing M11 with #154).
Uncoloured nodes are the library milestones and the sim showcase (M12, closing with #214).
Green: done. Pale green, dashed: partly done (M7 waits on its real-robot exit run;
see each milestone for what is left).
Row D ran on Ideal only; rows A and C on the four conditions without memory, row B on all six.

## M7 — Hardware execution: remote backends and grippers (0.12.0)

[Milestone 7](https://github.com/thanhndv212/long-tamp/milestone/7)

Run missions on a robot driven from another host (a container and a USB-attached arm, a robot's own controller PC), with grippers beyond symmetric parallel jaws and grasp outcomes checked, not assumed.

- [x] [#125](https://github.com/thanhndv212/long-tamp/issues/125) Remote execution backend over TCP
- [x] [#126](https://github.com/thanhndv212/long-tamp/issues/126) Gripper model interface beyond symmetric parallel jaws
- [x] [#127](https://github.com/thanhndv212/long-tamp/issues/127) Gripper actuation and grasp verification facts
- [x] [#128](https://github.com/thanhndv212/long-tamp/issues/128) Repair from grasp_missed
- [x] [#129](https://github.com/thanhndv212/long-tamp/issues/129) Run long_tamp on your robot
- [ ] [#130](https://github.com/thanhndv212/long-tamp/issues/130) M7 exit test, a mission through RemoteBackend on a real robot
      (the MuJoCo half passed in #171; the SO-101 run is left)

**Exit test:** a mission runs through `RemoteBackend` on the SO-101 (cube pick-and-place, 10 runs, soarm_tamp S1) and the screw assembly runs through it in MuJoCo.

## M8 — Mission runtime as a library (0.9.0)

**Released as 0.9.0 on 2026-11-10** (with M7's library work and the RoboCerebra Ideal results of M11 so far).
Patch 0.9.1 on 2026-12-13: fixes, security hardening and a single optimizer pass, no milestone work.

[Milestone 8](https://github.com/thanhndv212/long-tamp/milestone/8)

The mission runtime that uses every layer (task planner, refiner, executor, repair, supervisor, chat, UI) is about 3,100 lines of `script/screw_assembly/`. Move it into `long_tamp.mission` behind a domain interface, so any robot and task can use the AI features without copying the example.

- [x] [#131](https://github.com/thanhndv212/long-tamp/issues/131) MissionDomain interface and long_tamp.mission package
- [x] [#132](https://github.com/thanhndv212/long-tamp/issues/132) Generic mission runner
- [x] [#133](https://github.com/thanhndv212/long-tamp/issues/133) Generic chat tools and mission UI launcher
- [x] [#134](https://github.com/thanhndv212/long-tamp/issues/134) Run on long_tamp.mission
- [x] [#135](https://github.com/thanhndv212/long-tamp/issues/135) Template domain and "write your own mission" tutorial
- [x] [#136](https://github.com/thanhndv212/long-tamp/issues/136) M8 exit test, two domains on one runtime

**Exit test:** the screw assembly passes the V3 batch gate and the M6 autonomy batch on the library runner; the template domain runs the full loop in the mission UI.

**Passed 2026-10-18 (#136):** V3 gate 10/10, 0/140 replanning blocks, 12/12 recoveries, median 1058 s (dev 1181 s); autonomy batch 0 unclean, 0 unchecked decisions (3 completed, 7 escalated); the template domain planned, ran and was repaired from the mission UI chat. Results: `script/screw_assembly/results/2026-10-18-m8-exit-*.json`.

## M9 — Perception-backed world state (0.10.0)

[Milestone 9](https://github.com/thanhndv212/long-tamp/milestone/9)

Object poses from sensors feed the predicates and the planning scene, and an object moved mid-mission is caught before the step that depends on it.

- [x] [#137](https://github.com/thanhndv212/long-tamp/issues/137) Observed object poses and geometric predicates
- [x] [#138](https://github.com/thanhndv212/long-tamp/issues/138) Planning scene from observed poses
- [x] [#139](https://github.com/thanhndv212/long-tamp/issues/139) Object drift check and replan
- [x] [#140](https://github.com/thanhndv212/long-tamp/issues/140) Reconcile observation with belief
- [x] [#151](https://github.com/thanhndv212/long-tamp/issues/151) Simulated camera, rendered views and marker poses (moved from M11: the exit test below needs it)
- [x] [#141](https://github.com/thanhndv212/long-tamp/issues/141) M9 exit test, object moved mid-mission in MuJoCo

Extended after the exit test, before the release:

- [x] [#262](https://github.com/thanhndv212/long-tamp/issues/262) Check what a step released, and the world after the last step
- [x] [#263](https://github.com/thanhndv212/long-tamp/issues/263) Missed-grasp recovery from the object source, not the simulator's poses
- [x] [#264](https://github.com/thanhndv212/long-tamp/issues/264) Exit test with contact grasps and more misses
- [x] [#265](https://github.com/thanhndv212/long-tamp/issues/265) Exit test on synthetic images

**Exit test:** with a simulated camera in MuJoCo, an object moved mid-mission triggers a replan; 10/10 seeds complete or escalate cleanly.

**Passed 2026-12-27 (#141):** 10/10 seeds of the two-part screw assembly completed, each after one replan for a part pushed 29–54 mm; no false `world_drift` or `seen_away` in 120 steps. A push into the other part escalated with `penetrates(part2, part1)`. The camera was MuJoCo's poses plus noise (2 mm, 0.6° per axis, 5% misses), not rendered images, and grasps were welds. Results: `script/screw_assembly/results/2026-12-27-m9-exit-test.json`.

**With contact grasps (#264, 2026-12-27):** 10/10 seeds completed with 5% missed observations and 10/10 with 20%, with no false `world_drift` or `seen_away` in 120 steps each, so the 20 mm tolerance stays. The first runs completed only 1/10 and 3/10: a held part crept about 2 mm per arm motion in MuJoCo until the screwdriver missed the hole, which the backend now prevents. Results: `script/screw_assembly/results/2026-12-27-m9-contact-exit-test.json`.

**On synthetic images (#265):** the same ten pushes, seen through markers in rendered frames: 10/10 completed, no false `world_drift` or `seen_away` in 120 steps. Grasps were welds. Results: `script/screw_assembly/results/2026-12-27-m9-camera-exit-test.json`; the camera's own error is in `2026-12-27-m9-camera-error.json`.

**Release gates (2026-12-27, PyPI wheels on GitHub, 0.9.1 on the same machines):** V3 passed, 10/10 missions, 0/140 replanning blocks, 15/15 recoveries, median 527 s (0.9.1: 510 s); V4 passed, all scenarios and kill-and-resume runs. Results: `script/screw_assembly/results/2026-12-27-release-0.10.0-*.json` and `script/twin/results/2026-12-27-release-0.10.0-twin-scenarios.json`.

## M10 — Open VLM/VLA models in the loop (0.13.0)

[Milestone 10](https://github.com/thanhndv212/long-tamp/milestone/10)

Images in the gateway, local open models, VLM roles and learned-policy skills, plus a benchmark that decides where a model replaces a rule (ADR-0006 still holds: a model writes problems and facts, never plans). Runs in parallel with M7–M9: #142–#146 have no dependency on them, and #146 is tested in MuJoCo with a scripted policy; #147 waits for M8's template domain (#135).

- [ ] [#142](https://github.com/thanhndv212/long-tamp/issues/142) Open models in the loop, adopted by measurement
- [x] [#143](https://github.com/thanhndv212/long-tamp/issues/143) Image inputs in the model gateway
- [x] [#144](https://github.com/thanhndv212/long-tamp/issues/144) Local open-model serving profile
- [x] [#145](https://github.com/thanhndv212/long-tamp/issues/145) VLM roles, visual grounder, outcome verifier, failure diagnoser
- [ ] [#146](https://github.com/thanhndv212/long-tamp/issues/146) Learned-policy (VLA) skills
- [ ] [#147](https://github.com/thanhndv212/long-tamp/issues/147) Component benchmark harness
- [ ] [#148](https://github.com/thanhndv212/long-tamp/issues/148) M10 exit test, benchmark report with adoption decisions

**Exit test:** a benchmark report in MuJoCo with an adoption decision per role (keeping the baseline is a valid outcome).

## M11 — Open benchmark: RoboCerebra (0.11.0)

[Milestone 11](https://github.com/thanhndv212/long-tamp/milestone/11)

An adapter to an open simulated benchmark, so long_tamp is measured against published methods. Gated on M8 and #125. Until 2026-11-10 this milestone also held the SO-101 sim showcase; that is now M12.

- [x] [#150](https://github.com/thanhndv212/long-tamp/issues/150) Choose the open simulated benchmark
- [x] [#153](https://github.com/thanhndv212/long-tamp/issues/153) Open benchmark adapter and baseline runs
- [x] [#154](https://github.com/thanhndv212/long-tamp/issues/154) M11 exit test, RoboCerebra results for all six conditions

**Benchmark: RoboCerebra** (NeurIPS 2025 D&B, chosen in #150; comparison in [sim-benchmark-selection.md](sim-benchmark-selection.md)). It is long-horizon (about 9
subtasks per task) and scores random disturbances and plan–observation mismatch, which is
long_tamp's replan and recovery story. It runs on LIBERO, so the same adapter later serves
LIBERO-Long and LIBERO-Plus. Published numbers to compare against: GT plan + OpenVLA 25.16,
HPE 16.55; the best reported is SparkVLA's 47.12, under a protocol that may differ. No
planner-based entry has been published. #153 is split into:

- [x] [#156](https://github.com/thanhndv212/long-tamp/issues/156) R1 Env server behind the remote backend protocol (needs #125)
- [x] [#157](https://github.com/thanhndv212/long-tamp/issues/157) R2 MuJoCo model → URDF/SRDF scene exporter
- [x] [#158](https://github.com/thanhndv212/long-tamp/issues/158) R3 Grasp handle library for the benchmark's object classes
      (all 25 classes grasped and lifted: 19 picked, 6 held that the checker cannot register; the plate's edge pinch takes 630 steps)
- [x] [#159](https://github.com/thanhndv212/long-tamp/issues/159) R4 Goal translator, in-hand start state, OSC_POSE tracker; Ideal subset (needs M8)
- [x] [#160](https://github.com/thanhndv212/long-tamp/issues/160) R5 Pour action
- [x] [#161](https://github.com/thanhndv212/long-tamp/issues/161) R6 Articulated objects: drawers, doors, knobs
      (rows A, C and D on Ideal: R12–R14, every fixture step supported)
- [x] [#247](https://github.com/thanhndv212/long-tamp/issues/247) R7a Disturbance, mismatch and mix with privileged state (rows A and C; needs #137)
      (row C by Eq. 1: Random_Disturbance 68.2%, Observation_Mismatching 81.5%, Mix 39.0%)
- [x] [#162](https://github.com/thanhndv212/long-tamp/issues/162) R7b All six conditions with the simulated camera (row B; needs #247, #151, #145)
      (noisy ground-truth poses, not detections: 68.8% of segments with Claude Opus 5.6's goals, 65.5% with qwen3-vl:8b-instruct's)
- [x] [#163](https://github.com/thanhndv212/long-tamp/issues/163) R8 Continuous variant and results tables
      (row C on Ideal in: 83.0% by Eq. 1; the other conditions in #247)
- [x] [#186](https://github.com/thanhndv212/long-tamp/issues/186) R9 Whole-task planning on `long_tamp.mission` (row D)
      (row D on Ideal in: 81.2% by Eq. 1; follow-ups #187 place on an object done, #188 flat-object grasp, #189 held start in collision, #190 tracker stall)

The first number to publish is the Ideal condition on pick/in/on subtasks (#156 → #159, about
68% of subtasks). Row A is in: 412 of 540 supported segments (76.3%) over 10 Ideal cases ×
10 seeds (`script/robocerebra/results/2026-10-25-r4-ideal-hpp.json`). With pour (#160) the
supported share is 93.4% and 603 of 710 supported segments pass (84.9%), every pour among them
(`script/robocerebra/results/2026-10-29-r5-ideal-hpp-pour.json`). Run through without the resume,
as the published methods run (row C, #163), the policy completes 61.4% of the Ideal tasks' key
state changes by the paper's Eq. 1, and 8 of 100 rollouts complete every step
(`script/robocerebra/results/2026-10-29-r8-ideal-hpp-continuous.json`). Handed to `long_tamp.mission` as one goal a rollout (row D, #186), with the
step budget shared over the rollout, it completes 64.3% (`script/robocerebra/results/2026-10-30-r9-ideal-hpp-mission.json`).
Placing onto another object (#187, PR #192) covers the 15 `On`-over-object goals, all onto
`rack_1`: row A on seed 0 goes from 62/71 to 64/72 supported Ideal steps, none lost, and
the butter and the mug go onto the rack upright in Memory_Execution 1–3. With it, row C
completes 67.7% and row D 67.9%, 26 of 100 rollouts each with every step done
(`script/robocerebra/results/2026-10-31-r10-ideal-hpp-continuous.json`,
`…-r11-ideal-hpp-mission.json`). With articulated objects (#161: drawers, doors and knobs
opened, closed and turned on by a scripted motion of the fixture's joint) no Ideal step is
unsupported: row A passes 713 of 760 segments (93.8%), row C completes 83.0% and row D
81.2%, with 44 and 46 of 100 rollouts with every step done
(`script/robocerebra/results/2026-11-03-r12-ideal-hpp-articulated.json`,
`…-r13-ideal-hpp-continuous.json`, `…-r14-ideal-hpp-mission.json`; these also take in
#158, #188, #190, #194 and #195). The other five conditions came in on 2026-12-27 (#247 and
#162; tables and assumptions in `script/robocerebra/README.md`).

**Exit test:** RoboCerebra results for all six conditions committed with seeds (row B, simulated camera: noisy ground-truth poses); rows A (privileged state) and C (continuous variant) cover the four without the memory conditions, which privileged state makes trivial. Each row comes with an assumptions table and is compared with the published numbers.

**Release gates (2026-12-27, PyPI wheels on GitHub, 0.10.0 on the same machines):** V3 passed, 10/10 missions, 0/140 replanning blocks, 10/10 recoveries, median 512 s (0.10.0: 508 s); V4 passed, all scenarios and kill-and-resume runs. Results: `script/screw_assembly/results/2026-12-27-release-0.11.0-*.json` and `script/twin/results/2026-12-27-release-0.11.0-twin-scenarios.json`.

**Released as 0.11.0 on 2026-12-27.**

## M12 — SO-101 simulation showcase (0.14.0)

[Milestone 12](https://github.com/thanhndv212/long-tamp/milestone/12)

The sim half of the showcase, ahead of the real arm: the SO-101 stacking mission end to end in MuJoCo (language goals, simulated camera, disturbances, recovery), runnable by anyone without the hardware. The stacking domain is written once here and reused on the real arm by soarm_tamp S3. Split out of M11 on 2026-11-10. Needs M9 (#151, #141); uses M10's roles where they are in, rule fallbacks otherwise, so it may well pass before M10 and M11 (see **Versions** above).

- [ ] [#152](https://github.com/thanhndv212/long-tamp/issues/152) SO-101 tabletop stacking in MuJoCo
- [ ] [#214](https://github.com/thanhndv212/long-tamp/issues/214) M12 exit test, 20 SO-101 sim missions and a video

**Exit test:** 20 SO-101 sim missions from language instructions with the simulated camera and injected disturbances complete or escalate cleanly; a recorded video.

## Backlog (not scheduled)

- [#23](https://github.com/thanhndv212/long-tamp/issues/23) Optional PDDLStream adapter
  (`long-tamp[pddlstream]`), also an independent cross-check (moved out of M6)
- [#98](https://github.com/thanhndv212/long-tamp/issues/98) One live Claude call through the
  gateway (needs API credit; follow-up of #86)
- [#25](https://github.com/thanhndv212/long-tamp/issues/25) BehaviorTree.CPP node plugin library for ROS 2 / Nav2 users: done, `long_tamp_bt_nodes_plugin`
- [#26](https://github.com/thanhndv212/long-tamp/issues/26) Re-enable the spline path optimizer once hpp-core caps the QP solve
  ([bug 6](../bugs/hpp-core-unbounded-planning-loops.md))
- Cross-step backtracking in the refiner, when an example needs it
- ROS 2 bridge example (JTC / MPC execution backends)
