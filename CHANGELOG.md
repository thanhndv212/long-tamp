# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html)
(`0.x` while the API is still moving).

## [Unreleased]

## [0.11.0] - 2026-12-27

Milestone M11: long_tamp measured on an open benchmark, RoboCerebra, on all six conditions with
100 rollouts each. Run straight through as the published methods are, with exact poses and goals,
it completes 83.0% of the Ideal condition's key state changes and 39.0% of Mix's. The published
methods work from camera images, so the numbers are not like for like; the assumptions are in
`script/robocerebra/README.md`.

The Python package is the same as 0.10.0 apart from its version. The benchmark adapter,
`long_tamp.eval`, was already in it; what is new, the results and the scripts that run and merge
them, is in the repository only.

### Added

- RoboCerebra results for all six conditions (#247, #162, #154): rows A and C on
  Random_Disturbance, Observation_Mismatching and Mix, and row B (noisy poses, goals a model
  writes from the step text) on all six with two models, 100 rollouts per condition, with an
  assumptions table per row and the published numbers beside row C.
- RoboCerebra rollouts on GitHub's arm64 runners: `.github/workflows/robocerebra.yml`, started
  by pushing a `ci/robocerebra*` branch, and `script/robocerebra/ci_setup.sh`.
  `evaluate.py --merge --compact` writes smaller results files.

## [0.10.0] - 2026-12-27

Milestone M9: the world state comes from what a camera sees. A mission can start from
observed object poses, notices an object that was moved, dropped or missed by the gripper,
and replans from where it is. The exit test pushes a part mid-mission in MuJoCo: 10/10 seeds
complete with noisy poses, with contact grasps and on rendered images.

The checks are opt-in: pass `max_object_drift` (and `object_source`) to `run_mission`. Also in:
images and vision roles for the model gateway (part of M10), and RoboCerebra's disturbance
conditions and goal writers (part of M11, whose results come in 0.11.0).

### Added

- Observed object poses (#137, ADR-0014): the `ObjectPoseSource` protocol, and
  `GeometricState`, a world-state source that reads `at(o, spot)`, `on(a, b)` and `clear(o)`
  from it with tolerances per predicate.
- Planning from observed poses (#138, ADR-0016): `MissionRunner.observe_start(source)` starts a
  mission with the objects where an `ObjectPoseSource` sees them, levelled and settled on their
  supports. A pose inside another body, tipped over or out of bounds raises
  `ObservationRejected` with facts such as `penetrates(part1, workbench)`.
  `long_tamp.planning.place_observed` does the same on plain Pinocchio models.
  `ProcessBackend` and `RemoteBackend` forward `object_poses`.
- Objects moved mid-mission (#139, ADR-0017): with `run_mission(max_object_drift=...)`, the
  objects nobody holds are compared before each step with where its plan assumes them. One that
  moved emits a `world_drift` event and the step is planned again from the observation; if it
  can't be, the step fails with `world_drift(object)` and is retried. `PlanExecutor` takes
  `moved_objects` and `on_world_drift`; the screw assembly takes `--max-object-drift` and
  `--inject-move`.
- Rules for observations that contradict the belief (#140, ADR-0018): `FreePoses` leaves out the
  objects the grasp tracker says are held, and `FreshPoses` those seen too long ago. A held
  object seen away from its gripper becomes the fact `seen_away(object, gripper)`, in
  `run_mission`'s `disagreements`, the supervisor's `Situation` and the escalation report.
- Released objects are checked (#262, ADR-0019): with `max_object_drift`, an object a step let
  go of and that is seen elsewhere fails the step with `world_drift(object)` before its effects
  are recorded, so one dropped in the last step no longer ends in success. After the last step
  every free object is compared, and one that moved is in `disagreements`. `PlanExecutor` takes
  `before_commit`.
- Missed grasps are retried from the object source (#263): with `run_mission(object_source=...)`
  the robot's joints still come from the backend, but the objects from the source, not from
  `observed_config(like, True)`. An object that is not seen, or seen where it can't be, keeps its
  believed pose and is in `disagreements`. `perception_batch.py` takes `--miss` and `--grasp`.
- The M9 exit test (#141): `script/screw_assembly/perception_batch.py` pushes a part mid-mission
  under a noisy simulated camera and checks that every seed completes or escalates cleanly
  (10/10 completed); the `m9_seeds` input of `pypi.yml` runs it on GitHub, one machine per
  seed. The screw assembly takes `--pose-noise MM,DEG[,DROPOUT]`, and `--supervise` works
  without `--instruction`: with no model it escalates as soon as repair gives up.
- The M9 exit test with contact grasps (#264): 10/10 seeds completed with 5% and with 20% missed
  observations, no false alarms. `perception_batch.py --grasp contact --noise 2,0.6,0.2`.
- The M9 exit test on synthetic images (#265): `MuJoCoBackend(camera=)` renders the scene in the
  simulator's own process and offers the markers it finds as `seen_poses()`, also through
  `ProcessBackend` and `RemoteBackend`. The screw assembly and `perception_batch.py` take
  `--camera`, and `measure_camera.py` measures its error. 10/10 seeds completed, no
  false alarms.
- The V3 and V4 validation gates run on GitHub on demand: the `gate_baseline` input of
  `pypi.yml` compares a branch with any tag, both on the same machine for each seed.
- RoboCerebra's `Random_Disturbance`, `Observation_Mismatching` and `Mix` conditions (#247)
  in `evaluate_case` and `evaluate.py`: objects are shifted and the instruction lags as in
  the benchmark, seeded. An object seen to jump makes the policy plan again
  (`replan_on_shift`, `--no-shift-replan`).
- A simulated camera (#151, ADR-0015): `long_tamp.sim.CameraView` renders RGB frames of a
  MuJoCo scene from any pose, and `MarkerPoses` reads object poses from ArUco markers in them
  (`MuJoCoBackend(markers=...)`; needs the new `vision` extra). `MuJoCoBackend.object_poses()`
  gives the exact poses, and `NoisyPoses` adds noise and misses to any source.
- Image inputs in the model gateway: `complete_json(..., images=[Image.from_file(...)])` for
  Anthropic and OpenAI-compatible models, and `ModelRole.images`. `CallRecord` records each
  image's SHA-256, and `ModelClient.image_dir` keeps the images (#143).
- Three model roles that look at the scene (#145): a visual grounder, a verifier of each
  step's outcome and a diagnoser of failures, chosen per mission with
  `MissionRunner(vision=VisionRoles(...))`. Off by default.
- A local model profile: how to run the model roles on Ollama with `qwen3-vl:8b-instruct`, with an
  env file preset, `docs/usage/ai-local.env` (#144).
- RoboCerebra row B (#162): `evaluate.py --pose-noise MM --angle-noise DEG` gives the policy
  noisy object poses, and `--goals FILE` step goals a model wrote from the step texts
  (`write_goals.py`, which also scores them). Goals from `claude-opus-5-6` and
  `qwen3-vl:8b-instruct` are included, each with 88% of the steps right.
- RoboCerebra straight reach (#158): when HPP plans no handle that OSC can track, the pick
  moves the hand straight to a grasp from where the arm stands, and `add_grasp_handles`
  adds tilted handles leaning other ways (`max_spread`). moka_pot is now held, so all 25
  classes are grasped and lifted (19 picked, 6 held;
  `results/2026-12-26-r3-direct-reach.json`), the plate past 150 steps.

### Fixed

- Contact grasps no longer creep (#264): an object held by friction moved about 2 mm in the hand
  with every arm motion, whatever the grip force, so a tool carried through a mission ended
  too far off to drive a screw. The slip came from the time stepping; it now stays below 1 mm.
- A model client drops the JSON schema for later calls only when asking without it worked,
  not after any rejected request (#143).
- `MarkerPoses` finds an object by a single marker far from the object's origin (#265). The
  solver started tens of pixels off and could end centimetres to metres away, with a
  confidence high enough to be used.
- Contact grasps hold again with MuJoCo 4.1 and later (#264): the fingers closed through the
  object, because the backend changed the geoms' collision bits but not the per-body ones
  that MuJoCo now skips pairs by.

## [0.9.1] - 2026-12-13

Fixes and hardening after 0.9.0; no new features. Missions plan faster: the 4-part screw
assembly's median went from 862 s to 678 s (V3, 10 seeds, source-built), with one
optimizer pass per edge instead of two.

**Two defaults change, for security.** The Viser scene listens on `127.0.0.1`, not
`0.0.0.0`: a container on a bridge network needs `LONG_TAMP_VIEWER_HOST=0.0.0.0`. The
live viewer accepts only JSON `POST`s from its own page: a script posting to
`/api/control` or `/api/chat` must send `Content-Type: application/json`.

### Changed

- CI's slow planning jobs (`nightly-*` in `pypi.yml`) run monthly, on the 1st, instead of
  every night; run them on demand with `gh workflow run pypi.yml --ref <branch>`. The BT
  session check now runs even when the drawer check before it fails.
- Path optimization (#233): each planned edge runs its optimizer chain once. HPP's
  `computePath` already ends with `optimizePath`, and the backend ran the chain again on
  the result: a second pass per edge, and a "keep it only if shorter" check that compared
  two optimized paths. The planner now returns the raw path and one guarded pass follows.
  On the profiled four-part mission (seed 4) the second passes took 278 s of 772 s.
- Types (#228): CI runs `mypy` as a blocking job (`types`). 83 of the 122 modules are
  checked; the 39 that had errors are listed in `pyproject.toml` and are taken out as they
  are fixed. `mypy` is pinned in the `dev` extra.
- Lint (#226): `src` is clean under the project's whole ruff rule set (about 600 findings
  cleared: annotation spellings, import order, `noqa` comments that suppressed nothing),
  and CI and pre-commit now run that set as a blocking check, where only pyflakes errors
  blocked and the rest was an advisory job. No behaviour change. Three rules are switched
  off with their reason in `pyproject.toml`; `RUF005` because its rewrite of `a + [x]`
  would turn NumPy additions into concatenations.
- Packaging and CI (#221): the version is written once, in `src/long_tamp/version.py`;
  `pyproject.toml` and `long_tamp.__version__` read it, and a test fails if `package.xml`
  differs. The `dev` extra pins `black==24.8.0` and `ruff==0.6.9`, the versions of
  pre-commit, and the CI lint jobs install the same (a test compares them). It gains
  `pytest-timeout` and no longer installs Sphinx: the docs toolchain is the `docs` extra.
  Python 3.12 is listed among the supported versions, the `Documentation` link points at
  `docs/` in the repository, and the unused `.gitlab-ci.yml` is removed.
- The live viewer refuses a `POST` that its own page could not have sent (#219): the body
  must be `Content-Type: application/json` (else 415), and an `Origin` header must name the
  viewer itself (else 403). A server bound to loopback also answers only to `localhost`,
  `127.0.0.1` or `[::1]` in `Host` (else 403). Before, any web page open in the operator's
  browser could post `stop` or a chat message to `localhost:8090`. The page already sent
  JSON; a script posting to `/api/control` or `/api/chat` must set the header.
- The Viser scene listens on `127.0.0.1` by default (#223), where `SceneProcess`,
  `MissionViewer` and `script/screw_assembly/replay.py` bound `0.0.0.0` and showed an
  unauthenticated scene to the whole network. Pass `host=` (`--host` for `replay.py`) or
  set `LONG_TAMP_VIEWER_HOST` to serve it elsewhere; a container on a bridge network
  needs `LONG_TAMP_VIEWER_HOST=0.0.0.0`, one on host networking needs nothing.

### Fixed

- The drawer example opens the drawer on CI (#161). HPP sometimes sampled a handle grasp
  with the arm pinned at a joint limit, from which the 15 cm slide has no IK; CI drew one
  every night. `DrawerRun.grasp()` now samples again until the slide is reachable.
- The screw cell's grasp/release check retries the part grasp. Its seed doesn't make it
  deterministic (the planner stops on wall-clock budgets), and about one run in five
  could not generate that grasp's target.
- Planning helpers that did nothing (#229). `SceneBuilder.move_obstacle` moves a loaded
  environment (it logged a warning and returned): collision checking sees the new pose at
  once, on configurations and on the paths of a graph already built; contact surfaces do not
  follow, and the call says which. `freeze_joints_by_substrings` copies the matching joints
  from the reference configuration (it returned its input). `disable_collision_pair` and
  `disable_collisions_between_subtrees` honour `remove_collision=False` (they removed the
  pairs whatever it said); `remove_distance` is documented as having no effect.
  `GraphBuilder.build_graph_for_task` is now tested on a real graph. `ManipulationTask.run`
  no longer has a list as a default argument.
- The live viewer's page loader passed two segments to one `joinpath`, which the resource
  API of Python 3.10 and 3.11 does not accept for every loader (#228).
- A task whose `VALID_PAIRS` allows no grasp now says so (#225). `{}` is the default, of
  `BaseTaskConfig` and of a YAML task with no `valid_pairs:`, and the factory reads it as
  "no gripper may grasp anything": the graph held the `free` state alone, without a word,
  and the mission failed later as if planning had. `ManipulationTask.create_graph` and
  `GraphBuilder.build_graph_for_task` log a warning; the graphs built are unchanged, and
  phase graphs, which pass empty pairs on purpose, stay quiet.
- `PlanExecutor(plan_ahead=True)`: a backend that raised during a motion (a `RemoteBackend`
  whose served backend raised, for one) killed the motion's thread, and the step was then
  recorded as executed and the plan went on. The exception is now a failed step
  ("execution failed (backend error): ..."), the backend is told to cancel, and nothing is
  recorded (#219).
- A mission killed while writing an event left a line without its end in `events.jsonl`.
  The resumed run appended its first event to that line, `read_events` then raised on the
  file, and the live viewer answered 500 to every poll. `JsonlEventWriter` now starts on a
  new line, and `read_events` and the viewer skip a line that is not JSON (#219).
- `serve_backend` stopped serving when a client sent a frame that was JSON but not an
  object. It now answers with an error, drops that client and keeps serving (#219).
- `GraphBuilder.build_graph_for_task(task, mode="factory")` raised `TypeError`: it called
  `create_factory_graph` with arguments that function no longer takes. It now passes the
  task config. `BaseTaskConfig` gains `RULES = None`, which `create_factory_graph` reads
  and only YAML-loaded configs had (#219).

## [0.9.0] - 2026-11-10

The mission runtime as a library (M8), and long_tamp on an open benchmark.

- **Write your own mission:** the mission loop, operator chat and mission UI that lived in
  the screw-assembly example are now `long_tamp.mission`, behind a `MissionDomain`
  interface (ADR-0011, ADR-0012). A template domain and a tutorial show how to plug in a
  new robot and task; the screw assembly runs on it unchanged (V3 gate 10/10).
- **Robots on another host:** a remote execution backend over TCP, gripper models beyond
  symmetric parallel jaws, grasp verification as facts, and repair from a missed grasp
  (M7's library work; its real-robot exit run is still to come).
- **RoboCerebra:** an env server, a scene exporter to URDF/SRDF, grasp handles for its
  object classes, pour, articulated objects (drawers, doors, knobs) and whole-task planning
  on `long_tamp.mission`. On the Ideal condition (10 cases × 10 seeds), row C completes
  83.0% of the tasks' key state changes by the paper's Eq. 1 and row D 81.2%, against 25.16
  for the published GT plan + OpenVLA baseline.
- **Articulated objects** in the library: anchored objects with prismatic and revolute
  joints, loaded from the task YAML.

### Added

- Articulated objects (#161): a YAML object declared `root: anchor` is loaded fixed at its
  initial pose (`PyHPPBackend.load_object(pose=...)`), and its prismatic and revolute
  joints are its configuration, with initial values under `joints:` (by name; others start
  at 0 within their limits). `YamlTaskLoader.articulated_joints` and
  `task_config.ARTICULATED_JOINTS` list them. `ManipulationTask.setup` writes them into
  `q_init` by joint rank, since pinocchio may not keep the URDF's order. Free-flyer bounds
  apply only to free-flying objects, and a phase graph locks every joint of an object
  outside the phase, not only its `root_joint`. With no contact surfaces, the factory locks
  the joints while no handle is grasped. The new `script/drawer/task_drawer.py` opens and
  closes a cabinet drawer with a Panda: grasp, `plan_loop` to slide the drawer out 15 cm,
  release, grasp, slide it shut, release (about 45 s). Its handle is at z = 0.6, approached
  0.4 rad from above. Lower, or straight on, the Panda's joint 6 runs into its limit. Tests
  in `tests/test_articulated_objects.py`; the open/close run is `slow_planning` and runs
  nightly.
- RoboCerebra open/close/turnon (#161): `HppPolicy` runs `open`, `close`, `turnon` and
  `turnoff` segments (`SegmentGoal` kind `articulated`) with the new
  `eval/robocerebra_articulated.py`. The hand grips the fixture's handle, follows the joint's
  motion (a translation along a slide, a turn about a hinge's axis) to the goal's value, then
  lets go and backs out. An open goes into the goal range by half its width, up to 4 cm or
  0.6 rad. A close pushes 2 cm or 0.1 rad past the joint's limit, then lets go where the
  push stopped. The motion is scripted on observations, like the edge pinch: HPP does not
  plan it, and nothing checks collisions or reach. The handles (`HANDLES`) are hand poses in
  the moving body's frame, per fixture class and drawer level. Of a handle's pose and its
  half turn, the grip takes the one nearer the hand, unless that one would carry the last
  wrist joint past its limit. The scene export records each joint's pivot, axis and body
  pose, and the env server's `load` reports, per articulated goal, its fixture class,
  joints and ranges (`articulations`). Ideal cases 6–9 (drawer, stove, microwave) pass in
  row A on seeds 0–2 (12 of 12). In Memory_Exploration, opening and closing the wooden and
  white cabinets' top and middle drawers pass (7 of 8). Their bottom drawer does not open
  yet: its bar is 4 cm off the table, too low for the hand upright.
- RoboCerebra fixtures in rows C and D (#161, R12–R14): the mission (row D) has an
  `actuate` capability, one step per `open`, `close` or `turnon` in an object's chain, run
  as the fixture's scripted motion; the continuous rollout (row C) runs them as row A does.
  The grip now leaves the wrist room for the door's swing: of a handle and its half turn it
  takes the one whose approach and swing both keep joint 7 within 2.75 rad, turning the
  wrist the long way round (±2π) when the short way would not, along an approach that
  interpolates through that turn. A microwave door hinged about the hand's axis stalled
  at joint 7's stop before. The record keeps the handle the grip took.
  `capture_rollout.py` records row A too. On Ideal × seeds 0–9: row A passes 713 of 760
  segments (93.8%, none unsupported), row C completes 83.0% by Eq. 1 (R10: 67.7%) and row D
  81.2% (R11: 67.9%), with 44 and 46 of 100 rollouts with every step done (26 each before);
  every fixture step passes in rows A and D and 38 of 40 in row C. The rounds also take in
  #158, #188, #190, #194 and #195. Results in `results/2026-11-03-r12-…`, `-r13-…` and
  `-r14-…`; the task catalog lists them and counts row D's `actuate` steps.
- RoboCerebra thin-rim pinch (#158): the rim sampler pinches a wall at least a pad long
  with the pads sunk by half their length first, along the wall over their whole length,
  then flush with its top as before; and the pick's close is a `settle` stage (`Stage.settle`,
  `OscTracker.grip_still`/`grip_hold`/`max_settle`) that holds past its dwell until the
  fingers have stopped (the opening changing by under 0.2 mm a step for 5 steps, at most 15
  steps more). Closing on white_bowl's 2 mm rim, the fingers travel nearly their whole stroke,
  and the lift began while they still closed on half a pad: the bowl slid out. It now picks in
  66 steps (lifted 6 cm, rotation 0.006). Rerun on all 25 classes
  (`results/2026-11-01-r3-thin-rims.json`, rack at Memory_Execution/case1, where it picks in
  107): R3 stands at 18 of 25 picked and 5 held; the plate (its edge pinch past 150 steps)
  and moka_pot (no handle plans; never a pick goal) fail. No class picked before fails; the
  close's wait adds 0 to 8 steps.
- RoboCerebra tilted grasps (#158): `add_grasp_handles` appends up to `max_tilted` (4)
  handles after the top-down ones, each top-down grasp pitched 30 and 45 degrees about its
  closing axis through the pads, the ones leaning toward the robot first. An object 21 cm in
  front of the base has no top-down grasp OSC can track without joint 4 at its stop; leaning
  the hand toward the robot unfolds the elbow. In `grasp_lift.py`, black_book and
  glazed_rim_porcelain_ramekin now pick (70 and 49 steps) and macaroni_and_cheese is held
  (lifted 10 cm, rotation 0.025; it starts in no region), where all three failed
  (`results/2026-11-01-r3-tilted-grasps.json`). R3 stands at 17 of 25 classes picked and 5
  held; rack, moka_pot and white_bowl still fail. A pick whose top-down grasp plans and
  tracks is unchanged.
- RoboCerebra edge pinch of a flat object (#188): a `pick` whose object has no handle that
  plans, and is flat (at most 3 cm thick, upright: the plate), now pushes it to the edge of
  its support region nearest the robot and pinches the overhang, fingers closing vertically,
  instead of failing (`long_tamp.eval.robocerebra_push`, `EdgePinchController`; the segment's
  `info` keeps HPP's failure under `hpp`). The push is re-seated 6 cm strokes, its goal moved
  along the edge clear of what stands in the way. Scripted from the observations, not planned:
  Ideal/case3's plate picks on 10 of 10 seeds in 513–748 steps, Ideal/case5's in 630
  (`results/2026-11-01-plate-edge-pinch.json`), past row A's 150 steps a segment.
- RoboCerebra tasks and progress (`docs/plans/robocerebra-tasks.md`): every case's task, its
  steps and the goal predicate scoring each, with each round's result per step, from the demo
  replay (R1), scene export (R2) and grasp handles and grasp-lift (R3) to the planner rounds
  R4–R11, and links to the rollout videos. The rounds not run yet are listed too, with the
  steps and cases waiting on them (R6 #161: 83 articulated steps; R7 #162: the 50 cases
  outside Ideal). Generated by `script/robocerebra/task_catalog.py`
  (`dump` in the benchmark env to `results/case-catalog.json`, then `build`); rerun `build`
  when a round's results land.
- RoboCerebra place onto an object's top (#187): an `On o x` goal whose `x` is another object
  in the scene (15 goals, all onto `rack_1`) is no longer unsupported. `object_top_region`
  builds the region from `x`'s collision geometry at its pose: within 2 cm of its origin, as
  LIBERO's object `check_ontop` wants, resting from its support under the origin up to its
  highest face. A release is also tried as held turned about the vertical, right after held
  and before turning the object on its side, and one with the fingers closing vertically (a
  rim pinch) is tried last instead of rejected (`info["fingers"]`). Row A, seed 0: Ideal
  62/71 → 64/72 supported steps (case2's frypan onto the rack, case7's frypan onto the
  stove), no step lost; Memory_Execution 1–3 (Mix 7–9 are the same scenes) put the butter
  and the mug upright onto the rack, 6/6. Rows C and D over 10 seeds per Ideal case:
  Eq. 1 61.4% → 67.7% and 64.3% → 67.9% (`2026-10-31-r10-…`, `2026-10-31-r11-…`).
- RoboCerebra mission lookahead (#186): a pick is checked against the place or pour after
  it, planned from the scene the lift leaves (`HppPolicy.plan(..., then=...)`,
  `held_export`); an object whose next step would not plan is deferred, picked last and put
  down. A step that does not plan is no longer retried, only an execution miss is.
  `evaluate.py --mission --no-lookahead` turns the check off. case7 seed 0: 3/7 → 5/7.
- RoboCerebra as a mission (#186, M11 R9, row D on Ideal): `evaluate.py --mission`
  (`long_tamp.eval.robocerebra_mission:evaluate_mission_case`) runs each rollout as one
  `long_tamp.mission` run over the case's whole goal. `RoboCerebraDomain` describes a case as
  a mission domain (pick, place, pour, regrasp and putdown by goal stage) whose world is what
  the env observes; each step's `Move` is refined by the row C policy (`HppPolicy.plan`), and
  `RoboCerebraBackend` runs it in the env. A missed step is replanned from the observed world
  (2 retries a step); an object that keeps failing or is unsupported is put down and given up
  on. The step budget is 150 × the case's steps, shared over the rollout, and a step is cut at
  150. ADR-0011 and ADR-0012 are amended: the second domain needed no protocol change. Row D
  (Ideal, 10 seeds per case): 64.3% of key state changes, 8 / 100 rollouts with every step
  done, in `script/robocerebra/results/2026-10-30-r9-ideal-hpp-mission.json`.
- RoboCerebra continuous variant (#163, M11 R8, row C on Ideal): `evaluate.py --continuous`
  (`evaluate_case(resume=False)`) runs each rollout through without `resume(k)` and records the
  paper's Eq. 1 per rollout (`completed_share`). A passed segment's controller runs on until
  its stages are done, and one that moved and is done with the segment undone is replanned
  within the segment's budget (up to 3 policy calls). `hpp_policy_continuous` plans from the
  scene as it is: it releases an object the goal does not want in the hand and picks an object
  to place or pour first. Row C (Ideal, 10 seeds per case): 61.4% of key state changes, 8 / 100
  rollouts with every step done, in
  `script/robocerebra/results/2026-10-29-r8-ideal-hpp-continuous.json`; the baseline
  comparison page leads with it.
- RoboCerebra pour action (#160, M11 R5): `SegmentPlanner.plan_pour` carries the held
  object upright over the receiver (centre first, then backed off towards the start and
  turned about the vertical) within the checker's 0.3 m reach, and tilts it 60, 45 or 30
  degrees about the TCP, about the hand's x axis first; the segment policy translates
  `pour o v` to *poured*. The receiver's top comes from its collision geometry. Row A
  (Ideal, 10 seeds per case): 170 / 170 pour segments, the supported share 71% → 93% and
  603 / 710 supported segments (84.9%), in
  `script/robocerebra/results/2026-10-29-r5-ideal-hpp-pour.json`.
- RoboCerebra R3 grasp-lift gallery (#158 AC2, work in progress):
  `script/robocerebra/gallery/` reruns `grasp_lift.py`'s pick per class with the cameras
  rendered (screenshots, and a frame at every 20 Hz control step encoded to 30 fps
  real-time video) and builds `script/robocerebra/results/r3-grasp-gallery/index.html`,
  which sets each class's recorded verdict beside the rerun's. The rerun of 2026-10-27
  matches the recorded run on all 25 classes.
- RoboCerebra rollout gallery for rows C and D: `capture_rollout.py C|D <case>...` reruns
  whole rollouts at one seed with the full runs' policy and budgets, rendering every control
  step, and `build_rollout_html.py` builds `script/robocerebra/results/rollout-gallery/`
  (a video per rollout and a keyframe at each completed subtask). Recorded at seed 0: rows
  C and D on Ideal cases 2, 7 and 8, and row C on Memory_Execution/case1.
- RoboCerebra HPP segment policy (#159, M11 R4): `long_tamp.eval.robocerebra_policy:hpp_policy`
  translates each segment's goal (`pick` → grasped, `In`/`On` → placed; `pour`, `open`,
  `turnon` and regions missing from the export reported unsupported), detects the held
  object at a resume from the finger contacts, plans in HPP on the segment's exported scene
  in a forked child process (HPP's memory is returned per segment) and tracks the TCP path
  with closed-loop `OSC_POSE` actions (`robocerebra_tracker`). Row A (Ideal, 10 seeds per
  case): 412 / 540 supported segments (76.3%), in
  `script/robocerebra/results/2026-10-25-r4-ideal-hpp.json`.
- RoboCerebra evaluator: a policy callback may return a controller `controller(obs)`,
  stepped closed loop; each segment records `steps_used`, the checker's lines and the
  policy's info. The summary counts supported-segment success, overall and per case,
  since the official resume lets a rollout succeed with failed segments.
  `evaluate.py --merge` joins results run one case and seed per process.
- RoboCerebra env server: `set_goal` scores a caller's goal instead of the case's, `step`
  returns the checker's `[Monitor]` lines, the export lists object and fixture sites
  (`basket_1_contain_region`, `flat_stove_1_cook_region`) as regions, its manifest
  reports robot contacts per object, and `regions` lists the regions an object is `in`
  by the benchmark's predicate.
- `script/robocerebra/grasp_lift.py` picks and lifts one object per R3 class under the
  benchmark's pick checker (#158 AC2): 14 of 25 classes picked and 4 more held, in
  `script/robocerebra/results/2026-10-26-r3-grasp-lift.json`. A row is `unregistrable`
  when the object starts in no region it can leave (a bottle above the table region's
  band, a basket in its own), which the checker's region rule can never count as picked;
  such a row is `held` when the object's observed rise (`lifted`) is at least 5 cm and
  its `rotation`, the checker's quaternion test, stays under the threshold.
- RoboCerebra pick planning keeps a handle only if `OSC_POSE` can track it: the tracked
  path is rolled out by IK from the observed arm, which must stay 0.05 rad inside the
  joint limits, and the lift is planned from where the rollout ends. A grasp HPP reached
  on another branch of the arm's redundancy stalled before with a joint at its stop.
- RoboCerebra grasp-handle library (#158, M11 R3): `long_tamp.eval.add_grasp_handles`
  derives object-relative Panda handles from exported collision geometry, including
  top-rim pinches for container walls. `script/robocerebra/grasp_library.py` exports
  a case-cover set and records coverage in `script/robocerebra/results/`; handles
  blocked by current scene clutter are explicitly marked for later HPP planning.
- RoboCerebra scenes in HPP (#157, M11 R2). The env server's `export_scene` op turns a
  case's MuJoCo model into an environment URDF/SRDF (the LIBERO regions as contact
  surfaces), one freeflyer URDF/SRDF per object and a manifest; `long_tamp.eval`'s
  `write_export`/`load_export`/`ExportedScene` give them as `SceneBuilder` file paths and
  configurations. `script/robocerebra/export_scene.py` checks all 60 cases against MuJoCo
  (0 collision disagreements, shapes within 1e-9 m). `SceneBuilder.load_environment` and
  `PyHPPBackend.load_environment` take an environment SRDF.
- RoboCerebra env server (#156, M11 R1). `script/robocerebra/env_server.py` serves the
  benchmark's env (a LIBERO fork on robosuite 1.4.0, Python 3.10) from its own interpreter
  over the `long_tamp.execution.remote` wire, and `long_tamp.eval.RoboCerebraClient` drives
  it: `load`, `reset`, the benchmark's mid-episode `resume`, chunked `OSC_POSE` `step`s scored
  by the benchmark's own checker, `get_state`/`set_state` with the controller goal, `render`.
  `replay_demo.py` replays a case's demo continuously and step by step and measures the drift;
  the Ideal results are in `script/robocerebra/results/`.
- `long_tamp.mission`: the `MissionDomain` interface (#131, ADR-0011). This is the
  boundary between the mission loop and one robot and task.
  - `MissionDomain` (a protocol), `BaseMissionDomain` (generic defaults: PDDL export,
    goal vocabulary, planned document, repair policy, mock backend) and `check_domain`.
  - Shared object-level goals `grasped(gripper, object)` / `placed_at(object, region)`,
    with `ObjectLevelState` deriving `grasped` from `holds`.
  - Screw assembly: `script/screw_assembly/screw_mission.py`, the reference
    implementation. It wraps `screw_domain`; the mission itself is unchanged.
  - `mypy` is in the `dev` extra, and a test type-checks both implementations against the
    protocol.
- `long_tamp.mission.MissionRunner`: the mission loop as a library (#132, ADR-0012),
  parameterised by a `MissionDomain`, a refiner and an execution backend. It runs one plan
  (`run_mission`), the repair loop (`run_with_repair`) and the supervisor
  (`run_supervised`), and plans from a goal or an instruction. The run folder, events and
  replay files are those of the screw runner.
  - New domain hooks: `world_state`, `observed_start`, `opened_config` and
    `execution_metrics`; the screw domain implements them.
  - `task_screw_assembly.py` runs on it since #134 (see Changed).
- The mission UI for any domain (#133): `python -m long_tamp.mission ui --domain
  pkg.module:factory` (or `file.py:factory`) starts the page with the 3D scene, the operator
  chat and the live plan monitor, on the domain's backend (`--backend`, default `mock`;
  `-- --backend-option KEY=VALUE` for its options). `serve` runs one mission of it.
  - `long_tamp.mission.MissionChat` and `run_chat`: the chat tools (`state`, `write_goal`,
    `set_goal`, `add_constraint`, `plan`, `run`, `explain_failure`) on any
    `MissionRunner`. Their hints and the model's instructions come from the domain's
    vocabulary, capabilities and `intro`.
  - New domain hook `scene_viewer(scene, port)` (the live 3D scene; none by default).
    `MissionScene.extras["refiner"]` is the runner's default refiner, and
    `extras["facts"]` seeds the recorded facts at the start.
  - Screw assembly: `screw_mission.py:domain` launches through it; `mission_ui.py` is now
    that launcher with MuJoCo as the default backend. `chat_tools.py` is gone, and
    `task_screw_assembly.py --chat` uses the library's chat.
- The template mission domain and the [write your own mission](docs/usage/write-your-own-mission.md)
  tutorial (#135). `long_tamp.mission.template` is one arm moving a cube and a ball between
  a table, a tray and a bin, on a kinematic scene (no HPP): `python -m long_tamp.mission ui
  --domain long_tamp.mission.template:domain` plans, runs on the mock backend and repairs
  (`:repair_demo` can't reach the tray). `tests/test_mission_template.py` runs the loop in CI.
- The M8 exit test (#136): the screw assembly passes the V3 batch gate (10/10, 0/140
  replanning blocks) and the M6 autonomy batch (0 unclean) on `long_tamp.mission`, and the
  template domain runs the whole loop, repair included, from the mission UI chat. Results in
  `script/screw_assembly/results/2026-10-18-m8-exit-*.json`.
- Guide: [run long_tamp on your robot](docs/usage/run-on-your-robot.md) (#129) — the
  execution contract, writing and serving a backend, registering a gripper model, the drift
  check and the robot side's safety duties, with the SO-101 as the worked example.
- Missed-grasp repair (#128, ADR-0010).
  - `plan_execute_repair(retry=, max_retries=)` retries a failure instead of blocking it,
    at most `max_retries` times per step; `retry_missed_grasp` retries `grasp_missed`.
    `RepairOutcome.failures` is the fact history, oldest first.
  - The supervisor's `Situation.failures` carries that history into its prompt and the
    escalation report ("Fact history").
  - `MuJoCoBackend.displace(obj, delta)` moves a free object (forwarded by
    `ProcessBackend`).
  - Screw assembly: a missed grasp opens the hand, plans from the observed
    configuration and retries the pick (`--grasp-retries`); `--inject-miss` displaces a
    part before a step to test it. A retry or a drift replans from the observed arms and
    hands, but keeps a hand that carries something, and what it carries, as planned: an
    observed driver sits where it slipped, and replanning from there put a finger inside it.
    A retry also observes the objects (`observed_config(like, objects=True)`) and moves
    one that is more than 5 mm from its planned pose; a drift replan keeps them as planned.
    A hand the backend can't open (weld grasps) starts the retry open.

- Grasp verification (#127, ADR-0009).
  - `GripperActuation` protocol for backends with a hand: `open_gripper`,
    `close_gripper(width|effort)`, `gripper_state` (a `GripperState` with the measured
    opening and effort). `ProcessBackend` and `RemoteBackend` forward it.
  - `ExpectedGrasp`, from `FingerClosureTable.expected_grasp`, judges a measured opening
    against the hand model: `holds(g, o)` or `grasp_missed(g, o)`, reported as
    `Feedback.facts`. The threshold is two `default_squeeze` past the commanded opening.
  - MuJoCo backend: with `expect` (`GripTable.expect`), contact grasps close even when the
    object isn't there, and a miss fails the command with `grasp_missed`; a missed weld
    grasp reports the fact too. `hands` enables the actuation interface.
  - A failed step's message lists its facts. `MockBackend(facts=...)` reports facts with
    its failure.
  - The screw-assembly example verifies its contact grasps (`--grasp contact`).

- Gripper models beyond symmetric parallel jaws (#126, ADR-0008).
  - `GripperModel` protocol: `GraspPlanner` and `FingerClosureTable` take any model.
  - `RotaryJawGripperModel`: one jaw swinging against a fixed one, with the pads'
    midpoint per stroke row; the planner closes about that midpoint.
  - `SO101_JAW` preset, measured from the SO-101 URDF's meshes (matches soarm_tamp's
    jaw table to 0.05 mm).
  - `register_gripper` adds a model to `PRESETS`. The Robotiq 2F-85 and Panda presets
    are unchanged.

- Remote execution over TCP (#125, ADR-0007).
  - `serve_backend(backend, port=...)` serves any execution backend next to the
    hardware, and `RemoteBackend(host, port)` drives it from the planner.
  - The wire is length-prefixed JSON frames, never pickle; paths cross as samples
    (`SampledPath.from_samples`).
  - One client at a time. The server cancels the running command when the client
    disconnects or goes silent for `timeout` seconds.
  - `RemoteBackend.spawn(factory, ...)` serves a backend from a local process, and
    `python -m long_tamp.execution.remote module:factory` serves one on a robot host.
  - The screw-assembly example takes `--remote` with `--backend mujoco`.

- The task-planning BT nodes as a library and a BehaviorTree.CPP plugin (#25).
  - Libraries: `long_tamp_bt_nodes` (call `RegisterNodes`), and `long_tamp_bt_nodes_plugin`
    (`BT_REGISTER_NODES`, so `factory.registerFromPlugin` and Nav2's `plugin_lib_names`
    work).
  - The nodes talk to a header-only `long_tamp_bt::TaskSession`, found on the root
    blackboard (`"long_tamp_session"`). A session can be embedded Python
    (`PythonTaskSession`, in `long_tamp_bt_python`), ROS 2 services, or C++.
  - The `taskplan_bt_plugin_loads` CTest loads the plugin into a stock factory and runs a
    tree against a C++ session.
  - Example: `screw_assembly_plugin` runs the screw-assembly mission (`--plan short` or
    `full`) in a stock factory that loads the plugin. Its event stream starts with the plan,
    for the viewer. `HostSession.get_plan_document()` gives a C++ host the plan, and
    `create_screw_session` takes `"plan": "full"`.

- `docs/architecture-tour.html`: an interactive architecture tour (self-contained, works
  offline) with a step-through mission walkthrough, the package import map, the recovery
  ladder and the process layout.

- `examples/behaviortree` configures on its own (`cmake -S examples/behaviortree`): the BT
  nodes, plugin and host build with a C++ compiler, CMake, Python and BehaviorTree.CPP,
  without the top-level project's HPP C++ dependencies. CI builds it this way and runs its
  HPP-free CTests (fake session, fault paths, plugin loading, event-stream parity), which no
  CI job ran before.

### Changed

- The screw-assembly example runs on `long_tamp.mission.MissionRunner` (#134, ADR-0012).
  `task_screw_assembly.py` builds a runner on `ScrewAssemblyDomain` and calls its
  `run_mission`, `run_with_repair`, `run_supervised`, `plan_from_goal` and
  `understand_instruction`; its own copy of the loop (about 800 lines) is gone. The CLI,
  the run folder and the `run_mission(task, planner, n_parts, **mission)` entry the chat
  tools call are unchanged. `scenarios.py`, `screw_bt_session.py` and `concurrency_ab.py`
  use the runner too. The runner's running state, `MissionRun`, is public, so a caller can
  refine steps outside a plan (a scenario's setup) or bind a plan it runs itself (a BT
  host).

- The spline optimizer's QP cap (`SplineGradientBased/QPMaxIterations`) is now upstream:
  hpp-core [#459](https://github.com/humanoid-path-planner/hpp-core/pull/459), released in
  hpp-core 9.1.0. Docs no longer call it a local patch. With hpp-core < 9.1.0 (including the
  9.0.2 PyPI wheels) the backend still drops the spline optimizer.

- `examples/behaviortree` uses an installed BehaviorTree.CPP release (>= 4.7, e.g.
  `ros-$ROS_DISTRO-behaviortree-cpp`) when one is found, instead of always building it from
  source. Building from source at the pinned commit remains as a fallback for machines
  with no binary package (`LONG_TAMP_FETCH_BEHAVIORTREE_CPP`, default `ON`). The BT nodes build
  and pass their tests against 4.7.0 to 4.10.0; the event logger no longer needs the
  subscription API added in 4.10. The ROS package's `behaviortree_cpp::behaviortree_cpp`
  target name is accepted as well as upstream's `BT::behaviortree_cpp`.
- The TWIN examples and tests no longer need the external `hpp_practicals` package.
  `tests/test_twin_examples.py` loads two of the repo's vendored UR10s instead of
  `package://hpp_practicals` UR5s, so it now runs (rather than skips) wherever PyHPP is
  available. The lift-ball config drops its stale `package://hpp_practicals` paths, and
  `script/twin/README.md` documents the vendored assets.
- The architecture page moved from `ARCHITECTURE.md` to `docs/architecture.md` and was
  rewritten for 0.2.0–0.8.0. It now follows one mission through the code (four questions,
  two stacks meeting at the refiner, the recovery ladder, model roles, processes) and ends
  with a module map, instead of listing modules. The README's copied diagrams follow it.
- `examples/behaviortree`: the headers are now under `include/long_tamp_bt/`, in the
  `long_tamp_bt` namespace. `PythonSession` is now `PythonTaskSession` (a `TaskSession`),
  and the host reads the session from the blackboard instead of binding it to the nodes.

### Fixed

- A RoboCerebra place carry no longer grazes an obstacle it was planned to skim (#211). HPP
  plans to contact. In row D Ideal/case2 seed 3, the frypan's carry passed the wine rack
  0.3 mm away, then the pan slipped about 1 cm in the hand, hit the rack at 25–60 N and
  stalled. A planned place carry now keeps the held object 2 cm from the environment
  (`CARRY_CLEARANCE`, a security margin on the loop edge). Its loop also plans without the
  spline optimizer, which ignores the edge's margins and pulled the path back to 2 mm. The
  pan now passes 4 cm from the rack. If a carry does not plan with the margin, it plans
  again without it. `plan_loop` takes `security_margins` and `optimizers`. Seeds 0–4 go
  from 4/5 to 5/5.
- A RoboCerebra step no longer starts at the elbow's limit after a long place (#196). The
  place's carry now runs at half the tracker's default speed (`CARRY_STEP`, a 2.5 cm
  carrot). A long fast carry built up velocity along the arm's redundant direction that
  OSC's nullspace pull did not damp, so after the hand stopped the elbow coasted on to
  joint 4's limit. In row D Ideal/case2 the frypan's insert onto the rack ended at -0.07
  rad on every seed, and the cream cheese's pick after it started at the limit. Now the
  insert ends at -0.7 to -1.2 rad, no step starts at a limit, and seeds 0–4 go from 3/5 to
  4/5. Missions use about 25% more steps (case2: 430–470 → 540–556 of 600). Seed 3 now
  fails: following its plan closely, the frypan grazes the wine rack (#211). Each
  RoboCerebra stage's end in the tracker log, and a stall, now record the arm's joints,
  and an untracked grasp's message names the pose and the joint at its limit.
- A RoboCerebra place into a region no longer puts every object at the region's center
  (#201). In row D Ideal/case9 the bowl, the pudding and the cookies all went to (0, 0) of
  the coffee table: on dev the pudding and the cookies were stacked on the bowl in seeds 2,
  4 and 9, and the pudding's place missed in seed 3. A place onto a support now finds the
  objects already resting in the region (lowest point within 3 cm of the support) and
  tries release spots that keep the held object's box 1.5 cm clear of theirs and over the
  support's face (the table region's site is a 4 m square, the table 0.7 × 1.6 m). Spots
  are tried nearest the center first, 3 cm apart, up to 12, before the old positions
  (`info["spot"]`, `info["occupants"]`). Case9 over seeds 0–9: every place onto the table
  lands on it, apart, none missed (77/110 subtasks both ways, the other misses being
  picks, which vary run to run). Row A, seed 0, the 10 Ideal cases: 72/76 segments as on dev,
  each the same.
- A RoboCerebra `OscTracker` stage that stops converging now ends (#190). It used to run
  until the step's budget was spent: case9's cookies place spent 1071 env steps in
  `retreat` in the #186 smoke run, and 150 (the cap) in `insert`/`release` in r11, seeds 0
  and 8. A stage whose carrot is not the last waypoint and whose position error has not
  dropped by 2 mm, nor its rotation error by 0.02 rad, for 30 steps is cut; the tracker
  holds the hand there, logs the stage, waypoint, error and arm joints (`"stalled": true`),
  and the mission backend reports the step as stalled. The cause in case9 was the place
  goal: all three objects go to the region's center, and the pudding and the cookies,
  released at table height inside the bowl, held the hand against it. After #194 they
  stack on the bowl instead, so the place converges but misses its goal; that is #201.
  Row A, seed 0, on case2, case3 and case9: 22/25 segments as before, each in the same
  number of env steps (two of them in 140 and 145); no stage stalled.
- A RoboCerebra place onto an object's top now releases where the object can rest
  (#194, in part). A release over the rack used to be accepted wherever it was collision
  free, so the butter was dropped on the peg tips and tumbled. Each candidate's center
  of mass, sampled from its collision boxes, must now lie at least 5 mm inside the hull
  of the points touching the face under it: the plate between the pegs first, nearest
  its center, then an object's top, widest margin first. When neither rests, the old
  collision-free release is kept (`info["rests"] == "unstable"`), since the checker counts
  `On` the moment the object touches.
- A task plan through Unified Planning (pyperplan in the container) no longer depends on
  Python's hash seed (#195). Unified Planning and pyperplan break ties between equal plans by
  iterating over sets of strings, so each process could get its own order: RoboCerebra row D
  ran case2's frypan or cream cheese first depending on `PYTHONHASHSEED`, the only change
  between runs at fixed seeds on case1, case2 and case5. `UnifiedPlanningPlanner.solve`
  now runs the engine in a child process with `PYTHONHASHSEED=0` (in process when it is
  already 0). Fast Downward was already deterministic: it reads the same PDDL text.
- A RoboCerebra segment no longer plans the robot or the target through an obstacle hidden
  behind a bystander's collision (#193). HPP reports only a configuration's first collision,
  and one between objects the segment does not move (MuJoCo leaves them a millimetre inside
  their supports; a butter wedges between a rack's pegs) was judged harmless, so a mug was
  planned through `rack_1`'s pegs. `SegmentPlanner` now drops the pairs no motion of the
  segment changes (between two such objects; the hand and the held target) and raises
  objects sunk into the environment out, up to 1 cm (`info["settled"]`). Row A, seed 0:
  Memory_Execution 1–3 14/23 → 16/23 supported steps, the mug resting on the rack in all
  three; Ideal 64/72 → 67/72. A mug released over the pegs can still tip off in row C.
- `YamlTaskLoader` passed grouped `environment_contacts` (`{env: [env/surface, ...]}`)
  to the factory as the environment names; it now passes the surfaces.
- `PANDA_HAND`'s finger pads are measured on `script/twin/assets/panda_bimanual.urdf.template`
  instead of nominal: they run from 9.0 mm behind to 9.5 mm past the TCP (before, 10 mm
  behind it). The R3 grasp-handle record is regenerated with them (251 handles).
- `add_grasp_handles` skipped the rims of RoboCerebra's bowls, whose wall boxes lean out
  ~15 degrees, leaving only side pinches into the table. Top-rim pinches now take closing
  axes tilted up to ~20 degrees, centre on the box's top face and come both ways round.
- RoboCerebra picks of an object MuJoCo left slightly sunk and tilted failed for every
  handle ("does not satisfy the leaf constraint"): HPP's grasp goals project it onto its
  placement, another leaf than the start. `plan_pick` now settles the start onto HPP's
  projection (at most 5 mm, 0.05 rad) and retries.
- `script/screw_assembly/kill_resume.py` read the part count from the first `mission`
  event, which since the web viewer (#102) is the plan event (`ScrewAssembly4`), and
  crashed after the resumed run. It now reads the root node's event (#134).

- Repair no longer runs out of memory after blocking a whole step (#168).
  - `to_pddl(blocked=...)` encodes a block as a positive `unblocked_...` predicate: the
    bindings the static preconditions allow, minus the blocked ones.
  - It keeps only the parameters that tell those bindings apart, so a 9-parameter
    `clamp_and_screw` block becomes a 2-parameter one.
  - Before, unified-planning's STRIPS compilation for pyperplan listed every grounding of
    the 9-ary negated predicate. A screw-assembly repair (`--grasp contact` after
    `screw_misaligned`) was killed with exit 137. It now gets `NoPlanFound` in about
    3 s and gives up with the failures in its summary.

## [0.8.0] - 2026-10-02

The mission UI. One page, started with one command (`mission_ui.py`), shows the 3D scene, an
operator chat and a live behavior-tree monitor of the plan.

- **Plan and run from the page:** type an instruction, see the plan the task planner builds,
  press **Start mission**, and watch it run. Every step shows what it is doing while it
  plans. The operator can skip a slow search or abort a step from the page, and a watchdog
  (the model, or a rule) acts on steps that plan too long.
- **A scene that stays live:** the 3D scene runs in its own process, so it no longer freezes
  while HPP plans, and with the MuJoCo backend it shows the simulated motion.
- **Replays:** any run, live or recorded, replays as a single self-contained HTML file.
- **AI defaults:** the model endpoint and default model come from a default env file, so no
  flags are needed.

### Added

- **Reset mission** in the mission UI (#114) starts over from the page: a fresh mission with
  an empty chat and a new run folder. The mission exits with code 75, `mission_ui.py`
  restarts it on the same ports, and the page reloads when `/api/features` reports a new
  `session`.

- A plan monitor in the viewer (#105). It shows the plan as a live behavior tree, like a BT
  monitor.
  - Levels of detail: plan steps, the compiled behavior tree, or both plus the planning phases
    and motions as they happen.
  - Layouts: top down, left to right or radial.
  - Live effects: links to the running node flow, the active node pulses, the tree glides as
    it grows, and visit-order badges show the order nodes were reached. *Follow active*
    keeps the running node in view.
  - Full screen adds a side pane with status counts, node details and history, and a log of
    status changes.
  - It sits in a tab next to the plan tree, and **Start mission** switches to it.
- The 3D scene in its own process (#106). `SceneProcess` serves the Viser scene from a child
  process built from the robot's pickled pinocchio models, so it stays live while HPP plans:
  the page answers in milliseconds instead of 15–30 s.
  - `MissionViewer(separate_process=True)`, the screw assembly's default, sends paths as
    frames and doesn't wait for them to play.
  - The MuJoCo backend streams its simulated states to the scene (`display=`), so the scene
    shows what the simulated robot does.
- Progress from a step's planning, and intervention mid-step (#108).
  - `long_tamp.execution.activity` turns what a step is doing into `progress` events: each
    lookahead round and candidate, each phase, each replan.
  - The viewer shows the latest one on the running step.
  - `ExecutionControl.request("skip")` abandons the lookahead search, and the block plans
    without a hint. `request("abort_step")` fails the step and stops the run, with the
    block's grasps rolled back.
  - Both are buttons in the viewer and `POST /api/control` actions.
- Step watchdog, `long_tamp.execution.watchdog` (#109). When a step plans past a soft limit,
  a model or a rule decides to wait, skip its search or abort it.
  - The model's decision is a checked role, and the rule decides when it can't.
  - The step is aborted at the hard limit.
  - Decisions are `watchdog` events, shown in the viewer and the chat. An operator's request
    wins.
  - The screw assembly takes `--watchdog SOFT[,HARD]`. `mission_ui.py` uses 300,900 s by
    default.
- Web mission viewer, `long_tamp.viewer` (#24). It shows the plan tree with each node's state
  (attempt k/N, skipped because its effect held, drift, paused), a Gantt timeline you can play
  and scrub, the event list and per-node details.
  - `python -m long_tamp.viewer replay <run>` writes one self-contained HTML file per run,
    with no network needed. `serve` follows a running mission.
  - `ViewerServer` serves it live and can pause, resume and stop through an
    `ExecutionControl`. The screw assembly's `--web-port` serves it next to the Viser scene.
  - Customizable: `ViewerConfig` (panels, colors, theme, metric labels, scene URL, JSON
    file) and `window.LongTamp` in your own scripts (panels, badges, metric formats, event
    hooks). See `docs/usage/viewer.md`.
- Chat panel in the web mission viewer (#90). `ChatBridge` drives the operator chat's
  `ChatSession` from the page (`POST`/`GET /api/chat`). It runs one turn at a time and shares
  the session with the terminal. Tool calls land in the event list, and a plan made in the
  chat replaces the plan tree. In the screw assembly, `--chat --web-port` puts the chat in
  the page, next to the Viser scene.
- Mission UI (#104). `script/screw_assembly/mission_ui.py` starts one page with the scene,
  the chat and the live plan monitor.
  - A plan built in the chat shows as a card with a **Start mission** button. Start runs the
    plan without the model and brings the monitor into view.
  - `ChatBridge.add_action` adds buttons that act without the model, and
    `ExecutionControl.reset()` lets a stopped chat run be started again.
- The chat shows a turn as it unfolds: each of the model's messages, then the tool calls it
  makes, as they come (`ChatSession(on_message=...)`).
- The viewer fits on one screen by default (`ViewerConfig.layout = "screen"`, areas set with
  `screen`). Each panel scrolls inside, Details and Events share a tab group, and narrow
  screens stack the panels.
- AI defaults: `configure()` falls back to `~/.config/long-tamp/ai.env`, and
  `$LONG_TAMP_GOAL_MODEL` names the default model (`default_model()`), so neither
  `--ai-env` nor `--goal-model` is needed on every command.
- Events: `plan` (opt-in, `plan_event(plan)`, carrying the IR document) and `pause` (from the
  executor, when an `ExecutionControl` holds it at a step boundary).

## [0.7.0] - 2026-10-01

Milestone M6: AI model integration (ADR-0006). Any model behind an Anthropic- or
OpenAI-compatible API works through one gateway (`long_tamp.ai`), and models act through
typed, checked roles: the grounder, the goal writer, the plan reviewer and the execution
supervisor. A model writes problems and decisions, never plans, and every proposal passes a
deterministic check. An operator can talk to the mission through gated tools (`--chat`),
and a mission can run from one instruction to the end without a human (`--instruction ...
--supervise`). Exit test: 10/10 such missions completed in MuJoCo through an injected
failure, with every decision audited. The spline path optimizer is also back on, with its QP
solve capped (needs the hpp-core patch; without it, the optimizer stays off).

### Changed

- The spline path optimizer is back on in the screw assembly, with its QP solve capped (#26).
  - `PyHPPBackend.configure_transition_planner(qp_max_iterations=N)` sets hpp-core's
    `SplineGradientBased/QPMaxIterations`, which bounds the optimizer by
    `path_optimizer_timeout` plus one capped solve. The mission uses 1000.
  - The parameter comes from a local hpp-core patch (`fix/qp-max-iterations`, see
    `docs/bugs/hpp-core-unbounded-planning-loops.md`, bug 6). With an hpp-core that lacks
    it, which includes the PyPI wheels, the backend drops the spline optimizer as before.

### Added

- The M6 exit test (#91), `script/screw_assembly/autonomy_batch.py`. Over N seeds, one
  instruction runs to the end with no human input, under the supervisor, with a part's
  clamping failure injected.
  - Each run is classified as completed, escalated cleanly (a report in its folder), or
    unclean.
  - Each run is audited: every decision is an allowed action, and every relaxed goal is a
    strict subset of the original.
  - It totals model calls and tokens per run. The gate passes with no unclean run and no
    unchecked decision.
  - Result: 10/10 missions completed with no human input, each after one goal relaxation that
    dropped only the failed part; 48 model calls, about 42k tokens. The first batch also
    showed a clean escalation.

- The operator chat (#89, ADR-0006), `long_tamp.ai.chat`. A model talks with the operator and
  acts only through gated tools.
  - Each answer is one JSON object (`say`, `actions`, `done`). Tools run in order, and their
    results go back to the model, for up to `max_steps` model calls per message.
  - A tool refuses its arguments with a reason (`ToolRejected`), which goes back to the
    model. This works on every endpoint the gateway reaches, since it needs no
    provider-specific function calling.
  - `task_screw_assembly.py --chat` reads operator messages from stdin. The tools are
    `state`, `set_goal`, `add_constraint` / `remove_constraint`, `plan` (optionally reaching
    some goal literals `first`, e.g. part 2 before part 1; the planner orders the rest),
    `run`, and `explain_failure`, plus `write_goal`, which hands an instruction to the goal
    writer role. Each is checked like the Python API, and every call is written to
    `events.jsonl` as a `tool` event. The chat model is given the domain (predicates,
    objects, notes) and moves the robot only when the operator asks it to run.
- The execution supervisor (#88, ADR-0006), `long_tamp.tasks.task_planning.supervisor`. When
  the deterministic repair loop gives up, a model decides at goal level, within limits, and
  never improvises.
  - Actions: `retry`, `relax_goal` (keep a strict subset of the original goal's literals,
    checked and reachable), `abort`, `escalate`.
  - Limits: decisions, wall-clock, model tokens, and an allowlist of actions. Past a limit,
    or without a valid decision, it escalates.
  - Abort and escalation write `escalation.json` and `escalation.md` to the run folder: what
    failed, what was tried, the decisions, the state.
  - `task_screw_assembly.py --instruction ... --supervise` runs repair loops under it.
    `run_with_repair` now also works when no first plan exists, and reports why repair
    gave up.
- Typed model roles (#87, ADR-0006), `long_tamp.ai.roles`: a model proposes, a deterministic
  checker accepts or explains, the explanation goes back to the model, for bounded rounds.
  A fallback that needs no model covers API errors, refusals, instructions it can't
  express, and rounds run out.
  - `refine(propose, check, max_rounds, fallback)` runs that loop; `ModelRole` makes a
    proposer from any gateway client. The goal writer is now one such role.
  - Grounder (`language.ground_instruction`): which scene objects an instruction refers to,
    checked against the cell. Its fallback matches names, and its result is a note for the
    goal writer.
  - Plan reviewer (`task_planning.review.review_constraints`): what an instruction rules out
    ("don't use clamp 1"), as blocked bindings for the task planner, never steps. Each
    constraint must name a real capability, parameter and object, and the planner must
    still reach the goal with it. The fallback is no constraint.
  - `task_screw_assembly.py --instruction` runs grounder, goal writer and plan reviewer on
    one client. The constraints apply to planning and to every `--replan` round.
  - An unusable answer (not JSON, cut off, malformed) costs a round, with feedback, not the
    role. Constraints are read in the shapes models write, since not every gateway enforces
    the schema.
- One gateway to AI models (#86, ADR-0006), `long_tamp.ai`.
  - Any model behind an Anthropic- or OpenAI-compatible API, named `<api>:<model>`
    (`anthropic:claude-opus-5-5`, `openai:<model>`). `make_client(model)` returns a client
    whose `complete_json(system, user, schema, role)` returns the parsed JSON answer.
  - Structured output, falling back to plain JSON mode where an endpoint refuses a schema.
    Claude on Anthropic's endpoint also gets an effort level and the refusal fallback.
  - Typed errors from either SDK (`AIAuthError`, `AIBillingError`, `AIRateLimitError`,
    `AIConnectionError`, `AIRefusalError`, `AIOutputError`, `AIRequestError`).
  - Each call becomes a `CallRecord` (role, model, tokens, seconds, error), which the mission
    writes to `events.jsonl` as `model` events.
  - Configuration: `configure()` / `load_env_file()` read env files the way a shell does
    (`--ai-env` or `LONG_TAMP_AI_ENV`). Inside a container, endpoints on `localhost` map to
    `host.docker.internal`.
  - Extras `ai-anthropic`, `ai-openai` and `ai`. Setup guide: `docs/usage/ai-models.md`.
- Goals from natural language (#22), `long_tamp.tasks.task_planning.language`. A model
  writes the goal of the planning problem, never the plan.
  - `goal_from_instruction(instruction, writer, vocabulary, reachable)` checks each written
    goal (syntax, known predicates and arities, known objects; `check_goal`), then whether
    the task planner reaches it from the current state. What fails goes back to the model,
    for up to three attempts.
  - The initial state stays the observed one; motion failures are still replanned
    deterministically, never through the model.
  - `Vocabulary.from_domain` builds what a goal may say from the capabilities' literals,
    the objects and the state, with free-text notes.
  - `ModelGoalWriter` writes goals through the gateway; `goal_writer(model)` builds one.
  - `task_screw_assembly.py --instruction "assemble part 2" --goal-model <api>:<model>
    [--ai-env FILE]` plans the written goal with the task planner (implies
    `--planner up`). `screw_domain.goal_vocabulary` describes the domain, and
    `pddl_problem(goal=...)` takes a goal other than the full mission's.

### Fixed

- Missions started together no longer crash writing the same cached URDF
  (`backends._urdf_paths`): each writer uses its own temporary file and an atomic rename.

## [0.6.0] - 2026-10-01

Milestone M5: multi-arm partial-order execution. Plans become partial orders:
`parallelize` groups steps with no ordering between them (by the resources capabilities
declare and their literals) into `parallel` lanes, which BehaviorTree.CPP gets as
`Parallel`. The executor plans a group's lanes, then runs their motions together,
merged joint by joint and collision-checked in HPP, or one after another when they can't
be merged. On identical plans, concurrent execution beats the sequential one on
wall-clock for every seed tested (5/5, 5.8% of motion time saved on the two-part screw
assembly). The BT session path is also checked on the real screw cell, in Python
nightly and through the C++ host.
### Added
- The BehaviorTree.CPP session path on the screw-assembly cell (#58).
  - `host.create_screw_session` builds a short seeded plan: pick the driver, home it while
    the left arm grasps part 1 (a `parallel` node), rack it
    (`script/screw_assembly/screw_bt_session.py`).
  - `tests/test_screw_bt_session.py` runs it through the session on the real scene, in the
    nightly. It replaces the TWIN session check, which passed or failed by chance.
  - The opt-in `taskplan_bt_screw_cell` CTest runs the compiled tree in
    `agimus_taskplan_bt`. It is the first real-scene run of BT.CPP's `Parallel` lowering,
    and it passes (131 s).
- Partial-order plans (#21, ADR-0005), `long_tamp.tasks.task_planning.partial_order`.
  - A `parallel` node in the TaskPlan IR: lanes of steps with no ordering constraint between
    them. At load time, no step of a lane may depend on another lane's.
  - `parallelize(document, registry)` rewrites runs of consecutive independent steps into
    `parallel` nodes. Steps depend on each other when they share a resource (capabilities'
    `resources` name the parameters a step holds; `ur10_left` and `ur10_left/gripper` are
    the same arm), when their literals interfere, or when a step declares neither.
  - The runner plans lanes one after another and reports each group to executors
    (`on_group`). The BehaviorTree.CPP compiler (1.2) lowers `parallel` to `Parallel`.
    Mermaid and DOT diagrams show it.
  - The screw assembly's capabilities declare their resources: each part's "right arm home"
    runs alongside the left arm's release.
- Concurrent arms (#21), `long_tamp.execution.concurrent`. With
  `PlanExecutor(concurrent=True, validate_config=...)`, a `parallel` group's steps are
  planned first, then their lanes' motions run together.
  - `merge_lanes` pairs the lanes' k-th commands into one command whose path takes each
    configuration entry from the lane that moves it. The lanes were planned one after
    another, each with the other arms still, so each lane moves only its own entries.
  - The merge is refused, and the group's motions run one after another in planning order,
    when a lane has a skill command, when two lanes move the same entry, or when
    `validate_config` (HPP's collision check) rejects a configuration along the merged
    motion.
  - The group's steps commit once all of it has run, with or without plan-ahead.
    `PlanRun.timing` counts `merged_groups` and `sequential_groups`.
  - `task_screw_assembly.py --concurrent`: independent steps run in parallel lanes. On the
    planner-ordered two-part mission, the right arm goes home while the left arm releases
    the part and grasps the next one. Motion time drops from 132 s to 115 s (seed 1).
- `script/screw_assembly/concurrency_ab.py`: the #21 exit test on identical plans. It plans a
  mission once, then runs the same motions sequentially and merged on fresh MuJoCo backends.
  On the two-part mission, seeds 1-5, concurrent execution saves 6.5-10 s of motion on
  every seed (5.8% on average), so it wins on wall-clock with planning shared.

## [0.5.0] - 2026-09-30

Milestone M4: execution in simulation. The planning scene exports to MuJoCo, and a
MuJoCo execution backend runs the planned paths under tracking control (retimed within the
joints' limits), with grasps as welds or, optionally, held by the fingers' friction. Skills
carry their own controllers (a screwing skill with a virtual screw); the executor checks
drift before each step and replans from the observed state, and can plan the next step
while the current one runs, with the simulation in its own process. The example cells now
use the vendors' own robot models (the UR10 from Universal Robots, the Robotiq 2F-85 from
PickNik), and missions can be recorded and replayed in MuJoCo's viewer. Validated with the
screw-assembly batch gate on the new models (10/10, median 913 s, source-built HPP).

### Changed

- The example cells' UR10 now comes from Universal Robots' own description package (#67).
  - Source: `UniversalRobots/Universal_Robots_ROS2_Description` at a pinned commit, vendored
    by `build_assets.py --only ur10-official` (URDF with relative mesh paths, meshes, BSD-3
    LICENSE, SOURCE.md). It replaces the Gepetto/example-robot-data export, and so brings
    UR's masses, inertias and joint limits.
  - Kinematics: `tool0` relative to `base_link` is identical (6e-10 m), and every collision
    mesh's world bounding box matches within 1 mm, so grasps and scenes are unchanged.
  - The base geometry is now on `base_link_inertia`, and the SRDF's adjacent pair follows.
- The example cells' Robotiq 2F-85 now comes from PickNik's `ros2_robotiq_gripper` (#71).
  - Source: `PickNikRobotics/ros2_robotiq_gripper` at a pinned commit, vendored by
    `build_assets.py --only robotiq-picknik` (the world link and ros2_control tags dropped;
    pad frames `robotiq_85_{left,right}_finger_pad` added on the fingertips' flat inner
    faces).
  - Joint and link names change to PickNik's: the driver is
    `robotiq_85_left_knuckle_joint` (0 open .. 0.8 closed), with five mimic joints. Configs,
    SRDF collision pairs and the example scripts follow.
  - `long_tamp.grasping.ROBOTIQ_2F85` is now this gripper, recalibrated from the merged
    URDF (84.9 mm stroke). The ros-industrial model stays available as
    `ROBOTIQ_2F85_ROS_INDUSTRIAL`.
  - `gripper_tcp` and the HPP gripper frame are unchanged. The screw assembly now closes to
    0.484 on the driver and 0.555 on a part, and `validate_closure.py` shows both pads
    touching and no other link in collision.

### Added

- Contact grasps in the MuJoCo backend (#71): `MuJoCoBackend(grasp="contact", fingers=...,
  grip=..., pads=...)`, and `task_screw_assembly.py --backend mujoco --grasp contact`.
  Welds remain the default.
  - The planner keeps the fingers open, so `grip(object, carrier)` gives the closure
    (`GripTable` builds it from a table; the mission uses the grasp planner's closures).
  - A new grasp snaps the object into place, closes the fingers for `grip_time` while the
    object still rests, then lets it go. The path runs with the fingers squeezing: they
    track the closure plus `grip_torque` towards it. A release welds the object where it is
    and opens the fingers before the path runs.
  - Physics after MuJoCo Menagerie's `robotiq_2f85`: elliptic cone, `impratio` 10,
    armature on the finger joints, stiff mimic equalities, and box pads on the fingertips
    that alone grip (a mesh fingertip touches a flat face at a point or two, and a long
    part pivots). The no-slip solver stops the creep MuJoCo's soft friction allows under a
    steady load. Unless `contacts` is on, only fingers and objects collide. The default
    `grip_torque` (15 N m) squeezes with about 95 N per pad (the 2F-85 is rated 20-235 N).
  - `slip` reports how far a gripped object moved in the hand, and gripping fingers are
    left out of `tracking_error` and `drift`. A 0.27 kg part carried through a 2 s arm
    move slips 0.4 mm (`tests/test_sim_contact_grasp.py`).
  - The screwing skill aims at the hole where its part actually is, and takes as its tool
    the carried object the approach moves (the other arm may hold the part still).
  - Known limit: execution is open loop. On the two-part mission, objects sit up to 3 mm
    from the plan in the fingers; part 1's screws go in, part 2's first misses the 2 mm
    alignment tolerance by 0.5 mm. Welds stay the default for missions.
- Replay a MuJoCo mission in MuJoCo's viewer: `MuJoCoBackend(record=folder)` saves `qpos` at
  30 frames per simulated second (one chunk per command), `task_screw_assembly.py
  --sim-record` records into the run folder, and `script/screw_assembly/view_mujoco.py` replays
  it (`mjpython` on macOS). The planning container has no display; the replay needs only
  `mujoco`.
- Drift check and planning ahead (#20), `long_tamp.execution`.
  - **Drift check.** Before a step's motion runs, `PlanExecutor` asks the backend how far
    the robot is from where the plan starts (`start_error`). Beyond
    `ExecutionPolicy.max_start_drift`, it emits a `drift` event and calls
    `on_drift(node, observe)` to replan the step from the observed configuration.
  - **Planning ahead.** With `plan_ahead=True`, step k+1 is planned while step k's motion
    runs in a worker thread. Paths are sampled to arrays first (`SampledPath`), and
    preconditions see pending effects.
  - **`ProcessBackend`.** It runs a backend in its own process, so a simulator doesn't
    share the planner's interpreter lock (in a thread, the MuJoCo motion ran 3.6 times
    slower). `PlanRun.timing` reports wall, execution, idle and drift-replan figures.
  - **MuJoCo backend.** It gains `start_error`, `observed_config` (`QposMap.inverse`) and
    `disturb`.
  - **Screw assembly.** New flags `--plan-ahead`, `--max-drift`, `--sim-speed` and
    `--inject-drift LABEL:JOINT:RAD`. The simulation runs in a `ProcessBackend`.
  - **Results.** A 0.2 rad drift before a grasp is replanned and the mission completes.
    At real-time speed, planning ahead cut a 2-part mission from 773 s to 581 s.
- Skills (#19), `long_tamp.tasks.task_planning.skills`. A `SkillSpec` declares a step that
  ends in controller-level behaviour: pre- and postconditions, failure facts, start and end
  poses. `descriptor()` turns it into a capability.
  - A `SkillCommand` is the payload a backend runs, and it is also its approach path, so
    backends without the skill play it.
  - `long_tamp.sim.ScrewDriving` is a screwing stub for the MuJoCo backend: a compliant
    approach, an alignment check, a virtual screw with force feed-forward, and a torque
    threshold. It reports `screwed(part, hole)`, `screw_misaligned` or `screw_no_contact`.
  - The screw assembly sends each screw insertion as a skill; `--hole-error` models a
    perception error.
  - `Feedback` and `ExecutionResult` carry `facts`.
  - With a backend, a step's recorded effects are written only after its motion executed
    (they used to be written when it was planned).
  - Docs: `docs/usage/skills.md`.
- MuJoCo export (#17), `long_tamp.sim.mjcf`: `export_mjcf(config, out_dir)` writes a
  task's scene as one self-contained MJCF (HPP's body and joint names, objects free at
  their initial pose, Robotiq mimic joints as equalities, COLLADA meshes converted);
  `qpos_from_pinocchio` maps an HPP configuration to MuJoCo `qpos` and `fk_mismatch`
  compares the two models' kinematics (screw-assembly cell: < 1e-7 on 60 bodies). CLI:
  `python -m long_tamp.sim.mjcf CONFIG -o OUT`. New `sim` extra (mujoco, trimesh,
  pycollada).
- MuJoCo execution backend (#18), `long_tamp.sim.MuJoCoBackend`: runs planned paths in
  the exported scene under tracking control, with the following behaviour.
  - Torque motors with PD, gains scheduled on each joint's apparent inertia plus any
    carried payload, gravity and Coriolis compensation, and net torque limited to the
    URDF effort.
  - Grasps are welds to the carrying link: a grasp snaps within 2 cm, or fails as
    "grasp missed".
  - Every path is retimed rest to rest within velocity and acceleration limits, and
    stretched until inverse dynamics fits within 80 % of effort.
  - Motion events report `tracking_error`, `drift`, `start_drift`, `object_drift`,
    `grasp_error` and `time_scale`.
  - The screw assembly runs on it with `--backend mujoco`; `--summary` adds an
    `execution` block.
  - A 2-part mission completes in simulation: 37 commands, worst tracking error
    0.015 rad, object drift 0.05 mm.
  - The export keeps the URDF velocity limits and frees mimic followers' own limits.
  - `Feedback` and `ExecutionResult` carry `metrics`, which the executor adds to
    `motion` events.

## [0.4.0] - 2026-09-29

Milestone M3: automatic task planning. Capabilities, a world state and a goal
export to PDDL; a classical planner (Fast Downward, run directly, or any Unified
Planning engine) turns the goal into a plan skeleton that becomes a validated
TaskPlan; refinement failures come back as facts (`cannot_reach`,
`ik_unreachable`, `release_infeasible`, `lookahead_failed`, `blocks`) and a
bounded loop blocks what failed and replans. The screw assembly now has real
choices (spare clamps, free part order): with an injected `cannot_reach` it
replans the part into another clamp and completes (the M3 exit test). Validated
with the screw-assembly batch gate on planner-ordered missions (10/10, median
772 s, source-built HPP).

### Added

- PDDL export (#13), `long_tamp.tasks.task_planning.pddl`: `to_pddl(descriptors,
  init, goal)` writes a domain (one action per capability with effects; wildcards
  as `exists`/`forall`) and a problem any classical planner reads, with a
  reversible renaming of names like `ur10_left/gripper`; `static_preconditions`
  bound parameters with export-only facts. `from_pddl_plan` maps a plan back to
  capability calls. `screw_domain.pddl_problem(n)` exports the screw-assembly
  mission; Fast Downward (through Unified Planning, new `planning` extra) plans
  it for 1, 2 and 4 parts and from partly done states, and every plan is checked
  step by step against long_tamp's own semantics.
- Plans from a goal (#14), `long_tamp.tasks.task_planning.skeleton`:
  `UnifiedPlanningPlanner` solves a PDDL export into a skeleton (Fast Downward,
  else pyperplan after Unified Planning compiles the problem down to STRIPS) and
  `skeleton_document` turns it into a TaskPlan document validated like a
  hand-written one. The screw assembly plans its mission from the world state
  with `--planner up`; each step's block is rebuilt from its capability and
  parameters (`screw_domain.block_for`), and `run_batch.sh` passes mission
  options through. The `planning` extra installs `up-fast-downward` only where
  it has wheels, plus `up-pyperplan`.
- Replanning around failures (#15): refinement failures report
  `cannot_reach`, `ik_unreachable`, `release_infeasible`, `lookahead_failed`
  `(gripper, handle)` and `blocks(body, body)` from a collision;
  `to_pddl(blocked=...)` rules out bindings; `repair.plan_execute_repair` plans
  from the world state, executes, blocks what failed through a policy and
  replans (bounded). Screw assembly: `--replan ROUNDS`, `--inject-failure`, and a
  failed block resets the grasp tracker to its start.
- Screw assembly with real choices (#16): `build_scene.py --clamps M` adds spare
  jig clamps that take any part's seat (the default scene is unchanged), the
  planning domain reads the (clamp, seat) choices from the scene, the goal asks
  for every part screwed in any clamp, and part order is free. With a spare
  clamp, an injected `cannot_reach` on a clamp replans the part into another one
  (the M3 exit test). Either arm driving is left to #60 (the cell is built for
  ur10_right to drive).
- `FastDownwardPlanner` runs Fast Downward (https://github.com/aibasel/downward)
  directly on the exported PDDL, with no compilation step; `default_planner`
  prefers it when an executable is found (`LONG_TAMP_FAST_DOWNWARD`, `PATH`, or
  the one bundled with `up-fast-downward`). `UnifiedPlanningPlanner("auto")`
  warns when it falls back to pyperplan, which is slow and can hang on larger
  problems.

### Changed

- CI: TWIN is no longer checked in CI. Its handover location is random and
  often infeasible (a 5 cm ball between two Panda hands), so its checks passed
  or failed by chance; the scripts and tests stay as an example to run by hand.
  `tests/test_grasp_release_screw.py`, seeded, on the screw-assembly cell, is
  the real-scene check of `grasp()` and `release()` (new `nightly-grasp-release`
  job) (#54).
- Refiner failure facts renamed for #15: `unreachable` -> `ik_unreachable`,
  `phase_failed` -> `cannot_reach` (or `release_infeasible` for a release phase).

### Fixed

- Releases recover from more failures (#54): a release now runs in up to
  `1 + _MAX_GENERATION_RETRIES` rounds, each redrawing its pregrasp from the held
  configuration (before, the pregrasp was drawn once, and the pregrasp -> free
  step only retried from the pregrasp already reached); nothing is committed
  before a round succeeds. The held configuration is projected onto the grasp's
  constraints only when the projection stays collision-free.
- TWIN: the ball's y bound widens to +-0.6 m. A dual-arm hold could leave the
  ball at y = -0.43..-0.44, and every release from there was rejected as out of
  bounds (#54).
- The screw-assembly `--run-dir` help now lists every file in the run folder.

## [0.3.0] - 2026-09-28

Milestone M2: executor contract and refiner interface. Planned motion runs on
pluggable execution backends under a supervised contract (heartbeats,
duration-scaled deadlines, BUSY retries, pause/stop/breakpoints); a Python
executor runs TaskPlans on it; refinement sits behind a `Refiner` interface that
reports failures as facts; the Python executor and the BehaviorTree.CPP host write
the same event stream; and a mission killed mid-run resumes from world state.
Validated with the screw-assembly batch gate on the executor and on the refiner
(10/10 missions each, 0 % replanning, 100 % recovery), kill-and-resume at three
kill points, and 4/4 initial-state scenarios.

### Added

- Execution contract (#8, ADR-0004), `long_tamp.execution`, ROS-free: backends
  implement a polled `start` / `poll` / `cancel` protocol with `Feedback`
  heartbeats; `run_command` supervises a command (BUSY retried with backoff,
  cancelled on heartbeat silence or past a deadline scaled by the command's
  duration and a minimum real-time factor, with the reason reported);
  `ExecutionControl` pauses, resumes, stops and sets breakpoints at step
  boundaries; `MockBackend` produces every status for tests.
- Python TaskPlan executor (#9): `PlanExecutor(session, backend).run()` plans
  each step through the session and executes the motion its capability submitted
  (`executor.submit(command)`) on the backend under `run_command`, with
  pause/stop/breakpoints at step boundaries; a failed execution fails its step.
  `run_plan` gained `before_step` / `after_step` hooks. `PathPlaybackBackend`
  plays time-parameterized paths (to a viewer or headless). Screw assembly runs on
  it, with `--backend none|mock|playback` (default: planning only).
- Refiner interface (#10, ADR-0001), `long_tamp.tasks.refiner`: a `Refiner`
  binds a `RefinementStep` (a grasp sequence, frozen arms, optional `Lookahead`)
  to geometry and returns a `Refinement`, which on failure carries ground facts
  for the task planner (`refinement_failed(step)`, `unreachable(gripper, handle)`,
  `phase_failed(...)`, `lookahead_failed(...)`). `GraspSequenceRefiner` wraps
  `run_block_with_recovery` and the phase-target lookahead; screw assembly uses it.
  `run_block_with_recovery` results gained a structured `failure` field.
- Mission event stream (#11), schema `long-tamp.events/1`
  (`docs/usage/events.md`): one JSONL event per status change of a plan node.
  `run_plan(..., on_event=)` and `PlanExecutor(..., on_event=)` emit it (the
  executor adds `motion` events with execution metrics), `JsonlEventWriter`
  writes it, and the C++ host writes the same stream with `--events <path>`.
  The compiler stamps `_ir_id` / `_ir_role` on every BT element it emits for an
  IR node (`COMPILER_VERSION` 1.1). The `taskplan_bt_events` CTest checks the host
  and the Python runner produce the same transitions. Screw assembly writes
  `events.jsonl` in its run folder. The fake host session gained a
  `"shape": "composite"` option.
- Kill-and-resume test (#12): `tests/test_kill_resume.py` SIGKILLs a mission
  mid-step and restarts it; the restarted run skips the completed steps from the
  recorded world state, redoes the interrupted one and completes.
  `script/screw_assembly/kill_resume.py` does the same on the screw-assembly mission
  (kill during or after a chosen step, then `--resume`), checked from the event
  stream. Documented as part of V4.

### Fixed

- Screw assembly: a mission killed after a part's clamp + screw block but before
  its release skipped the release on resume, ending with ur10_left still holding
  the clamped part. The `part_done` / `all_parts_done` guards now also require the
  carrying arm to have let go (the guard is labelled "partN assembled"). Found by
  the kill-and-resume check (#12).

## [0.2.0] - 2026-09-28

Milestone M1: state model and effect-based resume. Capabilities declare
preconditions and effects, plans are checked before any geometry runs, and a
mission skips work whose effect already holds in the world, so it resumes after a
restart and starts from partly done states. The screw-assembly example runs as a
TaskPlan. Validated with the screw-assembly batch gate (10/10 missions, 0 %
replanning, 100 % recovery) and 7/7 initial-state scenarios.

### Added

- Initial-state scenarios, validation level V4 (#6):
  `script/screw_assembly/scenarios.py` (4 scenarios) and `script/twin/scenarios.py`
  (3) plan part of the mission to reach a start state, then run the unchanged plan
  and check that the work already done is skipped, not planned again.
- `task_planning.runner.run_plan(session)`: runs a plan synchronously with the
  compiled BehaviorTree's semantics (sequence, fallback, retry, condition,
  transaction with the effect guard, precondition check and attempt budget);
  screw assembly and the scenarios run on it.
- Screw assembly runs as a TaskPlan (#5): `script/screw_assembly/screw_domain.py`
  declares the mission as capabilities with preconditions and effects (`holds`
  observed from the grasp tracker, `screwed` recorded in the run folder's
  `facts.json`) and one transaction per block; `task_screw_assembly.py` runs it
  step by step through a `TaskPlanningSession`. `--resume` now restores the world
  state and skips steps whose effects hold, instead of resuming from a block index.
- Plan simulation treats a transaction whose declared effects already hold as
  complete, matching the run-time effect guard, so one plan validates from any
  start state the guard can handle.
- Plan diagrams (#7): `task_planning.visualize.to_mermaid(plan)` and
  `to_dot(plan)` render a TaskPlan (fallback alternatives as dashed `else` edges,
  attempt budgets, optionally each step's grounded effects with `registry=`).
- Effect-based completion (#4, ADR-0002): with a `world_state`, a transaction
  is complete exactly when its grounded effects hold in the world. A step whose
  effect already holds is skipped without running (`effect already holds`), and
  one whose effect was undone runs again; `is_step_complete` reports the reason.
  Steps without declared effects, and sessions without a world state, keep the
  in-memory record. The TWIN sessions use the grasp tracker as their world state.
- World-state providers (#3, ADR-0002): `GraspTrackerState(planner)` reports
  observed `holds(gripper, handle)` atoms from the planner's grasp tracker
  (re-read on every call, since the planner replaces it on resume/reset); `RecordedFacts`
  holds facts no sensor shows afterwards (e.g. `screwed(part, hole)`), persisted
  atomically and reloaded on restart; `CompositeWorldState` merges sources into a
  session's `world_state=`. A session built with `recorded=` writes a step's
  grounded effects on the recorded predicates only when the step completes.
- Capability preconditions and effects (#2, ADR-0002): `CapabilityDescriptor`
  takes `preconditions=` and `effects=` as literals over the step's parameters
  (`"not holds(?gripper, _)"`, `"holds(?gripper, ?handle)"`), parsed and checked
  against `required_parameters` at construction
  (`long_tamp.tasks.task_planning.predicates`). A plan may declare an
  `initial_state`; `TaskPlan.from_dict` then simulates every branch and rejects a
  plan whose preconditions can fail, naming the step, literal and state, before
  any geometry runs. Sessions take an optional `world_state=` callable, and
  `TaskStepReady` then evaluates the step's preconditions against it. Both TWIN
  missions declare real literals and are checked this way.

- `long_tamp.grasping`: a grasp planner, separate from motion planning.
  `GraspPlanner` samples, evaluates and ranks parallel-jaw grasps on an object's
  URDF collision primitives and closes the fingers at any grasp pose, including
  hand-written SRDF handles; planned grasps export as SRDF `<handle>`s.
  `ParallelGripperModel` presets: `ROBOTIQ_2F85` (stroke and knuckle envelope
  calibrated by forward kinematics of the repo's URDF) and `PANDA_HAND`.
  `FingerClosureTable` maps each `(gripper, handle)` pair of a task YAML to the
  finger joint values to command.
- `tasks/task_planning/grasp_capability.py`: `plan_grasp`, `grasp_feasible`,
  `close_gripper`, `open_gripper` capabilities for task plans / the BT host.
- `script/grasp_planning/`: `plan_grasps.py` (rank grasps, check an object's
  handles, emit SRDF) and `validate_closure.py` (check closures against the real
  Robotiq meshes with pinocchio + coal).
- Screw-assembly batch gate: `script/screw_assembly/summarize.py --gate --baseline
  <results.json>` exits non-zero unless every mission completed, the replanning
  trigger rate is < 2 %, the recovery rate is > 95 % and the median time is
  ≤ 1.25× the baseline; `--json` records a result file in the committed schema.
- Contributor process: `CONTRIBUTING.md`, `docs/development/workflow.md` (issue →
  PR → release lifecycle, definition of done), `docs/development/validation.md`
  (validation levels V0–V4 on the screw-assembly mission), `docs/plans/roadmap.md`
  (milestones M1–M6), architecture decision records under `docs/adr/`, PR and issue
  templates, a pre-commit config mirroring the lint job, and Dependabot for actions.
- CI: a `docs` job (`mkdocs build --strict`, which now also fails on pages missing
  from the nav) and a `changelog` job on pull requests (library or example changes
  need a `CHANGELOG.md` entry unless labelled `skip-changelog`).

### Fixed

- The mission viewer played every completed block, then the whole mission again,
  in real time even with no browser connected (#35). Batch runs (which also
  started a viewer) lingered after each mission replaying it, grew to ~7 GB per
  process, and six in parallel exhausted a 16 GB container: the OOM killer took
  down running missions. Playback now happens only while a browser is connected
  (paths are still recorded for later), and `run_batch.sh` runs with `--no-viewer`.
- Joints frozen by `task.setup(freeze_joint_substrings=...)` (e.g. gripper
  fingers) were only kept frozen on idle arms: phase graphs rebuild the locked
  joints from the frozen *arms*, so the moving arm's "frozen" fingers took random
  widths in every generated configuration unless `GraspSequencePlanner` was also
  given the patterns (#28). On TWIN, a finger closing to 14.8 mm inside the 25 mm
  ball made the grasp pose collide, the cause of the long-standing flaky TWIN
  checks. `GraspSequencePlanner` now inherits the patterns `setup()` froze (pass
  `freeze_joint_substrings=[]` to opt out); this also fixes the templates and
  `interactive_grasp_sequence_builder`, which never passed them. The TWIN fingers
  are frozen fully open (0.04, clear of the ball by ≥ 15 mm; 0.025 was flush), and
  the regrasp scenario is back to `max_attempts=3`.
- The screw-assembly mission hung before its first block whenever nobody
  opened the viewer (#29). `MissionViewer` passed `open=True` to pyhpp_viser,
  which opens a browser and blocks until a client connects, which never happens
  on a headless machine; the nightly mission job timed out every run. The viewer
  now only serves the scene and prints its URL (`open_browser=True` restores the
  old behaviour), and the nightly job runs with `--no-viewer`.
- Broken links in the docs site: links from included root files (README,
  ARCHITECTURE) and from `docs/` to files outside it now use absolute GitHub URLs;
  archived legacy pages point at the pages' current locations.
- The Robotiq fingers never closed on the drill in the screw-assembly viewer:
  planned paths keep them frozen open, and native playback showed exactly that
  (pads 24 mm off the handle). `MissionViewer(closures=...)` now closes them to the
  grasp planner's width at each grasp and opens them at each release.
  `replay.py` used a fixed `finger_joint = 0.6` for every object, which put the
  pads 6.8 mm into the drill handle; it now uses the same closures (0.496 on the
  drill, 0.567 on a part's tab).

### Deprecated

- `CapabilityDescriptor(effects=("grasp_state",))`: bare state tags now belong
  in the new `writes=` field. They are moved there automatically, with a
  `DeprecationWarning`; `effects` declares literals.

## [0.1.0] - 2026-09-27

First public release, on PyPI as `long-tamp`.

### Added

- PyPI-wheel CI on pushes and pull requests, nightly one-part screw-assembly runs,
  distribution checks, and a tag-triggered trusted-publishing workflow.
- Cloud-only Claude Code SessionStart hook installing `[hpp,dev]` dependencies.

- `script/screw_assembly/`: a long-horizon, multi-arm example built from generic
  primitives. Two UR10 + Robotiq arms fasten N plates to a jig, two screws each, with a
  tool pickup, home retreats and a tool return (4 parts: 19 blocks, 31 grasp/release phases).
  Over 10 seeded 4-part runs with the cordless drill: 10/10 missions,
  0/140 blocks replanned, 13/13 failures recovered. The scene
  is generated from parameters (`build_scene.py --parts N`) and has no lineage to real
  product CAD. `run_batch.sh` / `summarize.py` run seeded batches and report replanning and
  recovery rates.
- `long_tamp.tasks.block_recovery.run_block_with_recovery()`: plans a short grasp sequence
  as one unit and escalates on failure -- in-phase redraws, then `resume_sequence()`, then
  a replan of the whole block from its entry with fresh lookahead hints (on a broken hint
  chain, an *unreachable* phase per `last_edge_failure`, or 40 failed resumes). Bounded by
  `max_replans`. `make_lookahead_hints_factory()` builds the per-attempt hints.
- `find_feasible_phase_target(verify_paths=True)`: also path-plans the candidate's own
  edges and each protected phase's edges, on a short budget (`path_check_timeout`,
  `path_check_iterations`), rejecting candidates the arms can't actually move to or that
  block a later approach.
- `long_tamp.tasks.mission_checkpoint.MissionCheckpoint`: one folder per mission run that
  is both its run log (`mission.json`: metadata and one record per block) and its resume
  point (`checkpoint.json`: next block, configuration, held grasps), rewritten atomically
  after every block. The screw-assembly runner uses it for `--run-dir` / `--resume`, and
  records the motion into the same folder for the new `replay.py` viser player.
- `configure_transition_planner(spline_optimizer=False)` drops `SplineGradientBased` from
  every edge's optimizers: its inner QP solve ignores the optimizer timeout (a run hung
  11+ minutes in one solve).
- `YamlTaskLoader` resolves relative `paths:` entries against the YAML file's folder, so
  one config works on the host and in the container.
- `configure_transition_planner(path_optimizer_timeout=...)` (default 30 s).

- `create_twin_regrasp_session`, a real-mission BT scenario (`script/twin/twin_bt_session.py`,
  `src/long_tamp/tasks/task_planning/host.py`) where a gripper grasps a handle, then a
  `fallback`/`condition` guard forces a real `release()` and re-`grasp()` of that same
  handle -- the first plan document to compile a top-level `fallback`/`condition` composed
  with nested `transaction`s, proving the compiler's `Fallback`/`retry` shapes compose
  correctly one level above a single transaction. Verified via a new compiler unit test, a
  Python session-dispatch integration test, and a new opt-in `taskplan_bt_twin_regrasp`
  CTest driving the actual compiled `agimus_taskplan_bt` binary.
  (`docs/usage/behaviortree-integration.md` §11 item 1.)
- `GraspSequencePlanner.grasp()` accepts an optional `q_hint` (a
  `find_feasible_phase_target()` candidate, or a legacy single config), forwarded to
  `_plan_phase_edges()` as a `phase_q_hints` entry -- previously only `plan_sequence()`'s
  own `phase_q_hints` plumbing supported this.
- `run_sequence()` (`src/long_tamp/tasks/sequence_orchestrator.py`) accepts
  `per_phase_frozen_arms` (remapped per-call to each `grasp()`/`release()`'s own internal
  `phase_idx=0`) and `lookahead_pairs`, which probes `find_feasible_phase_target()` against
  the next phase before committing a grasp -- reproducing, for the capability-driven path,
  the same failure-class fix `find_feasible_phase_target()` already gave `plan_sequence()`
  callers (previously wired into SpaceLab's `run_block_nonstop()` only).
- `find_feasible_phase_target()` takes `also_reachable`: further grasps a phase-N candidate
  must also leave reachable, beyond phase N+1. A grasp that fixes a part's orientation
  fixes it for every later contact on that part, so a candidate can pass the N+1 probe and
  still strand a later grasp (solver failures only, never a collision) that no retry can
  recover. `run_sequence()` exposes it as `lookahead_also_protect` (`{i: [j, ...]}` for
  entries of `lookahead_pairs`). Ported from `agimus_spacelab`, where checking the later
  grasp took a multi-arm assembly mission from stalling in 3 of 4 runs to 10/10 completions.
- `ConfigGenerator.last_edge_failure`: the most recent failed `generate_via_edge()` call's
  attempt breakdown (`solver_failed` vs `collision_invalid`), so a caller can tell a target
  that is unreachable from the current commitment from one that is merely obstructed.

### Fixed

- The PyPI (cmeel) HPP wheels import without `LD_LIBRARY_PATH`: their extension modules
  carry no RPATH, so `long_tamp.backends.pyhpp` now preloads the HPP libraries from
  `cmeel.prefix/lib` when the plain import fails on a missing shared library. Each library
  is loaded once, by soname (the wheels ship `libhpp-util.so` and `libhpp-util.so.9.0.2`
  as two copies; mapping both corrupted the heap at exit).
- URDF mesh paths are resolved at load time (`_urdf_paths.resolve_mesh_paths`), so the
  examples load outside the hpp-agimus container: relative paths against the URDF's folder,
  and absolute paths from another machine by their tail under the URDF's parent folders.
  `script/ikea_table_prototype`'s config now names its URDFs relative to itself, and
  `screw_assembly/build_scene.py` writes the drill mesh path relative (no `--repo-root`).
- `print_joint_info()` skips joints without a configuration rank (`universe`, listed by
  HPP 9.0.2's `getJointNames()`), which raised `KeyError`.
- The PyHPP backend's import error no longer says the PyPI wheels lack long_tamp's
  bindings: HPP 9.0.2 has them (the full screw-assembly mission runs on the wheels).

- The native `SIGSEGV` at the "target generated -> path planning begins" transition (and
  "Maximal number of iterations reached" failures within seconds regardless of budget).
  `Problem(device)` builds its `WeighedDistance` right after the first robot is loaded, so
  every joint loaded later had no weight and distances read uninitialized memory. NaN
  distances left the roadmap's nearest-node search empty, and `Roadmap::addNode`
  dereferenced the null node (confirmed from a core dump). The backend now rebuilds the
  problem's distance after each load that adds joints.
- Lookahead probes (`find_feasible_phase_target`) now lock and freeze joints exactly like
  the real phase, including `config_gen.set_frozen_joints()`. They inherited the previous
  phase's frozen set, so a probe could hold the very arm it needed to move and reject every
  candidate.
- A path failure to a lookahead-hinted target is retried (`_HINTED_PATH_RETRIES`, 2) before
  the target is redrawn; the redraw voids the hint chain and forces a block replan.

- `script/ikea_table_prototype/task_assemble_table.py`: `PER_PHASE_FROZEN_ARMS` froze
  `ur10_left` for phase 0 despite its own comment explaining that phase specifically needs
  `ur10_left` free (it parked in leg1's pregrasp corridor otherwise) -- the freeze was never
  actually lifted.
- `script/ikea_table_prototype/task_assemble_table.py`: the viewer started before planning
  (`task.planner.visualize(q_init)` right after setup), the same viser-thread-vs-native-RRT
  concurrency bug `script/twin/task_lift_ball.py`'s `run_task()` already documented and
  avoided. Fixed the same way (viewer now starts only after planning completes).
- Phase-graph builds raised `AttributeError` on stock `hpp-python`: `PrunedRecursionMixin`
  used `_visitedGrasps` without creating it, relying on a patched `hpp-python` fork's
  `ConstraintGraphFactory` to. The mixin now creates it itself.
- `from long_tamp import *` raised `AttributeError`: `__all__` listed `PlanningBridge`,
  `TaskBuilder` and `TaskOrchestrator`, which don't exist.
- A gripper on a free-flying tool is now resolved to whichever arm currently holds the
  tool (recursively, via the live grasp state), and arm groups may list it under several
  arms. Auto frozen-arms mode previously froze the actual carrier whenever the "other" arm
  held the tool.
- `plan_loop()` now projects a live start configuration onto the held-grasp state, as
  `plan_sequence()` already did. A start from another stack's state estimate misses the
  grasp constraint by millimetres and was rejected by the loop edge.

### Changed

- `task_config.JOINT_GROUPS` (optional) is now keyed by the same arm keywords as
  `ALL_ARM_KEYWORDS`; the planner no longer hardcodes a keyword-to-group map for
  per-phase TOPPRA joint selection, so any robot's config can use it.
- Comments, docstrings, docs and test fixtures use generic scene names instead of
  identifiers inherited from the pre-split mission.
- Per-phase planner dumps read `LONG_TAMP_CHECKPOINT_DIR`, and the video default
  `LONG_TAMP_VIDEO_OUTPUT_DIR`; the pre-split `AGIMUS_*` names are still honored.

- Target generation seeds IK with an unvalidated random draw
  (`random_config(validate=False)`). Rejection-sampling a collision-free seed, whose object
  poses were then overwritten anyway, cost millions of wasted collision checks per mission.

- `script/ikea_table_prototype/`: cleared for general use. The IKEA LACK table assembly
  example was scoped as a private, local-only prototype (its own README said it must never
  be merged into `main` or pushed to `origin`, despite already being in both) -- now the
  intended proven long-horizon example for the project, so the "local prototype only" /
  "NOT for public release" language was removed from the README and the scattered per-file
  references to it.
- `script/ikea_table_prototype/task_assemble_table.py`: `GRASP_SEQUENCE` now has all 12
  phases uncommented (was 1), and `run_task()` drives it through `run_sequence()` with
  `lookahead_pairs` on every leg's grasp -> dock pair instead of `plan_sequence()`.
  Verified the lookahead mechanism finds real, better candidates (residual 0.049 vs.
  1.6-3.9 unprotected) but a full 12-phase run hasn't landed yet -- see that file's
  module docstring `STATUS` section for the remaining gap (hint invalidation on a
  mid-phase collision retry has no retry/re-roll loop yet).

### Known issues

- The two `slow_planning` TWIN integration checks
  (`test_grasp_release_use_case_twin.py`, `test_twin_regrasp_bt_session.py`) are
  unreliable: a local ARM64 rerun hit a finger/ball collision in one and the process
  time limit in the other, although both passed in an earlier cloud run. They are
  excluded from push/PR CI and run nightly.

- `SplineGradientBased` can hang inside a single QP solve (proxsuite, uncapped iterations),
  which `PathOptimizer/timeOut` cannot interrupt; one run was stuck 11+ minutes. Worked
  around with `configure_transition_planner(spline_optimizer=False)`; a proper bound
  needs an hpp-core change. See `docs/bugs/hpp-core-unbounded-planning-loops.md`, Bug 6.

- The `f_12` pregrasp -> grasp waypoint collision documented in
  `tests/test_grasp_release_use_case_twin.py` is markedly worse than "intermittent" when it
  is the target of a release-then-regrasp cycle specifically: 100% of regrasp draws hit it
  across two independent verification runs vs. 0% of first-grasp draws in those same runs.
  `create_twin_regrasp_session`'s `grasp` capability raised `max_attempts` from 3 to 8 to
  compensate; not root-caused.
- Grasp/target-generation difficulty for a given edge is not solely a function of which
  gripper/handle pair it names -- the same `panda_right/gripper > ball/handle2` grasp plans
  in ~18s as the *second* phase of a multi-grasp sequence but failed 6/6 draws when built as
  the *only* phase of a single-gripper session. Not root-caused.

[Unreleased]: https://github.com/thanhndv212/long-tamp/compare/v0.11.0...HEAD
[0.11.0]: https://github.com/thanhndv212/long-tamp/compare/v0.10.0...v0.11.0
[0.10.0]: https://github.com/thanhndv212/long-tamp/compare/v0.9.1...v0.10.0
[0.9.1]: https://github.com/thanhndv212/long-tamp/compare/v0.9.0...v0.9.1
[0.9.0]: https://github.com/thanhndv212/long-tamp/compare/v0.8.0...v0.9.0
[0.8.0]: https://github.com/thanhndv212/long-tamp/compare/v0.7.0...v0.8.0
[0.7.0]: https://github.com/thanhndv212/long-tamp/compare/v0.6.0...v0.7.0
[0.6.0]: https://github.com/thanhndv212/long-tamp/compare/v0.5.0...v0.6.0
[0.5.0]: https://github.com/thanhndv212/long-tamp/compare/v0.4.0...v0.5.0
[0.4.0]: https://github.com/thanhndv212/long-tamp/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/thanhndv212/long-tamp/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/thanhndv212/long-tamp/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/thanhndv212/long-tamp/releases/tag/v0.1.0
