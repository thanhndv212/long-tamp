# RoboCerebra env server

[RoboCerebra](https://github.com/buaa-colalab/RoboCerebra) (NeurIPS 2025 D&B,
arXiv 2506.06677) is the long-horizon benchmark of milestone M11. It runs on a
LIBERO fork on robosuite 1.4, Python 3.10 and `numpy<2`, so it can't share
an interpreter with long_tamp. `env_server.py` serves one benchmark env from its
own Python 3.10 env, over the wire of `long_tamp.execution.remote` (length-prefixed
JSON frames, the tagged codec, no pickle). `long_tamp.eval.RoboCerebraClient` is
long_tamp's side (issue #156).

| File | Runs in | What |
|---|---|---|
| `env_server.py` | benchmark env | the server; numpy + stdlib at import, robosuite/LIBERO on `load` |
| `replay_demo.py` | long_tamp env | replays a case's demo through the client, measures drift |
| `results/` | | replay logs |
| `task_catalog.py` | both | every case's task, steps and goal predicates (`dump`, benchmark env) and each round's progress on them (`build`, any Python) into [`docs/plans/robocerebra-tasks.md`](../../docs/plans/robocerebra-tasks.md) |

## Operations

`cases()`, `load(case, model="bddl")` (builds the env: Panda, `OSC_POSE`, 20 Hz,
as the benchmark's `task_runner.py`), `reset(step=0, settle=None, restore_demo=False)`,
`resume(step)`, `step(actions)` ((7,) or (N, 7)), `check()`, `get_state()`,
`set_state(sim_state, controller=None)`, `shift_object(obj, y)` (the benchmark's
disturbance), `render(cameras=None, size=256)`, `demo()`,
`export_scene()`, `set_goal(goal)` (replaces the loaded case's goal, for example
`{"butter_1": [["pick", "butter_1"]]}` as a one-step task: the pick checker judges
only objects in the goal).
See the docstrings in `env_server.py`.

`model="bddl"` is the benchmark's scene, built from the case's BDDL. `"demo"` is the
demo's own recorded MJCF, for replays. Its `*_region` sites are copied from the BDDL
scene, because the fork's `_get_table_z_offset` puts the table regions 0.4 m higher
than in the recorded model, and with the recorded sites no `In` predicate holds.

Episodes follow the benchmark's `episode.py`:

- `reset(0)` starts from the case's init file, then 15 dummy steps settle before
  the success baseline.
- `resume(k)` is the benchmark's mid-episode resume. It sets the demo's state at the
  start of step `k`, marks earlier steps' subtasks done (`resume.py`), and skips the
  pick-quaternion check once. It doesn't reset, so the controller goal, the gripper
  command and the checker's caches carry over from the previous segment.
- `reset(k)` for `k > 0` starts a fresh episode at step `k` instead. It holds the
  current pose, or with `restore_demo=True` it restores the demo's controller and
  gripper commands. Neither is part of the sim state.

Success is the env's own stateful `_check_success(goal)`, called after every step.
The benchmark's segment schedule (150 steps a step, `switch_steps`) is the caller's
job, not the server's.

Two controller details matter for any state jump:

- `OSC_POSE` latches its orientation goal. `set_goal` changes `goal_ori` only when
  the scaled rotation delta is nonzero.
- `env.reset()` updates the controller's pose cache at the reset pose. The first
  action after a `set_state` still sees that stale pose, unless the state is applied
  with a forced controller update.

The demos were recorded with the stale cache at step 0, so `reset(0)` keeps it.
Every other jump syncs the controller.

Cameras render only on `render`, so `step` stays physics-only. With Mesa's llvmpipe,
two 256×256 cameras cost about 0.35 s. Pass `--no-render` where there is no EGL.

## Set up (the `hpp-agimus-arm64` container)

```bash
mkdir -p ~/devel/hpp/robocerebra && cd ~/devel/hpp/robocerebra
git clone https://github.com/buaa-colalab/RoboCerebra.git src
conda create -y -n robocerebra python=3.10
conda activate robocerebra
conda install -y -c conda-forge mesalib libgl-devel libegl-devel libopengl-devel
pip install --no-deps robosuite==1.4.0   # its pynput/evdev deps don't build on arm64
pip install "numpy<2" numba scipy mujoco==3.2.7 Pillow opencv-python-headless termcolor \
    bddl easydict cloudpickle gym "imageio[ffmpeg]" h5py huggingface_hub matplotlib pyyaml
pip install --no-deps -e src/LIBERO --config-settings editable_mode=compat
hf download qiukingballball/RoboCerebraBench --repo-type dataset --local-dir RoboCerebra_Bench
```

Two versions are pinned on purpose:

- **robosuite 1.4.0.** The demos were recorded with it. 1.4.1 adds a
  `robot0_link7_collision` geom to the Panda, so a demo's recorded model fails to
  load, and it changes the gripper's reset. RoboCerebra's evaluation installs
  openvla-oft's LIBERO requirements, which pin 1.4.1, so the published scores ran
  on 1.4.1 against 1.4.0 demos. 1.4.1 is fine for `model="bddl"` runs.
- **MuJoCo 3.2.7.** robosuite 1.4 fails on MuJoCo 3.16: `get_joint_qpos_addr`
  asserts on the joint-type enum.

LIBERO asks for a config path on first import. Write
`$LIBERO_CONFIG_PATH/config.yaml` yourself, pointing `benchmark_root`,
`bddl_files`, `init_states`, `datasets` and `assets` into `src/LIBERO/libero/libero`.

`env.sh` activates the env and sets the rest:

```bash
source /opt/conda/etc/profile.d/conda.sh && conda activate robocerebra
export LIBERO_CONFIG_PATH=$RC_DIR/libero_config RC_BENCH=$RC_DIR/RoboCerebra_Bench
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl EGL_PLATFORM=surfaceless
export __EGL_VENDOR_LIBRARY_DIRS=$CONDA_PREFIX/share/glvnd/egl_vendor.d
export LD_LIBRARY_PATH=$CONDA_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
```

## Run

Serve a case, from the benchmark env:

```bash
python script/robocerebra/env_server.py --bench $RC_BENCH --port 7071
```

Drive it from long_tamp:

```python
from long_tamp.eval import RoboCerebraClient

with RoboCerebraClient(port=7071) as env:
    info = env.load("Ideal/case1")
    env.reset(step=0)
    result = env.step(actions)            # (N, 7) OSC_POSE
    result["total_completed"], result["all_done"]
```

`RoboCerebraClient.spawn(command)` starts the server itself. `replay_demo.py`
shows how, unsetting the HPP env's `PYTHONPATH` and `LD_LIBRARY_PATH` first so
they don't shadow the benchmark env's numpy:

```bash
python script/robocerebra/replay_demo.py Ideal --out script/robocerebra/results/<date>-r1-replay-ideal-demo.json
```

It takes cases (`Ideal/case1`), task types (`Ideal`) or `all`.

## Segmented policy evaluation

`long_tamp.eval.evaluate_cases` and `evaluate.py` provide the rollout harness
for planner policies. A policy callback receives `(env, case_info, segment,
step_limit)` and returns an `(N, 7)` array of normalized `OSC_POSE` actions, or a
controller `controller(obs) -> (7,)` stepped closed loop from each observation
(its `info` dict is recorded with the segment).
The harness seeds each reset, caps each segment at 150 actions by default,
checks the benchmark goal after every action, and enters later segments with
the benchmark's official `resume(k)` operation. It records the seed, action
count and success for each segment and rollout, plus success rate per case.

```bash
python script/robocerebra/evaluate.py Ideal/case1 \
    --policy my_policy:act_segment --rollouts 10 --seed 100 \
    --out results/ideal-policy.json
```

The summary adds segment-level counts next to the per-case rollout success
rate: `resume(k)` marks earlier steps done, so a rollout can "succeed" with
failed segments. `supported_segment_success_rate` counts the segments whose
predicates registered within their budget, leaving out the ones the policy
reported as `unsupported` (`supported_segment_success_by_case` per case);
`mean_steps_used_on_success` is against the budget.

`--continuous` runs each rollout through without `resume(k)` (row C), with
`long_tamp.eval.robocerebra_policy:hpp_policy_continuous`; the summary's
`completed_share` is the paper's Eq. 1.

`--mission` (row D) hands each rollout's whole goal to `long_tamp.mission`:
`long_tamp.eval.robocerebra_mission:evaluate_mission_case` describes the case as
a mission domain and runs it with `MissionRunner.run_with_repair` in the env,
with a step budget of 150 × the case's steps shared over the rollout.

Long runs can be split, one case and seed per process run in parallel, and
joined:

```bash
python script/robocerebra/evaluate.py --merge parts/*.json --out results/ideal-policy.json
```

The callback is the policy boundary: the harness does not substitute recorded
demo actions for a planner. A completed benchmark result must use a callback
that plans and executes the goal predicates through the project MissionRunner
and report the resulting per-case rollout artifact.

## Replay results

`results/2026-10-17-r1-replay-ideal-demo.json`: the 10 Ideal cases, `model="demo"`,
robosuite 1.4.0, arm64 container (llvmpipe, no rendering).

| Case | Recorded | Continuous | Max drift eef / object (m) | Steps/s | Resume: steps done, max end drift eef / object (m) | Fresh | Fresh, demo restored |
|---|---|---|---|---|---|---|---|
| 1 | 4/6 | 4/6 | 0.0017 / 0.0017 | 181 | 3/6, 0.0002 / 0.0083 | 3/6 | 3/6 |
| 2 | 1/4 | 1/4 | 0.0066 / 0.0083 | 134 | 1/4, 0.0032 / 0.0012 | 1/4 | 1/4 |
| 3 | 8/10 | 8/10 | 0.0064 / 0.0059 | 142 | 9/10, 0.0005 / 0.0007 | 8/10 | 9/10 |
| 4 | 4/6 | 4/6 | 0.0005 / 0.0005 | 120 | 4/6, 0.0005 / 0.0005 | 4/6 | 4/6 |
| 5 | 6/6 | 6/6 | 0.0005 / 0.0005 | 163 | 6/6, 0.0026 / 0.0027 | 5/6 | 6/6 |
| 6 | 6/6 | 6/6 | 0.0005 / 0.0005 | 152 | 6/6, 0.0004 / 0.0004 | 6/6 | 6/6 |
| 7 | 3/7 | 3/7 | 0.0146 / 0.0110 | 125 | 4/7, 0.0005 / 0.0005 | 4/7 | 4/7 |
| 8 | 7/7 | 7/7 | 0.0005 / 0.0004 | 104 | 7/7, 0.0005 / 0.0005 | 7/7 | 7/7 |
| 9 | 7/11 | 7/11 | 0.0447 / 0.0035 | 167 | 9/11, 0.0004 / 0.0008 | 7/11 | 9/11 |
| 10 | 10/13 | 10/13 | 0.0026 / 0.0048 | 100 | 10/13, 0.0004 / 0.0004 | 8/13 | 10/13 |
| **All** | **56/76** | **56/76** | | | **59/76** | **53/76** | **59/76** |

"Recorded" and "Continuous" count subtasks of the case's goal. The resume columns
count benchmark steps whose expected subtasks complete within their own span.

- **The replay reproduces the demo.** The continuous replay scores exactly what the
  recorded states score, in every case. Objects stay within 1.1 cm of the recorded
  states. The worst end-effector drift is 4.5 cm, on case 9.
- **Resumes are faithful.** The benchmark's `resume(k)` ends each step within 3.2 mm
  of the demo, and so does a fresh episode that restores the demo's controller and
  gripper. A fresh episode that only holds the pose drifts much further, up to 1.1 m
  for an object on case 2: the latched orientation goal and the gripper command
  matter.
- **The demos don't fully meet their own goals.** They complete only 56 of 76 goal
  subtasks (case 1: popcorn not `In` right_side, butter not `In` left_side, even on
  the recorded states). Some step annotations also lag the demo. On case 1, the
  butter pick of step 4 registers at demo step 2088, inside step 5's span. So
  replaying the demo isn't a 100 % oracle. Compare planners against the 56/76
  ceiling, or against `goal.json` with the dataset caveat.

## Scene export (R2)

`export_scene()` turns the loaded case's compiled MuJoCo model into a scene HPP loads
(`scene_export.py`, #157):

- the static fixtures as one environment model, `environment.urdf`, whose
  `environment.srdf` holds each LIBERO `*_region` site as a contact surface on the geom
  that supports it;
- each movable object as its own freeflyer model, `objects/<name>.urdf|srdf`, with a
  `bottom` contact;
- a manifest: object poses, the robot base pose, links and joints, the regions (with a
  `reason` when one has no support), the articulated joints, every exported shape's
  pose under its pinocchio name, and MuJoCo's contacts.

```python
from long_tamp.eval import RoboCerebraClient, write_export

scene = write_export(client.export_scene(), "out/Ideal_case1")
scene.file_paths()            # SceneBuilder.FILE_PATHS entries, environment + objects
scene.contacts                # the environment contact surfaces
scene.object_config("butter_1")
scene.robot_pose()            # where to put the Panda
```

`export_scene.py` exports cases, loads each in HPP and compares it with MuJoCo:

```bash
python script/robocerebra/export_scene.py all --plan \
    --results script/robocerebra/results/2026-10-18-r2-scene-export.json
```

It runs in the HPP environment and starts the env server itself. `--plan` also plans one
free arm motion per layout.

`results/2026-10-18-r2-scene-export.json`, all 60 cases:

| Check | Result |
|---|---|
| Distinct layouts (sets of fixtures) | 13 |
| Load errors, missing shapes, missing contact surfaces | 0 |
| Shape pose error, max | 8.9e-10 m, 1.4e-5 rad |
| Arm link pose error, max (link0..7) | 1.1e-5 m, 1.1e-4 rad |
| Finger frame offset, max | 6.5 mm |
| Collision disagreements with MuJoCo | 0 |
| Resting contacts (HPP distance ≤ 0) / near pairs (< 1 mm) | 892 / 278 |
| Contact distance error, max | 1.1e-4 m |
| Robot clearance at the start, min | 68 mm |
| Free-space plans | 13/13 |

- **A disagreement** is a pair HPP sees penetrating by more than 1 mm with no MuJoCo
  contact, or a MuJoCo contact HPP sees more than 1 mm apart.
- **Resting objects touch.** MuJoCo settles objects about 0.015 mm into their support,
  so HPP sees them in collision at the start. R3 has to treat these pairs as contacts
  (the object's placement), not as collisions.
- **The fingers** sit 6.5 mm off: robosuite's finger frames and the Panda URDF's
  differ by that offset. The arm links match.
- **Not every region is a support surface.** `white_storage_box_1_left_side|right_side`
  (6 cases each), `bowl_drainer_1_left|right_region` (6 each), `basket_1_contain_region`
  (3) and `wine_rack_1_top_region` (3) are vertical slabs, not horizontal footprints, so
  they have no contact. Case 1's two failed `In` subtasks of the demo are on the storage
  box sides. Placing into these needs a different model than a support contact.
- **Articulated joints** (drawers, doors) are exported in the manifest but locked at their
  current value in the environment model.
- The issue counts 15 layouts. The 60 cases have 13 distinct sets of fixtures.

## Grasp handle coverage (R3, #158)

`grasp_library.py` exports a class-covering set of cases and writes Panda handle
frames into each object's SRDF. The recorded run is
`results/2026-10-25-r3-grasp-handles.json`: 8 cases, 46 objects, 25 classes,
251 handles, and no missing classes. It includes a top-rim sampler for thin
container walls. The report marks handles whose approach was blocked by the
current scene as `requires_scene_planning`; those are object-level candidates,
not proven executable grasps.

`grasp_lift.py` checks them in the benchmark env (AC2): per class, its example
case is reset with the goal `pick <instance>`, the HPP segment policy (below)
plans a grasp and lift, and `OSC_POSE` tracks it until the pick checker passes
or 150 steps run out. The recorded run is
`results/2026-10-26-r3-grasp-lift.json`: **14 of 25 classes picked**
(akita_black_bowl, alphabet_soup, bbq_sauce, butter, chefmate_8_frypan,
chocolate_pudding, cookies, cream_cheese, popcorn, red_coffee_mug,
tomato_sauce, white_yellow_mug, wine_bottle, wooden_tray; 42 to 107 steps),
and **4 more held** (below): 18 of 25 grasped and lifted without failing the
checker's rotation test. Some run at another instance than the inventory's
example (`--at`): akita_black_bowl, butter and white_bowl in Ideal/case7, the
frypan in Ideal/case4 (in case10 none of its handles plans; that attempt is
kept under `attempts`).

Every row records the object's pose from the observations: `lifted`, how much
higher it ended than it started, and `rotation`, the checker's own test (the
change of its quaternion over 40 steps, failing above 0.1) at its worst over
the rollout. The checker counts a pick when the object goes from some region
to none, not by height. Each row records the regions the object starts in
(`start_regions`); one that starts in none, or in its own (the basket's contain
region travels with it), is `unregistrable`: lifting it cannot register. Such
a row is `held` when the object rose at least 5 cm with `rotation` under the
threshold: the grasp and lift worked, as far as the benchmark can tell without
its region test. The bottles' origins sit just above the table region's band
(z < 0.477 m): basket, ketchup, milk and orange_juice are held, lifted 9 to 10
cm with `rotation` at most 0.034. bbq_sauce, 2 mm above the band, registered
while the closing fingers pressed it into the band and out again, before any
lift. Screenshots and a real-time video of every class are in
[`results/r3-grasp-gallery/`](results/r3-grasp-gallery/index.html) (work in progress, rebuilt
with [`gallery/`](gallery/README.md)). The 7 failures, and what changed since:

| Failure | Classes | Since |
| --- | --- | --- |
| no handle plans in the scene | black_book, plate, rack | plate: edge pinch (#188), picked in 630 steps; black_book: tilted grasp, picked in 70; rack: picked in 107 at Memory_Execution/case1 (below) |
| every grasp needs a joint at its limit under OSC | glazed_rim_porcelain_ramekin, macaroni_and_cheese | tilted grasp: the ramekin picked in 49 steps, the macaroni box held (lifted 10 cm, `rotation` 0.025) |
| grasped, lift does not plan | moka_pot (also unregistrable) | straight reach on a spread tilted grasp: held, lifted 10 cm (below) |
| fingers close on air short of the rim; the bowl never moves (in case4 it lifted but tilted 0.25) | white_bowl | sunk rim pinch, close until the fingers stop: picked in 66 (below) |

Rerun on all 25 classes with every change in, seed 0
(`results/2026-12-26-r3-direct-reach.json`, the run the gallery and the task catalog now
record): **19 of 25 are picked and 6 held**, so every class is grasped and lifted. Two
things to know when reading that number: the six held classes cannot register with the
checker (above), and the plate has 800 steps, not 150 (each row's `step_limit`); its edge
pinch picks in 630 and still fails at 150. The run before
(`results/2026-11-01-r3-thin-rims.json`) had 18 picked and 5 held, with the plate at 150
steps and moka_pot without a plan. No class picked or held before fails.

**Tilted grasps.** black_book, the ramekin, the macaroni box and moka_pot all start
21 cm in front of the robot's base (x ≈ −0.30 m, the base at −0.51). From the start
posture, IK pose by pose (what `_tracked` checks) reaches no top-down grasp there at
any yaw without joint 4 at its stop; leaning the hand 30 degrees or more toward the
robot, it reaches over a hundred orientations. `add_grasp_handles` now appends up to
`max_tilted` (4) handles after the top-down ones: each top-down grasp pitched 30 and 45
degrees both ways about its closing axis through the pads, the pads on the same
contacts, the ones leaning toward the robot first. They come after the top-down
handles, so a class whose top-down grasp plans and tracks picks as before (none of the
18 used the at-limit fallback). Rerun on the four classes
(`results/2026-11-01-r3-tilted-grasps.json`): black_book and the ramekin pick on their
first tilted handle, the macaroni box on its second; moka_pot's tilted handles did not
plan either.

**Straight reach.** moka_pot failed for two reasons. HPP draws each pregrasp from random
arm configurations, and this close to the base most of them fold the forearm into the
shoulder, so it gave up on handles the arm reaches from where it stands. And the four
tilted handles all leaned the same way, one the start posture cannot track. So
`add_grasp_handles` appends up to `max_spread` (4) more handles, the best of each lean
the first four leave out (`direct` in their rows), and when HPP plans no handle OSC can
track, the pick moves the hand straight to a handle's pregrasp and then along its
approach, by IK pose by pose from the start posture. HPP checks each of those
configurations, 1 cm apart, for collisions; it does not plan the path. moka_pot is held
in both scenes tried, Memory_Execution/case9 and Ideal/case2, lifted 10 cm with
`rotation` at most 0.042. The macaroni box takes this way too, on the handle it had
before. The reach comes last, after every HPP handle has failed, so it is slow to get to:
planning took 180 to 496 s for moka_pot with other runs going on the same machine.

OSC moves the arm toward each hand pose by the shortest joint motion, so it
does not follow HPP's joint path: from the start posture it stays on another
branch of the arm's redundancy, where the same hand pose can need a joint past
its limit. Before, the arm then stalled 4 to 8 cm short with the joint at its
stop (wooden_tray's wrist). The pick now rolls OSC out by IK pose by pose along
the tracked path and takes a handle whose rollout stays 0.05 rad inside the
limits, planning the lift from where the rollout ends. The ramekin and the
macaroni box sit 20 cm in front of the robot's base, where every top-down
approach folds the elbow to its stop on the start branch; HPP reaches them only
with the shoulder and upper arm twisted (j1 and j3 near ±1.5), a branch
`OSC_POSE` actions cannot move the arm to. A tilted grasp (above) reaches them
on the start branch.

The bowls plan because the rim sampler takes walls leaning up to ~20 degrees
(theirs lean 15), and white_bowl because the pick settles a start MuJoCo
left 0.13 mm off HPP's placement (`settled`). The plate's rim is a near-flat
slab no top-down pinch reaches without the hand in the table.

**Thin rims.** white_bowl's wall is 2 mm thick. A top-rim pinch put the pads' centre
on the rim's top face, so half of each 18.5 mm pad hung above it, and the close
ended on its 9-step dwell while the fingers, travelling nearly their whole stroke
onto so thin a wall, were still closing: the lift slid the bowl out (lifted 0). The
rim sampler now pinches a wall at least a pad long sunk by half a pad first (the pads
along the wall over their whole length; flush with the top after), and the pick's
close is a `settle` stage: it holds past its dwell until the finger opening has
changed by under 0.2 mm a step for 5 steps (at most 15 steps more). white_bowl picks
in 66 steps (lifted 6 cm, `rotation` 0.006).

The rack is only ever a place target in the benchmark ("on X rack_1"). At Ideal/case2,
0.85 m from the base, none of its handles plans; at Memory_Execution/case1 (and case2,
case3, Mix/case7–9), 0.75 m out, it picks in 107 steps, the run's example (`--at`).
moka_pot is never a pick goal either: every instance stands 21 cm in front of the base,
where its top-down grasps need joint 4 at its stop; the straight reach (above) holds it.

The plate picks since #188 by an edge pinch instead
(`long_tamp.eval.robocerebra_push`). When no handle of a flat object (at
most 3 cm thick, upright) plans, the pick pushes it to the edge of its
support region nearest the robot's base, then pinches the part that hangs
over: the hand comes in sideways along the edge, fingers closing vertically
on the rim, and lifts. The push is short strokes, 6 cm each, the closed
fingertips 2.2 cm above the table and re-seated behind the far rim after
each one: on one long push they ride over the plate's few-mm rim. Its goal
is 2.5 cm past the edge, moved along the edge 7, 14 or 21 cm either way
until the sweep clears every object low enough to hit the plate (the moka
pot in case3; its handle passes above) and the hand's way in clears
everything below 15 cm. Both are scripted from the observations, not
planned by HPP. `results/2026-11-01-plate-edge-pinch.json`: Ideal/case3
picked on 10 of 10 seeds, 5 strokes, 513 to 594 steps (seed 3: 748),
and Ideal/case5 (the coffee table) at seed 0 in 630. That is past R3's 150
steps and row A's 150 a segment; the rows sharing a budget over the rollout
(C, D) can afford it. The checker's rotation test passes at the pick
though the plate turns more than that while it is pushed (worst 0.24 to
0.27 over the rollout).

Run it in the HPP environment with the benchmark server available:

```bash
python script/robocerebra/grasp_library.py --cases-file /path/to/r3-cases.txt
```

## HPP segment policy (R4, #159)

`long_tamp.eval.robocerebra_policy:hpp_policy` plans each segment in HPP on the
scene exported at the segment's start and tracks the plan with `OSC_POSE`:

```bash
python script/robocerebra/evaluate.py Ideal/case1 --rollouts 10 \
    --policy long_tamp.eval.robocerebra_policy:hpp_policy --out results/ideal-hpp.json
```

- Goals: `pick o` becomes *grasped* (the first R3 handle that plans, then a
  straight lift; a flat object none of whose handles plans is pushed to the
  table's edge and pinched there instead, #188); `In o r` / `On o r` become *placed* (carry the held object into
  `r`'s box and release); `pour o v` becomes *poured* (below). `open`, `close`
  and `turnon` are rejected as unsupported, as is a region or object the
  exported scene lacks; the segment then holds still with the gripper closed.
- `On o x` over an object (#187; all 15 in the benchmark are onto `rack_1`:
  the frypan in case2 of Ideal, Observation_Mismatching and Random_Disturbance,
  the butter and the mug in Memory_Execution 1–3 and Mix 7–9). LIBERO's object
  `check_ontop` passes when the two touch, `o`'s origin is no lower than
  `x`'s and within 3 cm of it across. The place goes to a region made from
  `x`'s collision geometry at the segment start (`object_top_region`): a
  2 cm square about its origin, resting on the highest face under that origin
  (the rack's plate, between its pegs) or, for an object too wide to go
  between, up to its highest face (the pegs' tops). The demo's own place
  never registers: it leaves the frypan on the pegs 4.6 cm off the rack's
  origin. The frypan is held by a rim pinch, fingers above and below, and
  the rack is 0.85 m out: the place tries the hand as it holds the object
  turned about the vertical (the hand on the near side) right after `held`,
  before turning it on its side, and a release with the fingers closing
  vertically after all the others. case2 step 3 then releases at `held/180`
  within 0.5 cm of the origin. In Memory_Execution 1–3 (row A, seed 0; Mix
  7–9 are the same scenes) the butter goes on the plate as held, and the mug,
  with `held` out of reach, upright at `held/90` or `held/180`: 3/3 each.
  Tried after the side approaches, the mug was released on its side and
  rolled off the pegs in two of the three.
- A place into a region that already holds objects (#201; the coffee table in
  Ideal/case9 gets the bowl, the pudding and the cookies) releases clear of them.
  The objects resting on the region's support (lowest point within 3 cm of it)
  are its occupants, each with the xy box of its collision geometry
  (`region_occupants`). The release spots (`free_spots`) keep the held object's
  own box 1.5 cm clear of every occupant and over the support's face (LIBERO's
  table region is a 4 m square, the table 0.7 × 1.6 m). They are tried nearest
  the region's center first, 3 cm apart, at most 12, the center itself first
  when it is free. Only then come the old positions, which may stack on an
  occupant (`info["spot"]`: "free" or "occupied"; `info["occupants"]` has the
  boxes).
- A place's carry runs at half the tracker's default speed (#196): its carrot is
  `CARRY_STEP` = 2.5 cm ahead, not 5 cm. On a long fast carry the arm builds
  up velocity along its redundant direction, which OSC's weak nullspace pull
  does not damp. After the hand stops, the elbow coasts on to joint 4's
  limit (-0.07 rad). In Ideal/case2 the frypan's insert onto the rack ended
  there on every seed, and the cream cheese's pick then started at the limit.
  With the slow carry the insert ends at -0.7 to -1.2 rad, and seeds 0–4 go
  from 3/5 to 4/5. Missions use about 25% more steps (case2: 430–470 → 540–556
  of 600). Seed 3 then fails: following the plan closely, the frypan grazes
  the wine rack, which dev's faster tracking cut past; that is a planning
  problem of its own (#211).
- A planned place carry keeps the held object `CARRY_CLEARANCE` = 2 cm from
  the environment (#211). HPP checks each configuration for contact and nothing
  more, so a plan may pass an obstacle by a fraction of a millimetre, and the
  object then slips in the hand by about a centimetre and OSC lags the plan.
  In Ideal/case2 seed 3 the frypan's carry was planned 0.3 mm past the wine
  rack; the pan hit it at 25–60 N and stalled. The carry's loop edge now has a
  security margin between the target's joint and `universe`, and plans
  without the spline optimizer: that optimizer validates with the problem's
  checks rather than the edge's, ignores the margin, and pulled the path back
  to 2 mm. With both changes the carry passes the rack 4 cm away. A carry that
  does not plan with the margin (an end within 2 cm of the environment) plans
  again without it (`info["clearance"]` is then `None`). Seeds 0–4: 4/5 → 5/5;
  seed 3's place takes about 3 s more to plan.
- Pour (R5, #160). LIBERO's checker passes a pour when, within its last 40
  steps, the two objects' origins came within 0.3 m and the poured object's
  quaternion moved by more than 0.1 (0.2 in some scene classes); nothing
  needs to fall out. Every pour in the benchmark follows the pick of the
  same object, so the resume starts it in the hand, as a place does. The
  plan carries it upright over the receiver (its center first, then backed
  off towards the start, turned about the vertical where a leaning grasp is
  out of reach unturned), tilts the hand 60, 45 or 30 degrees (2 sin(a/4) =
  0.52 to 0.26 on the checker's measure) and turns it back. The tilt is about
  the hand's x axis first, across the fingers' closing direction, so gravity
  twists the object against both finger pads rather than about the line
  between them. If no carry plans and the object starts within 0.25 m of
  the receiver, it tilts in place. Many goals the instructions call "place
  X into the bowl" are `pour` predicates in `goal.json`.
- Each segment is planned in a forked child process (`HppPolicy(isolate=True)`,
  the default): HPP keeps native memory from every problem it builds, and a
  13-segment case10 rollout in one process ran out of memory.
- The held object at a resume is the one both fingers touch (`robot_contacts`).
- `OSC_POSE` tracks TCP poses, not joints, and HPP's configs can sit on another
  IK branch than the robot's, so transits are shortcut along straight TCP lines
  checked by IK seeded from the start. Resting objects sink about 1 mm into their
  support in MuJoCo; a pick raises the target out of it before planning.
- Each segment record has `steps_used` against the 150-step budget, the
  checker's printed lines (`monitor`) and the plan's `policy` info (stages,
  handle, rejected place orientations, planning errors).

### Row A: Ideal, HPP segment policy

`results/2026-10-29-r5-ideal-hpp-pour.json` (with pour, R5): the 10 Ideal cases
× seeds 0–9, one (case, seed) per process, three in parallel, merged with
`--merge`. Every segment starts from the official `resume(k)` state and has 150
steps. The R4 column is `results/2026-10-25-r4-ideal-hpp.json`, the same
protocol before pour.

| | R4 | R5 (pour) |
| --- | --- | --- |
| segments | 760 (220 unsupported) | 760 (50 unsupported) |
| supported share | 71.1% | 93.4% |
| **supported segments passed** | **412 / 540 (76.3%)** | **603 / 710 (84.9%)** |
| all segments passed | 412 / 760 (54.2%) | 603 / 760 (79.3%) |
| pour segments passed | – | 170 / 170 |
| mean steps used, passed segments | 63.2 of 150 | 59.0 of 150 |

| Case | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| supported segments passed, R4 | 56/60 | 21/30 | 50/70 | 30/40 | 40/40 | 31/40 | 24/40 | 40/40 | 60/80 | 60/100 |
| supported segments passed, R5 | 57/60 | 30/30 | 80/100 | 50/60 | 60/60 | 42/50 | 44/60 | 60/60 | 90/100 | 90/130 |
| rollout success, R4 | 0.9 | 0 | 0 | 0 | 1.0 | 1.0 | 0 | 0 | 1.0 | 1.0 |
| rollout success, R5 | 0.9 | 0 | 1.0 | 0 | 1.0 | 1.0 | 0 | 1.0 | 1.0 | 1.0 |

Rollout success, the benchmark's metric, is not a measure of this policy: the
resume marks earlier steps done and puts the object in the hand, so case3 and
case10 succeed on every seed with a fifth or more of their segments failed.
case2 passes every supported segment and still fails every seed, on its
unsupported one. The 50 unsupported segments are `open` (case6, case8, case9),
`turnon` (case7) and case2's `rack_1` region, missing from the export.

Every pour passes, in 42.9 steps on average and 76 at most (the checker's
40-step window fills at 38–39): all tilt about the hand's x axis after a
straight carry. The pour pose clears the receiver's top measured from its
collision geometry; an earlier run that took it from the manifest's bottom
face, mirrored through the origin, aimed bowls and the frypan 3–14 cm low,
and case10's tomato sauce clipped a mug on the way down on 8 seeds.

The failures are the same segment on every seed, mostly:

| Segment | Seeds failed | Cause |
| --- | --- | --- |
| case3 0, pick plate | 10 | no handle of the plate plans (edge pinch since, #188) |
| case3 1, plate onto the table | 10 | no release pose in the region |
| case4 5, frypan into the cabinet top | 10 | the held start collides (hand and frypan) |
| case7 6, frypan onto the stove | 10 | no release pose in the region |
| case9 9, pick white_bowl | 10 | planned, not picked (fails in the lift) |
| case10 4, 7, 10, carry to the table | 10 each | the carry to the crowded table does not plan |
| case10 5, pick bbq_sauce | 10 | planned, not picked (fails in the lift) |
| case6 1, pick butter | 6 | no handle plans |
| case7 5, pick frypan | 6 | planned, but the 1.1 m transit uses most of the budget |
| case6 3, pick tomato_sauce | 2 | planned, not picked |

The other 3 failures are case1's popcorn pick, butter pick and butter place
(1 seed each).

#### With articulated objects (#161)

`results/2026-11-03-r12-ideal-hpp-articulated.json` (R12): the same protocol,
nine (case, seed) processes in parallel, with `open`, `close` and `turnon`
supported, so no segment is unsupported. It also takes in everything merged
since R5 (#158's tilted grasps, #187, #188, #190, #194). Supported segments
passed 713 / 760 (93.8%); all 40 fixture segments pass; 97 / 100 rollouts
succeed.

| Case | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| supported segments passed, R12 | 57/60 | 40/40 | 86/100 | 60/60 | 60/60 | 52/60 | 70/70 | 70/70 | 109/110 | 109/130 |
| rollout success, R12 | 0.9 | 1 | 0.8 | 1 | 1 | 1 | 1 | 1 | 1 | 1 |

### Row C: Ideal, uninterrupted (continuous variant, #163)

`results/2026-10-29-r8-ideal-hpp-continuous.json`: the 10 Ideal cases × seeds
0–9 run as the published methods run them, each rollout through from
`reset(seed)` without `resume(k)`, so a segment starts from the scene the
previous one left. Same 150 steps a segment and the same goals; scored with the
paper's Eq. 1 (`completed_share`: the case's goal predicates that hold at the
end). The policy is `hpp_policy_continuous`, the row A policy with `recover`:

- A segment counts as passed at the step its predicates register
  (`success_step`), but the controller runs on until its stages are done: a
  place still releases and retreats, or the next pick finds the object in the
  hand.
- Each segment plans from the scene as it is. An object in the hand that the
  goal does not want is released (open, rise 12 cm); an object to place or pour
  that is not in the hand is picked first.
- Replanning is long_tamp's protection for robustness, not a retry of a
  one-shot run: when a controller that moved is done with the segment
  undone, the runner calls the policy again within the same 150 steps, up to
  3 calls a segment (`replans`). Planning time is not budgeted.

| | Row A (resumed, R5) | Row C (uninterrupted) |
| --- | --- | --- |
| **Eq. 1, key state changes completed** | 94.2% (inflated by resume) | **61.4%** |
| supported segments passed | 603 / 710 (84.9%) | 455 / 710 (64.1%) |
| rollouts with every step done | 69% (mean over cases) | 8 / 100 (case1) |
| mean step a passed segment registers at | 59.0 of 150 | 60.4 of 150 |

| Case | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Eq. 1, row A | 0.98 | 0.75 | 1.0 | 0.83 | 1.0 | 1.0 | 0.86 | 1.0 | 1.0 | 1.0 |
| Eq. 1, row C | 0.97 | 0.63 | 0.61 | 0.83 | 0.25 | 0.50 | 0.71 | 0.43 | 0.72 | 0.49 |
| supported segments passed, row C | 58/60 | 24/30 | 60/100 | 50/60 | 15/60 | 30/50 | 50/60 | 30/60 | 79/100 | 59/130 |
| rollout success, row C | 0.8 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

Of the 455 passed segments, 373 passed on their first plan. 82 took a second
policy call, 77 of them a pick that first released what the previous place
left in the hand; about 5 replanned after a plan that executed and missed. The
8 complete rollouts replanned no segment. Planning took 13 CPU-hours over the
100 rollouts, median 3.6 s a segment; 50 segments planned for over 5 minutes
(65% of the time) and 7 of them passed. case10's seeds took 40 minutes to 2
hours each.

Without the resume a failure carries on: an `open` the policy declines leaves
the cabinet shut for the place into it, and a place that fails leaves the
object in the hand. The failures on every seed:

| Segment | Cause |
| --- | --- |
| case2 3, frypan onto the rack | no region `rack_1` in the export (supported since, #187) |
| case3 0–1, pick and place the plate | no handle of the plate plans (edge pinch since, #188) |
| case3 6–7, cookies onto the plate, the table | the held start collides (finger and plate) |
| case4 5, frypan onto the cabinet top | no release pose in the region (passes since, #187) |
| case5 1, pudding onto the plate | planned, fails in the carry; 2–5 fail after it |
| case6 0, case8 0, case9 8, open | unsupported (supported since, #161) |
| case6 1, pick butter | planned, fails in the lift |
| case6 2, butter into the shut cabinet | no release pose |
| case7 4, turn on the stove | unsupported (supported since, #161) |
| case7 6, frypan onto the stove | no release pose in the region (passes since, #187) |
| case8 1–2, cream cheese into the shut cabinet | planned, fails in the lift and the retreat |
| case8 6, pour the wine | planned, fails in the tilt |
| case9 9–10, white_bowl into the microwave | no handle of the bowl plans |

case10, 13 segments with three pours and carries to a crowded table, loses
more later in the rollout: its carries back to the coffee table do not plan
(7 seeds for the bbq sauce), and plans that do run out of steps in the
transit.

#### With the place onto an object (#187)

`results/2026-10-31-r10-ideal-hpp-continuous.json`: the same run with `On o x`
onto another object supported (all onto `rack_1`) and the new release
orientations (held turned about the vertical, a rim pinch last). Eq. 1
61.4% → 67.7%; supported segments passed 483 / 720 (720: the frypan onto the
rack is now supported); 26 / 100 rollouts with every step done (8 before).

| Case | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Eq. 1, row C (R8) | 0.97 | 0.62 | 0.61 | 0.83 | 0.25 | 0.50 | 0.71 | 0.43 | 0.72 | 0.49 |
| Eq. 1, row C | 0.97 | 0.95 | 0.61 | 1.00 | 0.25 | 0.50 | 0.86 | 0.43 | 0.72 | 0.48 |
| supported segments passed, row C | 58/60 | 32/40 | 60/100 | 60/60 | 15/60 | 30/50 | 60/60 | 30/60 | 79/100 | 59/130 |
| rollout success, row C | 0.8 | 0.8 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |

case2's step 3, the frypan onto the rack, passes on 8 of 10 seeds. On the
other two (0 and 9) the place runs through but the frypan ends on the pegs'
tips, 6.6 cm above its release pose, and does not register. case4's frypan
onto the cabinet top and case7's onto the stove, which had no release pose,
pass on every seed: released as held turned about the vertical. The other cases are unchanged (case10 within a segment).

#### With articulated objects (#161)

`results/2026-11-03-r13-ideal-hpp-continuous.json` (R13): the rerun with
`open`, `close` and `turnon` supported, and with everything merged since R10
(#158, #188, #190, #194). Eq. 1 67.7% → 83.0%; supported segments passed
598 / 760; 44 / 100 rollouts with every step done (26 before). 38 of the 40
fixture steps register; the cases that open the cabinet first (6 and 8) no
longer lose the place into it.

| Case | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Eq. 1, row C (R10) | 0.97 | 0.95 | 0.61 | 1.00 | 0.25 | 0.50 | 0.86 | 0.43 | 0.72 | 0.48 |
| Eq. 1, row C | 0.88 | 0.95 | 0.68 | 1.00 | 0.52 | 0.97 | 0.87 | 1.00 | 0.70 | 0.73 |
| supported segments passed, row C | 53/60 | 32/40 | 66/100 | 60/60 | 31/60 | 58/60 | 59/70 | 69/70 | 77/110 | 93/130 |
| rollout success, row C | 0.3 | 0.8 | 0 | 1 | 0 | 0.8 | 0.5 | 1 | 0 | 0 |

case1 loses: the butter's place into the storage box finds no release pose
on 6 seeds (none in R10), a change in how it is held, not a fixture. case9
opens the microwave on 9 seeds, but the bowl starts in collision with the
coffee table there and the pudding's place onto the table fails, so the
bowl's carry into the microwave rarely follows.

### Row D: Ideal, one mission per rollout (#186)

`results/2026-10-30-r9-ideal-hpp-mission.json`: the 10 Ideal cases × seeds 0–9, each rollout one
`long_tamp.mission` run over the case's whole goal instead of a policy called
segment by segment. `RoboCerebraDomain` turns the case into a symbolic domain:

- capabilities `pick`, `place`, `pour`, `regrasp` and `putdown` over the case's
  objects, with a stage per goal step of each object, so an object's steps
  run in the case's order. The order across objects is the task planner's,
  not the case's;
- the world it plans from is what the env observes: the benchmark's progress
  and the object between the fingers;
- each step is a `Move` that the row C policy (`HppPolicy.plan`) refines in HPP
  from the scene as it is, and the env runs as the backend.

When a step ends with its goal missed, the object dropped or still in the hand,
the runner replans from the observed world (`run_with_repair`, 2 retries a
step). An object that keeps failing, or whose goal is unsupported, is given up
on: put down, and the rest of the goal planned without it.

The step budget differs from rows A and C: 150 env steps × the case's steps,
shared over the rollout rather than 150 a segment, and one step is cut at 150.
A step that finishes early leaves its steps to later ones; retries spend from
the same budget. Planning time is not budgeted.

| | Row C (per segment) | Row D (one mission) |
| --- | --- | --- |
| **Eq. 1, key state changes completed** | 61.4% | **64.3%** |
| rollouts with every step done | 8 / 100 (case1) | 8 / 100 (7 case1, 1 case5) |
| budget used (mean) | – | 48.9%; 1 rollout spent it all |
| steps retried | 82 policy calls | 230 retries |
| objects given up on | – | 107 over 100 rollouts |

| Case | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Eq. 1, row C | 0.97 | 0.63 | 0.61 | 0.83 | 0.25 | 0.50 | 0.71 | 0.43 | 0.72 | 0.49 |
| Eq. 1, row D | 0.92 | 0.75 | 0.60 | 0.83 | 0.48 | 0.47 | 0.43 | 0.51 | 0.71 | 0.73 |
| rollout success, row D | 0.7 | 0 | 0 | 0 | 0.1 | 0 | 0 | 0 | 0 | 0 |

Where row D gains, a failure no longer carries on: the object is put down
and the rest of the goal planned without it, and a step that finishes early
leaves its env steps to the later ones. case5 goes from 0.25 to 0.48 and
case10 from 0.49 to 0.73 (in row C its plans ran out of steps in the
transit).

Where it loses, the planner chose the order. case7 (0.71 → 0.43) does the
frypan first: its place on the stove has no release pose, so it is put down
where the hand is, and from there no handle of the pudding plans, on every
seed. case1 (0.97 → 0.92) loses the butter's place into the storage box side
twice, and one rollout spent its whole budget.

Of the 230 retries, 19 were of a step that executed and missed (a grasp that
stalled, mostly) and passed on the retry, 10 of them in case8. Most of the
rest replan a refinement that fails again the same way: no handle, no
release pose. None of the 235 such replans planned, so since this run a step
that does not plan (`refinement_failed`) is not retried; only an execution miss
is. 107 objects were given up on.

The rollouts took 9.4 hours, median 9 s to 70 s a rollout in cases 1–4,
6 and 9, and 44 minutes in case10. Planning time is not budgeted.

The failures on every seed, or nearly:

| Step | Cause |
| --- | --- |
| case2, frypan onto the rack | `rack_1` is an object, not a region (supported since, #187) |
| case3, pick the plate | no handle of the plate plans (edge pinch since, #188) |
| case3, pour the cookies onto the plate | the held start collides, finger and cookies (#189) |
| case4, frypan onto the cabinet top | no release pose in the region |
| case5, pour the pudding onto the plate | does not plan (8 seeds) |
| case5, wine bottle onto the table | no release pose (6 seeds), the grasp stalls (4) |
| case7, frypan onto the stove | no release pose; put down, it blocks the pudding |
| case10, bbq sauce back onto the table | does not plan (8 seeds) |
| case6, 8, 9 open; case7 turn on | unsupported (supported since, #161) |

A step cut at 150 env steps in its tracker (#190) counts as a miss and is
retried.

#### Since the run: a pick checked against the step after it

Planned one step at a time, a mission can pick an object whose place
cannot plan from its grasp (case7's frypan above). Each pick is now
checked: once it plans, the place or pour after it is planned too, held
mode, from the scene the lift leaves (the robot's joints and the object's
pose at the top of the lift; the fingers as exported, open). When that does
not plan, the pick fails with `lookahead_failed(object)`, is not retried,
and the object is deferred: the others go first, then it is picked without
the check (the pick counts) and put down when its place fails.
`--no-lookahead` runs the mission as above.

On case7, seed 0: the frypan is deferred for the reason its place gave in
the run ("no release pose ... in flat_stove_1_cook_region"), the butter and
pudding pours run first, and the case goes from 3/7 to 5/7 (0.71, row C's
score) in 367 s instead of 457 s.

#### With the place onto an object (#187)

`results/2026-10-31-r11-ideal-hpp-mission.json`: the rerun, with the
lookahead above, no retry of a step that does not plan, and #187's place onto
an object and release orientations. Eq. 1 64.3% → 67.9%; 26 / 100 rollouts with every
step done (6 case1, 2 case2, 10 case4, 8 case10); 115 retries, 73 objects
given up on (107 before). Budget used 58.5% on mean, 13 rollouts spent it all.
The rollouts took 6.3 hours.

| Case | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Eq. 1, row D (R9) | 0.92 | 0.75 | 0.60 | 0.83 | 0.48 | 0.47 | 0.43 | 0.51 | 0.71 | 0.73 |
| Eq. 1, row D | 0.85 | 0.60 | 0.60 | 1.00 | 0.23 | 0.47 | 0.86 | 0.57 | 0.70 | 0.91 |
| rollout success, row D | 0.6 | 0.2 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0.8 |

The frypan goes onto the rack on all 10 seeds of case2, onto the cabinet top
in case4, and, deferred by the lookahead, onto the stove in case7. case10
gains from not retrying what does not plan.

The task order is the planner's, and in this run it differs from R9's: it
depends on Python's hash seed (`PYTHONHASHSEED`), so a whole run takes one
order per case. Rerunning case2 at seed 0 under hash seeds 1–4 gives the
cream cheese first (4/4) for two and the frypan first (2/4) for the other two.
The three cases that lose are that order, not a step that newly fails:

- case2 (0.75 → 0.60) does the frypan first on every seed. Its place on the
  rack ends at full reach, the elbow (joint 4) at its limit, and from there
  every grasp of the cream cheese is at a joint limit: OSC stalls in the
  transit, on 8 seeds. With the cream cheese first, the case is 4/4.
- case5 (0.48 → 0.23) pours the pudding first on every seed (R9: the wine
  bottle first on 6). The pudding pour does not plan and the wine bottle's
  pick after it fails, as in R9's rollouts with that order.
- case1 (0.92 → 0.85) places the butter first on every seed; its sweep into
  the storage box's left side stalls on 4 seeds (R9: 2), and seed 6 plans
  nothing after it.

#### With articulated objects (#161)

`results/2026-11-03-r14-ideal-hpp-mission.json` (R14): the mission with an
`actuate` step for each `open`, `close` and `turnon`, the fixture's scripted
motion, and with everything merged since R11 (#158, #188, #190, #194, and
#195's fixed hash seed, so the task order no longer changes from run to run).
Eq. 1 67.9% → 81.2%; 46 / 100 rollouts with every step done (26 before); all
40 fixture steps execute; 174 retries, 89 objects given up on. Budget used
69.3% on mean.

| Case | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Eq. 1, row D (R11) | 0.85 | 0.60 | 0.60 | 1.00 | 0.23 | 0.47 | 0.86 | 0.57 | 0.70 | 0.91 |
| Eq. 1, row D | 0.88 | 0.88 | 0.35 | 1.00 | 0.67 | 0.92 | 1.00 | 0.86 | 0.69 | 0.88 |
| rollout success, row D | 0.3 | 0.7 | 0 | 1 | 0 | 0.6 | 1 | 0.5 | 0 | 0.5 |

case9 opens the microwave on every seed, but nothing orders one object's
chain against another's: the bowl can go into the microwave before the
pudding and cookies are poured into it. case3 drops (0.60 → 0.35), a step
outside the fixtures.

### Disturbance, mismatch and mix (R7a, #247)

`evaluate_case` perturbs the cases of these three conditions as the benchmark's
`episode.py` does (`long_tamp.eval.robocerebra_conditions`):

| Condition | Cases | What happens |
| --- | --- | --- |
| `Random_Disturbance` | Ideal's | 10 steps after each `resume(k)`, one object jumps to its y at build time ± 0.15 m, the sign alternating. With probability 1/2 it is the step's own object, even out of the hand; otherwise one no step uses |
| `Observation_Mismatching` | Ideal's | the scene starts at step 1's state with step 0's instruction, and the 15 settling steps open the gripper. Step 1 follows without a resume; resumes start at step 2. Step 0's subtasks are not scored |
| `Mix` | its own | both |

```bash
python script/robocerebra/evaluate.py Random_Disturbance/case1 --rollouts 10 \
    --policy long_tamp.eval.robocerebra_policy:hpp_policy_continuous \
    --out results/disturbance-hpp.json
```

Add `--continuous` for row C. Both rows need `hpp_policy_continuous`: it picks up an
object that is no longer in the hand. Row D (`--mission`) refuses these cases.

**Replanning.** The runner does not tell the policy about a shift. It reads the
objects' poses each step through `ObjectPoseSource` (#137), and an object that moves
more than 5 cm across in one step, both in the world and relative to the hand, was
not moved by the robot. The hand then holds still until the object rests, and the
policy plans again within the same 150 steps. If no new plan is found, the old one goes
on. `--no-shift-replan` turns this off, for
comparison. Each segment records its `shift`, the jumps `observed` and its `replans`;
the summary's `shifted_segments` counts them by kind of object.

**Results**: `results/2026-12-27-r7a-perturbed-hpp.json` (row A) and
`…-r7a-perturbed-hpp-continuous.json` (row C), 10 cases × seeds 0–9 for each condition and
row. Ideal is from R12 and R13.

| | Row A, segments passed | Row C, segments passed | Row C, Eq. 1 | Row C, rollouts with every step done |
| --- | --- | --- | --- | --- |
| Ideal | 713 / 760 (93.8%) | 598 / 760 (78.7%) | 83.0% | 44 / 100 |
| Random_Disturbance | 649 / 760 (85.4%) | 472 / 760 (62.1%) | 68.2% | 15 / 100 |
| Observation_Mismatching | 617 / 660 (93.5%) | 497 / 659 (75.4%) | 81.5% | 44 / 100 |
| Mix | 668 / 990 (67.5%) | 345 / 990 (34.8%) | 39.0% | 1 / 100 |

Row C is the one to compare with published runs. Row A's Eq. 1 is not given: each
`resume(k)` restores the demo's state, which completes the steps the policy failed.
Mix has its own, longer cases (11 steps a task against 7.6), so it does not isolate the
effect of the two perturbations. Three of its cases (7–9) have a step with no predicate
(emptying the milk), whose 30 segments per row count as failed whatever the robot does.

Segments with a shifted object, over Random_Disturbance and Mix:

| Shifted object | Row A | Row C |
| --- | --- | --- |
| the step's own | 415 / 579 (71.7%) | 249 / 588 (42.3%) |
| one no step uses | 627 / 777 (80.7%) | 387 / 778 (49.7%) |

Sixteen Mix rollouts (14 of row A, 2 of row C; cases 2 and 5), whose planner was killed when
the machine ran out of memory, ran again with fewer at a time, and the repeats are what is
counted: 141 of their 184 segments passed, against 137 the first time. One row C rollout
(Mix/case5, seed 6) reached the 3 h limit set on a rollout and finished on its second try.

With and without replanning on a small batch (row A, `Random_Disturbance` cases 1, 3, 6 and 9,
seeds 0 and 1; segments passed):

| Shifted object | Replanning | `--no-shift-replan` |
| --- | --- | --- |
| the step's own | 20 / 24 | 10 / 24 |
| one no step uses | 28 / 34 | 30 / 34 |
| none (segment 0) | 6 / 8 | 6 / 8 |

What still fails in these and a few other rollouts: a place whose object is pulled out of
the hand needs a pick and a place in the 140 steps left, and a replan may start with a
finger still touching the last object, from where HPP does not plan.

**Assumptions**

| | |
| --- | --- |
| Object poses | exact, from the simulator, every step (20 Hz) |
| Goals | each step's predicates from `goal.json`, not its instruction |
| Grasps | authored or generated per object class (R3) |
| Collision geometry | exported from the case's `MjModel` |
| Controller | `OSC_POSE`, the benchmark's |
| Planning time | not counted; the simulator waits |
| Budget | 150 steps a segment, including holding still and replans |
| Between segments | row A: the benchmark's `resume(k)`; row C: nothing, a failure carries on |
| HPP | 9.1.0, built from source in the container |

**Differences from the benchmark**

- Its shifts are unseeded. Ours are drawn from the rollout's seed.
- It shifts only with resume. Row C shifts at the same steps of the same segments.
- It always runs a segment's 150 steps. We stop one when its predicates register, so a
  segment done within 10 steps is not shifted.
- As there, a shift may move nothing: in row C an unrelated object can already be at the y
  drawn.
- The policy reads goals, not instructions, so a lagging instruction means planning step
  0's goal again from step 1's state.

### Row B: noisy poses and written goals (#162)

Row B takes away the two things rows A and C read from the simulator exactly: where the
objects are, and what each step means. The rest is row A's.

```bash
# Once: write every step's goal from its text (no simulator; asks once per distinct step).
python script/robocerebra/write_goals.py write --scenes results/goal-scenes.json \
    --model openai:qwen3-vl:8b-instruct --jobs 1 --out GOALS.json
# Then the rollouts, which need no model.
python script/robocerebra/evaluate.py Ideal/case1 --rollouts 10 \
    --policy long_tamp.eval.robocerebra_policy:hpp_policy_continuous \
    --pose-noise 5 --angle-noise 1 --goals GOALS.json --out results/row-b.json
```

`write_goals.py scenes --out results/goal-scenes.json` lists the names in every case's scene (needs the
benchmark).

**Poses** (`long_tamp.eval.robocerebra_perception.NoisyClient`). These are **noisy ground
truth, not marker detections**: the benchmark's objects carry no markers. Every object pose the policy
gets, in the observations and in the exported scene, has Gaussian noise, drawn anew each
control step from the rollout's seed. An object's own regions move with it. The robot's state, the finger
contacts, the fixtures and the benchmark's success checks stay exact.

Segments passed by noise level (standard deviation per position axis / rotation about each axis), with
the benchmark's own goals, on Ideal cases 1, 4, 6 and 10, seeds 0 and 1:

| Noise | Passed |
| --- | --- |
| none | 56 / 62 |
| 2 mm, 0.5° | 54 / 62 |
| **5 mm, 1°** (row B) | 49 / 62 |
| 10 mm, 2° | 43 / 62 |

**Goals** (`long_tamp.eval.robocerebra_goals`). The model gets one step's text and the names
in the scene, no image and no `goal.json`. Its answer is checked (one literal, known names of
the right kind) and goes back with the reason up to twice. A step without an accepted goal is
not attempted. Against `goal.json`, over the 60 cases' 557 scored steps (218 distinct):

| Model | Steps right | No accepted goal | Cases all right | Tokens in / out | Median call |
| --- | --- | --- | --- | --- | --- |
| `qwen3-vl:8b-instruct`, Ollama, M3 Pro | 489 / 557 (88%) | 26 | 25 / 60 | 187 k / 7 k | 2.1 s |
| `claude-opus-5-6`, through a gateway | 490 / 557 (88%) | 0 | 25 / 60 | 592 k / 10 k | 1.1 s |

The scores are equal, the errors are not:

- **Food put into a bowl or pan, or on a plate** is `pour` in the benchmark. Opus writes `on`
  the same container: 48 of its 67 errors. The local model writes `on`, a wrong place, or
  nothing.
- **The text doesn't say which**: "the butter" with two in the scene, "dining set group" for
  the coffee table. These are Opus's other 19 errors, and both models make them. They need the
  image or the earlier steps.
- A few of the local model's count as wrong but ask for the same place (`on` a table region
  instead of `in`).

The prompt was fixed before scoring and not tuned to these results.

**Results**: `results/2026-12-27-r7b-rowb-claude-opus-5-6.json` and
`…-r7b-rowb-qwen3-vl-8b-instruct.json`, all six conditions, 10 cases × seeds 0–9, 600
rollouts for each model that wrote the goals. Segments passed:

| Condition | Row A (exact poses, benchmark's goals) | Row B, `claude-opus-5-6`'s goals | Row B, `qwen3-vl:8b-instruct`'s goals |
| --- | --- | --- | --- |
| Ideal | 713 / 760 (93.8%) | 577 / 760 (75.9%) | 541 / 760 (71.2%) |
| Random_Disturbance | 649 / 760 (85.4%) | 564 / 760 (74.2%) | 526 / 760 (69.2%) |
| Observation_Mismatching | 617 / 660 (93.5%) | 518 / 660 (78.5%) | 483 / 660 (73.2%) |
| Mix | 668 / 990 (67.5%) | 621 / 990 (62.7%) | 600 / 990 (60.6%) |
| Memory_Exploration | not run | 796 / 1190 (66.9%) | 784 / 1190 (65.9%) |
| Memory_Execution | not run | 659 / 1070 (61.6%) | 624 / 1070 (58.3%) |
| All six | | 3735 / 5430 (68.8%) | 3558 / 5430 (65.5%) |

- These are resumed segments, like row A's, so they do not compare with the published
  numbers, and Eq. 1 is inflated here too.
- **The model matters little once the goal is right.** Steps with the right goal pass
  71.4% of the time with Opus's goals (3399 / 4760) and 72.2% with the local model's
  (3428 / 4750). Opus's wrong goals still pass half the time (336 / 670), often because
  `on` a container leaves the food where the `pour` is checked; the local model's pass
  130 of 680, and 259 of its failed segments had no accepted goal.
- **Noise costs picks most.** On the 2690 segments of the first four conditions with a right goal
  (Opus's), row A passes 81% and row B 75%: picks go from 79% to 67%, `in` from 82% to 78%, while
  `pour`, `open`, `close` and `turnon` lose nothing. The two rows also ran on different HPP builds (below).
- Six steps have no predicate (emptying the milk, in Memory_Execution 1–3 and Mix 7–9).
  Their 60 segments per model count as failed.
- On the 4940 segments where both models wrote the same goal, the two runs agree on 97%.
- **The memory conditions do not test memory here.** The pose source knows where every
  object is, noise aside, also inside a closed drawer, so nothing has to be searched for
  or remembered.

These rollouts ran on GitHub's `ubuntu-24.04-arm` runners (`.github/workflows/robocerebra.yml`,
[run 52034696954](https://github.com/thanhndv212/long-tamp/actions/runs/52034696954)), with HPP
9.0.2 from PyPI. On the same 24 rollouts, that setup and the container with HPP 9.1.0 each passed 116 of
202 segments, with 2 lost and 2 gained. To run it again, push a branch named `ci/robocerebra…`; the workflow runs the
commit in its `CODE_REF`, and `ci_setup.sh` installs HPP and the simulator. Then join the
artifacts' files with `evaluate.py --merge … --compact`, which leaves out the lists of candidate
handles.

**Assumptions**: as in the table above, except

| | |
| --- | --- |
| Object poses | the simulator's plus Gaussian noise, 5 mm along and 1° about each axis, independent each step (20 Hz) |
| Goals | written by the model from each step's text; steps are already split by the benchmark |
| Object names | given: the scene's own list, without looking at an image |
| HPP | 9.0.2 from PyPI, on GitHub's arm64 runners |

### Published results on RoboCerebra

The paper's metric differs from ours. Its success rate (Eq. 1) is the share of a
task's key object-state transitions that hold, checked by simulator predicates.
It is averaged over 60 tasks × 10 trials, and the paper gives no step budget.
All published methods pair a planner with a learned VLA controller and run each
task in one go, without resuming. Success, % (best Ideal in bold):

| Method | Source | Avg | Mix | Ideal |
| --- | --- | --- | --- | --- |
| OpenVLA, LIBERO-trained | [RoboCerebra] Table 3 | 2.00 | 0.00 | 4.05 |
| OpenVLA fine-tuned on RoboCerebra | Table 3 | 4.57 | 0.00 | 7.84 |
| GPT-4o planner + OpenVLA | Table 3 | 16.04 | 11.48 | 21.92 |
| Hierarchical framework (HPE), the official baseline | Table 3 | 16.55 | 13.21 | 21.10 |
| GPT-4o planner + π0-fast | Table 6 † | 15.15 | 10.18 | 19.47 |
| Ground-truth plan + OpenVLA | Tables 4, 6 † | 25.16 | 19.26 | 31.23 |
| Ground-truth plan + π0-fast | Table 6 † | 23.04 | 26.55 | 26.58 |
| π0.5 alone | [SparkVLA] Table 1 ‡ | 12.29 | 17.71 | 10.53 |
| Mem-0, reproduced | [SparkVLA] Table 1 ‡ | 20.29 | 19.81 | 19.74 |
| HarnessWAM: VLM task graph + world-action model | [HarnessWAM] abstract | – | – | 23.7 |
| SparkVLA: π0.5 planner + π0.5 executor | [SparkVLA] Table 1 ‡ | **47.12** | 48.52 | **46.38** |

† The rows for Tables 4 and 6 come from a machine extraction of the arXiv HTML,
not the page text. Check them against the PDF before citing.
‡ The columns are mapped by SparkVLA's HPE row, which repeats Table 3.

Ours, Eq. 1, 100 rollouts per condition, each run through without a resume:

| | Ideal | Random_Disturbance | Observation_Mismatching | Mix |
| --- | --- | --- | --- | --- |
| **HPP policy (row C)** | **83.0%** | **68.2%** | **81.5%** | **39.0%** |
| HPP mission, one per rollout (row D) | 81.2% | – | – | – |

The nearest published rows are the ones given the ground-truth plan: 31.23 (OpenVLA) and
26.58 (π0-fast) on Ideal, 19.26 and 26.55 on Mix. The best published Ideal is SparkVLA's
46.38, and its Mix 48.52. Row A (resumed) and row B (resumed, noisy poses, written goals)
count segments and have no published counterpart.

These numbers don't compare like-for-like:

- **Inputs.** In row C the HPP policy reads each segment's goal predicates and the exact
  scene state, so it should be compared with the ground-truth-plan rows, not the
  VLM-planner rows. The VLAs work from camera images. We have no row that is both
  uninterrupted and without exact state, so none that beats or loses to a VLA on equal
  terms.
- **Resuming.** Row A starts every segment from the official `resume(k)`
  state, so an early failure doesn't carry into later segments. Row C runs each
  task through without stopping, as the published rollouts do, and is the
  number to set beside theirs.
- **Planning.** Our policy plans each segment before executing it and, in row
  C, may replan within the segment's step budget; planning time is not
  counted.
- **Unit.** Row A's unit is a segment, and theirs is a key state transition. The
  two usually coincide, but not always. Row C's Eq. 1 counts the benchmark's goal
  predicates.
- **Coverage.** Rows A and C cover four conditions, row D Ideal, and row B all six. We have no
  Eq. 1 figure for the memory conditions, so none for the paper's six-condition average.

[RoboCerebra]: https://arxiv.org/abs/2506.06677
[SparkVLA]: https://arxiv.org/abs/2608.16172
[HarnessWAM]: https://arxiv.org/abs/2608.09516
