# AI models

long-tamp uses AI models through one gateway, `long_tamp.ai` (ADR-0006). A model never writes
the plan: it writes problems (today, a mission's goal from an instruction), and long-tamp
checks everything it writes before using it.

## Naming a model

A model is named `<api>:<model>`: the API it is reached through, then the model id the
endpoint knows it by.

| API | Speaks | Examples |
|---|---|---|
| `anthropic` | Anthropic Messages | `anthropic:claude-opus-5-5` (the default), any gateway serving the Messages API |
| `openai` | OpenAI Chat Completions | OpenAI, Azure OpenAI, vLLM, Ollama, OpenRouter, LiteLLM, local gateways |

Most providers and gateways speak one of the two, often both. Adding one is configuration,
not code.

Install the SDK for the API you use:

```bash
pip install "long-tamp[ai-anthropic]"   # Anthropic Messages
pip install "long-tamp[ai-openai]"      # OpenAI-compatible endpoints
pip install "long-tamp[ai]"             # both
```

## Endpoints and keys

Each SDK reads its own variables:

| API | Key | Endpoint (optional) |
|---|---|---|
| `anthropic` | `ANTHROPIC_API_KEY` (or an `ant auth login` profile) | `ANTHROPIC_BASE_URL` |
| `openai` | `OPENAI_API_KEY` | `OPENAI_BASE_URL` |

Keep them in an env file. long-tamp loads `--ai-env FILE`, else `$LONG_TAMP_AI_ENV`, else
`~/.config/long-tamp/ai.env` (`$XDG_CONFIG_HOME/long-tamp/ai.env`) if it exists. Put the
file there, or link it there, and no command needs the flag. The file can also name the
default model as `LONG_TAMP_GOAL_MODEL`, used when no `--goal-model` is given. Name it
`<api>:<model>`. A bare gateway id also works when only one API's endpoint is set.

```bash
# ~/devel/hpp/.anthropic/env (folder mode 700, so the file stays private)
export OPENAI_API_KEY="..."                   # comments and quotes are fine
export OPENAI_BASE_URL="http://localhost:20128/v1"
export LONG_TAMP_GOAL_MODEL="openai:my-model"  # the default model
```

The file is read the way a shell reads it (`export`, quotes, trailing comments). Variables
already set in the environment win over the file.

### A local model

Any server that speaks OpenAI Chat Completions works: Ollama, vLLM, llama.cpp's server. No
code changes, no key, and nothing leaves the machine. With [Ollama](https://ollama.com):

```bash
ollama serve                       # listens on 127.0.0.1:11434
ollama pull qwen3-vl:8b-instruct
```

The env file (`docs/usage/ai-local.env` in the repository is this preset):

```bash
export OPENAI_API_KEY="ollama"                 # any text: Ollama ignores it, the SDK wants one
export OPENAI_BASE_URL="http://localhost:11434/v1"
export LONG_TAMP_GOAL_MODEL="openai:qwen3-vl:8b-instruct"
```

Tested on an Apple M3 Pro (36 GB), Ollama 0.30.10, 4-bit weights:

| Model | Memory in use | Result |
|---|---|---|
| `qwen3-vl:8b-instruct` | 10 GB | works. Wrote the goal and constraints of a one-part screw assembly (5–14 s a call), and the mission completed |
| `qwen3-vl:8b` | | **don't use**: it reasons before it answers, 47 s to 5 min a call, often past the timeout |

- **Take the `instruct` variant** of a model that has both.
- **One call at a time** on a laptop: parallel calls share the same GPU.
- **Read the goal and constraints it prints.** long-tamp checks names, types and
  reachability, not intent. For "assemble part 1, leave part 2 alone, and rack the driver when
  done", this model wrote the right goal and kept part 2 out, but also forbade the left arm to
  rack, which nobody asked.
- **Images work through the same endpoint**, but a 512 px benchmark view came back as "robot
  arm, cubes" for three small packages and a box. The roles that look at the scene haven't
  been measured on a local model.

### In a container

- **`localhost`:** an endpoint on `localhost` or `127.0.0.1` means the host's, so inside a
  Docker or Podman container it is rewritten to `host.docker.internal`. Set
  `LONG_TAMP_AI_MAP_LOCALHOST=0` to turn that off.
- **File permissions:** a file mounted from the host must be readable by the container's
  user. With macOS + OrbStack, a `600` file isn't readable from the container. Use mode `644`
  inside a folder of mode `700`: other users of the host can't enter the folder.
- **No writable home** (the HPP container's home is owned by root): set
  `ANTHROPIC_CONFIG_DIR` to a writable folder before `ant auth login`.

## Use it from Python

```python
from long_tamp.ai import configure, make_client
from long_tamp.tasks.task_planning.language import ModelGoalWriter, goal_from_instruction

configure("~/devel/hpp/.anthropic/env")      # or $LONG_TAMP_AI_ENV
client = make_client("openai:my-model", on_call=print)
goal = goal_from_instruction("assemble part 2", ModelGoalWriter(client), vocabulary, reachable)
```

`client.complete_json(system, user, schema, role=...)` returns the model's JSON answer:

- **Structured output:** the endpoint gets the JSON schema when it takes one. When it
  refuses the schema (400/422), the client asks again in plain JSON mode and keeps doing so
  for that client.
- **Claude on Anthropic's own endpoint** also gets an effort level and the server-side
  refusal fallback. Other models and gateways get a plain request.

### Images

Both APIs take images (PNG, JPEG, GIF, WebP), if the model does:

```python
from long_tamp.ai import Image

client = make_client("openai:my-model", image_dir="run/images")
client.complete_json(system, user, schema, images=[Image.from_file("wrist.png")])
```

They come before the text, in order. A role shows images by setting `ModelRole.images`, a
function from its request to the images. A model that takes no images fails with the
endpoint's error, usually `AIRequestError`.

## Errors

Failures are typed, whichever SDK raised them:

| Error | Meaning |
|---|---|
| `AIAuthError` | missing or rejected credentials |
| `AIBillingError` | no credit, or quota exhausted |
| `AIRateLimitError` | too many requests |
| `AIConnectionError` | endpoint unreachable, or timed out |
| `AIRefusalError` | the model declined |
| `AIOutputError` | the answer was cut off, empty, or not JSON |
| `AIRequestError` | anything else the endpoint rejected |

## Recorded calls

Every call, successful or not, produces a `CallRecord`: role, model, seconds, tokens, error.
`task_screw_assembly.py` writes them to the mission's `events.jsonl` as `model` events:

```json
{"role": "model", "name": "goal", "status": "SUCCESS",
 "metrics": {"model": "openai:cx/gpt-6.1-sol", "input_tokens": 620, "output_tokens": 386, "seconds": 23.8}}
```

A call with images also records `images`, the SHA-256 of each. With `image_dir` set, the
client keeps the images there as `<sha256>.png` (or `.jpg`, `.gif`, `.webp`), one file per
distinct image. Without it, only the hashes remain.

## Roles

Models act through roles (`long_tamp.ai.roles`). In each role, the model proposes and long-tamp
checks:

| Role | Writes | Checked by | Fallback |
|---|---|---|---|
| grounder | the objects an instruction refers to | known objects | name matching |
| goal writer | the goal (final-state literals) | vocabulary, then the task planner reaches it | none: the mission stops |
| plan reviewer | constraints: capability + parameters to avoid | known names, then the planner still reaches the goal | no constraint |
| execution supervisor | after repair gives up: retry, relax the goal, abort, escalate | allowed action; a relaxed goal keeps a subset of the original and is reachable | escalate, with a report |

A rejected proposal goes back to the model with the checker's reasons, for a bounded number
of rounds. The supervisor (`--supervise`) also runs under limits (decisions, time, model
tokens). When it stops, it writes `escalation.md` and `escalation.json` to the run folder. No role writes plan steps. A new role is a `ModelRole` (system prompt, JSON
schema, how a request becomes a prompt, how an answer becomes a value), a checker and a
fallback, run with `refine`.

## Roles that look at the scene

Three roles work from camera images (`long_tamp.tasks.task_planning.vision`). They are off
unless the mission gives them a camera and a model:

```python
from long_tamp.ai import Image
from long_tamp.mission import MissionRunner
from long_tamp.tasks.task_planning.vision import VisionRoles

vision = VisionRoles.from_models(
    capture=lambda: Image(camera_png()),        # the current view, encoded
    models={"ground": "anthropic:claude-opus-5-5", "verify": "openai:my-model"},
)                                                # no "diagnose": that role is off
runner = MissionRunner(domain, scene, vision=vision)
```

| Role | Sees | Writes | Checked by | Fallback |
|---|---|---|---|---|
| `ground` | the scene, once per instruction | the objects the instruction means | known objects | the text grounder |
| `verify` | before and after each step's motion | success, failure with the effects that don't hold, or unsure | only effects the step declares | unsure: the executor's result stands |
| `diagnose` | the scene after a failure | one cause, or none | a closed list built from the step and the objects | no cause |

- **The verifier can only fail a step.** It never turns a failure into a success. A grasp it
  sees missing becomes `grasp_missed(gripper, object)`, which the repair loop retries. Any
  other effect becomes `not_achieved(predicate, ...)` or `still_holds(predicate, ...)`, and
  the domain's `repair_policy` decides.
- **The diagnoser runs only when repair wouldn't already retry.** Its causes are
  `grasp_missed(gripper, object)` and `in_the_way(object)`. The default policy doesn't use
  `in_the_way`, but the supervisor and the escalation report show it.
- **`verify` costs a model call per executed step**, and excludes `plan_ahead`.
- **The grounder must be able to tell the objects apart.** It sees the image and the names,
  not which is which. If the names don't say it, describe the objects in the domain's
  `goal_notes` ("cube1 is red").
- `vision.log` keeps every verdict and diagnosis with its reason.

After a failed place, the world state still says the hand is empty. With an `ObjectPoseSource`
and `max_object_drift`, the next step's check sees that the object is not where it was placed
([Objects that moved](execution.md#objects-that-moved)). An object believed held but seen
elsewhere reaches the supervisor as `seen_away(object, gripper)`.

## The screw-assembly mission

```bash
python3 task_screw_assembly.py --backend mujoco \
  --ai-env ~/devel/hpp/.anthropic/env --goal-model openai:my-model \
  --instruction "assemble part 1, leave part 2 alone, and rack the driver when done"
```

The grounder finds what the instruction refers to and the goal writer writes the goal.
long_tamp checks its syntax, predicates and objects, then whether the task planner can reach
it from the observed state. The plan reviewer turns what the instruction rules out into
constraints. The planner plans the goal under those constraints, and the mission executes the
plan.

## Talking to the mission

```bash
python3 task_screw_assembly.py --backend mujoco \
  --ai-env ~/devel/hpp/.anthropic/env --goal-model openai:my-model --chat
```

The operator types instructions, and the model acts through tools:

| Tool | Does | Checked |
|---|---|---|
| `state` | world state, goal, constraints, plan | |
| `write_goal` | the goal writer role turns the operator's words into a goal | like `--instruction` |
| `set_goal` | sets the goal | vocabulary; reachable under the constraints |
| `add_constraint` / `remove_constraint` | forbid or allow a choice | real capability, parameters and objects; goal still reachable |
| `plan` | the task planner's plan, optionally reaching some goal literals `first` | `first` must be part of the goal; the planner orders every step |
| `run` | executes the plan on the backend | needs a plan |
| `explain_failure` | the last run's failure, as the refiner reported it | |

A rejected call comes back to the model with the reason. The model knows the domain
(predicates, objects, notes) and calls `run` only when the operator asks to run. Every tool call is written to
`events.jsonl` (`role: tool`). Other front ends (e.g. the web viewer, #90) can use the same
`ChatSession` and tools.

## Running without a human

```bash
python3 task_screw_assembly.py --backend mujoco --ai-env FILE --goal-model API:MODEL \
  --instruction "assemble both parts and rack the driver" --supervise
```

The roles turn the instruction into a goal and constraints. Each repair loop handles what
the motion planner can explain. When repair gives up, the supervisor decides at goal level
within its limits; when it can't decide, it stops with a report. With
`--planner up --supervise` and no instruction there is no model: it stops with the report as
soon as repair gives up. `autonomy_batch.py` runs
this over many seeds with an injected failure and audits every decision (the M6 exit test).

