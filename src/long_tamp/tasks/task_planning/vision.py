"""Three model roles that look at the scene (ADR-0006, #145).

- The **visual grounder** finds the objects an instruction means, from
  images as well as names. Fallback: the text grounder.
- The **outcome verifier** compares the images before and after a step with
  the effects the step declares. It can fail a step the executor thought
  succeeded, never the reverse. Fallback: the executor's result stands.
- The **failure diagnoser** picks, from an image and the reported failure,
  one cause out of a closed list. The cause is added to the failure's facts,
  which the repair loop and the supervisor read. Fallback: no cause added.

Neither the verifier nor the diagnoser can write a fact of its own: the
first names declared effects, the second picks from ``possible_causes``. The
checkers refuse anything else.

``VisionRoles`` is a mission's choice of roles: the camera, and the model
that plays each one. A role without a model is off.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

from long_tamp.ai.images import Image
from long_tamp.ai.roles import ModelRole, Rejected, RoleOutcome, refine

from .language import (
    _GROUND_SCHEMA,
    _GROUND_SYSTEM,
    Grounding,
    Vocabulary,
    _ground_prompt,
    _parse_grounding,
    check_grounding,
    ground_instruction,
)
from .predicates import WILDCARD, Literal

#: The roles ``VisionRoles`` can switch on.
VISION_ROLES = ("ground", "verify", "diagnose")

#: Effects that put an object in a gripper: ``name(gripper, object or handle)``.
_GRASP_PREDICATES = frozenset({"grasped", "holds"})


def _object(name: str, key: str, answer: Any) -> Any:
    if not isinstance(answer, dict) or key not in answer:
        raise Rejected(f"{name}: answer with a JSON object that has {key!r}")
    return answer[key]


def _again(feedback: Sequence[str]) -> list[str]:
    return ["", *feedback, "Answer again."] if feedback else []


# -- visual grounder -----------------------------------------------------------


@dataclass(frozen=True)
class SceneRequest:
    """An instruction, the cell's objects, and what the camera sees."""

    instruction: str
    vocabulary: Vocabulary
    images: tuple[Image, ...]


VISUAL_GROUND_ROLE: ModelRole[Grounding] = ModelRole(
    name="ground",
    system=_GROUND_SYSTEM
    + """
The images show the cell now. Use them for phrases that describe an object by its \
look or place ("the red one", "the block on the left"). If you can't tell which \
listed object a phrase means, report the phrase as unmatched instead of guessing.""",
    schema=_GROUND_SCHEMA,
    render=lambda request, feedback: _ground_prompt(
        (request.instruction, request.vocabulary), feedback
    ),
    parse=_parse_grounding,
    images=lambda request: request.images,
)


def ground_in_scene(
    instruction: str,
    vocabulary: Vocabulary,
    images: Sequence[Image],
    client: Any = None,
    max_rounds: int = 2,
    text_client: Any = None,
) -> RoleOutcome[Grounding]:
    """The objects ``instruction`` refers to, given ``images`` of the cell.
    Without a model, an image or an acceptable answer: ``ground_instruction``
    with ``text_client`` (whose own fallback needs no model)."""

    def by_name(why: str) -> Grounding:
        return ground_instruction(instruction, vocabulary, text_client).value

    if client is None or not images:
        why = "no model" if client is None else "no image"
        return RoleOutcome(by_name(why), fallback=why)
    return refine(
        VISUAL_GROUND_ROLE.proposer(
            client, SceneRequest(instruction, vocabulary, tuple(images))
        ),
        lambda grounding: check_grounding(grounding, vocabulary),
        max_rounds=max_rounds,
        fallback=by_name,
        name="ground",
    )


# -- outcome verifier ----------------------------------------------------------


@dataclass(frozen=True)
class StepRequest:
    """A step that ran, the effects it declares (ground literals), and the
    scene before and after."""

    step: str
    effects: tuple[str, ...]
    before: Image
    after: Image


@dataclass(frozen=True)
class Verdict:
    """``success``, ``failure`` (with the effects seen not to hold), or
    ``unsure``."""

    outcome: str
    missing: tuple[str, ...] = ()
    reason: str = ""


VERDICTS = ("success", "failure", "unsure")

VERIFY_ROLE: ModelRole[Verdict] = ModelRole(
    name="verify",
    system="""\
You check whether a robot's step did what it should. The first image shows the \
scene before the step, the second one after it. For each expected effect, look for \
evidence in the second image.
- "failure": at least one effect clearly does not hold. List those in "missing", \
copied exactly.
- "success": every effect you can see holds. "missing" is empty.
- "unsure": the images don't show enough. "missing" is empty.
A wrong "failure" stops a good mission: when in doubt, answer "unsure".""",
    schema={
        "type": "object",
        "properties": {
            "outcome": {"type": "string", "enum": list(VERDICTS)},
            "missing": {"type": "array", "items": {"type": "string"}},
            "reason": {"type": "string"},
        },
        "required": ["outcome", "missing", "reason"],
        "additionalProperties": False,
    },
    render=lambda request, feedback: "\n".join(
        [
            f"Step: {request.step}",
            "Expected effects:",
            *[f"- {effect}" for effect in request.effects],
            *_again(feedback),
        ]
    ),
    parse=lambda answer: Verdict(
        str(_object("verify", "outcome", answer)).strip(),
        tuple(str(m) for m in answer.get("missing") or ()),
        str(answer.get("reason", "")),
    ),
    images=lambda request: (request.before, request.after),
)


def check_verdict(verdict: Verdict, effects: Sequence[str]) -> list[str]:
    """Why ``verdict`` can't be used (empty: it can)."""
    if verdict.outcome not in VERDICTS:
        return [f"unknown outcome {verdict.outcome!r} (one of {', '.join(VERDICTS)})"]
    if verdict.outcome != "failure":
        if verdict.missing:
            return [f"{verdict.outcome!r} can't list missing effects"]
        return []
    if not verdict.missing:
        return ["a failure must list the effects that don't hold"]
    return [
        f"not an expected effect: {m!r}" for m in verdict.missing if m not in effects
    ]


def verify_step(
    request: StepRequest, client: Any = None, max_rounds: int = 2
) -> RoleOutcome[Verdict]:
    """Whether the step did what it declares; ``unsure`` without a model or
    an acceptable answer."""
    if client is None:
        return RoleOutcome(Verdict("unsure"), fallback="no model")
    return refine(
        VERIFY_ROLE.proposer(client, request),
        lambda verdict: check_verdict(verdict, request.effects),
        max_rounds=max_rounds,
        fallback=lambda why: Verdict("unsure", reason=why),
        name="verify",
    )


def outcome_facts(missing: Sequence[str]) -> list[str]:
    """Failure facts for effects that don't hold after a step.

    A grasp that didn't happen is ``grasp_missed(gripper, object)``, which
    the repair loop already recovers from (ADR-0009). Any other effect
    ``p(a, b)`` gives ``not_achieved(p, a, b)``, and ``not p(a, b)`` gives
    ``still_holds(p, a, b)``."""
    facts = []
    for text in missing:
        literal = Literal.parse(text)
        name, args = literal.atom.name, literal.atom.args
        if literal.positive and name in _GRASP_PREDICATES and len(args) == 2:
            facts.append(f"grasp_missed({args[0]}, {args[1].split('/', 1)[0]})")
        else:
            kind = "not_achieved" if literal.positive else "still_holds"
            facts.append(f"{kind}({', '.join((name, *args))})")
    return facts


# -- failure diagnoser ---------------------------------------------------------


@dataclass(frozen=True)
class FailureRequest:
    """A failed step, the causes to choose from (fact -> meaning), and the
    scene after the failure."""

    failure: Mapping[str, Any]
    causes: Mapping[str, str]
    image: Image


@dataclass(frozen=True)
class Diagnosis:
    """The cause seen (a fact), or None."""

    cause: str | None = None
    reason: str = ""


def possible_causes(
    failure: Mapping[str, Any],
    effects: Sequence[str],
    objects: Sequence[str],
    executed: bool = True,
) -> dict[str, str]:
    """The causes a camera could show for ``failure``: fact -> meaning.

    ``grasp_missed`` for each grasp the step declares, if its motion ran
    (``executed``), and ``in_the_way`` for each object the step isn't about.
    Facts already reported are left out."""
    causes: dict[str, str] = {}
    if executed:
        for effect in effects:
            literal = Literal.parse(effect)
            args = literal.atom.args
            if (
                literal.positive
                and literal.atom.name in _GRASP_PREDICATES
                and len(args) == 2
                and WILDCARD not in args
            ):
                for fact in outcome_facts([effect]):
                    causes[fact] = f"{args[0]} closed without {args[1]} in it"
    used = {str(v).split("/", 1)[0] for v in failure.get("parameters", {}).values()}
    used |= {str(v) for v in failure.get("parameters", {}).values()}
    for name in objects:
        if name not in used and name.split("/", 1)[0] not in used:
            causes[f"in_the_way({name})"] = f"{name} blocks the step's motion or place"
    for fact in failure.get("facts", []):
        causes.pop(fact, None)
    return causes


def _render_failure(request: FailureRequest, feedback: Sequence[str]) -> str:
    failure = request.failure
    return "\n".join(
        [
            f"Failed step: {failure.get('step')} "
            f"({failure.get('capability')} {dict(failure.get('parameters', {}))})",
            f"Reported: {', '.join(failure.get('facts', [])) or 'no facts'}"
            f" {failure.get('message', '')}".rstrip(),
            "Possible causes:",
            *[f"- {fact}: {meaning}" for fact, meaning in request.causes.items()],
            *_again(feedback),
        ]
    )


def _parse_diagnosis(answer: Any) -> Diagnosis:
    cause = str(_object("diagnose", "cause", answer) or "").strip()
    return Diagnosis(
        None if cause.lower() in ("", "none") else cause,
        str(answer.get("reason", "")),
    )


DIAGNOSE_ROLE: ModelRole[Diagnosis] = ModelRole(
    name="diagnose",
    system="""\
A robot's step failed. The image shows the scene after the failure. Choose the one \
listed cause the image clearly shows, copied exactly into "cause", or "none" if it \
shows none of them. Never write a cause that isn't listed.""",
    schema={
        "type": "object",
        "properties": {"cause": {"type": "string"}, "reason": {"type": "string"}},
        "required": ["cause", "reason"],
        "additionalProperties": False,
    },
    render=_render_failure,
    parse=_parse_diagnosis,
    images=lambda request: (request.image,),
)


def check_diagnosis(diagnosis: Diagnosis, causes: Mapping[str, str]) -> list[str]:
    """Why ``diagnosis`` can't be used (empty: it can)."""
    if diagnosis.cause is None or diagnosis.cause in causes:
        return []
    return [f"{diagnosis.cause!r} is not a listed cause"]


def diagnose_failure(
    request: FailureRequest, client: Any = None, max_rounds: int = 2
) -> RoleOutcome[Diagnosis]:
    """The cause the image shows; none without a model, a cause to choose
    from, or an acceptable answer."""
    if client is None or not request.causes:
        why = "no model" if client is None else "no possible cause"
        return RoleOutcome(Diagnosis(), fallback=why)
    return refine(
        DIAGNOSE_ROLE.proposer(client, request),
        lambda diagnosis: check_diagnosis(diagnosis, request.causes),
        max_rounds=max_rounds,
        fallback=lambda why: Diagnosis(reason=why),
        name="diagnose",
    )


# -- a mission's roles ---------------------------------------------------------


@dataclass
class VisionRoles:
    """Which roles look at the scene in a mission, and through what.

    ``capture`` returns the current view. ``clients`` maps a role
    (``VISION_ROLES``) to its model client; a role left out is off.
    ``log`` keeps what each verification and diagnosis said."""

    capture: Callable[[], Image]
    clients: Mapping[str, Any]
    log: list[dict[str, Any]] = field(default_factory=list)

    def __post_init__(self) -> None:
        unknown = sorted(set(self.clients) - set(VISION_ROLES))
        if unknown:
            raise ValueError(
                f"unknown vision roles {unknown} (one of {', '.join(VISION_ROLES)})"
            )

    @classmethod
    def from_models(
        cls, capture: Callable[[], Image], models: Mapping[str, str], **options: Any
    ) -> VisionRoles:
        """From a configuration: role -> ``<api>:<model>``. Roles that name
        the same model share a client; ``options`` go to ``make_client``."""
        from long_tamp.ai import make_client

        made = {m: make_client(m, **options) for m in dict.fromkeys(models.values())}
        return cls(capture, {role: made[m] for role, m in models.items()})

    def client(self, role: str) -> Any:
        return self.clients.get(role)

    def look(self) -> Image | None:
        """The current view, or None if the camera fails: a role that can't
        see falls back, it doesn't stop the mission."""
        try:
            return self.capture()
        except Exception as error:  # noqa: BLE001 - the camera boundary
            self.log.append({"role": "camera", "error": f"{error}"})
            return None

    def verify(
        self, step: str, effects: Sequence[str], before: Image | None
    ) -> Verdict:
        """The verdict on a step that just ran, from ``before`` and now."""
        after = self.look() if before is not None and effects else None
        if before is None or after is None:
            return Verdict("unsure", reason="no image")
        outcome = verify_step(
            StepRequest(step, tuple(effects), before, after), self.client("verify")
        )
        self.log.append(
            {
                "role": "verify",
                "step": step,
                "outcome": outcome.value.outcome,
                "missing": list(outcome.value.missing),
                "reason": outcome.value.reason,
                "fallback": outcome.fallback,
            }
        )
        return outcome.value

    def diagnose(
        self, failure: Mapping[str, Any], causes: Mapping[str, str]
    ) -> str | None:
        """The cause of ``failure`` the camera shows, if any."""
        image = self.look() if causes else None
        if image is None:
            return None
        outcome = diagnose_failure(
            FailureRequest(failure, causes, image), self.client("diagnose")
        )
        self.log.append(
            {
                "role": "diagnose",
                "step": failure.get("step"),
                "cause": outcome.value.cause,
                "reason": outcome.value.reason,
                "fallback": outcome.fallback,
            }
        )
        return outcome.value.cause


__all__ = [
    "DIAGNOSE_ROLE",
    "VERIFY_ROLE",
    "VISION_ROLES",
    "VISUAL_GROUND_ROLE",
    "Diagnosis",
    "FailureRequest",
    "SceneRequest",
    "StepRequest",
    "Verdict",
    "VisionRoles",
    "check_diagnosis",
    "check_verdict",
    "diagnose_failure",
    "ground_in_scene",
    "outcome_facts",
    "possible_causes",
    "verify_step",
]
