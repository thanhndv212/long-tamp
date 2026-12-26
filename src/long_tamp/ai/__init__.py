"""One gateway to AI models (ADR-0006): any model behind an Anthropic- or
OpenAI-compatible API, through one call shape, configuration and error set.

    from long_tamp.ai import configure, make_client

    configure()                      # $LONG_TAMP_AI_ENV, localhost in containers
    client = make_client("openai:my-model")
    answer = client.complete_json(system, user, schema, role="goal")

See ``config`` (model names, env files) and ``client`` (the two adapters).
"""

from .client import (
    AIAuthError,
    AIBillingError,
    AIConnectionError,
    AIError,
    AIOutputError,
    AIRateLimitError,
    AIRefusalError,
    AIRequestError,
    AnthropicClient,
    CallRecord,
    ModelClient,
    OpenAIClient,
    make_client,
)
from .config import (
    DEFAULT_ENV_FILE,
    DEFAULT_MODEL,
    ModelSpec,
    configure,
    default_model,
    host_endpoint,
    load_env_file,
    parse_model,
)
from .images import Image

__all__ = [
    "AIAuthError",
    "AIBillingError",
    "AIConnectionError",
    "AIError",
    "AIOutputError",
    "AIRateLimitError",
    "AIRefusalError",
    "AIRequestError",
    "AnthropicClient",
    "CallRecord",
    "DEFAULT_ENV_FILE",
    "DEFAULT_MODEL",
    "Image",
    "ModelClient",
    "ModelSpec",
    "OpenAIClient",
    "configure",
    "host_endpoint",
    "load_env_file",
    "make_client",
    "default_model",
    "parse_model",
]
