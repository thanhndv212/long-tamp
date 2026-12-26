"""Image inputs in the AI gateway (#143): what each API is sent, and what the
audit keeps. The real SDKs, when installed, talk to a local stub server."""

import base64
import hashlib
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from types import SimpleNamespace

import pytest

from long_tamp.ai import AIRequestError, Image, make_client
from long_tamp.ai.roles import ModelRole

SCHEMA = {
    "type": "object",
    "properties": {"x": {"type": "integer"}},
    "required": ["x"],
    "additionalProperties": False,
}
PNG = b"\x89PNG\r\n\x1a\nfirst"
JPEG = b"\xff\xd8\xffsecond"
ANTHROPIC = {
    "id": "m",
    "type": "message",
    "role": "assistant",
    "model": "m",
    "content": [{"type": "text", "text": '{"x": 1}'}],
    "stop_reason": "end_turn",
    "stop_sequence": None,
    "usage": {"input_tokens": 10, "output_tokens": 5},
}
OPENAI = {
    "id": "c",
    "object": "chat.completion",
    "created": 0,
    "model": "m",
    "choices": [
        {
            "index": 0,
            "finish_reason": "stop",
            "message": {"role": "assistant", "content": '{"x": 1}'},
        }
    ],
    "usage": {"prompt_tokens": 10, "completion_tokens": 5, "total_tokens": 15},
}


@pytest.fixture
def server():
    """A stub of both APIs: keeps the request bodies; ``refuse(body)`` -> 400."""
    stub = SimpleNamespace(bodies=[], refuse=lambda body: False)

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            stub.bodies.append(body)
            refused = stub.refuse(body)
            answer = ANTHROPIC if "messages" in self.path else OPENAI
            if refused:
                answer = {"error": {"type": "invalid_request_error", "message": "no"}}
            data = json.dumps(answer).encode()
            self.send_response(400 if refused else 200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *args):
            pass

    httpd = HTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    stub.url = f"http://127.0.0.1:{httpd.server_port}"
    yield stub
    httpd.shutdown()
    httpd.server_close()


def client_for(api, server, **kwargs):
    pytest.importorskip(api)
    url = server.url + ("/v1" if api == "openai" else "")
    return make_client(f"{api}:m", base_url=url, api_key="k", **kwargs)


def fake_client(api, calls, **kwargs):
    def create(**request):
        calls.append(request)
        if api == "anthropic":
            text = SimpleNamespace(type="text", text='{"x": 1}')
            return SimpleNamespace(stop_reason="end_turn", content=[text])
        said = SimpleNamespace(content='{"x": 1}')
        choice = SimpleNamespace(message=said, finish_reason="stop")
        return SimpleNamespace(choices=[choice])

    endpoint = SimpleNamespace(create=create)
    sdk = SimpleNamespace(
        messages=endpoint, chat=SimpleNamespace(completions=endpoint)
    )
    return make_client(f"{api}:m", sdk=sdk, **kwargs)


def expected(api):
    png, jpeg = (base64.b64encode(d).decode() for d in (PNG, JPEG))
    if api == "anthropic":
        images = [
            {
                "type": "image",
                "source": {"type": "base64", "media_type": kind, "data": data},
            }
            for kind, data in (("image/png", png), ("image/jpeg", jpeg))
        ]
    else:
        images = [
            {"type": "image_url", "image_url": {"url": f"data:{kind};base64,{data}"}}
            for kind, data in (("image/png", png), ("image/jpeg", jpeg))
        ]
    return [*images, {"type": "text", "text": "what is there?"}]


@pytest.mark.parametrize("api", ["anthropic", "openai"])
def test_images_come_before_the_text(api):
    calls = []
    client = fake_client(api, calls)
    client.complete_json("s", "what is there?", SCHEMA, images=[Image(PNG), Image(JPEG)])
    client.complete_json("s", "just text", SCHEMA)
    assert calls[0]["messages"][-1]["content"] == expected(api)
    assert calls[1]["messages"][-1]["content"] == "just text"


@pytest.mark.parametrize("api", ["anthropic", "openai"])
def test_the_sdks_send_them(api, server):
    client = client_for(api, server)
    images = [Image(PNG), Image(JPEG)]
    assert client.complete_json("s", "what is there?", SCHEMA, images=images) == {"x": 1}
    assert server.bodies[0]["messages"][-1]["content"] == expected(api)


@pytest.mark.parametrize("api", ["anthropic", "openai"])
def test_a_model_without_images_keeps_its_schema(api, server):
    client = client_for(api, server)
    server.refuse = lambda body: not isinstance(body["messages"][-1]["content"], str)
    with pytest.raises(AIRequestError):
        client.complete_json("s", "u", SCHEMA, images=[Image(PNG)])
    assert client.records[-1].images and client.records[-1].error
    client.complete_json("s", "u", SCHEMA)
    assert not client.records[-1].json_mode
    assert "output_config" in server.bodies[-1] or (
        server.bodies[-1]["response_format"]["type"] == "json_schema"
    )


def test_records_name_the_images_and_the_folder_keeps_them(tmp_path):
    seen = []
    folder = tmp_path / "run" / "images"
    client = fake_client("openai", [], image_dir=folder, on_call=seen.append)
    client.complete_json("s", "u", SCHEMA, images=[Image(PNG), Image(JPEG)])
    client.complete_json("s", "u", SCHEMA, images=[Image(PNG)])
    client.complete_json("s", "u", SCHEMA)
    png, jpeg = (hashlib.sha256(d).hexdigest() for d in (PNG, JPEG))
    assert [r.images for r in seen] == [[png, jpeg], [png], []]
    assert json.loads(json.dumps(seen[0].metrics()))["images"] == [png, jpeg]
    assert "images" not in seen[2].metrics()
    assert {p.name: p.read_bytes() for p in folder.iterdir()} == {
        f"{png}.png": PNG,
        f"{jpeg}.jpg": JPEG,
    }


def test_image_formats_are_told_from_the_bytes(tmp_path):
    path = tmp_path / "mislabelled.png"
    path.write_bytes(JPEG)
    assert Image.from_file(path).media_type == "image/jpeg"
    assert Image(b"RIFF1234WEBPVP8 ").media_type == "image/webp"
    assert Image(b"GIF89a...").media_type == "image/gif"
    with pytest.raises(ValueError, match="not a PNG"):
        Image(b"<svg/>")


def test_a_role_shows_its_requests_images():
    calls = []
    role = ModelRole(
        name="look",
        system="s",
        schema=SCHEMA,
        render=lambda request, feedback: "what is there?",
        parse=lambda answer: answer["x"],
        images=lambda request: request,
    )
    client = fake_client("anthropic", calls)
    assert role.proposer(client, [Image(PNG), Image(JPEG)])([]) == 1
    assert calls[0]["messages"][-1]["content"] == expected("anthropic")
    assert role.proposer(client, [])([]) == 1
    assert calls[1]["messages"][-1]["content"] == "what is there?"
