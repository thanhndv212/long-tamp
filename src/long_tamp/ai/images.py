"""Images a model is shown, named in the audit trail by their hash."""

from __future__ import annotations

import base64
import hashlib
from dataclasses import dataclass
from pathlib import Path

#: The formats both APIs take, with their file suffix.
SUFFIXES = {
    "image/png": ".png",
    "image/jpeg": ".jpg",
    "image/gif": ".gif",
    "image/webp": ".webp",
}


def _media_type(data: bytes) -> str:
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        return "image/png"
    if data.startswith(b"\xff\xd8\xff"):
        return "image/jpeg"
    if data.startswith((b"GIF87a", b"GIF89a")):
        return "image/gif"
    if data[:4] == b"RIFF" and data[8:12] == b"WEBP":
        return "image/webp"
    raise ValueError("not a PNG, JPEG, GIF or WebP image")


@dataclass(frozen=True)
class Image:
    """An encoded image (PNG, JPEG, GIF or WebP; told from its bytes)."""

    data: bytes

    def __post_init__(self) -> None:
        _media_type(self.data)

    @classmethod
    def from_file(cls, path: str | Path) -> Image:
        return cls(Path(path).expanduser().read_bytes())

    @property
    def media_type(self) -> str:
        return _media_type(self.data)

    @property
    def sha256(self) -> str:
        return hashlib.sha256(self.data).hexdigest()

    @property
    def base64(self) -> str:
        return base64.b64encode(self.data).decode("ascii")

    def save(self, folder: str | Path) -> Path:
        """Write the image to ``folder`` as ``<sha256><suffix>``, once."""
        path = Path(folder) / (self.sha256 + SUFFIXES[self.media_type])
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(self.data)
        return path
