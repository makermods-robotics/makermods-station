"""Bearer token for the signalling endpoints."""

from __future__ import annotations

import hmac
from pathlib import Path

MIN_TOKEN_LENGTH = 16


def load_token(path: Path) -> str:
    token = path.read_text().strip()
    if len(token) < MIN_TOKEN_LENGTH or not token.isascii() or any(c.isspace() for c in token):
        raise ValueError(f"{path} must hold one ASCII token of at least {MIN_TOKEN_LENGTH} characters")
    return token


def is_authorized(header: str | None, token: str) -> bool:
    scheme, _, presented = (header or "").partition(" ")
    matches = hmac.compare_digest(presented.strip().encode(), token.encode())
    return scheme.lower() == "bearer" and matches
