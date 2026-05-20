"""User document shape (MongoDB + UI)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping


@dataclass(frozen=True)
class UserPublic:
    """User fields safe to expose in the UI (no password hash)."""

    username: str
    email: str
    role: str
    rfid: str

    @staticmethod
    def from_doc(doc: Mapping[str, Any]) -> "UserPublic":
        return UserPublic(
            username=str(doc.get("username", "")).strip(),
            email=str(doc.get("email", "")).strip().lower(),
            role=str(doc.get("role", "Utilisateur")).strip() or "Utilisateur",
            rfid=str(doc.get("rfid", "")).strip(),
        )
