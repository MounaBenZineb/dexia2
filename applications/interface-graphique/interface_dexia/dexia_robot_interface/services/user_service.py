"""User persistence and authentication (MongoDB + bcrypt)."""

from __future__ import annotations

import logging
import os
import re
from datetime import datetime, timezone
from typing import Any, Mapping, Optional

import bcrypt
from pymongo.errors import DuplicateKeyError, PyMongoError

from dexia_robot_interface.db.mongo_client import get_users_collection, is_mongodb_configured

_LOG = logging.getLogger(__name__)
_EMAIL_RE = re.compile(r"^[^@\s]+@[^@\s]+\.[^@\s]+$")


def _utcnow() -> datetime:
    return datetime.now(timezone.utc)


def hash_password(plain: str) -> str:
    return bcrypt.hashpw(plain.encode("utf-8"), bcrypt.gensalt(rounds=12)).decode("ascii")


def verify_password(plain: str, password_hash: str) -> bool:
    try:
        return bcrypt.checkpw(plain.encode("utf-8"), password_hash.encode("ascii"))
    except (ValueError, TypeError):
        return False


def ensure_indexes() -> None:
    if not is_mongodb_configured():
        return
    col = get_users_collection()
    col.create_index("email", unique=True)
    col.create_index("username", unique=True)
    col.create_index("rfid", unique=True)


def bootstrap_initial_admin_if_empty() -> None:
    """If the users collection is empty, create the first admin from environment variables."""
    if not is_mongodb_configured():
        return
    col = get_users_collection()
    if col.count_documents({}) > 0:
        return
    email = os.environ.get("DEXIA_INITIAL_ADMIN_EMAIL", "").strip().lower()
    password = os.environ.get("DEXIA_INITIAL_ADMIN_PASSWORD", "")
    username = os.environ.get("DEXIA_INITIAL_ADMIN_USERNAME", "").strip()
    rfid = os.environ.get("DEXIA_INITIAL_ADMIN_RFID", "").strip()
    if not email or not password or not username or not rfid:
        _LOG.warning(
            "MongoDB users collection is empty. Set DEXIA_INITIAL_ADMIN_EMAIL, "
            "DEXIA_INITIAL_ADMIN_PASSWORD, DEXIA_INITIAL_ADMIN_USERNAME, and "
            "DEXIA_INITIAL_ADMIN_RFID to create the first admin, or insert a user manually."
        )
        return
    if _EMAIL_RE.match(email) is None:
        _LOG.error("DEXIA_INITIAL_ADMIN_EMAIL is not a valid email; bootstrap skipped.")
        return
    doc = {
        "username": username,
        "email": email,
        "role": "Admin",
        "rfid": rfid,
        "password_hash": hash_password(password),
        "created_at": _utcnow(),
    }
    try:
        col.insert_one(doc)
        _LOG.info("Bootstrap: created initial admin user %r.", username)
    except DuplicateKeyError:
        _LOG.warning("Bootstrap: duplicate username/email/rfid; skipped.")


def ensure_indexes_and_bootstrap() -> None:
    if not is_mongodb_configured():
        return
    try:
        ensure_indexes()
        bootstrap_initial_admin_if_empty()
    except PyMongoError as e:
        _LOG.warning("MongoDB setup failed (app will continue; login may fail): %s", e)


def verify_login(email: str, plain_password: str) -> Optional[dict[str, str]]:
    """
    Validate email + password against MongoDB.
    Returns profile dict for MainWindow / login, or None on failure.
    """
    if not is_mongodb_configured():
        return None
    email_l = email.strip().lower()
    if not email_l or not plain_password:
        return None
    try:
        doc = get_users_collection().find_one({"email": email_l})
    except PyMongoError:
        return None
    if not doc:
        return None
    ph = str(doc.get("password_hash", ""))
    if not ph or not verify_password(plain_password, ph):
        return None
    role = str(doc.get("role", "Utilisateur")).strip() or "Utilisateur"
    username = str(doc.get("username", "")).strip()
    src = "admin" if role.lower() == "admin" else "user"
    return {"source": src, "role": role, "username": username, "email": email_l}


def list_users_for_table() -> list[dict[str, str]]:
    """All users for the admin grid (no password material)."""
    if not is_mongodb_configured():
        return []
    try:
        cur = get_users_collection().find({}, sort=[("username", 1)])
        rows: list[dict[str, str]] = []
        for doc in cur:
            rows.append(
                {
                    "username": str(doc.get("username", "")).strip(),
                    "role": str(doc.get("role", "Utilisateur")).strip() or "Utilisateur",
                    "rfid": str(doc.get("rfid", "")).strip(),
                    "email": str(doc.get("email", "")).strip(),
                }
            )
        return rows
    except PyMongoError:
        return []


def get_user_for_edit(username: str, email: str) -> Optional[dict[str, str]]:
    if not is_mongodb_configured():
        return None
    try:
        doc = get_users_collection().find_one(
            {"username": username.strip(), "email": email.strip().lower()},
        )
    except PyMongoError:
        return None
    if not doc:
        return None
    return {"username": str(doc.get("username", "")).strip(), "email": str(doc.get("email", "")).strip()}


def create_user(
    *,
    username: str,
    role: str,
    rfid: str,
    email: str,
    password: str,
) -> tuple[bool, str]:
    if not is_mongodb_configured():
        return False, "MongoDB non configuré (DEXIA_MONGODB_URI)."
    username = username.strip()
    email_l = email.strip().lower()
    rfid = rfid.strip()
    if len(username) < 2:
        return False, "Nom utilisateur trop court."
    if _EMAIL_RE.match(email_l) is None:
        return False, "Email invalide."
    if len(password) < 4:
        return False, "Mot de passe trop court (min 4 caractères)."
    if not rfid:
        return False, "RFID invalide."
    doc = {
        "username": username,
        "email": email_l,
        "role": role.strip() or "Utilisateur",
        "rfid": rfid,
        "password_hash": hash_password(password),
        "created_at": _utcnow(),
    }
    try:
        get_users_collection().insert_one(doc)
    except DuplicateKeyError as e:
        detail = str(e.details or e)
        if "email" in detail.lower():
            return False, "Cet email est déjà utilisé."
        if "username" in detail.lower():
            return False, "Ce nom utilisateur existe déjà."
        if "rfid" in detail.lower():
            return False, "Cette carte RFID est déjà enregistrée."
        return False, "Conflit de données (unicité)."
    except PyMongoError as e:
        _LOG.exception("create_user failed: %s", e)
        return False, "Erreur base de données."
    return True, ""


def update_user_credentials(
    *,
    username: str,
    old_email: str,
    new_email: str,
    new_password: str | None,
) -> tuple[bool, str]:
    """Update email and optionally password for a user identified by username + old_email."""
    if not is_mongodb_configured():
        return False, "MongoDB non configuré."
    username = username.strip()
    old_email_l = old_email.strip().lower()
    new_email_l = new_email.strip().lower()
    if _EMAIL_RE.match(new_email_l) is None:
        return False, "Email invalide."
    col = get_users_collection()
    try:
        existing = col.find_one({"username": username, "email": old_email_l})
    except PyMongoError:
        return False, "Erreur base de données."
    if not existing:
        return False, "Utilisateur introuvable."
    if new_email_l != old_email_l:
        try:
            clash = col.find_one({"email": new_email_l})
        except PyMongoError:
            return False, "Erreur base de données."
        if clash is not None:
            return False, "Cet email est déjà utilisé."
    update_doc: dict[str, Any] = {"email": new_email_l}
    if new_password is not None and new_password.strip():
        if len(new_password.strip()) < 4:
            return False, "Mot de passe trop court (min 4 caractères)."
        update_doc["password_hash"] = hash_password(new_password.strip())
    try:
        res = col.update_one({"_id": existing["_id"]}, {"$set": update_doc})
    except DuplicateKeyError:
        return False, "Conflit email / RFID."
    except PyMongoError:
        return False, "Erreur base de données."
    if res.matched_count == 0:
        return False, "Mise à jour impossible."
    return True, ""


def update_rfid_for_user(*, username: str, email: str, new_rfid: str) -> tuple[bool, str]:
    if not is_mongodb_configured():
        return False, "MongoDB non configuré."
    new_rfid = new_rfid.strip()
    if not new_rfid:
        return False, "RFID invalide."
    col = get_users_collection()
    email_l = email.strip().lower()
    try:
        target = col.find_one({"username": username.strip(), "email": email_l})
    except PyMongoError:
        return False, "Erreur base de données."
    if not target:
        return False, "Utilisateur introuvable."
    try:
        clash = col.find_one({"rfid": new_rfid, "_id": {"$ne": target["_id"]}})
    except PyMongoError:
        return False, "Erreur base de données."
    if clash is not None:
        return False, "Cette carte RFID est déjà utilisée."
    try:
        col.update_one({"_id": target["_id"]}, {"$set": {"rfid": new_rfid}})
    except DuplicateKeyError:
        return False, "Cette carte RFID est déjà utilisée."
    except PyMongoError:
        return False, "Erreur base de données."
    return True, ""


def _count_admins() -> int:
    return int(get_users_collection().count_documents({"role": "Admin"}))


def delete_user(*, username: str, email: str) -> tuple[bool, str]:
    if not is_mongodb_configured():
        return False, "MongoDB non configuré."
    col = get_users_collection()
    email_l = email.strip().lower()
    try:
        doc = col.find_one({"username": username.strip(), "email": email_l})
    except PyMongoError:
        return False, "Erreur base de données."
    if not doc:
        return False, "Utilisateur introuvable."
    role = str(doc.get("role", "")).strip().lower()
    if role == "admin" and _count_admins() <= 1:
        return False, "Impossible de supprimer le dernier administrateur."
    try:
        col.delete_one({"_id": doc["_id"]})
    except PyMongoError:
        return False, "Erreur base de données."
    return True, ""
