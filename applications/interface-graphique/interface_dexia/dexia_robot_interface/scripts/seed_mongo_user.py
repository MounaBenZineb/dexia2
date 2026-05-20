#!/usr/bin/env python3
"""
Crée ou met à jour un utilisateur dans MongoDB (mot de passe bcrypt, comme l’interface).

À lancer depuis le dossier interface_dexia, avec .env.local contenant DEXIA_MONGODB_URI.

Exemple :
  cd .../interface_dexia
  python3 dexia_robot_interface/scripts/seed_mongo_user.py \\
    --username mouna --email benzenebmouna@gmail.com --password mouna --rfid mouna-badge --role Admin
"""

from __future__ import annotations

import argparse
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

# interface_dexia (parent du package dexia_robot_interface)
_ROOT = Path(__file__).resolve().parent.parent.parent
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))


def _parse_env_file(path: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return out
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[7:].strip()
        if "=" not in line:
            continue
        key, _, val = line.partition("=")
        key = key.strip()
        if not key:
            continue
        val = val.strip()
        if len(val) >= 2 and val[0] == val[-1] and val[0] in "\"'":
            val = val[1:-1]
        out[key] = val
    return out


def _load_dot_env_files() -> None:
    env_path = _ROOT / ".env"
    local_path = _ROOT / ".env.local"
    if env_path.is_file():
        for k, v in _parse_env_file(env_path).items():
            if k not in os.environ:
                os.environ[k] = v
    if local_path.is_file():
        for k, v in _parse_env_file(local_path).items():
            os.environ[k] = v


def main() -> int:
    _load_dot_env_files()
    ap = argparse.ArgumentParser(description="Crée ou met à jour un utilisateur DeXia dans MongoDB.")
    ap.add_argument("--username", default="mouna")
    ap.add_argument("--email", default="benzenebmouna@gmail.com")
    ap.add_argument(
        "--password",
        default="mouna",
        help="Mot de passe en clair (bcrypt). À changer en production.",
    )
    ap.add_argument("--rfid", default="mouna-badge")
    ap.add_argument("--role", default="Admin", choices=("Admin", "Utilisateur"))
    args = ap.parse_args()

    from pymongo.errors import DuplicateKeyError, PyMongoError

    from dexia_robot_interface.db.mongo_client import get_users_collection, is_mongodb_configured
    from dexia_robot_interface.services.user_service import ensure_indexes, hash_password

    if not is_mongodb_configured():
        print("Erreur : DEXIA_MONGODB_URI n’est pas défini (ni dans l’environnement, ni dans .env.local).", file=sys.stderr)
        return 1

    uri = os.environ.get("DEXIA_MONGODB_URI", "")
    if "xxxxx" in uri or "<db_password>" in uri.lower():
        print(
            "Erreur : l’URI contient encore un exemple (xxxxx ou <db_password>). "
            "Édite applications/interface-graphique/interface_dexia/.env.local avec l’hôte Atlas réel "
            "et le vrai mot de passe utilisateur DB.",
            file=sys.stderr,
        )
        return 1

    email = args.email.strip().lower()
    try:
        ensure_indexes()
        col = get_users_collection()
        col.database.client.admin.command("ping")
    except PyMongoError as e:
        print(f"Erreur de connexion MongoDB : {e}", file=sys.stderr)
        return 1

    ph = hash_password(args.password)
    now = datetime.now(timezone.utc)
    existing = col.find_one({"email": email})
    try:
        if existing:
            col.update_one(
                {"_id": existing["_id"]},
                {
                    "$set": {
                        "username": args.username.strip(),
                        "email": email,
                        "role": args.role,
                        "rfid": args.rfid.strip(),
                        "password_hash": ph,
                    }
                },
            )
            print(f"OK — utilisateur mis à jour : {email} (rôle {args.role}).")
            return 0
        col.insert_one(
            {
                "username": args.username.strip(),
                "email": email,
                "role": args.role,
                "rfid": args.rfid.strip(),
                "password_hash": ph,
                "created_at": now,
            }
        )
        print(f"OK — utilisateur créé : {email} (rôle {args.role}).")
        return 0
    except DuplicateKeyError as e:
        print(
            "Conflit d’unicité (email, nom d’utilisateur ou RFID déjà pris par un autre document). "
            f"Détail : {e}",
            file=sys.stderr,
        )
        return 2
    except PyMongoError as e:
        print(f"Erreur MongoDB : {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
