"""Lazy MongoDB client and collection accessors."""

from __future__ import annotations

import os
from typing import Optional

from pymongo import MongoClient
from pymongo.collection import Collection
from pymongo.database import Database

_client: MongoClient | None = None


def mongodb_uri() -> Optional[str]:
    return os.environ.get("DEXIA_MONGODB_URI", "").strip() or None


def is_mongodb_configured() -> bool:
    return mongodb_uri() is not None


def _database_name() -> str:
    return (os.environ.get("DEXIA_MONGODB_DB") or "dexia").strip() or "dexia"


def get_database() -> Database:
    uri = mongodb_uri()
    if not uri:
        raise RuntimeError("DEXIA_MONGODB_URI is not set")
    global _client
    if _client is None:
        _client = MongoClient(
            uri,
            serverSelectionTimeoutMS=10000,
            appname="DexiaRobotInterface",
        )
    return _client[_database_name()]


def get_users_collection() -> Collection:
    return get_database()["users"]
