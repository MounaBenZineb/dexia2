"""User / auth operations used by the Qt UI."""

from __future__ import annotations

from typing import Optional

from dexia_robot_interface.services import user_service


def verify_login(email: str, password: str) -> Optional[dict[str, str]]:
    return user_service.verify_login(email, password)


def list_users_for_table() -> list[dict[str, str]]:
    return user_service.list_users_for_table()


def get_user_for_edit(username: str, email: str) -> Optional[dict[str, str]]:
    return user_service.get_user_for_edit(username, email)


def create_user(
    *,
    username: str,
    role: str,
    rfid: str,
    email: str,
    password: str,
) -> tuple[bool, str]:
    return user_service.create_user(
        username=username,
        role=role,
        rfid=rfid,
        email=email,
        password=password,
    )


def update_user_credentials(
    *,
    username: str,
    old_email: str,
    new_email: str,
    new_password: str | None,
) -> tuple[bool, str]:
    return user_service.update_user_credentials(
        username=username,
        old_email=old_email,
        new_email=new_email,
        new_password=new_password,
    )


def update_rfid(*, username: str, email: str, new_rfid: str) -> tuple[bool, str]:
    return user_service.update_rfid_for_user(username=username, email=email, new_rfid=new_rfid)


def delete_user(*, username: str, email: str) -> tuple[bool, str]:
    return user_service.delete_user(username=username, email=email)


def ensure_indexes_and_bootstrap() -> None:
    user_service.ensure_indexes_and_bootstrap()


def is_auth_backend_configured() -> bool:
    from dexia_robot_interface.db.mongo_client import is_mongodb_configured

    return is_mongodb_configured()
