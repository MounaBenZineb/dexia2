"""Détection d'objets réels via Gemini (generateContent + JSON structuré)."""

from __future__ import annotations

import json
import re
import time
from typing import Any

import cv2
import numpy as np
from google import genai
from google.genai import types

from pick_and_place.config import (
    GEMINI_API_KEY,
    GEMINI_FALLBACK_MODELS,
    GEMINI_MODEL,
    JPEG_QUALITY,
    MIN_CONFIDENCE,
    OBJECT_RESPONSE_SCHEMA,
    PICK_PLACE_PROMPT,
    REJECT_NAME_KEYWORDS,
)


class QuotaExceededError(Exception):
    """Quota API depasse (429)."""

    def __init__(
        self,
        message: str,
        retry_after_sec: float = 60.0,
        daily_limit: bool = False,
    ):
        super().__init__(message)
        self.retry_after_sec = retry_after_sec
        self.daily_limit = daily_limit


def parse_quota_info(exc: Exception) -> tuple[float, bool]:
    """
    Retourne (retry_after_sec, daily_limit).
    daily_limit=True : quota journalier epuise (attendre demain ou nouvelle cle).
    """
    text = str(exc)
    daily = (
        "PerDay" in text
        or "per day" in text.lower()
        or "GenerateRequestsPerDay" in text
    )

    m = re.search(r"retry in (\d+(?:\.\d+)?)s", text, re.IGNORECASE)
    if m:
        wait = float(m.group(1)) + 1.0
    else:
        m = re.search(r"'retryDelay':\s*'(\d+)s'", text)
        wait = float(m.group(1)) + 1.0 if m else 60.0

    if daily:
        # Le delai "retry in 50s" est trompeur pour le quota journalier
        return (max(300.0, wait), True)
    return (max(5.0, wait), False)


def parse_retry_after(exc: Exception, default: float = 60.0) -> float:
    wait, _ = parse_quota_info(exc)
    return wait if wait > 0 else default


def _is_quota_error(exc: Exception) -> bool:
    text = str(exc)
    return "429" in text or "RESOURCE_EXHAUSTED" in text or "quota" in text.lower()


def _is_not_found_error(exc: Exception) -> bool:
    text = str(exc)
    return "404" in text or "NOT_FOUND" in text


def _extract_json(text: str) -> list[dict[str, Any]]:
    text = (text or "").strip()
    if not text:
        return []

    fence = re.search(r"```(?:json)?\s*([\s\S]*?)\s*```", text)
    if fence:
        text = fence.group(1).strip()

    start = text.find("[")
    end = text.rfind("]")
    if start == -1 or end == -1:
        return []

    try:
        data = json.loads(text[start : end + 1])
    except json.JSONDecodeError:
        return []

    return data if isinstance(data, list) else []


def _normalize_bbox(obj: dict[str, Any]) -> dict[str, Any] | None:
    try:
        x_min = float(obj.get("x_min", obj.get("x_percent", 0)))
        y_min = float(obj.get("y_min", obj.get("y_percent", 0)))
        x_max = float(obj.get("x_max", x_min + 10))
        y_max = float(obj.get("y_max", y_min + 10))
        confidence = float(obj.get("confidence", 0.5))
    except (TypeError, ValueError):
        return None

    x_min = max(0.0, min(100.0, x_min))
    y_min = max(0.0, min(100.0, y_min))
    x_max = max(0.0, min(100.0, x_max))
    y_max = max(0.0, min(100.0, y_max))

    if x_max <= x_min:
        x_max = min(100.0, x_min + 5.0)
    if y_max <= y_min:
        y_max = min(100.0, y_min + 5.0)

    name = str(obj.get("name_fr") or obj.get("name") or "").strip()
    if not name:
        return None

    return {
        "name": name,
        "name_en": str(obj.get("name", name)).strip(),
        "x_min": round(x_min, 1),
        "y_min": round(y_min, 1),
        "x_max": round(x_max, 1),
        "y_max": round(y_max, 1),
        "confidence": round(confidence, 2),
        "pickable": True,
    }


def _is_rejected_name(name: str) -> bool:
    lower = name.lower().strip()
    tokens = set(re.split(r"[\s_-]+", lower))
    if lower in REJECT_NAME_KEYWORDS or tokens & REJECT_NAME_KEYWORDS:
        return True
    geometric_only = {"cube", "sphere", "cylinder", "box", "cylindre", "sphère"}
    if tokens and tokens <= geometric_only:
        return True
    return False


def _filter_objects(raw: list[dict[str, Any]]) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    for item in raw:
        if not isinstance(item, dict):
            continue
        norm = _normalize_bbox(item)
        if norm is None:
            continue
        if norm["confidence"] < MIN_CONFIDENCE:
            continue
        if _is_rejected_name(norm["name"]) or _is_rejected_name(norm["name_en"]):
            continue
        area = (norm["x_max"] - norm["x_min"]) * (norm["y_max"] - norm["y_min"])
        if area < 0.3:
            continue
        out.append(norm)
    return out


def _encode_frame(frame_bgr: np.ndarray, max_side: int = 640) -> bytes:
    h, w = frame_bgr.shape[:2]
    scale = min(1.0, max_side / max(h, w))
    if scale < 1.0:
        frame_bgr = cv2.resize(
            frame_bgr, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA
        )
    ok, buf = cv2.imencode(
        ".jpg", frame_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
    )
    if not ok:
        raise RuntimeError("Impossible d'encoder l'image JPEG")
    return buf.tobytes()


class GeminiVisionClient:
    """Détection d'objets réels avec boîtes englobantes."""

    def __init__(
        self,
        api_key: str = GEMINI_API_KEY,
        model: str = GEMINI_MODEL,
        fallback_models: tuple[str, ...] = GEMINI_FALLBACK_MODELS,
    ):
        self._client = genai.Client(
            api_key=api_key,
            http_options={"api_version": "v1beta"},
        )
        self._models = [model] + [m for m in fallback_models if m != model]
        self._model_index = 0
        self._blocked_until: dict[str, float] = {}
        self._disabled_models: set[str] = set()
        self._gen_config = types.GenerateContentConfig(
            response_mime_type="application/json",
            response_schema=OBJECT_RESPONSE_SCHEMA,
            temperature=0.2,
        )

    @property
    def model(self) -> str:
        return self._models[self._model_index]

    def is_blocked(self) -> bool:
        return time.monotonic() < self._blocked_until.get(self.model, 0.0)

    def blocked_seconds_left(self) -> float:
        return max(0.0, self._blocked_until.get(self.model, 0.0) - time.monotonic())

    def _block_model(self, model: str, seconds: float) -> None:
        self._blocked_until[model] = time.monotonic() + seconds

    def _next_available_model(self) -> str | None:
        for i, name in enumerate(self._models):
            if name in self._disabled_models:
                continue
            if time.monotonic() >= self._blocked_until.get(name, 0.0):
                self._model_index = i
                return name
        return None

    def detect_objects(self, frame_bgr: np.ndarray) -> list[dict[str, Any]]:
        model = self._next_available_model()
        if model is None:
            wait = max(
                self._blocked_until.get(m, 0.0) - time.monotonic() for m in self._models
            )
            raise QuotaExceededError(
                "Quota API epuise sur tous les modeles (gratuit: ~20 req/jour).",
                retry_after_sec=max(5.0, wait),
                daily_limit=True,
            )

        jpeg = _encode_frame(frame_bgr)
        contents = [
            types.Part.from_bytes(data=jpeg, mime_type="image/jpeg"),
            PICK_PLACE_PROMPT,
        ]

        try:
            response = self._client.models.generate_content(
                model=model,
                contents=contents,
                config=self._gen_config,
            )
        except Exception as exc:
            if _is_not_found_error(exc):
                self._disabled_models.add(model)
                next_model = self._next_available_model()
                if next_model:
                    return self.detect_objects(frame_bgr)
                raise RuntimeError(
                    f"Aucun modele Gemini disponible (dernier: {model})"
                ) from exc
            if _is_quota_error(exc):
                wait, daily = parse_quota_info(exc)
                self._block_model(model, wait)
                next_model = self._next_available_model()
                if next_model and next_model != model:
                    return self.detect_objects(frame_bgr)
                raise QuotaExceededError(
                    f"Quota epuise ({model}).",
                    retry_after_sec=wait,
                    daily_limit=daily,
                ) from exc
            raise

        text = response.text or "[]"
        raw = _extract_json(text)
        return _filter_objects(raw)
