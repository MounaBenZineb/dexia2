"""Gemini Live API — flux vidéo continu (pas d'images snapshot)."""

from __future__ import annotations

import asyncio
from typing import Callable, Optional

import cv2
import numpy as np
from google import genai
from google.genai import types

from pick_and_place.config import (
    GEMINI_API_KEY,
    GEMINI_LIVE_FALLBACK_MODELS,
    GEMINI_LIVE_MODEL,
    JPEG_QUALITY,
    LIVE_DETECTION_PROMPT,
)
from pick_and_place.gemini_vision import (
    QuotaExceededError,
    _encode_frame,
    _extract_json,
    _filter_objects,
    parse_quota_info,
    _is_not_found_error,
    _is_quota_error,
)

OnObjects = Callable[[list[dict]], None]
OnStatus = Callable[[str, str], None]
FrameProvider = Callable[[], Optional[np.ndarray]]


class GeminiLiveVisionClient:
    """
    Session Live : envoi continu de frames vidéo + requêtes JSON périodiques.

    Modèle par défaut : gemini-2.0-flash-live-001 (vidéo + texte).
    Surcharge via paramètre / GEMINI_LIVE_MODEL (ex. gemini-2.5-flash-preview).
    """

    def __init__(
        self,
        api_key: str = GEMINI_API_KEY,
        model: str = GEMINI_LIVE_MODEL,
        fallback_models: tuple[str, ...] = GEMINI_LIVE_FALLBACK_MODELS,
        video_fps: float = 1.0,
        detection_interval_sec: float = 8.0,
    ) -> None:
        self._client = genai.Client(
            api_key=api_key,
            http_options={"api_version": "v1beta"},
        )
        self._models = [model] + [m for m in fallback_models if m != model]
        self._model_index = 0
        self._video_fps = max(0.25, min(5.0, float(video_fps)))
        self._detection_interval = max(2.0, float(detection_interval_sec))
        self._live_config = types.LiveConnectConfig(
            response_modalities=["TEXT"],
        )

    @property
    def model(self) -> str:
        return self._models[self._model_index]

    def _model_name(self) -> str:
        m = self.model
        return m if m.startswith("models/") else f"models/{m}"

    async def run(
        self,
        get_frame: FrameProvider,
        on_objects: OnObjects,
        on_status: OnStatus,
        stop_event: asyncio.Event,
    ) -> None:
        """Boucle principale : connexion Live + stream vidéo jusqu'à stop_event."""
        last_error: Optional[Exception] = None
        for i, _name in enumerate(self._models):
            self._model_index = i
            try:
                await self._run_session(get_frame, on_objects, on_status, stop_event)
                return
            except Exception as exc:
                last_error = exc
                if _is_not_found_error(exc) and i + 1 < len(self._models):
                    on_status("model_fallback", self.model)
                    continue
                if _is_quota_error(exc):
                    wait, daily = parse_quota_info(exc)
                    raise QuotaExceededError(
                        str(exc), retry_after_sec=wait, daily_limit=daily
                    ) from exc
                raise
        if last_error:
            raise last_error

    async def _run_session(
        self,
        get_frame: FrameProvider,
        on_objects: OnObjects,
        on_status: OnStatus,
        stop_event: asyncio.Event,
    ) -> None:
        model = self._model_name()
        on_status("live_connecting", model)

        async with self._client.aio.live.connect(
            model=model, config=self._live_config
        ) as session:
            on_status("live_connected", model)

            stream_task = asyncio.create_task(
                self._video_stream_loop(session, get_frame, stop_event)
            )
            detect_task = asyncio.create_task(
                self._detection_loop(session, on_objects, on_status, stop_event)
            )

            try:
                await asyncio.gather(stream_task, detect_task)
            finally:
                for t in (stream_task, detect_task):
                    if not t.done():
                        t.cancel()
                        try:
                            await t
                        except asyncio.CancelledError:
                            pass

    async def _video_stream_loop(
        self,
        session,
        get_frame: FrameProvider,
        stop_event: asyncio.Event,
    ) -> None:
        """Envoie des frames JPEG en continu (flux vidéo ~1 FPS recommandé par Google)."""
        interval = 1.0 / self._video_fps
        while not stop_event.is_set():
            frame = await asyncio.to_thread(get_frame)
            if frame is not None:
                try:
                    jpeg = await asyncio.to_thread(_encode_frame, frame, 768)
                    await session.send_realtime_input(
                        media=types.Blob(data=jpeg, mime_type="image/jpeg")
                    )
                except Exception:
                    pass
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=interval)
                break
            except asyncio.TimeoutError:
                continue

    async def _detection_loop(
        self,
        session,
        on_objects: OnObjects,
        on_status: OnStatus,
        stop_event: asyncio.Event,
    ) -> None:
        """Demande périodiquement une liste d'objets JSON (le modèle voit le flux vidéo)."""
        await asyncio.sleep(1.5)
        while not stop_event.is_set():
            on_status("live_analyzing", self.model)
            try:
                objects = await self._request_objects_json(session)
                on_objects(objects)
                on_status("ok", f"{len(objects)} objets (live)")
            except QuotaExceededError:
                raise
            except Exception as exc:
                if _is_quota_error(exc):
                    wait, daily = parse_quota_info(exc)
                    raise QuotaExceededError(
                        str(exc), retry_after_sec=wait, daily_limit=daily
                    ) from exc
                on_status("error", str(exc)[:120])

            try:
                await asyncio.wait_for(
                    stop_event.wait(), timeout=self._detection_interval
                )
                break
            except asyncio.TimeoutError:
                continue

    async def _request_objects_json(self, session) -> list[dict]:
        prompt = (
            LIVE_DETECTION_PROMPT
            + "\n\nRéponds UNIQUEMENT avec un tableau JSON valide, sans markdown."
        )
        await session.send_client_content(
            turns=types.Content(parts=[types.Part(text=prompt)]),
            turn_complete=True,
        )

        chunks: list[str] = []
        turn = session.receive()
        async for response in turn:
            if response.text:
                chunks.append(response.text)

        text = "".join(chunks)
        raw = _extract_json(text)
        if not raw and text.strip():
            raw = _extract_json(_strip_prose(text))
        return _filter_objects(raw)


def _strip_prose(text: str) -> str:
    """Retire le texte avant/après le JSON si le modèle ajoute du commentaire."""
    start = text.find("[")
    end = text.rfind("]")
    if start >= 0 and end > start:
        return text[start : end + 1]
    return text
