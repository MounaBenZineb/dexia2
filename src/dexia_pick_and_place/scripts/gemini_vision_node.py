#!/usr/bin/env python3
"""
ROS 2 node: image USB + Gemini Robotics-ER 1.6.

- ``intent=pick`` (défaut via ``/nl_command``) : choix d'un ``object_id`` du catalogue
  -> publication sur ``/trigger_pick_place``.
- ``intent=describe`` (via ``/gemini_vision_request`` JSON) : inventaire / description
  de la scène sans déclencher de pick.

Réponses structurées sur ``/gemini_vision_answer`` (JSON) pour synchronisation avec l'agent vocal.

Catalogue aligné sur pick_place_node.cpp (kPickableCatalog).
"""
from __future__ import annotations

import json
import os
import re
import sys
import time
import uuid
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    from google import genai
    from google.genai import types
except ImportError:
    genai = None
    types = None

# Identiques a kPickableCatalog dans pick_place_node.cpp
CATALOG: frozenset[str] = frozenset(
    {
        "cube_red_1",
        "cylinder_green_2",
        "sphere_blue_3",
        "box_yellow_4",
        "cone_magenta_5",
    }
)


def _load_api_key() -> Optional[str]:
    for env in ("GEMINI_API_KEY", "GOOGLE_API_KEY"):
        v = os.environ.get(env, "").strip()
        if v:
            return v
    for root in (
        Path(os.environ.get("DEXIA_WORKSPACE", "")),
        Path.home() / "Desktop" / "ws_moveit",
    ):
        if not root or not root.is_dir():
            continue
        keyfile = root / ".gemini_api_key"
        if keyfile.is_file():
            try:
                text = keyfile.read_text(encoding="utf-8").strip().splitlines()
                if text:
                    return text[0].strip()
            except OSError:
                pass
    return None


def _extract_json_object(text: str) -> Optional[Dict[str, Any]]:
    """Extrait un objet JSON depuis la reponse (markdown ou texte libre)."""
    if not text:
        return None
    s = text.strip()
    fence = re.search(r"```(?:json)?\s*([\s\S]*?)\s*```", s, re.IGNORECASE)
    if fence:
        s = fence.group(1).strip()
    start = s.find("{")
    end = s.rfind("}")
    if start == -1 or end == -1 or end <= start:
        return None
    blob = s[start : end + 1]
    try:
        return json.loads(blob)
    except json.JSONDecodeError:
        return None


def _video_backends(prefer_v4l2: bool) -> List[int]:
    if sys.platform.startswith("linux") and prefer_v4l2:
        return [int(cv2.CAP_V4L2), int(cv2.CAP_ANY)]
    return [int(cv2.CAP_ANY)]


def _open_video_capture(source: Union[int, str], prefer_v4l2: bool, logger):
    for api in _video_backends(prefer_v4l2):
        cap = (
            cv2.VideoCapture(source, api)
            if isinstance(source, int)
            else cv2.VideoCapture(source, api)
        )
        if cap.isOpened():
            return cap
        cap.release()
    kind = f"index {source}" if isinstance(source, int) else str(source)
    logger.warning(
        f"Camera: impossible d'ouvrir ({kind}). Verifiez video groupe, cable USB, /dev/video*."
    )
    return None


def _read_stable_frame(cap, warmup_reads: int, warmup_delay_sec: float, logger) -> Optional[Any]:
    frame = None
    for _attempt in range(max(1, warmup_reads)):
        ret, frame = cap.read()
        if ret and frame is not None and frame.size > 0:
            return frame
        time.sleep(max(0.0, warmup_delay_sec))
    logger.warning(
        "Camera: ouverte mais aucune frame valide apres warmup — essayez camera_index ou camera_device."
    )
    return None


def _capture_jpeg_bytes(
    camera_index: int,
    camera_device: str,
    prefer_v4l2: bool,
    warmup_reads: int,
    warmup_delay_sec: float,
    logger,
) -> Optional[bytes]:
    device = (camera_device or "").strip()
    sources: List[Union[int, str]]
    if device:
        sources = [device]
    elif camera_index >= 0:
        sources = [camera_index]
    else:
        sources = list(range(16))

    for src in sources:
        cap = _open_video_capture(src, prefer_v4l2, logger)
        if cap is None:
            continue
        try:
            frame = _read_stable_frame(cap, warmup_reads, warmup_delay_sec, logger)
        finally:
            cap.release()
        if frame is None:
            continue
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if ok:
            label = f"index {src}" if isinstance(src, int) else src
            logger.info(f"Camera OK ({label}), frame {frame.shape[1]}x{frame.shape[0]}")
            return buf.tobytes()
    return None


def _new_request_id() -> str:
    return str(uuid.uuid4())


class GeminiVisionNode(Node):
    def __init__(self) -> None:
        super().__init__("gemini_vision_node")

        self.declare_parameter("camera_index", -1)
        self.declare_parameter("camera_device", "")
        self.declare_parameter("prefer_v4l2", True)
        self.declare_parameter("camera_warmup_reads", 10)
        self.declare_parameter("camera_warmup_delay_sec", 0.05)
        self.declare_parameter("model_name", "gemini-robotics-er-1.6-preview")
        self.declare_parameter("thinking_budget", 0)
        self.declare_parameter("min_confidence", 0.0)
        self.declare_parameter("command_topic", "/nl_command")
        self.declare_parameter("trigger_topic", "/trigger_pick_place")
        self.declare_parameter("request_topic", "/gemini_vision_request")
        self.declare_parameter("answer_topic", "/gemini_vision_answer")
        self.declare_parameter("temperature", 1.0)
        self.declare_parameter("log_raw_response", True)
        self.declare_parameter("raw_log_max_chars", 8000)

        cmd_topic = self.get_parameter("command_topic").get_parameter_value().string_value
        req_topic = self.get_parameter("request_topic").get_parameter_value().string_value
        ans_topic = self.get_parameter("answer_topic").get_parameter_value().string_value
        trig_topic = self.get_parameter("trigger_topic").get_parameter_value().string_value
        self._trigger_topic = trig_topic
        self._answer_topic = ans_topic

        self._trigger_pub = self.create_publisher(String, trig_topic, 10)
        self._answer_pub = self.create_publisher(String, ans_topic, 10)
        self.create_subscription(String, cmd_topic, self._nl_command_callback, 10)
        self.create_subscription(String, req_topic, self._request_callback, 10)

        if genai is None or types is None:
            self.get_logger().error(
                "SDK google-genai manquant. Installez: pip install -U google-genai"
            )
            self._client = None
            self._types = None
            return

        api_key = _load_api_key()
        if not api_key:
            self.get_logger().error(
                "Cle API absente. Definissez GEMINI_API_KEY ou GOOGLE_API_KEY, "
                "ou creez .gemini_api_key a la racine du workspace."
            )
            self._client = None
            self._types = None
            return

        self._client = genai.Client(api_key=api_key, http_options={"api_version": "v1alpha"})
        self._types = types
        self.get_logger().info(
            f"Gemini Robotics pret — NL: {cmd_topic} | request: {req_topic} | "
            f"answer: {ans_topic} | trigger: {trig_topic} | catalogue: {sorted(CATALOG)}"
        )

    def _read_bool_parameter(self, name: str, default: bool) -> bool:
        from rcl_interfaces.msg import ParameterType

        pv = self.get_parameter(name).get_parameter_value()
        if pv.type == ParameterType.PARAMETER_BOOL:
            return bool(pv.bool_value)
        if pv.type == ParameterType.PARAMETER_STRING:
            s = (pv.string_value or "").strip().lower()
            if s in ("1", "true", "yes", "on"):
                return True
            if s in ("0", "false", "no", "off", ""):
                return False
        if pv.type == ParameterType.PARAMETER_INTEGER:
            return bool(pv.integer_value)
        return default

    def _read_int_parameter(self, name: str, default: int) -> int:
        from rcl_interfaces.msg import ParameterType

        pv = self.get_parameter(name).get_parameter_value()
        try:
            if pv.type == ParameterType.PARAMETER_INTEGER:
                return int(pv.integer_value)
            if pv.type == ParameterType.PARAMETER_STRING:
                s = (pv.string_value or "").strip()
                if s:
                    return int(float(s))
            if pv.type == ParameterType.PARAMETER_DOUBLE:
                return int(pv.double_value)
        except (ValueError, TypeError):
            pass
        return default

    def _read_double_parameter(self, name: str, default: float) -> float:
        from rcl_interfaces.msg import ParameterType

        pv = self.get_parameter(name).get_parameter_value()
        try:
            if pv.type == ParameterType.PARAMETER_DOUBLE:
                return float(pv.double_value)
            if pv.type == ParameterType.PARAMETER_INTEGER:
                return float(pv.integer_value)
            if pv.type == ParameterType.PARAMETER_STRING:
                s = (pv.string_value or "").strip()
                if s:
                    return float(s)
        except (ValueError, TypeError):
            pass
        return default

    def _emit_answer(self, payload: Dict[str, Any]) -> None:
        try:
            body = json.dumps(payload, ensure_ascii=False)
        except (TypeError, ValueError):
            body = json.dumps({"ok": False, "error": "serialization_failed"}, ensure_ascii=False)
        m = String()
        m.data = body
        self._answer_pub.publish(m)
        self.get_logger().info(f"Publie {self._answer_topic}: ok={payload.get('ok')!r}")

    def _log_er_terminal(self, tag: str, text: str, max_chars: int) -> None:
        if not text:
            return
        snippet = text if len(text) <= max_chars else text[:max_chars] + "…[truncated]"
        print(f"{tag} {snippet}", flush=True)

    def _nl_command_callback(self, msg: String) -> None:
        text = (msg.data or "").strip()
        if not text:
            return
        rid = f"nl_legacy_{uuid.uuid4().hex[:12]}"
        self._run_vision(rid, "pick", text)

    def _request_callback(self, msg: String) -> None:
        raw = (msg.data or "").strip()
        if not raw:
            return
        try:
            req = json.loads(raw)
        except json.JSONDecodeError as e:
            self._emit_answer(
                {
                    "request_id": "",
                    "intent": "unknown",
                    "ok": False,
                    "raw_text": "",
                    "answer": "",
                    "objects": [],
                    "object_id": None,
                    "confidence": None,
                    "error": f"invalid_json_request: {e}",
                }
            )
            self.get_logger().error(f"Requete JSON invalide sur request_topic: {e}")
            return

        rid = str(req.get("request_id") or "").strip() or _new_request_id()
        intent = str(req.get("intent") or "pick").strip().lower()
        if intent not in ("pick", "describe"):
            self._emit_answer(
                {
                    "request_id": rid,
                    "intent": intent,
                    "ok": False,
                    "raw_text": "",
                    "answer": "",
                    "objects": [],
                    "object_id": None,
                    "confidence": None,
                    "error": f"unsupported_intent:{intent}",
                }
            )
            self.get_logger().error(f"Intent non supporte: {intent!r}")
            return
        text = str(req.get("text") or req.get("phrase") or "").strip()
        if not text:
            self._emit_answer(
                {
                    "request_id": rid,
                    "intent": intent,
                    "ok": False,
                    "raw_text": "",
                    "answer": "",
                    "objects": [],
                    "object_id": None,
                    "confidence": None,
                    "error": "empty_text",
                }
            )
            return
        self._run_vision(rid, intent, text)

    def _build_pick_prompt(self, user_command: str) -> str:
        catalog_lines = "\n".join(f"- {oid}" for oid in sorted(CATALOG))
        return f"""You are a robotics vision-language assistant.

User command (natural language): "{user_command}"

You are given a JPEG image of the robot workspace.

Pick EXACTLY ONE object id from this closed catalog (ids are fixed strings):
{catalog_lines}

Rules:
- Match the user command to the best catalog id using color/shape cues visible in the image.
- If uncertain, choose the single best guess and lower confidence.
- Respond with ONLY one JSON object (no markdown fences, no extra text) with keys:
  - "object_id": string, one of the catalog ids above
  - "label": short English description of what you matched
  - "confidence": number from 0 to 1
  - "point": optional [y, x] normalized 0-1000 for the object center in the image (integers), or null if unknown

Example: {{"object_id":"cylinder_green_2","label":"green cylinder","confidence":0.82,"point":[520,310]}}
"""

    def _build_describe_prompt(self, user_command: str) -> str:
        catalog_lines = "\n".join(f"- {oid}" for oid in sorted(CATALOG))
        return f"""You are a robotics vision-language assistant for a real robot camera.

User question (natural language): "{user_command}"

You are given a JPEG image of the robot workspace (table, objects).

Task: describe what you see and map visible objects to the fixed catalog when possible.
Do NOT suggest picking or moving; only perception / description.

Closed catalog ids (use ONLY these strings as catalog_id when an object clearly matches):
{catalog_lines}

Rules:
- Respond with ONLY one JSON object (no markdown fences, no extra text) with keys:
  - "answer": string in French (2-6 short sentences) describing colors, shapes, approximate layout, and uncertainty.
  - "objects": array of visible catalog items. Each element:
      {{"catalog_id": "<one of the ids above>", "label": "short description", "confidence": 0..1}}
    Use an empty array if nothing from the catalog is clearly visible.
  - "notes": optional string in French for caveats (blur, occlusion, lighting).

Example:
{{"answer":"Je vois une sphere bleue au centre et un cube rouge a gauche.","objects":[{{"catalog_id":"sphere_blue_3","label":"sphere bleue","confidence":0.88}}],"notes":"Arriere-plan partiellement occulte."}}
"""

    def _run_vision(self, request_id: str, intent: str, user_command: str) -> None:
        if self._client is None or self._types is None:
            self.get_logger().warn("Client Gemini non initialise — commande ignoree.")
            self._emit_answer(
                {
                    "request_id": request_id,
                    "intent": intent,
                    "ok": False,
                    "raw_text": "",
                    "answer": "",
                    "objects": [],
                    "object_id": None,
                    "confidence": None,
                    "error": "gemini_client_unavailable",
                }
            )
            return

        self.get_logger().info(
            f"Vision request request_id={request_id!r} intent={intent!r} text={user_command!r}"
        )

        camera_index = self._read_int_parameter("camera_index", -1)
        camera_device = self.get_parameter("camera_device").get_parameter_value().string_value or ""
        prefer_v4l2 = self._read_bool_parameter("prefer_v4l2", True)
        warmup_reads = self._read_int_parameter("camera_warmup_reads", 10)
        warmup_delay = self._read_double_parameter("camera_warmup_delay_sec", 0.05)
        model_name = self.get_parameter("model_name").get_parameter_value().string_value
        thinking_budget = self._read_int_parameter("thinking_budget", 0)
        min_conf = self._read_double_parameter("min_confidence", 0.0)
        temperature = self._read_double_parameter("temperature", 1.0)
        log_raw = self._read_bool_parameter("log_raw_response", True)
        raw_max = self._read_int_parameter("raw_log_max_chars", 8000)

        jpeg = _capture_jpeg_bytes(
            camera_index,
            camera_device,
            prefer_v4l2,
            warmup_reads,
            warmup_delay,
            self.get_logger(),
        )
        if not jpeg:
            err = "no_camera_frame"
            self.get_logger().error(
                "Aucune image camera. Verifiez USB, permissions video, ou camera_index."
            )
            self._emit_answer(
                {
                    "request_id": request_id,
                    "intent": intent,
                    "ok": False,
                    "raw_text": "",
                    "answer": "",
                    "objects": [],
                    "object_id": None,
                    "confidence": None,
                    "error": err,
                }
            )
            return

        prompt = (
            self._build_pick_prompt(user_command)
            if intent == "pick"
            else self._build_describe_prompt(user_command)
        )

        self.get_logger().info(f"Appel API model={model_name!r} intent={intent} thinking_budget={thinking_budget}")

        try:
            thinking_cfg = self._types.ThinkingConfig(thinking_budget=thinking_budget)
            cfg = self._types.GenerateContentConfig(
                temperature=temperature,
                thinking_config=thinking_cfg,
            )
            image_part = self._types.Part.from_bytes(data=jpeg, mime_type="image/jpeg")
            response = self._client.models.generate_content(
                model=model_name,
                contents=[image_part, prompt],
                config=cfg,
            )
            raw = (response.text or "").strip()
        except Exception as exc:
            self.get_logger().error(f"Erreur API Gemini: {exc}")
            self._emit_answer(
                {
                    "request_id": request_id,
                    "intent": intent,
                    "ok": False,
                    "raw_text": "",
                    "answer": "",
                    "objects": [],
                    "object_id": None,
                    "confidence": None,
                    "error": f"api_error:{exc}",
                }
            )
            return

        if log_raw:
            self._log_er_terminal("[GEMINI_ER_RAW]", raw, raw_max)
            self.get_logger().info(f"[GEMINI_ER_RAW] len={len(raw)}")

        data = _extract_json_object(raw)
        if not data:
            self.get_logger().error(f"Reponse non-JSON: {raw[:500]!r}")
            self._emit_answer(
                {
                    "request_id": request_id,
                    "intent": intent,
                    "ok": False,
                    "raw_text": raw[: raw_max * 2] if raw else "",
                    "answer": "",
                    "objects": [],
                    "object_id": None,
                    "confidence": None,
                    "error": "non_json_response",
                }
            )
            return

        if log_raw:
            try:
                self._log_er_terminal("[GEMINI_ER_JSON]", json.dumps(data, ensure_ascii=False), raw_max)
            except (TypeError, ValueError):
                pass

        if intent == "describe":
            answer = str(data.get("answer") or "").strip()
            objects = data.get("objects")
            if not isinstance(objects, list):
                objects = []
            cleaned: List[Dict[str, Any]] = []
            for ob in objects:
                if not isinstance(ob, dict):
                    continue
                cid = str(ob.get("catalog_id") or ob.get("object_id") or "").strip()
                if cid not in CATALOG:
                    continue
                try:
                    c = float(ob.get("confidence", 0.5))
                except (TypeError, ValueError):
                    c = 0.0
                cleaned.append(
                    {
                        "catalog_id": cid,
                        "label": str(ob.get("label") or ""),
                        "confidence": c,
                    }
                )
            payload = {
                "request_id": request_id,
                "intent": "describe",
                "ok": True,
                "raw_text": raw[: raw_max * 2] if raw else "",
                "answer": answer,
                "objects": cleaned,
                "object_id": None,
                "confidence": None,
                "error": None,
                "notes": str(data.get("notes") or "") or None,
            }
            if log_raw and answer:
                self._log_er_terminal("[GEMINI_ER_ANSWER]", answer, raw_max)
            self._emit_answer(payload)
            return

        # intent == pick
        oid = str(data.get("object_id", "")).strip()
        conf = data.get("confidence", 0.5)
        try:
            conf_f = float(conf)
        except (TypeError, ValueError):
            conf_f = 0.0

        if oid not in CATALOG:
            self.get_logger().error(f"object_id hors catalogue: {oid!r} | JSON={data}")
            self._emit_answer(
                {
                    "request_id": request_id,
                    "intent": "pick",
                    "ok": False,
                    "raw_text": raw[: raw_max * 2] if raw else "",
                    "answer": str(data.get("label") or ""),
                    "objects": [],
                    "object_id": oid or None,
                    "confidence": conf_f,
                    "error": "object_id_not_in_catalog",
                }
            )
            return
        if conf_f < min_conf:
            self.get_logger().error(
                f"Confiance {conf_f:.3f} < min_confidence {min_conf:.3f} — refuse: {oid}"
            )
            self._emit_answer(
                {
                    "request_id": request_id,
                    "intent": "pick",
                    "ok": False,
                    "raw_text": raw[: raw_max * 2] if raw else "",
                    "answer": str(data.get("label") or ""),
                    "objects": [],
                    "object_id": oid,
                    "confidence": conf_f,
                    "error": "below_min_confidence",
                }
            )
            return

        summary = f"{oid} ({data.get('label')!r}, conf={conf_f:.2f})"
        if log_raw:
            self._log_er_terminal("[GEMINI_ER_ANSWER]", summary, raw_max)

        self.get_logger().info(
            f"Choix Gemini: object_id={oid} confidence={conf_f:.3f} label={data.get('label')!r} "
            f"point={data.get('point')}"
        )

        self._emit_answer(
            {
                "request_id": request_id,
                "intent": "pick",
                "ok": True,
                "raw_text": raw[: raw_max * 2] if raw else "",
                "answer": str(data.get("label") or ""),
                "objects": [
                    {
                        "catalog_id": oid,
                        "label": str(data.get("label") or ""),
                        "confidence": conf_f,
                    }
                ],
                "object_id": oid,
                "confidence": conf_f,
                "error": None,
            }
        )

        out = String()
        out.data = oid
        self._trigger_pub.publish(out)
        self.get_logger().info(f"Publie sur {self._trigger_topic}: {oid}")


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = GeminiVisionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
