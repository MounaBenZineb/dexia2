#!/usr/bin/env python3
"""Commande vocale pick-and-place : Gemini Live audio -> /pick_place/command."""

from __future__ import annotations

import asyncio
import ctypes
import json
import os
import threading
import time
from typing import Optional

import numpy as np
import rclpy
import sounddevice as sd
from google import genai
from google.genai import types
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from pick_and_place.config import GEMINI_API_KEY, GEMINI_LIVE_MODEL

RATE_IN = 16000
RATE_OUT = 24000
_CHUNK_RAW = os.environ.get("DEXIA_SD_CHUNK_IN", "").strip()
CHUNK_IN = int(_CHUNK_RAW) if _CHUNK_RAW.isdigit() else 3200
CHUNK_IN = max(512, min(CHUNK_IN, 6400))
_USE_HIGH_AUDIO_LATENCY = os.environ.get("DEXIA_SD_HIGH_LATENCY", "1").strip().lower() not in (
    "0",
    "false",
    "no",
    "off",
)
_SUPPRESS_ALSA_STDERR = os.environ.get("DEXIA_SUPPRESS_ALSA_STDERR", "1").strip().lower() not in (
    "0",
    "false",
    "no",
    "off",
)
GEMINI_TTS_VOICE = (os.environ.get("DEXIA_TTS_VOICE", "Kore") or "Kore").strip()
PLAYBACK_LEVEL = float(os.environ.get("DEXIA_PLAYBACK_LEVEL", "0.9"))
_SILENCE_FRAME = bytes(CHUNK_IN * 2)

_mic_queue: Optional[asyncio.Queue] = None
_dexia_speaking = threading.Event()
_ALSA_ERR_HANDLER = None


def _install_alsa_silencer() -> None:
    global _ALSA_ERR_HANDLER
    if not _SUPPRESS_ALSA_STDERR or _ALSA_ERR_HANDLER is not None:
        return
    try:
        asound = ctypes.cdll.LoadLibrary("libasound.so.2")
    except OSError:
        return

    _ErrCb = ctypes.CFUNCTYPE(
        None,
        ctypes.c_char_p,
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_int,
        ctypes.c_char_p,
    )

    @_ErrCb
    def _silent(_file, _line, _func, _err, _fmt):
        return

    _ALSA_ERR_HANDLER = _silent
    try:
        asound.snd_lib_error_set_handler(_ALSA_ERR_HANDLER)
    except (AttributeError, ctypes.ArgumentError, OSError):
        _ALSA_ERR_HANDLER = None


def _mic_cb(indata, _frames, _time, _status) -> None:
    if _dexia_speaking.is_set():
        return
    raw = (indata[:, 0] * 32767).astype(np.int16).tobytes()
    if _mic_queue is not None:
        try:
            _mic_queue.put_nowait(raw)
        except asyncio.QueueFull:
            pass


def _open_input_stream() -> sd.InputStream:
    kw: dict = dict(
        samplerate=RATE_IN,
        channels=1,
        dtype="float32",
        blocksize=CHUNK_IN,
        callback=_mic_cb,
    )
    if _USE_HIGH_AUDIO_LATENCY:
        kw["latency"] = "high"
    try:
        return sd.InputStream(**kw)
    except TypeError:
        kw.pop("latency", None)
        return sd.InputStream(**kw)


def _soften_playback_pcm(pcm: np.ndarray) -> np.ndarray:
    if pcm.size == 0:
        return pcm
    x = np.clip(pcm.astype(np.float64) * PLAYBACK_LEVEL, -1.0, 1.0)
    n = int(RATE_OUT * 0.009)
    n = min(n, len(x) // 4) if len(x) > 8 else 0
    if n > 1:
        ramp = np.linspace(0.0, 1.0, n, dtype=np.float64)
        x[:n] *= ramp
        x[-n:] *= ramp[::-1]
    return x.astype(np.float32)


def _play_blocking(pcm: np.ndarray) -> None:
    try:
        if _USE_HIGH_AUDIO_LATENCY:
            sd.play(pcm, samplerate=RATE_OUT, blocking=True, latency="high")
        else:
            sd.play(pcm, samplerate=RATE_OUT, blocking=True)
    except TypeError:
        sd.play(pcm, samplerate=RATE_OUT, blocking=True)


class AudioPlayer:
    def __init__(self) -> None:
        self._q: asyncio.Queue = asyncio.Queue()
        self._turn_done = asyncio.Event()

    def enqueue(self, raw: bytes) -> None:
        try:
            self._q.put_nowait(raw)
        except asyncio.QueueFull:
            pass

    def end_of_turn(self) -> None:
        self._turn_done.set()

    async def run(self) -> None:
        loop = asyncio.get_event_loop()
        while True:
            chunk = await self._q.get()
            if chunk is None:
                break
            buffer = bytearray(chunk)
            gap_s = float(os.environ.get("DEXIA_TTS_TURN_GAP_S", "0.14"))
            while True:
                try:
                    nxt = await asyncio.wait_for(self._q.get(), timeout=gap_s)
                except asyncio.TimeoutError:
                    if self._turn_done.is_set():
                        break
                    continue
                if nxt is None:
                    self._q.put_nowait(None)
                    break
                buffer.extend(nxt)

            _dexia_speaking.set()
            pcm = np.frombuffer(bytes(buffer), dtype=np.int16).astype(np.float32) / 32768.0
            pcm = _soften_playback_pcm(pcm)
            try:
                await loop.run_in_executor(None, lambda p=pcm: _play_blocking(p))
            finally:
                _dexia_speaking.clear()
            self._turn_done.clear()

    def stop(self) -> None:
        try:
            self._q.put_nowait(None)
        except Exception:
            pass


class VoicePickPlaceNode(Node):
  """ROS : objets detectes + publication commandes pick-place."""

  def __init__(self) -> None:
    super().__init__("voice_pick_place_node")
    self.declare_parameter("pick_command_topic", "/pick_place/command")
    self.declare_parameter("pick_status_topic", "/pick_place/status")
    self.declare_parameter("detected_objects_topic", "/detected_objects")
    self.declare_parameter("gemini_live_model", GEMINI_LIVE_MODEL)

    cmd_topic = str(self.get_parameter("pick_command_topic").value)
    status_topic = str(self.get_parameter("pick_status_topic").value)
    det_topic = str(self.get_parameter("detected_objects_topic").value)
    self._live_model = str(self.get_parameter("gemini_live_model").value).strip()

    self._lock = threading.Lock()
    self._object_names: list[str] = []
    self._last_status = ""

    self._cmd_pub = self.create_publisher(String, cmd_topic, 10)
    self.create_subscription(String, det_topic, self._on_detected_objects, 10)
    self.create_subscription(String, status_topic, self._on_pick_status, 10)

    self.get_logger().info(
      f"Voice pick-place pret | ecoute micro | objets={det_topic} | commande={cmd_topic}"
    )

  def _on_detected_objects(self, msg: String) -> None:
    try:
      data = json.loads(msg.data)
    except json.JSONDecodeError:
      return
    if not isinstance(data, list):
      return
    names: list[str] = []
    for item in data:
      if not isinstance(item, dict):
        continue
      n = str(item.get("name_fr") or item.get("name") or "").strip()
      if n and n not in names:
        names.append(n)
    with self._lock:
      self._object_names = names
    if names:
      self.get_logger().info(f"Objets visibles: {', '.join(names)}")

  def _on_pick_status(self, msg: String) -> None:
    try:
      data = json.loads(msg.data)
      status = str(data.get("status", ""))
      detail = str(data.get("detail", ""))
    except json.JSONDecodeError:
      status = msg.data
      detail = ""
    with self._lock:
      self._last_status = f"{status}:{detail}" if detail else status

  def get_visible_objects(self) -> dict:
    """Liste les objets actuellement detectes sur la table par la camera."""
    with self._lock:
      names = list(self._object_names)
    return {
      "status": "ok" if names else "empty",
      "objects": names,
      "message": (
        "Objets visibles: " + ", ".join(names)
        if names
        else "Aucun objet detecte pour l'instant."
      ),
    }

  def pick_and_place(self, object: str, zone: str = "right") -> dict:
    """Prend l'objet nomme et le depose dans la zone (right, left, front, center, back)."""
    obj = str(object).strip()
    place = str(zone).strip().lower() or "right"
    if not obj:
      return {"status": "error", "message": "Nom d'objet vide."}

    payload = json.dumps({"object": obj, "place": place}, ensure_ascii=False)
    out = String()
    out.data = payload
    self._cmd_pub.publish(out)
    self.get_logger().info(f"Commande vocale publiee: {payload}")

    with self._lock:
      visible = list(self._object_names)

    return {
      "status": "sent",
      "object": obj,
      "place": place,
      "visible_objects": visible,
      "message": f"Commande envoyee: prendre {obj} et deposer a {place}.",
    }


SYSTEM_PROMPT_TEMPLATE = """Tu es Dexia, un bras robotique pick-and-place reel commande par la voix.

IMPORTANT — TU N'ES PAS un assistant generique. Tu controles un VRAI bras qui bouge.
Tu reponds UNIQUEMENT en francais (ou darja tunisienne), JAMAIS en anglais.
JAMAIS de "thinking", "reasoning", "acknowledgement" — reponses tres courtes et directes.

OBJETS VISIBLES SUR LA TABLE (camera en direct) : {objects}

QUAND L'UTILISATEUR DEMANDE DE PRENDRE/DEPLACER UN OBJET :
1. Exemples : "prends le marqueur et mets-le a droite", "jib el bouteille lal gauche",
   "deplace la telecommande vers le centre", "pose le stylo devant".
2. Appelle l'outil pick_and_place(object, zone).
3. zone = right (droite) | left (gauche) | front (devant) | center (centre) | back (derriere).
4. object = nom francais simple (marqueur, bouteille, telecommande, stylo...).
5. Si l'objet n'est pas visible, dis-le brievement et liste ce que tu vois.

POUR LISTER LES OBJETS : utilise get_visible_objects() OU lis la liste ci-dessus.

REGLES DE PAROLE :
- 1 ou 2 phrases courtes, francais simple.
- Apres avoir appele pick_and_place : dis juste "C'est parti" ou "Je prends le X, vers la zone".
- AUCUN texte en anglais. AUCUN markdown. AUCUN "thinking".

Au demarrage : dis brievement bonjour et que tu vois la table.
"""


async def audio_in_task(session) -> None:
  while True:
    try:
      data = await asyncio.wait_for(_mic_queue.get(), timeout=0.2)
      await session.send_realtime_input(
        audio=types.Blob(data=data, mime_type="audio/pcm;rate=16000")
      )
    except asyncio.TimeoutError:
      continue
    except Exception as exc:
      print(f"[mic] {exc}", flush=True)
      break


async def keepalive_task(session) -> None:
  while True:
    await asyncio.sleep(5)
    if not _dexia_speaking.is_set():
      try:
        await session.send_realtime_input(
          audio=types.Blob(data=_SILENCE_FRAME, mime_type="audio/pcm;rate=16000")
        )
      except Exception:
        break


async def audio_out_task(session, ros_node: VoicePickPlaceNode, player: AudioPlayer) -> None:
  try:
    while True:
      async for response in session.receive():
        sc = response.server_content
        if sc and sc.model_turn:
          for part in sc.model_turn.parts:
            if part.inline_data and part.inline_data.data:
              player.enqueue(bytes(part.inline_data.data))
            elif part.text:
              print(f"[DEXIA] {part.text}", flush=True)
        if sc and bool(getattr(sc, "turn_complete", False)):
          player.end_of_turn()

        if response.tool_call:
          results = []
          for fc in response.tool_call.function_calls:
            if fc.name == "pick_and_place":
              a = fc.args or {}
              res = ros_node.pick_and_place(
                object=str(a.get("object", a.get("objet", ""))),
                zone=str(a.get("zone", a.get("place", "right"))),
              )
            elif fc.name == "get_visible_objects":
              res = ros_node.get_visible_objects()
            else:
              res = {"status": "error", "message": f"outil inconnu: {fc.name}"}
            results.append(
              types.FunctionResponse(id=fc.id, name=fc.name, response=res)
            )
          if results:
            await session.send_tool_response(function_responses=results)
  except asyncio.CancelledError:
    raise
  finally:
    player.stop()


VOICE_MODEL_CANDIDATES = (
  "gemini-3.1-flash-live-preview",
  "gemini-2.5-flash-preview-native-audio-dialog",
  "gemini-2.0-flash-live-001",
  "gemini-2.0-flash-exp",
  "gemini-2.5-flash-native-audio-preview-09-2025",
)
VOICE_API_VERSIONS = ("v1alpha", "v1beta")


async def _try_voice_session(
  api_key: str, model: str, api_version: str, ros_node: VoicePickPlaceNode
) -> bool:
  """Tente une session Live audio. Retourne True si elle a tourne (puis fermee proprement)."""
  global _mic_queue
  _mic_queue = asyncio.Queue(maxsize=100)
  _dexia_speaking.clear()

  client = genai.Client(api_key=api_key, http_options={"api_version": api_version})
  full_model = model[len("models/"):] if model.startswith("models/") else model

  with ros_node._lock:
    objs = ", ".join(ros_node._object_names) or "(en attente de detection camera)"
  instruction = SYSTEM_PROMPT_TEMPLATE.format(objects=objs)

  config = types.LiveConnectConfig(
    system_instruction=types.Content(parts=[types.Part.from_text(text=instruction)]),
    response_modalities=["AUDIO"],
    speech_config=types.SpeechConfig(
      voice_config=types.VoiceConfig(
        prebuilt_voice_config=types.PrebuiltVoiceConfig(voice_name=GEMINI_TTS_VOICE)
      )
    ),
    tools=[ros_node.pick_and_place, ros_node.get_visible_objects],
  )

  print(f"\n[VOIX] Connexion {full_model} ({api_version})...", flush=True)
  async with client.aio.live.connect(model=full_model, config=config) as session:
    print("---------------------------------------------------------")
    print(f"  DEXIA VOIX — modele {full_model} | API {api_version}")
    print("  Dites: « Prends le marqueur et mets-le a droite »")
    print("---------------------------------------------------------\n", flush=True)
    player = AudioPlayer()
    with _open_input_stream():
      await asyncio.gather(
        audio_in_task(session),
        audio_out_task(session, ros_node, player),
        player.run(),
        keepalive_task(session),
      )
    return True


async def run_voice_session(ros_node: VoicePickPlaceNode) -> None:
  api_key = os.environ.get("GEMINI_API_KEY", GEMINI_API_KEY).strip()
  if not api_key:
    raise RuntimeError("GEMINI_API_KEY manquant")

  preferred = (ros_node._live_model or "").strip()
  models = [preferred] if preferred else []
  for m in VOICE_MODEL_CANDIDATES:
    if m and m not in models:
      models.append(m)

  retry_outer = 0
  while rclpy.ok():
    last_err: Optional[Exception] = None
    connected = False
    for model in models:
      for api_version in VOICE_API_VERSIONS:
        try:
          await _try_voice_session(api_key, model, api_version, ros_node)
          connected = True
          retry_outer = 0
          break
        except KeyboardInterrupt:
          raise
        except Exception as exc:
          last_err = exc
          msg = str(exc)
          short = msg if len(msg) < 140 else msg[:140] + "..."
          print(f"[VOIX] Echec {model}/{api_version}: {short}", flush=True)
          if "not found" in msg.lower() or "is not supported" in msg.lower() or "1008" in msg:
            continue
          if "1007" in msg or "api key" in msg.lower():
            raise
          continue
      if connected:
        break

    if not connected:
      retry_outer += 1
      wait = min(5 * retry_outer, 30)
      print(
        f"[VOIX] Aucun modele Live compatible — nouvel essai dans {wait}s "
        f"(dernier err: {last_err})",
        flush=True,
      )
      await asyncio.sleep(wait)


def _ros_spin_thread(executor: MultiThreadedExecutor) -> None:
  try:
    executor.spin()
  except Exception:
    pass


def main(args=None) -> None:
  _install_alsa_silencer()
  rclpy.init(args=args)
  node = VoicePickPlaceNode()
  executor = MultiThreadedExecutor(num_threads=4)
  executor.add_node(node)

  spin_thread = threading.Thread(
    target=_ros_spin_thread, args=(executor,), daemon=True
  )
  spin_thread.start()

  loop = asyncio.new_event_loop()
  asyncio.set_event_loop(loop)
  try:
    loop.run_until_complete(run_voice_session(node))
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    executor.shutdown()
    try:
      rclpy.shutdown()
    except Exception:
      pass


if __name__ == "__main__":
  main()
