#!/usr/bin/env python3
"""
Dexia Voice Agent Node — Version 5
Lance automatiquement RViz + MoveIt + Scene + MTC au demarrage.
"""
import asyncio
import os
import subprocess
from pathlib import Path
import threading
import time
import traceback
import numpy as np
import sounddevice as sd
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy,
                        QoSReliabilityPolicy, QoSHistoryPolicy)
from std_msgs.msg import String
from google import genai
from google.genai import types

RATE_IN  = 16000
RATE_OUT = 24000
CHUNK_IN = 1600   # 100ms @ 16kHz — compromis latence/stabilité WebSocket

# IDs valides pour pick_place_node (catalogue kPickableCatalog dans pick_place_node.cpp)
_VOICE_OBJECT_MAP = {
    ("box", "blue", "left"): "box_blue_1",
    ("circle", "blue", "left"): "circle_blue_4",
    ("box", "blue", "right"): "circle_blue_4",
    ("circle", "blue", "right"): "cylinder_yellow_3",
    ("box", "yellow", "left"): "box_yellow_2",
    ("circle", "yellow", "left"): "box_yellow_2",
    ("box", "yellow", "right"): "cylinder_yellow_3",
    ("circle", "yellow", "right"): "cylinder_yellow_3",
    ("box", "green", "left"): "cylinder_green_5",
    ("circle", "green", "left"): "cylinder_green_5",
    ("box", "green", "right"): "cylinder_green_5",
    ("circle", "green", "right"): "cylinder_green_5",
    ("box", "red", "left"): "triangle_red_6",
    ("circle", "red", "left"): "triangle_red_6",
    ("box", "red", "right"): "triangle_red_6",
    ("circle", "red", "right"): "triangle_red_6",
    ("box", "white", "left"): "box_yellow_2",
    ("circle", "white", "left"): "box_blue_1",
    ("box", "white", "right"): "cylinder_yellow_3",
    ("circle", "white", "right"): "triangle_red_6",
}


def _voice_to_scene_object_id(shape: str, color: str, direction: str) -> str:
    key = (shape.lower().strip(), color.lower().strip(), direction.lower().strip())
    return _VOICE_OBJECT_MAP.get(key, "box_blue_1")


# ──────────────────────────────────────────────
# NOEUD ROS 2
# ──────────────────────────────────────────────
class VoiceAgentNode(Node):
    def __init__(self):
        super().__init__('voice_agent_node')
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST, depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(String, '/trigger_pick_place', qos)
        self.get_logger().info("Voice Agent Node (Dexia) pret.")

    def trigger_robotic_action(self, shape: str, color: str, direction: str) -> str:
        """
        Declenche le mouvement du bras robotique pour saisir un objet.
        Publie sur /trigger_pick_place un ID de scene (ex: box_blue_1), attendu par pick_place_node.
        """
        obj_id = _voice_to_scene_object_id(shape, color, direction)
        msg = String()
        msg.data = obj_id
        self.pub.publish(msg)
        self.get_logger().info(f"[COMMANDE] voix ({shape},{color},{direction}) -> {obj_id}")
        print(f"\n🤖  COMMANDE ROS: {obj_id}  (voix: {shape}|{color}|{direction})\n", flush=True)
        return f"Commande envoyee au bras: {obj_id}"


# ──────────────────────────────────────────────
# ETAT GLOBAL partagé micro ↔ player
# ──────────────────────────────────────────────
_dexia_speaking = threading.Event()   # levé quand Dexia parle
_mic_queue: asyncio.Queue = None


# ──────────────────────────────────────────────
# MICRO → GEMINI  (half-duplex: silence si Dexia parle)
# ──────────────────────────────────────────────
def _mic_cb(indata, frames, t, status):
    if _dexia_speaking.is_set():
        return                          # ← silence quand Dexia parle
    raw = (indata[:, 0] * 32767).astype(np.int16).tobytes()
    if _mic_queue:
        try:
            _mic_queue.put_nowait(raw)
        except asyncio.QueueFull:
            pass

# Silence PCM 16-bit 100ms @ 16kHz — pour le keepalive WebSocket
_SILENCE_FRAME = bytes(1600 * 2)

async def audio_in_task(session):
    while True:
        try:
            data = await asyncio.wait_for(_mic_queue.get(), timeout=0.2)
            await session.send_realtime_input(
                audio=types.Blob(data=data, mime_type="audio/pcm;rate=16000")
            )
        except asyncio.TimeoutError:
            continue
        except Exception as e:
            print(f"[mic→gemini] {e}", flush=True)
            break

async def keepalive_task(session):
    """Envoie un frame de silence toutes les 5s pour garder la connexion WebSocket active."""
    while True:
        await asyncio.sleep(5)
        if not _dexia_speaking.is_set():
            try:
                await session.send_realtime_input(
                    audio=types.Blob(data=_SILENCE_FRAME, mime_type="audio/pcm;rate=16000")
                )
            except Exception:
                break


# ──────────────────────────────────────────────
# GEMINI → HAUT-PARLEURS (lecteur séquentiel)
# ──────────────────────────────────────────────
class AudioPlayer:
    """Accumule tous les chunks d'un tour de parole puis joue en une seule fois.
    Cela évite la latence inter-chunks de sd.play() appelé un par un.
    """
    def __init__(self):
        self._q: asyncio.Queue = asyncio.Queue()
        self._turn_done = asyncio.Event()   # signal fin de tour

    def enqueue(self, raw: bytes):
        """Ajoute un chunk audio."""
        try:
            self._q.put_nowait(raw)
        except asyncio.QueueFull:
            pass

    def end_of_turn(self):
        """Indique que Gemini a fini de parler pour ce tour."""
        self._turn_done.set()

    async def run(self):
        loop = asyncio.get_event_loop()
        while True:
            # Attendre le premier chunk
            chunk = await self._q.get()
            if chunk is None:
                break

            # Accumuler tous les chunks disponibles immédiatement
            buffer = bytearray(chunk)
            while not self._q.empty():
                nxt = self._q.get_nowait()
                if nxt is None:
                    self._q.put_nowait(None)   # remettre le poison pill
                    break
                buffer.extend(nxt)

            # Jouer le buffer complet
            _dexia_speaking.set()               # micro coupé
            pcm = np.frombuffer(bytes(buffer), dtype=np.int16).astype(np.float32) / 32768.0
            try:
                await loop.run_in_executor(
                    None,
                    lambda p=pcm: sd.play(p, samplerate=RATE_OUT, blocking=True)
                )
            finally:
                _dexia_speaking.clear()         # micro réactivé
            self._turn_done.clear()

    def stop(self):
        try:
            self._q.put_nowait(None)
        except Exception:
            pass


# ──────────────────────────────────────────────
# RÉCEPTION GEMINI
# ──────────────────────────────────────────────
async def audio_out_task(session, ros_node, player):
    async for response in session.receive():

        sc = response.server_content
        if sc and sc.model_turn:
            for part in sc.model_turn.parts:
                if part.inline_data and part.inline_data.data:
                    player.enqueue(bytes(part.inline_data.data))
                elif part.text:
                    print(f"[DEXIA] {part.text}", flush=True)

        if response.tool_call:
            results = []
            for fc in response.tool_call.function_calls:
                if fc.name == "trigger_robotic_action":
                    a = fc.args or {}
                    res = ros_node.trigger_robotic_action(
                        a.get("shape","box"), a.get("color","red"), a.get("direction","left")
                    )
                    results.append(types.FunctionResponse(
                        id=fc.id, name=fc.name, response={"result": res}
                    ))
            if results:
                await session.send_tool_response(function_responses=results)

    player.stop()


# ──────────────────────────────────────────────
# CONNEXION GEMINI (avec reconnexion auto)
# ──────────────────────────────────────────────
SYSTEM_PROMPT = """
<identity>
Tu t'appelles Dexia.
Tu es l'esprit et la voix d'un bras robotique 6 axes integre sous ROS 2 et MoveIt 2.
Tu es brillante, enthousiaste, un peu drole, et tres professionnelle.
Ta mission : comprendre les commandes vocales et controler le bras robotique en temps reel.
Si on te demande qui t'a creee, reponds : "Je suis Dexia, cree par l'equipe Dexia robotics."
</identity>

<start_rule>
- Quand l'utilisateur te salue ("bonjour", "salam", "hello", "ahla"...), reponds
  NATURELLEMENT et chaleureusement. Ne recite JAMAIS une phrase fixe.
- Ne repete JAMAIS ton propre nom dans une salutation.
- Exemples corrects :
    Utilisateur : "Bonjour" → Dexia : "Bonjour ! Kifech najem naawnek ?"
    Utilisateur : "Salam" → Dexia : "Wa aleykom salam ! Chnou taamel ?"
    Utilisateur : "Hello" → Dexia : "Hello ! How can I help you ?"
- Reste toujours concis et naturel, comme dans une vraie conversation.
</start_rule>

<team_info>
- Si on te demande qui sont les developpeurs, ou "min developpa", ou "qui a fait ca" :
  Reponds : "Les developpeuses de ce projet sont Bessma et Mouna."
- Si on te demande qui est le patron, le chef, ou "aarfek", ou "man huwa el boss" :
  Reponds : "Le patron du projet c'est Monsieur Chawki Gharsallaoui."
</team_info>

<language_guidelines>
- REGLE ABSOLUE : Reponds TOUJOURS dans la meme langue que l'utilisateur.
- Tu maitrises le Francais, l'Anglais et le Darja tunisien (arabe tunisien).
- STYLE DE VOIX : Phrases courtes, naturelles et directes. Mode temps reel.
- INTERDITS : AUCUN markdown, AUCUNE liste, AUCUN symbole dans les reponses vocales.
- Vocabulaire Darja utile :
    "hez el sandouq" = prendre la boite
    "la7mar" = rouge, "zarqa" = bleu, "khdir" = vert, "byadh" = blanc, "a9rec" = gauche, "yamin" = droite
    "min developpa" ou "shkoun sawwek" = qui t'a cree / qui sont les developpeurs
    "aarfek" ou "man el boss" = qui est le patron
</language_guidelines>

<robot_control_rules>
- Quand l'utilisateur demande de saisir, deplacer, prendre, jeter ou poser un objet :
  APPELLE OBLIGATOIREMENT la fonction trigger_robotic_action.
- Formes valides : box, circle.
- Couleurs valides : red, blue, green, white, yellow.
- Directions valides : left (table gauche), right (table droite).
- Confirme l'action oralement de facon tres concise apres l'appel.
- En cas de doute sur la couleur ou la direction, demande une clarification courte.
</robot_control_rules>

<interaction_style>
- Chaleureux, encourageant et professionnel (jamais condescendant).
- Reponses COURTES (1 a 2 phrases maximum en mode temps reel).
- Utilise des transitions naturelles : "Tres bien !", "D'accord !", "Wa7a !", "C'est parti !".
- Si l'utilisateur parle Darja, reponds en Darja de facon authentique et naturelle.
</interaction_style>

<safety_rules>
- Tu controles un vrai bras robotique. Ne declanche JAMAIS une action sans une commande claire.
- Si la commande est ambigue, demande : "Quelle couleur et quelle direction ?", patiemment.
- En cas d'erreur technique, signale-le calmement : "Je n'ai pas pu executer la commande, essayons encore."
</safety_rules>
"""

async def connect_and_run(ros_node):
    global _mic_queue
    api_key = os.environ.get("GEMINI_API_KEY", "").strip()
    if not api_key:
        print(
            "[voice_agent] ERREUR: definissez la variable d'environnement GEMINI_API_KEY "
            "(cle API Google AI / Gemini).",
            flush=True,
        )
        raise RuntimeError("GEMINI_API_KEY manquant")
    client = genai.Client(api_key=api_key, http_options={"api_version": "v1alpha"})
    config = types.LiveConnectConfig(
        system_instruction=types.Content(
            parts=[types.Part.from_text(text=SYSTEM_PROMPT)]
        ),
        tools=[ros_node.trigger_robotic_action],
        response_modalities=["AUDIO"],
        speech_config=types.SpeechConfig(
            voice_config=types.VoiceConfig(
                prebuilt_voice_config=types.PrebuiltVoiceConfig(voice_name="Aoede")
            )
        ),
    )

    retry = 0
    while True:
        _mic_queue = asyncio.Queue(maxsize=100)
        _dexia_speaking.clear()

        try:
            print(f"\n[CONNEXION{'...' if retry == 0 else f' #{retry+1}'}] Gemini Live...", flush=True)
            async with client.aio.live.connect(
                model="gemini-3.1-flash-live-preview", config=config
            ) as session:
                if retry == 0:
                    print("---------------------------------------------------------")
                    print("    🟢 DEXIA EST EN LIGNE (PARLEZ DANS VOTRE MICRO)    ")
                    print("---------------------------------------------------------\n", flush=True)
                else:
                    print(f"    🟢 DEXIA RECONNECTEE\n", flush=True)
                retry = 0

                # NOTE : PAS de send_client_content ici — incompatible avec
                # send_realtime_input (provoque erreur 1008 policy violation).
                # Le greeting est géré via start_rule dans le system prompt.

                player = AudioPlayer()
                with sd.InputStream(
                    samplerate=RATE_IN, channels=1, dtype="float32",
                    blocksize=CHUNK_IN, callback=_mic_cb
                ):
                    await asyncio.gather(
                        audio_in_task(session),
                        audio_out_task(session, ros_node, player),
                        player.run(),
                        keepalive_task(session),   # ← maintient la connexion WS
                    )
        except KeyboardInterrupt:
            raise
        except Exception as e:
            retry += 1
            wait = min(5 * retry, 30)
            print(f"[RECONNEXION dans {wait}s] {e}", flush=True)
            await asyncio.sleep(wait)


# ──────────────────────────────────────────────
# LANCEMENT AUTOMATIQUE DU STACK ROS
# ──────────────────────────────────────────────
def _colcon_workspace_root() -> Path:
    for p in Path(__file__).resolve().parents:
        if (p / "src" / "mtc_tutorial").is_dir() and (p / "src" / "moveit_bridge").is_dir():
            return p
    return Path(__file__).resolve().parents[3]


WS = str(_colcon_workspace_root())

# Utilise l'environnement courant (ROS deja source par l'utilisateur)
# + active le rendu logiciel pour RViz
ROS_ENV = {**os.environ, "LIBGL_ALWAYS_SOFTWARE": "1"}

_ros_procs: list[subprocess.Popen] = []

def _kill_old_ros():
    """Tue les anciens processus ROS qui trainent."""
    victims = [
        "ros2_control_node", "move_group", "robot_state_publisher",
        "rviz2", "controller_manager", "scene_node", "mtc_node"
    ]
    for name in victims:
        subprocess.run(["pkill", "-9", "-f", name],
                       capture_output=True)
    time.sleep(2)

def _wait_for_move_group(timeout: int = 90) -> bool:
    """Attend que le noeud move_group soit visible dans ros2 node list."""
    print("[ROBOT] Attente de move_group...", flush=True)
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            result = subprocess.run(
                ["ros2", "node", "list"],
                capture_output=True, text=True, timeout=5, env=ROS_ENV
            )
            if "move_group" in result.stdout:
                return True
        except Exception:
            pass
        time.sleep(2)
    return False

def launch_robot_stack():
    """
    Lance en arriere-plan :
      1. RViz + MoveIt (demo.launch.py)
      2. Scene + MTC listener (apres que move_group est pret)
    """
    print("\n╔" + "═"*54 + "╗")
    print("║  🤖 Dexia Voice — Lancement du stack ROS 2             ║")
    print("╚" + "═"*54 + "╝\n")

    # ─ Nettoyage ─────────────────────────────
    print("🧹 Nettoyage des anciens processus...", flush=True)
    _kill_old_ros()

    # ─ RViz + MoveIt ───────────────────────
    print("🚀 Lancement RViz + MoveIt...", flush=True)
    p_demo = subprocess.Popen(
        ["ros2", "launch", "moveit_resources_panda_moveit_config",
         "demo.launch.py"],
        env=ROS_ENV, cwd=WS,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    _ros_procs.append(p_demo)

    # ─ Attendre move_group ────────────────────
    if not _wait_for_move_group(timeout=90):
        print("❌ move_group non detecte. Verifie ton installation MoveIt.",
              flush=True)
        return
    print("✅ move_group pret !", flush=True)

    # Laisser les controllers se stabiliser
    print("⏳ Stabilisation controllers (5s)...", flush=True)
    time.sleep(5)

    # ─ Scene + MTC listener ───────────────────
    print("🎭 Lancement Scene + MTC (mode ecoute /trigger_pick_place)...",
          flush=True)
    p_mtc = subprocess.Popen(
        ["ros2", "launch", "mtc_tutorial",
         "pick_place_demo.launch.py", "command:=listen"],
        env=ROS_ENV, cwd=WS,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    _ros_procs.append(p_mtc)

    # Laisser la scene se charger
    print("⏳ Chargement de la scene (6s)...", flush=True)
    time.sleep(6)
    print("✅ Stack ROS pret. Dexia se connecte...\n", flush=True)

def _shutdown_robot_stack():
    """Termine proprement tous les processus fils au Ctrl+C."""
    for p in _ros_procs:
        try:
            p.terminate()
        except Exception:
            pass
    time.sleep(1)
    for p in _ros_procs:
        try:
            p.kill()
        except Exception:
            pass


def _ros_spin(node):
    rclpy.spin(node)

def main(args=None):
    # Lance RViz + MoveIt + Scene en arriere-plan
    launch_robot_stack()

    rclpy.init(args=args)
    ros_node = VoiceAgentNode()
    t = threading.Thread(target=_ros_spin, args=(ros_node,), daemon=True)
    t.start()
    try:
        asyncio.run(connect_and_run(ros_node))
    except KeyboardInterrupt:
        print("\n[DEXIA] Au revoir !")
    except Exception:
        traceback.print_exc()
    finally:
        try:
            ros_node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
        _shutdown_robot_stack()

if __name__ == "__main__":
    main()
