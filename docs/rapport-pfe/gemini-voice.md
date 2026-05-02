# Commande vocale et agent Gemini (Gemini Voice)

## 1. Contexte et problématique

Une interface vocale permet de **commander le robot** sans manipuler clavier ou souris, ce qui est pertinent pour l’**accessibilité** et pour des scénarios où l’opérateur a les mains occupées. L’enjeu est de combiner **reconnaissance / dialogue** (grand modèle de langage ou modèle multimodal) avec une **action robotique sûre** : traduire une intention naturelle (« prends la boîte rouge à gauche ») en une **commande ROS** déterministe (identifiant d’objet de scène, trigger pick & place).

## 2. Objectifs

- Capturer l’audio micro, échanger avec **Google Gemini** (API GenAI, mode live / streaming selon version du script).
- Interpréter l’intention utilisateur (forme, couleur, direction) et la mapper vers un **identifiant d’objet** connu du nœud pick & place.
- Publier sur **`/trigger_pick_place`** (`std_msgs/String`) pour enchaîner avec la tâche MTC déjà en écoute.
- Coexister avec les nœuds **speech / Gemini** du paquet `robot_hri` lorsque l’architecture complète HRI est utilisée.

## 3. Architecture technique

| Composant | Rôle |
|-----------|------|
| `voice_agent_node.py` | Boucle asyncio, audio (`sounddevice`), client `google.genai`, nœud ROS `VoiceAgentNode` pour la publication des commandes |
| `_VOICE_OBJECT_MAP` | Table de correspondance (forme, couleur, direction) → ID scène (ex. `box_blue_1`) |
| `launch_dexia_voice.sh` | Orchestration multi-terminaux : nettoyage processus, RViz/MoveIt, launch MTC mode `listen`, puis agent vocal |
| `robot_hri` | Nœuds complémentaires (`speech_node`, `gemini_node`, `voice_listener`, …) pour d’autres parcours vocaux |

**Prérequis de sécurité** : clé API via variable d’environnement `GEMINI_API_KEY` (ne jamais commiter la clé dans le dépôt).

## 4. Intégration avec le reste du projet

- Chaîne **voix → topic → pick & place** : le rapport peut illustrer ce flux bout-en-bout.
- Dépendance forte sur la **scène MoveIt** et le catalogue d’objets attendu par `pick_place_node` (C++).

## 5. Mise en œuvre (points pour le rapport)

- Description du **mode half-duplex** (coupure micro pendant la synthèse vocale) si implémenté dans la version utilisée.
- Métriques possibles : latence bout-en-bout, taux d’échec de mapping intention → ID.
- Considérations **RGPD / confidentialité** lors de l’envoi d’audio vers un service cloud.

## 6. Exploitation

1. Exporter `GEMINI_API_KEY`.
2. Sourcer ROS 2 et le workspace compilé.
3. Lancer `bash features/gemini-voice/run.sh` (ou `scripts/dexia/launch_dexia_voice.sh`) et suivre les instructions console.

## 7. Limites et perspectives

- Dépendance réseau et au modèle ; coût API à prendre en compte pour démonstrations prolongées.
- Perspectives : grammaire de commandes locale hors-ligne, fusion avec la vision pour désambiguïser « à gauche ».

## 8. Références dans le dépôt

- `src/mtc_tutorial/scripts/voice_agent_node.py`
- `scripts/dexia/launch_dexia_voice.sh`
- `src/robot_hri/` (nœuds voix / Gemini)
- `features/gemini-voice/README.md`
