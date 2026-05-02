# Gemini / voix (commande vocale)

Agent vocal (**Gemini Live**), publication vers pick & place (`/trigger_pick_place`), nœuds ROS voix dans **robot_hri**.

## Fichiers principaux

- `scripts/dexia/launch_dexia_voice.sh` — lanceur tout-en-un
- `src/mtc_tutorial/scripts/voice_agent_node.py` — agent Dexia + micro
- `src/robot_hri/` — `speech_node`, `gemini_node`, `voice_listener`, …

Configurer `GEMINI_API_KEY` dans l’environnement avant utilisation.

## Lancer

```bash
bash features/gemini-voice/run.sh
```
