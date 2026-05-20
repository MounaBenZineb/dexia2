# Documentation type rapport de PFE — projet DeXia

Ce dossier regroupe des **fiches détaillées** (contexte, objectifs, architecture, mise en œuvre, exploitation) pour chaque grande **fonctionnalité** du workspace MoveIt / DeXia. Elles sont rédigées en français, prêtes à être intégrées ou adaptées dans un mémoire de fin d’études (PFE).

| Fichier | Fonctionnalité |
|---------|----------------|
| [**Interface DeXia — README principal (installation, ROS, voix)**](../../applications/interface-graphique/interface_dexia/README.md) | Guide long côté application : prérequis, lancement, `moveit_bridge`, agent vocal |
| [interface-graphique.md](interface-graphique.md) | Application bureau PySide6 (commande, blocs, 3D, ROS) — fiche courte |
| [pick-and-place.md](pick-and-place.md) | Saisie et dépôt d’objets (MoveIt Task Constructor) |
| [voice-agent.md](voice-agent.md) | Agent vocal Gemini Live (modes chat/robot, commandes de lancement, verification ROS) |
| [hand-tracking.md](hand-tracking.md) | Téléopération par suivi de la main |
| [manette-gamepad.md](manette-gamepad.md) | Commande par manette ESP32 / pont série |

**Carte rapide du dépôt** : voir aussi [`../../features/README.md`](../../features/README.md).
