# 🤖 Intégration Gemini Robotics-ER v1.5

Ce guide explique comment coupler le robot avec l'intelligence multimodale de Google pour l'interaction avancée.

## 🌟 Capacités Principales

### 1. Détection d'Objets par Vision
Plutôt que des seuils de couleurs rigides, Gemini peut identifier n'importe quel objet avec une description textuelle naturelle.
*   **Prompt :** "Trouve l'objet qui ressemble à un stylo rouge."
*   **Retour JSON :** `[{"point": [y, x], "label": "stylo"}]`

### 2. Génération de Trajectoires (15 points)
Comme vu sur la doc [Gemini Robotics](https://ai.google.dev/gemini-api/docs/robotics-overview?hl=fr#trajectories), le modèle peut sortir une suite de coordonnées normalisées (0-1000).
*   **Prompt :** "Place un point sur le stylo, puis 15 points pour la trajectoire vers la boîte."
*   **Usage :** Ces points sont convertis en `geometry_msgs/msg/PoseArray` pour MoveIt.

### 3. Raisonnement Spatial & Orchestration
Pour des tâches comme "Débarrasse la table pour que je puisse poser mon ordinateur", Gemini décide :
1. Quel objet gêne (raisonnement).
2. Où le mettre (planification).
3. Quel feedback vocal donner (HRI).

---

## 🛠️ Utilisation dans votre projet

Le nœud `gemini_node.py` a été préparé pour recevoir ces commandes. Pour activer l'IA réelle :

1. **Installer le SDK :**
   ```bash
   pip install -U google-genai
   ```

2. **Ajouter votre Clé API :**
   Dans le script `scripts/gemini_service.py` (à créer), insérez votre `GEMINI_API_KEY`.

3. **Flux HRI :**
   - L'utilisateur parle -> Commande envoyée sur `/hri_command`.
   - `gemini_node` analyse -> Décision envoyée sur `/robot_status`.
   - `speech_node` parle -> "Objet détecté, je commence le rangement."
   - MoveIt exécute la trajectoire générée par Gemini.

---

### Exemple de Prompt pour le robot :
`"Tu es un assistant robotique. Regarde cette scène et identifie le cube bleu. Propose une trajectoire fluide au format JSON pour le ramasser."`
