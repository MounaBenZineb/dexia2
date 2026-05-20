"""Configuration Gemini et caméra."""

import os

# Cle par defaut ; remplacer via variable d'environnement GEMINI_API_KEY
GEMINI_API_KEY = os.environ.get(
    "GEMINI_API_KEY",
    "AIzaSyDDk8kvldrGVRV6-zl2P1R8xu0jWsBNDgc",
)
GEMINI_MODEL = "gemini-2.0-flash"
GEMINI_FALLBACK_MODELS = ("gemini-2.0-flash-lite", "gemini-2.5-flash")

# Gemini Live API — flux vidéo continu (voir vision_live_node)
# Surcharge : ros param gemini_live_model ou GEMINI_LIVE_MODEL
GEMINI_LIVE_MODEL = os.environ.get(
    "GEMINI_LIVE_MODEL",
    "gemini-2.0-flash-live-001",
)
GEMINI_LIVE_FALLBACK_MODELS = (
    "gemini-2.0-flash",
)

# -1 = auto (USB puis PC en secours) ; 0 = webcam PC ; 2 = USB fixe.
CAMERA_ID = -1
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
# Snapshot : intervalle entre images (mode classique)
ANALYSIS_INTERVAL_SEC = 8.0
# Live : intervalle entre requêtes JSON sur le flux vidéo
LIVE_DETECTION_INTERVAL_SEC = 8.0
LIVE_VIDEO_FPS = 1.0
JPEG_QUALITY = 75
MIN_CONFIDENCE = 0.55

PICK_PLACE_PROMPT = """Analyse cette image de caméra pour un bras robotique pick-and-place sur une table de travail.

RÈGLES STRICTES :
1. Liste chaque OBJET RÉEL manipulable visible sur la table : marqueur, stylo, bouteille, télécommande, téléphone, tasse, livre, paquet de cigarettes, boîte, clés, chargeur, etc.
2. Pour chaque objet, donne "name_fr" en français (mot simple, minuscules, ex: marqueur, bouteille) et "name" en anglais.
3. INTERDIT : cube, sphère, cylindre, box abstraits ; personnes, mains, mur, fond.
4. Chaque objet = UNE boîte englobante autour de l'OBJET ENTIER (pas un point).
5. Si tu n'es pas sûr, n'inclus pas l'objet.
6. Maximum 8 objets.

Coordonnées en pourcentage 0-100 : (x_min,y_min) coin haut-gauche, (x_max,y_max) coin bas-droit.

Exemple de réponse :
[{"name":"marker","name_fr":"marqueur","x_min":12,"y_min":30,"x_max":28,"y_max":55,"confidence":0.92}]"""

LIVE_DETECTION_PROMPT = """Tu reçois un FLUX VIDÉO en direct de la caméra du bras robotique (table de travail).

Liste les OBJETS RÉELS manipulables visibles MAINTENANT sur la table.

RÈGLES :
1. "name_fr" obligatoire en français (marqueur, bouteille, télécommande, stylo, paquet de cigarettes, etc.).
2. "name" en anglais pour chaque objet.
3. INTERDIT : formes géométriques abstraites, personnes, mains, mur, fond.
4. Bounding box (x_min,y_min,x_max,y_max) en % 0-100 autour de l'objet entier.
5. Maximum 8 objets.

Exemple :
[{"name":"remote","name_fr":"télécommande","x_min":40,"y_min":50,"x_max":70,"y_max":80,"confidence":0.88}]"""

OBJECT_RESPONSE_SCHEMA = {
    "type": "array",
    "items": {
        "type": "object",
        "properties": {
            "name": {"type": "string", "description": "Nom en anglais, ex: marker, bottle"},
            "name_fr": {"type": "string", "description": "Nom français obligatoire, ex: marqueur, bouteille"},
            "x_min": {"type": "number"},
            "y_min": {"type": "number"},
            "x_max": {"type": "number"},
            "y_max": {"type": "number"},
            "confidence": {"type": "number"},
        },
        "required": ["name", "name_fr", "x_min", "y_min", "x_max", "y_max", "confidence"],
    },
}

REJECT_NAME_KEYWORDS = frozenset(
    {
        "cube",
        "sphere",
        "cylinder",
        "cylindre",
        "box",
        "face",
        "person",
        "human",
        "eye",
        "hand",
        "arm",
        "shoulder",
        "wall",
        "window",
        "ceiling",
        "floor",
        "skin",
        "hair",
        "clothing",
        "shirt",
        "background",
    }
)
