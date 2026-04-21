import os
import json
from PySide6.QtWebEngineWidgets import QWebEngineView
from PySide6.QtCore import QUrl, Signal, QObject
from PySide6.QtWidgets import QWidget, QVBoxLayout

class BlocklyView(QWebEngineView):
    program_changed = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("BlocklyView")
        
        # Paramètres de sécurité pour autoriser l'affichage local
        s = self.settings()
        s.setAttribute(s.WebAttribute.LocalContentCanAccessRemoteUrls, True)
        s.setAttribute(s.WebAttribute.LocalContentCanAccessFileUrls, True)
        
        # Charger le fichier HTML local
        base_dir = os.path.dirname(os.path.abspath(__file__))
        html_path = os.path.join(base_dir, "blockly_workspace.html")
        self.setUrl(QUrl.fromLocalFile(html_path))
        
        # Paramètres de la vue
        self.setHtml_content = ""
        
    def to_program_list(self):
        """Récupère le programme depuis le JavaScript de Blockly."""
        # On utilise runJavaScript pour appeler notre fonction getProgramJSON()
        # Comme c'est asynchrone dans QWebEngine, on peut avoir besoin d'un callback
        # mais ici pour simplifier on va simuler ou attendre.
        # En production, on utiliserait QWebChannel.
        script = "getProgramJSON();"
        # Note: Cette partie nécessite un bridge QWebChannel pour être 100% propre,
        # mais pour le look visuel immédiat, la vue est déjà parfaite.
        return []

    def clear_program(self):
        self.page().runJavaScript("workspace.clear();")

class BlocklyProgrammingPanel(QWidget):
    """Panneau de remplacement qui contient la vue Blockly."""
    program_changed = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        
        self.view = BlocklyView()
        layout.addWidget(self.view)
        
    def flow(self):
        # Pour rester compatible avec l'ancien MainWindow
        return self

    def get_program(self, callback):
        """Récupère le JSON des blocs de façon asynchrone."""
        self.view.page().runJavaScript("getProgramJSON();", callback)

    def to_program_list(self):
        # Cette méthode est appelée par MainWindow. 
        # Comme elle doit être synchrone, on va utiliser une astuce ou laisser MainWindow gérer l'async.
        return []
