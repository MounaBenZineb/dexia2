import sys
import os
from pathlib import Path
from PySide6.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget, QPushButton
from PySide6.QtWebEngineWidgets import QWebEngineView
from PySide6.QtCore import QUrl

class BlocklyWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Super Démo: Le Vrai Blockly (comme Niryo Studio)")
        self.resize(1200, 800)

        # Main widget and layout
        central_widget = QWidget()
        vbox = QVBoxLayout(central_widget)
        vbox.setContentsMargins(0, 0, 0, 0)
        self.setCentralWidget(central_widget)

        # Toolbar
        toolbar = QWidget()
        hlayout = QVBoxLayout(toolbar)
        self.btn = QPushButton("Ceci est un QWebEngineView. Regardez comment les briques s'emboitent parfaitement !")
        self.btn.setStyleSheet("font-size: 18px; font-weight: bold; background: #FFCE0A; padding: 10px; color: black;")
        hlayout.addWidget(self.btn)
        vbox.addWidget(toolbar)

        # WebEngine implementation (The magic trick of Niryo Studio)
        self.webview = QWebEngineView()
        html_path = Path(__file__).resolve().parents[1] / "legacy" / "blockly_index.html"
        self.webview.setUrl(QUrl.fromLocalFile(str(html_path)))
        vbox.addWidget(self.webview)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = BlocklyWindow()
    win.show()
    sys.exit(app.exec())
