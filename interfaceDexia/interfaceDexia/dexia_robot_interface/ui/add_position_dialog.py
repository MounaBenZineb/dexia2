"""Dialogue « Add position block » — Move joints / Move pose, état courant ou pose enregistrée."""

from __future__ import annotations

from typing import Any

from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QRadioButton,
    QVBoxLayout,
    QWidget,
)


class AddPositionBlockDialog(QDialog):
    """Retour via :meth:`result_payload` si ``exec()`` == Accepted."""

    def __init__(
        self,
        parent: QWidget | None = None,
        *,
        saved_pose_names: list[str] | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("Add position block")
        self.setMinimumWidth(420)
        names = saved_pose_names or ["home", "rest"]

        intro = QLabel(
            "Choose a block type and whether to use the <b>current robot state</b> "
            "or a <b>saved pose</b> (placeholder names)."
        )
        intro.setWordWrap(True)

        self._rb_move_joints = QRadioButton("Move joints")
        self._rb_move_pose = QRadioButton("Move pose")
        self._rb_move_joints.setChecked(True)

        self._rb_current = QRadioButton("Use current robot state (joints / FK pose)")
        self._rb_saved = QRadioButton("Use saved pose preset")
        self._rb_current.setChecked(True)

        self._saved_combo = QComboBox()
        self._saved_combo.addItems(names)
        self._saved_combo.setEnabled(False)
        self._rb_saved.toggled.connect(self._saved_combo.setEnabled)

        btns = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel
        )
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)

        form = QFormLayout()
        form.addRow(intro)
        form.addRow(self._rb_move_joints)
        form.addRow(self._rb_move_pose)
        form.addRow(QLabel(" "))
        form.addRow(self._rb_current)
        row_saved = QHBoxLayout()
        row_saved.addWidget(self._rb_saved)
        row_saved.addWidget(self._saved_combo, 1)
        w = QWidget()
        w.setLayout(row_saved)
        form.addRow(w)

        layout = QVBoxLayout(self)
        layout.addLayout(form)
        layout.addWidget(btns)

    def result_payload(self) -> dict[str, Any]:
        """Bloc à ajouter au programme (sans valeurs — remplies par l'appelant)."""
        block_type = "move_joints" if self._rb_move_joints.isChecked() else "move_pose"
        source = "current" if self._rb_current.isChecked() else "saved"
        saved_id = self._saved_combo.currentText()
        return {
            "block_type": block_type,
            "source": source,
            "saved_pose_id": saved_id,
        }
