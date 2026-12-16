import json
from pathlib import Path
from PyQt5.QtCore import QSaveFile, QIODevice
from PyQt5.QtWidgets import QPushButton, QHBoxLayout, QSpinBox


def save(path, obj):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    data = json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False).encode()
    out = QSaveFile(str(path))
    if not out.open(QIODevice.WriteOnly) or out.write(data) != len(data) or not out.commit():
        raise OSError(out.errorString())


def button(title, slot, role=None):
    b = QPushButton(title)
    if role:
        b.setProperty(role, True)
    b.clicked.connect(lambda checked=False: slot())
    return b


def row(*widgets):
    layout = QHBoxLayout()
    for item in widgets:
        if item is None:
            layout.addStretch()
        else:
            layout.addWidget(item)
    return layout


def spin(low, high, initial, suffix):
    box = QSpinBox()
    box.setRange(low, high)
    box.setValue(initial)
    box.setSuffix(suffix)
    box.setMinimumHeight(34)
    return box
