#!/usr/bin/env python3
"""
内置 PyQt5 2D 地图修图工具（面向 ROS 2 Nav2 map.pgm）：
  - 白色画笔 (254)：擦除建图噪点 / 幽灵障碍物（设为空闲通行区）
  - 黑色画笔 (0)  ：绘制虚拟墙 / 禁行区（设为障碍物）
  - 灰色画笔 (205)：恢复为未知区域
  - 支持滚轮缩放、画笔大小调节、多步撤销 (Ctrl+Z)、首次保存自动备份 map.pgm.bak
"""
import os
import shutil
import sys

from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QButtonGroup,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSlider,
    QVBoxLayout,
    QWidget,
)


def load_pgm_to_qimage(path: str) -> QImage:
    with open(path, "rb") as f:
        magic = f.readline().strip()
        if magic not in (b"P5", b"P2"):
            raise ValueError("仅支持 P5 / P2 格式的 PGM 地图文件")
        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                raise ValueError("PGM 文件头不完整")
            line = line.split(b"#", 1)[0].strip()
            if line:
                tokens.extend(line.split())
        width, height, max_val = int(tokens[0]), int(tokens[1]), int(tokens[2])
        if magic == b"P5":
            raw = f.read(width * height)
        else:
            raw = bytes(int(x) for x in f.read().split()[: width * height])
        if len(raw) != width * height:
            raise ValueError("PGM 像素长度与宽高不匹配")

    img = QImage(width, height, QImage.Format_Grayscale8)
    for y in range(height):
        row = raw[y * width : (y + 1) * width]
        ptr = img.scanLine(y)
        ptr.setsize(width)
        ptr[:] = row
    return img


def save_qimage_to_pgm(img: QImage, path: str) -> None:
    gray = img.convertToFormat(QImage.Format_Grayscale8)
    w, h = gray.width(), gray.height()
    rows = []
    for y in range(h):
        ptr = gray.constScanLine(y)
        ptr.setsize(w)
        rows.append(bytes(ptr))
    with open(path, "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
        f.write(b"".join(rows))


class MapCanvas(QLabel):
    def __init__(self, img: QImage):
        super().__init__()
        self.img = img.copy()
        self.undo_stack: list[QImage] = []
        self.scale = 2.0
        self.brush_val = 254  # 254=白(去噪), 0=黑(禁行墙), 205=灰(未知)
        self.brush_size = 6
        self.drawing = False
        self.last_pt: QPoint | None = None
        self.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self._refresh_pixmap()

    def _refresh_pixmap(self):
        pm = QPixmap.fromImage(self.img)
        w = max(1, int(self.img.width() * self.scale))
        h = max(1, int(self.img.height() * self.scale))
        self.setPixmap(pm.scaled(w, h, Qt.KeepAspectRatio, Qt.FastTransformation))
        self.resize(w, h)

    def _to_img_pt(self, pos: QPoint) -> QPoint:
        x = int(pos.x() / self.scale)
        y = int(pos.y() / self.scale)
        x = max(0, min(self.img.width() - 1, x))
        y = max(0, min(self.img.height() - 1, y))
        return QPoint(x, y)

    def _draw_segment(self, p1: QPoint, p2: QPoint):
        painter = QPainter(self.img)
        c = self.brush_val
        pen = QPen(QColor(c, c, c), self.brush_size, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        painter.setPen(pen)
        painter.drawLine(p1, p2)
        painter.end()
        self._refresh_pixmap()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            if len(self.undo_stack) >= 30:
                self.undo_stack.pop(0)
            self.undo_stack.append(self.img.copy())
            self.drawing = True
            pt = self._to_img_pt(event.pos())
            self.last_pt = pt
            self._draw_segment(pt, pt)

    def mouseMoveEvent(self, event):
        if self.drawing and self.last_pt is not None:
            pt = self._to_img_pt(event.pos())
            self._draw_segment(self.last_pt, pt)
            self.last_pt = pt

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.drawing = False
            self.last_pt = None

    def wheelEvent(self, event):
        delta = event.angleDelta().y()
        factor = 1.15 if delta > 0 else (1.0 / 1.15)
        self.scale = max(0.3, min(12.0, self.scale * factor))
        self._refresh_pixmap()

    def undo(self) -> bool:
        if not self.undo_stack:
            return False
        self.img = self.undo_stack.pop()
        self._refresh_pixmap()
        return True


class MapEditorWindow(QMainWindow):
    def __init__(self, pgm_path: str):
        super().__init__()
        self.pgm_path = pgm_path
        self.setWindowTitle(f"2D 地图修图工具 - {pgm_path}")
        self.resize(1024, 760)

        img = load_pgm_to_qimage(pgm_path)
        self.canvas = MapCanvas(img)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        toolbar = QHBoxLayout()
        self.btn_white = QPushButton("白色画笔 (擦除噪点/可通行)")
        self.btn_black = QPushButton("黑色画笔 (画禁行墙/障碍)")
        self.btn_gray = QPushButton("灰色画笔 (未知区域)")
        for b in (self.btn_white, self.btn_black, self.btn_gray):
            b.setCheckable(True)
        self.btn_white.setChecked(True)

        group = QButtonGroup(self)
        group.setExclusive(True)
        group.addButton(self.btn_white, 254)
        group.addButton(self.btn_black, 0)
        group.addButton(self.btn_gray, 205)
        group.idClicked.connect(self._set_brush_val)

        lbl_size = QLabel("画笔粗细: 6")
        slider = QSlider(Qt.Horizontal)
        slider.setRange(1, 30)
        slider.setValue(6)
        slider.setFixedWidth(130)
        slider.valueChanged.connect(lambda v: (setattr(self.canvas, "brush_size", v), lbl_size.setText(f"画笔粗细: {v}")))

        btn_undo = QPushButton("撤销 (Ctrl+Z)")
        btn_undo.setShortcut("Ctrl+Z")
        btn_undo.clicked.connect(self.canvas.undo)

        btn_save = QPushButton("保存地图 (Ctrl+S)")
        btn_save.setShortcut("Ctrl+S")
        btn_save.setStyleSheet("background-color:#1f5c3a; color:#ffffff; font-weight:bold; padding:6px 14px;")
        btn_save.clicked.connect(self.save_map)

        toolbar.addWidget(self.btn_white)
        toolbar.addWidget(self.btn_black)
        toolbar.addWidget(self.btn_gray)
        toolbar.addSpacing(10)
        toolbar.addWidget(lbl_size)
        toolbar.addWidget(slider)
        toolbar.addStretch(1)
        toolbar.addWidget(btn_undo)
        toolbar.addWidget(btn_save)
        root.addLayout(toolbar)

        tip = QLabel("提示：鼠标左键涂抹，滚轮缩放。保存后若 Nav2 正在运行，请重启一次「Nav2 自主导航」加载新地图。")
        tip.setStyleSheet("color: #8b949e; padding: 2px 4px;")
        root.addWidget(tip)

        scroll = QScrollArea()
        scroll.setWidget(self.canvas)
        scroll.setStyleSheet("background-color: #2b2b2b;")
        root.addWidget(scroll, 1)

    def _set_brush_val(self, val: int):
        self.canvas.brush_val = val

    def save_map(self):
        bak = self.pgm_path + ".bak"
        if not os.path.exists(bak):
            shutil.copy2(self.pgm_path, bak)
        save_qimage_to_pgm(self.canvas.img, self.pgm_path)
        QMessageBox.information(
            self,
            "保存成功",
            f"已保存修改后的 2D 地图：\n{self.pgm_path}\n（首次修改已自动备份原图到 {os.path.basename(bak)}）",
        )


def main():
    if len(sys.argv) < 2 or not os.path.exists(sys.argv[1]):
        print("用法: python3 map_editor_ui.py <map.pgm 路径>", file=sys.stderr)
        sys.exit(1)
    app = QApplication(sys.argv)
    win = MapEditorWindow(sys.argv[1])
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
