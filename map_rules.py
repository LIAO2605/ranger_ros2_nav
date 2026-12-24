"""Non-destructive room overlays. Coordinates refer to the original map image."""
import json
from pathlib import Path
import tempfile

import yaml
from PyQt5.QtCore import Qt, QPointF, QRectF, pyqtSignal
from PyQt5.QtGui import QImage, QPainter, QColor, QPen
from PyQt5.QtWidgets import (QWidget, QHBoxLayout, QVBoxLayout, QLabel, QGroupBox,
                             QComboBox, QListWidget, QDoubleSpinBox)
from live_map import MapCanvas
from console_common import button, row, save

NAMES = {"wall": "虚拟墙", "block": "禁行区", "speed": "限速区"}


def draw(p, rule, raster=False):
    kind, a, b = rule["kind"], QPointF(*rule["a"]), QPointF(*rule["b"])
    if raster and kind == "speed":
        return
    c = QColor("black" if raster else "#e08712" if kind == "speed" else "#da3131")
    p.setPen(QPen(c, 3 if kind == "wall" else 1, Qt.SolidLine, Qt.RoundCap))
    if kind == "wall":
        p.drawLine(a, b)
    else:
        if not raster:
            c.setAlpha(70)
        p.setBrush(c)
        p.drawRect(QRectF(a, b).normalized())


class RulesCanvas(MapCanvas):
    added = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self.rules = []
        self.draft = None
        self.kind = "wall"
        self.limit = .15

    def pixel_at(self, event):
        p = self.center + (event.localPos() - self.mid())/self.scale()
        return [min(self.grid.w-1, max(0, int(p.x()))), min(self.grid.h-1, max(0, int(p.y())))]

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton and self.grid:
            pt = self.pixel_at(event)
            self.draft = dict(kind=self.kind, a=pt, b=pt, limit=self.limit)
        else:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.draft:
            self.draft["b"] = self.pixel_at(event)
            self.update()
        else:
            super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if self.draft:
            self.mouseMoveEvent(event)
            rule, self.draft = self.draft, None
            x, y = rule["a"]
            u, v = rule["b"]
            if (x != u and y != v) or (rule["kind"] == "wall" and (x != u or y != v)):
                self.added.emit(rule)
            self.update()
        else:
            super().mouseReleaseEvent(event)

    def paintEvent(self, event):
        super().paintEvent(event)
        if not self.grid:
            return
        p = QPainter(self)
        p.translate(self.mid() - self.center*self.scale())
        p.scale(self.scale(), self.scale())
        for rule in self.rules:
            draw(p, rule)
        if self.draft:
            draw(p, self.draft)


class RulesPage(QWidget):
    def __init__(self, host):
        super().__init__()
        self.host = host
        self.work = tempfile.TemporaryDirectory(prefix="nav_maps_")
        self.canvas = RulesCanvas()
        self.canvas.added.connect(self.add)
        self.kind = QComboBox()
        self.kind.addItems(NAMES.values())
        self.kind.currentIndexChanged.connect(self.change_kind)
        self.speed = QDoubleSpinBox()
        self.speed.setRange(.03, .4)
        self.speed.setSingleStep(.01)
        self.speed.setSuffix(" m/s")
        self.speed.setMinimumHeight(34)
        self.speed.setValue(.15)
        self.speed.valueChanged.connect(lambda value: setattr(self.canvas, "limit", value))
        self.change_kind(0)
        self.items = QListWidget()
        self.message = QLabel()
        self.message.setWordWrap(True)
        self.message.setStyleSheet("color:#175cd3")
        side = QGroupBox("区域管理")
        side.setFixedWidth(292)
        v = QVBoxLayout(side)
        v.addLayout(row(self.kind, self.speed))
        v.addWidget(self.items, 1)
        v.addLayout(row(button("移除选中", self.remove), button("撤销修改", self.reload)))
        v.addWidget(self.message)
        v.addWidget(button("保存区域", self.store, "primary"))
        view = QVBoxLayout()
        view.addLayout(row(QLabel("左键拖动画线或矩形，右键平移，滚轮缩放"), None, button("全图", self.canvas.fit)))
        view.addWidget(self.canvas, 1)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 8, 0, 0)
        layout.addLayout(view, 1)
        layout.addWidget(side)

    def change_kind(self, idx):
        self.canvas.kind = list(NAMES)[idx]
        self.speed.setEnabled(idx == 2)

    def load(self, folder, grid):
        self.folder = Path(folder)
        self.path = self.folder / "zones.json"
        self.canvas.draft = None
        self.canvas.set_grid(grid)
        self.reload()

    def geometry(self):
        g = self.canvas.grid
        return [g.w, g.h, g.res, g.x, g.y, g.yaw]

    def reload(self):
        self.error = ""
        self.canvas.rules = []
        self.dirty = False
        try:
            if self.path.exists() and self.canvas.grid:
                data = json.loads(self.path.read_text(encoding="utf8"))
                if data["geometry"] != self.geometry():
                    raise ValueError("地图尺寸或原点已变化")
                for rule in data["rules"]:
                    if rule["kind"] not in NAMES or not .03 <= rule["limit"] <= .4:
                        raise ValueError("区域参数无效")
                    for x, y in (rule["a"], rule["b"]):
                        if not (type(x) is int and type(y) is int and
                                0 <= x < self.canvas.grid.w and 0 <= y < self.canvas.grid.h):
                            raise ValueError("区域超出地图")
                self.canvas.rules = data["rules"]
        except (OSError, TypeError, ValueError, KeyError) as exc:
            self.error = f"区域失效，请重新绘制并保存。{exc}"
        self.refresh()

    def paint_saved(self, painter):
        for rule in self.saved:
            draw(painter, rule)

    def refresh(self):
        if not self.dirty:
            self.saved = self.canvas.rules.copy()
            self.host.live_map.canvas.overlay = self.paint_saved
            self.host.live_map.canvas.update()
        self.items.clear()
        for i, rule in enumerate(self.canvas.rules):
            desc = f'  {rule["limit"]:.2f} m/s' if rule["kind"] == "speed" else ""
            self.items.addItem(f'{i+1:02}  {NAMES[rule["kind"]]}{desc}')
        self.canvas.update()
        self.message.setText(self.error or ("修改未保存" if self.dirty else "保存后随 Nav2 启动加载，原图不变。"))

    def add(self, rule):
        self.canvas.rules.append(rule)
        self.dirty = True
        self.refresh()
        self.items.setCurrentRow(len(self.canvas.rules)-1)

    def remove(self):
        i = self.items.currentRow()
        if i >= 0:
            self.canvas.rules.pop(i)
            self.dirty = True
            self.refresh()

    def store(self):
        if not self.canvas.grid or self.host._running("nav2"):
            return
        try:
            save(self.path, dict(geometry=self.geometry(), rules=self.canvas.rules))
            self.reload()
        except OSError as exc:
            self.message.setText(str(exc))

    def prepare(self, source, params):
        if self.dirty:
            raise ValueError("请先保存或撤销「地图区域」中的修改")
        self.reload()
        if self.error:
            raise ValueError(self.error)
        fine = self.host.cfg.get("fine_position") is True
        if not self.canvas.rules and not fine:
            return source, None
        out = Path(self.work.name)
        cfg = yaml.safe_load(Path(params).read_text())
        local = cfg["local_costmap"]["local_costmap"]["ros__parameters"]
        if fine:
            controller = cfg["controller_server"]["ros__parameters"]
            controller["general_goal_checker"]["xy_goal_tolerance"] = 0.01
            controller["FollowPath"]["xy_goal_tolerance"] = 0.01
            controller["FollowPath"]["vx_samples"] = 61
            local["resolution"] = 0.01
            cfg["ranger_localization_guard"]["ros__parameters"]["distance_limit"] = 0.01
        if not self.canvas.rules:
            (out/"params.yaml").write_text(yaml.safe_dump(cfg))
            return source, str(out/"params.yaml")
        spec = yaml.safe_load(Path(source).read_text(encoding="utf8"))
        if [float(spec["resolution"]), *map(float, spec["origin"])] != self.geometry()[2:]:
            raise ValueError("地图原点或分辨率已变化，请重新选择房间")
        image = QImage(str(Path(source).parent / spec["image"])).convertToFormat(QImage.Format_RGB32)
        if image.isNull() or (image.width(), image.height()) != tuple(self.geometry()[:2]):
            raise ValueError("源地图已变化，请重新选择房间")
        p = QPainter(image)
        for rule in self.canvas.rules:
            draw(p, rule, raster=True)
        p.end()
        if spec.get("negate", 0) or spec.get("mode", "trinary") != "trinary":
            raise ValueError("区域功能需要标准 trinary 非反色地图")
        if not image.save(str(out/"map.png")):
            raise OSError("生成导航地图失败")
        spec["image"] = "map.png"
        (out/"map.yaml").write_text(yaml.safe_dump(spec))
        if "static_layer" not in local["plugins"]:
            local["plugins"].insert(0, "static_layer")
            local["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer",
                                     "map_subscribe_transient_local": True}
        (out/"params.yaml").write_text(yaml.safe_dump(cfg))
        return str(out/"map.yaml"), str(out/"params.yaml")
