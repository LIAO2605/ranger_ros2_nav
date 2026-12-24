"""Orthographic point-cloud layer for the live map. All overlays share its ground transform."""
import math

import numpy as np
from PyQt5.QtCore import QObject, QPointF, QRunnable, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF

from point_map import read_map

OBLIQUE = (-.42, .64)


def fingerprint(path):
    stat = path.stat()
    return path, stat.st_ino, stat.st_mtime_ns, stat.st_size


class _Result(QObject):
    loaded = pyqtSignal(object, object, str)


class ReadCloud(QRunnable):
    """Load display geometry without importing ROS or starting a second matcher."""
    def __init__(self, key):
        super().__init__()
        self.key = key
        self.result = _Result()

    def run(self):
        try:
            points = read_map(self.key[0])
            if len(points) < 500 or np.abs(points).max() > 10000:
                raise ValueError("点云坐标异常或有效点太少")
            # Clip ceilings and floor clutter only in the display copy.
            z = points[:, 2]
            points = points[(z > -.32) & (z < 2.32)]
            if len(points) < 50:
                raise ValueError("当前地图没有足够的可见点")
            points = points[::max(1, math.ceil(len(points)/150000))].astype(np.float32)
            if fingerprint(self.key[0]) != self.key:
                raise ValueError("读取期间地图已更换，请刷新房间")
            layer = CloudLayer(points)
        except (OSError, ValueError, KeyError, IndexError, MemoryError) as exc:
            self.result.loaded.emit(self.key, None, str(exc))
        else:
            self.result.loaded.emit(self.key, layer, "")


class CloudLayer:
    def __init__(self, xyz):
        self.xyz = xyz
        self.cache_key = self.image = None
        # Store a different shade per height band. Walls near the floor are
        # brightest so the walkable edge is easy to identify at a shallow tilt.
        self.colors = np.array([0xff407599, 0xff4daacc, 0xff6edbdf, 0xff84cdec,
                                0xff84b7f7, 0xffa0a6fb], np.uint32)
        self.bands = np.searchsorted([.04, .35, .85, 1.3, 1.8], xyz[:, 2])
        self.sample = xyz[::max(1, len(xyz)//12000)]
        self.angle, self.tilt = OBLIQUE
        self.fit()

    def fit(self):
        c, s = math.cos(self.angle), math.sin(self.angle)
        a, b = math.sin(self.tilt), math.cos(self.tilt)
        x, y, z = self.sample.T
        uv = np.column_stack((c*x-s*y, (s*x+c*y)*a+z*b))
        lo, hi = np.percentile(uv, [.3, 99.7], axis=0)
        self.span = np.maximum(hi-lo, 2.)
        u, v = (lo+hi)*.5
        return c*u+s*v/a, -s*u+c*v/a

    def scale(self, w, h):
        return float(.90 * min((w-24)/self.span[0], (h-34)/self.span[1]))

    def project(self, canvas, points):
        # Use the exact same XY projection as map selection, then lift by Z.
        origin = canvas.screen(0, 0)
        ex, ey = canvas.screen(1, 0)-origin, canvas.screen(0, 1)-origin
        x, y, z = points.T
        px = x*ex.x() + y*ey.x() + origin.x()
        py = x*ex.y() + y*ey.y() + origin.y() - z*math.cos(self.tilt)*canvas.scale()/canvas.grid.res
        ix, iy = np.rint(px).astype(np.int32), np.rint(py).astype(np.int32)
        ok = (ix >= 0) & (iy >= 0) & (ix < canvas.width()-1) & (iy < canvas.height()-1)
        return ix[ok], iy[ok], ok

    def background(self, canvas, ground):
        w, h = canvas.width(), canvas.height()
        g = canvas.grid
        key = (w, h, g, ground, self.tilt)
        if self.cache_key == key:
            return self.image
        image = QImage(w, h, QImage.Format_RGB32)
        image.fill(QColor("#0c192b"))
        painter = QPainter(image)
        painter.setTransform(ground)
        painter.setRenderHint(QPainter.SmoothPixmapTransform, canvas.scale() < 1.)
        if not hasattr(g, 'floor_image'):
            # Unknown and occupied cells retain the same boundaries as Nav2.
            pixels = np.ascontiguousarray(g.cells[::-1])
            floor = QImage(pixels.data, g.w, g.h, g.w, QImage.Format_Indexed8)
            floor.setColorTable([QColor(s).rgb() for s in (
                ["#11253b"] + ["#35455b"]*64 + ["#e19565"]*36 + ["#0c192b"]*155)])
            g.floor_image = floor.convertToFormat(QImage.Format_RGB32)
        painter.drawImage(0, 0, g.floor_image)
        painter.setClipRect(QRectF(0, 0, g.w, g.h))
        # A metre grid follows the true map axes even for rotated map origins.
        corners = [g.world(QPointF(i, j)) for i in (0, g.w) for j in (0, g.h)]
        xs, ys = zip(*corners)
        step = max(1, math.ceil(12 * g.res / canvas.scale()),
                   math.ceil(max(g.w, g.h) * g.res / 400))
        for k in range(math.floor(min(xs)/step), math.ceil(max(xs)/step)+1):
            painter.setPen(QPen(QColor("#24435e" if k % 5 == 0 else "#1b354e"), 0))
            painter.drawLine(g.pixel(k*step, min(ys)), g.pixel(k*step, max(ys)))
        for k in range(math.floor(min(ys)/step), math.ceil(max(ys)/step)+1):
            painter.setPen(QPen(QColor("#24435e" if k % 5 == 0 else "#1b354e"), 0))
            painter.drawLine(g.pixel(min(xs), k*step), g.pixel(max(xs), k*step))
        painter.end()
        # Cache the raster, never a second transform of the previous frame.
        x, y, ok = self.project(canvas, self.xyz)
        ptr = image.bits()
        ptr.setsize(image.sizeInBytes())
        pixels = np.frombuffer(ptr, np.uint32).reshape(h, w)
        colors = self.colors[self.bands[ok]]
        if canvas.scale()/g.res > 26:
            pixels[y+1, x] = pixels[y, x+1] = colors
        pixels[y, x] = colors
        self.cache_key, self.image = key, image
        return image

    def paint(self, painter, canvas, ground, scan):
        painter.drawImage(0, 0, self.background(canvas, ground))
        if scan is not None:
            x, y, _ = self.project(canvas, scan[(scan[:, 2] > -.32) & (scan[:, 2] < 2.32)])
            painter.setPen(QPen(QColor("#48ffb7"), 2))
            if len(x):
                painter.drawPoints(QPolygonF([QPointF(float(i), float(j)) for i, j in zip(x, y)]))

    def hud(self, p, canvas, scan):
        p.save()
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(9, 23, 39, 220))
        p.drawRoundedRect(QRectF(10, 10, 139, 28), 6, 6)
        p.setBrush(QColor("#48ffb7" if scan is not None else "#8acbf9"))
        p.drawEllipse(QPointF(24, 24), 3.5, 3.5)
        p.setPen(QColor("#ebf7ff"))
        p.drawText(QRectF(35, 10, 113, 28), Qt.AlignVCenter, "3D  ·  实时扫描" if scan is not None else "3D  ·  点云地图")
        x, y = canvas.width()-48, canvas.height()-46
        c, s = math.cos(self.angle), math.sin(self.angle)
        for label, dx, dy, color in (("X", c, -s*math.sin(self.tilt), "#ff9e8b"),
                                     ("Y", -s, -c*math.sin(self.tilt), "#75efc2"),
                                     ("Z", 0., -math.cos(self.tilt), "#86bdff")):
            if label == "Z" and (abs(dy) < .25 or min(abs(s), abs(c)) < .32):
                continue
            p.setPen(QPen(QColor(color), 2, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(QPointF(x, y), QPointF(x+dx*23, y+dy*23))
            tx = x+dx*35 if label != "Z" else x
            ty = y+dy*35 if label != "Z" else y-37
            p.drawText(QRectF(tx-8, ty-9, 16, 18), Qt.AlignCenter, label)
        p.restore()
