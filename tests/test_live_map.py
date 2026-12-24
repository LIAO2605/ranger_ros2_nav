import base64
import math
import os
from pathlib import Path
import tempfile
import time
import unittest
import zlib
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtCore import QPointF, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QMessageBox
import numpy as np

from live_map import Grid, LiveMapPage


class MapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root / "map.pgm").write_bytes(b"P5\n3 2\n255\n" + bytes([0, 120, 254, 254, 254, 254]))
        path = root / "map.yaml"
        path.write_text("image: map.pgm\nresolution: 0.5\norigin: [-2, 1, 0]\n")
        self.page = LiveMapPage(lambda: "")
        self.addCleanup(self.page.close)
        self.page.load_room(path)
        self.page.resize(950, 430)
        self.page.show()
        self.app.processEvents()
        self.grid = self.page.preview
        self.live = dict(kind="grid", revision=1, resolution=.5, width=3, height=2,
                         origin=[-2, 1, 0],
                         cells=base64.b64encode(zlib.compress(self.grid.cells.tobytes())))
        self.state = dict(kind="state", ready=True, pose=[-1, 1.1, 0], plan=[], feedback=None,
                          guard=dict(ready=True, state="valid", score=.95, distance_limit=.03,
                                     message="定位匹配", stamp=time.monotonic()),
                          stamp=time.monotonic())

    def enable_cloud(self):
        p = self.page
        xyz = np.random.default_rng(55).uniform([-2, 1, 0], [-.5, 2, 1], (800, 3))
        (p.room/"scans.pcd").write_bytes(
            b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 800\nDATA binary\n"
            + xyz.astype("<f4").tobytes())
        p.set_cloud_mode(True)
        for _ in range(100):
            QTest.qWait(10)
            if p.canvas.cloud is not None:
                return
        self.fail(p.instructions.text())

    def test_cloud_ground_projection_and_heading(self):
        self.enable_cloud()
        p = self.page
        c = p.canvas
        p.write = Mock()
        c.set_grid(Grid(np.zeros((70, 80), np.int8), .05, [-2.4, .4, .42]))
        layer = c.cloud
        for angle, tilt in ((-.43, .75), (1.9, .40), (0., math.pi/2)):
            layer.angle, layer.tilt = angle, tilt
            c.zoom = 1.1
            a, b = c.screen(-1.25, 1.55), c.screen(-1.25, 1.9)
            np.testing.assert_allclose(c.pick(a), (-1.25, 1.55), atol=1e-8)
            xy = np.array([[-1.25, 1.55, 0]], dtype=np.float32)
            x, y, _ = layer.project(c, xy)
            np.testing.assert_allclose([x[0], y[0]], [a.x(), a.y()], atol=.51)
            QTest.mousePress(c, Qt.LeftButton, pos=a.toPoint())
            QTest.mouseRelease(c, Qt.LeftButton, pos=b.toPoint())
            self.assertLess(math.dist(c.goal[:2], (-1.25, 1.55)), .02)
            self.assertAlmostEqual(c.goal[2], math.pi/2, delta=.06)
            self.assertFalse(p.go.isEnabled())
        goal = c.goal
        QTest.mousePress(c, Qt.LeftButton, Qt.ShiftModifier, pos=a.toPoint())
        QTest.mouseRelease(c, Qt.LeftButton, Qt.ShiftModifier, pos=b.toPoint())
        self.assertIsNone(c.orbit)
        p.top_btn.click()
        p.view_btn.click()
        self.assertIsNone(c.cloud)
        p.view_btn.click()
        self.assertIs(c.cloud, layer)
        self.assertEqual(c.goal, goal)
        p.write.assert_not_called()

    def test_cloud_room_isolation_and_obstacles(self):
        self.enable_cloud()
        p = self.page
        c = p.canvas
        key, layer = p.cloud_key, c.cloud
        p.proc = Mock()
        p.handle(self.live)
        p.handle(self.state)
        for x, y in ((-1.75, 1.75), (-1.25, 1.75)):
            QTest.mouseClick(c, Qt.LeftButton, pos=c.screen(x, y).toPoint())
            self.assertIsNone(c.goal)
        p.set_scan(layer.xyz[:10])
        with tempfile.TemporaryDirectory() as room:
            p.load_room(p.room/"map.yaml", room)
            p.cloud_ready(key, layer, "")
            self.assertIsNone(c.cloud)
            self.assertIsNone(c.scan)
            self.assertIn("scans.pcd", p.instructions.text())
        p.set_cloud_mode(False)
        self.assertFalse(p.view_btn.isVisible())

    def test_reverse_is_confirmed_and_only_applies_to_one_goal(self):
        p = self.page
        p.proc, p.write = Mock(), Mock(return_value=True)
        p.handle(self.live)
        p.handle(self.state)
        target = (-1.75, 1.25, 0.0)
        p.canvas.goal = target
        p.on_selection()
        p.reverse.click()
        p.write.assert_not_called()
        p.reverse_dialog.button(QMessageBox.Cancel).click()
        p.write.assert_not_called()
        p.reverse.click()
        p.guard["epoch"] = 2
        p.reverse_dialog.button(QMessageBox.Yes).click()
        p.write.assert_not_called()
        p.reverse.click()
        p.reverse_dialog.button(QMessageBox.Yes).click()
        p.write.assert_called_once_with(cmd="go", revision=1, goal=target, reverse=True)
        p.handle(dict(kind="accepted"))
        self.assertIn("倒车", p.task.text())
        self.assertFalse(p.reverse.isEnabled())
        p.handle(dict(kind="done", message="已取消"))
        p.canvas.goal = target
        p.on_selection()
        p.go.click()
        p.write.assert_called_with(cmd="go", revision=1, goal=target)

    def test_free_space_and_origin(self):
        g = self.grid
        self.assertTrue(g.free(-1.75, 1.25))
        for x, y in [(-1.75, 1.75), (-1.25, 1.75), (-2.1, 1.25), (-1, 2)]:
            self.assertFalse(g.free(x, y))
        g = Grid(np.zeros((20, 41), dtype=np.int8), .05, [-2, 1, math.pi/2])
        x, y = g.world(QPointF(10, 15))
        self.assertAlmostEqual(x, -2.25)
        self.assertAlmostEqual(y, 1.5)
        self.assertAlmostEqual(g.pixel(x, y).y(), 15)
        self.assertAlmostEqual(g.pixel(x, y).x(), 10)

    def test_drag_requires_confirmation_and_clear_on_stale(self):
        p = self.page
        c = p.canvas
        p.proc = Mock()
        p.write = Mock(return_value=True)
        p.handle(self.live)
        p.handle(self.state)
        pt = c.screen(-1.75, 1.25).toPoint()
        QTest.mousePress(c, Qt.LeftButton, pos=pt)
        QTest.mouseRelease(c, Qt.LeftButton, pos=pt + QPointF(0, -30).toPoint())
        self.assertAlmostEqual(c.goal[2], math.pi/2)
        self.assertEqual(p.heading.value(), 90.)
        self.assertTrue(p.go.isEnabled())
        p.write.assert_not_called()
        p.go.click()
        self.assertFalse(p.heading.isEnabled())
        p.go.click()
        p.write.assert_called_once_with(cmd="go", goal=c.goal, revision=1)
        p.cancel.click()
        self.assertTrue(c.busy)
        self.assertFalse(p.cancel.isEnabled())
        p.handle(dict(kind="done", message="导航已取消"))
        self.assertFalse(c.busy)
        QTest.mouseClick(c, Qt.LeftButton, pos=pt)
        p.watch.start(25)
        QTest.qWait(60)
        self.assertIsNone(c.pose)
        self.assertFalse(p.go.isEnabled())

    def test_heading_editor_changes_only_orientation(self):
        p = self.page
        p.proc = Mock()
        p.write = Mock(return_value=True)
        p.handle(self.live)
        p.handle(dict(self.state, pose=[-1, 1.1, math.radians(-37.5)]))
        c = p.canvas
        QTest.mouseClick(c, Qt.LeftButton, pos=c.screen(-1.75, 1.25).toPoint())
        xy = c.goal[:2]
        self.assertEqual(p.heading.value(), -37.5)
        p.heading.setFocus()
        p.heading.selectAll()
        QTest.keyClicks(p.heading, "179.5")
        p.update_controls()
        p.go.click()
        self.assertEqual(c.goal[:2], xy)
        self.assertAlmostEqual(c.goal[2], math.radians(179.5))
        p.write.assert_called_once_with(cmd="go", goal=c.goal, revision=1)
        p.handle(dict(kind="align_check"))
        self.assertTrue(c.busy)
        self.assertTrue(p.cancel.isEnabled())
        self.assertFalse(p.heading.isEnabled())
        p.handle(dict(kind="done", result="failed", message="朝向未达标"))
        self.assertIn("未达标", p.task.text())
        self.assertFalse(c.busy)

    def test_offline_obstacle_mismatch_and_lock(self):
        p = self.page
        c = p.canvas
        QTest.mouseClick(c, Qt.LeftButton, pos=c.screen(-1.75, 1.25).toPoint())
        self.assertIsNotNone(c.goal)
        self.assertFalse(p.go.isEnabled())
        p.proc = Mock()
        p.handle(dict(self.live, origin=[0, 0, 0]))
        p.handle(self.state)
        self.assertIn("不匹配", p.status.text())
        p.handle(self.live)
        p.handle(self.state)
        QTest.mouseClick(c, Qt.LeftButton, pos=c.screen(-1.75, 1.75).toPoint())
        self.assertIsNone(c.goal)
        p.can_drive = lambda: "锁定"
        QTest.mouseClick(c, Qt.LeftButton, pos=c.screen(-1.75, 1.25).toPoint())
        self.assertIsNotNone(c.goal)
        self.assertFalse(p.go.isEnabled())
        p.handle(dict(self.state, pose=None))
        self.assertIsNone(c.pose)
