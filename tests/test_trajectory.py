"""Trajectory workflow against a temporary room and synthetic map client."""
import json
import math
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtWidgets import QMessageBox
import nav_launcher_ui as ui
from trajectory import Track, geometry


class Trajectories(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = ui.QApplication.instance() or ui.QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.room = root / '实验室'
        self.room.mkdir()
        (self.room/'map.pgm').write_bytes(b'P5\n100 70\n255\n' + bytes([254])*7000)
        (self.room/'map.yaml').write_text('image: map.pgm\nresolution: 0.1\norigin: [0, 0, 0]\n')
        self.old = self.room/'recorded_path.json'
        self.raw = json.dumps(dict(points=[dict(x=1, y=1, yaw=0), dict(x=2, y=1, yaw=0)]))
        self.old.write_text(self.raw)
        (self.room/'trajectory_bad.json').write_text('{"points":[{"x":NaN,"y":1}]}')
        maps = patch.object(ui, "MAPS_DIR", tmp.name)
        maps.start()
        self.addCleanup(maps.stop)
        with patch.object(ui.NavLauncherWindow, "_start_status_timer"), patch.object(ui.NavLauncherWindow, "_start_estop_client"):
            self.w = ui.NavLauncherWindow()
        self.w.timer = ui.QTimer(self.w)
        self.addCleanup(self.w.close)
        self.t, self.m = self.w.trajectories, self.w.live_map
        self.w.show()
        self.app.processEvents()
        self.m.proc = Mock()
        self.addCleanup(setattr, self.m, "proc", None)
        self.m.write = Mock(return_value=True)
        self.m.revision = 1
        self.m.can_drive = lambda: ""
        self.sample(1.)

    def sample(self, x, y=1., angle=0., epoch=42):
        self.m.handle(dict(kind="state", ready=True, pose=[x, y, angle], plan=[], feedback=None,
                           guard=dict(ready=True, epoch=epoch, state="valid", score=.88, distance_limit=.03,
                                      message="已定位", stamp=time.monotonic()), stamp=time.monotonic()))

    def record(self, name):
        t = self.t
        t.record.click()
        self.assertTrue(t.recording)
        self.assertFalse(t.delete.isEnabled())
        self.assertIs(self.w.tabs.currentWidget(), self.m)
        self.sample(1.22)
        self.sample(1.37)
        self.assertEqual(len(self.m.canvas.recorded), 3)
        self.assertIn("录制中", t.label.text())
        t.checkpoint()
        self.assertEqual(len(Track.load(t.current.file).points), 3)
        self.sample(1.39)
        t.action.click()
        self.assertFalse(t.recording)
        self.assertTrue(t.dialog.isVisible())
        t.dialog.setTextValue(name)
        t.dialog.accept()
        self.app.processEvents()
        self.assertEqual(t.current.points[-1][0], 1.39)
        self.assertEqual(t.current.name, name)
        self.assertTrue(t.current.file.is_file())
        return t.current.file

    def test_legacy_named_live_preview_multiple_delete_and_rooms(self):
        t = self.t
        self.assertEqual(len(t.tracks), 1)
        t.preview.click()
        self.assertEqual(self.m.canvas.recorded[0], (1., 1., 0.))
        self.assertTrue(self.m.track_bar.isVisible())
        self.assertFalse(self.m.canvas.busy)
        a = self.record("南门 / A")
        self.sample(1.)
        b = self.record("返程")
        self.assertNotEqual(a, b)
        self.assertEqual(a.parent, self.room)
        self.assertEqual(self.old.read_text(), self.raw)
        t.load_room(self.room)
        self.assertEqual(len(t.tracks), 3)
        t.combo.setCurrentIndex(next(i for i, item in enumerate(t.tracks) if item.file == a))
        self.assertEqual(t.current.name, "南门 / A")
        self.assertEqual(self.m.canvas.recorded[-1][0], 1.39)
        t.delete.click()
        t.dialog.button(QMessageBox.No).click()
        self.assertTrue(a.exists())
        t.delete.click()
        t.dialog.button(QMessageBox.Yes).click()
        self.assertFalse(a.exists())
        self.assertTrue(b.exists())
        self.assertEqual(len(t.tracks), 2)
        self.assertFalse(self.m.canvas.recorded)
        t.load_room(self.room.parent)
        self.assertFalse(t.tracks)
        self.assertFalse(t.forward.isEnabled())
        t.load_room(self.room)
        self.assertEqual(len(t.tracks), 2)
        self.assertEqual(self.old.read_text(), self.raw)

    def test_replay_uses_selected_route_with_cancel_and_direction(self):
        t = self.t
        self.record("巡检")
        self.m.write.reset_mock()
        t.reverse.click()
        self.assertTrue(self.m.canvas.busy)
        self.assertTrue(t.playing)
        self.assertFalse(t.delete.isEnabled())
        cmd = self.m.write.call_args.kwargs
        self.assertEqual(cmd["cmd"], "go")
        self.assertEqual(cmd["route"][0][0], 1.39)
        self.assertAlmostEqual(abs(cmd["route"][-1][2]), math.pi)
        self.assertEqual(cmd["goal"][:2], (1., 1.))
        t.action.click()
        self.m.write.assert_called_with(cmd="cancel")
        self.assertTrue(t.playing)
        self.m.handle(dict(kind="done", message="已取消", result="canceled"))
        self.assertFalse(t.playing)
        self.assertTrue(t.delete.isEnabled())
        t.forward.click()
        self.assertEqual(self.m.write.call_args.kwargs["route"][-1], (1.39, 1., 0.))
        self.m.handle(dict(kind="done", message="定位异常", result="localization_lost"))
        self.assertFalse(t.playing)
        self.assertIsNone(self.m.canvas.goal)
        self.assertFalse(self.m.go.isEnabled())

    def test_no_empty_overwrite_interruptions_and_blocked_navigation(self):
        t = self.t
        self.m.canvas.pose = None
        t.toggle_record()
        self.assertFalse(t.recording)
        self.sample(1.)
        t.toggle_record()
        t.toggle_record()
        self.assertEqual(len(t.tracks), 1)
        self.assertEqual(self.old.read_text(), self.raw)
        t.toggle_record()
        self.sample(1.25)
        self.sample(4.5)
        self.assertFalse(t.recording)
        self.assertEqual(t.current.points[-1][0], 1.25)
        t.toggle_record()
        self.sample(4.74)
        self.m.reset()
        self.assertFalse(t.recording)
        self.assertEqual(Track.load(t.current.file).points[-1][0], 4.74)
        self.m.write.reset_mock()
        t.play()
        self.m.write.assert_not_called()
        self.assertFalse(t.playing)

    def test_reduce_preserves_corner_and_rejects_blocked_segment(self):
        g = self.m.preview
        t = Track(self.room/"test.json", "路线", geometry(g))
        t.grid[2] += 1e-8
        for n in range(11):
            t.append((1+n/10, 1., 0.))
        for n in range(11):
            t.append((2., 1+n/10, math.pi/2))
        reduced = t.route(g)
        self.assertLess(len(reduced), len(t.points))
        self.assertIn((2., 1.), [p[:2] for p in reduced])
        self.assertEqual(reduced[-1], t.points[-1])
        t.grid[3] += 1.
        with self.assertRaisesRegex(ValueError, "地图"):
            t.route(g)
        t.grid = []
        t.points = [(1., 1., 0.), (2., 1., 0.)]
        g.cells[10, 15] = 100
        with self.assertRaisesRegex(ValueError, "不通"):
            t.route(g)
