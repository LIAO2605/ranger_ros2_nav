"""Offline checks for the optional observer. No ROS graph or real robot required."""
import math
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import numpy as np
from PyQt5.QtWidgets import QApplication
from PyQt5.QtTest import QTest

from shadow_panel import ShadowPanel
from shadow_client import encode, unpack

try:
    import localization3d as loc
except ModuleNotFoundError as exc:
    if exc.name not in ("scipy", "small_gicp"):
        raise
    loc = None


class ShadowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_decode_livox_and_bad_fields(self):
        data = np.zeros(2, dtype=dict(names=["xyz", "time"], formats=[(">f4", 3), ">f8"],
                                      offsets=[0, 18], itemsize=29))
        data["xyz"] = [[1,2,3],[4,5,6]]
        data["time"] = [10**9, 10**9+50_000_000]
        fields = [SimpleNamespace(name=k, offset=4*i, datatype=7, count=1) for i,k in enumerate("xyz")]
        fields.append(SimpleNamespace(name="timestamp", offset=18, datatype=8, count=1))
        header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0))
        msg = SimpleNamespace(fields=fields, header=header, width=1, height=2, point_step=26,
                              is_bigendian=True, row_step=29, data=data.tobytes())
        xyz, offsets = unpack(msg)
        np.testing.assert_allclose(xyz, data["xyz"])
        np.testing.assert_allclose(offsets, [0, 50_000_000])
        header.stamp.sec = 2
        self.assertIsNone(unpack(msg)[1])
        fields[0].offset = 25
        with self.assertRaises(ValueError):
            unpack(msg)

    def test_panel_stale_export_and_room_change(self):
        panel = ShadowPanel()
        self.addCleanup(panel.close)
        with tempfile.TemporaryDirectory() as folder:
            panel.load_room(folder)
            panel.run.click()
            self.assertIsNone(panel.proc)
            self.assertIn("scans.pcd", panel.state.text())
            panel.handle(dict(state="tracking", message="三维跟踪中", stamp=10,
                              compensated=True, elapsed_ms=30, score=.89, median=.045,
                              pose=[2,3,.5], amcl=[2,4,.5], difference=[1,0],
                              scan=encode(np.ones((2,3)))))
            self.assertIn("偏差", panel.state.text())
            self.assertEqual(panel.view.pose, [2,3,.5])
            panel.watch.start(15)
            QTest.qWait(60)
            self.assertIsNone(panel.view.pose)
            self.assertIsNone(panel.view.scan)
            self.assertEqual(panel.gap.text(), "—")
            csv = Path(folder)/"report.csv"
            with patch("shadow_panel.QFileDialog.getSaveFileName", return_value=(str(csv), "")):
                panel.export.click()
            self.assertIn("10,tracking,0.89", csv.read_text())
            panel.load_room(Path(folder)/"other")
            self.assertFalse(panel.records)
            self.assertFalse(panel.export.isEnabled())


@unittest.skipIf(loc is None, "Optional GICP dependency missing")
class MatcherTests(unittest.TestCase):
    def test_invalid_pcd(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"bad.pcd"
            path.write_bytes(b"FIELDS x y z\nTYPE F F F\nSIZE 4 4 4\nPOINTS 1000\nDATA binary\n")
            with self.assertRaises(ValueError):
                loc.read_map(path)

    def test_angle_wrap_and_deskew(self):
        d, angle = loc.delta([0,0,math.radians(-179)], [3,4,math.radians(179)])
        self.assertEqual(d, 5)
        self.assertAlmostEqual(angle, 2)
        T = np.eye(4)
        T[:2,:2] = [[0,-1],[1,0]]
        T[0,3] = 1
        out = loc.deskew(np.array([[1.,0,0]]*3), np.array([0,1,2]), np.eye(4), T)
        np.testing.assert_allclose(out, [[1,0,0],[.5+math.sqrt(.5),math.sqrt(.5),0],[1,1,0]], atol=1e-8)

    def test_ambiguity_jump_and_reacquisition(self):
        # Exercise the real quality/state gates with deterministic registration candidates.
        rng = np.random.default_rng(32)
        cloud = rng.uniform([-2,-2,0], [2,2,2], (2500,3))
        cloud = np.vstack((cloud, rng.uniform([-2,-2,3.5], [2,2,3.5], (500,3))))
        T, alt = np.eye(4), np.eye(4)
        alt[0,3] = 2
        m = loc.Matcher.__new__(loc.Matcher)
        m.reset()
        m.top = 3.5
        m.search = SimpleNamespace(seeds=lambda *_: [T, alt])
        m.refine = lambda seed, *_: seed
        m.score = lambda *_: (.9,.04)
        self.assertEqual(m.match(cloud, 1)["state"], "lost")
        self.assertIsNone(m.pose)
        m.search = SimpleNamespace(seeds=lambda *_: [T])
        for stamp in (2.,2.1):
            result = m.match(cloud, stamp)
            self.assertNotIn("transform", result)
        with self.assertRaises(ValueError):
            m.match(cloud, 2.1)
        self.assertEqual(m.match(cloud,2.2)["state"], "tracking")
        m.refine = lambda *_: alt
        self.assertEqual(m.match(cloud,2.3)["state"], "lost")
        m.refine = lambda seed, *_: seed
        self.assertEqual(m.match(cloud,2.4)["state"], "checking")
        self.assertEqual(m.match(cloud,2.5)["state"], "checking")
        self.assertEqual(m.match(cloud,2.6)["state"], "tracking")
        self.assertEqual(m.match(cloud,6.)["state"], "checking")
