"""Offline checks for the 3-D-to-AMCL confirmation path."""
import math
import os
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtWidgets import QApplication, QMessageBox
from PyQt5.QtCore import Qt
from live_map import LiveMapPage, Grid
from shadow_panel import ShadowPanel
from pose_correction import StableFix, PoseCorrection
import numpy as np


def good(stamp, x=2., yaw=.1):
    return dict(state="tracking", score=.94, median=.04, pose=[x,1.,yaw], stamp=stamp,
                elapsed_ms=45, compensated=True, message="跟踪", scan="")


class CorrectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.page = page = LiveMapPage(lambda: "")
        self.addCleanup(page.close)
        self.host = SimpleNamespace(
            live_map=page, current_map_dir=lambda: "/test/B", current_map_name=lambda: "B",
            patrol=SimpleNamespace(active=False),
            center=SimpleNamespace(pending_return=False, docking=False, charging=False),
            trajectories=SimpleNamespace(recording=False, playing=False), _room_jobs={})
        self.panel = panel = ShadowPanel(self.host)
        self.addCleanup(panel.close)
        panel.load_room("/test/B")
        page.canvas.set_grid(Grid(np.zeros((50,50), np.int8), .1, [0,0,0]))
        page.proc, panel.proc = Mock(), Mock()
        page.revision, page.ready = 1, True
        page.watch.start(2000)
        page.correction_block = ""
        page.write = Mock(return_value=True)
        self.start = time.time_ns()-1_000_000_000
        for i in range(10):
            panel.handle(good(self.start+i*100_000_000))
        panel.refresh_correction()
        self.assertTrue(panel.correct.isEnabled(), panel.note.text())

    def test_confirm_initial_position_once(self):
        p = self.panel
        p.correct.click()
        box = p.confirmation
        self.assertIn("尚未初始化", box.text())
        self.assertEqual(box.windowModality(), Qt.NonModal)
        self.page.write.assert_not_called()
        box.button(QMessageBox.Yes).click()
        self.page.write.assert_called_once_with(cmd="correct_pose", revision=1, epoch=None,
                                               pose=[2.,1.,.1], scan_ns=self.start+900_000_000)
        self.assertTrue(self.page.correcting)
        self.assertFalse(p.correct.isEnabled())
        self.assertTrue(self.page.blocked())
        self.page.handle(dict(kind="correction", success=True, message="已核对"))
        self.assertFalse(self.page.correcting)
        self.assertEqual(p.note.text(), "已核对")

    def test_cancel_or_change_during_review(self):
        p = self.panel
        p.correct.click()
        p.confirmation.button(QMessageBox.Cancel).click()
        p.correct.click()
        self.page.revision += 1
        p.confirmation.button(QMessageBox.Yes).click()
        p.correct.click()
        self.page.correction_block = "车辆已移动"
        p.confirmation.button(QMessageBox.Yes).click()
        self.page.write.assert_not_called()
        self.assertFalse(p.correct.isEnabled())

    def test_stale_or_poor_tracking_clears_review(self):
        p = self.panel
        p.correct.click()
        p.status("未收到点云", "lost")
        self.assertIsNone(p.confirmation)
        p.handle(dict(good(time.time_ns()), score=.75))
        p.refresh_correction()
        self.assertFalse(p.correct.isEnabled())
        self.page.write.assert_not_called()

    def test_bars_active_tasks_and_blocked_cell(self):
        p = self.panel
        for obj, prop in ((self.page.canvas,"busy"),(self.page,"reserved"),
                          (self.host.trajectories,"recording"),(self.host.center,"docking")):
            with patch.object(obj, prop, True):
                self.assertTrue(p.correction_block())
        self.page.canvas.grid.cells[:] = 100
        self.assertIn("空闲", p.correction_block())

    def test_stable_window_yaw_wrap_and_freshness(self):
        window = StableFix()
        for i in range(9):
            window.observe(good(self.start+i*100_000_000, yaw=math.radians((-1)**i*179.5)))
        self.assertFalse(window.blocked())
        with patch("time.time_ns", return_value=self.start+2_000_000_000):
            self.assertTrue(window.blocked())
        window.observe(good(self.start+900_000_000, x=2.1))
        self.assertTrue(window.blocked())

    def auto_setup(self):
        self.panel.primary = self.page.session = "test"
        self.host.center.auto = self.host.patrol.daily = SimpleNamespace(isChecked=lambda: False)
        self.page.guard = dict(session="test", state="waiting", epoch=17, stamp=time.monotonic(),
                               auto_locate=True, auto_ready=True, confirm_ready=True, primary_active=False)

    def test_auto_submits_once_and_never_sends_goal(self):
        self.auto_setup()
        self.panel.refresh_correction()
        self.assertTrue(self.page.correcting)
        self.page.handle(dict(kind="correction", success=False, message="未核对"))
        self.panel.refresh_correction()
        self.assertEqual(self.page.write.call_count, 1)
        self.assertEqual(self.page.write.call_args.kwargs["cmd"], "correct_pose")
        self.assertTrue(self.page.write.call_args.kwargs["automatic"])
        self.assertIsNone(self.panel.confirmation)

    def test_auto_respects_manual_cancel(self):
        self.auto_setup()
        self.panel.correct.click()
        self.panel.confirmation.button(QMessageBox.Cancel).click()
        self.panel.refresh_correction()
        self.page.write.assert_not_called()

    def test_auto_blocked_by_estop_session_or_scheduled_job(self):
        self.auto_setup()
        self.page.can_drive = lambda: "仲裁锁定"
        self.panel.refresh_correction()
        self.page.can_drive = lambda: ""
        self.page.guard["session"] = "previous"
        self.panel.refresh_correction()
        self.page.guard["session"] = "test"
        self.host.patrol.daily.isChecked = lambda: True
        self.panel.refresh_correction()
        self.page.write.assert_not_called()

    def test_no_ack_on_old_amcl_or_tf_alone(self):
        c = PoseCorrection.__new__(PoseCorrection)
        c.node = SimpleNamespace(revision=2,guard={"epoch":2})
        c.pending = dict(pose=[.5,1.,.2], revision=2, epoch=1)
        c.sent_ns, c.amcl_ns = 1_000_000_000, 0
        c.emit, c.blocked = Mock(), Mock(return_value="")
        c.deadline, c.reply = time.monotonic()+1, None
        c.on_amcl(SimpleNamespace(header=SimpleNamespace(frame_id="map",
                                  stamp=SimpleNamespace(sec=0,nanosec=1))))
        c.check([.5,1.,.2], 2_000_000_000)
        c.emit.assert_not_called()
        c.deadline = time.monotonic()-1
        c.check([.5,1.,.2], 2_000_000_000)
        self.assertFalse(c.emit.call_args.kwargs["success"])
