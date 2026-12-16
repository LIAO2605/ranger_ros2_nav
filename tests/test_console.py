"""Offline PyQt tests. Use temporary rooms, local processes and no hardware."""
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtTest import QTest

import nav_launcher_ui as ui


class ConsoleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = ui.QApplication.instance() or ui.QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for name in ("A", "B"):
            room = self.root / name
            room.mkdir()
            (room / "map.yaml").touch()
            (room / "robot_positions.txt").write_text(f"1 2 0 0 0 0 {name}\n")
        maps = patch.object(ui, "MAPS_DIR", tmp.name)
        maps.start()
        self.addCleanup(maps.stop)
        with patch.object(ui.NavLauncherWindow, "_start_status_timer"), \
             patch.object(ui.NavLauncherWindow, "_start_estop_client"):
            self.w = ui.NavLauncherWindow()
        self.w.timer = ui.QTimer(self.w)
        self.w.refresh_hardware_status = self.w._refresh_map_status
        self.addCleanup(self.w.close)
        self.link = self.root / "current"

    def wait_for(self, predicate, timeout=1500):
        deadline = time.monotonic() + timeout / 1000
        while not predicate() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.assertTrue(predicate())

    def test_room_lock_and_switch(self):
        w = self.w
        self.assertEqual(self.link.resolve(), self.root / "A")
        self.assertIn("A", w.quick_wp_combo.currentText())
        proc = ui.QProcess(w)
        proc.start("sleep", ["1"])
        self.addCleanup(proc.kill)
        w.processes["nav2"] = proc
        w._sync_room_controls()
        self.assertFalse(any(c.isEnabled() for c in (*w.room_controls, *w.map_edit_controls)))
        w.map_combo.setCurrentIndex(1)
        self.assertEqual(w.current_map_name(), "A")
        self.assertFalse(w._refresh_map_list("B"))
        self.assertEqual(self.link.resolve(), self.root / "A")
        proc.kill()
        proc.waitForFinished(1000)
        w._on_service_finished("nav2", proc, 0)
        self.assertTrue(w.map_combo.isEnabled())
        w.map_combo.setCurrentIndex(1)
        self.assertEqual(self.link.resolve(), self.root / "B")
        self.assertIn("B", w.quick_wp_combo.currentText())

    def test_preserve_existing_current_file(self):
        self.link.unlink()
        self.link.write_text("keep")
        self.w.map_combo.setCurrentIndex(1)
        self.assertEqual(self.link.read_text(), "keep")
        self.assertEqual(self.w.current_map_name(), "A")
        self.assertIn("更新 current 失败", self.w.log_view.toPlainText())

    def test_async_map_job_and_start_failure(self):
        w = self.w
        w._run_oneshot("转图", "sleep", ["0.08"], map_edit=True)
        self.assertFalse(w.map_combo.isEnabled())
        self.assertFalse(w.service_buttons["nav2"][0].isEnabled())
        self.wait_for(lambda: w.map_combo.isEnabled())
        self.assertTrue(w.service_buttons["nav2"][0].isEnabled())
        w._run_oneshot("录点", "/missing/program", [], room=True)
        self.wait_for(lambda: w.map_combo.isEnabled())
        self.assertFalse(w.oneshot_procs)

    def test_nonblocking_probes(self):
        w = self.w
        events = []
        w._probe("slow", "sleep", ["3"], lambda *a: events.append(a), 120)
        w._probe("slow", "true", [], lambda *a: events.append("duplicate"))
        ui.QTimer.singleShot(10, lambda: events.append("responsive"))
        self.wait_for(lambda: not w._probes)
        self.assertEqual(events, ["responsive", (None, "")])
        w._probe("missing", "/missing/program", [], w._lidar_result)
        self.wait_for(lambda: not w._probes)
        self.assertIn("失败", w.lbl_lidar.text())
        w._can_result(0, "can0 DOWN <LOWER_UP>")
        self.assertIn("未激活", w.lbl_can.text())
        w._can_result(0, "can0 UP <UP,LOWER_UP>")
        self.assertIn("已启动", w.lbl_can.text())

    def start_stub(self, code):
        self.w._estop_proc.start(sys.executable, ["-u", "-c", code])
        self.assertTrue(self.w._estop_proc.waitForStarted())

    def mock_services(self):
        self.launched = []
        w = self.w
        # No ROS, real subprocess cleanup, drivers or Nav2 in these tests.
        w._arbiter_free_stamp = time.monotonic()
        w._start_estop_client = lambda: None
        w._running = self.launched.__contains__
        w._launch_service = lambda key, cmd, active_yaml: self.launched.append(key)
        w.rules.prepare = lambda source, params: (source, None)

    def test_discovery_external_arbiter_and_base(self):
        self.mock_services()
        w = self.w
        w._arbiter_free_stamp = 0
        w.toggle_service("ranger_base")
        self.assertEqual(self.launched, [])
        self.start_stub("""
import json, time, sys
print(json.dumps(dict(can_start_arbiter=False, stamp=time.monotonic())))
print(json.dumps(dict(active=False, routed=True, base_present=True,
                      source="idle", stamp=time.monotonic())))
sys.stdin.read()
""")
        self.wait_for(w._arbiter_ready)
        self.assertFalse(w._pending_start)
        self.assertEqual(self.launched, [])
        self.assertIn("已连接", w.log_view.toPlainText())

    def test_base_exit_with_nav_requires_nav_restart_even_when_idle(self):
        self.mock_services()
        w = self.w
        self.launched.append("nav2")
        w.estop_active = False
        w._arbiter_routed = True
        w._arbiter_source = "idle"
        w._estop_stamp = time.monotonic()
        base = w.processes["ranger_base"] = ui.QProcess(w)
        w._on_service_finished("ranger_base", base, 1)
        w.toggle_service("ranger_base")
        self.assertEqual(self.launched, ["nav2"])
        nav = w.processes["nav2"] = ui.QProcess(w)
        self.launched.clear()
        w._on_service_finished("nav2", nav, 0)
        w.toggle_service("ranger_base")
        self.assertEqual(self.launched, ["ranger_base"])

    def test_auto_arbiter_waits_for_routing_and_starts_once(self):
        self.mock_services()
        w = self.w
        w.toggle_service("ranger_base")
        w.toggle_service("nav2")
        self.assertEqual(self.launched, ["arbiter"])
        self.assertFalse(w.map_combo.isEnabled())
        with patch.object(w, "stop_service") as stop:
            w.toggle_service("arbiter")
            stop.assert_not_called()
        self.start_stub("""
import json, time, sys
for routed in [False, True]:
    print(json.dumps(dict(active=False, routed=routed, source="idle", stamp=time.monotonic())))
    sys.stdin.readline()
""")
        self.wait_for(lambda: w.estop_active is False)
        self.assertEqual(self.launched, ["arbiter"])
        w._estop_proc.write(b"go\n")
        self.wait_for(lambda: self.launched == ["arbiter", "ranger_base", "nav2"])
        self.assertFalse(w._start_timeout.isActive())
        self.assertFalse(w._navigation_blocked())

    def test_pending_nav_cancel_timeout_and_stop_all(self):
        self.mock_services()
        w = self.w
        w.toggle_service("nav2")
        w.toggle_service("nav2")
        self.assertTrue(w.map_combo.isEnabled())
        w.toggle_service("nav2")
        w._start_timeout.start(10)
        self.wait_for(lambda: not w._pending_start)
        self.assertIn("超时", w.log_view.toPlainText())
        w.toggle_service("ranger_base")
        w.stop_all_services()
        self.assertFalse(w._pending_start)
        self.start_stub("""
import json, time, sys
print(json.dumps(dict(active=False, routed=True, source="idle", stamp=time.monotonic())))
sys.stdin.read()
""")
        self.wait_for(w._arbiter_ready)
        self.assertEqual(self.launched, ["arbiter"])

    def test_locked_or_lost_feedback_never_resumes(self):
        self.mock_services()
        w = self.w
        w.toggle_service("nav2")
        self.start_stub("""
import json, time, sys
for locked in [True, False]:
    print(json.dumps(dict(active=locked, routed=True, source="idle", stamp=time.monotonic())))
    sys.stdin.readline()
""")
        self.wait_for(lambda: w.estop_active is True)
        self.assertFalse(w._pending_start)
        w.toggle_service("ranger_base")
        w._estop_proc.write(b"go\n")
        self.wait_for(w._arbiter_ready)
        self.assertEqual(self.launched, ["arbiter"])
        w._estop_stamp -= 2
        w.toggle_service("ranger_base")
        self.assertTrue(w._pending_start)
        w._estop_lost()
        self.assertFalse(w._pending_start)

    def test_no_restart_with_live_nav_or_old_input(self):
        self.mock_services()
        w = self.w
        self.launched.append("nav2")
        w.toggle_service("ranger_base")
        w.toggle_service("arbiter")
        self.assertFalse(w._pending_start)
        w.estop_active = False
        w._arbiter_routed = True
        w._estop_stamp = time.monotonic()
        w._arbiter_source = "nav"
        w.toggle_service("ranger_base")
        self.assertEqual(self.launched, ["nav2"])
        self.assertIn("旧目标", w.log_view.toPlainText())

    def test_estop_cancels_pending_even_if_client_down(self):
        self.mock_services()
        w = self.w
        w.toggle_service("ranger_base")
        w.btn_estop.click()
        self.assertFalse(w._pending_start)
        self.assertFalse(w._start_timeout.isActive())
        self.assertEqual(self.launched, ["arbiter"])

    def test_ack_needs_status_and_stale_status_blocks_release(self):
        w = self.w
        self.start_stub("""
import sys, json, time
def send(**kw):
    print(json.dumps(dict(kw, stamp=time.monotonic())))
send(active=False)
for line in sys.stdin:
    req = json.loads(line)
    send(id=req["id"]-1, success=False)
    send(id=req["id"], success=True)
    time.sleep(.15)
    send(active=req["active"])
""")
        self.wait_for(lambda: w.estop_active is False)
        w.btn_estop.click()
        self.wait_for(lambda: w._estop_ack)
        self.assertFalse(w.estop_active)
        self.assertFalse(w.btn_release.isEnabled())
        self.wait_for(lambda: w.btn_release.isEnabled())
        self.assertTrue(w.estop_active)
        with patch.object(ui.QMessageBox, "question", return_value=ui.QMessageBox.No):
            w.btn_release.click()
        self.assertIsNone(w._estop_target)
        with patch.object(ui.QMessageBox, "question", return_value=ui.QMessageBox.Yes):
            w.btn_release.click()
        self.assertTrue(w.estop_active)
        self.wait_for(lambda: w.estop_active is False)
        w.btn_estop.click()
        self.wait_for(lambda: w.btn_release.isEnabled())
        self.wait_for(lambda: w.estop_active is None, 1800)
        self.assertFalse(w.btn_release.isEnabled())
        self.assertTrue(w.btn_estop.isEnabled())

    def test_failed_and_timed_out_requests(self):
        w = self.w
        self.start_stub("""
import sys, json, time
req=json.loads(input())
print(json.dumps(dict(id=req["id"], success=False, message="rejected", stamp=time.monotonic())))
sys.stdin.read()
""")
        w.btn_estop.click()
        self.wait_for(lambda: "rejected" in w.log_view.toPlainText())
        self.assertIsNone(w.estop_active)
        w.btn_estop.click()
        w._estop_timeout.start(40)
        self.wait_for(lambda: w.btn_estop.isEnabled())
        self.assertIsNone(w.estop_active)
        self.assertIn("未收到", w.log_view.toPlainText())


if __name__ == "__main__":
    unittest.main()
