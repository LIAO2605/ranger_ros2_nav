import os
import shlex
import shutil
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch, Mock
import yaml
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QPushButton
import nav_launcher_ui as ui
from live_map import Grid


class Operations(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = ui.QApplication.instance() or ui.QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.room = Path(tmp.name)/"room"
        self.room.mkdir()
        (self.room/"robot_positions.txt").write_text("1 1 0 0 0 0 A\n2 2 0 0 0 0 B\n")
        (self.room/"map.pgm").write_bytes(b"P5\n50 50\n255\n"+bytes([254])*2500)
        (self.room/"map.yaml").write_text("image: map.pgm\nresolution: 0.1\norigin: [0,0,0]\n")
        maps = patch.object(ui, "MAPS_DIR", tmp.name)
        maps.start()
        self.addCleanup(maps.stop)
        with patch.object(ui.NavLauncherWindow, "_start_status_timer"), patch.object(ui.NavLauncherWindow, "_start_estop_client"):
            self.w = ui.NavLauncherWindow()
        self.w.timer = QTimer(self.w)
        self.addCleanup(self.w.close)
        self.p, self.m, self.c = self.w.patrol, self.w.live_map, self.w.center
        self.m.blocked = Mock(return_value="")
        self.m.write = Mock(return_value=True)
        self.p.name.setText("测试")
        self.p.wait.setValue(0)
        self.p.add()
        self.p.points.setCurrentIndex(1)
        self.p.add()

    def done(self, result="success"):
        self.m.handle(dict(kind="done", result=result, message=result))
        self.p.tick()

    def open_new(self):
        self.w.tabs.setCurrentWidget(self.p)
        self.w.show()
        QTest.qWait(10)
        self.click_button(self.p, "新建")
        self.assertTrue(self.p.new_dialog.isVisible())
        self.assertFalse(self.p.new_dialog.isModal())
        self.assertTrue(self.w.btn_estop.isEnabled())
        self.assertFalse(self.p.start_btn.isEnabled())

    def click_button(self, parent, title):
        btn = next(b for b in parent.findChildren(QPushButton) if b.text() == title)
        self.assertTrue(btn.isEnabled())
        QTest.mouseClick(btn, Qt.LeftButton)

    def test_new_patrol_empty_editor_add_save_and_reload(self):
        p = self.p
        p.load_room(self.room)
        self.open_new()
        self.assertEqual(p.new_name.text(), "巡航任务 1")
        p.new_name.setText("  门口巡航  ")
        self.click_button(p.new_dialog, "创建草稿")
        self.assertFalse(p.new_dialog.isVisible())
        self.assertTrue(p.editor.isEnabled())
        self.assertEqual(p.name.text(), "门口巡航")
        self.assertIn("未保存", p.saved.placeholderText())
        self.assertFalse(p.delete_btn.isEnabled())
        self.click_button(p, "保存任务")
        self.assertIn("添加", p.notice.text())
        self.assertFalse(p.path.exists())
        self.assertEqual(self.c.state()["plans"], [])
        self.click_button(p, "添加")
        self.assertIn("第 1 站", p.notice.text())
        self.click_button(p, "保存任务")
        self.assertEqual(self.c.state()["plans"], ["门口巡航"])
        p.load_room(self.room)
        self.assertEqual(p.saved.currentText(), "门口巡航")
        self.assertTrue(p.delete_btn.isEnabled())
        self.assertEqual(len(p.steps), 1)
        self.assertEqual(p.steps[0][4], 5)
        self.m.write.assert_not_called()

    def test_new_patrol_cancel_and_invalid_name_keep_changes(self):
        p = self.p
        p.name.setText("巡航任务 1")
        p.store()
        p.add()
        p.repeat.setValue(4)
        self.open_new()
        self.assertEqual(p.new_name.text(), "巡航任务 2")
        self.assertIn("未保存", p.new_hint.text())
        for invalid in ("   ", " 巡航任务 1 ", "长" * 41):
            p.new_name.setText(invalid)
            self.assertFalse(p.create_btn.isEnabled())
        self.click_button(p.new_dialog, "取消")
        self.assertTrue(p.editor.isEnabled())
        self.assertEqual(p.saved.currentText(), "巡航任务 1")
        self.assertEqual(p.repeat.value(), 4)
        self.assertEqual(len(p.steps), 3)
        self.assertEqual(len(p.plans["巡航任务 1"]["steps"]), 2)

    def test_new_patrol_closes_on_room_change_or_remote_start(self):
        p = self.p
        p.store()
        self.open_new()
        p.load_room(self.room)
        self.assertFalse(p.new_dialog.isVisible())
        self.open_new()
        self.assertTrue(p.begin(plan=p.plans["测试"], name="测试"))
        self.assertFalse(p.new_dialog.isVisible())
        self.assertFalse(p.editor.isEnabled())
        self.assertEqual(p.name.text(), "测试")

    def test_loops_save_and_order(self):
        p = self.p
        p.move(-1)
        p.repeat.setValue(2)
        p.store()
        p.load_room(self.room)
        self.assertTrue(p.begin())
        for x in [2, 1, 2, 1]:
            self.assertEqual(self.m.canvas.goal[0], x)
            self.done()
        self.assertFalse(p.active)
        self.assertTrue(self.c.history[-1]["success"])
        self.assertEqual(self.m.write.call_count, 4)

    def test_pause_wait_cancel_and_fail(self):
        p = self.p
        p.steps[0][4] = 10
        p.begin()
        p.pause()
        self.assertTrue(self.m.canvas.busy)
        self.done("canceled")
        self.assertEqual(p.mode, "paused")
        p.pause()
        self.done()
        self.assertEqual(p.mode, "waiting")
        p.pause()
        self.assertEqual(p.mode, "paused_wait")
        p.pause()
        p.deadline = 0
        p.tick()
        self.done("failed")
        self.assertFalse(p.active)
        self.assertFalse(self.c.history[-1]["success"])
        p.begin()
        p.stop()
        self.done()
        self.assertFalse(p.active)

    def test_invalid_or_interrupted(self):
        self.p.steps[1][1] += 1
        self.assertFalse(self.p.begin())
        self.p.steps[1][1] -= 1
        self.p.begin()
        self.m.blocked.return_value = "急停"
        self.p.tick()
        self.assertEqual(self.p.mode, "stopping")
        self.done("canceled")
        self.assertFalse(self.p.active)
        self.assertFalse(self.m.reserved)

    def test_web_gates(self):
        c = self.c
        srv = Mock()
        c.remote.server = srv
        self.p.store()
        state = c.state()
        c.command(srv, dict(action="patrol", version="old", index=0), time.monotonic())
        self.assertFalse(self.p.active)
        c.command(srv, dict(action="patrol", version=state["version"], index=0), time.monotonic())
        self.assertTrue(self.p.active)
        self.assertNotIn("go", c.state()["allowed"])
        c.command(srv, dict(action="cancel", version=state["version"]), time.monotonic())
        self.done("canceled")
        self.assertFalse(self.p.active)
        c.remote.server = None

    def test_return_and_confirm(self):
        c = self.c
        c.dock.setCurrentIndex(2)
        c.save_dock()
        c.auto.setChecked(True)
        self.p.begin()
        c.battery(12)
        self.assertFalse(c.pending_return)
        c.battery(12)
        self.assertTrue(c.pending_return)
        self.done("canceled")
        c.tick()
        self.assertTrue(self.p.recharge)
        self.done()
        self.assertIn("人工", c.dock_status.text())
        c.enable_driver.setChecked(True)
        c.request_return()
        c.tick()
        self.done()
        self.assertTrue(c.docking)
        c.dock_event(dict(kind="dock_reply", action="start", success=True))
        self.assertFalse(c.charging)
        c.dock_event(dict(kind="charging", active=True))
        self.assertTrue(c.charging)

    def test_chinese_room_nav2_launch_paths(self):
        # Test the argument passed to launch, not just the local Qt preview.
        lab = self.room.with_name("实验室1")
        shutil.copytree(self.room, lab)
        self.assertTrue(self.w._refresh_map_list("实验室1"))
        root = self.room.parent / "workspace"
        params = root / "ros2_ws/install/ranger_nav2/share/ranger_nav2/config/nav2_params.yaml"
        params.parent.mkdir(parents=True)
        shutil.copyfile(Path(ui.WS_ROOT)/"ros2_ws/src/ranger_nav2/config/nav2_params.yaml", params)
        for zones in (False, True):
            with self.subTest(zones=zones):
                if zones:
                    self.w.rules.add(dict(kind="block", a=[15, 15], b=[25, 25], limit=.12))
                    self.w.rules.store()
                self.w.estop_active = False
                self.w._arbiter_routed = True
                self.w._estop_stamp = time.monotonic()
                with patch.object(ui, "WS_ROOT", str(root)), patch.object(ui.QProcess, "start") as start:
                    self.w.start_service("nav2")
                args = shlex.split(start.call_args.args[1][-1])
                yaml_path = Path(next(a[5:] for a in args if a.startswith("map:=")))
                self.assertTrue(str(yaml_path).isascii())
                self.assertTrue(yaml_path.is_file())
                if zones:
                    self.assertTrue(any(a.startswith("params_file:=") for a in args))
                    self.assertFalse(Grid.preview(yaml_path).free(2, 3))
                else:
                    self.assertEqual(yaml_path, self.room.parent/"current"/"map.yaml")
                    self.assertTrue(yaml_path.samefile(lab/"map.yaml"))
                self.w._on_service_finished("nav2", self.w.processes["nav2"], 0)

    def test_map_overlay(self):
        r = self.w.rules
        for kind, a, b in [("wall",[8, 3],[8, 46]), ("block",[15, 15],[25, 25]),
                           ("speed",[32, 32],[43, 43])]:
            r.add(dict(kind=kind, a=a, b=b, limit=.12))
        r.store()
        src = self.room/"map.yaml"
        path, params = r.prepare(src, Path(ui.WS_ROOT)/"ros2_ws/src/ranger_nav2/config/nav2_params.yaml")
        base, output = Grid.preview(src), Grid.preview(path)
        self.assertTrue(base.free(.85, 2.55))
        self.assertFalse(output.free(.85, 2.55))
        self.assertFalse(output.free(2, 3))
        self.assertTrue(output.free(3.6, 1.2))
        self.assertIn("static_layer", yaml.safe_load(Path(params).read_text())["local_costmap"]
                      ["local_costmap"]["ros__parameters"]["plugins"])
