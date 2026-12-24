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

    def test_localization_mode_persists_and_applies_at_start(self):
        w, c = self.w, self.c
        self.assertTrue(c.auto_pause.isChecked())
        self.assertIn("require_localization:=true", w.service_cmds["arbiter"])
        self.assertFalse(c.primary_recheck.isChecked())
        self.assertTrue(c.auto_locate.isChecked())
        c.auto_locate.setChecked(False)
        c.primary_recheck.setChecked(True)
        c.auto_pause.setChecked(False)
        with patch.object(w, "_running", side_effect=lambda key: key in ("arbiter", "nav2")):
            c.store()
        self.assertTrue(w.auto_pause)
        self.assertTrue(self.m.auto_pause)
        self.assertIn("全部停止", c.config_info.text())
        self.assertFalse(ui.preferences(w.console_dir)["localization_auto_pause"])
        self.assertTrue(ui.preferences(w.console_dir)["primary_recheck"])
        self.assertFalse(ui.preferences(w.console_dir)["primary_auto_locate"])
        self.assertIn("require_localization:=false", w.service_cmds["arbiter"])
        w._arbiter_free_stamp = time.monotonic()
        with patch.object(w, "_start_estop_client"), patch.object(w, "_launch_service") as launch:
            w.start_service("arbiter")
            self.assertIn("require_localization:=false", launch.call_args.args[1])
        self.assertFalse(w.auto_pause)
        w.estop_active = False
        w._arbiter_routed = True
        w._estop_stamp = time.monotonic()
        with patch.object(ui.QProcess, "start") as start:
            w.start_service("nav2")
        self.assertIn("localization_auto_pause:=false", start.call_args.args[1][-1])
        self.assertNotIn("primary_recheck", start.call_args.args[1][-1])
        self.assertNotIn("primary_auto_locate", start.call_args.args[1][-1])
        self.assertFalse(self.m.auto_pause)
        w._on_service_finished("nav2", w.processes["nav2"], 0)
        w.estop_active = None
        c.auto_pause.setChecked(True)
        c.store()
        self.assertTrue(w.auto_pause)
        self.assertTrue(ui.preferences(w.console_dir)["localization_auto_pause"])
        self.assertIn("require_localization:=true", w.service_cmds["arbiter"])

    def test_advisory_keeps_patrol_running_with_alert(self):
        self.m.auto_pause = False
        self.assertTrue(self.p.begin())
        self.m.proc = Mock()
        self.m.write.reset_mock()
        try:
            for guard in (dict(state="lost", ready=False, score=.95,
                               message="定位监测通信中断", stamp=time.monotonic()), {}):
                self.m.handle(dict(kind="guard", guard=guard))
                self.p.tick()
                self.assertIn("仅提醒", self.w.localization_banner.text())
                self.assertNotIn("暂停", self.w.localization_banner.text())
                self.assertEqual(self.p.mode, "moving")
                self.m.write.assert_not_called()
        finally:
            self.m.proc = None

    def test_localization_pause_keeps_station_until_manual_resume(self):
        self.assertTrue(self.p.begin())
        self.w._localization_state = "valid"
        self.m.proc = Mock()
        self.m.blocked.return_value = "严重错位"
        self.m.handle(dict(kind="guard", guard=dict(state="lost", ready=False, score=.14,
                           message="雷达与地图严重错位", stamp=time.monotonic())))
        self.assertIn("重新定位", self.w.localization_banner.text())
        self.assertEqual(self.p.mode, "pausing")
        self.done("canceled")
        self.assertEqual(self.p.mode, "paused")
        self.p.pause()
        self.assertEqual(self.p.mode, "paused")
        self.m.blocked.return_value = ""
        self.p.tick()
        self.assertEqual(self.p.mode, "paused")
        self.p.pause()
        self.assertEqual(self.p.mode, "moving")
        self.assertEqual(self.p.index, 0)
        self.m.proc = None

    def test_lost_during_arrival_verification_retries_same_station(self):
        self.assertTrue(self.p.begin())
        goal = self.m.canvas.goal
        self.m.handle(dict(kind="align_check"))
        self.m.blocked.return_value = "定位异常"
        self.done("localization_lost")
        self.assertEqual(self.p.mode, "paused")
        self.assertNotIn("resume", self.c.state()["allowed"])
        self.p.pause()
        self.assertEqual(self.p.mode, "paused")
        self.m.blocked.return_value = ""
        self.p.tick()
        self.assertEqual(self.m.write.call_count, 1)
        self.p.pause()
        self.assertEqual(self.m.canvas.goal, goal)
        self.assertEqual(self.p.mode, "moving")
        self.m.handle(dict(kind="align_check"))
        self.done("failed")
        self.assertFalse(self.p.active)

    def test_lost_requests_dock_cancel_and_waits_for_confirmation(self):
        self.c.enable_driver.setChecked(True)
        self.c.arrived(True, "")
        self.m.write.assert_called_once_with(cmd="dock", action="start")
        self.w._localization_changed("lost", "定位异常")
        self.m.write.assert_called_with(cmd="dock", action="cancel")
        self.assertTrue(self.c.docking)
        self.c.dock_event(dict(kind="dock_reply", action="cancel", success=True))
        self.assertFalse(self.c.docking)

    def test_waypoints_require_managed_nav2_and_accepted_localization(self):
        wp = self.w.quick_wp_combo.itemData(0)
        with patch.object(self.w, "_arbiter_ready", return_value=True), \
             patch.object(self.w, "_run_oneshot") as external:
            self.w._goto_wp(wp)
            external.assert_not_called()
        with patch.object(self.w, "_running", return_value=True):
            self.m.blocked.return_value = "定位异常"
            self.w._goto_wp(wp)
            self.m.write.assert_not_called()
            self.m.blocked.return_value = ""
            self.w._goto_wp(wp)
        self.m.write.assert_called_once_with(cmd="go", revision=self.m.revision,
                                             goal=(wp["x"], wp["y"], wp["yaw"]))

    def test_precision_profiles_with_and_without_zones(self):
        path = Path(ui.WS_ROOT)/"ros2_ws/src/ranger_nav2/config/nav2_params.yaml"
        for zones in (False, True):
            if zones:
                self.w.rules.add(dict(kind="block", a=[10, 10], b=[20, 20], limit=.1))
                self.w.rules.store()
            for fine in (True, False):
                self.c.fine.setChecked(fine)
                self.c.store()
                _, params = self.w.rules.prepare(self.room/"map.yaml", path)
                cfg = yaml.safe_load(Path(params or path).read_text())
                ctl = cfg["controller_server"]["ros__parameters"]
                local = cfg["local_costmap"]["local_costmap"]["ros__parameters"]
                tolerance = .01 if fine else .03
                for name in ("FollowPath", "general_goal_checker"):
                    self.assertEqual(ctl[name]["xy_goal_tolerance"], tolerance)
                self.assertEqual(ctl["FollowPath"]["vx_samples"], 61 if fine else 31)
                self.assertEqual(local["resolution"], tolerance)
                self.assertEqual(cfg["ranger_localization_guard"]["ros__parameters"]["distance_limit"], tolerance)
                self.assertEqual("static_layer" in local["plugins"], zones)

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
                used = next((Path(a.split(":=", 1)[1]) for a in args if a.startswith("params_file:=")), params)
                cfg = yaml.safe_load(used.read_text())
                controller = cfg["controller_server"]["ros__parameters"]
                checker = controller["general_goal_checker"]
                self.assertEqual(checker["plugin"], "nav2_controller::StoppedGoalChecker")
                self.assertLess(checker["yaw_goal_tolerance"], 0.05236)
                self.assertEqual(controller["progress_checker"]["plugin"], "nav2_controller::PoseProgressChecker")
                self.assertFalse(cfg["planner_server"]["ros__parameters"]["GridBased"]["use_final_approach_orientation"])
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
