"""Offscreen console chrome and desktop installation without ROS or real maps."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
import nav_launcher_ui as ui


class DesktopTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = ui.QApplication.instance() or ui.QApplication([])

    def test_header(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(ui, "MAPS_DIR", tmp), \
                patch.object(ui.NavLauncherWindow, "_start_status_timer"), \
                patch.object(ui.NavLauncherWindow, "_start_estop_client"), \
                patch.object(ui.QProcess, "start", side_effect=AssertionError):
            win = ui.NavLauncherWindow()
            win.timer = ui.QTimer(win)
            try:
                win.show()
                self.app.processEvents()
                self.assertFalse(win.windowIcon().pixmap(32).isNull())
                bar = win.header
                self.assertTrue(bar.sky.timer.isActive())
                center = bar.sky.geometry().center()
                self.assertIs(win.childAt(bar.mapTo(win, center)), bar)
                self.assertLess(bar.bar.geometry().right(), bar.sky.geometry().left())
                menus = {a.text(): a.menu() for a in bar.bar.actions()}
                self.assertEqual(list(menus), ["文件", "编辑", "视图", "作业", "设备", "帮助"])
                win.map_buttons["新建房间 / 地图"].setEnabled(False)
                menus["文件"].aboutToShow.emit()
                self.assertFalse(menus["文件"].actions()[0].isEnabled())
                menus["编辑"].actions()[0].trigger()
                self.assertTrue(win.tabs.currentWidget().isAncestorOf(win.wp_list))
                menus["作业"].actions()[0].trigger()
                self.assertEqual(win.tabs.currentIndex(), 0)
                menus["帮助"].actions()[0].trigger()
                self.assertTrue(bar.guide.isVisible())
                bar.guide.close()
                if bar.custom_frame:
                    QTest.mouseClick(bar.max_button, Qt.LeftButton)
                    self.assertTrue(win.isMaximized())
                    QTest.mouseDClick(bar, Qt.LeftButton, pos=bar.sky.geometry().center())
                    self.assertFalse(win.isMaximized())
                win.hide()
                self.assertFalse(bar.sky.timer.isActive())
            finally:
                win.close()

    def test_install_twice(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            repo = home / "导航 项目"
            repo.mkdir()
            src = Path(ui.WS_ROOT)
            for name in ("install_on_new_pc.sh", "console_header.py", "nav_launcher_ui.py", "assets"):
                (repo / name).symlink_to(src / name)
            config = home / ".config"
            config.mkdir()
            (config / "user-dirs.dirs").write_text('XDG_DESKTOP_DIR="$HOME/桌面"\n')
            desktop = home / "桌面"
            desktop.mkdir()
            env = dict(HOME=tmp, PATH="/usr/bin:/bin", LANG="C.UTF-8")
            for _ in range(2):
                subprocess.run(["bash", repo/"install_on_new_pc.sh", "--desktop-only"],
                               env=env, check=True, capture_output=True)
            launcher, = desktop.glob("*.desktop")
            self.assertTrue(os.access(launcher, os.X_OK))
            self.assertEqual(launcher.read_bytes(),
                             (home/".local/share/applications"/launcher.name).read_bytes())
            text = launcher.read_text()
            self.assertIn(f'Exec=/usr/bin/python3 "{repo}/nav_launcher_ui.py"', text)
            self.assertIn(f'Icon={repo}/assets/ranger-nav.png', text)
            if shutil.which("desktop-file-validate"):
                subprocess.run(["desktop-file-validate", launcher], check=True)
