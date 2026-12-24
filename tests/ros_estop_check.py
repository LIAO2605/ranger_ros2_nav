"""Run explicitly with ROS 2 Humble sourced. No base or real command topics."""
import json
import os
from pathlib import Path
import sys
import tempfile
import time
from unittest.mock import patch

os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="173", QT_QPA_PLATFORM="offscreen")
root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root), str(root / "ros2_ws/src/ranger_nav2/scripts")]

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from cmd_vel_arbiter import CmdVelArbiter
import nav_launcher_ui as ui


def main(tmp):
    os.environ["ROS_LOG_DIR"] = tmp
    ui.MAPS_DIR = tmp
    prefix = "/console_test_" + str(os.getpid())
    args = ["--ros-args"]
    for name in ("cmd_vel_arbiter/set_estop", "cmd_vel_arbiter/active_source",
                 "cmd_vel/teleop", "cmd_vel/nav", "cmd_vel/safety", "tf", "tf_static", "cmd_vel",
                 "ranger/localization_guard", "cmd_vel_arbiter/guard_timeout"):
        args.extend(["-r", f"/{name}:={prefix}/{name}"])
    zones = Path(tmp) / "zones.json"
    advisory = "--advisory" in sys.argv
    rclpy.init(args=args + ["-p", f"zones_file:={zones}", "-r", f"/cmd_vel_nav:={prefix}/cmd_vel",
                            "-p", f"output_topic:={prefix}/arbitrated", "-p", f"require_localization:={str(not advisory).lower()}"])
    arbiter = CmdVelArbiter()
    app = ui.QApplication([])
    with patch.object(ui.NavLauncherWindow, "_start_status_timer"), \
         patch.object(ui.NavLauncherWindow, "_start_estop_client"):
        w = ui.NavLauncherWindow()
    w.timer = ui.QTimer(w)
    w._estop_proc.start(sys.executable, ["-u", str(root / "estop_client.py"), *args,
                                         "-r", f"/cmd_vel/arbitrated:={prefix}/arbitrated"])
    output = []
    arbiter.create_subscription(Twist, prefix + "/arbitrated", lambda msg: output.append(msg.linear.x), 1)
    nav = arbiter.create_publisher(Twist, prefix + "/cmd_vel", 1)
    teleop = arbiter.create_publisher(Twist, prefix + "/cmd_vel/teleop", 1)
    guard = arbiter.create_publisher(String, prefix + "/ranger/localization_guard", 1)
    report = dict(ready=False, state="checking", epoch=1)

    def heartbeat():
        guard.publish(String(data=json.dumps(dict(report, stamp=time.monotonic()))))

    heart = arbiter.create_timer(.1, heartbeat)

    def wait_until(condition, timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            app.processEvents()
            rclpy.spin_once(arbiter, timeout_sec=0.01)
            if condition():
                return
        raise AssertionError(w.lbl_estop.text() + "\n" + w.log_view.toPlainText())

    def drive(pub, speed, expected):
        msg = Twist()
        msg.linear.x = speed
        output.clear()

        def received():
            pub.publish(msg)
            return len(output) >= 5 and output[-3:] == [expected]*3

        wait_until(received)

    try:
        wait_until(w._arbiter_ready)
        if advisory:
            report.update(ready=False, state="lost")
            drive(nav, 0.12, 0.12)
            heart.cancel()
            lost_at = time.monotonic()
            wait_until(lambda: time.monotonic() - lost_at > .8)
            drive(nav, 0.12, 0.12)
            print("PASS: advisory mode allows navigation after lost and missing guard heartbeat")
        else:
            drive(nav, 0.12, 0.)
            report.update(ready=True, state="valid")
            drive(nav, 0.12, 0.12)
            report.update(ready=False, state="lost")
            wait_until(lambda: not arbiter.guard_until)
            drive(nav, 0.12, 0.)
            report.update(ready=True, state="valid")
            drive(nav, 0.12, 0.)
            arbiter._on_guard(String(data=json.dumps(dict(report, epoch=0, stamp=time.monotonic()))))
            assert not arbiter.guard_until
            report.update(ready=True, state="valid", epoch=2)
            drive(nav, 0.12, 0.12)
            heart.cancel()
            wait_until(lambda: arbiter.expired_epoch == 2)
            heart.reset()
            drive(nav, 0.12, 0.)
            report.update(epoch=3)
            drive(nav, 0.12, 0.12)
            report.update(ready=False, state="rechecking")
            wait_until(lambda: arbiter.recheck_until)
            drive(nav, 0.12, 0.)
            heart.cancel()
            wait_until(lambda: arbiter.expired_epoch == 3)
            report.update(ready=True, state="valid")
            heart.reset()
            drive(nav, 0.12, 0.)
            report.update(epoch=4)
            drive(nav, 0.12, 0.12)
            print("PASS: navigation inhibited on mismatch and stale guard, new localization required")
        drive(teleop, 0.13, 0.13)
        w.btn_estop.click()
        wait_until(lambda: w.btn_release.isEnabled())
        assert arbiter.estop_latched
        drive(nav, 0.12, 0.0)
        drive(teleop, 0.13, 0.0)
        # Drain in-flight inputs but stay within the 250 ms command lifetime.
        deadline = time.monotonic() + 0.05
        wait_until(lambda: time.monotonic() > deadline)
        assert arbiter.latest
        output.clear()
        w.request_estop(False)
        wait_until(lambda: w._estop_target is None and w.estop_active is False)
        assert not arbiter.estop_latched
        assert not arbiter.latest
        assert output and not any(output)
        drive(nav, 0.12, 0.12)
        assert "未确认" not in w.log_view.toPlainText()
        zones.write_text(json.dumps(dict(geometry=[100, 100, .1, 0., 0., 0.],
                rules=[dict(kind="speed", a=[10,40], b=[50,90], limit=.08)])))
        arbiter.read_zones()
        drive(teleop, .22, .08)  # stale pose uses slowest area
        from geometry_msgs.msg import TransformStamped
        tf = TransformStamped()
        tf.header.frame_id = "map"
        tf.child_frame_id = "base_link"
        tf.transform.rotation.w = 1.
        for x, cap in [(8., .23), (2., .08)]:
            tf.header.stamp = arbiter.get_clock().now().to_msg()
            tf.transform.translation.x = x
            tf.transform.translation.y = 2.
            arbiter.buffer.set_transform(tf, "test")
            drive(teleop, .23, cap)
        print("PASS: stale pose, outside and inside speed zone")
        print(w.log_view.toPlainText())
    finally:
        w.close()
        arbiter.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        main(tmp)
