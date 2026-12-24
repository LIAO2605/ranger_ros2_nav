"""Humble smoke test with an isolated Nav2 stack, synthetic sensors and no chassis."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace

from ros_shadow_check import fixture, tf
os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="168", QT_QPA_PLATFORM="offscreen")
# ROS-launched scripts using /usr/bin/env python3 must match this test's rclpy ABI.
os.environ["PATH"] = str(Path(sys.executable).parent) + os.pathsep + os.environ["PATH"]
import numpy as np
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformBroadcaster
from PyQt5.QtWidgets import QApplication, QMessageBox
from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
from live_map import LiveMapPage
from shadow_panel import ShadowPanel


def run(folder):
    automatic = "--automatic" in sys.argv
    os.environ["ROS_LOG_DIR"] = str(folder/"logs")
    app = QApplication([])
    rclpy.init()
    node = rclpy.create_node("indoor_primary_test")
    assert not node.get_publishers_info_by_topic("/tf")
    points = fixture(folder).astype(float)
    grid = np.full((240, 240), 254, dtype=np.uint8)
    x, y = (np.floor((points[points[:, 2]<2.2, :2]+6)/.05)).astype(int).T
    grid[y, x] = 0
    (folder/"map.pgm").write_bytes(b"P5\n240 240\n255\n" + grid[::-1].tobytes())
    path = folder/"map.yaml"
    path.write_text("image: map.pgm\nresolution: 0.05\norigin: [-6.,-6.,0.]\n"
                    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n")
    cloud = node.create_publisher(PointCloud2, "/livox/lidar", 5)
    odom = node.create_publisher(Odometry, "/odom", 5)
    wheel = Odometry()
    wheel.header.frame_id, wheel.child_frame_id = "odom", "base_link"
    wheel.pose.pose.orientation.w = 1.
    broadcast = TransformBroadcaster(node)
    planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    msg = PointCloud2()
    msg.header.frame_id = "livox_frame"
    msg.height, msg.width, msg.point_step = 1, len(points), 12
    msg.row_step = msg.width*12
    msg.fields = [PointField(name=k, offset=4*i, datatype=7, count=1) for i,k in enumerate("xyz")]
    page = LiveMapPage(lambda: "")
    off = SimpleNamespace(isChecked=lambda: False)
    host = SimpleNamespace(live_map=page, current_map_dir=lambda: folder, current_map_name=lambda: "test",
                           patrol=SimpleNamespace(active=False, daily=off), _room_jobs={},
                           center=SimpleNamespace(pending_return=False, docking=False, charging=False, auto=off),
                           trajectories=SimpleNamespace(playing=False, recording=False))
    panel = ShadowPanel(host)
    panel.live_scan.connect(page.set_scan)
    page.resize(960, 470)
    page.show()
    panel.resize(940, 450)
    panel.show()
    panel.log.connect(lambda text: print("panel", text, flush=True))
    page.log.connect(lambda text: print("map", text, flush=True))
    page.load_room(path)
    page.set_cloud_mode(True)
    panel.load_room(folder)
    session = "gtest"+str(os.getpid())
    page.session = session
    stack = subprocess.Popen(["ros2","launch","ranger_nav2","nav2_bringup.launch.py",
                             "primary_auto_locate:="+str(automatic).lower(),
                             "primary_session:="+session,"primary_recheck:=true","use_rviz:=false","map:="+str(path),
                             "cloud_topic:=/livox/lidar"], start_new_session=True)
    # Velocity output is remapped into an isolated test sink. There is no driver.
    from ament_index_python.packages import get_package_prefix
    arbiter_path = Path(get_package_prefix("ranger_nav2"))/"lib/ranger_nav2/cmd_vel_arbiter.py"
    assert not node.get_subscriptions_info_by_topic("/cmd_vel/arbitrated")
    sink = "/test_primary_"+str(os.getpid())+"/output"
    velocities = []
    commands = []
    node.create_subscription(Twist, sink, lambda m: commands.append(
        (m.linear.x, m.angular.z)), 5)
    node.create_subscription(Twist, sink, lambda m: velocities.append(
        (time.monotonic(), abs(m.linear.x)+abs(m.linear.y)+abs(m.angular.z))), 5)
    arbiter = subprocess.Popen([sys.executable, str(arbiter_path), "--ros-args",
                               "-p","output_topic:="+sink, "-p","primary_session:="+session,
                               "-r", "/cmd_vel_nav:=/cmd_vel"])
    previous = None
    track = True
    yaw = 0.
    last = 0.
    def wait_for(condition, timeout=12, rotating=False):
        nonlocal previous, yaw, last
        start = time.monotonic()
        while time.monotonic()-start < timeout:
            assert stack.poll() is None
            now = time.monotonic()
            if now-last > .05:
                last = now
                if rotating:
                    yaw = min(math.tau, (now-start)*.95)
                stamp = node.get_clock().now().to_msg()
                wheel.header.stamp = msg.header.stamp = stamp
                wheel.twist.twist.angular.z = .95 if rotating else 0.
                transform = tf("odom","base_link",stamp,0.,angle=yaw)
                wheel.pose.pose.orientation = transform.transform.rotation
                broadcast.sendTransform(transform)
                odom.publish(wheel)
                if track:
                    c,s = math.cos(yaw),math.sin(yaw)
                    xyz = (points+[.25,0,0]) @ np.array([[c,-s,0],[s,c,0],[0,0,1]]) - [.25,0,0]
                    msg.data = xyz.astype("<f4").tobytes()
                    cloud.publish(msg)
            rclpy.spin_once(node,timeout_sec=.005)
            QTest.qWait(5)
            current = (page.guard.get("state"), panel.state.text(), panel.note.text(), page.ready)
            if previous != current:
                print("TEST", current, flush=True)
                previous = current
            if condition():
                return
        raise AssertionError((current, page.guard, page.map_error, page.canvas.pose))
    try:
        page.start_client()
        panel.set_primary(session)
        wait_for(lambda: panel.correct.isEnabled(), 25)
        assert page.canvas.cloud is not None and page.canvas.scan is not None
        assert not page.go.isEnabled()
        assert "amcl" not in node.get_node_names()
        assert page.guard["primary_recheck"] is True
        assert not page.guard.get("ready")
        assert bool(page.guard.get("auto_locate")) == automatic
        if not automatic:
            panel.correct.click()
            panel.confirmation.button(QMessageBox.Yes).click()
        wait_for(lambda: not page.blocked() and page.guard.get("primary_active") and planner.server_is_ready())
        assert abs(page.canvas.pose[0]+.25) < .08
        assert panel.confirmation is None and not page.canvas.busy and not any(v for _,v in velocities)
        if automatic:
            print("PASS: localized from stationary 3D cloud without clicks or motion", flush=True)
        print("PASS: confirmed 3D transform without AMCL", flush=True)
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = "map"
        goal.goal.pose.position.x = 1.5
        goal.goal.pose.orientation.w = 1.
        sent = planner.send_goal_async(goal)
        wait_for(sent.done)
        assert sent.result().accepted
        result = sent.result().get_result_async()
        wait_for(result.done)
        assert len(result.result().result.path.poses) > 10
        print("PASS: Nav2 computed path on the 3D-derived transform",flush=True)
        epoch = page.guard["epoch"]
        wait_for(lambda: yaw >= math.tau, rotating=True)
        wait_for(lambda: page.canvas.pose and abs(page.canvas.pose[2]) < .06)
        assert page.guard.get("ready") and epoch == page.guard["epoch"]
        print("PASS: tracked a full rotation", flush=True)
        for reverse in (False, True):
            commands.clear()
            page.canvas.goal = (-1.10, 0., 0.)
            page.on_selection()
            if reverse:
                page.reverse.click()
                page.reverse_dialog.button(QMessageBox.Yes).click()
                wait_for(lambda: any(x < -.01 for x, w in commands))
                assert all(-.121 <= x <= 0 for x, w in commands)
            else:
                page.go.click()
                wait_for(lambda: any(abs(w) > .02 for x, w in commands))
                assert all(x == 0 for x, w in commands)
            page.cancel_goal()
            wait_for(lambda: not page.canvas.busy and commands[-1] == (0., 0.))
        print("PASS: rear goal pivots by default, explicit reverse backs up at low speed", flush=True)
        commands.clear()
        canvas = page.canvas
        start = canvas.screen(1.5, 0.).toPoint()
        end = canvas.screen(2.4, 0.).toPoint()
        QTest.mousePress(canvas, Qt.LeftButton, pos=start)
        QTest.mouseRelease(canvas, Qt.LeftButton, pos=end)
        assert math.dist(canvas.goal[:2], (1.5, 0.)) < .03
        assert abs(canvas.goal[2]) < .04 and page.go.isEnabled()
        assert not canvas.busy
        page.go.click()
        wait_for(lambda: page.canvas.busy and any(x > .01 for x, w in commands))
        assert all(x >= 0 for x, w in commands)
        print("PASS: 3D ground drag sent an ordinary forward goal only after Start", flush=True)
        track = False
        wait_for(lambda: page.guard.get("state") == "rechecking", 2)
        assert not page.guard["ready"] and page.canvas.busy
        wait_for(lambda: velocities[-1][1] == 0, .3)
        commands.clear()
        track = True
        wait_for(lambda: page.guard.get("ready") and any(x > .01 for x, w in commands), 3)
        assert page.canvas.busy and page.guard["epoch"] == epoch
        print("PASS: short interruption stopped velocity then resumed the existing goal after verification", flush=True)
        track = False
        lost_at = time.monotonic()
        wait_for(lambda: page.guard.get("state") == "lost", 3)
        assert not page.guard["ready"]
        assert "复核超时" in page.guard["message"] or "反馈不足" in page.guard["message"], page.guard
        wait_for(lambda: velocities[-1][1] == 0 and not page.canvas.busy, 5)
        print("PASS: stopped test output and canceled the simulated goal on loss", flush=True)
        track = True
        wait_for(lambda: panel.correct.isEnabled())
        assert not page.guard["ready"] and page.blocked()
        if not automatic:
            panel.correct.click()
            panel.confirmation.button(QMessageBox.Yes).click()
        wait_for(lambda: not page.blocked())
        assert page.guard["epoch"] > epoch
        assert not page.canvas.busy and not any(v for t,v in velocities if t > lost_at + 1.1)
        print("PASS: automatic re-localization restored only pose, not the canceled goal" if automatic
              else "PASS: dropout latched, another confirmation required", flush=True)
    finally:
        panel.stop()
        page.stop_client()
        QTest.qWait(650)
        arbiter.terminate()
        arbiter.wait(timeout=4)
        if stack.poll() is None:
            stack.send_signal(signal.SIGINT)
            try:
                stack.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(stack.pid, signal.SIGTERM)
                stack.wait(timeout=5)
        panel.close()
        page.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as folder:
        run(Path(folder))
