"""Integration check with a synthetic map and a fake NavigateToPose server, no hardware."""
import os
from pathlib import Path
import sys
import tempfile
import time

os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="174", QT_QPA_PLATFORM="offscreen")
root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Bool
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from nav2_msgs.action import NavigateToPose
from PyQt5.QtCore import QProcess, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
from live_map import LiveMapPage


def main(folder):
    os.environ["ROS_LOG_DIR"] = str(folder)
    args = ["--ros-args"]
    for key in ("map", "tf", "tf_static", "plan", "navigate_to_pose", "dock/start", "dock/cancel", "dock/charging", "scan", "odom", "livox/imu"):
        args.extend(["-r", f"/{key}:=/test_map_{os.getpid()}/{key}"])
    rclpy.init(args=args)
    node = Node("map_test_server")
    tf = TransformBroadcaster(node)
    plan = node.create_publisher(NavPath, "/plan", 1)
    maps = node.create_publisher(OccupancyGrid, "/map", QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = .1
    grid.info.width, grid.info.height = 100, 70
    grid.info.origin.orientation.w = 1.
    grid.data = [0] * 7000
    maps.publish(grid)
    tf_msg = TransformStamped()
    tf_msg.header.frame_id = "map"
    tf_msg.child_frame_id = "base_link"
    tf_msg.transform.rotation.w = 1.
    tf_msg.transform.translation.x = 1.
    tf_msg.transform.translation.y = 2.
    goals = []
    def trigger(request, response):
        response.success = True
        return response
    node.create_service(Trigger, "/dock/start", trigger)
    pub = node.create_publisher(Bool, "/dock/charging", 1)

    def finish(handle):
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    server = ActionServer(node, NavigateToPose, "navigate_to_pose", finish,
                          handle_accepted_callback=goals.append,
                          cancel_callback=lambda req: CancelResponse.ACCEPT)
    app = QApplication([])
    page = LiveMapPage(lambda: "")
    (folder / "map.pgm").write_bytes(b"P5\n100 70\n255\n" + bytes([254])*7000)
    path = folder / "map.yaml"
    path.write_text("image: map.pgm\nresolution: 0.1\norigin: [0,0,0]\n")
    page.load_room(path)
    page.resize(950, 460)
    page.show()
    proc = QProcess(page)
    page.proc = proc
    proc.setProcessChannelMode(QProcess.ForwardedErrorChannel)
    proc.readyReadStandardOutput.connect(lambda: page.read(proc))
    proc.start(sys.executable, ["-u", str(root / "nav_map_client.py"), *args])

    def wait_until(condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            tf_msg.header.stamp = node.get_clock().now().to_msg()
            tf.sendTransform(tf_msg)
            app.processEvents()
            rclpy.spin_once(node, timeout_sec=.015)
            if condition():
                return
        raise AssertionError((page.status.text(), page.task.text(), page.stats.text(), proc.state()))

    def select_goal(n):
        QTest.mouseClick(page.canvas, Qt.LeftButton, pos=page.canvas.screen(6., 4.).toPoint())
        assert page.go.isEnabled() and len(goals) == n-1
        page.go.click()
        wait_until(lambda: len(goals) == n and page.task.text() == "导航中")
        pose = goals[-1].request.pose
        assert pose.header.frame_id == "map"
        assert abs(pose.pose.position.x - 6.) < .03
        assert abs(pose.pose.position.y - 4.) < .03

    try:
        wait_until(lambda: not page.blocked())
        assert page.canvas.pose[:2] == [1., 2.]
        select_goal(1)
        msg = NavPath()
        msg.header.frame_id = "map"
        msg.poses = [PoseStamped(), goals[0].request.pose]
        plan.publish(msg)
        fb = NavigateToPose.Feedback()
        fb.distance_remaining = 5.5
        fb.estimated_time_remaining.sec = 18
        goals[0].publish_feedback(fb)
        wait_until(lambda: "5.50 m" in page.stats.text() and len(page.canvas.plan) == 2)
        assert "18 秒" in page.stats.text()
        page.cancel.click()
        wait_until(lambda: goals[0].is_cancel_requested)
        assert page.canvas.busy
        goals[0].execute()
        wait_until(lambda: page.task.text() == "导航已取消")
        select_goal(2)
        goals[1].execute()
        wait_until(lambda: page.task.text() == "已到达目标")
        replies = []
        page.dock_event.connect(replies.append)
        page.write(cmd="dock", action="start")
        wait_until(lambda: replies)
        assert replies[0]["kind"] == "dock_reply" and replies[0]["success"]
        pub.publish(Bool(data=True))
        wait_until(lambda: len(replies) == 2)
        assert replies[1]["kind"] == "charging" and replies[1]["active"]
        print("PASS: simulated trigger and separate charging feedback")
        print("PASS: occupancy grid, TF, plan, goal, feedback, cancellation, success")
    finally:
        page.stop_client()
        proc.waitForFinished(1500)
        page.close()
        server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        main(Path(tmp))
