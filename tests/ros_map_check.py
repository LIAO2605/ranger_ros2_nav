"""Integration check with a synthetic map and a fake NavigateToPose server, no hardware."""
import math
import json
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
from std_msgs.msg import Bool, String
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import PoseStamped, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from PyQt5.QtCore import QProcess, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
from live_map import LiveMapPage


def main(folder):
    os.environ["ROS_LOG_DIR"] = str(folder)
    args = ["--ros-args"]
    for key in ("initialpose", "amcl_pose", "map", "tf", "tf_static", "plan", "navigate_to_pose", "navigate_through_poses",
                "recorded_path", "dock/start", "dock/cancel", "dock/charging", "scan", "odom", "livox/imu", "ranger/localization_guard"):
        args.extend(["-r", f"/{key}:=/test_map_{os.getpid()}/{key}"])
    rclpy.init(args=args)
    node = Node("amcl")  # simulated AMCL endpoint, all pose topics remapped to this test
    initial = []
    node.create_subscription(PoseWithCovarianceStamped, "/initialpose", initial.append, 1)
    amcl_pub = node.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", 5)
    odom_pub = node.create_publisher(Odometry, "/odom", 1)
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = "odom", "base_link"
    epoch = 1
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
    guard = node.create_publisher(String, "/ranger/localization_guard", 1)
    limit = .03

    def finish(handle):
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    server = ActionServer(node, NavigateToPose, "navigate_to_pose", finish,
                          handle_accepted_callback=goals.append,
                          cancel_callback=lambda req: CancelResponse.ACCEPT)
    routes, previews = [], []

    def finish_route(handle):
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        return NavigateThroughPoses.Result()

    through = ActionServer(node, NavigateThroughPoses, "navigate_through_poses", finish_route,
                           handle_accepted_callback=routes.append,
                           cancel_callback=lambda req: CancelResponse.ACCEPT)
    node.create_subscription(NavPath, "/recorded_path", previews.append, 1)
    app = QApplication([])
    page = LiveMapPage(lambda: "")
    advisory = "--advisory" in sys.argv
    page.auto_pause = not advisory
    if advisory:
        args += ["-p", "localization_auto_pause:=false", "-p", "distance_limit:=0.01"]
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

    def wait_until(condition, timeout=5, publish_tf=True):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not advisory:
                guard.publish(String(data=json.dumps(dict(state="valid", message="定位匹配", ready=True, score=.9,
                                                         distance_limit=limit, epoch=epoch, stamp=time.monotonic()))))
            tf_msg.header.stamp = node.get_clock().now().to_msg()
            odom.header.stamp = tf_msg.header.stamp
            odom_pub.publish(odom)
            if publish_tf:
                tf.sendTransform(tf_msg)
            app.processEvents()
            rclpy.spin_once(node, timeout_sec=.015)
            if condition():
                return
        raise AssertionError((page.status.text(), page.task.text(), page.stats.text(), proc.state()))

    def select_goal(n, heading=0.):
        QTest.mouseClick(page.canvas, Qt.LeftButton, pos=page.canvas.screen(6., 4.).toPoint())
        assert page.go.isEnabled() and len(goals) == n-1
        page.heading.setValue(heading)
        page.go.click()
        wait_until(lambda: len(goals) == n and page.task.text() == "导航中")
        pose = goals[-1].request.pose
        assert pose.header.frame_id == "map"
        assert abs(pose.pose.position.x - 6.) < .03
        assert abs(pose.pose.position.y - 4.) < .03
        q = pose.pose.orientation
        assert abs(2*math.atan2(q.z, q.w) - math.radians(heading)) < 1e-6

    try:
        wait_until(lambda: not page.blocked())
        assert page.canvas.pose[:2] == [1., 2.]
        corrected = []
        page.correction_result.connect(lambda text, ok: corrected.append((ok, text)))
        wait_until(lambda: not page.correction_block)
        target = [1.30, 2., .1]
        assert page.correct_pose(target, time.time_ns()-2_000_000_000)
        wait_until(lambda: len(corrected) == 1)
        assert not corrected[0][0] and not initial
        odom.twist.twist.linear.x = .12
        wait_until(lambda: bool(page.correction_block))
        assert not page.correct_pose(target, time.time_ns())
        odom.twist.twist.linear.x = 0.
        wait_until(lambda: not page.correction_block)
        assert page.correct_pose(target, time.time_ns())
        assert not page.correct_pose(target, time.time_ns()) and page.blocked()
        wait_until(lambda: initial)
        msg = initial[0]
        assert msg.header.frame_id == "map" and msg.pose.pose.position.x == 1.30
        assert abs(msg.pose.pose.orientation.z-math.sin(.05)) < 1e-6
        assert len(corrected) == 1 and not goals
        epoch += 1
        tf_msg.transform.translation.x = target[0]
        tf_msg.transform.rotation = msg.pose.pose.orientation
        msg.header.stamp = node.get_clock().now().to_msg()
        amcl_pub.publish(msg)
        wait_until(lambda: len(corrected) == 2)
        assert corrected[-1][0] and len(initial) == 1 and not goals, corrected
        print("PASS: one-shot pose, stationary gate, stale rejection, AMCL and TF confirmation")
        select_goal(1)
        assert not page.correct_pose(target, time.time_ns())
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
        results = []
        page.completed.connect(lambda state, message: results.append(state))
        select_goal(2, 179.)
        # Use the selected pixel's exact world coordinates for the yaw-only test.
        tf_msg.transform.translation.x = goals[1].request.pose.pose.position.x
        tf_msg.transform.translation.y = goals[1].request.pose.pose.position.y
        tf_msg.transform.rotation.z = math.sin(math.radians(-179.)/2)
        tf_msg.transform.rotation.w = math.cos(math.radians(-179.)/2)
        goals[1].execute()
        wait_until(lambda: "核对" in page.task.text())
        assert page.canvas.busy and not results
        wait_until(lambda: not page.canvas.busy)
        assert "朝向误差 2.0°" in page.task.text() and results == ["success"], page.task.text()
        select_goal(3, -165.)
        goals[2].execute()
        wait_until(lambda: not page.canvas.busy)
        assert results[-1] == "failed" and "误差 14.0°" in page.task.text()
        select_goal(4, -179.)
        goals[3].execute()
        wait_until(lambda: not page.canvas.busy, publish_tf=False)
        assert results[-1] == "failed" and "未确认到达" in page.task.text()
        wait_until(lambda: not page.blocked())
        select_goal(5, 90.)
        goals[4].execute()
        wait_until(lambda: "核对" in page.task.text())
        page.cancel.click()
        wait_until(lambda: not page.canvas.busy)
        assert results == ["success", "failed", "failed", "canceled"] and len(goals) == 5
        limit = .01
        if advisory:
            assert "仅提醒" in page.localization_text() and not page.guard["ready"]
            print("PASS: advisory mode accepts and verifies goals without a monitor heartbeat")
        else:
            wait_until(lambda: page.guard.get("distance_limit") == .01)
        select_goal(6, -179.)
        tf_msg.transform.translation.x = goals[-1].request.pose.pose.position.x + .025
        tf_msg.transform.translation.y = goals[-1].request.pose.pose.position.y
        goals[-1].execute()
        wait_until(lambda: not page.canvas.busy)
        assert results[-1] == "failed" and "位置未达标" in page.task.text()
        print("PASS: 1 cm precision mode rejects a 2.5 cm residual")
        print("PASS: heading quaternion, wraparound, excessive error, stale TF, cancel during verification")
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
        points = [[1., 2., 0.], [3., 2., 0.], [3., 4., math.pi/2]]
        page.write(cmd="preview", points=points[:2])
        wait_until(lambda: previews and len(previews[-1].poses) == 2)
        page.write(cmd="preview", points=points[2:], append=True)
        wait_until(lambda: len(previews[-1].poses) == 3)
        assert previews[-1].header.frame_id == "map" and not routes
        assert page.start_route(points)
        wait_until(lambda: routes and page.task.text() == "轨迹回放中")
        poses = routes[0].request.poses
        assert len(poses) == 3 and all(p.header.frame_id == "map" for p in poses)
        assert poses[2].pose.position.y == 4. and abs(poses[2].pose.orientation.z - math.sqrt(.5)) < 1e-6
        route_fb = NavigateThroughPoses.Feedback()
        route_fb.number_of_poses_remaining = 2
        routes[0].publish_feedback(route_fb)
        wait_until(lambda: "2/3" in page.task.text())
        page.cancel.click()
        wait_until(lambda: routes[0].is_cancel_requested)
        routes[0].execute()
        wait_until(lambda: not page.canvas.busy)
        assert results[-1] == "canceled"
        assert page.start_route(points)
        wait_until(lambda: len(routes) == 2 and page.task.text() == "轨迹回放中")
        tf_msg.transform.translation.x, tf_msg.transform.translation.y = 3., 4.
        tf_msg.transform.rotation.z = tf_msg.transform.rotation.w = math.sqrt(.5)
        routes[1].execute()
        wait_until(lambda: not page.canvas.busy)
        assert results[-1] == "success" and not page.route_active
        page.write(cmd="preview", points=[])
        wait_until(lambda: not previews[-1].poses)
        print("PASS: live /recorded_path, multi-pose action, feedback, cancellation and final pose")
    finally:
        page.stop_client()
        proc.waitForFinished(1500)
        page.close()
        server.destroy()
        through.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        main(Path(tmp))
