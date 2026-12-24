"""Humble integration check with synthetic sensors and a simulated Nav2 action."""
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import uuid

os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="187")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/ranger_nav2/scripts"))

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from localization_guard import LocalizationGuard
from pose_saver import PoseSaver


def isolated_args(prefix):
    args = ["--ros-args", "-r", f"__ns:={prefix}"]
    if "--advisory" in sys.argv:
        args.extend(["-p", "localization_auto_pause:=false"])
    names = ["map", "scan", "tf", "tf_static", "initialpose", "amcl_pose", "ranger/localization_guard",
             "cmd_vel_arbiter/guard_timeout", "clock", "rosout", "parameter_events"]
    # The guard uses ordinary clients/subscriptions to the hidden action endpoints.
    for action in LocalizationGuard.ACTIONS:
        names.append(action)
        names.extend(f"{action}/_action/{kind}" for kind in
                     ("send_goal", "get_result", "cancel_goal", "status", "feedback"))
    for name in names:
        args.extend(["-r", f"/{name}:={prefix}/{name}"])
    return args


def main(tmp):
    os.environ["ROS_LOG_DIR"] = tmp
    prefix = "/localization_test_" + uuid.uuid4().hex
    rclpy.init(args=isolated_args(prefix))
    guard = LocalizationGuard()
    sim = Node("fake_nav2")
    rviz = Node("fake_rviz")
    saved = Path(tmp) / "last_pose.json"
    saver = PoseSaver(str(saved), interval_sec=0., require_match=True)
    executor = SingleThreadedExecutor()
    for node in (guard, sim, rviz, saver):
        executor.add_node(node)

    states = []
    rviz.create_subscription(String, "/ranger/localization_guard",
                             lambda msg: states.append(json.loads(msg.data)), 10)
    reset = rviz.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    amcl = sim.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", 1)
    maps = sim.create_publisher(OccupancyGrid, "/map", QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    scans = sim.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
    tf = TransformBroadcaster(sim)

    # A circular room, 2.5 m from the scanner to the wall in every direction.
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width = grid.info.height = 200
    grid.info.resolution = .05
    grid.info.origin.orientation.w = 1.
    ys, xs = np.indices((200, 200)) - 99.5
    grid.data = (100 * (np.abs(np.hypot(xs, ys) - 50) <= 1)).ravel().tolist()
    tr = TransformStamped()
    tr.header.frame_id = "map"
    tr.child_frame_id = "base_link"
    tr.transform.rotation.w = 1.
    tr.transform.translation.x = tr.transform.translation.y = 5.
    scan = LaserScan()
    scan.header.frame_id = "base_link"
    scan.angle_min, scan.angle_increment = -math.pi, math.tau / 720
    scan.angle_max = math.pi - scan.angle_increment
    scan.range_min, scan.range_max = .3, 15.
    scan.ranges = [2.5] * 720

    def publish_sensors():
        tr.header.stamp = scan.header.stamp = sim.get_clock().now().to_msg()
        tf.sendTransform(tr)
        scans.publish(scan)

    requests, running = [], []
    finish = Future()

    class RecordingServer(ActionServer):
        def take_data(self):
            # Check the raw request. A wildcard cancel also reaches cancel_callback.
            data = super().take_data()
            if "cancel" in data:
                requests.append(data["cancel"][1].goal_info)
            return data

    async def execute(handle):
        running.append(handle)
        await finish
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    action = prefix + "/navigate_to_pose"
    server = RecordingServer(sim, NavigateToPose, action, execute,
                             cancel_callback=lambda handle: CancelResponse.ACCEPT)
    client = ActionClient(rviz, NavigateToPose, action)

    def wait(condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if condition():
                return
        raise AssertionError((states[-3:], requests, [g.status for g in running]))

    try:
        for node in (guard, sim, rviz, saver):
            names = [item.topic_name for item in (*node.publishers, *node.subscriptions)]
            names += [node.resolve_service_name(item.srv_name)
                      for item in (*node.services, *node.clients)]
            if any(not name.startswith(prefix + "/") for name in names):
                raise RuntimeError(f"Unisolated ROS endpoint in {names}")
        maps.publish(grid)
        sim.create_timer(.04, publish_sensors)
        wait(lambda: states and states[-1]["ready"] and client.server_is_ready())
        assert states[-1]["score"] > .95
        estimate = PoseWithCovarianceStamped()
        estimate.header.frame_id = "map"
        estimate.pose.pose.orientation.w = 1.
        estimate.pose.pose.position.x = 5.
        wait(lambda: saver.valid_until > time.monotonic())
        amcl.publish(estimate)
        wait(saved.exists)
        assert json.loads(saved.read_text())["x"] == 5.
        epoch = states[-1]["epoch"]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = rviz.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = 6., 5.
        goal.pose.pose.orientation.w = 1.
        sent = client.send_goal_async(goal)
        wait(lambda: sent.done() and running and running[0].status == GoalStatus.STATUS_EXECUTING)
        assert sent.result().accepted
        uid = bytes(sent.result().goal_id.uuid)
        result = sent.result().get_result_async()

        # One actual low-scoring observation must leave the independent goal running.
        start = len(states)
        tr.transform.translation.x = 6.5
        wait(lambda: states[-1]["state"] == "warning" and states[-1]["score"] < .30)
        tr.transform.translation.x = 5.
        wait(lambda: states[-1]["state"] == "valid")
        assert all(s["ready"] for s in states[start:]) and not requests
        assert running[0].status == GoalStatus.STATUS_EXECUTING

        tr.transform.translation.x = 6.5
        if "--advisory" in sys.argv:
            wait(lambda: states[-1]["state"] == "lost")
            assert states[-1]["auto_pause"] is False and not guard.cancel_clients
            assert states[-1]["score"] < .3 and not saver.valid_until
            tr.transform.translation.x = 5.
            wait(lambda: states[-1]["state"] == "valid")
            assert not requests and running[0].status == GoalStatus.STATUS_EXECUTING
            finish.set_result(True)
            wait(result.done)
            assert result.result().status == GoalStatus.STATUS_SUCCEEDED
            print("PASS: advisory mode reports and recovers without canceling the simulated RViz goal")
            return
        wait(lambda: states[-1]["state"] == "lost" and states[-1]["canceling"] == 1
             and running[0].is_cancel_requested)
        assert not states[-1]["ready"] and states[-1]["score"] < .30
        wait(lambda: not saver.valid_until)
        estimate.pose.pose.position.x = 6.5
        amcl.publish(estimate)
        assert requests and any(uid)
        assert all(bytes(r.goal_id.uuid) == uid and r.stamp.sec == r.stamp.nanosec == 0
                   for r in requests)
        finish.set_result(True)
        wait(lambda: result.done() and states[-1]["canceling"] == 0)
        assert result.result().status == GoalStatus.STATUS_CANCELED
        print("PASS: transient mismatch tolerated, sustained mismatch canceled the active UUID")

        tr.transform.translation.x = 5.
        wait(lambda: (states[-1]["score"] or 0) > .95)
        start = len(states) - 1
        wait(lambda: states[-1]["stamp"] - states[start]["stamp"] > 1.3)
        assert all(not s["ready"] and s["state"] == "lost" and s["score"] > .95
                   for s in states[start:])
        assert json.loads(saved.read_text())["x"] == 5.
        print("PASS: no pose overwrite while localization is lost")
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = "map"
        initial.header.stamp = rviz.get_clock().now().to_msg()
        initial.pose.pose.position.x = initial.pose.pose.position.y = 5.
        initial.pose.pose.orientation.w = 1.
        initial.header.stamp.sec -= 3
        reset.publish(initial)
        wait(lambda: states[-1]["stamp"] - states[start]["stamp"] > 1.6)
        assert states[-1]["epoch"] == epoch and states[-1]["state"] == "lost"
        initial.header.stamp = rviz.get_clock().now().to_msg()
        reset.publish(initial)
        wait(lambda: states[-1]["epoch"] != epoch)
        assert not states[-1]["ready"]
        reset_stamp = states[-1]["stamp"]
        wait(lambda: states[-1]["stamp"] - reset_stamp > 1.2)
        assert not states[-1]["ready"] and states[-1]["score"] is None
        initial.header.stamp = sim.get_clock().now().to_msg()
        amcl.publish(initial)
        reset_stamp = states[-1]["stamp"]
        wait(lambda: states[-1]["ready"])
        assert states[-1]["score"] > .95 and states[-1]["stamp"] - reset_stamp >= 1.
        assert len(running) == 1 and not running[0].is_active
        print("PASS: high scores alone stayed locked, initialpose plus fresh evidence restored ready")
    finally:
        executor.shutdown()
        client.destroy()
        server.destroy()
        for node in (rviz, sim, guard, saver):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        main(tmp)
