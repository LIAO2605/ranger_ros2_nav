"""ROS 2 side of the live map. One process per Nav2 session."""
import base64
import json
import math
import os
import select
import sys
import time
import zlib

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from sensor_msgs.msg import LaserScan, Imu
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def emit(kind, **data):
    print(json.dumps(dict(kind=kind, stamp=time.monotonic(), **data)), flush=True)


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def seconds(duration):
    return duration.sec + duration.nanosec / 1e9


class MapClient(Node):
    def __init__(self):
        super().__init__("ranger_console_map")
        self.samples = {"scan": 0, "odom": 0, "imu": 0}
        self.rates = {}
        self.sample_start = time.monotonic()
        for key, topic, typ in (("scan", "/scan", LaserScan), ("odom", "/odom", Odometry),
                                ("imu", "/livox/imu", Imu)):
            self.create_subscription(typ, topic, lambda msg, k=key: self.count(k), qos_profile_sensor_data)
        self.dock_services = {k: self.create_client(Trigger, "/dock/" + k) for k in ("start", "cancel")}
        self.create_subscription(Bool, "/dock/charging", lambda msg: emit("charging", active=msg.data), 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.grid = None
        self.revision = 0
        self.plan = []
        self.plan_stamp = 0
        self.buffer = b""
        self.busy = self.canceling = False
        self.goal_handle = None
        self.feedback = None
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Path, "/plan", self.on_plan, 1)
        self.create_timer(0.2, self.update_view)
        self.create_timer(0.05, self.read_commands)

    def on_map(self, msg):
        info = msg.info
        if (msg.header.frame_id != "map" or not info.width or not info.height
                or info.resolution <= 0 or len(msg.data) != info.width * info.height):
            return
        self.grid = msg
        self.revision += 1
        self.plan = []
        p = info.origin.position
        emit("grid", revision=self.revision, width=info.width, height=info.height,
             resolution=info.resolution, origin=[p.x, p.y, yaw(info.origin.orientation)],
             cells=base64.b64encode(zlib.compress(msg.data.tobytes(), 1)).decode("ascii"))

    def on_plan(self, msg):
        if msg.header.frame_id != "map":
            return
        # Bound the size of each UI update without dropping the endpoint.
        step = max(1, math.ceil(len(msg.poses) / 1000))
        self.plan = [[p.pose.position.x, p.pose.position.y] for p in msg.poses[::step]]
        if msg.poses and (len(msg.poses) - 1) % step:
            p = msg.poses[-1].pose.position
            self.plan.append([p.x, p.y])
        self.plan_stamp = time.monotonic()

    def pose(self):
        try:
            tf = self.tf.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        age = self.get_clock().now().nanoseconds / 1e9 - seconds(tf.header.stamp)
        if abs(age) > 1.5:
            return None
        t = tf.transform.translation
        return [t.x, t.y, yaw(tf.transform.rotation)]

    def count(self, key):
        self.samples[key] += 1

    def update_view(self):
        now = time.monotonic()
        elapsed = now - self.sample_start
        if elapsed >= 2:
            for k in self.samples:
                self.rates[k] = round(self.samples[k]/elapsed, 1)
                self.samples[k] = 0
            self.sample_start = now
        emit("state", rates=self.rates, pose=self.pose(), ready=self.client.server_is_ready(),
             plan=self.plan if now - self.plan_stamp < 4 else [],
             feedback=self.feedback if self.feedback and now - self.feedback["stamp"] < 2 else None)

    def read_commands(self):
        if not select.select([sys.stdin], [], [], 0)[0]:
            return
        data = os.read(sys.stdin.fileno(), 4096)
        if not data:
            if self.goal_handle and not self.canceling:
                self.goal_handle.cancel_goal_async()
            raise SystemExit
        self.buffer += data
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            cmd = json.loads(line)
            if cmd["cmd"] == "dock":
                action = cmd["action"]
                client = self.dock_services[action]
                if not client.service_is_ready() or time.monotonic()-cmd["stamp"] > 1:
                    emit("dock_reply", success=False, action=action, message="对接服务未就绪或请求已过期")
                else:
                    client.call_async(Trigger.Request()).add_done_callback(
                        lambda f, a=action: emit("dock_reply", action=a, success=f.result().success, message=f.result().message))
            elif cmd["cmd"] == "cancel" and self.busy and not self.canceling:
                self.canceling = True
                if self.goal_handle:
                    self.cancel()
            elif cmd["cmd"] == "go" and not self.busy:
                self.send(cmd)

    def send(self, cmd):
        if (self.grid is None or cmd["revision"] != self.revision or not self.pose()
                or not self.client.server_is_ready() or time.monotonic() - cmd["stamp"] > 1):
            self.finish("地图、定位或服务已变化，请重新选点")
            return
        x, y, angle = cmd["goal"]
        if not all(math.isfinite(v) for v in (x, y, angle)):
            self.finish("目标坐标无效")
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(angle / 2)
        goal.pose.pose.orientation.w = math.cos(angle / 2)
        self.busy = True
        self.plan = []
        self.client.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(self.accept)

    def accept(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.finish("Nav2 拒绝目标")
            return
        self.goal_handle.get_result_async().add_done_callback(self.result)
        emit("accepted")
        if self.canceling:
            self.cancel()

    def on_feedback(self, msg):
        if self.goal_handle is None or msg.goal_id != self.goal_handle.goal_id:
            return
        fb = msg.feedback
        self.feedback = dict(distance=fb.distance_remaining, eta=seconds(fb.estimated_time_remaining),
                             elapsed=seconds(fb.navigation_time), stamp=time.monotonic())

    def cancel(self):
        self.goal_handle.cancel_goal_async().add_done_callback(self.cancel_reply)

    def cancel_reply(self, future):
        if self.goal_handle and self.canceling and not future.result().goals_canceling:
            self.canceling = False
            emit("cancel_rejected")

    def result(self, future):
        status = future.result().status
        self.finish({GoalStatus.STATUS_SUCCEEDED: "已到达目标",
                     GoalStatus.STATUS_CANCELED: "导航已取消",
                     GoalStatus.STATUS_ABORTED: "导航中止"}.get(status, "结果未知，请核实"),
                    {GoalStatus.STATUS_SUCCEEDED: "success", GoalStatus.STATUS_CANCELED: "canceled"}.get(status, "failed"))

    def finish(self, message, state="failed"):
        self.busy = self.canceling = False
        self.goal_handle = self.feedback = None
        self.plan = []
        emit("done", message=message, result=state)


def main():
    rclpy.init()
    node = MapClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
