"""ROS 2 side of the live map. One process per Nav2 session."""
import base64
import json
import math
import os
from pathlib import Path as FilePath
import select
import sys
import time
import zlib

import rclpy
from pose_correction import PoseCorrection
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from sensor_msgs.msg import LaserScan, Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


HEADING_LIMIT = math.radians(3)
REVERSE_TREE = (FilePath(__file__).resolve().parent / "ros2_ws" / "src" /
                "ranger_nav2" / "config" / "reverse.xml")


def emit(kind, **data):
    print(json.dumps(dict(kind=kind, stamp=time.monotonic(), **data)), flush=True)


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def seconds(duration):
    return duration.sec + duration.nanosec / 1e9


def map_pose(point, stamp):
    x, y, angle = point
    ps = PoseStamped()
    ps.header.frame_id = "map"
    ps.header.stamp = stamp
    ps.pose.position.x, ps.pose.position.y = float(x), float(y)
    ps.pose.orientation.z = math.sin(angle / 2)
    ps.pose.orientation.w = math.cos(angle / 2)
    return ps


class MapClient(Node):
    def __init__(self):
        super().__init__("ranger_console_map")
        self.auto_pause = self.declare_parameter("localization_auto_pause", False).value
        self.configured_limit = self.declare_parameter("distance_limit", .03).value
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
        self.route_client = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.route_size = 0
        self.preview = Path()
        self.preview.header.frame_id = "map"
        self.path_pub = self.create_publisher(Path, "/recorded_path", 1)
        self.preview_dirty = False
        self.preview_sent = 0.
        self.grid = None
        self.revision = 0
        self.plan = []
        self.plan_stamp = 0
        self.buffer = b""
        self.busy = self.canceling = False
        self.goal_handle = None
        self.feedback = None
        self.check_deadline = None
        self.canceled_at = None
        self.guard = {}
        self.guard_stamp = self.guard_epoch = 0
        self.lost_epoch = None
        self.session = self.declare_parameter("primary_session", "amcl").value
        self.correction = PoseCorrection(self, emit, self.session)
        self.create_subscription(String, "/ranger/localization_guard", self.on_guard, 1)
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

    def pose_sample(self):
        try:
            tf = self.tf.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None, 0
        stamp = Time.from_msg(tf.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if abs(age) > 1.5:
            return None, 0
        t = tf.transform.translation
        pose = [t.x, t.y, yaw(tf.transform.rotation)]
        if not all(map(math.isfinite, pose)):
            return None, 0
        return pose, stamp

    def on_guard(self, msg):
        try:
            report = json.loads(msg.data)
            if (not isinstance(report, dict) or report.get("session", "amcl") != self.session
                    or type(report.get("stamp")) not in (float, int)
                    or not 0 <= time.monotonic() - report["stamp"] <= .65
                    or type(report.get("epoch")) is not int
                    or report.get("distance_limit") not in (.01, .03)
                    or type(report.get("ready")) is not bool
                    or (report.get("ready") and report.get("state") not in ("valid", "warning"))):
                self.guard = {}
                return
            if (report["epoch"] < self.guard_epoch or report["stamp"] <= self.guard_stamp
                    or (report["ready"] and report["epoch"] == self.lost_epoch)):
                return
            self.guard_stamp, self.guard_epoch = report["stamp"], report["epoch"]
            if self.auto_pause and report.get("state") == "lost":
                self.lost_epoch = report["epoch"]
            changed = self.guard.get("state") != report.get("state")
            self.guard = report
            if changed and not report["ready"]:
                emit("guard", guard=report)
        except (ValueError, TypeError):
            self.guard = {}

    def guard_status(self):
        if not 0 <= time.monotonic() - self.guard.get("stamp", 0) <= .65:
            return dict(ready=False, state="offline", message="未收到定位监测反馈")
        return self.guard

    def count(self, key):
        self.samples[key] += 1

    def update_view(self):
        now = time.monotonic()
        # Republish at 1 Hz for RViz sessions started after the selection.
        if self.preview_dirty or (self.preview.poses and now - self.preview_sent >= 1.):
            self.preview.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.preview)
            self.preview_dirty = False
            self.preview_sent = now
        elapsed = now - self.sample_start
        if elapsed >= 2:
            for k in self.samples:
                self.rates[k] = round(self.samples[k]/elapsed, 1)
                self.samples[k] = 0
            self.sample_start = now
        pose, stamp = self.pose_sample()
        guard = self.guard_status()
        self.correction.check(pose, stamp)
        emit("state", rates=self.rates, pose=pose, correction_block=self.correction.blocked(),
             ready=self.client.server_is_ready(), guard=guard,
             plan=self.plan if now - self.plan_stamp < 4 else [],
             feedback=self.feedback if self.feedback and now - self.feedback["stamp"] < 2 else None)
        if self.canceled_at is not None and (not guard["ready"] or guard["stamp"] > self.canceled_at
                                             or now - self.canceled_at >= .25):
            self.finish("导航已取消", "canceled")
        if self.check_deadline is not None:
            self.check_heading(now, pose, stamp)

    def check_heading(self, now, pose, stamp):
        # No corrective motion here. Only Nav2 drives the base. Require multiple
        # distinct post-result TF updates before advancing a patrol or docking.
        if self.goal_revision != self.revision:
            self.finish("地图已变化，无法确认到达朝向")
            return
        status = self.guard_status()
        if (self.auto_pause and status.get("state") == "rechecking"
                and status.get("epoch") == self.goal_epoch and now < self.check_deadline):
            return
        if self.auto_pause and status.get("state") in ("lost", "offline"):
            self.finish("定位异常，已暂停到点复核", "localization_lost")
            return
        if self.auto_pause and (not status.get("ready") or status.get("epoch") != self.goal_epoch):
            self.finish("定位已变化，未确认到达")
            return
        fresh = (pose and self.check_after < stamp
                 and 0 <= self.get_clock().now().nanoseconds - stamp <= 500_000_000)
        error = abs(math.remainder(pose[2] - self.goal_yaw, math.tau)) if fresh else None
        distance = math.dist(pose[:2], self.goal_xy) if fresh else None
        if now >= self.check_deadline:
            if distance is not None and distance > self.distance_limit:
                self.finish(f"位置未达标，定位误差 {distance*100:.1f} 厘米，请核实定位")
            elif error is not None and error > HEADING_LIMIT:
                self.finish(f"朝向未达标，误差 {math.degrees(error):.1f}°，请核实定位")
            else:
                self.finish("定位反馈不足或朝向不稳定，未确认到达")
            return
        if error is None or error > HEADING_LIMIT or distance > self.distance_limit:
            self.aligned.clear()
            return
        if self.aligned and stamp - self.aligned[-1] > 500_000_000:
            self.aligned.clear()
        if not self.aligned or stamp > self.aligned[-1]:
            self.aligned.append(stamp)
            if len(self.aligned) >= 3 and stamp - self.aligned[0] >= 350_000_000:
                self.finish(f"已到达目标，位置误差 {distance*100:.1f} 厘米，朝向误差 {math.degrees(error):.1f}°", "success")

    def read_commands(self):
        if not select.select([sys.stdin], [], [], 0)[0]:
            return
        data = os.read(sys.stdin.fileno(), 65536)
        if not data:
            if self.goal_handle and not self.canceling:
                self.goal_handle.cancel_goal_async()
            raise SystemExit
        self.buffer += data
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            cmd = json.loads(line)
            if cmd["cmd"] == "preview":
                if not cmd.get("append"):
                    self.preview.poses.clear()
                stamp = self.get_clock().now().to_msg()
                self.preview.poses.extend(map_pose(point, stamp) for point in cmd["points"])
                self.preview_dirty = True
            elif cmd["cmd"] == "correct_pose":
                self.correction.request(cmd)
            elif cmd["cmd"] == "dock":
                action = cmd["action"]
                client = self.dock_services[action]
                guard = self.guard_status()
                guard_blocked = self.auto_pause and (not guard["ready"] or guard["epoch"] != cmd.get("epoch"))
                if action == "start" and (self.correction.pending or guard_blocked or self.revision != cmd.get("revision")
                                          or not self.pose_sample()[0]):
                    emit("dock_reply", success=False, action=action, message="地图或定位已变化，未启动对接")
                elif not client.service_is_ready() or time.monotonic()-cmd["stamp"] > 1:
                    emit("dock_reply", success=False, action=action, message="对接服务未就绪或请求已过期")
                else:
                    client.call_async(Trigger.Request()).add_done_callback(
                        lambda f, a=action: emit("dock_reply", action=a, success=f.result().success, message=f.result().message))
            elif cmd["cmd"] == "cancel" and self.busy and not self.canceling:
                self.canceling = True
                if self.check_deadline is not None:
                    self.finish("已取消朝向核对", "canceled")
                elif self.goal_handle:
                    self.cancel()
            elif cmd["cmd"] == "go" and not self.busy:
                self.send(cmd)

    def send(self, cmd):
        if self.correction.pending:
            self.finish("正在核对初始位置，未发送目标")
            return
        guard = self.guard_status()
        if self.auto_pause and (guard.get("ready") is not True or guard.get("state") not in ("valid", "warning")
                or guard.get("epoch") != cmd.get("epoch")):
            self.finish("定位尚未通过核对，未下发目标")
            return
        if (self.grid is None or cmd["revision"] != self.revision or not self.pose_sample()[0]
                or not self.client.server_is_ready() or time.monotonic() - cmd["stamp"] > 1):
            self.finish("地图、定位或服务已变化，请重新选点")
            return
        reverse = cmd.get("reverse", False)
        if type(reverse) is not bool or (reverse and ("route" in cmd or not REVERSE_TREE.is_file())):
            self.finish("本次倒车不可用，未下发导航目标")
            return
        points = cmd.get("route", [cmd["goal"]])
        if not points or any(len(p) != 3 or not all(map(math.isfinite, p)) for p in points):
            self.finish("目标坐标无效")
            return
        x, y, angle = points[-1]
        stamp = self.get_clock().now().to_msg()
        if "route" in cmd:
            client = self.route_client
            if not client.server_is_ready():
                self.finish("Nav2 轨迹服务尚未就绪，请稍后重试")
                return
            goal = NavigateThroughPoses.Goal()
            goal.poses = [map_pose(p, stamp) for p in points]
            self.route_size = len(points)
        else:
            client = self.client
            goal = NavigateToPose.Goal()
            if reverse:
                goal.behavior_tree = str(REVERSE_TREE)
            goal.pose = map_pose(points[0], stamp)
            self.route_size = 0
        self.goal_yaw = angle
        self.goal_xy = (x, y)
        self.goal_epoch = guard.get("epoch")
        self.distance_limit = guard["distance_limit"] if self.auto_pause else self.configured_limit
        self.goal_revision = self.revision
        self.busy = True
        self.plan = []
        client.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(self.accept)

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
        if self.route_size:
            self.feedback.update(remaining=fb.number_of_poses_remaining, total=self.route_size)

    def cancel(self):
        self.goal_handle.cancel_goal_async().add_done_callback(self.cancel_reply)

    def cancel_reply(self, future):
        if self.goal_handle and self.canceling and not future.result().goals_canceling:
            self.canceling = False
            emit("cancel_rejected")

    def result(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            if self.canceling:
                self.finish("已取消朝向核对", "canceled")
                return
            self.goal_handle = self.feedback = None
            self.check_after = self.get_clock().now().nanoseconds
            self.check_deadline = time.monotonic() + 2.5
            self.aligned = []
            emit("align_check")
        elif status == GoalStatus.STATUS_CANCELED:
            if self.canceling:
                self.finish("导航已取消", "canceled")
            else:
                # Guard-driven cancellation can arrive before the lost report.
                # Keep the UI busy until update_view publishes the next status.
                self.goal_handle = self.feedback = None
                self.canceled_at = time.monotonic()
        elif self.route_size and status == GoalStatus.STATUS_ABORTED:
            self.finish("轨迹回放中止，请检查沿途障碍、定位和 Nav2 规划日志")
        else:
            self.finish("导航中止" if status == GoalStatus.STATUS_ABORTED else "结果未知，请核实")

    def finish(self, message, state="failed"):
        self.busy = self.canceling = False
        self.goal_handle = self.feedback = None
        self.check_deadline = None
        self.canceled_at = None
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
