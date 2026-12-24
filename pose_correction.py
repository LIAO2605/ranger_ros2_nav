"""Checks for an operator-confirmed, one-shot AMCL pose correction."""
from collections import deque
import json
import math
import time


def close_pose(a, b, metres=.05, degrees=2.):
    return (a is not None and b is not None and len(a) == len(b) == 3
            and math.dist(a[:2], b[:2]) <= metres
            and abs(math.remainder(a[2]-b[2], math.tau)) <= math.radians(degrees))


class StableFix:
    """Require a recent uninterrupted sequence, not a single good frame."""
    def __init__(self):
        self.samples = deque(maxlen=60)
        self.generation = 0
        self.clear()

    def clear(self, reason="等待三维跟踪"):
        self.samples.clear()
        self.generation += 1
        self.reason = reason

    def observe(self, event):
        if event.get("state") != "tracking":
            self.clear()
            return
        pose = event.get("pose")
        ns = event.get("stamp")
        if (type(ns) is not int or not close_pose(pose, pose)
                or not .85 <= event.get("score", 0) <= 1
                or not 0 <= event.get("median", math.inf) <= .08):
            self.clear("需匹配率 ≥ 85%，点距中位数 ≤ 8 cm")
            return
        if self.samples and not 0 < ns-self.samples[-1][0] <= 450_000_000:
            self.clear()
        while self.samples and ns-self.samples[0][0] > 1_400_000_000:
            self.samples.popleft()
        if any(not close_pose(pose, other) for _, other in self.samples):
            self.clear()
        self.samples.append((ns, pose))
        self.reason = ("" if len(self.samples) >= 5 and ns-self.samples[0][0] >= 800_000_000
                       else "等待三维位置和朝向稳定")

    def blocked(self):
        if self.reason:
            return self.reason
        if not 0 <= time.time_ns()-self.samples[-1][0] <= 650_000_000:
            return "等待最新的三维定位数据"
        return ""


class PoseCorrection:
    """Lives in the single-threaded ROS map client, never publishes motion or TF."""
    primary = None

    def __init__(self, node, emit, session="amcl"):
        from action_msgs.msg import GoalStatusArray
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

        self.node, self.emit = node, emit
        if session != "amcl":
            from std_msgs.msg import String
            self.primary = session
            self.pub = node.create_publisher(String, "/ranger/primary/"+session+"/confirm", 1)
        else:
            self.pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
            node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, 5)
        self.pending = None
        self.actions = set()
        self.still_since = self.odom_ns = self.amcl_ns = 0
        self.reply = None
        node.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        for action in ("navigate_to_pose", "navigate_through_poses", "follow_waypoints",
                       "follow_path", "spin", "backup", "drive_on_heading", "wait", "assisted_teleop"):
            node.create_subscription(GoalStatusArray, f"/{action}/_action/status",
                                     lambda msg, name=action: self.on_action(name, msg),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_action(self, name, msg):
        if any(item.status in (1, 2, 3) for item in msg.status_list):
            self.actions.add(name)
        else:
            self.actions.discard(name)

    def on_odom(self, msg):
        stamp = msg.header.stamp
        ns = stamp.sec*10**9 + stamp.nanosec
        v = msg.twist.twist
        if (msg.header.frame_id != "odom" or msg.child_frame_id != "base_link"
                or not 0 < ns-self.odom_ns <= 300_000_000
                or not math.hypot(v.linear.x, v.linear.y) < .01 or not abs(v.angular.z) < .015):
            self.still_since = 0
        elif not self.still_since:
            self.still_since = ns
        self.odom_ns = ns

    def on_amcl(self, msg):
        stamp = msg.header.stamp
        ns = stamp.sec*10**9 + stamp.nanosec
        if msg.header.frame_id != "map" or ns <= self.amcl_ns:
            return
        self.amcl_ns = ns
        # AMCL stamps its first response with the scan time, slightly before receipt.
        if not self.pending or ns < self.sent_ns-250_000_000:
            return
        if not 0 <= self.node.get_clock().now().nanoseconds-ns <= 600_000_000:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not .99 < math.hypot(q.x, q.y, q.z, q.w) < 1.01:
            return
        self.reply = [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]

    def blocked(self):
        n = self.node
        if n.busy or n.canceling or self.actions or n.guard_status().get("canceling"):
            return "请先结束导航任务"
        if not 0 <= n.get_clock().now().nanoseconds-self.odom_ns <= 300_000_000:
            return "等待底盘里程计"
        if not self.still_since or self.odom_ns-self.still_since < 1_000_000_000:
            return "请保持车辆静止至少 1 秒"
        if self.primary and n.guard_status().get("session") != self.primary:
            return "等待本次三维定位保护连接"
        if n.grid is None or (not self.primary and not n.client.server_is_ready()):
            return "等待 Nav2 与地图"
        return ""

    def request(self, cmd):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        n = self.node
        pose = cmd["pose"]
        reason = self.blocked()
        if cmd.get("automatic") and (not self.primary or not n.guard_status().get("auto_ready")):
            reason = "自动定位条件已变化，请重新核对"
        elif self.pending:
            reason = "已有校正请求，未重复发送"
        elif n.revision != cmd["revision"] or cmd["epoch"] != n.guard.get("epoch"):
            reason = "地图或初始定位已变化，请重新核对"
        elif not close_pose(pose, pose) or not 0 <= time.monotonic()-cmd["stamp"] <= .5:
            reason = "校正坐标无效或请求过期"
        elif self.primary:
            if n.guard.get("primary_active") or self.pub.get_subscription_count() != 1:
                reason = "三维定位已启用或连接异常，未重复确认"
        elif not reason:
            subscribers = n.get_subscriptions_info_by_topic(self.pub.topic_name)
            if sum(s.node_name == "amcl" for s in subscribers) != 1 or not self.pub.get_subscription_count():
                reason = "未检测到唯一的 AMCL 初始位置接收端"
        now = n.get_clock().now()
        if not 0 <= now.nanoseconds-cmd["scan_ns"] <= 700_000_000:
            reason = "三维结果已过期，请重新核对"
        if reason:
            self.emit("correction", success=False, message=reason)
            return
        if self.primary:
            from std_msgs.msg import String
            self.pending = cmd
            self.sent_ns = now.nanoseconds
            self.deadline = time.monotonic()+6
            self.pub.publish(String(data=json.dumps(cmd, allow_nan=False)))
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = "map", now.to_msg()
        x, y, angle = pose
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        q = msg.pose.pose.orientation
        q.z, q.w = math.sin(angle/2), math.cos(angle/2)
        # Seed spread, not an accuracy claim.
        msg.pose.covariance[0] = msg.pose.covariance[7] = .10**2
        msg.pose.covariance[35] = math.radians(5)**2
        self.reply = None
        self.pending, self.sent_ns = cmd, now.nanoseconds
        self.deadline = time.monotonic()+5.
        self.pub.publish(msg)

    def check(self, tf_pose, tf_ns):
        if not self.pending:
            return
        cmd = self.pending
        success = False
        if self.node.revision != cmd["revision"] or self.blocked():
            message = "发送后地图、任务或停车状态变化，校正未确认"
        elif time.monotonic() > self.deadline:
            message = ("未通过三维导航核对，请检查地图和雷达状态" if self.primary
                       else "已发送，未确认 AMCL 与三维位置一致，请检查 RViz")
        elif self.primary:
            status = self.node.guard_status()
            if status.get("epoch") == cmd["epoch"]:
                return
            if status.get("state") == "lost":
                message = "三维定位未通过地图核对，请重新搜索"
            elif (status.get("primary_active") and status.get("ready") and tf_ns > self.sent_ns
                  and close_pose(tf_pose, cmd["pose"], .15, 5)):
                success = True
                message = "三维导航已就绪，可以在实时地图选择目标"
            else:
                return
        elif (close_pose(self.reply, cmd["pose"], .15, 5)
              and tf_ns > self.sent_ns and close_pose(tf_pose, cmd["pose"], .15, 5)
              and (cmd["epoch"] is None or self.node.guard.get("epoch", 0) > cmd["epoch"])):
            success = True
            message = "AMCL 位置和朝向已核对，请确认现场后再导航"
        else:
            return
        self.pending = None
        self.emit("correction", success=success, message=message)
