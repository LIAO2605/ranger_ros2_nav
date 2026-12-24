#!/usr/bin/env python3
"""Guard autonomous navigation using fresh, time-aligned scan/map evidence."""
from collections import deque
import json
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from localization_state import LocalizationState
from scan_match import ScanMatcher


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class LocalizationGuard(Node):
    ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_waypoints",
               "follow_path", "spin", "backup", "drive_on_heading", "wait")

    def __init__(self):
        super().__init__("ranger_localization_guard")
        self.auto_pause = self.declare_parameter("localization_auto_pause", True).value
        self.session = self.declare_parameter("primary_session", "amcl").value
        if self.session != "amcl":
            self.auto_pause = True
        self.state = LocalizationState(latch=self.auto_pause)
        self.matcher = None
        self.pending = deque(maxlen=8)
        self.epoch = time.monotonic_ns()
        self.min_stamp = self.last_scan = 0
        self.awaiting_amcl = False
        self.released_at = None
        self.rechecked_at = 0
        self.valid_points = self.sectors = 0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(String, "/ranger/localization_guard", 1)
        if self.auto_pause:
            self.create_subscription(String, "/cmd_vel_arbiter/guard_timeout", self.timeout_callback, 1)
        self.distance_limit = self.declare_parameter("distance_limit", .03).value
        self.create_subscription(OccupancyGrid, "/map", self.map_callback,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, "/scan", self.pending.append, qos_profile_sensor_data)
        self.primary = None
        if self.session != "amcl":
            from primary_tracking import PrimaryTracking
            self.primary = PrimaryTracking(self, self.session)
        else:
            self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.initial_pose, 5)
            self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.amcl_pose, 5)
        self.actions = {}
        self.cancel_clients = {}
        self.canceling = {}
        self.retry = {}
        # In advisory mode there is no ROS client capable of canceling goals.
        for name in self.ACTIONS if self.auto_pause else ():
            endpoint = "/" + name + "/_action/"
            self.cancel_clients[name] = self.create_client(CancelGoal, endpoint + "cancel_goal")
            self.create_subscription(GoalStatusArray, endpoint + "status",
                                     lambda msg, key=name: self.on_action(key, msg),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_state = ""
        self.create_timer(.1, self.tick)

    def map_callback(self, msg):
        changed = self.matcher is not None
        self.matcher = None
        self.pending.clear()
        if self.primary:
            self.primary.lose("导航地图发生变化")
            if changed:
                self.primary.auto_enabled = False
        if self.state.authorized:
            self.state.trip("导航地图发生变化")
        elif not self.state.locked:
            self.state.reset_pose()
        info = msg.info
        if (msg.header.frame_id != 'map' or not info.width or not info.height
                or len(msg.data) != info.width * info.height or info.resolution <= 0):
            return
        p = info.origin
        cells = np.frombuffer(msg.data, dtype=np.int8).reshape(info.height, info.width)
        try:
            self.matcher = ScanMatcher(cells, info.resolution,
                                       (p.position.x, p.position.y, yaw(p.orientation)))
        except (ValueError, OverflowError) as exc:
            self.get_logger().error(f"地图校验失败：{exc}")

    def timeout_callback(self, msg):
        if msg.data == str(self.epoch):
            self.state.trip("定位监测通信中断")

    def initial_pose(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        if (msg.header.frame_id != "map" or stamp <= self.min_stamp
                or not 0 <= now - stamp <= 1_000_000_000):
            return
        self.min_stamp = stamp
        self.awaiting_amcl = True
        self.epoch = time.monotonic_ns()
        self.pending.clear()
        self.state.reset_pose()
        self.tick()

    def amcl_pose(self, msg):
        if not self.awaiting_amcl or msg.header.frame_id != "map":
            return
        # AMCL stamps the estimate with its scan time, slightly before receipt.
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        if stamp >= self.min_stamp - 250_000_000 and 0 <= now - stamp <= 500_000_000:
            self.awaiting_amcl = False
            self.pending.clear()
            self.min_stamp = now

    def on_action(self, name, msg):
        active = [s.goal_info for s in msg.status_list
                  if s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                  GoalStatus.STATUS_CANCELING) and any(s.goal_info.goal_id.uuid)]
        previous = self.actions.get(name, set())
        self.actions[name] = {bytes(info.goal_id.uuid) for info in active}
        # Nav2 may enter Wait on the current goal while TF catches up. Wait
        # cannot move the robot. Reject any new motion, even if status is late.
        if name != "wait" and self.primary and self.primary.active and any(
                bytes(info.goal_id.uuid) not in previous and
                (self.primary.rechecking or Time.from_msg(info.stamp).nanoseconds < self.rechecked_at)
                for info in active):
            self.primary.lose("复核期间收到新的运动指令")
            return
        # A goal received while blocked must not start after the next good scan.
        if (self.released_at is None or self.canceling
                or any(Time.from_msg(info.stamp).nanoseconds < self.released_at for info in active)):
            self.request_cancellation(time.monotonic())
            if self.canceling:
                self.tick()

    def request_cancellation(self, now):
        active = {(name, uid) for name, ids in self.actions.items() for uid in ids}
        for key in set(self.canceling) - active:
            self.canceling.pop(key)
            self.retry.pop(key, None)
        for key in active:
            name, uid = key
            client = self.cancel_clients[name]
            self.canceling.setdefault(key, None)
            if self.retry.get(key, 0) > now or not client.service_is_ready():
                continue
            previous = self.canceling[key]
            if previous is not None and not previous.done():
                previous.cancel()
            request = CancelGoal.Request()
            request.goal_info.goal_id.uuid = list(uid)
            self.canceling[key] = client.call_async(request)
            self.retry[key] = now + 1.

    def sample(self):
        if self.matcher is None or self.awaiting_amcl or (self.primary and not self.primary.active):
            return None
        # Do not pair a fresh scan with the latest (potentially older) pose
        # during a turn. Give TF a few frames to catch up with the scanner.
        ros_now = self.get_clock().now().nanoseconds
        for scan in reversed(self.pending):
            stamp = Time.from_msg(scan.header.stamp)
            if (stamp.nanoseconds <= max(self.last_scan, self.min_stamp)
                    or not 0 <= ros_now - stamp.nanoseconds <= 500_000_000
                    or scan.header.frame_id != 'base_link'):
                continue
            try:
                tr = self.tf.lookup_transform("map", "base_link", stamp).transform
            except TransformException:
                continue
            self.last_scan = stamp.nanoseconds
            pose = (tr.translation.x, tr.translation.y, yaw(tr.rotation))
            score, self.valid_points, self.sectors = self.matcher.score(
                scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, pose)
            return score
        return None

    def tick(self):
        now = time.monotonic()
        checking = self.primary and self.primary.rechecking
        if self.primary:
            self.primary.watchdog()
        score = self.sample()
        self.state.observe(now, score)
        if self.primary:
            self.primary.watchdog()
            self.primary.verify(score)
            if checking and self.primary.active and not self.primary.rechecking:
                self.rechecked_at = self.get_clock().now().nanoseconds
                self.get_logger().info("三维位置和雷达复核通过")
        holding = bool(self.primary and self.primary.rechecking)
        if self.auto_pause and (not self.state.authorized or self.canceling):
            self.request_cancellation(now)
        state, message = self.state.status()
        if not self.state.authorized or self.canceling:
            self.released_at = None
        elif self.released_at is None:
            self.released_at = self.get_clock().now().nanoseconds
        if self.primary and not self.primary.active and not self.state.locked:
            message = "等待在「三维定位」确认车位"
        if holding:
            state, message = "rechecking", self.primary.reason + "，已暂停导航，复核通过后自动继续"
        if self.awaiting_amcl and not self.state.locked:
            message = "等待 AMCL 确认新的定位"
        if self.canceling and not self.state.locked:
            state, message = "stopping", "等待旧任务取消确认"
        if state != self.last_state:
            self.last_state = state
            self.get_logger().info(message)
        self.pub.publish(String(data=json.dumps(dict(
            stamp=now, epoch=self.epoch, state=state, message=message, distance_limit=self.distance_limit,
            auto_pause=self.auto_pause, session=self.session, primary_active=bool(self.primary and self.primary.active),
            primary_recheck=bool(self.primary and self.primary.recheck_enabled),
            confirm_ready=bool(self.primary and self.primary.confirm_ready()),
            auto_locate=bool(self.primary and self.primary.can_auto),
            auto_ready=bool(self.primary and self.primary.auto_ready()),
            auto_note=self.primary.auto_note if self.primary and self.primary.can_auto else "",
            search_after=self.primary.search_after if self.primary and self.primary.can_auto else 0,
            score=self.state.score, points=int(self.valid_points), sectors=int(self.sectors),
            ready=self.state.authorized and not self.canceling and not holding, canceling=len(self.canceling)),
            ensure_ascii=False, allow_nan=False)))


def main():
    rclpy.init()
    node = LocalizationGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
