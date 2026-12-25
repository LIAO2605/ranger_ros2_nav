#!/usr/bin/env python3
"""
ROS 2 Humble 速度仲裁节点 (移植自 suvrobot11/cmd_vel_arbiter)。
功能：
  - 按优先级仲裁多路速度指令：safety (100) > teleop (80) > nav (20)
  - 每路输入 0.25s 超时自动失效，来源切换或全部超时自动下发 0 速度停车
  - 独立速度上限限幅保护
  - 提供软件急停服务 /cmd_vel_arbiter/set_estop (std_srvs/SetBool)，激活后强制锁死输出 0
"""
import time
import signal
import math
import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool


def clamp(v: float, limit: float) -> float:
    return max(-limit, min(limit, v))


def zone_limit(zones, pose):
    limit = math.inf
    for ox, oy, angle, left, right, bottom, top, speed in zones:
        if pose is not None:
            dx, dy = pose[0]-ox, pose[1]-oy
            u = dx*math.cos(angle) + dy*math.sin(angle)
            v = dy*math.cos(angle) - dx*math.sin(angle)
            if not (left <= u <= right and bottom <= v <= top):
                continue
        limit = min(limit, speed)
    return limit


class CmdVelArbiter(Node):
    def __init__(self):
        super().__init__("cmd_vel_arbiter")
        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("timeout_sec", 0.40)

        self.output_topic = self.get_parameter("output_topic").value
        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.timeout_sec = float(self.get_parameter("timeout_sec").value)

        self.declare_parameter("zones_file", "")
        path = self.get_parameter("zones_file").value
        self.zones = []
        self.zone_error = False
        self.zone_stamp = None
        if path:
            from tf2_ros import Buffer, TransformListener
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.zone_path = Path(path)
            self.read_zones()
            self.create_timer(.3, self.read_zones)
        self.estop_latched = False
        self.last_source = "idle"
        self.require_localization = self.declare_parameter("require_localization", False).value
        self.primary_session = self.declare_parameter("primary_session", "amcl").value
        # Advisory mode may continue through a brief GICP dropout, but it must
        # never drive before the first 3-D pose has been confirmed.  This
        # prevents Nav2 from starting with no map->odom transform at startup.
        self.require_initial_localization = self.declare_parameter(
            "require_initial_localization", self.primary_session != "amcl").value is True
        self.initial_localization_ready = self.primary_session == "amcl"
        # GICP has its own quality stream, but the console preference decides
        # whether that stream is allowed to gate velocity. Do not force a
        # hidden stop in 3D mode when advisory-only mode is selected.
        self.guard_until = 0.
        self.recheck_until = 0.
        self.guard_epoch = None
        self.guard_stamp = 0.
        self.expired_epoch = None
        if self.require_localization or self.require_initial_localization:
            self.guard_sub = self.create_subscription(String, "/ranger/localization_guard", self._on_guard, 1)
            if self.require_localization:
                self.guard_fault = self.create_publisher(String, "/cmd_vel_arbiter/guard_timeout", 1)

        # (name, topic, priority, max_vx, max_vy, max_wz)
        self.sources = [
            {"name": "safety", "topic": "/cmd_vel/safety", "priority": 100, "max_vx": 0.0, "max_vy": 0.0, "max_wz": 0.0},
            {"name": "teleop", "topic": "/cmd_vel/teleop", "priority": 80, "max_vx": 0.35, "max_vy": 0.10, "max_wz": 1.10},
            {"name": "nav", "topic": "/cmd_vel_nav", "priority": 20, "max_vx": 0.40, "max_vy": 0.10, "max_wz": 1.00},
            {"name": "nav_alt", "topic": "/cmd_vel/nav", "priority": 20, "max_vx": 0.40, "max_vy": 0.10, "max_wz": 1.00},
        ]
        self.sources.sort(key=lambda s: s["priority"], reverse=True)
        self.latest: dict[str, tuple[float, Twist]] = {}

        for src in self.sources:
            self.create_subscription(
                Twist,
                src["topic"],
                lambda msg, n=src["name"]: self._on_cmd(n, msg),
                10,
            )

        self.cmd_pub = self.create_publisher(Twist, self.output_topic, 10)
        self.status_pub = self.create_publisher(String, "/cmd_vel_arbiter/active_source", 10)
        self.create_service(SetBool, "/cmd_vel_arbiter/set_estop", self._on_set_estop)
        self.create_timer(1.0 / self.publish_rate, self._tick)

        self.get_logger().info(
            f"cmd_vel_arbiter 已启动: safety > teleop > nav -> {self.output_topic} ({self.publish_rate:.0f}Hz), "
            f"定位保护={'开启' if self.require_localization else '仅提醒'}"
        )

    def read_zones(self):
        try:
            info = self.zone_path.stat()
            stamp = (info.st_ino, info.st_mtime_ns)
            if stamp == self.zone_stamp:
                return
            data = json.loads(self.zone_path.read_text(encoding="utf8"))
            width, height, res, ox, oy, yaw = data["geometry"]
            zones = []
            for rule in data["rules"]:
                if rule["kind"] != "speed":
                    continue
                x, y = rule["a"]
                u, v = rule["b"]
                speed = float(rule["limit"])
                if not (.03 <= speed <= .4 and res > 0 and
                        all(math.isfinite(t) for t in (x, y, u, v, ox, oy, yaw, res, height))):
                    raise ValueError("区域参数无效")
                # Start limiting half a metre before the base centre enters.
                zones.append((ox, oy, yaw, min(x,u)*res-.5, (max(x,u)+1)*res+.5,
                              (height-max(y,v)-1)*res-.5, (height-min(y,v))*res+.5, speed))
            self.zones, self.zone_stamp, self.zone_error = zones, stamp, False
        except FileNotFoundError:
            self.zones, self.zone_stamp, self.zone_error = [], None, False
        except (ValueError, TypeError, OSError, KeyError, OverflowError) as exc:
            if not self.zone_error:
                self.get_logger().error(f"限速区读取失败，禁止移动：{exc}")
            self.zone_error = True
            self.zone_stamp = None

    def speed_cap(self):
        if self.zone_error:
            return 0.
        if not self.zones:
            return math.inf
        from tf2_ros import TransformException
        pose = None
        try:
            tf = self.buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            if abs(self.get_clock().now().nanoseconds - rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds) < 1_000_000_000:
                pose = (tf.transform.translation.x, tf.transform.translation.y)
        except TransformException:
            pass
        return zone_limit(self.zones, pose)

    def _on_guard(self, msg):
        now = time.monotonic()
        self._navigation_allowed(now)
        try:
            state = json.loads(msg.data)
            if (state.get("session", "amcl") != self.primary_session or
                    (self.primary_session != "amcl" and state.get("ready") and not state.get("primary_active"))):
                raise ValueError
            stamp, epoch = state["stamp"], state["epoch"]
            if (type(epoch) is not int or type(stamp) not in (float, int)
                    or not 0 <= now - stamp < .65):
                raise ValueError
            if (stamp <= self.guard_stamp or
                    (self.guard_epoch is not None and epoch < self.guard_epoch)):
                return
            self.guard_stamp = stamp
            if (self.require_initial_localization and not self.initial_localization_ready):
                confirmed = (state.get("primary_active") is True and state.get("ready") is True
                             and state.get("state") in ("valid", "warning"))
                if confirmed:
                    self.initial_localization_ready = True
                    self.get_logger().info("首次三维车位已确认，解除启动前速度保护")
                else:
                    self.latest.pop("nav", None)
                    self.latest.pop("nav_alt", None)
                    return
            if self.guard_epoch != epoch:
                self.latest.pop("nav", None)
                self.latest.pop("nav_alt", None)
            self.guard_epoch = epoch
            self.guard_until = 0.
            # A hold closes the velocity gate but still needs the guard heartbeat.
            self.recheck_until = stamp + .65 if state.get("state") == "rechecking" else 0.
            if state.get("state") == "lost" or self.count_publishers(self.guard_sub.topic_name) > 1:
                self.expired_epoch = epoch
            if self.require_localization and self.expired_epoch == epoch and state.get("ready"):
                self.guard_fault.publish(String(data=str(epoch)))
            if (state["ready"] is True and state["state"] in ("valid", "warning")
                    and epoch != self.expired_epoch):
                self.guard_until = stamp + .65
        except (KeyError, ValueError, TypeError):
            self.guard_until = 0.
        if self.require_localization and not self.guard_until:
            self.latest.pop("nav", None)
            self.latest.pop("nav_alt", None)

    def _navigation_allowed(self, now):
        if self.require_initial_localization and not self.initial_localization_ready:
            return False
        if not self.require_localization:
            return True
        expiry = self.guard_until or self.recheck_until
        if expiry and now >= expiry:
            self.guard_until = self.recheck_until = 0.
            self.expired_epoch = self.guard_epoch
            self.latest.pop("nav", None)
            self.latest.pop("nav_alt", None)
            self.get_logger().warn("定位监测中断，已禁止自主速度，需重新定位")
        return now < self.guard_until

    def _on_cmd(self, name: str, msg: Twist):
        now = time.monotonic()
        if name in ("nav", "nav_alt") and not self._navigation_allowed(now):
            return
        self.latest[name] = (now, msg)

    def _on_set_estop(self, request: SetBool.Request, response: SetBool.Response):
        if self.estop_latched and not request.data:
            # 解除时只允许后续新指令参与仲裁，避免沿用锁定期间的缓存。
            self.latest.clear()
        self.estop_latched = bool(request.data)
        if self.estop_latched:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn(f"软件急停已激活：已锁定 {self.output_topic} 输出为 0！")
            response.message = "Software E-Stop ENGAGED"
        else:
            self.get_logger().info("软件急停已解除。")
            response.message = "Software E-Stop RELEASED"
        response.success = True
        return response

    def _tick(self):
        now = time.monotonic()
        self._navigation_allowed(now)
        out = Twist()
        active = "idle"

        if self.estop_latched:
            active = "estop_latched"
        else:
            for src in self.sources:
                rec = self.latest.get(src["name"])
                if rec is None:
                    continue
                ts, msg = rec
                if (now - ts) <= self.timeout_sec:
                    active = src["name"]
                    out.linear.x = clamp(msg.linear.x, src["max_vx"])
                    out.linear.y = clamp(msg.linear.y, src["max_vy"])
                    out.angular.z = clamp(msg.angular.z, src["max_wz"])
                    limit = self.speed_cap()
                    speed = math.hypot(out.linear.x, out.linear.y)
                    if limit == 0:
                        out = Twist()
                    elif speed > limit:
                        out.linear.x *= limit / speed
                        out.linear.y *= limit / speed
                    break

        if active != self.last_source:
            previous = self.last_source
            self.get_logger().info(f"速度控制权切换: {previous} -> {active}")
            # Nav2 的速度平滑器已经限制了加速度。不要在普通的
            # nav↔idle 短暂切换中再插入一帧零速度，否则控制器掉一帧
            # 就会被放大成肉眼可见的顿挫。安全源切入或退出时仍先发零。
            if active in ("safety", "estop_latched") or previous in ("safety", "estop_latched"):
                self.cmd_pub.publish(Twist())
            self.last_source = active
        self.cmd_pub.publish(out)

        status_msg = String()
        status_msg.data = active
        self.status_pub.publish(status_msg)


def main():
    # Keep the ROS context alive through the final stop message.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CmdVelArbiter()
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True
        node.estop_latched = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.02)
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
