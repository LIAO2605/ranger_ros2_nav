#!/usr/bin/env python3
"""
ROS 2 Humble 多源速度仲裁节点。
功能：
  - 按优先级仲裁多路速度指令：safety (100) > teleop (80) > nav (20)
  - 每路输入 0.25s 超时自动失效，来源切换或全部超时自动下发 0 速度停车
  - 独立速度上限限幅保护
  - 提供软件急停服务 /cmd_vel_arbiter/set_estop (std_srvs/SetBool)，激活后强制锁死输出 0
"""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool


def clamp(v: float, limit: float) -> float:
    return max(-limit, min(limit, v))


class CmdVelArbiter(Node):
    def __init__(self):
        super().__init__("cmd_vel_arbiter")
        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("timeout_sec", 0.25)

        self.output_topic = self.get_parameter("output_topic").value
        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.timeout_sec = float(self.get_parameter("timeout_sec").value)

        self.estop_latched = False
        self.last_source = "idle"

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
            f"cmd_vel_arbiter 已启动: safety > teleop > nav -> {self.output_topic} ({self.publish_rate:.0f}Hz)"
        )

    def _on_cmd(self, name: str, msg: Twist):
        self.latest[name] = (time.monotonic(), msg)

    def _on_set_estop(self, request: SetBool.Request, response: SetBool.Response):
        self.estop_latched = bool(request.data)
        if self.estop_latched:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn("软件急停已激活：已锁死 /cmd_vel 输出为 0！")
            response.message = "Software E-Stop ENGAGED"
        else:
            self.get_logger().info("软件急停已解除。")
            response.message = "Software E-Stop RELEASED"
        response.success = True
        return response

    def _tick(self):
        now = time.monotonic()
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
                    break

        if active != self.last_source:
            self.get_logger().info(f"速度控制权切换: {self.last_source} -> {active}")
            # 切换来源时先插一帧 0 速度，防止突变
            self.cmd_pub.publish(Twist())
            self.last_source = active
        else:
            self.cmd_pub.publish(out)

        status_msg = String()
        status_msg.data = active
        self.status_pub.publish(status_msg)


def main():
    rclpy.init()
    node = CmdVelArbiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
