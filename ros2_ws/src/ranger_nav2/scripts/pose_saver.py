#!/usr/bin/env python3
"""
定时监听 /amcl_pose，将当前房间内机器人的最新定位位姿保存到 <maps_dir>/last_pose.json，
供控制台「恢复上次位置」按钮一键恢复（不影响手动重新选点或 2D Pose Estimate）。
"""
import argparse
import json
import math
import os
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class PoseSaver(Node):
    def __init__(self, out_file: str, interval_sec: float = 3.0, require_match=False):
        super().__init__("pose_saver")
        self.out_file = out_file
        self.interval_sec = interval_sec
        self.last_save = 0.0
        self.valid_until = 0.0 if require_match else math.inf
        if require_match:
            self.create_subscription(String, "/ranger/localization_guard", self._on_guard, 1)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, 10)
        self.get_logger().info(f"pose_saver 已启动，将定时保存 /amcl_pose 到 {self.out_file}")

    def _on_guard(self, msg):
        self.valid_until = 0.0
        try:
            report = json.loads(msg.data)
            if (report["ready"] is True and report["state"] == "valid"
                    and 0 <= time.monotonic() - report["stamp"] < .65):
                self.valid_until = report["stamp"] + .65
        except (KeyError, TypeError, ValueError):
            return

    def _on_pose(self, msg: PoseWithCovarianceStamped):
        now = time.monotonic()
        if now >= self.valid_until or (now - self.last_save) < self.interval_sec:
            return
        self.last_save = now
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        data = {
            "x": round(float(p.x), 4),
            "y": round(float(p.y), 4),
            "yaw": round(float(yaw), 4),
            "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        try:
            real_dir = os.path.dirname(os.path.realpath(self.out_file))
            os.makedirs(real_dir, exist_ok=True)
            with open(self.out_file, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2, ensure_ascii=False)
        except Exception as exc:
            self.get_logger().warn(f"保存 last_pose.json 失败: {exc}")


def main():
    parser = argparse.ArgumentParser(description="定时保存 /amcl_pose 到 last_pose.json")
    parser.add_argument("--output", default=os.path.expanduser("~/maps/current/last_pose.json"))
    parser.add_argument("--interval", type=float, default=3.0)
    parser.add_argument("--require-match", action="store_true", help="仅在雷达与地图匹配时记录")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = PoseSaver(args.output, args.interval, args.require_match)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
