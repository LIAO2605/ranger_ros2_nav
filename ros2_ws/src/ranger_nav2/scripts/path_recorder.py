#!/usr/bin/env python3
"""
ROS 2 轨迹录制节点：
  - 以 10Hz 监听 map -> base_link TF
  - 每移动 >= 0.30m 或转向 >= 20° 自动记录一个路点，实时保存到 ~/maps/recorded_path.json
  - 同时发布 /recorded_path (nav_msgs/Path) 便于在 RViz2 中实时预览轨迹
"""
import argparse
import json
import math
import os
import signal

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from tf2_ros import Buffer, TransformListener


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_to_quat(yaw: float):
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def angle_diff(a: float, b: float) -> float:
    d = (a - b + math.pi) % (2.0 * math.pi) - math.pi
    return abs(d)


class PathRecorder(Node):
    def __init__(self, out_file: str, min_dist: float = 0.30, min_yaw_deg: float = 20.0):
        super().__init__("path_recorder")
        self.out_file = out_file
        self.min_dist = min_dist
        self.min_yaw = math.radians(min_yaw_deg)
        self.points: list[dict] = []

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.path_pub = self.create_publisher(Path, "/recorded_path", 10)
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f"开始录制轨迹 -> {self.out_file} (间距 {self.min_dist:.2f}m / 转角 {min_yaw_deg:.0f}°)，请遥控底盘移动..."
        )

    def _save(self):
        os.makedirs(os.path.dirname(self.out_file), exist_ok=True)
        with open(self.out_file, "w", encoding="utf-8") as f:
            json.dump({"frame_id": "map", "points": self.points}, f, indent=2, ensure_ascii=False)

    def _publish_path(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for pt in self.points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = pt["x"]
            ps.pose.position.y = pt["y"]
            qx, qy, qz, qw = yaw_to_quat(pt["yaw"])
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def _tick(self):
        if not self.tf_buffer.can_transform("map", "base_link", Time()):
            return
        tf = self.tf_buffer.lookup_transform("map", "base_link", Time())
        x = round(float(tf.transform.translation.x), 4)
        y = round(float(tf.transform.translation.y), 4)
        q = tf.transform.rotation
        yaw = round(quat_to_yaw(q.x, q.y, q.z, q.w), 4)

        should_add = False
        if not self.points:
            should_add = True
        else:
            last = self.points[-1]
            dist = math.hypot(x - last["x"], y - last["y"])
            dyaw = angle_diff(yaw, last["yaw"])
            if dist >= self.min_dist or dyaw >= self.min_yaw:
                should_add = True

        if should_add:
            self.points.append({"x": x, "y": y, "yaw": yaw})
            self._save()
            self.get_logger().info(f"已录制第 {len(self.points)} 点: x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.0f}°")

        if self.points:
            self._publish_path()


def main():
    parser = argparse.ArgumentParser(description="录制自定义导航轨迹到 JSON")
    parser.add_argument("--output", default=os.path.expanduser("~/maps/recorded_path.json"))
    parser.add_argument("--min-dist", type=float, default=0.30)
    parser.add_argument("--min-yaw-deg", type=float, default=20.0)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = PathRecorder(args.output, args.min_dist, args.min_yaw_deg)

    def _stop_handler(signum, frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _stop_handler)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._save()
        node.get_logger().info(f"轨迹录制结束，共保存 {len(node.points)} 个路点到 {args.output}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
