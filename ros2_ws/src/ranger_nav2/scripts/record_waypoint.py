#!/usr/bin/env python3
"""
ROS 2 一键记录当前机器人位姿 (map -> base_link，回退 odom -> base_link)。
同步追加写入 ~/maps/robot_positions.txt (兼容 build_topology.py) 与 ~/maps/waypoints.json。
"""
import argparse
import json
import math
import os
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def quat_to_rpy(x: float, y: float, z: float, w: float):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__("record_waypoint")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def lookup_pose(self, timeout_sec: float = 3.0):
        for parent, child in [("map", "base_link"), ("odom", "base_link"), ("camera_init", "body")]:
            end_t = self.get_clock().now() + Duration(seconds=timeout_sec)
            while rclpy.ok() and self.get_clock().now() < end_t:
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.tf_buffer.can_transform(parent, child, Time()):
                    tf = self.tf_buffer.lookup_transform(parent, child, Time())
                    t = tf.transform.translation
                    q = tf.transform.rotation
                    r, p, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
                    return parent, t.x, t.y, t.z, r, p, yaw
        return None


def main():
    parser = argparse.ArgumentParser(description="记录当前机器人位姿到 ~/maps/robot_positions.txt 和 waypoints.json")
    parser.add_argument("--maps-dir", default=os.path.expanduser("~/maps"))
    parser.add_argument("--label", default="", help="可选点位备注名称")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = WaypointRecorder()
    try:
        res = node.lookup_pose(timeout_sec=2.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if res is None:
        print("错误：未找到有效 TF（map->base_link / odom->base_link / camera_init->body），请先启动定位或建图。", file=sys.stderr)
        sys.exit(1)

    frame, x, y, z, roll, pitch, yaw = res
    os.makedirs(args.maps_dir, exist_ok=True)
    pos_file = os.path.join(args.maps_dir, "robot_positions.txt")
    wp_file = os.path.join(args.maps_dir, "waypoints.json")

    existing_lines = []
    if os.path.exists(pos_file):
        with open(pos_file, "r", encoding="utf-8") as f:
            existing_lines = [ln.strip() for ln in f if ln.strip()]

    new_id = len(existing_lines)
    label_suffix = f" {args.label}" if args.label else ""
    line = f"{x:.4f} {y:.4f} {z:.4f} {roll:.4f} {pitch:.4f} {yaw:.4f}{label_suffix}"
    with open(pos_file, "a", encoding="utf-8") as f:
        f.write(line + "\n")

    waypoints = {}
    if os.path.exists(wp_file):
        try:
            with open(wp_file, "r", encoding="utf-8") as f:
                waypoints = json.load(f)
        except Exception:
            waypoints = {}

    waypoints[str(new_id)] = {"x": round(x, 4), "y": round(y, 4), "yaw": round(yaw, 4), "label": args.label}
    with open(wp_file, "w", encoding="utf-8") as f:
        json.dump(waypoints, f, indent=2, ensure_ascii=False)

    print(f"已记录点位 ID={new_id} (frame={frame}): x={x:.3f}, y={y:.3f}, yaw={math.degrees(yaw):.1f}° {args.label}")
    print(f"已更新: {pos_file} 与 {wp_file}")


if __name__ == "__main__":
    main()
