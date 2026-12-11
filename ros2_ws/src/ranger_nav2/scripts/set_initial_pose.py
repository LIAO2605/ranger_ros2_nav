#!/usr/bin/env python3
"""
向 AMCL 发布一次精确的初始位姿 (/initialpose)，用于控制台「定位到此点」按钮。
用法：
  ros2 run ranger_nav2 set_initial_pose.py --x 1.0 --y 0.5 --yaw 0.0
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


def main():
    parser = argparse.ArgumentParser(description="向 AMCL 发布 /initialpose")
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--yaw", type=float, default=0.0)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = Node("set_initial_pose_cli")
    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.pose.pose.position.x = args.x
    msg.pose.pose.position.y = args.y
    half = args.yaw * 0.5
    msg.pose.pose.orientation.z = math.sin(half)
    msg.pose.pose.orientation.w = math.cos(half)
    # 合理的初始协方差
    cov = [0.0] * 36
    cov[0] = 0.15
    cov[7] = 0.15
    cov[35] = 0.08
    msg.pose.covariance = cov

    # 连续发 3 帧确保 AMCL 稳定收到
    for _ in range(3):
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.1)

    node.get_logger().info(f"已发布初始位姿 /initialpose: x={args.x:.3f}, y={args.y:.3f}, yaw={math.degrees(args.yaw):.1f}°")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
