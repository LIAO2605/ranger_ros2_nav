#!/usr/bin/env python3
"""
ROS 2 轨迹回放节点：
  - 读取 ~/maps/recorded_path.json
  - 发布 /recorded_path (nav_msgs/Path) 供 RViz2 显示
  - 通过 Nav2 NavigateThroughPoses 沿录制轨迹平滑巡航（保留实时激光避障）
"""
import argparse
import json
import math
import os
import signal
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose


def yaw_to_quat(yaw: float):
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


class PathPlayer(Node):
    def __init__(self):
        super().__init__("path_player")
        self.poses_client = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.pose_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.path_pub = self.create_publisher(Path, "/recorded_path", 10)
        self._goal_handle = None

    def cancel_active_goal(self):
        if self._goal_handle is not None:
            self.get_logger().warn("收到停止信号，正在取消当前轨迹回放...")
            try:
                fut = self._goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
            except Exception:
                pass

    def play(self, path_file: str, reverse: bool = False) -> bool:
        if not os.path.exists(path_file):
            self.get_logger().error(f"未找到录制轨迹文件: {path_file}，请先点击「轨迹录制」！")
            return False

        with open(path_file, "r", encoding="utf-8") as f:
            data = json.load(f)
        pts = data.get("points", [])
        frame_id = data.get("frame_id", "map")
        if not pts:
            self.get_logger().error("轨迹文件为空，请先录制至少 1 个路点！")
            return False

        if reverse:
            pts = list(reversed(pts))

        now = self.get_clock().now().to_msg()
        poses: list[PoseStamped] = []
        for pt in pts:
            ps = PoseStamped()
            ps.header.frame_id = frame_id
            ps.header.stamp = now
            ps.pose.position.x = float(pt["x"])
            ps.pose.position.y = float(pt["y"])
            qx, qy, qz, qw = yaw_to_quat(float(pt.get("yaw", 0.0)))
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            poses.append(ps)

        path_msg = Path()
        path_msg.header.frame_id = frame_id
        path_msg.header.stamp = now
        path_msg.poses = poses
        self.path_pub.publish(path_msg)

        self.get_logger().info(f"准备沿录制轨迹巡航，共 {len(poses)} 个路点 (reverse={reverse})...")

        if len(poses) == 1:
            if not self.pose_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("Nav2 navigate_to_pose 未就绪，请先启动 Nav2 并用 2D Pose Estimate 定位！")
                return False
            goal = NavigateToPose.Goal()
            goal.pose = poses[0]
            client = self.pose_client
        else:
            if not self.poses_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("Nav2 navigate_through_poses 未就绪，请先启动 Nav2 并用 2D Pose Estimate 定位！")
                return False
            goal = NavigateThroughPoses.Goal()
            goal.poses = poses
            client = self.poses_client

        send_fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=10.0)
        handle = send_fut.result()
        if not handle or not handle.accepted:
            self.get_logger().error("Nav2 拒绝了轨迹回放请求")
            return False

        self._goal_handle = handle
        self.get_logger().info("轨迹回放已启动，正在沿设定路径移动...")
        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        res = res_fut.result()
        self._goal_handle = None
        if res and res.status == 4:
            self.get_logger().info("轨迹回放完成，已到达终点！")
            return True
        self.get_logger().warn(f"轨迹回放未正常完成 (status={res.status if res else 'None'})")
        return False


def main():
    parser = argparse.ArgumentParser(description="回放已录制的自定义导航轨迹")
    parser.add_argument("--input", default=os.path.expanduser("~/maps/recorded_path.json"))
    parser.add_argument("--reverse", action="store_true", help="反向回放轨迹（原路返回）")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = PathPlayer()

    def _stop_handler(signum, frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _stop_handler)
    ok = False
    try:
        ok = node.play(args.input, reverse=args.reverse)
    except KeyboardInterrupt:
        node.cancel_active_goal()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
