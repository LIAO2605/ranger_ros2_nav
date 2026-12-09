#!/usr/bin/env python3
"""
单机直连 ROS 2 Nav2 的命令行执行器（无需 TCP 桥接）。
供同机上层任务调度系统直接调用：
  - ros2_nav_cli.py goto --id 1 --cid 0 --maps-dir ~/maps
  - ros2_nav_cli.py relative --x 10 --y 0 --angle 0
  - ros2_nav_cli.py check
退出码：0 表示成功，非 0 表示失败。
"""
import argparse
import heapq
import json
import math
import os
import sys

import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose


def yaw_to_quat(yaw: float):
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


class DirectNav2Client(Node):
    def __init__(self):
        super().__init__("direct_nav2_cli")
        self.pose_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.poses_client = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")

    def make_pose(self, frame_id: str, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(float(yaw))
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def check_server(self, timeout_sec: float = 2.0) -> bool:
        return self.pose_client.wait_for_server(timeout_sec=timeout_sec)

    def execute_poses(self, poses: list[PoseStamped], timeout_sec: float = 180.0) -> bool:
        if len(poses) == 1:
            if not self.pose_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("Nav2 navigate_to_pose 未就绪")
                return False
            goal = NavigateToPose.Goal()
            goal.pose = poses[0]
            client = self.pose_client
        else:
            if not self.poses_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error("Nav2 navigate_through_poses 未就绪")
                return False
            goal = NavigateThroughPoses.Goal()
            goal.poses = poses
            client = self.poses_client

        send_fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=10.0)
        handle = send_fut.result()
        if not handle or not handle.accepted:
            self.get_logger().error("Nav2 拒绝了目标点")
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=timeout_sec)
        res = res_fut.result()
        if not res:
            self.get_logger().error("Nav2 导航超时")
            return False
        return res.status == 4  # GoalStatus.STATUS_SUCCEEDED


def load_topology_path(maps_dir: str, start_id: int, goal_id: int):
    topo_path = os.path.join(maps_dir, "topology.yaml")
    if not os.path.exists(topo_path):
        return None
    with open(topo_path, "r", encoding="utf-8") as f:
        topo = yaml.safe_load(f) or {}

    nodes = {int(n["id"]): n for n in topo.get("nodes", [])}
    if goal_id not in nodes:
        return None
    if start_id not in nodes or start_id == goal_id:
        return [nodes[goal_id]]

    adj: dict[int, list[tuple[int, float]]] = {nid: [] for nid in nodes}
    for edge in topo.get("edges", []):
        if edge.get("blocked", False):
            continue
        u, v = int(edge["from"]), int(edge["to"])
        w = float(edge.get("weight", 1.0))
        if u in adj and v in adj:
            adj[u].append((v, w))
            if edge.get("bidirectional", True):
                adj[v].append((u, w))

    dist = {start_id: 0.0}
    prev: dict[int, int] = {}
    pq = [(0.0, start_id)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == goal_id:
            break
        if d > dist.get(u, float("inf")):
            continue
        for v, w in adj.get(u, []):
            nd = d + w
            if nd < dist.get(v, float("inf")):
                dist[v] = nd
                prev[v] = u
                heapq.heappush(pq, (nd, v))

    if goal_id not in dist:
        return [nodes[goal_id]]

    path_ids = []
    cur = goal_id
    while cur != start_id:
        path_ids.append(cur)
        cur = prev[cur]
    path_ids.reverse()
    return [nodes[nid] for nid in path_ids]


def lookup_single_waypoint(maps_dir: str, target_id: int, current_id: int):
    pos_file = os.path.join(maps_dir, "robot_positions.txt")
    if os.path.exists(pos_file):
        with open(pos_file, "r", encoding="utf-8") as f:
            lines = [ln.strip() for ln in f if ln.strip()]
        if 0 <= target_id < len(lines):
            parts = lines[target_id].split()
            if len(parts) >= 6:
                return {"x": float(parts[0]), "y": float(parts[1]), "yaw": float(parts[5])}

    wp_file = os.path.join(maps_dir, "waypoints.json")
    if os.path.exists(wp_file):
        with open(wp_file, "r", encoding="utf-8") as f:
            wps = json.load(f)
        return wps.get(f"{target_id}:{current_id}") or wps.get(str(target_id))
    return None


def main():
    parser = argparse.ArgumentParser(description="Direct ROS 2 Nav2 CLI executor")
    sub = parser.add_subparsers(dest="action", required=True)

    p_check = sub.add_parser("check")
    p_check.add_argument("--timeout", type=float, default=2.0)

    p_goto = sub.add_parser("goto")
    p_goto.add_argument("--id", type=int, required=True)
    p_goto.add_argument("--cid", type=int, default=0)
    p_goto.add_argument("--maps-dir", default=os.path.expanduser("~/maps"))

    p_rel = sub.add_parser("relative")
    p_rel.add_argument("--x", type=float, default=0.0, help="相对前进距离 (cm)")
    p_rel.add_argument("--y", type=float, default=0.0, help="相对横向距离 (cm)")
    p_rel.add_argument("--angle", type=float, default=0.0, help="相对旋转角度 (deg)")

    args, _ = parser.parse_known_args()
    rclpy.init()
    node = DirectNav2Client()
    ok = False
    try:
        if args.action == "check":
            ok = node.check_server(timeout_sec=args.timeout)
        elif args.action == "goto":
            nodes = load_topology_path(args.maps_dir, args.cid, args.id)
            if nodes:
                poses = [node.make_pose("map", n["x"], n["y"], n.get("yaw", 0.0)) for n in nodes]
                ok = node.execute_poses(poses)
            else:
                wp = lookup_single_waypoint(args.maps_dir, args.id, args.cid)
                if wp:
                    ok = node.execute_poses([node.make_pose("map", wp["x"], wp["y"], wp.get("yaw", 0.0))])
                else:
                    node.get_logger().error(f"未在 {args.maps_dir} 找到点位 id={args.id}")
        elif args.action == "relative":
            dx = args.x / 100.0
            dy = args.y / 100.0
            dyaw = math.radians(args.angle)
            ok = node.execute_poses([node.make_pose("base_link", dx, dy, dyaw)])
    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
