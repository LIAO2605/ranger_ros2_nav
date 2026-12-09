#!/usr/bin/env python3
"""
上层任务调度 (TCP JSON, 默认端口 12345) <-> ROS 2 Nav2 拓扑/点位导航桥接节点。

JSON 通信协议：
  - {"cmd": 1, "id": <int>, "cid": <int>}
      * 执行期间每 0.5 秒返回 {"cmd": 1, "id": id, "cid": cid, "execute": elapsed} 防止 5s 超时
      * 若 ~/maps/topology.yaml 存在，则自动做 Dijkstra 拓扑最短路径规划，调用 Nav2 NavigateThroughPoses
      * 否则直接从 ~/maps/robot_positions.txt 或 ~/maps/waypoints.json 查点，调用 NavigateToPose
      * 结束后返回 {"cmd": 1, "id": id, "cid": cid, "result": true|false}
  - {"cmd": 2, "x": <float>, "y": <float>, "angle": <float>}
      * 与原版 tcpserver.py 单位完全一致：x/y 为厘米（自动 /100 转米），angle 为角度（转弧度）
      * 执行期间每 0.5 秒返回 {"cmd": 2, "x": ..., "y": ..., "angle": ..., "cid": ..., "execute": elapsed}
      * 结束后返回 {"cmd": 2, "x": ..., "y": ..., "angle": ..., "cid": ..., "result": true|false}
"""
import heapq
import json
import math
import os
import socket
import threading
import time

import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose


def yaw_to_quat(yaw: float):
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


class MobileBaseNav2Bridge(Node):
    def __init__(self):
        super().__init__("mobile_base_nav2_bridge")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 12345)
        self.declare_parameter("maps_dir", os.path.expanduser("~/maps"))

        self.host = self.get_parameter("host").value
        self.port = int(self.get_parameter("port").value)
        self.maps_dir = self.get_parameter("maps_dir").value

        self.nav_pose_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.nav_poses_client = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")

        self._server_thread = threading.Thread(target=self._run_tcp_server, daemon=True)
        self._server_thread.start()
        self.get_logger().info(
            f"MobileBase Nav2 Bridge 已启动: tcp://{self.host}:{self.port} | 地图目录: {self.maps_dir}"
        )

    def _make_pose(self, frame_id: str, x: float, y: float, yaw: float) -> PoseStamped:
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

    def _load_topology_path(self, start_id: int, goal_id: int):
        topo_path = os.path.join(self.maps_dir, "topology.yaml")
        if not os.path.exists(topo_path):
            return None
        try:
            with open(topo_path, "r", encoding="utf-8") as f:
                topo = yaml.safe_load(f) or {}
        except Exception as exc:
            self.get_logger().warn(f"读取 topology.yaml 失败，回退直接点位导航: {exc}")
            return None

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
            self.get_logger().warn(f"拓扑图中无 {start_id}->{goal_id} 通路，回退单点导航")
            return [nodes[goal_id]]

        path_ids = []
        cur = goal_id
        while cur != start_id:
            path_ids.append(cur)
            cur = prev[cur]
        path_ids.reverse()
        return [nodes[nid] for nid in path_ids]

    def _lookup_single_waypoint(self, target_id: int, current_id: int):
        # 1. 优先查 robot_positions.txt (按行号 ID 索引)
        pos_file = os.path.join(self.maps_dir, "robot_positions.txt")
        if os.path.exists(pos_file):
            with open(pos_file, "r", encoding="utf-8") as f:
                lines = [ln.strip() for ln in f if ln.strip()]
            if 0 <= target_id < len(lines):
                parts = lines[target_id].split()
                if len(parts) >= 6:
                    return {"x": float(parts[0]), "y": float(parts[1]), "yaw": float(parts[5])}

        # 2. 回退查 waypoints.json
        wp_file = os.path.join(self.maps_dir, "waypoints.json")
        if os.path.exists(wp_file):
            with open(wp_file, "r", encoding="utf-8") as f:
                wps = json.load(f)
            return wps.get(f"{target_id}:{current_id}") or wps.get(str(target_id))
        return None

    def _send_nav_poses(self, poses: list[PoseStamped]) -> bool:
        if len(poses) == 1:
            if not self.nav_pose_client.wait_for_server(timeout_sec=3.0):
                self.get_logger().error("Nav2 navigate_to_pose action server 未就绪")
                return False
            goal = NavigateToPose.Goal()
            goal.pose = poses[0]
            client = self.nav_pose_client
        else:
            if not self.nav_poses_client.wait_for_server(timeout_sec=3.0):
                self.get_logger().error("Nav2 navigate_through_poses action server 未就绪")
                return False
            goal = NavigateThroughPoses.Goal()
            goal.poses = poses
            client = self.nav_poses_client

        done_event = threading.Event()
        result_holder = {"ok": False}

        def _on_result(fut):
            try:
                res = fut.result()
                result_holder["ok"] = (res.status == 4)  # STATUS_SUCCEEDED
            except Exception as exc:
                self.get_logger().error(f"Nav2 执行异常: {exc}")
            finally:
                done_event.set()

        def _on_goal_response(fut):
            handle = fut.result()
            if not handle or not handle.accepted:
                self.get_logger().error("Nav2 拒绝了目标点")
                done_event.set()
                return
            handle.get_result_async().add_done_callback(_on_result)

        client.send_goal_async(goal).add_done_callback(_on_goal_response)
        done_event.wait(timeout=180.0)
        return result_holder["ok"]

    def _run_with_heartbeat(self, conn: socket.socket, send_lock: threading.Lock, base_fields: dict, work_fn):
        start_time = time.monotonic()
        result_holder = {"ok": False}

        def _worker():
            result_holder["ok"] = bool(work_fn())

        t = threading.Thread(target=_worker, daemon=True)
        t.start()

        while t.is_alive():
            elapsed = int(time.monotonic() - start_time)
            hb = dict(base_fields, execute=elapsed)
            try:
                with send_lock:
                    conn.sendall(json.dumps(hb, separators=(",", ":")).encode("utf-8"))
            except OSError:
                break
            time.sleep(0.5)

        final_resp = dict(base_fields, result=result_holder["ok"])
        try:
            with send_lock:
                conn.sendall(json.dumps(final_resp, separators=(",", ":")).encode("utf-8"))
        except OSError:
            pass

    def _handle_command(self, conn: socket.socket, send_lock: threading.Lock, msg: dict):
        cmd = msg.get("cmd")
        if cmd == 1:
            target_id = int(msg.get("id", 0))
            current_id = int(msg.get("cid", 0))
            base = {"cmd": 1, "id": target_id, "cid": current_id}

            def _do_nav():
                path_nodes = self._load_topology_path(current_id, target_id)
                if path_nodes:
                    self.get_logger().info(
                        f"拓扑导航 {current_id} -> {target_id}，经过 {len(path_nodes)} 个路点"
                    )
                    poses = [
                        self._make_pose("map", n["x"], n["y"], n.get("yaw", 0.0))
                        for n in path_nodes
                    ]
                    return self._send_nav_poses(poses)
                wp = self._lookup_single_waypoint(target_id, current_id)
                if not wp:
                    self.get_logger().warn(f"未找到点位 id={target_id}, cid={current_id}")
                    return False
                self.get_logger().info(f"单点导航 -> ID={target_id} ({wp['x']}, {wp['y']})")
                return self._send_nav_poses([self._make_pose("map", wp["x"], wp["y"], wp.get("yaw", 0.0))])

            threading.Thread(
                target=self._run_with_heartbeat,
                args=(conn, send_lock, base, _do_nav),
                daemon=True,
            ).start()
            return

        if cmd == 2:
            # x/y 单位为厘米 (/100 转米)，angle 为角度
            raw_x = float(msg.get("x", 0.0))
            raw_y = float(msg.get("y", msg.get("id", 0.0)))
            raw_angle = float(msg.get("angle", msg.get("angel", 0.0)))
            cid = msg.get("cid", 0)
            base = {"cmd": 2, "x": raw_x, "y": raw_y, "angle": raw_angle, "cid": cid}

            def _do_relative():
                dx = raw_x / 100.0
                dy = raw_y / 100.0
                dyaw = math.radians(raw_angle)
                self.get_logger().info(f"相对微调: dx={dx:.3f}m, dy={dy:.3f}m, dyaw={raw_angle:.1f}°")
                return self._send_nav_poses([self._make_pose("base_link", dx, dy, dyaw)])

            threading.Thread(
                target=self._run_with_heartbeat,
                args=(conn, send_lock, base, _do_relative),
                daemon=True,
            ).start()
            return

        with send_lock:
            conn.sendall(json.dumps({"cmd": cmd, "result": False}, separators=(",", ":")).encode("utf-8"))

    def _handle_client(self, conn: socket.socket, addr):
        self.get_logger().info(f"TCP 客户端已连接: {addr}")
        send_lock = threading.Lock()
        buf = ""
        decoder = json.JSONDecoder()
        try:
            while rclpy.ok():
                data = conn.recv(4096)
                if not data:
                    break
                buf += data.decode("utf-8")
                while True:
                    s = buf.lstrip()
                    if not s:
                        buf = ""
                        break
                    try:
                        obj, end = decoder.raw_decode(s)
                    except json.JSONDecodeError:
                        break
                    buf = s[end:]
                    self._handle_command(conn, send_lock, obj)
        except Exception as exc:
            self.get_logger().warn(f"TCP 客户端断开 {addr}: {exc}")
        finally:
            conn.close()

    def _run_tcp_server(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(5)
        while rclpy.ok():
            try:
                conn, addr = srv.accept()
                threading.Thread(target=self._handle_client, args=(conn, addr), daemon=True).start()
            except Exception:
                break


def main():
    rclpy.init()
    node = MobileBaseNav2Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
