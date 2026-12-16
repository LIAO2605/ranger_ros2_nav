"""控制台的 ROS 2 子进程。通过标准输入接收请求，通过标准输出返回逐行 JSON。"""
import json
import os
import select
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


def emit(**fields):
    print(json.dumps(dict(fields, stamp=time.monotonic())), flush=True)


class EstopClient(Node):
    def __init__(self):
        super().__init__("ranger_console_estop")
        self.client = self.create_client(SetBool, "/cmd_vel_arbiter/set_estop")
        self.create_subscription(String, "/cmd_vel_arbiter/active_source", self.on_status, 1)
        self.last_sent = 0.0
        self.next_discovery = time.monotonic() + 1.0
        self.active = None
        self.source = None
        self.pending = None
        self.buffer = b""
        self.create_timer(0.02, self.poll)

    def route_ready(self):
        # A heartbeat alone can come from a stand-alone arbiter using /cmd_vel
        # as its output. Check the console's actual route before starting.
        status = self.get_publishers_info_by_topic("/cmd_vel_arbiter/active_source")
        output = self.get_publishers_info_by_topic("/cmd_vel/arbitrated")
        inputs = self.get_subscriptions_info_by_topic("/cmd_vel")
        return (len(status) == len(output) == 1
                and status[0].node_name == output[0].node_name == "cmd_vel_arbiter"
                and status[0].node_namespace == output[0].node_namespace
                and output[0].topic_type == "geometry_msgs/msg/Twist"
                and any(i.node_name == output[0].node_name
                        and i.node_namespace == output[0].node_namespace
                        and i.topic_type == output[0].topic_type for i in inputs)
                and self.client.service_is_ready())

    def base_present(self):
        return any(i.node_name == "ranger_base_node"
                   for i in self.get_subscriptions_info_by_topic("/cmd_vel/arbitrated"))

    def on_status(self, msg):
        if msg.data not in ("idle", "nav", "nav_alt", "teleop", "safety", "estop_latched"):
            return
        active = msg.data == "estop_latched"
        now = time.monotonic()
        if msg.data != self.source or now - self.last_sent >= 0.2:
            self.source = msg.data
            self.active = active
            self.last_sent = now
            emit(active=active, source=msg.data, routed=self.route_ready(), base_present=self.base_present())

    def poll(self):
        now = time.monotonic()
        if now >= self.next_discovery and now - self.last_sent > 1.2:
            # Silence during DDS discovery does not imply it is safe to start
            # another arbiter. Check for the service and both publishers.
            self.next_discovery = now + 0.5
            available = not (self.client.service_is_ready()
                             or self.get_publishers_info_by_topic("/cmd_vel_arbiter/active_source")
                             or self.get_publishers_info_by_topic("/cmd_vel/arbitrated")
                             or self.base_present())
            emit(can_start_arbiter=available)
        if self.pending:
            rid, future, deadline = self.pending
            if future.done():
                self.pending = None
                try:
                    result = future.result()
                    emit(id=rid, success=result.success, message=result.message)
                except Exception as exc:
                    emit(id=rid, success=False, message=str(exc))
            elif time.monotonic() >= deadline:
                self.pending = None
                future.cancel()
                emit(id=rid, success=False, message="仲裁服务响应超时")
        if not select.select([sys.stdin], [], [], 0)[0]:
            return
        chunk = os.read(sys.stdin.fileno(), 4096)
        if not chunk:
            raise SystemExit
        self.buffer += chunk
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            self.request(json.loads(line))

    def request(self, req):
        rid = req["id"]
        if time.monotonic() - req["stamp"] > 0.5:
            emit(id=rid, success=False, message="请求已过期")
        elif not self.client.service_is_ready():
            emit(id=rid, success=False, message="仲裁服务未就绪")
        elif not req["active"] and (self.active is not True or time.monotonic() - self.last_sent > 1):
            emit(id=rid, success=False, message="急停状态已变化，请重新确认")
        else:
            if self.pending:
                self.pending[1].cancel()
            future = self.client.call_async(SetBool.Request(data=req["active"]))
            self.pending = rid, future, time.monotonic() + 1.5


def main():
    rclpy.init()
    node = EstopClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
