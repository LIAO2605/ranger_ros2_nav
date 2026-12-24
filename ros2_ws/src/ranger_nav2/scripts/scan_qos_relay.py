#!/usr/bin/env python3
"""将 pointcloud_to_laserscan 的 BEST_EFFORT /scan_raw 转发为 RELIABLE /scan，同时兼容 AMCL、Costmap 与 RViz2。"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanQosRelay(Node):
    def __init__(self):
        super().__init__("scan_qos_relay")
        pub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(LaserScan, "/scan", pub_qos)
        self.sub = self.create_subscription(
            LaserScan, "/scan_raw", self._cb, qos_profile_sensor_data
        )

    def _cb(self, msg: LaserScan):
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanQosRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
