"""Run on Humble with a private loopback ROS domain and synthetic indoor points."""
import os
os.environ.update(ROS_DOMAIN_ID="184", ROS_LOCALHOST_ONLY="1", QT_QPA_PLATFORM="offscreen",
                  OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="2")
import math
from pathlib import Path
import sys
import tempfile
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
from PyQt5.QtWidgets import QApplication
from PyQt5.QtTest import QTest
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from shadow_panel import ShadowPanel


def fixture(folder):
    rng = np.random.default_rng(37)
    walls = []
    for x, y, dx, dy in [(-4, -3, 8, 0), (-4, -3, 0, 7), (4, -3, 0, 7),
                         (-4, 4, 8, 0), (-1, 1, 0, 2), (1, .7, 2, 0), (1, -2, 0, .9)]:
        walls.append(rng.uniform([x, y, -.25], [x+dx, y+dy, 2.2], size=(2000, 3)))
    walls.append(rng.uniform([-4, -3, 3.5], [4, 4, 3.5], size=(4000, 3)))
    cloud = np.concatenate(walls).astype("<f4")
    header = f"""FIELDS x y z
SIZE 4 4 4
TYPE F F F
COUNT 1 1 1
POINTS {len(cloud)}
DATA binary
""".encode()
    (folder/"scans.pcd").write_bytes(header + cloud.tobytes())
    return cloud[::2].copy()


def tf(parent, child, stamp, x, z=0., angle=0.):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
    t.transform.translation.x = float(x)
    t.transform.translation.z = float(z)
    t.transform.rotation.z = math.sin(angle/2)
    t.transform.rotation.w = math.cos(angle/2)
    return t


def run(tmp):
    app = QApplication([])
    panel = ShadowPanel()
    panel.resize(895, 435)
    panel.show()
    cloud = fixture(tmp)
    panel.load_room(tmp)
    node = rclpy.create_node("synthetic_3d_test")
    pub = node.create_publisher(PointCloud2, "/livox/lidar", 5)
    static = StaticTransformBroadcaster(node)
    transforms = TransformBroadcaster(node)
    static.sendTransform(tf("base_link", "livox_frame", node.get_clock().now().to_msg(), .25, .35))
    msg = PointCloud2()
    msg.header.frame_id = "livox_frame"
    msg.height, msg.width, msg.point_step = 1, len(cloud), 26
    msg.row_step = msg.width*msg.point_step
    msg.fields = [PointField(name=k, offset=i*4, datatype=7, count=1) for i,k in enumerate("xyz")]
    msg.fields.append(PointField(name="timestamp", offset=18, datatype=8, count=1))
    data = np.zeros(len(cloud), dtype=dict(names=["xyz","ns"], formats=[("<f4",3),"<f8"],
                                          offsets=[0,18], itemsize=26))
    panel.run.click()
    try:
        start = time.monotonic()
        previous = ""
        first = None
        while time.monotonic()-start < 16:
            stamp = node.get_clock().now()
            msg.header.stamp = stamp.to_msg()
            angle = 0. if first is None else min(math.tau, (time.monotonic()-first)*1.25)
            transforms.sendTransform([tf("map","odom",msg.header.stamp,2.),
                                      tf("odom","base_link",msg.header.stamp,-.25,angle=angle)])
            # Rotate a stationary scanner rig around the base centre.
            c, s = math.cos(angle), math.sin(angle)
            data["xyz"] = (cloud+[.25,0,0]) @ np.array([[c,-s,0],[s,c,0],[0,0,1]]) - [.25,0,0]
            data["ns"] = stamp.nanoseconds + np.linspace(0, 1e6, len(cloud))
            msg.data = data.tobytes()
            pub.publish(msg)
            QTest.qWait(80)
            rclpy.spin_once(node, timeout_sec=0)
            if panel.state.text() != previous:
                previous = panel.state.text()
                print(previous, flush=True)
            assert panel.proc is not None, previous
            if panel.view.pose and first is None:
                first = time.monotonic()
            if first and time.monotonic()-first > 5.7 and panel.view.pose:
                break
        assert panel.view.pose is not None, previous
        rows = [r for r in panel.records if r[1]=="tracking"]
        assert len(rows) > 15 and any(r[12] for r in rows)
        assert all(r[10] is not None and abs(r[10]-2) < .08 and r[11] < 3 for r in rows), rows[-1]
        assert any(abs(r[6]) > 3 for r in rows)
        assert all(r[1] == "tracking" for r in list(panel.records)[2:])
        print("tracked", len(rows), "max angular difference", max(r[11] for r in rows))
        panel.grab().save(str(tmp/"test.png"))
        QTest.qWait(2100)
        assert panel.view.pose is None and panel.view.scan is None
        print(panel.state.text(), flush=True)
        worker = panel.proc
        panel.run.click()
        assert panel.proc is None
        assert worker.waitForFinished(1500)
    finally:
        panel.stop()
        panel.close()
        node.destroy_node()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as folder:
        os.environ["ROS_LOG_DIR"] = folder
        rclpy.init()
        try:
            run(Path(folder))
        finally:
            rclpy.shutdown()
