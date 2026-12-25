"""ROS cloud matcher. Only publishes measurements in explicit primary sessions. Outputs newline-delimited JSON to the parent UI."""
import argparse
import base64
from collections import deque
import math
import json
import os
from pathlib import Path
import sys
import time

if __name__ == "__main__":
    # Keep the launcher limit in effect.  The matcher runs beside Nav2, so
    # letting its BLAS/OpenMP workers expand can starve the 20 Hz controller.
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "1")

import numpy as np


def send(**event):
    print(json.dumps(event, allow_nan=False, ensure_ascii=False), flush=True)


def encode(points):
    return base64.b64encode(points.astype("<f4").tobytes()).decode("ascii")


def unpack(msg):
    """Respect row padding, packed Livox fields and absolute point times in ns."""
    fields = {f.name: f for f in msg.fields}
    if (msg.width*msg.height < 1 or msg.width*msg.height > 500_000
            or msg.point_step < 12 or msg.row_step < msg.point_step*msg.width
            or len(msg.data) != msg.row_step*msg.height
            or any(k not in fields or fields[k].datatype != 7 or fields[k].count != 1
                   for k in ("x", "y", "z"))):
        raise ValueError("需要含 XYZ float32 的导航雷达点云")
    endian = ">" if msg.is_bigendian else "<"
    def column(key, fmt):
        field = fields[key]
        if field.offset + int(fmt[-1]) > msg.point_step:
            raise ValueError("点云字段越界")
        return np.ndarray((msg.height, msg.width), dtype=endian+fmt, buffer=msg.data,
                          offset=field.offset, strides=(msg.row_step, msg.point_step)).ravel()
    points = np.column_stack([column(k, "f4") for k in "xyz"]).astype(float)
    offsets = None
    if "timestamp" in fields and fields["timestamp"].datatype == 8:
        header = msg.header.stamp
        raw = column("timestamp", "f8") - (header.sec*10**9 + header.nanosec)
        if np.isfinite(raw).all() and raw.min() >= -1024 and 0 < raw.max() <= 200_000_000:
            offsets = np.maximum(raw, 0)
    return points, offsets


def matrix(tf):
    from scipy.spatial.transform import Rotation
    q, p = tf.rotation, tf.translation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [p.x, p.y, p.z]
    if not np.isfinite(T).all():
        raise ValueError("TF 含无效坐标")
    return T


def imu_motion(first, last, imu, start_ns, end_ns):
    """Use synchronized gyro Z to refine intra-scan yaw. Keep wheel translation.

    A discontinuous, out-of-range or inconsistent gyro falls back to wheels.
    The returned end pose is used only to deskew this scan, never as odom TF.
    """
    if end_ns <= start_ns or not imu:
        return last, False
    times, rates = np.asarray(imu, dtype=float).T
    times = (times - start_ns)*1e-9
    dt = (end_ns-start_ns)*1e-9
    if not (times[0] <= 0 and times[-1] >= dt and 0 < dt <= .2):
        return last, False
    a = max(0, np.searchsorted(times, 0)-1)
    b = np.searchsorted(times, dt)+1
    t, w = times[a:b], rates[a:b]
    if (len(t) < 4 or not np.all((np.diff(t) > 0) & (np.diff(t) < .03))
            or not np.all(np.abs(w) < 3.)):
        return last, False
    bins = np.concatenate(([0.], t[(t > 0) & (t < dt)], [dt]))
    gyro = float(np.trapz(np.interp(bins, t, w), bins))
    relative = first[:3, :3].T @ last[:3, :3]
    wheel = math.atan2(relative[1, 0], relative[0, 0])
    if abs(gyro-wheel) > .045 or abs(gyro) < .001:
        return last, False
    adjust = .7*(gyro-wheel)
    c, s = math.cos(adjust), math.sin(adjust)
    result = last.copy()
    result[:3,:3] = last[:3,:3] @ np.array([[c,-s,0],[s,c,0],[0,0,1]])
    return result, True


def run(path, source, matcher, session):
    import rclpy
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, Imu
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener
    from localization3d import deskew, planar, delta

    rclpy.init(args=[])
    node = rclpy.create_node("ranger_3d_observer", enable_rosout=False, start_parameter_services=False)
    pending = deque(maxlen=6)
    gyro = deque(maxlen=500)
    report = None
    search_ns = restart_after = 0
    distinct = False

    def on_guard(msg):
        # A latched interruption requires a new global search. Never reset a
        # live tracker during the short hold or on an old session's request.
        nonlocal restart_after
        try:
            event = json.loads(msg.data)
            if (event.get("session") == session and event.get("state") == "lost"
                    and event.get("primary_active") is False
                    and 0 <= time.monotonic()-event["stamp"] < .5
                    and type(event.get("search_after")) is int):
                restart_after = max(restart_after, event["search_after"])
        except (ValueError, TypeError, KeyError, AttributeError):
            return

    if session:
        report = node.create_publisher(String, "/ranger/primary/"+session+"/match", 3)
        node.create_subscription(String, "/ranger/localization_guard", on_guard, 1)
        node.create_subscription(Imu, "/livox/imu", lambda m: gyro.append(
            (Time.from_msg(m.header.stamp).nanoseconds, m.angular_velocity.z)), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, "/livox/lidar", pending.append, qos_profile_sensor_data)
    tf = Buffer()
    listener = TransformListener(tf, node, spin_thread=True)

    def lookup(parent, child, ns, tolerance_ns=250_000_000):
        """Look up a transform at a sensor stamp, with a bounded fresh fallback.

        The Mid-360 and the wheel odometry are published by different DDS
        paths.  A perfectly equal timestamp is therefore not guaranteed even
        when both messages describe the same short interval.  Falling back to
        the newest transform is safe here only when it is close to the scan
        stamp.  Keeping the bound explicit prevents an old odometry sample
        from being accepted as a localization measurement.
        """
        try:
            return matrix(tf.lookup_transform(parent, child, Time(nanoseconds=ns)).transform)
        except TransformException:
            try:
                latest = tf.lookup_transform(parent, child, Time())
                latest_ns = Time.from_msg(latest.header.stamp).nanoseconds
                if latest_ns and abs(latest_ns - ns) <= tolerance_ns:
                    return matrix(latest.transform)
            except TransformException:
                pass
            return None

    last_ns = 0
    last_good = last_notice = retry = 0.
    try:
        while rclpy.ok():
            time.sleep(.05)
            now = time.monotonic()
            if now < retry:
                continue
            current = path.stat()
            if current.st_mtime_ns != source.st_mtime_ns or current.st_ino != source.st_ino:
                raise ValueError("地图已更新，请重新启动对照")
            now_ns = node.get_clock().now().nanoseconds
            missing = "等待 /livox/lidar，请确认已启动导航雷达"
            for msg in reversed(pending.copy()):
                ns = Time.from_msg(msg.header.stamp).nanoseconds
                if ns <= last_ns:
                    continue
                age = (now_ns-ns)*1e-9
                if not 0 <= age <= .60:
                    missing = "雷达数据过期或时间不同步"
                    continue
                if msg.header.frame_id != "livox_frame":
                    missing = "需要导航雷达坐标系 livox_frame"
                    continue
                mount = lookup("base_link", "livox_frame", ns)
                if mount is None:
                    missing = "等待雷达安装 TF，请确认已启动 Nav2"
                    continue
                odom = lookup("odom", "base_link", ns)
                if odom is None:
                    missing = "等待同一时刻的底盘里程计 TF"
                    continue
                cloud, offsets = unpack(msg)
                finish = None
                if offsets is not None:
                    finish = lookup("odom", "base_link", ns+round(offsets.max()))
                    if finish is None and age < .26:
                        continue
                baseline = lookup("map", "base_link", ns)
                break
            else:
                if now-last_good > 1 and now-last_notice > 1:
                    matcher.reset()
                    send(state="waiting", message=missing)
                    last_notice = now
                continue

            last_ns = ns
            if restart_after and search_ns <= restart_after < ns:
                matcher.reset()
            if matcher.pose is None:
                search_ns = 0
                send(state="searching", message="正在当前地图搜索位置和朝向")
            compensated = finish is not None
            inertial = False
            if compensated:
                end, inertial = imu_motion(odom, finish, gyro.copy(), ns, ns+round(offsets.max()))
                cloud = deskew(cloud, offsets, odom @ mount, end @ mount)
            try:
                event = matcher.match(cloud, ns*1e-9, odom @ mount)
            except ValueError as exc:
                matcher.reset()
                event = dict(state="lost", message=str(exc))
            if event.get("global_search") and event["state"] == "checking":
                search_ns = ns
                distinct = (event["margin"] >= .10 and event["score"] >= .90 and event["median"] <= .065)
            if event["state"] == "lost":
                retry = time.monotonic() + 1.5
            if event["state"] == "tracking":
                if node.get_clock().now().nanoseconds - ns > 800_000_000:
                    matcher.reset()
                    send(state="waiting", message="处理超时，已丢弃过期结果")
                    continue
                pose = planar(event.pop("transform") @ np.linalg.inv(mount))
                event.update(pose=pose, scan=encode(event.pop("cloud")))
                if baseline is not None:
                    event["navigation" if session else "amcl"] = planar(baseline)
                    event["difference"] = delta(pose, planar(baseline))
            if report:
                report.publish(String(data=json.dumps(dict(
                    stamp=ns, state=event["state"], pose=event.get("pose"),
                    score=event.get("score"), median=event.get("median"),
                    search_ns=search_ns, distinct=bool(search_ns and distinct), points=event.get("points", 0),
                    reason=event.get("message", "")), allow_nan=False, ensure_ascii=False)))
            send(**event, stamp=ns, compensated=compensated, inertial=inertial,
                 elapsed_ms=round((time.monotonic()-now)*1000))
            last_good = time.monotonic()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        listener.dedicated_listener_thread.join(timeout=1)
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--primary-session")
    args = parser.parse_args()
    from localization3d import Matcher
    source = args.map.stat()
    matcher = Matcher(args.map)
    send(state="map", cloud=encode(matcher.preview()), total=len(matcher.target))
    if not args.preview:
        run(args.map, source, matcher, args.primary_session)


if __name__ == "__main__":
    try:
        main()
    except ImportError as exc:
        send(state="error", message=f"缺少依赖，请检查 ROS 和三维定位安装：{exc}")
        sys.exit(1)
    except Exception as exc:
        send(state="error", message=f"三维对照停止：{exc}")
        sys.exit(1)
