"""Single TF authority for opt-in point-cloud navigation. No AMCL in this mode."""
from collections import deque
import json
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster, TransformException


def relative_transform(position, odom):
    """T_map_odom = T_map_base * inverse(T_odom_base), at the same scan time."""
    theta = math.remainder(position[2]-odom[2], math.tau)
    c, s = math.cos(theta), math.sin(theta)
    return (position[0]-c*odom[0]+s*odom[1], position[1]-s*odom[0]-c*odom[1], theta)


def near(a, b, distance, degrees):
    return (math.dist(a[:2], b[:2]) <= distance and
            abs(math.remainder(a[2]-b[2], math.tau)) <= math.radians(degrees))


def valid_pose(p):
    return (isinstance(p, list) and len(p) == 3 and
            all(type(v) in (float, int) and math.isfinite(v) for v in p))


def predicted_pose(transform, odom):
    x, y, a = transform
    c, s = math.cos(a), math.sin(a)
    return (x+c*odom[0]-s*odom[1], y+s*odom[0]+c*odom[1], a+odom[2])


class PrimaryTracking:
    def __init__(self, guard, session):
        self.guard = guard
        self.session = session
        self.active = False
        self.last_ns = 0
        self.last_seen = 0.
        self.last_tf = None
        self.recheck_enabled = guard.declare_parameter("primary_recheck", False).value is True
        self.auto_enabled = guard.declare_parameter("primary_auto_locate", False).value is True
        self.auto_samples = deque(maxlen=64)
        self.auto_note = "等待全图搜索"
        self.auto_reference = None
        self.search_after = 0
        self.recover_reason = None
        self.anchor = None
        self.deadline = 0.
        self.hold_ns = self.check_scan_ns = 0
        self.reason = ""
        self.verified = deque(maxlen=5)
        self.received_ns = 0
        self.recent = deque(maxlen=48)
        self.sent_stamps = deque(maxlen=150)
        self.conflict = False
        self.tf = TransformBroadcaster(guard)
        # In advisory-only mode, keep the last trusted map-to-odom correction
        # alive while wheel odometry carries the robot through a brief GICP
        # dropout. Auto-pause mode deliberately does not use this fallback.
        self.advisory_timer = guard.create_timer(.05, self.publish_advisory_tf)
        self.pose_pub = guard.create_publisher(PoseWithCovarianceStamped, "/ranger/pose_3d", 5)
        prefix = "/ranger/primary/" + session
        self.matches = guard.create_subscription(String, prefix+"/match", self.receive, 3)
        guard.create_subscription(String, prefix+"/confirm", self.confirm, 1)
        guard.create_subscription(TFMessage, "/tf", self.check_owner, 100)
        guard.create_subscription(TFMessage, "/tf_static", self.check_owner,
                                  QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def check_owner(self, msg):
        for item in msg.transforms:
            if (item.child_frame_id == "odom"
                    and (item.header.frame_id != "map" or
                         Time.from_msg(item.header.stamp).nanoseconds not in self.sent_stamps)):
                self.conflict = True
                self.lose("检测到其他 odom 变换发布者，请停止重复定位节点并重启导航")

    @property
    def rechecking(self):
        return self.anchor is not None

    def deactivate(self, recover_reason=None):
        self.auto_samples.clear()
        self.recover_reason = None
        self.auto_reference = None
        self.search_after = 0
        if recover_reason and self.auto_enabled and (self.guard.state.authorized
                or (self.rechecking and self.was_authorized)):
            self.recover_reason = recover_reason
            self.auto_reference = self.anchor or self.last_tf
            self.search_after = self.last_ns
            self.auto_note = "等待重新搜索三维车位"
        self.active = False
        self.anchor = None
        self.verified.clear()
        self.recent.clear()

    def lose(self, reason):
        self.recent.clear()
        self.auto_samples.clear()
        if self.active or self.conflict:
            self.deactivate()
            self.guard.state.trip(reason)
            self.guard.tick()

    def interrupt(self, reason, now, *, dropout=False):
        """Block output immediately. A retry cannot extend the original deadline."""
        self.recent.clear()
        self.verified.clear()
        self.auto_samples.clear()
        if not self.active:
            return
        if not self.recheck_enabled or now >= self.last_seen + 1.2:
            self.deactivate(reason if dropout and not self.rechecking else None)
            self.guard.state.trip(reason)
        elif not self.rechecking:
            self.anchor = self.last_tf
            self.hold_ns = self.guard.get_clock().now().nanoseconds
            self.deadline = self.last_seen + 1.2
            self.reason = reason
            self.dropout = dropout
            self.was_authorized = self.guard.state.authorized
            self.guard.pending.clear()
        elif not dropout:
            self.dropout = False

    def verify(self, score):
        # Require an independent, fresh 2-D scan from the new TF interval.
        if not self.rechecking or self.guard.state.locked or len(self.verified) < 3:
            return
        now_ns = self.guard.get_clock().now().nanoseconds
        first = self.verified[0]
        if (self.last_ns - first >= 150_000_000 and score is not None
                and score >= self.guard.state.GOOD and self.guard.last_scan >= self.check_scan_ns
                and 0 <= now_ns - self.guard.last_scan <= 350_000_000
                and 0 <= now_ns - self.last_ns <= 350_000_000
                and time.monotonic() < self.deadline):
            self.anchor = None
            self.verified.clear()

    def watchdog(self):
        # Called by the existing 10 Hz authorization heartbeat; do not recurse.
        # Keep the advisory map->odom correction alive from the heartbeat as
        # well as the 50 ms timer.  If match callbacks are busy, Nav2 must not
        # see a several-hundred-millisecond TF hole between timer callbacks.
        self.publish_advisory_tf()
        if not self.active:
            return
        if self.guard.state.locked:
            reason = self.guard.state.reason
            self.deactivate(reason if self.rechecking and self.dropout and reason == "雷达或定位反馈不足" else None)
            return
        now = time.monotonic()
        age = self.guard.get_clock().now().nanoseconds - self.last_ns
        if age < 0:
            self.deactivate()
            self.guard.state.trip("三维定位时钟回退")
        elif self.rechecking and now >= self.deadline:
            reason = self.reason + "，自动复核超时"
            self.deactivate(reason if self.dropout else None)
            self.guard.state.trip(reason)
        elif now-self.last_seen > .45 or age > 650_000_000:
            self.interrupt("三维位置反馈中断", now, dropout=True)

    @property
    def can_auto(self):
        state = self.guard.state
        return (self.auto_enabled and not self.active and not self.conflict
                and (not state.locked or (self.auto_reference is not None and state.reason == self.recover_reason)))

    def auto_ready(self):
        if not self.can_auto or len(self.auto_samples) < 10 or not self.confirm_ready():
            return False
        g = self.guard
        last = self.auto_samples[-1][0]
        return (last - self.auto_samples[0][0] >= 1_500_000_000
                and 0 <= self.last_ns - last <= 120_000_000
                and 0 <= g.get_clock().now().nanoseconds - last <= 350_000_000
                and 0 <= time.monotonic() - self.last_seen <= .35)

    def check_candidate(self, event, ns, pose, odom):
        """Check a stationary candidate against raw scans before broadcasting any map TF."""
        g = self.guard
        samples = self.auto_samples
        search = event.get("search_ns")
        if (type(search) is not int or not self.search_after < search <= ns
                or ns-search > 45_000_000_000 or event.get("distinct") is not True):
            samples.clear()
            self.auto_note = "全图定位不确定，请重新搜索或手动确认"
            return
        if self.auto_reference and not near(pose, predicted_pose(self.auto_reference, odom), .10, 4):
            samples.clear()
            self.auto_reference = None
            self.auto_note = "与中断前位置或方向不符，请手动核对"
            return
        if (event["score"] < .92 or event["median"] > .06
                or type(event.get("points")) is not int or event["points"] < 100):
            samples.clear()
            self.auto_note = "等待稳定点云，匹配率需达到 92%"
            return
        if (g.canceling or any(g.actions.values()) or g.matcher is None):
            samples.clear()
            self.auto_note = "等待地图就绪和旧任务结束"
            return
        if samples and (samples[-1][3] != search or ns-samples[-1][0] > 400_000_000
                        or any(not near(pose, p, .03, 1.5) or not near(odom, o, .015, .8)
                               for _, p, o, _, _ in samples)):
            samples.clear()
        self.auto_note = "核对雷达与平面地图"
        for scan in reversed(g.pending):
            stamp = Time.from_msg(scan.header.stamp).nanoseconds
            if (scan.header.frame_id != "base_link" or abs(stamp-ns) > 120_000_000
                    or (samples and stamp <= samples[-1][4])
                    or not 0 <= g.get_clock().now().nanoseconds-stamp <= 400_000_000):
                continue
            score, _, _ = g.matcher.score(scan.ranges, scan.angle_min, scan.angle_increment,
                                         scan.range_min, scan.range_max, pose)
            if score is None or not .75 <= score <= 1:
                samples.clear()
                self.auto_note = "平面地图匹配不足，请核对房间和朝向"
                return
            samples.append((ns, pose, odom, search, stamp))
            self.auto_note = "正在自动核对位置与方向，请保持静止"
            return

    def receive(self, msg):
        g = self.guard
        if self.conflict or g.matcher is None:
            return
        now = time.monotonic()
        was_active, was_checking = self.active, self.rechecking
        self.watchdog()
        if (was_active, was_checking) != (self.active, self.rechecking):
            g.tick()
        try:
            e = json.loads(msg.data)
            ns, pose = e["stamp"], e["pose"]
            if g.count_publishers(self.matches.topic_name) != 1:
                self.lose("三维定位数据源数量异常")
                return
            if type(ns) is not int or ns <= self.received_ns:
                self.lose("三维点云时间戳重复或回退")
                return
            self.received_ns = ns
            if e["state"] != "tracking":
                if e["state"] != "checking" and g.state.locked:
                    self.auto_reference = None
                detail = e.get("reason")
                self.lose("三维跟踪丢失" + ("，"+detail[:40] if isinstance(detail, str) and detail else ""))
                return
            score, median = e["score"], e["median"]
            if (not valid_pose(pose) or type(score) not in (int, float) or not 0 <= score <= 1
                    or type(median) not in (int, float) or not 0 <= median < math.inf):
                raise ValueError
            if score < .70 or median > .105:
                self.lose(f"三维匹配严重不足（{score:.0%}，点距 {median*100:.1f} 厘米）")
                return
            age = g.get_clock().now().nanoseconds - ns
            if not 0 <= age <= 800_000_000:
                self.lose("三维点云时间异常")
                return
            if age > 450_000_000:
                self.interrupt(f"三维匹配延迟 {age//1_000_000} 毫秒", now)
                g.tick()
                return
            if self.rechecking and ns < self.hold_ns:
                return
            stamp = Time(nanoseconds=ns)
            try:
                tr = g.tf.lookup_transform("odom", "base_link", stamp).transform
            except TransformException:
                # Sensor and wheel messages are close in time but are not
                # phase-locked.  Accept only a fresh odometry sample within
                # 250 ms, never an arbitrary latest transform.
                latest_msg = g.tf.lookup_transform("odom", "base_link", Time())
                latest = latest_msg.transform
                latest_ns = Time.from_msg(latest_msg.header.stamp).nanoseconds
                if not latest_ns or abs(latest_ns - ns) > 250_000_000:
                    raise
                tr = latest
            p, q = tr.translation, tr.rotation
            odom = [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
            if not valid_pose(odom):
                raise ValueError
        except TransformException:
            self.interrupt("缺少同一时刻的里程计", now)
            g.tick()
            return
        except (KeyError, ValueError, TypeError, OverflowError):
            self.lose("三维位置或匹配数据无效")
            return
        transform = relative_transform(pose, odom)
        if self.active:
            # Bound the correction at the robot, not at the distant odom origin.
            if not near(pose, predicted_pose(self.last_tf, odom), .15, 6):
                self.lose("三维位置或朝向跳变")
                return
            if self.rechecking and not near(pose, predicted_pose(self.anchor, odom), .08, 3):
                self.lose("复核时三维位置与里程计偏差过大")
                return
        if score < .75 or median > .10 or (self.rechecking and (score < .85 or median > .08)):
            self.interrupt(f"三维匹配偏低（{score:.0%}，点距 {median*100:.1f} 厘米）", now)
            g.tick()
            return
        if self.rechecking:
            if ns-self.last_ns > 450_000_000 or not near(pose, predicted_pose(self.last_tf, odom), .04, 2):
                self.verified.clear()
            self.verified.append(ns)
        if ns-self.last_ns > 450_000_000 or e["score"] < .85 or e["median"] > .08:
            self.recent.clear()
        self.last_seen, self.last_ns = now, ns
        self.last_tf = transform
        if self.can_auto:
            self.check_candidate(e, ns, pose, odom)
        if e["score"] >= .85 and e["median"] <= .08:
            self.recent.append((ns, pose, odom))
        if self.active:
            self.publish(pose)
            if self.rechecking and len(self.verified) == 1:
                self.check_scan_ns = self.sent_stamps[-1]

    def confirm_ready(self):
        g = self.guard
        if (self.active or self.conflict or g.matcher is None or g.canceling or any(g.actions.values())
                or len(self.recent) < 5 or time.monotonic()-self.last_seen > .4):
            return False
        ns, pose, odom = self.recent[-1]
        frames = [item for item in self.recent if ns-item[0] <= 1_250_000_000]
        return (0 <= g.get_clock().now().nanoseconds-ns <= 500_000_000
                and len(frames) >= 5 and ns-frames[0][0] >= 800_000_000
                and all(near(pose, a, .05, 2) and near(odom, b, .02, 1) for _, a, b in frames))

    def confirm(self, msg):
        g = self.guard
        if not self.confirm_ready():
            return
        try:
            e = json.loads(msg.data)
            ns, pose, _ = self.recent[-1]
            if (e["epoch"] != g.epoch or not valid_pose(e["pose"])
                    or not 0 <= time.monotonic()-e["stamp"] <= .6
                    or not near(pose, e["pose"], .04, 2)):
                return
            if e.get("automatic") is True and (not self.auto_ready()
                    or not near(pose, e["pose"], .03, 1.5)
                    or not self.auto_samples[0][0] <= e["scan_ns"] <= ns):
                return
        except (TypeError, ValueError, KeyError, OverflowError):
            return
        g.epoch = time.monotonic_ns()
        g.rechecked_at = 0
        g.min_stamp = ns
        g.pending.clear()
        g.state.reset_pose()
        self.auto_samples.clear()
        self.search_after = 0
        self.auto_reference = None
        self.active = True
        self.publish(pose)
        g.tick()

    def publish(self, pose):
        self._publish_tf()
        out = PoseWithCovarianceStamped()
        out.header.frame_id, out.header.stamp = "map", Time(nanoseconds=self.last_ns).to_msg()
        out.pose.pose.position.x, out.pose.pose.position.y, angle = map(float, pose)
        q = out.pose.pose.orientation
        q.z, q.w = math.sin(angle/2), math.cos(angle/2)
        out.pose.covariance[0] = out.pose.covariance[7] = .1**2
        out.pose.covariance[35] = math.radians(5)**2
        self.pose_pub.publish(out)

    def publish_advisory_tf(self, force=False):
        """Republish the last trusted correction for advisory-only navigation."""
        if self.guard.auto_pause or self.last_tf is None:
            return
        now = self.guard.get_clock().now().nanoseconds
        if not force and self.sent_stamps and now - self.sent_stamps[-1] < 40_000_000:
            return
        self._publish_tf(now)

    def _publish_tf(self, stamp=None):
        if self.last_tf is None:
            return
        if stamp is None:
            stamp = self.guard.get_clock().now().nanoseconds
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "map", "odom"
        self.sent_stamps.append(stamp)
        tf.header.stamp = Time(nanoseconds=stamp).to_msg()
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y, angle = self.last_tf
        q.z, q.w = math.sin(angle/2), math.cos(angle/2)
        self.tf.sendTransform(tf)
