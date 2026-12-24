"""Offline checks for the selectable 3D localization backend."""
import json
import math
import os
from pathlib import Path
from unittest.mock import Mock, patch
import tempfile
import unittest
import numpy as np
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtCore import QTimer
import nav_launcher_ui as ui
from shadow_client import imu_motion
import sys
sys.path.insert(0, str(Path(ui.WS_ROOT)/"ros2_ws/src/ranger_nav2/scripts"))
try:
    from primary_tracking import PrimaryTracking, relative_transform, near
    from localization_guard import LocalizationGuard
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from localization_state import LocalizationState
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import LaserScan
    from rclpy.time import Time
    from std_msgs.msg import String
    from tf2_ros import TransformException
except ModuleNotFoundError as exc:
    if exc.name not in ("geometry_msgs","rclpy","tf2_msgs","tf2_ros"):
        raise
    relative_transform = None


@unittest.skipIf(relative_transform is None, "ROS messages not available")
class RecheckTests(unittest.TestCase):
    def setUp(self):
        clock = patch("primary_tracking.time.monotonic", return_value=10.)
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        g = self.g = Mock()
        g.state = LocalizationState()
        g.state.authorized = True
        g.declare_parameter.return_value.value = True
        g.count_publishers.return_value = 1
        g.tf.lookup_transform.return_value = TransformStamped()
        self.ros_time = g.get_clock().now.return_value
        with patch("primary_tracking.TransformBroadcaster"):
            self.t = PrimaryTracking(g, "test")
        self.send(0)
        self.t.active = True

    def advance(self, ms):
        self.clock.return_value = 10 + ms/1000
        self.ros_time.nanoseconds = 10_000_000_000 + ms*1_000_000
        self.g.last_scan = self.ros_time.nanoseconds

    def send(self, ms, score=.94, x=.0, delay=0, state="tracking"):
        self.advance(ms)
        event = dict(state=state, stamp=self.ros_time.nanoseconds-delay*1_000_000,
                     pose=[x, 0., 0.], score=score, median=.04)
        self.t.receive(String(data=json.dumps(event)))

    def test_disabled_still_latches(self):
        self.t.recheck_enabled = False
        self.send(100, .72)
        self.assertTrue(self.g.state.locked)
        self.assertFalse(self.t.active)
        self.assertFalse(self.t.rechecking)

    def stationary(self, start=100, count=18, scan_score=.96, offset=0., **extra):
        g = self.g
        g.matcher.score.return_value = (scan_score, 200, 10)
        for ms in range(start, start+count*100, 100):
            self.advance(ms)
            stamp = self.ros_time.nanoseconds
            scan = LaserScan()
            scan.header.frame_id = "base_link"
            scan.header.stamp = Time(nanoseconds=stamp).to_msg()
            g.pending = [scan]
            event = dict(state="tracking", stamp=stamp, pose=[offset, 0., 0.], score=.96,
                         median=.04, distinct=True, search_ns=10_000_000_000, points=500)
            event.update(extra)
            self.t.receive(String(data=json.dumps(event)))

    def initial(self):
        self.t.active = False
        self.g.epoch = 42
        self.g.actions, self.g.canceling = {}, {}
        self.g.state.reset_pose()

    def test_auto_localization_needs_fresh_stable_data_and_correct_epoch(self):
        self.initial()
        self.stationary(count=15)
        self.assertFalse(self.t.auto_ready())
        self.stationary(start=1600, count=2)
        self.assertTrue(self.t.auto_ready())
        cmd = dict(automatic=True, pose=[0.,0.,0.], epoch=41, stamp=self.clock.return_value,
                   scan_ns=self.ros_time.nanoseconds)
        self.t.confirm(String(data=json.dumps(cmd)))
        self.assertFalse(self.t.active)
        cmd["epoch"] = 42
        self.t.confirm(String(data=json.dumps(cmd)))
        self.assertTrue(self.t.active)
        self.assertFalse(self.g.state.authorized)
        self.assertFalse(self.t.auto_ready())
        self.t.tf.sendTransform.assert_called_once()

    def test_auto_rejects_ambiguity_sparse_points_stale_search_and_bad_map(self):
        self.initial()
        for i, args in enumerate((dict(distinct=False), dict(score=.91), dict(median=.07),
                                  dict(points=35), dict(search_ns=0), dict(scan_score=.53))):
            with self.subTest(args=args):
                self.stationary(start=100+i*1800, **args)
                self.assertFalse(self.t.auto_ready())
        self.assertTrue(self.t.confirm_ready())
        self.t.tf.sendTransform.assert_not_called()

    def test_auto_blocks_motion_or_pending_goal_and_expires(self):
        self.initial()
        self.stationary()
        self.g.tf.lookup_transform.return_value.transform.translation.x = .05
        self.stationary(start=1900, count=2)
        self.assertFalse(self.t.auto_ready())
        self.stationary(start=2100)
        self.assertTrue(self.t.auto_ready())
        self.g.actions["navigate_to_pose"] = {b"old goal"}
        self.assertFalse(self.t.auto_ready())
        self.g.actions.clear()
        self.advance(4400)
        self.assertFalse(self.t.auto_ready())

    def test_auto_reacquisition_requires_new_search_and_odometry_agreement(self):
        self.g.actions, self.g.canceling = {}, {}
        self.t.recheck_enabled = False
        self.advance(550)
        self.t.watchdog()
        self.assertTrue(self.g.state.locked)
        self.assertTrue(self.t.can_auto)
        self.stationary(start=700)
        self.assertFalse(self.t.auto_ready())
        self.stationary(start=2500, search_ns=12_400_000_000, offset=.05)
        self.assertTrue(self.t.auto_ready())
        self.stationary(start=4300, search_ns=12_400_000_000, offset=.25)
        self.assertFalse(self.t.can_auto)
        self.assertTrue(self.g.state.locked)

    def test_jump_and_quality_failure_require_manual_confirmation(self):
        self.send(100, x=.30)
        self.assertFalse(self.t.can_auto)
        self.assertTrue(self.g.state.locked)

    def test_recovery_needs_consecutive_fixes_and_new_aligned_scan(self):
        self.send(100, .72)
        self.assertTrue(self.t.rechecking)
        self.t.tf.sendTransform.assert_not_called()
        for ms in (200, 300):
            self.send(ms, x=.01)
            self.t.verify(.9)
            self.assertTrue(self.t.rechecking)
        self.send(400, .81)
        for ms in (500, 600, 700):
            self.send(ms, x=.01)
        self.g.last_scan -= 100_000_000
        self.t.verify(.97)
        self.assertTrue(self.t.rechecking)
        self.advance(725)
        self.t.verify(.4)
        self.assertTrue(self.t.rechecking)
        self.t.verify(.9)
        self.assertFalse(self.t.rechecking)
        self.assertTrue(self.t.active)
        self.assertAlmostEqual(self.t.last_tf[0], .01)

    def test_timeout_does_not_slide_or_accept_queued_scans(self):
        self.advance(500)
        self.t.watchdog()
        self.assertTrue(self.t.rechecking)
        self.send(510, delay=220)
        self.assertFalse(self.t.verified)
        self.send(600)
        self.send(700, .73)
        self.send(1000)
        self.advance(1201)
        self.t.watchdog()
        self.assertTrue(self.g.state.locked)
        self.assertIn("超时", self.g.state.reason)
        self.assertFalse(self.t.active)
        for ms in range(1300, 2100, 100):
            self.send(ms)
            self.t.verify(.93)
        self.assertFalse(self.t.active)

    def test_dropout_cannot_hide_drift_from_original_transform(self):
        self.send(100, .73)
        self.send(200, x=.05)
        self.send(300, x=.09)
        self.assertTrue(self.g.state.locked)
        self.assertIn("偏差", self.g.state.reason)

    def test_out_of_order_data_latches(self):
        self.send(100, .73)
        self.send(100)
        self.assertIn("时间戳", self.g.state.reason)
        self.assertTrue(self.g.state.locked)

    def test_matcher_loss_is_not_recoverable(self):
        self.send(100, state="lost")
        self.assertTrue(self.g.state.locked)
        self.assertFalse(self.t.rechecking)

    def test_wait_is_allowed_but_new_motion_during_hold_is_not(self):
        g = self.g
        g.primary, g.actions, g.canceling = self.t, {}, {}
        g.released_at, g.rechecked_at = 1, 0
        goal = GoalStatus(status=GoalStatus.STATUS_EXECUTING)
        goal.goal_info.goal_id.uuid[0] = 1
        goal.goal_info.stamp.sec = 10
        msg = GoalStatusArray(status_list=[goal])
        LocalizationGuard.on_action(g, "navigate_to_pose", msg)
        self.send(100, .73)
        LocalizationGuard.on_action(g, "navigate_to_pose", msg)
        LocalizationGuard.on_action(g, "wait", msg)
        self.assertTrue(self.t.rechecking)
        self.assertFalse(g.state.locked)
        goal.goal_info.goal_id.uuid[0] = 2
        LocalizationGuard.on_action(g, "navigate_to_pose", msg)
        self.assertTrue(g.state.locked)

    def test_late_status_cannot_authorize_motion_sent_during_hold(self):
        g = self.g
        g.primary, g.actions, g.canceling = self.t, {}, {}
        g.released_at, g.rechecked_at = 1, 10_300_000_000
        goal = GoalStatus(status=GoalStatus.STATUS_EXECUTING)
        goal.goal_info.goal_id.uuid[0] = 1
        goal.goal_info.stamp.sec = 10
        LocalizationGuard.on_action(g, "follow_path", GoalStatusArray(status_list=[goal]))
        self.assertTrue(g.state.locked)

    def test_severe_mismatch_always_latches(self):
        self.send(100, .69)
        self.assertTrue(self.g.state.locked)
        self.assertFalse(self.t.can_auto)
        self.assertFalse(self.t.rechecking)

    def test_missing_odometry_cannot_publish_or_mask_a_jump(self):
        self.g.tf.lookup_transform.side_effect = TransformException("no odometry")
        self.send(100)
        self.t.tf.sendTransform.assert_not_called()
        self.assertIn("里程计", self.t.reason)
        self.g.tf.lookup_transform.side_effect = None
        self.send(200, x=.28)
        self.assertTrue(self.g.state.locked)
        self.t.tf.sendTransform.assert_not_called()


class PrimaryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = ui.QApplication.instance() or ui.QApplication([])

    def test_mode_is_explicit_and_cannot_change_on_the_fly(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(ui,"MAPS_DIR",tmp), \
                patch.object(ui.NavLauncherWindow,"_start_status_timer"), \
                patch.object(ui.NavLauncherWindow,"_start_estop_client"):
            w = ui.NavLauncherWindow()
            w.timer = QTimer(w)
            try:
                self.assertIsNone(w.primary_session)
                w.cfg["localization_auto_pause"] = False
                w.location_mode.setCurrentIndex(1)
                session = w.primary_session
                self.assertTrue(session)
                self.assertIn("require_localization:=true", w.service_cmds["arbiter"])
                self.assertIn("primary_session:="+session, w.service_cmds["arbiter"])
                self.assertTrue(w.auto_pause)
                self.assertFalse(w.localize_button.isEnabled())
                with patch.object(w, "_running", side_effect=lambda key: key=="arbiter"):
                    w._sync_room_controls()
                    self.assertFalse(w.location_mode.isEnabled())
                    w.location_mode.setCurrentIndex(0)
                    self.assertEqual(w.primary_session, session)
                w._sync_room_controls()
                w.location_mode.setCurrentIndex(0)
                self.assertIsNone(w.primary_session)
                self.assertFalse(w.auto_pause)
                self.assertTrue(w.localize_button.isEnabled())
                self.assertIn("require_localization:=false", w.service_cmds["arbiter"])
            finally:
                w.close()

    @unittest.skipIf(relative_transform is None, "ROS messages not available")
    def test_transform_rotated_odom(self):
        a = math.radians(179.)
        result = relative_transform([1., 5., a], [2., 1., a-math.pi/2])
        np.testing.assert_allclose(result,[2.,3.,math.pi/2])
        self.assertTrue(near([0,0,a], [0,0,-a], .05, 2.1))

    def test_imu_deskew_requires_time_and_motion_consistency(self):
        ns = 1700000000000000000
        times = [(ns + i*5_000_000, .25) for i in range(21)]
        end = np.eye(4)
        end[:2,3] = [1.,2.]
        adjusted, used = imu_motion(np.eye(4), end, times, ns, ns+100_000_000)
        self.assertTrue(used)
        self.assertAlmostEqual(adjusted[1,0], math.sin(.7*.025))
        np.testing.assert_allclose(end[:3,3], adjusted[:3,3])
        for bad in ([], times[1:], times[:-1], times[:5]+times[15:],
                    [(t,float("nan")) for t,_ in times], [(t,-2.) for t,_ in times]):
            T, used = imu_motion(np.eye(4),end,bad,ns,ns+100_000_000)
            self.assertFalse(used)
            np.testing.assert_array_equal(T,end)
