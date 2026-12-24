"""Offline tests for the localization gate. No ROS graph or vehicle."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/ranger_nav2/scripts"))
from localization_state import LocalizationState
from scan_match import ScanMatcher


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.state = LocalizationState()

    def feed(self, start, n, value):
        for i in range(start, start + n):
            self.state.observe(i * .1, value)

    def test_interruption_and_latch(self):
        st = self.state
        self.feed(0, 15, .83)
        self.assertTrue(st.authorized)
        self.feed(15, 4, .12)
        self.assertEqual(st.status()[0], "warning")
        self.feed(19, 3, .75)
        self.assertTrue(st.authorized)
        self.feed(22, 8, .2)
        self.assertTrue(st.locked)
        self.feed(30, 20, .92)
        self.assertFalse(st.authorized)
        st.reset_pose()
        self.feed(50, 5, .9)
        self.assertFalse(st.authorized)
        self.feed(55, 10, .9)
        self.assertTrue(st.authorized)

    def test_no_evidence_or_stale_never_unlocks(self):
        self.feed(0, 50, None)
        self.assertFalse(self.state.authorized)
        self.feed(50, 15, .9)
        self.feed(65, 16, None)
        self.assertTrue(self.state.locked)
        self.feed(81, 15, .9)
        self.assertFalse(self.state.authorized)

    def test_sparse_low_scans_do_not_keep_motion_enabled(self):
        self.feed(0, 15, .85)
        for i in range(15, 30):
            self.state.observe(i*.1, .1 if i % 5 == 0 else None)
        self.assertTrue(self.state.locked)
        self.assertFalse(self.state.authorized)

    def test_full_turn_in_rectangular_room_then_heading_slip(self):
        cells = np.zeros((201, 301), np.int8)
        cells[[0, -1], :] = cells[:, [0, -1]] = 100
        matcher = ScanMatcher(cells, .05, (0., 0., 0.))
        angles = np.arange(720)*math.tau/720 - math.pi
        x, y = 4., 2.5
        for i in range(381):
            yaw = math.radians(i)
            dx, dy = np.cos(angles + yaw), np.sin(angles + yaw)
            with np.errstate(divide="ignore"):
                ranges = np.minimum(np.where(dx > 0, (15.-x)/dx, -x/dx),
                                    np.where(dy > 0, (10.-y)/dy, -y/dy))
            # A moving occlusion in a single sector should not look like drift.
            ranges[100:150] = 1.2
            estimate = yaw if i <= 360 else yaw + math.radians(44)
            score, _, _ = matcher.score(ranges, -math.pi, math.tau/720, .3, 15., (x, y, estimate))
            self.state.observe(i*.1, score)
            if 11 <= i <= 360:
                self.assertTrue(self.state.authorized, (i, score))
        self.assertTrue(self.state.locked)
        self.assertFalse(self.state.authorized)
