import math
import unittest

import numpy as np

from ros2_ws.src.ranger_nav2.scripts.scan_match import ScanMatcher


class ScanMatchTests(unittest.TestCase):
    def setUp(self):
        # Asymmetric room, with sensor at (5, 4) in grid-local metres.
        self.cells = np.zeros((190, 260), dtype=np.int8)
        self.cells[[20, 130], 20:201] = 100
        self.cells[20:131, [20, 200]] = 100
        self.pose = (5., 4., 0.)
        self.matcher = ScanMatcher(self.cells, .05, (0, 0, 0))
        self.step = math.tau / 720
        # Rays to each wall, offset by half a beam to avoid axis singularities.
        self.start = -math.pi + self.step / 2
        angles = self.start + np.arange(720) * self.step
        dx, dy = np.cos(angles), np.sin(angles)
        self.scan = np.minimum(np.where(dx > 0, 5., -4.) / dx,
                               np.where(dy > 0, 2.5, -3.) / dy)

    def score(self, scan):
        return self.matcher.score(scan, self.start, self.step, .3, 15., self.pose)

    def test_aligned_and_displaced(self):
        self.assertEqual(self.score(self.scan), (1., 720, 12))
        self.pose = (6., 5., 0.)
        score, points, sectors = self.score(self.scan)
        self.assertLess(score, .30)
        self.assertEqual((points, sectors), (720, 12))

    def test_rotated_map_and_clockwise_scan(self):
        angle = .65
        c, s = math.cos(angle), math.sin(angle)
        matcher = ScanMatcher(self.cells, .05, (-6, 3, angle))
        pose = (-6 + 5*c - 4*s, 3 + 5*s + 4*c, angle + .4)
        result = matcher.score(self.scan[::-1], -self.start - .4, -self.step, .3, 15., pose)
        self.assertEqual(result, (1., 720, 12))

    def test_body_invalid_and_saturated_returns(self):
        for value in (0., .4, .71, 15., 16., math.nan, math.inf, -math.inf):
            with self.subTest(value=value):
                self.assertEqual(self.score(np.full(720, value)), (None, 0, 0))
        for value in (1., 7.):
            self.assertEqual(self.matcher.score([value] * 720, self.start, self.step,
                                                1.1, 7., self.pose), (None, 0, 0))

    def test_inadequate_angular_coverage_or_too_few_returns(self):
        narrow = self.scan.copy()
        narrow[180:] = math.inf
        self.assertEqual(self.score(narrow), (None, 180, 3))
        sparse = np.full(720, math.inf)
        sparse[:540:12] = self.scan[:540:12]
        self.assertEqual(self.score(sparse), (None, 45, 9))

    def test_dense_local_occlusion_does_not_overwhelm_sparse_walls(self):
        scan = np.full(720, math.inf)
        scan[::10] = self.scan[::10]
        scan[300:420] = 1.0  # Two sectors of people in front of the robot.
        score, points, sectors = self.score(scan)
        self.assertEqual((points, sectors), (180, 12))
        self.assertAlmostEqual(score, 10 / 12)

    def test_unknown_and_outside_map_do_not_count_as_misses(self):
        self.cells[:, 130:] = -1
        self.matcher = ScanMatcher(self.cells, .05, (0, 0, 0))
        score, points, _ = self.score(self.scan)
        self.assertEqual(score, 1.)
        self.assertLess(points, 720)
        self.matcher = ScanMatcher(self.cells[:100, :110], .05, (0, 0, 0))
        self.assertIsNone(self.score(self.scan)[0])
        self.pose = (-.001, 4., 0.)
        self.assertEqual(self.score(self.scan), (None, 0, 0))

    def test_empty_map_and_invalid_geometry(self):
        for value in (-1, 0, 100):
            self.matcher = ScanMatcher(np.full_like(self.cells, value), .05, (0, 0, 0))
            self.assertEqual(self.score(self.scan), (None, 0, 0))
        for resolution in (0, -.05, math.nan):
            with self.assertRaises(ValueError):
                ScanMatcher(self.cells, resolution, (0, 0, 0))
        self.matcher = ScanMatcher(self.cells, 1e-8, (0, 0, 0))
        self.assertEqual(self.score(self.scan), (None, 0, 0))

    def test_most_returns_unknown_despite_wide_coverage(self):
        rows, cols = np.indices(self.cells.shape)
        angles = np.arctan2(rows + .5 - 80, cols + .5 - 100)
        self.cells[angles % (math.pi / 6) > math.pi / 18] = -1
        self.matcher = ScanMatcher(self.cells, .05, (0, 0, 0))
        score, points, sectors = self.score(self.scan)
        self.assertIsNone(score)
        self.assertTrue(60 <= points < 360)
        self.assertEqual(sectors, 12)
