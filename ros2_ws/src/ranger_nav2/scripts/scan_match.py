"""Compare base_link laser endpoints with a static Nav2 OccupancyGrid."""
import math

import numpy as np


_MIN_RANGE = 0.72


def _near_occupied(occupied, resolution):
    """Dilate once per map by a disk of about 20 cm, without wrapping edges."""
    h, w = occupied.shape
    radius = round(0.20 / resolution)
    padded = np.pad(occupied, radius)
    near = np.zeros_like(occupied)
    for dy in range(-radius, radius + 1):
        row = radius + dy
        half_width = math.isqrt(radius**2 - dy**2)
        for col in range(radius - half_width, radius + half_width + 1):
            near |= padded[row:row + h, col:col + w]
    return near


class ScanMatcher:
    """Use row zero at the map origin. Positions are in metres, angles in radians."""

    def __init__(self, cells, resolution, origin):
        cells = np.asarray(cells)
        self.resolution = float(resolution)
        self.x, self.y, self.yaw = map(float, origin)
        if (cells.ndim != 2 or not cells.size or self.resolution <= 0 or
                not all(map(math.isfinite, (self.resolution, self.x, self.y, self.yaw)))):
            raise ValueError("Invalid occupancy grid or map geometry")
        self.cos, self.sin = math.cos(self.yaw), math.sin(self.yaw)
        self.known = cells >= 0
        occupied = cells >= 65
        self.near = None
        # If even the map diagonal is shorter than the nearest usable return,
        # no endpoint can be compared. Avoid padding a grid with a tiny scale.
        if (math.hypot(*cells.shape) * self.resolution >= _MIN_RANGE
                and occupied.any() and (cells == 0).any()):
            self.near = _near_occupied(occupied, self.resolution)

    def score(self, ranges, angle_min, angle_increment, range_min, range_max, pose):
        """Return (mean sector hit fraction or None, usable points, supported sectors).

        Unknown and out-of-map endpoints provide no evidence. Require at least
        half of the filtered returns to be usable before interpreting the score.
        """
        if self.near is None or pose is None:
            return None, 0, 0
        x, y, yaw = pose
        if (not all(map(math.isfinite, (x, y, yaw, angle_min, angle_increment, range_min)))
                or not angle_increment or not range_max > range_min):
            return None, 0, 0

        # Exclude the Ranger body and arm, and no-return values at sensor maximum.
        scan = np.asarray(ranges, dtype=float)
        if scan.ndim != 1:
            return None, 0, 0
        beams = np.flatnonzero((scan >= max(_MIN_RANGE, range_min)) & (scan < min(15.0, range_max)))
        angles = angle_min + beams * angle_increment
        distance = scan[beams]

        # Apply the inverse grid origin transform once to the sensor pose.
        dx, dy = x - self.x, y - self.y
        u = dx * self.cos + dy * self.sin
        v = dy * self.cos - dx * self.sin
        h, w = self.known.shape
        if not (0 <= u < w * self.resolution and 0 <= v < h * self.resolution):
            return None, 0, 0
        bearing = angles + yaw - self.yaw
        cols = np.floor((u + distance * np.cos(bearing)) / self.resolution).astype(int)
        rows = np.floor((v + distance * np.sin(bearing)) / self.resolution).astype(int)
        inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        valid = inside.nonzero()[0]
        valid = valid[self.known[rows[valid], cols[valid]]]

        # Give each well-observed 30-degree sector equal weight so a close
        # pedestrian with many returns in one direction cannot dominate.
        sector = np.floor(angles[valid] * (12 / math.tau)).astype(int) % 12
        counts = np.bincount(sector, minlength=12)
        supported = counts >= 5
        sectors = int(supported.sum())
        points = int(counts[supported].sum())
        if sectors < 6 or points < 60 or points * 2 < beams.size:
            return None, points, sectors
        hits = np.bincount(sector, weights=self.near[rows[valid], cols[valid]], minlength=12)
        return float(np.mean(hits[supported] / counts[supported])), points, sectors
