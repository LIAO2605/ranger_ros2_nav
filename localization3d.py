"""Indoor 3-D localization for the read-only comparison panel. No ROS or Qt."""
import math
from pathlib import Path
import sys

import numpy as np
from scipy import fft, ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from point_map import read_map

# The optional native extension is private to this process, not the ROS environment.
sys.path.insert(0, str(Path(__file__).resolve().parent / ".localization3d"))
import small_gicp


def transform(x, T):
    return x @ T[:3, :3].T + T[:3, 3]


def yaw(T):
    return math.atan2(T[1, 0], T[0, 0])


def planar(T):
    return [float(T[0, 3]), float(T[1, 3]), yaw(T)]


def delta(a, b):
    return math.dist(a[:2], b[:2]), abs(math.degrees(math.remainder(a[2]-b[2], 2*math.pi)))


def ceiling(points):
    z = points[:, 2]
    h, edges = np.histogram(z, np.arange(2.4, 5.5, .04))
    center = edges[h.argmax()] + .02
    plane = z[np.abs(z-center) < .06]
    if len(plane) < max(50, len(z)*.015):
        raise ValueError("无法可靠估计室内顶面高度")
    return float(np.median(plane))


def sample(points, step):
    return points[np.unique(np.floor(points/step), axis=0, return_index=True)[1]]


def deskew(points, offsets, first, last):
    """Livox nanosecond offsets. Interpolate lidar motion to the scan start."""
    if offsets is None or last is None or first is None or offsets.max() <= 0:
        return points
    motion = np.linalg.inv(first) @ last
    fraction = offsets / offsets.max()
    angles = fraction[:, None] * Rotation.from_matrix(motion[:3, :3]).as_rotvec()
    return Rotation.from_rotvec(angles).apply(points) + fraction[:, None]*motion[:3, 3]


class GlobalSearch:
    """FFT correlation in eight height bands. Only searches within this room."""
    step = .25
    layers = 8

    def __init__(self, target):
        xy = np.rint(target[:, :2]/self.step).astype(np.int64)
        pad = math.ceil(8/self.step) + 5
        self.origin = xy.min(0) - pad
        self.shape = tuple(fft.next_fast_len(int(n)) for n in xy.max(0)-self.origin+pad+1)
        if math.prod(self.shape) > 800_000:
            raise ValueError("点云范围过大，请先裁剪室内地图或清理离群点")
        grid = self.raster(target, self.origin)
        self.reference = fft.rfft2(ndimage.gaussian_filter(grid, (0, .65, .65)))

    def raster(self, points, origin):
        grid = np.zeros((self.layers, *self.shape), dtype=np.float32)
        ij = np.rint(points[:, :2]/self.step).astype(int) - origin
        layer = np.floor((points[:, 2]+.45)/.48).astype(int)
        valid = (layer >= 0) & (layer < self.layers)
        grid[layer[valid], ij[valid, 0], ij[valid, 1]] = 1
        return grid

    def seeds(self, points, dz):
        candidates = []
        for degree in range(-180, 180, 5):
            rotation = Rotation.from_euler("z", degree, degrees=True).as_matrix()
            scan = points @ rotation.T
            scan[:, 2] += dz
            # Negative offsets wrap within the padded raster for correlation.
            kernel = fft.rfft2(self.raster(scan, 0))
            scores = fft.irfft2((self.reference*kernel.conj()).sum(0), s=self.shape)
            for _ in range(3):
                i, j = np.unravel_index(scores.argmax(), self.shape)
                x, y = (self.origin + [i, j])*self.step
                candidates.append((float(scores[i, j]), x, y, degree))
                scores[max(i-5, 0):i+6, max(j-5, 0):j+6] = -1
        chosen = []
        for _, x, y, degree in sorted(candidates, reverse=True):
            pose = [x, y, math.radians(degree)]
            if any(d < 1 and a < 25 for d, a in (delta(pose, p) for p in chosen)):
                continue
            chosen.append(pose)
            T = np.eye(4)
            T[:3, :3] = Rotation.from_euler("z", pose[2]).as_matrix()
            T[:3, 3] = [x, y, dz]
            yield T
            if len(chosen) >= 6:
                break


class Matcher:
    def __init__(self, path):
        # GICP is a companion process to Nav2.  One native worker keeps the
        # controller responsive on the robot computer while the advisory TF
        # fallback covers the occasional slower registration frame.
        self.gicp_threads = 1
        self.target = read_map(path)
        if len(self.target) < 500 or np.max(np.abs(self.target)) > 10000:
            raise ValueError("地图点太少或坐标异常")
        self.top = ceiling(self.target)
        self.search = GlobalSearch(self.target)
        self.tree = cKDTree(self.target)
        self.xy_tree = cKDTree(self.target[:, :2])
        self.local_center = None
        self.reset()

    def reset(self):
        self.pose = self.odom = None
        self.streak = 0
        self.last_stamp = None

    def preview(self):
        p = self.target
        p = p[(p[:, 2] > -.42) & (p[:, 2] < min(self.top-.18, 3.35))]
        return p[::max(1, math.ceil(len(p)/38000))]

    def refine(self, seed, src, global_search):
        center = seed[:2, 3]
        # Scans stop at 8 m. A 10 m crop still covers the scan and correspondence
        # radius after 1 m of travel. Never share a tree across rooms or matchers.
        if global_search or self.local_center is None or math.dist(center, self.local_center) > 1.:
            idx = self.xy_tree.query_ball_point(center, 10)
            if len(idx) < 200:
                return None
            crop = self.target[idx]
            if not global_search:
                self.local_map, self.local_index = small_gicp.preprocess_points(
                    crop, downsampling_resolution=.12, num_threads=self.gicp_threads)
                self.local_center = center.copy()
        for vox, dist in (((.25, .70), (.12, .30)) if global_search else ((.12, .38),)):
            if global_search:
                args = (crop, src)
                options = dict(downsampling_resolution=vox)
            else:
                scan, _ = small_gicp.preprocess_points(src, downsampling_resolution=vox,
                                                       num_threads=self.gicp_threads)
                args = (self.local_map, scan, self.local_index)
                options = {}
            res = small_gicp.align(*args, init_T_target_source=seed, registration_type="GICP",
                                   max_correspondence_distance=dist, num_threads=self.gicp_threads,
                                   max_iterations=32,
                                   **options)
            seed = res.T_target_source
            if not np.isfinite(seed).all():
                return None
        if seed[2, 2] < math.cos(math.radians(12)):
            return None
        return seed

    def score(self, points, T):
        distances = self.tree.query(transform(points, T))[0]
        return float(np.mean(distances <= .15)), float(np.median(distances))

    def match(self, cloud, stamp, odom_lidar=None):
        """stamp in seconds. Return a candidate only after three distinct consistent scans."""
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                raise ValueError("雷达时间戳未递增")
            if stamp - self.last_stamp > 3.0:
                self.reset()
        self.last_stamp = stamp
        radius = np.linalg.norm(cloud, axis=1)
        points = cloud[(radius >= .8) & (radius < 8.)]
        if len(points) < 500:
            raise ValueError("有效雷达点不足")
        global_search = self.pose is None
        if global_search:
            dz = self.top - ceiling(points)
            if abs(dz) > .8:
                raise ValueError("顶面高度与当前地图不符，请核对房间")
        else:
            prediction = self.pose
            if self.odom is not None and odom_lidar is not None:
                prediction = self.pose @ np.linalg.inv(self.odom) @ odom_lidar
            dz = prediction[2, 3]
        src = sample(points, .09)
        src = src[(src[:, 2]+dz > -.42) & (src[:, 2]+dz < min(self.top-.15, 3.35))]
        if len(src) < 350:
            raise ValueError("去除地面和顶面后可用结构不足")
        idx = np.random.default_rng(42).permutation(len(src))
        test, train = np.split(src[idx], [len(src)//5])
        seeds = self.search.seeds(train, dz) if global_search else [prediction]
        candidates = []
        for seed in seeds:
            T = self.refine(seed, train, global_search)
            if T is not None and abs(T[2, 3]-dz) < .35:
                candidates.append((self.score(train, T)[0], T))
        if not candidates:
            self.reset()
            return dict(state="lost", message="没有可用匹配，准备重新搜索")
        candidates.sort(key=lambda item: -item[0])
        best, T = candidates[0]
        score, median = self.score(test, T)
        info = dict(score=score, median=median, points=len(test), global_search=global_search)
        reason = ""
        if score < .70 or median > .105:
            reason = f"匹配偏低（{score:.0%}，点距 {median*100:.1f} 厘米）"
        elif global_search:
            info["margin"] = 1.
            for other, alt in candidates[1:]:
                d, angle = delta(planar(T), planar(alt))
                if d > .25 or angle > 8:
                    info["margin"] = min(info["margin"], best-other)
                if (d > .5 or angle > 15) and best - other < .08:
                    reason = "多处结构相似，无法区分"
                    break
        else:
            d, angle = delta(planar(T), planar(prediction))
            if d > .45 or angle > 14:
                reason = "相邻帧位置或方向跳变"
        if reason:
            self.reset()
            return dict(info, state="lost", message=reason + "，准备重新搜索")
        self.pose, self.odom = T, odom_lidar
        self.streak += 1
        if self.streak < 3:
            return dict(info, state="checking", message=f"连续帧复核 {self.streak}/3")
        return dict(info, state="tracking", message="三维跟踪中", transform=T,
                    cloud=transform(src[::max(1, len(src)//2400)], T))
