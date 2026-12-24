"""Offline rotation regression using a recorded stationary, level Livox cloud.

Usage: /usr/bin/python3 tests/replay_shadow.py path/to/scans.pcd path/to/sample.npz
The capture must contain the 'near' XYZ points used by the research script.
No ROS connection, velocity commands or changes to the map.
"""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import math
from pathlib import Path
import sys
from time import perf_counter
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from localization3d import Matcher, yaw


def replay(path, capture):
    matcher = Matcher(path)
    # The capture concatenates nearby points and has no scan boundaries.
    # Each piece is a synthetic observation, not a recorded frame.
    pieces = np.array_split(np.load(capture)["near"], 5)
    mount = np.eye(4)
    mount[:3, 3] = [.25, 0., .35]

    def rotate(index, degrees, predicted):
        cloud = pieces[index % len(pieces)]
        R = Rotation.from_euler("z", degrees, degrees=True).as_matrix()
        synthetic = (cloud + mount[:3, 3]) @ R - mount[:3, 3]
        odom = mount.copy()
        odom[:3] = Rotation.from_euler("z", predicted, degrees=True).as_matrix() @ mount[:3]
        return matcher.match(synthetic, index*.10, odom)

    angles = [0,0,0, *range(5,361,5), *range(355,-1,-5)]
    errors, scores, times = [], [], []
    for i, angle in enumerate(angles):
        before = perf_counter()
        result = rotate(i, angle, angle)
        if i < 2:
            assert result["state"] == "checking", result["message"]
            continue
        assert result["state"] == "tracking", result["message"]
        heading = math.degrees(yaw(result["transform"]))
        if i == 2:
            initial = heading
        errors.append(abs(math.remainder(heading-initial-angle, 360)))
        scores.append(result["score"])
        times.append(1000*(perf_counter()-before))
    print(f"tracking={len(scores)}, minimum hit={min(scores):.1%}, "
          f"max relative heading error={max(errors):.3f} deg, median={np.median(times):.1f} ms")
    assert max(errors) < 1.
    states = []
    for j in range(4):
        result = rotate(len(angles)+j, 177, 0)
        states.append(result["state"])
    print("177 degree jump:", states)
    assert states == ["lost", "checking", "checking", "tracking"]
    final = math.degrees(yaw(result["transform"]))
    assert abs(math.remainder(final-initial-177, 360)) < 1.


if __name__ == "__main__":
    replay(Path(sys.argv[1]), Path(sys.argv[2]))
