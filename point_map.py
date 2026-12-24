"""Shared FAST-LIO map reader for localization and the offline desktop view."""
from pathlib import Path

import numpy as np


def read_map(path):
    """Read PCL's binary PointXYZ... maps, including padded records."""
    with Path(path).open("rb") as f:
        header = {}
        for _ in range(64):
            line = f.readline(4096).decode("ascii").strip()
            if not line or line.startswith("#"):
                continue
            key, *args = line.split()
            header[key] = args
            if key == "DATA":
                break
        if (header.get("DATA") != ["binary"] or header.get("FIELDS", [])[:3] != ["x", "y", "z"]
                or header.get("TYPE", [])[:3] != ["F"]*3 or header.get("SIZE", [])[:3] != ["4"]*3):
            raise ValueError("需要 FAST-LIO 保存的 binary XYZ 点云")
        sizes = list(map(int, header["SIZE"]))
        counts = list(map(int, header.get("COUNT", [1]*len(sizes))))
        if counts[:3] != [1]*3 or len(counts) != len(sizes):
            raise ValueError("PCD 字段格式不支持")
        stride = sum(s*c for s, c in zip(sizes, counts))
        n = int(header["POINTS"][0])
        offset = f.tell()
        size = f.seek(0, 2)
        if not (500 <= n <= 3_000_000 and 12 <= stride <= 128 and offset + stride*n == size):
            raise ValueError("PCD 不完整或超出室内地图规模限制")
        f.seek(offset)
        records = np.fromfile(f, dtype=np.dtype(dict(names=["xyz"], formats=[("<f4", 3)],
                                                    offsets=[0], itemsize=stride)), count=n)
    points = records["xyz"]
    return points[np.isfinite(points).all(axis=1)].astype(float)
