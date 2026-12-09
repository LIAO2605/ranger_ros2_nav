#!/usr/bin/env python3
"""
将 FAST-LIO2 生成的 3D 点云 (.pcd) 切片并投影为 ROS 2 Nav2 标准 2D 地图 (map.pgm + map.yaml)。
支持 ASCII 和 binary 格式的 PCD 文件，仅依赖 Python 3 + numpy。
"""
import argparse
import os
import struct
import numpy as np


def load_pcd_xyz(path: str) -> np.ndarray:
    with open(path, "rb") as f:
        header = {}
        while True:
            line = f.readline().decode("ascii", errors="ignore").strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            key = parts[0].upper()
            header[key] = parts[1:]
            if key == "DATA":
                break

        fields = header["FIELDS"]
        sizes = [int(s) for s in header["SIZE"]]
        types = header["TYPE"]
        counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
        points = int(header["POINTS"][0])
        data_type = header["DATA"][0].lower()

        if data_type == "ascii":
            raw = np.loadtxt(f, dtype=np.float32)
            if raw.ndim == 1:
                raw = raw.reshape(1, -1)
            ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
            return raw[:, [ix, iy, iz]]

        if data_type == "binary":
            type_map = {("F", 4): "f4", ("F", 8): "f8", ("U", 1): "u1", ("U", 2): "u2",
                        ("U", 4): "u4", ("I", 1): "i1", ("I", 2): "i2", ("I", 4): "i4"}
            dt_fields = []
            for name, sz, tp, cnt in zip(fields, sizes, types, counts):
                fmt = type_map[(tp.upper(), sz)]
                dt_fields.append((name, fmt) if cnt == 1 else (name, fmt, (cnt,)))
            dtype = np.dtype(dt_fields)
            buf = f.read(points * dtype.itemsize)
            arr = np.frombuffer(buf, dtype=dtype, count=points)
            return np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32)

        raise ValueError(f"暂不支持的 PCD DATA 格式: {data_type}（请使用 ascii 或 binary）")


def pcd_to_pgm(pcd_path: str, out_dir: str, map_name: str,
               resolution: float, z_min: float, z_max: float,
               min_points_per_cell: int, padding: float) -> None:
    xyz = load_pcd_xyz(pcd_path)
    valid = np.isfinite(xyz).all(axis=1)
    xyz = xyz[valid]

    mask = (xyz[:, 2] >= z_min) & (xyz[:, 2] <= z_max)
    pts = xyz[mask]
    if len(pts) == 0:
        raise RuntimeError(f"在高度范围 [{z_min}, {z_max}]m 内没有点云，请调整 --z-min / --z-max")

    x_min, y_min = pts[:, 0].min() - padding, pts[:, 1].min() - padding
    x_max, y_max = pts[:, 0].max() + padding, pts[:, 1].max() + padding

    width = int(np.ceil((x_max - x_min) / resolution)) + 1
    height = int(np.ceil((y_max - y_min) / resolution)) + 1

    gx = np.floor((pts[:, 0] - x_min) / resolution).astype(np.int32)
    gy = np.floor((pts[:, 1] - y_min) / resolution).astype(np.int32)

    counts = np.zeros((height, width), dtype=np.int32)
    np.add.at(counts, (gy, gx), 1)

    # ROS2 map_server 约定: 254=空闲(白), 0=障碍(黑), 205=未知(灰)
    # 这里默认把无障碍区域设为 254 (白), 达到点云阈值的栅格设为 0 (黑)
    grid = np.full((height, width), 254, dtype=np.uint8)
    grid[counts >= min_points_per_cell] = 0
    # PGM 图像坐标原点在左上角，需沿 Y 轴翻转
    img = np.flipud(grid)

    os.makedirs(out_dir, exist_ok=True)
    pgm_path = os.path.join(out_dir, f"{map_name}.pgm")
    yaml_path = os.path.join(out_dir, f"{map_name}.yaml")

    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        f.write(img.tobytes())

    yaml_content = (
        f"image: {map_name}.pgm\n"
        f"mode: trinary\n"
        f"resolution: {resolution}\n"
        f"origin: [{x_min:.4f}, {y_min:.4f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.25\n"
    )
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(yaml_content)

    print(f"转换完成！点数: {len(pts)} | 尺寸: {width}x{height} ({resolution}m/px)")
    print(f"已生成: {pgm_path}")
    print(f"已生成: {yaml_path}")


def main():
    parser = argparse.ArgumentParser(description="将 3D .pcd 地图转换为 ROS 2 Nav2 2D 地图 (.pgm + .yaml)")
    parser.add_argument("pcd", help="输入的 .pcd 文件路径")
    parser.add_argument("-o", "--out-dir", default=os.path.expanduser("~/maps"), help="输出目录 (默认 ~/maps)")
    parser.add_argument("-n", "--name", default="map", help="输出地图名前缀 (默认 map)")
    parser.add_argument("-r", "--resolution", type=float, default=0.05, help="分辨率 m/px (默认 0.05)")
    parser.add_argument("--z-min", type=float, default=0.15, help="最小障碍物高度 m (默认 0.15，过滤地面)")
    parser.add_argument("--z-max", type=float, default=1.50, help="最大障碍物高度 m (默认 1.50，过滤天花板)")
    parser.add_argument("--min-pts", type=int, default=3, help="单个栅格判定为障碍的最少点数 (默认 3)")
    parser.add_argument("--padding", type=float, default=1.0, help="地图四周留白 m (默认 1.0)")
    args = parser.parse_args()

    pcd_to_pgm(args.pcd, args.out_dir, args.name, args.resolution,
               args.z_min, args.z_max, args.min_pts, args.padding)


if __name__ == "__main__":
    main()
