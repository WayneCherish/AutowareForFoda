"""点云数据源：真实 PCD 文件 / 虚拟点云（原始 PCD 缺失时的占位实现）。

data-sample 目前只带 pcd_img/ 里的 2D 渲染图，没有 .pcd，所以默认走 VirtualPointCloudSource；
真实点云补齐后 `--lidar auto` 会自动切到 PcdFileSource，话题名与 layout 都不用改。
"""

import csv
import math
import os
import random
import struct
import sys
from array import array

# PCD 字段的 (TYPE, SIZE) -> struct 格式
_STRUCT_CODES = {
    ("F", 4): "f", ("F", 8): "d",
    ("I", 1): "b", ("I", 2): "h", ("I", 4): "i", ("I", 8): "q",
    ("U", 1): "B", ("U", 2): "H", ("U", 4): "I", ("U", 8): "Q",
}


class PointCloudSource:
    """点云来源抽象：返回 XYZI float32 交错字节（16 字节/点），None 表示跳过该帧。"""

    kind = "none"

    def cloud(self, row):
        return None


class PcdFileSource(PointCloudSource):
    kind = "pcd"

    def __init__(self, dataset_root, strict=False):
        self.root = dataset_root
        self.strict = strict
        self._warned = set()
        self._missing_warned = False

    def cloud(self, row):
        rel = (row.get("pcd_rel_path") or "").strip()
        path = os.path.join(self.root, rel)
        if not rel or not os.path.isfile(path):
            if self.strict:
                raise FileNotFoundError(f"PCD 不存在: {path}")
            if not self._missing_warned:
                self._missing_warned = True
                print(f"  警告：PCD 缺失，跳过点云帧（例如 {rel}）；"
                      f"可用 --lidar virtual 生成占位点云", file=sys.stderr)
            return None
        try:
            return sanitize_xyzi(load_pcd(path))
        except ValueError as exc:
            if self.strict:
                raise
            if str(exc) not in self._warned:
                self._warned.add(str(exc))
                print(f"  警告：跳过点云文件 {os.path.basename(path)}：{exc}", file=sys.stderr)
            return None


class VirtualPointCloudSource(PointCloudSource):
    """按 frame_seq 确定性生成的占位点云，坐标在 base_link 帧（x 前、y 左、z 上）。

    foxglove.PointCloud 没有 width/height 字段（pose 是字段 3），点个数由 data 长度 / point_stride
    隐含，所以这里只保证输出是整数个 16 字节点。
    """

    kind = "virtual"

    def __init__(self, max_points=4000):
        self.max_points = max(32, int(max_points))

    def cloud(self, row):
        total = _to_int(row.get("total_points"))
        # 用真实点数做对数缩放的帧点数上限：点越多虚拟点越多，但增长被对数压缩且不超过 max_points
        cap = self.max_points
        if total > 0:
            cap = int(self.max_points * math.log2(1 + total) / math.log2(1 + 100000))
        count = max(32, min(self.max_points, cap))
        seed = _to_int(row.get("frame_seq")) * 7919 + _topic_seed(row.get("ros_topic"))
        rng = random.Random(seed)
        ring_count = int(count * 0.55)
        points = _ground_rings(rng, ring_count)
        points += _cube_edges(rng, count - ring_count)
        out = array("f")
        for x, y, z, intensity in points:
            out.extend((x, y, z, intensity))
        return out.tobytes()


def make_source(mode, dataset_root, virtual_points=4000, strict=False):
    """mode: auto | pcd | virtual | none。auto 时按数据集里是否存在 .pcd 决定。"""
    if mode == "none":
        return PointCloudSource()
    if mode == "pcd":
        return PcdFileSource(dataset_root, strict)
    if mode == "virtual":
        return VirtualPointCloudSource(virtual_points)
    if mode != "auto":
        raise ValueError(f"未知的点云模式: {mode}")
    if find_pcd(dataset_root):
        return PcdFileSource(dataset_root, strict)
    return VirtualPointCloudSource(virtual_points)


def find_pcd(dataset_root):
    """返回数据集里第一个可用（存在且非空）的 .pcd 路径，没有则 None。

    优先按 pointcloud_timestamps.csv 的 pcd_rel_path 索引查，其次才扫目录，避免把
    `pointcloud/需要有这个.pcd` 这类 0 字节占位文件当成真实点云。
    """
    index = os.path.join(dataset_root, "csv", "pointcloud_timestamps.csv")
    for rel in _indexed_pcd_paths(index):
        path = os.path.join(dataset_root, rel)
        if os.path.isfile(path) and os.path.getsize(path) > 0:
            return path
    for dirpath, dirnames, filenames in os.walk(dataset_root):
        dirnames[:] = [d for d in dirnames if d != "pcd_img"]
        for name in sorted(filenames):
            path = os.path.join(dirpath, name)
            if name.lower().endswith(".pcd") and os.path.getsize(path) > 0:
                return path
    return None


def _indexed_pcd_paths(index_path):
    """从 CSV 索引里读出去重后的 pcd 相对路径；CSV 不存在时返回空。"""
    if not os.path.isfile(index_path):
        return []
    seen = []
    with open(index_path, newline="", encoding="utf-8-sig") as handle:
        reader = csv.reader(handle)
        header = next(reader, None)
        if not header:
            return []
        column = None
        for i, name in enumerate(header):
            if "pcd_rel_path" in name:
                column = i
                break
        if column is None:
            return []
        for row in reader:
            if column < len(row) and row[column] and row[column] not in seen:
                seen.append(row[column])
    return seen


def sanitize_xyzi(raw):
    """丢弃含 NaN/Inf 的点。RoboSense 等雷达会用 NaN 填充未回收的通道，
    直接写进 MCAP 会让 Foxglove 的包围盒/着色统计失效。"""
    values = array("f")
    values.frombytes(raw)
    keep = array("f")
    for i in range(0, len(values), 4):
        if math.isfinite(values[i]) and math.isfinite(values[i + 1]) and math.isfinite(values[i + 2]):
            keep.extend(values[i:i + 4])
    return keep.tobytes()


def load_pcd(path):
    """解析 PCD（ascii / binary），按 SIZE/TYPE/COUNT 通用读 x/y/z/intensity。"""
    with open(path, "rb") as handle:
        raw = handle.read()

    header = {}
    pos = 0
    while pos < len(raw):
        end = raw.find(b"\n", pos)
        if end < 0:
            raise ValueError("PCD 头缺少 DATA 行")
        line = raw[pos:end].decode("ascii", "replace").strip()
        pos = end + 1
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        header[parts[0].upper()] = parts[1:]
        if parts[0].upper() == "DATA":
            break

    names = [name.lower() for name in header.get("FIELDS", [])]
    if not names:
        raise ValueError("PCD 缺少 FIELDS")
    if not all(axis in names for axis in ("x", "y", "z")):
        raise ValueError("PCD 缺少 x/y/z 字段")
    sizes = [int(v) for v in header.get("SIZE", ["4"] * len(names))]
    types = [v.upper() for v in header.get("TYPE", ["F"] * len(names))]
    counts = [int(v) for v in header.get("COUNT", ["1"] * len(names))]
    data_type = (header.get("DATA") or [""])[0].lower()
    point_count = int((header.get("POINTS") or ["0"])[0])
    intensity = names.index("intensity") if "intensity" in names else -1
    idx = [names.index(axis) for axis in ("x", "y", "z")]
    out = array("f")

    if data_type == "ascii":
        tokens = raw[pos:].decode("ascii", "replace").split()
        stride = sum(counts)
        if stride <= 0:
            raise ValueError("PCD COUNT 非法")
        tok_offsets, offset = [], 0
        for count in counts:
            tok_offsets.append(offset)
            offset += count
        total = min(point_count or len(tokens) // stride, len(tokens) // stride)
        for i in range(total):
            base = i * stride
            values = [float(tokens[base + tok_offsets[k]]) for k in idx]
            values.append(float(tokens[base + tok_offsets[intensity]]) if intensity >= 0 else 1.0)
            out.extend(values)
    elif data_type == "binary":
        fmt = ""
        for kind, size, count in zip(types, sizes, counts):
            code = _STRUCT_CODES.get((kind, size))
            if code is None:
                raise ValueError(f"PCD 字段类型不支持: TYPE={kind} SIZE={size}")
            fmt += code * count
        unpacker = struct.Struct("<" + fmt)
        starts, offset = [], 0
        for count in counts:
            starts.append(offset)
            offset += count
        payload = len(raw) - pos
        total = min(point_count or payload // unpacker.size, payload // unpacker.size)
        for i in range(total):
            values = unpacker.unpack_from(raw, pos + i * unpacker.size)
            point = [float(values[starts[k]]) for k in idx]
            point.append(float(values[starts[intensity]]) if intensity >= 0 else 1.0)
            out.extend(point)
    else:
        raise ValueError(f"PCD DATA 类型暂不支持: {data_type or '未声明'}")

    return out.tobytes()


def _ground_rings(rng, count):
    """地面同心环：模拟扫描线在地面上的落点。"""
    points = []
    rings = 10
    for i in range(count):
        radius = 3.0 + 4.2 * (i % rings) + rng.uniform(-0.12, 0.12)
        angle = rng.uniform(-math.pi, math.pi)
        x = radius * math.cos(angle)
        y = radius * math.sin(angle)
        z = rng.uniform(-0.03, 0.03)
        points.append((x, y, z, max(0.05, 1.0 - radius / 60.0)))
    return points


def _cube_edges(rng, count):
    """车头前方的若干立方体轮廓（12 条棱上取点）。"""
    points = []
    if count <= 0:
        return points
    edges = ((0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4),
             (0, 4), (1, 5), (2, 6), (3, 7))
    boxes = 6
    per_box = max(1, count // boxes)
    for b in range(boxes):
        cx = 9.0 + 6.0 * b + rng.uniform(-0.8, 0.8)
        cy = rng.uniform(-5.0, 5.0)
        half_l, half_w = rng.uniform(1.5, 2.5), rng.uniform(0.8, 1.3)
        height = rng.uniform(2.0, 3.2)
        corners = []
        for sx, sy, sz in ((-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0),
                           (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)):
            corners.append((cx + sx * half_l, cy + sy * half_w, sz * height))
        for i in range(per_box):
            a, b2 = edges[i % len(edges)]
            t = rng.random()
            p, q = corners[a], corners[b2]
            points.append((p[0] + (q[0] - p[0]) * t,
                           p[1] + (q[1] - p[1]) * t,
                           p[2] + (q[2] - p[2]) * t, 0.6))
    return points


def _to_int(value):
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return 0


def _topic_seed(topic):
    """话题名固定映射成数字种子，避免依赖 Python 的字符串 hash 随机化。"""
    return sum((i + 1) * ord(ch) for i, ch in enumerate(topic or ""))
