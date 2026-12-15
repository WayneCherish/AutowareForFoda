"""data-sample 数据集 → MCAP（Foxglove Studio 回放）。

复用 tools/waymo2mcap 的 mcap_writer / fox_msgs，只用标准库 + ffmpeg，不引入第三方依赖。
原始 .pcd 缺失时用虚拟点云占位（见 pointcloud_source.py），并在 stderr 与 sidecar 里显式标注。

用法：
    python3 tools/datasample2mcap/convert.py <dataset_root> -o out.mcap [--max-frames 50]
"""

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WAYMO = os.path.join(os.path.dirname(HERE), "waymo2mcap")
sys.path.insert(0, WAYMO)
sys.path.insert(0, HERE)

import fox_msgs as fm  # noqa: E402
import fox_odometry as fodo  # noqa: E402
from mcap_writer import McapWriter  # noqa: E402
from pointcloud_source import make_source  # noqa: E402

MAP_FRAME = "map"
BASE_FRAME = "base_link"

CAMERA_TOPICS = {
    "/cam6/compressed": "front",
    "/cam3/compressed": "left",
    "/cam0/compressed": "right",
    "/cam5/compressed": "rear",
}
LIDAR_TOPICS = {
    "/rslidar_points_back": "back",
    "/rslidar_points_front": "front",
    "/rslidar_points_left": "left",
    "/rslidar_points_mid": "mid",
    "/rslidar_points_right": "right",
}
OBJECT_COLORS = (
    (1.00, 0.35, 0.25, 1.0),
    (0.20, 0.90, 0.40, 1.0),
    (0.25, 0.60, 1.00, 1.0),
    (0.95, 0.85, 0.20, 1.0),
    (0.80, 0.40, 0.95, 1.0),
    (0.35, 0.90, 0.90, 1.0),
)
TRAIL_COLOR = (0.2, 0.9, 1.0, 1.0)
TRAJECTORY_COLOR = (0.25, 1.0, 0.45, 1.0)
OBJECT_LIFETIME_NS = 500_000_000  # 障碍物半秒内无更新就消失，避免 3D 面板留残影


def _column_key(name):
    """表头是“中文(english_name)”，取括号里的英文列名。"""
    if "(" in name and name.endswith(")"):
        return name[name.rindex("(") + 1:-1]
    return name


def read_records(path):
    """读 CSV（UTF-8 BOM），返回按英文列名索引的字典列表。"""
    with open(path, newline="", encoding="utf-8-sig") as handle:
        rows = list(csv.reader(handle))
    if not rows:
        return []
    header = [_column_key(name) for name in rows[0]]
    records = []
    for row in rows[1:]:
        if not row:
            continue
        records.append({key: (row[i] if i < len(row) else "") for i, key in enumerate(header)})
    return records


def _f(record, key):
    value = record.get(key)
    try:
        return float(value)
    except (TypeError, ValueError):
        return 0.0


def _optional_f(record, key):
    value = record.get(key)
    if value is None or str(value).strip() == "":
        return None
    try:
        return float(value)
    except ValueError:
        return None


def _f_int(record, key):
    try:
        return int(float(record.get(key)))
    except (TypeError, ValueError):
        return 0


def _ns(stamp_sec):
    return int(round(stamp_sec * 1e9))


def _yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def _polygon(text):
    """polygon_or_bbox: `x:y;x:y;x:y;x:y`（地图坐标，已旋转）。"""
    points = []
    for chunk in (text or "").split(";"):
        if ":" not in chunk:
            continue
        try:
            x, y = chunk.split(":", 1)
            points.append((float(x), float(y), 0.05))
        except ValueError:
            continue
    return points


def _obstacle_entity(ns, record):
    color = OBJECT_COLORS[_f_int(record, "type_code") % len(OBJECT_COLORS)]
    lines = []
    polygon = _polygon(record.get("polygon_or_bbox"))
    if len(polygon) >= 3:
        lines.append(fm.line_primitive(polygon, color, thickness=0.06, line_type=1))
    label = (f"{record.get('type_name', '').strip() or 'obj'}"
             f"#{record.get('object_id', '').strip()} {_f(record, 'speed_mps'):.1f}m/s")
    height = max(_f(record, "height_m"), 1.2)
    texts = [fm.text_primitive(
        (_f(record, "map_x_m"), _f(record, "map_y_m"), height + 0.8), label, color)]
    return fm.scene_entity(
        MAP_FRAME, ns, "obj_" + record.get("object_id", "").strip(),
        lines=lines, texts=texts, lifetime_ns=OBJECT_LIFETIME_NS)


def _build_image(ns, path):
    with open(path, "rb") as handle:
        return fm.compressed_image(ns, BASE_FRAME, handle.read())


def extract_videos(rows, dataset_root, tmpdir, only_front, verbose=True):
    """按话题分组抽帧，返回 ([(ns, 相机名, jpg 路径)], 帧数不一致记录)。"""
    by_topic = {}
    for record in rows:
        topic = (record.get("ros_topic") or "").strip()
        if topic in CAMERA_TOPICS:
            by_topic.setdefault(topic, []).append(record)

    frames = []
    mismatch = {}
    for topic, records in sorted(by_topic.items()):
        camera = CAMERA_TOPICS[topic]
        if only_front and camera != "front":
            continue
        records.sort(key=lambda r: _f(r, "frame_index"))
        mp4 = os.path.join(dataset_root, (records[0].get("mp4_rel_path") or "").strip())
        outdir = os.path.join(tmpdir, camera)
        os.makedirs(outdir, exist_ok=True)
        if verbose:
            print(f"  抽帧 {os.path.basename(mp4)} → {camera}", file=sys.stderr)
        subprocess.run(
            ["ffmpeg", "-v", "error", "-y", "-i", mp4, "-vsync", "0", "-q:v", "3",
             os.path.join(outdir, "%06d.jpg")],
            check=True)
        files = sorted(os.path.join(outdir, name) for name in os.listdir(outdir)
                       if name.endswith(".jpg"))
        if len(files) != len(records):
            mismatch[camera] = [len(files), len(records)]
            print(f"  警告：{camera} 抽帧数 {len(files)} 与 CSV 行数 {len(records)} 不一致，"
                  f"按较小值配对", file=sys.stderr)
        for path, record in zip(files, records):
            frames.append((_ns(_f(record, "header_stamp_s")), camera, path))
    return frames, mismatch


def convert(dataset_root, output, max_frames=0, lidar_mode="auto", virtual_points=4000,
            cameras="all", with_video=True, strict_pcd=False, verbose=True):
    started = time.time()

    ego = read_records(os.path.join(dataset_root, "csv", "vehicle_driving_status.csv"))
    ego.sort(key=lambda r: _f(r, "record_ts_s"))
    if max_frames:
        ego = ego[:max_frames]
    cut_ns = _ns(_f(ego[-1], "record_ts_s")) if (max_frames and ego) else None

    def within(ns):
        return cut_ns is None or ns <= cut_ns

    source = make_source(lidar_mode, dataset_root, virtual_points, strict_pcd)
    cloud_rows = read_records(os.path.join(dataset_root, "csv", "pointcloud_timestamps.csv"))
    if strict_pcd and source.kind == "pcd":
        # 先做一次存在性预检，避免写到一半才因为缺文件抛错留下残缺 mcap
        for record in cloud_rows:
            rel = (record.get("pcd_rel_path") or "").strip()
            if not rel or not os.path.isfile(os.path.join(dataset_root, rel)):
                raise FileNotFoundError(f"PCD 缺失（--strict-pcd）: {rel}")
    if source.kind == "virtual":
        print("=" * 78, file=sys.stderr)
        print("警告：原始 .pcd 缺失，本次使用【虚拟点云】占位（点数按对数上限截断，"
              f"最多 {source.max_points} 点/帧）。", file=sys.stderr)
        print("     几何为确定性生成的假数据，不代表真实场景；真实点云到位后用 --lidar auto 自动切换。",
              file=sys.stderr)
        print("=" * 78, file=sys.stderr)
    elif source.kind == "none":
        print("提示：--lidar none，不写点云消息。", file=sys.stderr)

    descriptor = fodo.descriptor_with_odometry(os.path.join(WAYMO, "foxproto", "foxglove.desc"))
    writer = McapWriter(output, chunk_size=8 * 1024 * 1024, library="datasample2mcap")
    schemas = {}
    for name in ("PointCloud", "CompressedImage", "FrameTransforms", "SceneUpdate"):
        schemas[name] = writer.add_schema("foxglove." + name, "protobuf", descriptor)
    schemas["Odometry"] = writer.add_schema("foxglove.Odometry", "protobuf", descriptor)

    channel_specs = [
        ("loc", "/localization/kinematic_state", "Odometry"),
        ("vel", "/vehicle/status/velocity", "Odometry"),
        ("speed_cmd", "/planning/speed_cmd", "Odometry"),
        ("ctrl_speed", "/control/speed_target", "Odometry"),
        ("objects", "/perception/object_recognition/objects", "SceneUpdate"),
        ("trajectory", "/planning/trajectory", "SceneUpdate"),
        ("trail", "/ego/trail", "SceneUpdate"),
        ("tf", "/tf", "FrameTransforms"),
    ]
    for name in LIDAR_TOPICS.values():
        channel_specs.append(("lidar:" + name, f"/sensing/lidar/{name}/pointcloud", "PointCloud"))
    for name in CAMERA_TOPICS.values():
        channel_specs.append(("cam:" + name, f"/sensing/camera/{name}/image", "CompressedImage"))

    channels = {}
    topics = {}
    for key, topic, schema_name in channel_specs:
        channels[key] = writer.add_channel(topic, schemas[schema_name], "protobuf")
        topics[key] = topic

    events = []  # (ns, 序号, 通道键, 构造函数, 参数)

    def add(ns, key, build, *args):
        events.append((ns, len(events), key, build, args))

    def build_cloud(ns, record):
        data = source.cloud(record)
        if not data:
            return None
        return fm.point_cloud(ns, BASE_FRAME, data)

    # 自车位姿 / 车速 / tf / 历史轨迹
    trail = []
    for record in ego:
        ns = _ns(_f(record, "record_ts_s"))
        position = (_f(record, "loc_map_x_m"), _f(record, "loc_map_y_m"),
                    _f(record, "loc_map_z_m"))
        yaw_deg = _optional_f(record, "loc_math_angle_deg")
        if yaw_deg is None:
            yaw_deg = 90.0 - _f(record, "loc_heading_deg")  # 北零顺时针 → 东零逆时针
        rotation = _yaw_quaternion(math.radians(yaw_deg))
        wheel_speed = _f(record, "can_wheel_speed_mps")
        add(ns, "loc", fodo.odometry, ns, MAP_FRAME, position, rotation, wheel_speed)
        add(ns, "vel", fodo.odometry, ns, MAP_FRAME, position, rotation, wheel_speed)
        add(ns, "speed_cmd", fodo.odometry, ns, MAP_FRAME, position, rotation,
            _f(record, "plan_target_speed_mps"))
        add(ns, "ctrl_speed", fodo.odometry, ns, MAP_FRAME, position, rotation,
            _f(record, "ctrl_target_speed_mps"))
        add(ns, "tf", fm.frame_transforms,
            [fm.frame_transform(ns, MAP_FRAME, BASE_FRAME, position, rotation)])
        trail.append(position)
        add(ns, "trail", fm.scene_update,
            [fm.scene_entity(MAP_FRAME, ns, "ego_trail", lines=[
                fm.line_primitive(list(trail), TRAIL_COLOR, thickness=0.18,
                                  line_type=0, scale_invariant=True)])])

    # 障碍物：同一时间戳合并成一条 SceneUpdate
    by_stamp = {}
    for record in read_records(os.path.join(dataset_root, "csv", "obstacles_detail.csv")):
        ns = _ns(_f(record, "obs_ts_s"))
        if within(ns):
            by_stamp.setdefault(ns, []).append(record)
    for ns, records in by_stamp.items():
        add(ns, "objects", fm.scene_update, [_obstacle_entity(ns, r) for r in records])

    # 规划轨迹：起点/中点/终点画 LINE_STRIP，几何为空则只留通道
    for record in read_records(os.path.join(dataset_root, "csv", "planned_paths.csv")):
        ns = _ns(_f(record, "path_ts_s"))
        if not within(ns):
            continue
        points = []
        for x_key, y_key in (("start_x_m", "start_y_m"), ("mid_x_m", "mid_y_m"),
                             ("end_x_m", "end_y_m")):
            x, y = _optional_f(record, x_key), _optional_f(record, y_key)
            if x is not None and y is not None:
                points.append((x, y, 0.05))
        if len(points) < 2:
            continue
        add(ns, "trajectory", fm.scene_update,
            [fm.scene_entity(MAP_FRAME, ns, "plan_trajectory", lines=[
                fm.line_primitive(points, TRAJECTORY_COLOR, thickness=0.12,
                                  line_type=0, scale_invariant=True)])])

    # 点云
    for record in cloud_rows:
        ns = _ns(_f(record, "header_stamp_s"))
        if not within(ns):
            continue
        name = LIDAR_TOPICS.get((record.get("ros_topic") or "").strip())
        if name is None:
            continue
        add(ns, "lidar:" + name, build_cloud, ns, record)

    # 视频：ffmpeg 一次抽全帧后与 CSV 行按序配对
    mismatch = {}
    if with_video:
        tmpdir = tempfile.mkdtemp(prefix="datasample2mcap_")
        try:
            rows = read_records(os.path.join(dataset_root, "csv", "video_timestamps.csv"))
            frames, mismatch = extract_videos(
                rows, dataset_root, tmpdir, cameras == "front", verbose)
            for ns, camera, path in frames:
                if within(ns):
                    add(ns, "cam:" + camera, _build_image, ns, path)
            events.sort(key=lambda item: (item[0], item[1]))
            counts, start_ns, end_ns = _write_events(writer, channels, events)
        finally:
            shutil.rmtree(tmpdir, ignore_errors=True)
    else:
        events.sort(key=lambda item: (item[0], item[1]))
        counts, start_ns, end_ns = _write_events(writer, channels, events)

    writer.close()
    elapsed = time.time() - started
    size = os.path.getsize(output)

    if verbose:
        print(f"\n完成：{output} ({size / 1e6:.1f} MB, {elapsed:.1f}s, 自车 {len(ego)} 帧)",
              file=sys.stderr)
        print(f"时间范围：{start_ns / 1e9:.6f} ~ {end_ns / 1e9:.6f}", file=sys.stderr)
        for key, _, _ in channel_specs:
            print(f"  {topics[key]:48s} {counts.get(key, 0):6d}", file=sys.stderr)
        print(f"点云来源：{source.kind}", file=sys.stderr)

    sidecar = {
        "dataset_path": os.path.abspath(dataset_root),
        "output": os.path.abspath(output),
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "frames": len(ego),
        "max_frames": max_frames,
        "time_range_ns": [start_ns, end_ns],
        "channels": {topics[key]: counts.get(key, 0) for key, _, _ in channel_specs},
        "pointcloud_source": source.kind,
        "pointcloud_virtual": source.kind == "virtual",
        "pointcloud_note": {
            "virtual": "原始 .pcd 缺失，点云为虚拟占位几何，不代表真实场景",
            "pcd": "来自数据集 PCD 文件",
            "none": "未写入点云消息（--lidar none）",
        }[source.kind],
        "pointcloud_virtual_max_points": (source.max_points
                                          if source.kind == "virtual" else None),
        "video_frame_mismatch": mismatch,
        "camera_subset": cameras,
        "duration_sec": round(elapsed, 2),
        "mcap_bytes": size,
    }
    with open(output + ".json", "w", encoding="utf-8") as handle:
        json.dump(sidecar, handle, ensure_ascii=False, indent=2)
    return len(ego)


def _write_events(writer, channels, events):
    """按时间单调不减的顺序写消息，返回 (各通道消息数, 起始 ns, 结束 ns)。"""
    counts = {}
    start_ns = end_ns = None
    for ns, _, key, build, args in events:
        payload = build(*args)
        if payload is None:
            continue
        writer.write_message(channels[key], ns, payload)
        counts[key] = counts.get(key, 0) + 1
        start_ns = ns if start_ns is None or ns < start_ns else start_ns
        end_ns = ns if end_ns is None or ns > end_ns else end_ns
    return counts, start_ns or 0, end_ns or 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="data-sample → MCAP（Foxglove 回放）")
    parser.add_argument("dataset_root", help="数据集根目录（含 manifest.yaml / csv / videos）")
    parser.add_argument("-o", "--output", required=True, help="输出 .mcap")
    parser.add_argument("--max-frames", type=int, default=0, help="只处理前 N 个自车采样（0=全部）")
    parser.add_argument("--lidar", choices=("auto", "pcd", "virtual", "none"), default="auto",
                        help="点云来源（auto=有 pcd 用 pcd，否则虚拟）")
    parser.add_argument("--virtual-points", type=int, default=4000, help="虚拟点云每帧点数上限")
    parser.add_argument("--cameras", choices=("all", "front"), default="all")
    parser.add_argument("--no-video", action="store_true", help="不写相机图像")
    parser.add_argument("--strict-pcd", action="store_true", help="PCD 缺失或格式错误时直接报错")
    args = parser.parse_args(argv)
    convert(args.dataset_root, args.output, args.max_frames, args.lidar, args.virtual_points,
            args.cameras, not args.no_video, args.strict_pcd)


if __name__ == "__main__":
    main()
