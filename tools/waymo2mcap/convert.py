"""Waymo tfrecord → MCAP（Foxglove schema 编码）。

用途：只为验证 Foxglove 能否覆盖自研可视化能力（P0），不是正式数据契约。
正式通道命名与传感器配置以 `docs/TASKS.md` 记录的 data-sample 为准。

用法：
    python3 tools/waymo2mcap/convert.py 数据.tfrecord -o out.mcap [--max-frames 20]
"""

import argparse
import math
import os
import sys
import time
from array import array

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fox_msgs as fm
import waymo_decode as wd
from mcap_writer import McapWriter

MAP_FRAME = "map"
VEHICLE_FRAME = "vehicle"

LIDAR_FRAME = {
    "top": "top_lidar",
    "front": "front_lidar",
    "side_left": "side_left_lidar",
    "side_right": "side_right_lidar",
    "rear": "rear_lidar",
}
CAMERA_FRAME = {
    "front": "front_camera",
    "front_left": "front_left_camera",
    "front_right": "front_right_camera",
    "side_left": "side_left_camera",
    "side_right": "side_right_camera",
}

BOX_COLORS = {
    "vehicle": (1.0, 0.55, 0.1, 1.0),
    "pedestrian": (0.2, 0.9, 0.4, 1.0),
    "cyclist": (0.2, 0.6, 1.0, 1.0),
    "sign": (0.9, 0.9, 0.2, 1.0),
    "unknown": (0.7, 0.7, 0.7, 1.0),
}

MAP_COLORS = {
    "lane": (0.55, 0.55, 0.55, 1.0),
    "road_line": (0.95, 0.95, 0.95, 1.0),
    "road_edge": (0.85, 0.7, 0.35, 1.0),
    "crosswalk": (0.3, 0.85, 0.9, 1.0),
    "stop_sign": (1.0, 0.25, 0.25, 1.0),
    "speed_bump": (0.9, 0.5, 0.9, 1.0),
    "driveway": (0.5, 0.8, 0.5, 1.0),
}

BOX_EDGES = (
    (0, 1), (1, 3), (3, 2), (2, 0),
    (4, 5), (5, 7), (7, 6), (6, 4),
    (0, 4), (1, 5), (2, 6), (3, 7),
)


def _mat_inv_rigid(m):
    """刚体 4x4 求逆（行主序）。"""
    r = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]]
    t = [m[3], m[7], m[11]]
    out = [0.0] * 16
    for i in range(3):
        for j in range(3):
            out[i * 4 + j] = r[j][i]
        out[i * 4 + 3] = -sum(r[j][i] * t[j] for j in range(3))
    out[15] = 1.0
    return out


def _mat_mul(a, b):
    out = [0.0] * 16
    for i in range(4):
        for j in range(4):
            out[i * 4 + j] = sum(a[i * 4 + k] * b[k * 4 + j] for k in range(4))
    return out


def _apply(m, p):
    x, y, z = p
    return (
        m[0] * x + m[1] * y + m[2] * z + m[3],
        m[4] * x + m[5] * y + m[6] * z + m[7],
        m[8] * x + m[9] * y + m[10] * z + m[11],
    )


def box_corners(label):
    cx, cy, cz = label["center"]
    hl, hw, hh = label["length"] / 2.0, label["width"] / 2.0, label["height"] / 2.0
    ch, sh = math.cos(label["heading"]), math.sin(label["heading"])
    corners = []
    for sx, sy, sz in (
        (-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
        (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1),
    ):
        lx, ly = sx * hl, sy * hw
        corners.append((cx + ch * lx - sh * ly, cy + sh * lx + ch * ly, cz + sz * hh))
    return corners


def box_lines(label):
    corners = box_corners(label)
    points = []
    for a, b in BOX_EDGES:
        points.append(corners[a])
        points.append(corners[b])
    color = BOX_COLORS.get(label["type"], BOX_COLORS["unknown"])
    return fm.line_primitive(points, color, thickness=0.06, line_type=2, scale_invariant=True)


def map_lines(feature, rebase=None):
    color = MAP_COLORS.get(feature["kind"], (0.7, 0.7, 0.7, 1.0))
    points = feature["points"]
    if rebase is not None:
        points = [_apply(rebase, p) for p in points]
    points = [(x, y, z + 0.02) for x, y, z in points]
    line_type = 0
    if feature["kind"] in ("crosswalk", "speed_bump", "driveway") and len(points) > 2:
        line_type = 1
    return fm.line_primitive(points, color, thickness=0.12, line_type=line_type, scale_invariant=True)


def convert(paths, output, max_frames=0, max_range=0.0, point_stride=1, with_images=True,
            with_map=True, chunk_size_mb=8, verbose=True):
    descriptor = open(os.path.join(HERE, "foxproto", "foxglove.desc"), "rb").read()
    writer = McapWriter(output, chunk_size=chunk_size_mb * 1024 * 1024, profile="", library="waymo2mcap")
    schemas = {}
    for name in ("PointCloud", "CompressedImage", "FrameTransforms", "PoseInFrame", "SceneUpdate"):
        schemas[name] = writer.add_schema("foxglove." + name, "protobuf", descriptor)

    channels = {}
    for name in wd.LIDAR_NAMES.values():
        channels["lidar:" + name] = writer.add_channel(
            "/lidar/" + name, schemas["PointCloud"], "protobuf")
    channels["tf"] = writer.add_channel("/tf", schemas["FrameTransforms"], "protobuf")
    channels["ego"] = writer.add_channel("/ego/pose", schemas["PoseInFrame"], "protobuf")
    channels["boxes"] = writer.add_channel("/labels/boxes", schemas["SceneUpdate"], "protobuf")
    channels["map"] = writer.add_channel("/map/features", schemas["SceneUpdate"], "protobuf")
    channels["trail"] = writer.add_channel("/ego/trail", schemas["SceneUpdate"], "protobuf")

    trail = []
    rebase = None
    start = time.time()
    frame_count = 0
    for path in paths:
        for raw in wd.read_records(path):
            if max_frames and frame_count >= max_frames:
                break
            frame = wd.decode_frame(raw)
            ns = int(frame.timestamp_micros) * 1000
            calib = frame.context

            transforms = []
            pose_map = frame.pose
            if frame.pose:
                # 把 map 原点平移到首帧自车位置：Waymo 全局坐标离原点几十公里，
                # 不改的话 Foxglove 默认机位停在原点看不到任何数据。
                if rebase is None:
                    rebase = _mat_inv_rigid(frame.pose)
                pose_map = _mat_mul(rebase, frame.pose)
                transforms.append(
                    fm.frame_transform(
                        ns, MAP_FRAME, VEHICLE_FRAME,
                        (pose_map[3], pose_map[7], pose_map[11]),
                        wd.rotation_to_quaternion(pose_map),
                    )
                )
                trail.append((pose_map[3], pose_map[7], pose_map[11]))
            for name, lidar in calib.lidars.items():
                m = lidar["extrinsic"]
                if not m:
                    continue
                transforms.append(
                    fm.frame_transform(
                        ns, VEHICLE_FRAME, LIDAR_FRAME[name],
                        (m[3], m[7], m[11]), wd.rotation_to_quaternion(m),
                    )
                )
            for name, camera in calib.cameras.items():
                m = camera["extrinsic"]
                if not m:
                    continue
                transforms.append(
                    fm.frame_transform(
                        ns, VEHICLE_FRAME, CAMERA_FRAME[name],
                        (m[3], m[7], m[11]), wd.rotation_to_quaternion(m),
                    )
                )
            writer.write_message(channels["tf"], ns, fm.frame_transforms(transforms))

            for laser in frame.lasers:
                name = laser["name"]
                if not laser["range_image"]:
                    continue
                points = wd.range_image_points(laser["range_image"], name, calib.lidars[name])
                if max_range > 0.0:
                    points = _range_filter(points, max_range)
                if point_stride > 1:
                    points = _stride_filter(points, point_stride)
                writer.write_message(
                    channels["lidar:" + name], ns,
                    fm.point_cloud(ns, LIDAR_FRAME[name], points.tobytes()),
                )

            if with_images:
                for image in frame.images:
                    if not image["jpeg"]:
                        continue
                    key = "camera:" + image["name"]
                    if key not in channels:
                        channels[key] = writer.add_channel(
                            "/camera/" + image["name"], schemas["CompressedImage"], "protobuf")
                    writer.write_message(
                        channels[key], ns,
                        fm.compressed_image(ns, CAMERA_FRAME[image["name"]], image["jpeg"]),
                    )

            if pose_map:
                writer.write_message(
                    channels["ego"], ns,
                    fm.pose_in_frame(
                        ns, MAP_FRAME,
                        (pose_map[3], pose_map[7], pose_map[11]),
                        wd.rotation_to_quaternion(pose_map),
                    ),
                )
                writer.write_message(
                    channels["trail"], ns,
                    fm.scene_update(
                        [fm.scene_entity(MAP_FRAME, ns, "ego_trail", lines=[
                            fm.line_primitive(trail, (0.2, 0.9, 1.0, 1.0), thickness=0.18,
                                              line_type=0, scale_invariant=True)
                        ])]
                    ),
                )

            lines = [box_lines(label) for label in frame.labels
                     if label["length"] > 0.0 and label["width"] > 0.0 and label["height"] > 0.0]
            writer.write_message(
                channels["boxes"], ns,
                fm.scene_update([fm.scene_entity(VEHICLE_FRAME, ns, "detections", lines=lines)]),
            )

            if with_map and frame.map_features:
                writer.write_message(
                    channels["map"], ns,
                    fm.scene_update([fm.scene_entity(
                        MAP_FRAME, ns, "map_features",
                        lines=[map_lines(feature, rebase) for feature in frame.map_features])]),
                )

            frame_count += 1
            if verbose and frame_count % 10 == 0:
                elapsed = time.time() - start
                print(f"  {frame_count} 帧, {elapsed:.1f}s, {elapsed / frame_count:.2f}s/帧",
                      file=sys.stderr)
    writer.close()
    if verbose:
        print(f"完成：{output} ({os.path.getsize(output) / 1e6:.0f} MB, {frame_count} 帧)",
              file=sys.stderr)
    return frame_count


def _range_filter(points, max_range):
    out = array("f")
    limit = max_range * max_range
    for i in range(0, len(points), 4):
        x, y, z = points[i], points[i + 1], points[i + 2]
        if x * x + y * y + z * z <= limit:
            out.append(x)
            out.append(y)
            out.append(z)
            out.append(points[i + 3])
    return out


def _stride_filter(points, stride):
    out = array("f")
    for i in range(0, len(points) // 4, stride):
        out.extend(points[4 * i:4 * i + 4])
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description="Waymo tfrecord → MCAP（Foxglove 验证用）")
    parser.add_argument("inputs", nargs="+", help="tfrecord 文件")
    parser.add_argument("-o", "--output", required=True, help="输出 .mcap")
    parser.add_argument("--max-frames", type=int, default=0, help="最多转换多少帧（0=全部）")
    parser.add_argument("--max-range", type=float, default=0.0, help="丢弃超过该距离的点（米，0=不限）")
    parser.add_argument("--point-stride", type=int, default=1, help="点云抽样步长（1=不抽样）")
    parser.add_argument("--no-images", action="store_true", help="不写相机图像")
    parser.add_argument("--no-map", action="store_true", help="不写地图要素")
    parser.add_argument("--chunk-size-mb", type=int, default=8)
    args = parser.parse_args(argv)
    convert(args.inputs, args.output, args.max_frames, args.max_range, args.point_stride,
            not args.no_images, not args.no_map, args.chunk_size_mb)


if __name__ == "__main__":
    main()
