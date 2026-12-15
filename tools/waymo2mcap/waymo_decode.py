"""Waymo Open Dataset（Perception v1.6 风格）tfrecord 解码，只用标准库。

只解码可视化需要的部分：雷达 range image、相机 JPEG、3D 框、地图要素、自车位姿与标定。
字段号对应 waymo_open_dataset/{dataset,label}.proto 与 protos/map.proto。
"""

import math
import struct
import zlib
from array import array

import protowire

LIDAR_NAMES = {1: "top", 2: "front", 3: "side_left", 4: "side_right", 5: "rear"}

# 各激光雷达 range image 第 0 列的方位角（度），由 camera_projection 真值反推：
# az(col) = AZIMUTH_ZERO_DEG - 360 * col / W。实测同一段内逐帧稳定在 0.01° 量级。
AZIMUTH_ZERO_DEG = {
    "top": 31.40,
    "front": 182.08,
    "side_left": 91.34,
    "side_right": 271.15,
    "rear": 359.50,
}
CAMERA_NAMES = {
    1: "front",
    2: "front_left",
    3: "front_right",
    4: "side_left",
    5: "side_right",
    6: "rear_left",
    7: "rear",
    8: "rear_right",
}
LABEL_TYPES = {0: "unknown", 1: "vehicle", 2: "pedestrian", 3: "sign", 4: "cyclist"}


def read_records(path):
    """逐个产出 tfrecord 里的原始 proto 字节。"""
    with open(path, "rb") as f:
        while True:
            header = f.read(12)
            if not header:
                return
            length, _ = struct.unpack("<QI", header)
            data = f.read(length)
            f.seek(4, 1)  # 跳过 tfrecord 的 crc
            yield data


def _first_bytes(mapping, field):
    return protowire.first(mapping, field, b"")


def decode_transform(raw):
    mapping = protowire.parse(raw)
    values = mapping.get(1, [])
    if not values:
        return None
    data = b"".join(values)
    return struct.unpack(f"<{len(data) // 8}d", data)


def _matrix_dims(raw):
    """MatrixShape{repeated int32 dims = 1} → (H, W)；兼容非 packed 与 packed 两种写法。"""
    mapping = protowire.parse(raw)
    dims = []
    for value in mapping.get(1, []):
        if isinstance(value, int):
            dims.append(value)
            continue
        pos = 0
        while pos < len(value):
            item, pos = protowire._read_varint(value, pos)
            dims.append(item)
    return dims


def decode_matrix_float(raw):
    """MatrixFloat{repeated float data = 1 [packed]} → (dims, array('f'))。"""
    mapping = protowire.parse(raw)
    packed = b"".join(mapping.get(1, []))
    values = array("f")
    values.frombytes(packed)
    dims = _matrix_dims(_first_bytes(mapping, 2)) if 2 in mapping else []
    return dims, values


class Calibration:
    def __init__(self):
        self.cameras = {}  # name -> dict(intrinsic, extrinsic, width, height)
        self.lidars = {}  # name -> dict(inclinations, extrinsic, inclination_min/max)


def decode_context(raw):
    mapping = protowire.parse(raw)
    calib = Calibration()
    for cam_raw in mapping.get(2, []):
        cam = protowire.parse(cam_raw)
        name = CAMERA_NAMES.get(protowire.first(cam, 1, 0), "unknown")
        intrinsic = []
        if 2 in cam:
            data = b"".join(cam[2])
            intrinsic = list(struct.unpack(f"<{len(data) // 8}d", data))
        calib.cameras[name] = {
            "intrinsic": intrinsic,
            "extrinsic": decode_transform(_first_bytes(cam, 3)),
            "width": protowire.signed32(protowire.first(cam, 4, 0)),
            "height": protowire.signed32(protowire.first(cam, 5, 0)),
        }
    for lidar_raw in mapping.get(3, []):
        lidar = protowire.parse(lidar_raw)
        name = LIDAR_NAMES.get(protowire.first(lidar, 1, 0), "unknown")
        inclinations = []
        if 2 in lidar:
            data = b"".join(lidar[2])
            inclinations = list(struct.unpack(f"<{len(data) // 8}d", data))
        calib.lidars[name] = {
            "inclinations": inclinations,
            "inclination_min": protowire.dbl(lidar, 3),
            "inclination_max": protowire.dbl(lidar, 4),
            "extrinsic": decode_transform(_first_bytes(lidar, 5)),
        }
    return calib


class Frame:
    __slots__ = (
        "context",
        "timestamp_micros",
        "pose",
        "images",
        "lasers",
        "labels",
        "map_features",
        "map_pose_offset",
    )


def decode_labels(raw_list):
    labels = []
    for raw in raw_list:
        label = protowire.parse(raw)
        box = protowire.parse(_first_bytes(label, 1)) if 1 in label else {}
        type_id = protowire.first(label, 3, 0)
        labels.append(
            {
                "id": _first_bytes(label, 4).decode("utf-8", "replace"),
                "type": LABEL_TYPES.get(type_id, "unknown"),
                "center": (
                    protowire.dbl(box, 1),
                    protowire.dbl(box, 2),
                    protowire.dbl(box, 3),
                ),
                "length": protowire.dbl(box, 5),
                "width": protowire.dbl(box, 4),
                "height": protowire.dbl(box, 6),
                "heading": protowire.dbl(box, 7),
            }
        )
    return labels


def decode_map_features(raw_list):
    features = []
    for raw in raw_list:
        feature = protowire.parse(raw)
        item = {"id": protowire.first(feature, 1, 0), "kind": "unknown", "points": ()}
        if 3 in feature:  # LaneCenter，polyline = 8
            lane = protowire.parse(_first_bytes(feature, 3))
            points = []
            for point_raw in lane.get(8, []):
                point = protowire.parse(point_raw)
                points.append(
                    (
                        protowire.dbl(point, 1),
                        protowire.dbl(point, 2),
                        protowire.dbl(point, 3),
                    )
                )
            item.update(kind="lane", points=points)
        elif 4 in feature:  # RoadLine，polyline = 2
            line = protowire.parse(_first_bytes(feature, 4))
            points = []
            for point_raw in line.get(2, []):
                point = protowire.parse(point_raw)
                points.append(
                    (
                        protowire.dbl(point, 1),
                        protowire.dbl(point, 2),
                        protowire.dbl(point, 3),
                    )
                )
            item.update(kind="road_line", points=points, line_type=protowire.first(line, 1, 0))
        elif 5 in feature:  # RoadEdge，polyline = 2
            edge = protowire.parse(_first_bytes(feature, 5))
            points = []
            for point_raw in edge.get(2, []):
                point = protowire.parse(point_raw)
                points.append(
                    (
                        protowire.dbl(point, 1),
                        protowire.dbl(point, 2),
                        protowire.dbl(point, 3),
                    )
                )
            item.update(kind="road_edge", points=points)
        elif 7 in feature:  # StopSign
            sign = protowire.parse(_first_bytes(feature, 7))
            position = protowire.parse(_first_bytes(sign, 2)) if 2 in sign else {}
            item.update(
                kind="stop_sign",
                points=[
                    (
                        protowire.dbl(position, 1),
                        protowire.dbl(position, 2),
                        protowire.dbl(position, 3),
                    )
                ],
            )
        elif 8 in feature or 9 in feature or 10 in feature:  # Crosswalk / SpeedBump / Driveway
            field = 8 if 8 in feature else (9 if 9 in feature else 10)
            kind = {8: "crosswalk", 9: "speed_bump", 10: "driveway"}[field]
            polygon = protowire.parse(_first_bytes(feature, field))
            points = []
            for point_raw in polygon.get(1, []):
                point = protowire.parse(point_raw)
                points.append(
                    (
                        protowire.dbl(point, 1),
                        protowire.dbl(point, 2),
                        protowire.dbl(point, 3),
                    )
                )
            item.update(kind=kind, points=points)
        if item["points"]:
            features.append(item)
    return features


def decode_frame(raw):
    mapping = protowire.parse(raw)
    frame = Frame()
    frame.context = decode_context(_first_bytes(mapping, 1)) if 1 in mapping else Calibration()
    frame.timestamp_micros = protowire.first(mapping, 2, 0)
    frame.pose = decode_transform(_first_bytes(mapping, 3)) if 3 in mapping else None

    frame.images = []
    for image_raw in mapping.get(4, []):
        image = protowire.parse(image_raw)
        frame.images.append(
            {
                "name": CAMERA_NAMES.get(protowire.first(image, 1, 0), "unknown"),
                "jpeg": _first_bytes(image, 2),
                "pose": decode_transform(_first_bytes(image, 3)) if 3 in image else None,
                "pose_timestamp": protowire.first(image, 5, 0.0),
            }
        )

    frame.lasers = []
    for laser_raw in mapping.get(5, []):
        laser = protowire.parse(laser_raw)
        ri1 = protowire.parse(_first_bytes(laser, 2)) if 2 in laser else {}
        frame.lasers.append(
            {
                "name": LIDAR_NAMES.get(protowire.first(laser, 1, 0), "unknown"),
                "range_image": _first_bytes(ri1, 2),
                "has_pose": 4 in ri1,
            }
        )

    frame.labels = decode_labels(mapping.get(6, []))
    frame.map_features = decode_map_features(mapping.get(10, []))
    offset = protowire.parse(_first_bytes(mapping, 11)) if 11 in mapping else None
    frame.map_pose_offset = (
        (
            protowire.dbl(offset, 1),
            protowire.dbl(offset, 2),
            protowire.dbl(offset, 3),
        )
        if offset
        else None
    )
    return frame


def range_image_points(range_image_bytes, lidar_name, calibration, azimuth_zero_deg=None):
    """range image → [x,y,z,intensity] 的 array('f')，点保持在雷达自身坐标系。

    角度映射由 camera_projection 真值反推得到（见 docs/TASKS.md）：
    - 仰角：给定 beam_inclinations 时按行倒序使用；否则从 inclination_max 线性降到
      inclination_min（短距补盲雷达 200×600，垂直 -90°…+30°）；
    - 方位角：az = az0 - 2π·col/W，az0 为各激光雷达固定的编码器相位（实测每段一致）。
    """
    dims, values = decode_matrix_float(zlib.decompress(range_image_bytes))
    channels = 4
    total = len(values) // channels
    height = dims[0] if len(dims) >= 2 else len(calibration["inclinations"])
    width = total // height

    inclinations = calibration["inclinations"]
    if inclinations and len(inclinations) == height:
        elevations = list(reversed(inclinations))
    else:
        hi = calibration["inclination_max"]
        lo = calibration["inclination_min"]
        step = (hi - lo) / (height - 1) if height > 1 else 0.0
        elevations = [hi - step * row for row in range(height)]

    if azimuth_zero_deg is None:
        azimuth_zero_deg = AZIMUTH_ZERO_DEG.get(lidar_name, 0.0)
    az0 = math.radians(azimuth_zero_deg)
    az_step = 2.0 * math.pi / width
    sin_az = [math.sin(az0 - az_step * col) for col in range(width)]
    cos_az = [math.cos(az0 - az_step * col) for col in range(width)]
    sin_el = [math.sin(e) for e in elevations]
    cos_el = [math.cos(e) for e in elevations]

    out = array("f")
    append = out.append
    idx = 0
    for row in range(height):
        se = sin_el[row]
        ce = cos_el[row]
        for col in range(width):
            base = idx * channels
            distance = values[base]
            idx += 1
            if distance <= 0.0:
                continue
            intensity = values[base + 1]
            append(distance * ce * cos_az[col])
            append(distance * ce * sin_az[col])
            append(distance * se)
            append(intensity)
    return out


def rotation_to_quaternion(matrix):
    """行主序 4x4 → (x, y, z, w)。"""
    m = matrix
    trace = m[0] + m[5] + m[10]
    if trace > 0.0:
        s = (trace + 1.0) ** 0.5 * 2.0
        w = 0.25 * s
        x = (m[9] - m[6]) / s
        y = (m[2] - m[8]) / s
        z = (m[4] - m[1]) / s
    elif m[0] > m[5] and m[0] > m[10]:
        s = (1.0 + m[0] - m[5] - m[10]) ** 0.5 * 2.0
        w = (m[9] - m[6]) / s
        x = 0.25 * s
        y = (m[1] + m[4]) / s
        z = (m[2] + m[8]) / s
    elif m[5] > m[10]:
        s = (1.0 + m[5] - m[0] - m[10]) ** 0.5 * 2.0
        w = (m[2] - m[8]) / s
        x = (m[1] + m[4]) / s
        y = 0.25 * s
        z = (m[6] + m[9]) / s
    else:
        s = (1.0 + m[10] - m[0] - m[5]) ** 0.5 * 2.0
        w = (m[4] - m[1]) / s
        x = (m[2] + m[8]) / s
        y = (m[6] + m[9]) / s
        z = 0.25 * s
    return (x, y, z, w)
