#!/usr/bin/env python3
"""生成空间可视化演示用 dummy 数据集（纯 Python，无 numpy 依赖）。

内容：
- 5 路激光：前 270°、左 180°、右 180°、后 180°、中 360°
- 4 路相机：前/后/左/右，水平 FOV 120°
- 自车位姿、参考轨迹、动态目标（车辆/卡车/行人/锥桶）
输出：第一参数指定目录（默认 spatial_viz_web/public/dataset）
"""

import argparse
import array
import json
import math
import os
import struct

from PIL import Image, ImageDraw

FRAME_HZ = 10.0
FRAME_COUNT = 48
START_STAMP = 1794900489.368
EGO_SPEED = 8.0

W, H = 640, 360
FOV_H_DEG = 120.0
F_PX = (W / 2.0) / math.tan(math.radians(FOV_H_DEG / 2.0))
FOV_V_DEG = 2.0 * math.degrees(math.atan((H / 2.0) / F_PX))

SENSORS = [
    # name, x, y, z, yaw_deg, fov_deg, az_steps, el_steps, color
    ("front", 2.2, 0.0, 2.0, 0.0, 270.0, 420, 40, "#57d4ff"),
    ("left", 0.0, 1.6, 1.9, 90.0, 180.0, 280, 36, "#7dffb0"),
    ("right", 0.0, -1.6, 1.9, -90.0, 180.0, 280, 36, "#ffd166"),
    ("back", -2.0, 0.0, 2.0, 180.0, 180.0, 280, 36, "#ff7b8a"),
    ("mid", 0.0, 0.0, 2.6, 0.0, 360.0, 440, 36, "#c7a0ff"),
]

CAMERAS = [
    ("front", 2.35, 0.0, 1.45, 0.0),
    ("left", 0.0, 2.0, 1.45, 90.0),
    ("right", 0.0, -2.0, 1.45, -90.0),
    ("back", -2.35, 0.0, 1.45, 180.0),
]

MAX_RANGE = 55.0
INTENSITY = {
    "ground": 28,
    "marking": 235,
    "building": 62,
    "car": 122,
    "truck": 145,
    "pedestrian": 185,
    "cone": 205,
}


def ego_pose(i):
    t = i / FRAME_HZ
    s = EGO_SPEED * t
    x = s
    y = 2.2 * math.sin(s / 26.0)
    dy_dx = 2.2 / 26.0 * math.cos(s / 26.0)
    yaw = math.atan2(dy_dx, 1.0)
    return x, y, 0.0, yaw


def static_scene():
    """静态 AABB：建筑、路侧停放车辆。"""
    boxes = []
    for k, x in enumerate(range(4, 68, 12)):
        boxes.append(dict(cx=x, cy=11.5, cz=4.0, lx=9.0, ly=7.0, lz=8.0, yaw=0.0, type="building"))
        boxes.append(dict(cx=x + 6, cy=-11.5, cz=3.0, lx=8.0, ly=6.0, lz=6.0, yaw=0.0, type="building"))
    for x in (9.0, 18.0, 27.0, 41.0, 52.0):
        boxes.append(dict(cx=x, cy=4.9, cz=0.75, lx=4.4, ly=1.8, lz=1.5, yaw=0.0, type="car"))
    for x in (14.0, 33.0, 46.0):
        boxes.append(dict(cx=x, cy=-4.9, cz=0.75, lx=4.4, ly=1.8, lz=1.5, yaw=0.0, type="car"))
    return boxes


STATIC_BOXES = static_scene()


def dynamic_objects(i):
    t = i / FRAME_HZ
    return [
        dict(id=101, type="truck", cx=26.0 + 6.0 * t, cy=0.0, cz=1.5, lx=7.2, ly=2.4, lz=3.0,
             yaw=0.0, vx=6.0, vy=0.0),
        dict(id=102, type="car", cx=52.0 - 7.0 * t, cy=-1.8, cz=0.75, lx=4.3, ly=1.8, lz=1.5,
             yaw=math.pi, vx=-7.0, vy=0.0),
        dict(id=201, type="pedestrian", cx=30.0, cy=6.0 - 1.3 * t, cz=0.85, lx=0.6, ly=0.6,
             lz=1.7, yaw=math.pi * 0.5, vx=0.0, vy=-1.3),
        dict(id=103, type="car", cx=10.0 + 4.0 * t, cy=4.2, cz=0.75, lx=4.2, ly=1.8, lz=1.5,
             yaw=0.0, vx=4.0, vy=0.0),
        dict(id=301, type="cone", cx=12.0, cy=2.6, cz=0.35, lx=0.4, ly=0.4, lz=0.7,
             yaw=0.0, vx=0.0, vy=0.0),
        dict(id=302, type="cone", cx=12.8, cy=2.9, cz=0.35, lx=0.4, ly=0.4, lz=0.7,
             yaw=0.0, vx=0.0, vy=0.0),
    ]


def rot2(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


def ray_box(o, d, box):
    """OBB 射线求交，返回最近命中距离或 None。"""
    dx = o[0] - box["cx"]
    dy = o[1] - box["cy"]
    dz = o[2] - box["cz"]
    c, s = math.cos(-box["yaw"]), math.sin(-box["yaw"])
    lox = c * dx - s * dy
    loy = s * dx + c * dy
    ldx = c * d[0] - s * d[1]
    ldy = s * d[0] + c * d[1]
    half = (box["lx"] * 0.5, box["ly"] * 0.5, box["lz"] * 0.5)
    origin = (lox, loy, dz)
    direction = (ldx, ldy, d[2])
    tmin, tmax = 0.0, MAX_RANGE
    for axis in range(3):
        if abs(direction[axis]) < 1e-9:
            if abs(origin[axis]) > half[axis]:
                return None
            continue
        inv = 1.0 / direction[axis]
        t1 = (-half[axis] - origin[axis]) * inv
        t2 = (half[axis] - origin[axis]) * inv
        if t1 > t2:
            t1, t2 = t2, t1
        tmin = max(tmin, t1)
        tmax = min(tmax, t2)
        if tmin > tmax:
            return None
    return tmin if tmin > 0.2 else None


def ground_intensity(x, y):
    if abs(y) < 0.16:
        return INTENSITY["marking"]
    for lane_y in (-1.75, 1.75):
        if abs(y - lane_y) < 0.12 and (x % 6.0) < 3.0:
            return INTENSITY["marking"]
    if abs(y) < 3.6:
        return INTENSITY["ground"] + 12
    return INTENSITY["ground"]


def cast_ray(origin, direction, boxes):
    best_t, best_i = None, 0
    if direction[2] < -1e-6:
        t = -origin[2] / direction[2]
        if 0.3 < t < MAX_RANGE:
            hx = origin[0] + direction[0] * t
            hy = origin[1] + direction[1] * t
            best_t = t
            best_i = ground_intensity(hx, hy)
    for box in boxes:
        t = ray_box(origin, direction, box)
        if t is not None and (best_t is None or t < best_t):
            best_t = t
            best_i = INTENSITY[box["type"]]
    if best_t is None:
        return None
    jitter = ((origin[0] * 131.0 + origin[1] * 977.0 + best_t * 13.0) % 1.0) * 4.0 - 2.0
    return best_t, max(1.0, min(255.0, best_i + jitter))


def lidar_frame(poses, boxes, sensor):
    name, sx, sy, sz, yaw_deg, fov_deg, az_steps, el_steps, _ = sensor
    ex, ey, ez, eyaw = poses
    fwd = math.radians(yaw_deg)
    c_e, s_e = math.cos(eyaw), math.sin(eyaw)
    ox = ex + c_e * sx - s_e * sy
    oy = ey + s_e * sx + c_e * sy
    oz = sz
    # 世界坐标转回传感器局部坐标：旋转 -(ego_yaw + sensor_yaw)
    c_l = math.cos(-(eyaw + fwd))
    s_l = math.sin(-(eyaw + fwd))
    points = array.array("f")
    az0 = -math.radians(fov_deg) / 2.0
    az_step = math.radians(fov_deg) / az_steps
    el_min, el_max = math.radians(-26.0), math.radians(12.0)
    for ai in range(az_steps):
        az = az0 + (ai + 0.5) * az_step
        ca, sa = math.cos(az), math.sin(az)
        for ei in range(el_steps):
            el = el_min + (ei + 0.5) * (el_max - el_min) / el_steps
            ce, se = math.cos(el), math.sin(el)
            # 传感器局部：前向 f=(cos fwd, sin fwd)，左向 l=(-sin fwd, cos fwd)
            lx = ce * (ca * math.cos(fwd) - sa * math.sin(fwd))
            ly = ce * (ca * math.sin(fwd) + sa * math.cos(fwd))
            lz = se
            wx = c_e * lx - s_e * ly
            wy = s_e * lx + c_e * ly
            hit = cast_ray((ox, oy, oz), (wx, wy, lz), boxes)
            if hit is None:
                continue
            t, inten = hit
            px = ox + wx * t
            py = oy + wy * t
            pz = oz + lz * t
            # PCD 契约为传感器局部坐标，查看器再按外参 + 自车位姿变换到 map 帧
            dx = px - ox
            dy = py - oy
            points.extend((
                round(c_l * dx - s_l * dy, 3),
                round(s_l * dx + c_l * dy, 3),
                round(pz - oz, 3),
                round(inten, 1),
            ))
    return points


PCD_HEADER = """# .PCD v0.7 - Point Cloud Data file format
VERSION 0.7
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
WIDTH {n}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {n}
DATA binary
"""


def write_pcd(path, values):
    n = len(values) // 4
    with open(path, "wb") as f:
        f.write(PCD_HEADER.format(n=n).encode("ascii"))
        f.write(values.tobytes())


def project(point, cam_pos, cam_yaw):
    dx, dy, dz = point[0] - cam_pos[0], point[1] - cam_pos[1], point[2] - cam_pos[2]
    c, s = math.cos(cam_yaw), math.sin(cam_yaw)
    fwd = c * dx + s * dy
    right = s * dx - c * dy
    down = -dz
    if fwd < 0.4:
        return None
    return (W / 2.0 + F_PX * right / fwd, H / 2.0 + F_PX * down / fwd), fwd


BOX_FACES = (
    (0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4),
    (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7),
)
FACE_SHADE = (1.0, 0.92, 1.06, 0.86, 1.0, 0.9)
CAM_COLORS = {
    "building": (118, 126, 140),
    "car": (86, 140, 190),
    "truck": (150, 120, 90),
    "pedestrian": (220, 140, 70),
    "cone": (235, 120, 60),
}


def box_corners(box):
    hx, hy, hz = box["lx"] / 2.0, box["ly"] / 2.0, box["lz"] / 2.0
    local = [(-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
             (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)]
    out = []
    for lx, ly, lz in local:
        rx, ry = rot2(lx, ly, box["yaw"])
        out.append((box["cx"] + rx, box["cy"] + ry, box["cz"] + lz))
    return out


def render_camera_image(poses, boxes, cam, frame_index, out_path):
    name, cx, cy, cz, yaw_deg = cam
    ex, ey, _, eyaw = poses
    c_e, s_e = math.cos(eyaw), math.sin(eyaw)
    cam_pos = (ex + c_e * cx - s_e * cy, ey + s_e * cx + c_e * cy, cz)
    cam_yaw = eyaw + math.radians(yaw_deg)

    img = Image.new("RGB", (W, H), (28, 34, 46))
    draw = ImageDraw.Draw(img)
    horizon = int(H / 2)
    draw.rectangle([0, horizon, W, H], fill=(44, 48, 54))

    # 地面网格线
    for gx in range(0, 90, 5):
        p1 = project((gx, -18.0, 0.0), cam_pos, cam_yaw)
        p2 = project((gx, 18.0, 0.0), cam_pos, cam_yaw)
        if p1 and p2:
            draw.line([p1[0][0], p1[0][1], p2[0][0], p2[0][1]], fill=(62, 68, 76), width=1)
    for gy in range(-16, 17, 2):
        p1 = project((0.0, gy, 0.0), cam_pos, cam_yaw)
        p2 = project((90.0, gy, 0.0), cam_pos, cam_yaw)
        if p1 and p2:
            draw.line([p1[0][0], p1[0][1], p2[0][0], p2[0][1]], fill=(58, 63, 70), width=1)
    # 车道虚线
    for lane_y in (-1.75, 1.75):
        for x in range(0, 88, 6):
            p1 = project((x, lane_y, 0.01), cam_pos, cam_yaw)
            p2 = project((x + 3, lane_y, 0.01), cam_pos, cam_yaw)
            if p1 and p2:
                draw.line([p1[0][0], p1[0][1], p2[0][0], p2[0][1]], fill=(200, 200, 190), width=2)

    faces = []
    for box in boxes:
        corners = box_corners(box)
        proj = [project(p, cam_pos, cam_yaw) for p in corners]
        if any(p is None for p in proj):
            continue
        depth = sum(p[1] for p in proj) / 8.0
        faces.append((depth, box, [p[0] for p in proj]))
    faces.sort(key=lambda item: -item[0])
    for _, box, pts in faces:
        base = CAM_COLORS.get(box["type"], (140, 140, 140))
        for fi, face in enumerate(BOX_FACES):
            fpts = [pts[idx] for idx in face]
            if any(abs(p[0]) > 6000 or abs(p[1]) > 6000 for p in fpts):
                continue
            shade = FACE_SHADE[fi]
            color = tuple(min(255, int(c * shade)) for c in base)
            draw.polygon(fpts, fill=color, outline=(20, 22, 26))
        # 顶部标识
        top = project((box["cx"], box["cy"], box["cz"] + box["lz"] / 2.0 + 0.4), cam_pos, cam_yaw)
        if top:
            draw.text((top[0][0], top[0][1]), f"#{box.get('id', '')}", fill=(235, 240, 250))

    draw.text((12, 10), f"CAM {name.upper()}  FOV {FOV_H_DEG:.0f}deg", fill=(240, 245, 255))
    draw.text((12, H - 22), f"frame {frame_index:04d}", fill=(190, 200, 215))
    img.save(out_path, "JPEG", quality=82)


def main():
    parser = argparse.ArgumentParser()
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser.add_argument("--out", default=os.path.join(here, "spatial_viz_web", "public", "dataset"))
    args = parser.parse_args()
    root = os.path.abspath(args.out)
    os.makedirs(root, exist_ok=True)
    for sub in ["pointclouds", "images", "index"]:
        os.makedirs(os.path.join(root, sub), exist_ok=True)
    for sensor in SENSORS:
        os.makedirs(os.path.join(root, "pointclouds", sensor[0]), exist_ok=True)
    for cam in CAMERAS:
        os.makedirs(os.path.join(root, "images", cam[0]), exist_ok=True)

    poses, frames, objects_all, planning = [], [], [], []
    for i in range(FRAME_COUNT):
        pose = ego_pose(i)
        poses.append({"stamp": round(START_STAMP + i / FRAME_HZ, 6),
                      "x": round(pose[0], 4), "y": round(pose[1], 4),
                      "z": 0.0, "yaw": round(pose[3], 6)})
        objs = dynamic_objects(i)
        objects_all.append({"stamp": poses[-1]["stamp"], "objects": objs})
        boxes = [dict(b) for b in STATIC_BOXES] + [dict(o) for o in objs]

        frame = {"index": i, "stamp": poses[-1]["stamp"], "pointclouds": {}, "images": {}}
        for sensor in SENSORS:
            data = lidar_frame(pose, boxes, sensor)
            rel = f"pointclouds/{sensor[0]}/{i:06d}.pcd"
            write_pcd(os.path.join(root, rel), data)
            frame["pointclouds"][sensor[0]] = {"file": rel, "points": len(data) // 4,
                                               "frame": f"{sensor[0]}_lidar"}
        for cam in CAMERAS:
            rel = f"images/{cam[0]}/{i:06d}.jpg"
            render_camera_image(pose, boxes, cam, i, os.path.join(root, rel))
            frame["images"][cam[0]] = rel

        # 参考轨迹：自车前方沿道路中心线 20 个点
        ex, ey, _, eyaw = pose
        path = []
        for k in range(20):
            s = 2.0 + 1.6 * k
            px, py = rot2(s, 0.0, eyaw)
            path.append([round(ex + px, 3), round(ey + py, 3), 0.15])
        planning.append({"stamp": poses[-1]["stamp"], "path": path})
        frames.append(frame)

    sensors_meta = []
    for name, x, y, z, yaw, fov, az, el, color in SENSORS:
        sensors_meta.append({"name": name, "type": "lidar", "extrinsic": {"x": x, "y": y, "z": z, "yaw_deg": yaw},
                             "fov_deg": fov, "color": color,
                             "topic": f"/rslidar_points_{name}"})
    for name, x, y, z, yaw in CAMERAS:
        sensors_meta.append({"name": name, "type": "camera", "extrinsic": {"x": x, "y": y, "z": z, "yaw_deg": yaw},
                             "fov_deg": FOV_H_DEG, "width": W, "height": H, "f_px": F_PX,
                             "image_size": [W, H], "topic": f"/cam_{name}/image"})

    manifest = {
        "dataset": "dummy-spatial-viz",
        "version": 1,
        "generated_at": str(int(__import__("time").time())),
        "frame_rate_hz": FRAME_HZ,
        "frame_count": FRAME_COUNT,
        "start_stamp": START_STAMP,
        "coordinate_system": {"map_frame": "map", "ego_frame": "base_link",
                              "axes": "x forward, y left, z up"},
        "time_range": [poses[0]["stamp"], poses[-1]["stamp"]],
        "sensors": sensors_meta,
        "files": {"index": "index/frames.json", "ego": "index/ego.json",
                  "objects": "index/objects.json", "planning": "index/planning.json"},
        "note": "合成演示数据，用于验证加载/时间轴/三维拼接流程，不代表实车标定精度。",
    }
    with open(os.path.join(root, "manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, ensure_ascii=False, indent=2)
    for name, payload in (("frames", frames), ("ego", poses),
                          ("objects", objects_all), ("planning", planning)):
        with open(os.path.join(root, "index", f"{name}.json"), "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, separators=(",", ":"))

    total = 0
    for dirpath, _, filenames in os.walk(root):
        for fn in filenames:
            total += os.path.getsize(os.path.join(dirpath, fn))
    print(f"dataset={root}")
    print(f"frames={FRAME_COUNT} lidars={len(SENSORS)} cameras={len(CAMERAS)}")
    print(f"size_mb={total / 1e6:.1f}")
    print(f"points_per_frame≈" + ",".join(
        f"{s[0]}:{frames[0]['pointclouds'][s[0]]['points']}" for s in SENSORS))
    print(f"fov_v_deg={FOV_V_DEG:.1f} f_px={F_PX:.2f}")


if __name__ == "__main__":
    main()
