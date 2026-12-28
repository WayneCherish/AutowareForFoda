#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""参考图风格的数据集渲染器：挂车 A 形牵引架 + 前端孔 coupler。

只渲染倒车对齐需要识别的目标：挂车端 A 形架和前端带圆孔 coupler。
不渲染球座，不把球座作为检测目标。

用法：
  /tmp/gate_test_venv/bin/python render_trailer_coupler.py --output /tmp/trailer_coupler --samples 15
"""

import argparse
import math
import random
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter


CLASSES = ["trailer_coupler_hole"]


def unit(v):
    v = np.asarray(v, dtype=np.float64)
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def make_box(center, size):
    cx, cy, cz = center
    sx, sy, sz = size
    v = np.array([
        [cx - sx, cy - sy, cz - sz], [cx + sx, cy - sy, cz - sz],
        [cx + sx, cy + sy, cz - sz], [cx - sx, cy + sy, cz - sz],
        [cx - sx, cy - sy, cz + sz], [cx + sx, cy - sy, cz + sz],
        [cx + sx, cy + sy, cz + sz], [cx - sx, cy + sy, cz + sz],
    ], dtype=np.float64)
    f = np.array([
        [0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6],
        [0, 4, 5], [0, 5, 1], [1, 5, 6], [1, 6, 2],
        [2, 6, 7], [2, 7, 3], [3, 7, 4], [3, 4, 0],
    ], dtype=np.int64)
    return v, f


def make_beam(p0, p1, width, height):
    """两点之间的矩形梁，局部 x 为宽，y 为长，z 为高。"""
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    mid = (p0 + p1) / 2
    length = np.linalg.norm(p1 - p0)
    y = unit(p1 - p0)
    z = unit(np.array([0.0, 0.0, 1.0]))
    if abs(np.dot(y, z)) > 0.95:
        z = unit(np.array([0.0, 1.0, 0.0]))
    x = unit(np.cross(y, z))
    z = unit(np.cross(x, y))
    v, f = make_box((0, 0, 0), (width / 2, length / 2, height / 2))
    r = np.stack([x, y, z], axis=1)
    v = (r @ v.T).T + mid
    return v, f


def make_plate_with_hole(center, length, width, height, hole_radius):
    """带竖直圆孔的矩形板，center 为孔中心。"""
    cx, cy, cz = center
    hx, hy, hz = length / 2, width / 2, height / 2
    seg = 32
    theta = np.linspace(0, 2 * np.pi, seg, endpoint=False)
    outer = np.array([
        [-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy],
    ], dtype=np.float64)
    inner = np.column_stack([hole_radius * np.cos(theta), hole_radius * np.sin(theta)])
    n_out, n_in = len(outer), len(inner)
    z0, z1 = cz - hz, cz + hz
    verts = []
    for z in (z0, z1):
        for x, y in outer:
            verts.append([cx + x, cy + y, z])
        for x, y in inner:
            verts.append([cx + x, cy + y, z])
    verts = np.array(verts, dtype=np.float64)
    ob = np.arange(n_out)
    ot = ob + n_out
    ib = np.arange(2 * n_out, 2 * n_out + n_in)
    it = ib + n_in
    faces = []
    for i in range(n_out):
        j = (i + 1) % n_out
        faces += [
            [ob[i], ob[j], ot[j]], [ob[i], ot[j], ot[i]],
            [ot[i], ot[j], it[j]], [ot[i], it[j], it[i]],
            [ib[i], ib[j], ob[j]], [ib[i], ob[j], ob[i]],
        ]
    for i in range(seg):
        j = (i + 1) % seg
        faces += [
            [ib[i], ib[j], it[j]], [ib[i], it[j], it[i]],
        ]
    return verts, np.array(faces, dtype=np.int64)


def merge(parts):
    all_v, all_f, all_g = [], [], []
    offset = 0
    for gid, (v, f) in enumerate(parts):
        all_v.append(v)
        all_f.append(f + offset)
        all_g.append(np.full(len(f), gid, dtype=np.int64))
        offset += len(v)
    return np.vstack(all_v), np.vstack(all_f), np.concatenate(all_g)


def build_scene():
    """场景：地面 + 黄色车体下缘（环境）+ 挂车 A 形架 coupler（目标）。"""
    ground_v, ground_f = make_box((0, 0, -0.06), (10, 10, 0.06))

    # 参考图里的黄色平板/车体下缘，只作为环境上下文，不标注。
    deck_v, deck_f = make_box((0, -0.65, 1.15), (1.65, 0.12, 0.12))
    skirt_v, skirt_f = make_box((0, -0.42, 0.92), (1.35, 0.05, 0.16))
    env_v, env_f, _ = merge([(deck_v, deck_f), (skirt_v, skirt_f)])

    # 挂车 A 形架：后端连接车体下方，前端为带孔 coupler。
    # A 形架作为上下文（group 1），只有前端带孔 coupler 作为目标（group 2）。
    rear_left = np.array([-0.42, 0.18, 0.78])
    rear_right = np.array([0.42, 0.18, 0.78])
    front_left = np.array([-0.18, 1.28, 0.42])
    front_right = np.array([0.18, 1.28, 0.42])
    coupler_center = np.array([0.0, 1.42, 0.38])

    frame_parts = [
        make_beam(rear_left, front_left, 0.10, 0.08),
        make_beam(rear_right, front_right, 0.10, 0.08),
        make_beam(front_left, front_right, 0.10, 0.08),
        make_beam((0.0, 0.45, 0.68), (0.0, 1.18, 0.46), 0.08, 0.06),
    ]
    coupler_parts = [
        make_plate_with_hole(coupler_center, 0.42, 0.34, 0.14, 0.095),
    ]
    frame_v, frame_f, frame_gid = merge(frame_parts)
    target_v, target_f, target_gid = merge(coupler_parts)
    # 把 A 形架并入环境组（group 1），前端 coupler 单独作为目标组（group 2）。
    frame_offset = len(env_v)
    env_v = np.vstack([env_v, frame_v])
    env_f = np.vstack([env_f, frame_f + frame_offset])

    verts = np.vstack([ground_v, env_v, target_v])
    ground_n, env_n = len(ground_v), len(env_v)
    faces = np.vstack([
        ground_f,
        env_f + ground_n,
        target_f + ground_n + env_n,
    ])
    gid = np.concatenate([
        np.zeros(len(ground_f), dtype=np.int64),
        np.ones(len(env_f), dtype=np.int64),
        np.full(len(target_f), 2, dtype=np.int64),
    ])
    target_face_ids = np.where(gid == 2)[0]
    return verts, faces, gid, target_face_ids


def look_at(eye, target, up=np.array([0.0, 0.0, 1.0])):
    eye = np.asarray(eye, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    forward = unit(target - eye)
    right = unit(np.cross(forward, up))
    true_up = np.cross(right, forward)
    r = np.stack([right, true_up, -forward], axis=0)
    m = np.eye(4)
    m[:3, :3] = r
    m[:3, 3] = -r @ eye
    return m


def project(points, view, k, width, height):
    p = np.hstack([points, np.ones((len(points), 1))])
    cam = (view @ p.T).T[:, :3]
    depth = -cam[:, 2]
    z = np.where(np.abs(depth) < 1e-6, 1e-6, depth)
    px = k[0, 0] * cam[:, 0] / z + k[0, 2]
    py = k[1, 2] - k[1, 1] * cam[:, 1] / z
    return px, py, depth


def asphalt_texture(size=512, seed=7):
    rng = np.random.default_rng(seed)
    base = rng.normal(0.42, 0.055, (size, size))
    coarse = rng.normal(0, 0.08, (size // 8, size // 8))
    coarse_img = Image.fromarray(((coarse - coarse.min()) / (np.ptp(coarse) + 1e-9) * 255).astype(np.uint8))
    coarse_img = coarse_img.resize((size, size), Image.BILINEAR)
    coarse = np.asarray(coarse_img, dtype=np.float64) / 255.0 * 0.12 - 0.06
    tex = np.clip(base + coarse, 0, 1)
    rgb = np.stack([tex * 0.82, tex * 0.82, tex * 0.84], axis=2)
    return (rgb * 255).astype(np.uint8)


def render(verts, faces, gid, view, k, width, height, texture, sun_dir):
    px, py, depth = project(verts, view, k, width, height)
    img = np.zeros((height, width, 3), dtype=np.float64)
    zbuf = np.full((height, width), np.inf)
    colors = {
        0: np.array([0.42, 0.42, 0.44]),
        1: np.array([0.95, 0.72, 0.05]),
        2: np.array([0.08, 0.08, 0.09]),
    }
    sun = unit(sun_dir)
    tex = np.asarray(Image.fromarray(texture), dtype=np.float64) / 255.0

    for fi in range(len(faces)):
        idx = faces[fi]
        v0, v1, v2 = verts[idx]
        c0 = (view @ np.array([*v0, 1.0]))[:3]
        c1 = (view @ np.array([*v1, 1.0]))[:3]
        c2 = (view @ np.array([*v2, 1.0]))[:3]
        n_cam = np.cross(c1 - c0, c2 - c0)
        if n_cam[2] <= 0:
            continue
        n_world = unit(np.cross(v1 - v0, v2 - v0))
        lambert = max(0.0, float(np.dot(n_world, sun)))
        shade = 0.45 + 0.55 * lambert
        s0 = np.array([px[idx[0]], py[idx[0]]])
        s1 = np.array([px[idx[1]], py[idx[1]]])
        s2 = np.array([px[idx[2]], py[idx[2]]])
        d0, d1, d2 = depth[idx]
        if min(d0, d1, d2) <= 0.05:
            continue
        xmin = int(max(0, math.floor(min(s0[0], s1[0], s2[0]))))
        xmax = int(min(width - 1, math.ceil(max(s0[0], s1[0], s2[0]))))
        ymin = int(max(0, math.floor(min(s0[1], s1[1], s2[1]))))
        ymax = int(min(height - 1, math.ceil(max(s0[1], s1[1], s2[1]))))
        if xmin > xmax or ymin > ymax:
            continue
        gx, gy = np.meshgrid(np.arange(xmin, xmax + 1), np.arange(ymin, ymax + 1))
        denom = (s1[1] - s2[1]) * (s0[0] - s2[0]) + (s2[0] - s1[0]) * (s0[1] - s2[1])
        if abs(denom) < 1e-12:
            continue
        w0 = ((s1[1] - s2[1]) * (gx - s2[0]) + (s2[0] - s1[0]) * (gy - s2[1])) / denom
        w1 = ((s2[1] - s0[1]) * (gx - s2[0]) + (s0[0] - s2[0]) * (gy - s2[1])) / denom
        w2 = 1 - w0 - w1
        mask = (w0 >= -1e-9) & (w1 >= -1e-9) & (w2 >= -1e-9)
        pz = w0 * d0 + w1 * d1 + w2 * d2
        region = zbuf[ymin:ymax + 1, xmin:xmax + 1]
        closer = mask & (pz < region)
        if not closer.any():
            continue
        group = int(gid[fi])
        if group == 0:
            uv = verts[idx][:, :2] / 1.4
            uv = np.floor(uv).astype(np.int64) % 128
            color = tex[uv[:, 1], uv[:, 0]].mean(axis=0) * shade
        else:
            color = colors.get(group, np.array([0.5, 0.5, 0.5])) * shade
        for c in range(3):
            ch = img[ymin:ymax + 1, xmin:xmax + 1, c]
            ch[closer] = np.clip(color[c], 0, 1)
        region[closer] = pz[closer]
    return np.clip(img * 255, 0, 255).astype(np.uint8)


def make_label(verts, faces, target_face_ids, view, k, width, height):
    target_verts = np.unique(faces[target_face_ids])
    tv = verts[target_verts]
    px, py, depth = project(tv, view, k, width, height)
    valid = depth > 0.05
    if valid.sum() < 3:
        return None
    px, py = px[valid], py[valid]
    x1, y1 = max(0.0, px.min()), max(0.0, py.min())
    x2, y2 = min(float(width), px.max()), min(float(height), py.max())
    if x2 <= x1 or y2 <= y1:
        return None
    cx = (x1 + x2) / 2 / width
    cy = (y1 + y2) / 2 / height
    bw = (x2 - x1) / width
    bh = (y2 - y1) / height
    hole_center = np.array([0.0, 1.42, 0.45])
    hole_edge = np.array([0.095, 1.42, 0.45])
    hcx, hcy, _ = project(hole_center[None, :], view, k, width, height)
    hex_, hey, _ = project(hole_edge[None, :], view, k, width, height)
    return {
        "yolo": f"0 {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}",
        "bbox_px": (x1, y1, x2, y2),
        "keypoints": [
            (hcx[0] / width, hcy[0] / height),
            (hex_[0] / width, hey[0] / height),
        ],
    }


def sample_camera(idx):
    target = np.array([0.0, 0.85, 0.62])
    dist = random.uniform(1.6, 3.2)
    elev = random.uniform(10, 32) * math.pi / 180
    azim = random.uniform(-38, 38) * math.pi / 180
    eye = target + np.array([
        dist * math.cos(elev) * math.sin(azim),
        -dist * math.cos(elev) * math.cos(azim),
        dist * math.sin(elev),
    ])
    return eye, target


def render_sample(out_dir, idx, width, height, texture):
    verts, faces, gid, target_fids = build_scene()
    eye, target = sample_camera(idx)
    view = look_at(eye, target)
    fov = random.uniform(58, 74) * math.pi / 180
    fx = fy = width / (2 * math.tan(fov / 2))
    k = np.array([[fx, 0, width / 2], [0, fy, height / 2], [0, 0, 1]], dtype=np.float64)
    sun = unit([random.uniform(-0.6, 0.6), random.uniform(0.2, 0.8), random.uniform(0.6, 1.0)])
    img = render(verts, faces, gid, view, k, width, height, texture, sun)
    label = make_label(verts, faces, target_fids, view, k, width, height)
    if label is None:
        return False

    pil = Image.fromarray(img).convert("RGB")
    # 轻微后处理，模拟摄像头压缩/模糊，不改变几何标注。
    if random.random() < 0.55:
        pil = pil.filter(ImageFilter.GaussianBlur(radius=random.uniform(0.2, 0.9)))
    arr = np.asarray(pil, dtype=np.float64)
    arr += np.random.normal(0, random.uniform(2, 7), arr.shape)
    pil = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8))

    stem = f"trailer_coupler_{idx:04d}"
    pil.save(out_dir / f"{stem}.png")
    (out_dir / f"{stem}.txt").write_text(label["yolo"])

    vis = pil.copy()
    d = ImageDraw.Draw(vis)
    x1, y1, x2, y2 = label["bbox_px"]
    d.rectangle([x1, y1, x2, y2], outline=(0, 255, 0), width=3)
    for kx, ky in label["keypoints"]:
        x, y = kx * width, ky * height
        d.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(255, 0, 0))
    vis.save(out_dir / f"vis_{stem}.png")
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", required=True)
    ap.add_argument("--samples", type=int, default=15)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--seed", type=int, default=21)
    args = ap.parse_args()
    random.seed(args.seed)
    np.random.seed(args.seed)
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    texture = asphalt_texture()
    ok = 0
    for i in range(args.samples):
        if render_sample(out, i, args.width, args.height, texture):
            ok += 1
        if (i + 1) % 5 == 0:
            print(f"  {i + 1}/{args.samples}")
    print(f"完成：{ok}/{args.samples} 张有效图像 → {out}")


if __name__ == "__main__":
    main()
