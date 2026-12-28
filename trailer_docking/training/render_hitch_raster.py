#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""NumPy + PIL 软件光栅化渲染器：拖钩检测数据集生成。

零第三方依赖（仅 numpy + pillow），自实现针孔相机投影 + Z-buffer 光栅化，
保证渲染画面与自动标注（3D→2D 投影）完全一致。

场景：
  - 地面：程序化沥青纹理（噪声生成，无需下载贴图）
  - 牵引车尾部：球座式挂接头（支架 + 立杆 + 球头），球座端在车上
  - 挂车端：A 形牵引架，前端为带圆孔的 coupler（参考图结构）
  - 相机：后视视角，球面采样（距离/高度/方位角随机）
  - 光照：平行光（Lambert 明暗）+ 环境光

标注：
  - 目标 = 挂车端 A 形架前端的 coupler（带孔连接头），类别 id=0
  - bbox = 目标网格顶点投影后的最小外接矩形（精确）
  - 关键点 = coupler 孔中心、孔边缘（用于对齐/倒车引导）

用法：
  python3 render_hitch_raster.py --output /tmp/hitch_raster --samples 15
"""

import argparse
import math
import random
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

# ---------------- 几何基元 ----------------

def _box(center, size):
    """轴对齐长方体，返回 (verts, faces)。size=(sx,sy,sz) 为半长。"""
    cx, cy, cz = center
    sx, sy, sz = size
    v = np.array([
        [cx - sx, cy - sy, cz - sz], [cx + sx, cy - sy, cz - sz],
        [cx + sx, cy + sy, cz - sz], [cx - sx, cy + sy, cz - sz],
        [cx - sx, cy - sy, cz + sz], [cx + sx, cy - sy, cz + sz],
        [cx + sx, cy + sy, cz + sz], [cx - sx, cy + sy, cz + sz],
    ], dtype=np.float64)
    f = np.array([
        [0, 1, 2], [0, 2, 3],  # 底
        [4, 6, 5], [4, 7, 6],  # 顶
        [0, 4, 5], [0, 5, 1],  # 前
        [1, 5, 6], [1, 6, 2],  # 右
        [2, 6, 7], [2, 7, 3],  # 后
        [3, 7, 4], [3, 4, 0],  # 左
    ], dtype=np.int64)
    return v, f


def _cylinder(center, radius, height, segments=24):
    """竖直圆柱，center 为底面中心。"""
    cx, cy, cz = center
    theta = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    bottom = np.stack([cx + radius * np.cos(theta),
                       cy + radius * np.sin(theta),
                       np.full(segments, cz)], axis=1)
    top = bottom + np.array([0, 0, height])
    verts = np.vstack([bottom, top])
    faces = []
    for i in range(segments):
        j = (i + 1) % segments
        # 侧面两个三角
        faces.append([i, j, segments + j])
        faces.append([i, segments + j, segments + i])
    # 顶盖（扇形）
    center_idx = len(verts)
    verts = np.vstack([verts, [cx, cy, cz + height]])
    for i in range(segments):
        j = (i + 1) % segments
        faces.append([center_idx, segments + i, segments + j])
    return verts, np.array(faces, dtype=np.int64)


def _sphere(center, radius, stacks=16, slices=24):
    """球体。"""
    cx, cy, cz = center
    phi = np.linspace(0, np.pi, stacks + 1)
    theta = np.linspace(0, 2 * np.pi, slices, endpoint=False)
    phi_g, theta_g = np.meshgrid(phi, theta, indexing='ij')
    x = cx + radius * np.sin(phi_g) * np.cos(theta_g)
    y = cy + radius * np.sin(phi_g) * np.sin(theta_g)
    z = cz + radius * np.cos(phi_g)
    verts = np.stack([x.ravel(), y.ravel(), z.ravel()], axis=1)
    faces = []
    for i in range(stacks):
        for j in range(slices):
            a = i * slices + j
            b = i * slices + (j + 1) % slices
            c = (i + 1) * slices + (j + 1) % slices
            d = (i + 1) * slices + j
            faces.append([a, b, c])
            faces.append([a, c, d])
    return verts, np.array(faces, dtype=np.int64)


def _merge(parts):
    """合并多个 (verts, faces)，记录每个面所属的 group。"""
    all_v, all_f, all_g = [], [], []
    v_offset = 0
    for group_id, (verts, faces) in enumerate(parts):
        all_v.append(verts)
        all_f.append(faces + v_offset)
        all_g.append(np.full(len(faces), group_id, dtype=np.int64))
        v_offset += len(verts)
    return np.vstack(all_v), np.vstack(all_f), np.concatenate(all_g)


# ---------------- 场景构建 ----------------

def build_hitch():
    """构建拖挂倒车场景：牵引车球座 + 挂车 A 形架 coupler。

    group 0 = 地面，group 1 = 牵引车球座（环境），group 2 = 挂车 coupler（目标）。
    返回 (verts, faces, group_ids, target_face_ids, ground_n)。
    """
    ground_v, ground_f = _box((0, 0, -0.05), (8, 8, 0.05))  # 地面薄板，顶面 z=0

    # 牵引车尾部球座（环境上下文，不标注）：安装板 + 立杆 + 球头
    mount_v, mount_f = _box((0, -0.35, 0.35), (0.22, 0.06, 0.22))  # 车尾安装板
    shank_v, shank_f = _cylinder((0, -0.35, 0.40), 0.040, 0.18)    # 立杆
    ball_v, ball_f = _sphere((0, -0.35, 0.62), 0.070)              # 球头
    tractor_v, tractor_f, _ = _merge([(mount_v, mount_f),
                                      (shank_v, shank_f),
                                      (ball_v, ball_f)])

    # 挂车端 A 形牵引架（目标）：两条斜梁 + 横撑 + 前端 coupler（带孔）
    coupler_center = np.array([0.0, 0.35, 0.25])
    arm1_v, arm1_f = _bar((0, 0.02, 0.45), (0, 0.32, 0.27), 0.045)
    arm2_v, arm2_f = _bar((0, 0.02, 0.45), (0, 0.38, 0.27), 0.045)
    cross_v, cross_f = _bar((0, 0.32, 0.27), (0, 0.38, 0.27), 0.045)
    coupler_v, coupler_f = _coupler(coupler_center, 0.14, 0.09, 0.08)
    trailer_v, trailer_f, _ = _merge([(arm1_v, arm1_f),
                                      (arm2_v, arm2_f),
                                      (cross_v, cross_f),
                                      (coupler_v, coupler_f)])

    verts = np.vstack([ground_v, tractor_v, trailer_v])
    ground_n = len(ground_v)
    tractor_n = len(tractor_v)
    faces = np.vstack([ground_f,
                       tractor_f + ground_n,
                       trailer_f + ground_n + tractor_n])
    # group: 0=ground, 1=tractor ball mount, 2=trailer coupler(target)
    gid = np.concatenate([
        np.zeros(len(ground_f), dtype=np.int64),
        np.ones(len(tractor_f), dtype=np.int64),
        np.full(len(trailer_f), 2, dtype=np.int64),
    ])
    target_face_ids = np.where(gid == 2)[0]
    return verts, faces, gid, target_face_ids, ground_n


def _coupler(center, length, width, height):
    """带圆孔的 coupler 连接头（参考图前端结构）。

    center 为孔中心；length 沿 y 轴，width 沿 x 轴，height 沿 z 轴。
    返回 (verts, faces)。孔为竖直圆孔，沿 z 轴贯穿。
    """
    cx, cy, cz = center
    hx, hy, hz = width / 2, length / 2, height / 2
    hole_r = min(width, length) * 0.28
    seg = 20
    theta = np.linspace(0, 2 * np.pi, seg, endpoint=False)
    outer_xy = np.array([
        [-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy],
    ], dtype=np.float64)
    inner_xy = np.column_stack([hole_r * np.cos(theta), hole_r * np.sin(theta)])
    n_out = len(outer_xy)
    z_bot, z_top = cz - hz, cz + hz
    n_in = len(inner_xy)
    verts = []
    for z in (z_bot, z_top):
        for (x, y) in outer_xy:
            verts.append([cx + x, cy + y, z])
        for (x, y) in inner_xy:
            verts.append([cx + x, cy + y, z])
    verts = np.array(verts, dtype=np.float64)
    # 索引布局：outer bottom/top 各 n_out，inner bottom/top 各 n_in
    ob = np.arange(n_out)
    ot = ob + n_out
    ib = np.arange(2 * n_out, 2 * n_out + n_in)
    it = ib + n_in
    faces = []
    for i in range(n_out):
        j = (i + 1) % n_out
        faces.append([ob[i], ob[j], ot[j]])
        faces.append([ob[i], ot[j], ot[i]])
        faces.append([ot[i], ot[j], it[j]])
        faces.append([ot[i], it[j], it[i]])
        faces.append([ib[i], ib[j], ob[j]])
        faces.append([ib[i], ob[j], ob[i]])
    for i in range(seg):
        j = (i + 1) % seg
        faces.append([ib[i], ib[j], it[j]])
        faces.append([ib[i], it[j], it[i]])
    return verts, np.array(faces, dtype=np.int64)


def _bar(p0, p1, thickness):
    """两点之间的方梁。"""
    p0 = np.array(p0, dtype=np.float64)
    p1 = np.array(p1, dtype=np.float64)
    mid = (p0 + p1) / 2
    length = np.linalg.norm(p1 - p0)
    # 用细长 box 近似（沿 y 轴），再旋转到 p0->p1 方向
    v, f = _box((0, 0, 0), (thickness, length / 2, thickness))
    # 构造旋转：将 y 轴对齐到 (p1-p0)
    d = (p1 - p0) / length
    up = np.array([0, 1.0, 0])
    axis = np.cross(up, d)
    ang = math.acos(np.clip(np.dot(up, d), -1, 1))
    if np.linalg.norm(axis) < 1e-9:
        R = np.eye(3) if ang < 1e-9 else -np.eye(3)
    else:
        axis = axis / np.linalg.norm(axis)
        K = np.array([[0, -axis[2], axis[1]],
                      [axis[2], 0, -axis[0]],
                      [-axis[1], axis[0], 0]])
        R = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)
    v = (R @ v.T).T + mid
    return v, f


# ---------------- 相机与投影 ----------------

def look_at(eye, target, up=np.array([0, 0, 1.0])):
    """构建 view 矩阵（world→camera），右手系，相机看向 -z。"""
    eye = np.asarray(eye, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    forward = target - eye
    forward = forward / np.linalg.norm(forward)
    right = np.cross(forward, up)
    right = right / np.linalg.norm(right)
    true_up = np.cross(right, forward)
    R = np.stack([right, true_up, -forward], axis=0)  # world→cam 旋转
    t = -R @ eye
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


def project(verts_world, view, K, width, height):
    """世界坐标 → 像素坐标 + 相机系深度。返回 (px, py, depth)。"""
    v = np.hstack([verts_world, np.ones((len(verts_world), 1))])
    cam = (view @ v.T).T[:, :3]  # 相机系坐标
    depth = -cam[:, 2]           # 相机看向 -z，深度取正
    zsafe = np.where(np.abs(depth) < 1e-6, 1e-6, depth)
    px = K[0, 0] * cam[:, 0] / zsafe + K[0, 2]
    py = K[1, 2] - K[1, 1] * cam[:, 1] / zsafe  # 相机 y 向上，图像 y 向下
    return px, py, depth


# ---------------- 光栅化 ----------------

def rasterize(verts_world, faces, group_ids, view, K, width, height,
              sun_dir, ambient=0.35):
    """Z-buffer 光栅化 + Lambert 明暗。返回 (image uint8 HxWx3, depth HxW)。"""
    px, py, depth = project(verts_world, view, K, width, height)
    img = np.zeros((height, width, 3), dtype=np.float64)
    zbuf = np.full((height, width), np.inf)

    # 颜色：按 group 区分（地面灰、牵引车球座黄、挂车 coupler 黑）
    group_color = {
        0: np.array([0.30, 0.30, 0.32]),   # 地面（会被纹理覆盖，这里兜底）
        1: np.array([0.85, 0.72, 0.20]),   # 牵引车球座（黄，参考图车斗色）
        2: np.array([0.28, 0.28, 0.30]),   # 挂车 A 形架 + coupler（深灰，可见）
    }

    sun = np.asarray(sun_dir, dtype=np.float64)
    sun = sun / np.linalg.norm(sun)

    for fi in range(len(faces)):
        idx = faces[fi]
        v0, v1, v2 = verts_world[idx]
        # 相机系顶点
        c0 = (view @ np.array([*v0, 1.0]))[:3]
        c1 = (view @ np.array([*v1, 1.0]))[:3]
        c2 = (view @ np.array([*v2, 1.0]))[:3]
        # 背面剔除（相机看向 -z，法线 z 分量应 > 0 朝向相机）
        e1, e2 = c1 - c0, c2 - c0
        n = np.cross(e1, e2)
        if n[2] <= 0:
            continue
        n_world = np.cross(v1 - v0, v2 - v0)
        nl = np.linalg.norm(n_world)
        if nl < 1e-12:
            continue
        n_world = n_world / nl
        lambert = max(0.0, np.dot(n_world, sun))
        shade = ambient + (1 - ambient) * lambert

        # 屏幕坐标
        s0 = (px[idx[0]], py[idx[0]])
        s1 = (px[idx[1]], py[idx[1]])
        s2 = (px[idx[2]], py[idx[2]])
        d0, d1, d2 = depth[idx[0]], depth[idx[1]], depth[idx[2]]
        if min(d0, d1, d2) <= 0.05:
            continue  # 裁剪近面

        xmin = int(max(0, math.floor(min(s0[0], s1[0], s2[0]))))
        xmax = int(min(width - 1, math.ceil(max(s0[0], s1[0], s2[0]))))
        ymin = int(max(0, math.floor(min(s0[1], s1[1], s2[1]))))
        ymax = int(min(height - 1, math.ceil(max(s0[1], s1[1], s2[1]))))
        if xmin > xmax or ymin > ymax:
            continue

        xs = np.arange(xmin, xmax + 1)
        ys = np.arange(ymin, ymax + 1)
        gx, gy = np.meshgrid(xs, ys)

        # 重心坐标
        denom = (s1[1] - s2[1]) * (s0[0] - s2[0]) + (s2[0] - s1[0]) * (s0[1] - s2[1])
        if abs(denom) < 1e-12:
            continue
        w0 = ((s1[1] - s2[1]) * (gx - s2[0]) + (s2[0] - s1[0]) * (gy - s2[1])) / denom
        w1 = ((s2[1] - s0[1]) * (gx - s2[0]) + (s0[0] - s2[0]) * (gy - s2[1])) / denom
        w2 = 1 - w0 - w1
        mask = (w0 >= 0) & (w1 >= 0) & (w2 >= 0)
        if not mask.any():
            continue

        pix_z = w0 * d0 + w1 * d1 + w2 * d2
        region_z = zbuf[ymin:ymax + 1, xmin:xmax + 1]
        closer = mask & (pix_z < region_z)
        if not closer.any():
            continue

        color = group_color.get(int(group_ids[fi]), np.array([0.5, 0.5, 0.5])) * shade
        for c in range(3):
            channel = img[ymin:ymax + 1, xmin:xmax + 1, c]
            channel[closer] = color[c]
        region_z[closer] = pix_z[closer]

    img = np.clip(img * 255, 0, 255).astype(np.uint8)
    return img, zbuf


def make_asphalt_texture(size=512):
    """程序化沥青纹理（NumPy 噪声，无需下载）。"""
    rng = np.random.default_rng(42)
    base = rng.normal(0.32, 0.05, (size, size))
    # 加入大块明暗（模拟补丁）
    coarse = rng.normal(0, 0.04, (size // 16, size // 16))
    coarse_range = coarse.max() - coarse.min()
    coarse_img = Image.fromarray(((coarse - coarse.min()) / (coarse_range + 1e-9) * 255).astype(np.uint8))
    coarse_img = coarse_img.resize((size, size), Image.BILINEAR)
    coarse = np.asarray(coarse_img, dtype=np.float64) / 255.0 * 0.08 - 0.04
    tex = base + coarse
    # 白色停车线（可选，竖线）
    tex[:, size // 2 - 4:size // 2 + 4] += 0.25
    tex = np.clip(tex, 0, 1)
    rgb = np.stack([tex * 0.9, tex * 0.9, tex * 0.95], axis=2)
    return (rgb * 255).astype(np.uint8)


def composite_ground(img, zbuf, verts_world, faces, group_ids, view, K,
                     width, height, texture):
    """将地面三角形用纹理替换（按重心坐标采样贴图）。"""
    tex_img = Image.fromarray(texture)
    tex_arr = np.asarray(tex_img, dtype=np.float64) / 255.0
    th, tw = tex_arr.shape[:2]
    px, py, depth = project(verts_world, view, K, width, height)
    ground_faces = np.where(group_ids == 0)[0]
    for fi in ground_faces:
        idx = faces[fi]
        # 地面用世界坐标 x,y 映射到贴图（平铺）
        uv = verts_world[idx][:, :2] / 2.0  # 每 2m 平铺一次
        uv = (uv * 128).astype(np.int64) % 128  # 取纹理左上 128x128 区域
        # 简化：取三个顶点的平均纹理颜色作为面色
        avg = tex_arr[uv[:, 1] % th, uv[:, 0] % tw].mean(axis=0)
        # 用面法线做简单明暗
        c0 = (view @ np.array([*verts_world[idx[0]], 1.0]))[:3]
        c1 = (view @ np.array([*verts_world[idx[1]], 1.0]))[:3]
        c2 = (view @ np.array([*verts_world[idx[2]], 1.0]))[:3]
        n = np.cross(c1 - c0, c2 - c0)
        if n[2] <= 0:
            continue
        s = [(px[idx[k]], py[idx[k]]) for k in range(3)]
        d = [depth[idx[k]] for k in range(3)]
        if min(d) <= 0.05:
            continue
        xmin = int(max(0, math.floor(min(p[0] for p in s))))
        xmax = int(min(width - 1, math.ceil(max(p[0] for p in s))))
        ymin = int(max(0, math.floor(min(p[1] for p in s))))
        ymax = int(min(height - 1, math.ceil(max(p[1] for p in s))))
        if xmin > xmax or ymin > ymax:
            continue
        gx, gy = np.meshgrid(np.arange(xmin, xmax + 1), np.arange(ymin, ymax + 1))
        denom = (s[1][1] - s[2][1]) * (s[0][0] - s[2][0]) + (s[2][0] - s[1][0]) * (s[0][1] - s[2][1])
        if abs(denom) < 1e-12:
            continue
        w0 = ((s[1][1] - s[2][1]) * (gx - s[2][0]) + (s[2][0] - s[1][0]) * (gy - s[2][1])) / denom
        w1 = ((s[2][1] - s[0][1]) * (gx - s[2][0]) + (s[0][0] - s[2][0]) * (gy - s[2][1])) / denom
        w2 = 1 - w0 - w1
        mask = (w0 >= 0) & (w1 >= 0) & (w2 >= 0)
        if not mask.any():
            continue
        pz = w0 * d[0] + w1 * d[1] + w2 * d[2]
        rz = zbuf[ymin:ymax + 1, xmin:xmax + 1]
        closer = mask & (pz < rz)
        if not closer.any():
            continue
        for c in range(3):
            ch = img[ymin:ymax + 1, xmin:xmax + 1, c].astype(np.float64)
            ch[closer] = avg[c] * 255
            img[ymin:ymax + 1, xmin:xmax + 1, c] = np.clip(ch, 0, 255).astype(np.uint8)
        rz[closer] = pz[closer]
    return img


# ---------------- 标注 ----------------

def compute_label(verts_world, faces, target_face_ids, view, K, width, height,
                  hole_center, hole_edge):
    """计算目标的 YOLO 标签 + 关键点（精确投影）。"""
    target_verts = np.unique(faces[target_face_ids])
    tv = verts_world[target_verts]
    px, py, depth = project(tv, view, K, width, height)
    valid = depth > 0.05
    if valid.sum() < 3:
        return None
    px, py = px[valid], py[valid]
    x1, y1 = px.min(), py.min()
    x2, y2 = px.max(), py.max()
    # 裁剪到图像内
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(width, x2), min(height, y2)
    if x2 <= x1 or y2 <= y1:
        return None
    cx = (x1 + x2) / 2 / width
    cy = (y1 + y2) / 2 / height
    bw = (x2 - x1) / width
    bh = (y2 - y1) / height
    # 关键点投影：coupler 孔中心 + 孔边缘
    kcx, kcy, _ = project(np.array([hole_center]), view, K, width, height)
    kex, key, _ = project(np.array([hole_edge]), view, K, width, height)
    kp = [(kcx[0] / width, kcy[0] / height), (kex[0] / width, key[0] / height)]
    return {
        'yolo': f"0 {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}",
        'bbox_px': (x1, y1, x2, y2),
        'keypoints': kp,
    }


# ---------------- 主流程 ----------------

def sample_camera(hitch_target, idx):
    """球面采样后视相机位姿。"""
    dist = random.uniform(1.2, 3.5)
    elev = random.uniform(5, 22) * math.pi / 180
    azim = random.uniform(-45, 45) * math.pi / 180
    tx, ty, tz = hitch_target
    # 相机在拖钩前方（tractor 侧），看向拖钩
    cx = tx + dist * math.cos(elev) * math.cos(azim)
    cy = ty + dist * math.cos(elev) * math.sin(azim)
    cz = tz + dist * math.sin(elev)
    return (cx, cy, max(0.6, cz))


def render_sample(output_dir, idx, width, height, texture, draw_overlay=True):
    verts, faces, gid, target_fids, ground_n = build_hitch()
    # coupler 孔中心 + 孔边缘（关键点，用于对齐）
    hole_center = np.array([0.0, 0.55, 0.30])
    hole_edge = np.array([0.017, 0.55, 0.30])
    hitch_target = np.array([0.0, 0.15, 0.35])

    eye = sample_camera(hitch_target, idx)
    view = look_at(eye, hitch_target)
    # 内参：约 70° 水平视场
    fx = fy = width / (2 * math.tan(math.radians(35)))
    K = np.array([[fx, 0, width / 2], [0, fy, height / 2], [0, 0, 1]])
    sun_dir = np.array([0.4, 0.3, 0.85])

    img, zbuf = rasterize(verts, faces, gid, view, K, width, height, sun_dir)
    img = composite_ground(img, zbuf, verts, faces, gid, view, K, width, height, texture)

    label = compute_label(verts, faces, target_fids, view, K, width, height,
                          hole_center, hole_edge)
    if label is None:
        return False

    img_path = output_dir / f"hitch_raster_{idx:04d}.png"
    Image.fromarray(img).save(img_path)
    (output_dir / f"hitch_raster_{idx:04d}.txt").write_text(label['yolo'])

    if draw_overlay:
        vis = Image.fromarray(img).convert('RGB')
        d = ImageDraw.Draw(vis)
        x1, y1, x2, y2 = label['bbox_px']
        d.rectangle([x1, y1, x2, y2], outline=(0, 255, 0), width=2)
        for kx, ky in label['keypoints']:
            d.ellipse([kx * width - 3, ky * height - 3,
                       kx * width + 3, ky * height + 3], fill=(255, 0, 0))
        vis.save(output_dir / f"vis_{idx:04d}.png")
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', required=True)
    ap.add_argument('--samples', type=int, default=15)
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--seed', type=int, default=7)
    args = ap.parse_args()

    random.seed(args.seed)
    np.random.seed(args.seed)
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)

    texture = make_asphalt_texture()
    ok = 0
    for i in range(args.samples):
        if render_sample(out, i, args.width, args.height, texture):
            ok += 1
        if (i + 1) % 5 == 0:
            print(f"  {i + 1}/{args.samples}")
    print(f"完成：{ok}/{args.samples} 张有效图像 → {out}")


if __name__ == '__main__':
    main()
