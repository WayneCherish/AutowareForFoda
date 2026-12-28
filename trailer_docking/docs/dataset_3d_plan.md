# 3D 建模数据集方案评估

> **目标**：用 3D 建模渲染替代当前 2D 合成数据，增加环境真实性（地面贴图、光照变化），提升模型泛化能力。  
> **约束**：单类拖钩（kingpin）、单场景（tractor 倒 go align 静止 trailer）、后视相机视角。

---

## 一、现状分析

### 1.1 当前数据集方案

| 方案 | 文件 | 图像数 | 特点 | 局限 |
|------|------|--------|------|------|
| **几何合成** | `generate_dummy_dataset.py` | 120 | 灰色渐变背景 + 简化圆柱拖钩 + 关键点 | 背景单调、无真实感、无视角变化 |
| **2D 仿射增广** | `generate_hitch_angles_v2.py` | 60 | 参考图 + 小角度旋转/缩放/裁剪 | 非真 3D 视角，背景固定 |
| **matplotlib 3D** | `render_hitch_3d.py` | 12 | 简化 3D 几何 + 固定视角 | 渲染质量低（线框感）、标注粗糙 |

**核心问题**：
- 背景过于简单（纯色/渐变），模型易过拟合到"灰色背景 + 规则几何"
- 缺乏真实环境要素（地面纹理、光照变化、遮挡、反光）
- 视角变化有限（matplotlib 3D 仅 12 个固定视角，2D 增广非真 3D 旋转）
- 标注精度不足（matplotlib 渲染的 bbox 是估算值）

### 1.2 目标改进

| 维度 | 当前 | 目标 |
|------|------|------|
| **几何** | 简化 2D/3D 图元 | 真实 3D 模型（CAD 或手工建模） |
| **背景** | 纯色/渐变 | 地面贴图（沥青/水泥/草地）+ 天空/远景 |
| **光照** | 固定 | 多方向光源 + 阴影 + 反光 |
| **视角** | 12 固定 / 2D 仿射 | 自由相机位姿（球面采样/轨迹采样） |
| **标注** | 估算 | 精确投影（3D→2D） |
| **域适应** | 无 | 可加噪声/模糊/色彩扰动 |

---

## 二、3D 渲染技术路线对比

### 2.1 方案矩阵

| 方案 | 工具 | 优势 | 劣势 | 可行性 |
|------|------|------|------|--------|
| **A. Blender** | Blender Python API (`bpy`) | 专业级渲染、PBR 材质、物理光照、GPU 加速 | 安装复杂（Host 无 GUI）、学习曲线陡、脚本工作量大 | ⚠️ Host 需装 bpy wheel（aarch64/x86_64），Orin 可装 |
| **B. PyTorch3D / Kaolin** | PyTorch + 3D 库 | 与训练框架集成、可微渲染 | 安装复杂（需 CUDA 编译）、文档少、调试难 | 🔴 Host 无 GPU，Orin 可试但工作量大 |
| **C. trimesh + pyrender** | Python 3D 库 | 轻量、易上手、支持 PBR、离屏渲染 | 渲染质量中等、无物理光照、需 OpenGL（Orin 有 pyopengl） | ✅ Host/Orin 均可装，快速原型 |
| **D. Open3D** | 3D 可视化库 | 轻量、内置相机控制、支持 PLY/STL 加载 | 渲染质量较低（无 PBR）、文档偏研究 | ✅ Host/Orin 可装，适合快速验证 |
| **E. NVIDIA Omniverse / Isaac Sim** | 工业仿真平台 | 照片级真实感、物理仿真、合成数据生成器 | 极重（需 GPU + 大内存）、学习成本高、Orin Nano 跑不动 | 🔴 不适用（硬件限制） |
| **F. 手写光栅化器** | NumPy/PyTorch 投影 | 完全可控、无依赖 | 开发周期长、无材质/光照、易出 bug | ⚠️ 仅适合极简几何验证 |

### 2.2 推荐路线

**短期（1-2 周）**：**方案 C（trimesh + pyrender）**  
- 理由：安装简单（`pip install trimesh pyrender`）、支持 PBR 材质、可加载 STL/OBJ 模型、支持离屏渲染、与现有 Python 工作流无缝集成。
- Orin 上已有 `pyopengl`，可直接渲染；Host 需装依赖（但 Host 无 GPU，可用 CPU 软渲染或仅用于建模）。

**中期（如效果不足）**：**方案 A（Blender）**  
- 理由：专业级渲染、PBR 材质、物理光照、可控性强。
- 成本：需学习 Blender Python API（`bpy`），建模工作量大（或找现成 3D 模型）。

**不推荐**：方案 B/E/F（硬件限制或开发周期过长）。

---

## 三、3D 建模与场景搭建方案

### 3.1 拖钩 3D 模型

**选项 A**：从参考图重建（photogrammetry）  
- 用参考照片（`codex-clipboard-c0b0508b-*.png`）通过 COLMAP / Meshroom 重建 3D 模型
- 🔴 依赖：需多视角照片（当前仅 1 张），且 Host 无 GPU 跑重建慢

**选项 B**：手工建模（CAD / Blender）  
- 用 Blender / FreeCAD 手工建拖钩模型（圆柱 + A 形架 + 球座）
- 优点：完全可控、几何精确
- 缺点：需学习 3D 建模工具（或用现成模型库）

**选项 C**：参数化生成（推荐）  
- 用 Python 脚本生成拖钩几何（圆柱体 + 长方体 + 球体）
- 库：`trimesh.creation.cylinder()`, `trimesh.creation.box()`, `trimesh.creation.icosphere()`
- 优点：快速、灵活、可参数化调整（直径/高度/角度）
- 缺点：几何简化（但当前 matplotlib 方案已验证足够）

**推荐**：选项 C（参数化），如效果不足再升级到选项 B。

### 3.2 环境要素

#### 地面贴图
**来源**：
- 免费纹理库：[Poly Haven](https://polyhaven.com/textures)、[CC0 Textures](https://cc0textures.com/)、[ambientCG](https://ambientcg.com/)
- 关键词：`asphalt`, `concrete`, `gravel`, `dirt`
- 分辨率：1K-2K（够用，再大无意义）

**应用方式**（trimesh + pyrender）：
```python
import trimesh
import numpy as np

# 加载地面贴图
ground_tex = trimesh.visual.material.SimpleMaterial(
    diffuse=trimesh.visual.texture.TextureVisuals(
        uv=uv_coords,
        image=Image.open('asphalt_2k.jpg')
    )
)

# 创建地面平面
ground = trimesh.creation.box(extents=[10, 10, 0.1])
ground.visual = ground_tex
```

#### 光照
**方案**：
- **方向光**（sunlight）：模拟太阳，可调整角度/强度/颜色
- **环境光**（ambient）：填充阴影
- **点光源**（可选）：模拟车灯/路灯

**trimesh + pyrender 实现**：
```python
import pyrender

# 创建场景
scene = pyrender.Scene()

# 方向光
light = pyrender.DirectionalLight(color=[1.0, 1.0, 1.0], intensity=3.0)
light_pose = np.eye(4)  # 调整位置/角度
scene.add(light, pose=light_pose)

# 环境光（pyrender 默认有）
# scene.ambient_light = [0.3, 0.3, 0.3]
```

#### 相机视角采样
**策略**：
- **球面采样**：在拖钩周围半球面均匀采样相机位姿（模拟后视相机从不同距离/角度观察）
- **轨迹采样**：模拟 tractor 倒车轨迹，在轨迹上采样相机位姿
- **高度范围**：0.8-1.5m（后视相机安装高度）
- **距离范围**：2-10m（倒车过程典型距离）
- **俯仰角**：-10° ~ +10°（轻微俯视/平视）

**实现**（球面采样示例）：
```python
import numpy as np

def sample_camera_pose(hitch_pos, distance_range, height_range, num_samples):
    poses = []
    for _ in range(num_samples):
        # 随机距离和高度
        dist = np.random.uniform(*distance_range)
        height = np.random.uniform(*height_range)
        # 水平角度（0-360°，限制在tractor后方±60°）
        azimuth = np.random.uniform(-60, 60) * np.pi / 180
        
        # 相机位置（车体系：x 前进，y 左，z 上）
        cam_x = hitch_pos[0] + dist * np.cos(azimuth)
        cam_y = hitch_pos[1] + dist * np.sin(azimuth)
        cam_z = height
        
        # 相机朝向拖钩（look-at）
        # ... 构建 4x4 变换矩阵
        poses.append(camera_matrix)
    return poses
```

### 3.3 自动标注（3D → 2D 投影）

**核心优势**：3D 渲染可精确投影 3D 关键点 → 2D 像素坐标，无需手工标注。

**实现**（trimesh + pyrender）：
```python
# 渲染时保存相机内外参
camera = pyrender.PerspectiveCamera(yfov=np.pi / 3.0, aspectRatio=1.0)
camera_pose = ...  # 4x4 矩阵

# 3D 关键点（拖钩中心、顶部）
kp_3d = np.array([
    [hitch_center_x, hitch_center_y, hitch_center_z],
    [hitch_top_x, hitch_top_y, hitch_top_z]
])

# 投影到 2D
K = camera.get_projection_matrix(width, height)
R = camera_pose[:3, :3]
t = camera_pose[:3, 3]
kp_2d = K @ (R @ kp_3d.T + t.reshape(3, 1))
kp_2d = kp_2d[:2] / kp_2d[2]  # 齐次坐标 → 像素坐标

# bbox：拖钩 8 个顶点投影 → 最小外接矩形
vertices_3d = hitch_mesh.vertices
vertices_2d = project(vertices_3d, K, R, t)
x_min, y_min = vertices_2d.min(axis=0)
x_max, y_max = vertices_2d.max(axis=0)
bbox = [x_min, y_min, x_max, y_max]
```

**标注格式**（YOLO）：
```
<class_id> <cx> <cy> <w> <h>  # 归一化中心点 + 宽高
```

---

## 四、实施计划

### 阶段 1：环境搭建（1-2 天）

**任务**：
1. 在 Orin 或 Host 上安装 `trimesh` + `pyrender`
   ```bash
   # Orin
   python3 /tmp/ssh_orin.py "pip3 install trimesh pyrender --user"
   
   # Host（或 aw_dev 容器）
   /tmp/gate_test_venv/bin/pip install trimesh pyrender
   ```
2. 下载地面贴图（2-3 种：沥青/水泥/碎石）
3. 编写最小示例：单个拖钩 + 地面 + 1 个相机视角 → 渲染 + 标注

**验证**：
- 能渲染出带阴影的拖钩图像
- 自动生成的 bbox 准确（可视化检查）

### 阶段 2：模型与场景完善（3-5 天）

**任务**：
1. 参数化拖钩模型（圆柱 + A 形架 + 球座，尺寸可调）
2. 添加 PBR 材质（金属质感、粗糙度）
3. 多光源配置（方向光 + 环境光，角度随机化）
4. 相机位姿采样（球面采样 + 轨迹采样）

**验证**：
- 生成 50 张多角度/多光照图像
- 视觉效果接近真实后视相机（可对比参考照片）

### 阶段 3：批量生成与数据集构建（2-3 天）

**任务**：
1. 批量生成 500-1000 张图像（训练集）+ 100-200 张（验证集）
2. 自动生成 YOLO 格式标注（bbox + 关键点）
3. 可选：加域适应噪声（高斯模糊、色彩抖动、JPEG 压缩）
4. 划分 train/val，生成 `kingpin_3d.yaml`

**验证**：
- 数据集格式与现有 `kingpin_dummy` 兼容
- 用新数据集训练 YOLO，验证 mAP 提升

### 阶段 4：模型重训与评估（2-3 天）

**任务**：
1. 用 3D 数据集重训 YOLO11n
2. 对比测试：dummy 数据集 vs 3D 数据集
3. 导出 ONNX → 构建 TensorRT engine
4. 在 Orin 上验证推理性能

**验证**：
- mAP50 > 0.9（合成数据预期）
- 推理延迟仍 < 10ms（Orin Nano）

---

## 五、风险与缓解

| 风险 | 影响 | 缓解 |
|------|------|------|
| **trimesh/pyrender 安装失败** | 阻塞开发 | 备选：Open3D 或 Blender bpy |
| **渲染质量不足**（无 PBR/阴影） | 模型泛化差 | 升级到 Blender；或加后期处理（OpenCV 增强） |
| **3D 模型不真实** | 域差距大 | 用参考照片重建；或混合真实照片 + 合成数据 |
| **自动标注错误** | 训练失败 | 可视化检查前 50 张；手工修正异常样本 |
| **生成速度过慢**（CPU 渲染） | 时间成本高 | 降低分辨率（640x480）；减少采样数；或用 GPU（Orin） |

---

## 六、预期成果

| 指标 | 当前（dummy） | 目标（3D） |
|------|---------------|------------|
| 数据集规模 | 120 张 | 500-1000 张 |
| 视角多样性 | 12 固定 / 2D 仿射 | 自由 3D 位姿（球面/轨迹采样） |
| 背景真实性 | 灰色渐变 | 地面贴图 + 光照变化 |
| 标注精度 | 估算 | 精确投影（3D→2D） |
| 模型 mAP50 | ~0.9（合成 val） | 预期 > 0.95（更多样化数据） |
| 实车泛化 | 未验证 | 提升（域差距缩小） |

---

## 七、待确认问题

1. **3D 模型来源**：是否有线上 3D 模型库（如 [Sketchfab](https://sketchfab.com/)、[TurboSquid](https://www.turbosquid.com/)）可下载拖钩/挂车模型？还是完全手工建模？
2. **地面贴图版权**：是否接受 CC0（公共领域）贴图？还是需要特定类型（停车场/工地/乡村道路）？
3. **渲染平台**：优先在 Orin（有 GPU）还是 Host（无 GPU，但开发方便）？
4. **时间线**：是否接受 2-3 周完成阶段 1-4？还是需要更快原型（如先用 Open3D 快速出 50 张验证）？
5. **真实照片混合**：是否考虑混合真实参考照片 + 合成数据（混合训练）？

---

## 八、下一步

**建议立即执行**：
1. 在 Orin 上安装 `trimesh` + `pyrender`（5 分钟）
2. 下载 1 张沥青地面贴图（1K 分辨率，CC0 许可）
3. 编写最小示例脚本：单个拖钩 + 地面 + 1 个相机 → 渲染 + 标注
4. 验证渲染效果 + 标注准确性

**预计耗时**：1-2 小时（含安装 + 编码 + 测试）

是否按此方案推进？
