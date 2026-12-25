# HiL 端到端验证更新（2026-12-25）

## 验证结果

**真实网络联调通过** ✅

### 测试环境
- **NUC (Docker/Map Editor 模拟)**: 172.16.21.250
- **Orin (下位机)**: 172.16.21.112 (aarch64, JetPack 5.1)
- **网络**: 同网段直连，延迟 ~4ms

### 验证项目

#### 1. 协议链路完整性 ✅
- MAP_REQUEST: Orin → NUC (周期性重发，1s 间隔)
- GLOBAL_TRAJ: NUC → Orin (100 航点，99m 直线)
- POSE_CMD: NUC → Orin (10 Hz，持续发送)
- DIAG_SNAPSHOT: Orin → NUC (10 Hz，含完整局部轨迹点列)

#### 2. 生命周期状态机 ✅
- WAIT_MAP → WAIT_POSE → ACTIVE 转换正常
- 收到 GLOBAL_TRAJ 后进入 ACTIVE 状态
- POSE_CMD 超时（500ms）后回到 WAIT_POSE

#### 3. 局部轨迹提取 ✅
- 局部轨迹点列长度：65-71 点（动态变化）
- 点列编码：112B header + N×32B 点
- 验证公式：`len(payload) == 112 + local_point_count * 32`
- 自车坐标系输出：x_ego ∈ [-10, 60]m, y_ego ∈ [-20, 20]m

#### 4. 控制输出 ✅
- 直线场景：steer ≈ 3e-09 rad（接近零，符合预期）
- 目标车速：10 m/s（默认巡航速度）
- 曲率：0.00000（直线无曲率）
- 控制频率：50 Hz

### 测试数据示例

```
DIAG#1: life=ACTIVE map=1 pose=1 pts=65 steer=0.0000 v=10.00
  points: 2192B = 112+65*32 OK
DIAG#2: life=ACTIVE map=1 pose=1 pts=65 steer=0.0000 v=10.00
  points: 2192B = 112+65*32 OK
DIAG#3: life=ACTIVE map=1 pose=1 pts=71 steer=0.0000 v=10.00
  points: 2384B = 112+71*32 OK
```

## 已知限制

1. **无 GUI 可视化**: 当前环境无 X11/Wayland，Map Editor 无法启动。使用 CLI 工具验证协议链路。
2. **无真实仿真数据**: Docker 侧无完整 Autoware 仿真，使用 Python 脚本模拟 GLOBAL_TRAJ + POSE_CMD。
3. **开环模式**: Orin 忽略 Docker 的 LOCAL_PLAN 反馈，内部模拟车辆运动学（已知的开环 vs 闭环差异，本次不分析）。

## 后续工作

1. **参数调优**: 分析 Docker-Orin 偏差（lat RMS 5.532m），调整预瞄距离、速度增益等参数。
2. **闭环集成**: 让 Orin 接收 Docker 的 LOCAL_PLAN 反馈，实现真正的闭环 HiL。
3. **GUI 可视化**: 在有图形界面的环境启动 Map Editor，验证 ego-frame 对比视图。

## 测试脚本

- `/tmp/real_network_test_v2.py`: 完整协议链路测试（监听 MAP_REQUEST + 发送 GLOBAL_TRAJ/POSE_CMD + 捕获 DIAG）
- `/tmp/simulate_docker.py`: 模拟 Docker 侧行为（发送 GLOBAL_TRAJ + POSE_CMD）
- `/tmp/hil_cli_visualizer.py`: CLI 可视化工具（无 GUI 环境下的替代方案）

## Git 提交

### local-rtk (feature/rtk-navigation)
- `8c5d0c6` fix(orin8g): 周期性重发 MAP_REQUEST 消除启动时序依赖
- `bfb8990` feat(hil): DIAG_SNAPSHOT 全量局部轨迹点列 + HilDiagPathPoint 结构体

### gps_map_editor (dev/gps-map-editor-yaml)
- `f937e47` feat(compare): 自车坐标固定比例对比视图 + DIAG_SNAPSHOT 解码

所有提交已在本地保存，待 SSH/Git 环境恢复后可 push。
