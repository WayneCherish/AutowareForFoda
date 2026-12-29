# HiL 双模式对比系统实现总结

**日期**: 2026-12-28  
**状态**: 代码实现完成，待编译部署验证

## 已完成的工作

### 1. Orin 端 POSE_CMD 处理器（hil_orin/src/hil_main.cpp）

**新增功能**：
- 支持 `--use-injected-pose` 模式切换（argv[7]="injected"）
- **Mode 1 - AUTONOMOUS（自主模式）**：Orin 从全局轨迹独立积分自身位姿（默认）
- **Mode 2 - INJECTED（注入模式）**：Orin 使用 Docker 的 POSE_CMD 作为当前状态，仅输出控制指令
- 接收 POSE_CMD（msg_type=12）时打印 `[POSE_INJECT]` 日志

**关键代码位置**：
```cpp
// Line 112: 模式标志
bool use_injected_pose = false;

// Line 120-123: 参数解析
if (argc > 7 && std::string(argv[7]) == "injected") {
    use_injected_pose = true;
}

// Line 350-365: POSE_CMD 处理器
} else if (msg_type == MsgType::POSE_CMD && effective_len >= sizeof(HilPoseCmd)) {
    if (use_injected_pose) {
        HilPoseCmd pose{};
        std::memcpy(&pose, effective_payload, sizeof(HilPoseCmd));
        current_state.x = pose.x;
        current_state.y = pose.y;
        current_state.theta = pose.theta;
        current_state.v = pose.v;
        std::cout << "[POSE_INJECT] x=" << pose.x << " y=" << pose.y
                  << " theta=" << pose.theta << " v=" << pose.v << std::endl;
    }
}
```

### 2. 启动脚本增强（tools/hil_start_all.sh）

**新增功能**：
- `--mode=autonomous|injected` 命令行选项
- **端口清理检测**：识别 5501 端口冲突，报告占用进程 PID
- **顺序启动验证**：Docker → Map Editor → Orin，每步等待并验证
- **健康检查**：5 秒等待 Docker 初始化，3 秒等待 Map Editor 绑定端口
- 模式传递到 Orin 启动命令

**使用方法**：
```bash
# 自主模式（Orin 独立积分位姿）
tools/hil_start_all.sh --mode=autonomous

# 注入模式（Orin 跟随 Docker 位姿）
tools/hil_start_all.sh --mode=injected

# 跳过 Orin 启动（仅检查）
tools/hil_start_all.sh --skip-orin
```

### 3. Map Editor 对比可视化（已实现，无需修改）

**当前功能验证**：
- ✅ Docker（蓝色）和 Orin（红色）轨迹分别绘制
- ✅ 逐点偏差着色：绿色=阈值内，红色=超阈值
- ✅ **配对差分线段**：在同一弧长 `s` 处连接 Docker↔Orin 的短线段
- ✅ 线段颜色编码偏差幅度：
  - 绿色：`< 0.05m`（极小偏差）
  - 黄色：`< 0.20m`（中等偏差）
  - 红色：`>= 0.20m`（大偏差）
- ✅ 配对阈值：弧长 `s` 差距 `2.0m` 内的状态点配对
- ✅ 偏差刻度线：垂直于路径方向显示偏差大小

**关键代码位置**：
- `src/core/compare_mode.cpp:397-460`：`buildPairedSamples()` 配对算法
- `src/render/renderer.cpp:484-510`：配对差分线段绘制
- `src/app/application.cpp:284-306`：配对数据构建和传递

### 4. 数据流验证

**Docker → Orin**：
- `GLOBAL_TRAJ`（msg_type=1）：12346 个航点，2468.78m 轨迹
- `POSE_CMD`（msg_type=12）：Docker 实时位姿注入（10 Hz）
- `GATE_POINTS`（msg_type=11）：闸机停靠点
- `MAP_META`（msg_type=9）：地图元数据（scene_id + checksum）

**Orin → Docker/Map Editor**：
- `VEHICLE_STATE`（msg_type=5）：Orin 车辆状态（source_id=2），包含弧长 `s`
- `CONTROL_CMD`（msg_type=6）：控制指令（加速度、转向角）
- `DIAG_SNAPSHOT`（msg_type=13）：诊断快照（局部轨迹点列）

**弧长 `s` 同步机制**：
- Docker gateway 通过 `projectReferenceProgress()` 计算每个状态的弧长 `s`
- Orin 通过 `traj_store.findNearest()` 计算自身位置的弧长 `s`
- Map Editor 使用 `s` 进行配对：`buildPairedSamples(max_pairs=500, max_s_gap_m=2.0)`

## 待完成的工作

### 1. 编译和部署

**Option A - 在 Orin 上直接编译**（推荐）：
```bash
# SSH 到 Orin
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2

# 克隆或更新代码
cd ~/hil_orin
git pull origin feature/rtk-navigation

# 编译
mkdir -p build && cd build
cmake .. && make -j$(nproc)

# 验证
./hil_main --help
```

**Option B - 交叉编译**（需要 aarch64 工具链）：
```bash
# 在 NUC 上交叉编译（需要安装 aarch64-linux-gnu-g++）
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_orin
mkdir -p build_cross && cd build_cross
cmake -DCMAKE_CXX_COMPILER=aarch64-linux-gnu-g++ ..
make -j$(nproc)

# 部署到 Orin
scp hil_main jetson@192.168.100.2:/home/jetson/hil_main_new
```

### 2. 环境清理和启动

**端口 5501 清理**：
```bash
# 检查占用
ss -ulpnp | grep ':5501 '

# 如果有残留进程，手动清理（需要 sudo）
sudo fuser -k 5501/udp
# 或
sudo kill <PID>

# 或使用启动脚本自动检测
tools/hil_start_all.sh --mode=injected
# 脚本会报告 "Port 5501 is already in use" 和 PID
```

**完整启动流程**：
```bash
# 1. 清理环境（如果需要）
docker stop autoware_sim && docker rm autoware_sim
pkill -f hil_main_new

# 2. 启动完整仿真链路（注入模式）
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
tools/hil_start_all.sh --mode=injected

# 3. 在 RViz 中操作
# - 点击 Reset 复位车辆到轨迹起点
# - 点击 Start Navigation 开始导航
# - 使用键盘或 RViz 按钮控制车速

# 4. 在 Orin 上启动控制程序
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2
nohup /home/jetson/hil_main_new 192.168.100.1 5500 5500 192.168.100.1 5503 50.0 1.0 injected > /tmp/hil_orin.log 2>&1 &

# 5. 启动 MCAP 录制（可选）
python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \
  5503 /tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10
```

### 3. 验证清单

**Orin 端验证**：
```bash
# 检查进程运行
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ps -ef | grep hil_main'

# 查看日志（注入模式应有 POSE_INJECT）
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'tail -f /tmp/hil_orin.log | grep POSE_INJECT'

# 验证网络连通性
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ping -c 3 192.168.100.1'
```

**Map Editor 端验证**：
- ✅ 加载 `.hdmap` 文件后显示全局轨迹
- ✅ 启动后监听端口 5503（VEHICLE_STATE）和 5501（MAP_REQUEST）
- ✅ 运行后显示 Docker（蓝色）和 Orin（红色）两条轨迹
- ✅ 两条轨迹之间有配对差分线段（绿/黄/红短线）
- ✅ 点击 "Compare" 按钮切换对比模式显示

**Docker 端验证**：
```bash
# 检查 hil_gateway 日志
docker exec autoware_sim bash -c 'tail -f /tmp/hil_gateway.log | grep -E "GLOBAL_TRAJ|POSE_CMD"'

# 验证 ROS2 话题
docker exec autoware_sim bash -c 'source /opt/ros/jazzy/setup.bash; ros2 topic list | grep hil'

# 检查 RViz 界面
# - 车辆模型显示在轨迹起点
# - OperationMode 按钮可点击（INIT → STOP → AUTO）
# - 点击 Start Navigation 后车辆开始运动
```

### 4. 常见问题排查

**问题 1：Orin 日志显示 "Unknown/ignored message type=12"**
- 原因：使用的旧版本二进制，未编译 POSE_CMD 处理器
- 解决：重新编译并部署 `hil_main_new`

**问题 2：Map Editor 只显示一条轨迹（仅 Docker）**
- 原因：Orin 未启动或未发送 VEHICLE_STATE
- 解决：启动 Orin 程序，检查网络连通性

**问题 3：配对差分线段不显示**
- 原因：两端的弧长 `s` 差距 > 2.0m，无法配对
- 解决：确保两端从同一位置开始，或调整 `max_s_gap_m` 参数

**问题 4：端口 5501 被占用**
- 原因：残留的 MapRequestServer 进程
- 解决：`sudo fuser -k 5501/udp` 或重启后清理

## 算法同源验证

**用户关切**："Orin 的算法应该都是从 Docker 验证后摘取出来的"

**代码验证结果**：
- ✅ Orin 链接 `hil_core` 静态库（`CMakeLists.txt:16-20`）
- ✅ 使用相同的核心模块：`TrajectoryStore`, `Planner`（pure pursuit）, `Controller`, `SpeedController`
- ✅ 调用相同的弯道限速函数：`apply_curve_speed_limit()`
- ✅ 车辆参数差异：Docker `wheel_base=2.79`，Orin 硬编码 `wheelbase=3.0`（需统一）

**差异来源**：
1. **控制器上游**：Docker 使用 Autoware 的 `trajectory_follower`，Orin 使用 `hil_core::Controller`
2. **车辆参数**：需统一为相同值以消除参数差异影响
3. **遗留代码**：`orin8g_in_loop/` 有内联限速实现（未部署）

## 性能指标（MCAP 录制后分析）

**预期指标**：
- **横向偏差 RMS**：自主模式 < 0.5m，注入模式 < 0.1m
- **最大横向偏差**：自主模式 < 2.0m，注入模式 < 0.5m
- **配对率**：> 90%（弧长 `s` 差距 < 2.0m 的配对比例）
- **控制频率**：50 Hz（Orin），10 Hz（Docker gateway）

**分析方法**：
```bash
# 使用 Foxglove Studio 打开 MCAP
foxglove-studio /tmp/hil_compare_20261228_1430.mcap

# 查看话题
# - /hil/compare/docker/vehicle_state
# - /hil/compare/orin/vehicle_state
# - /hil/compare/orin/control_cmd

# 绘制轨迹对比图
# - X轴：时间或弧长 s
# - Y轴：横向偏差（m）
# - 两条曲线：Docker vs Orin
```

## 下一步计划

1. **编译部署**：在 Orin 上编译新版本 `hil_main`
2. **自主模式测试**：验证两端独立积分的轨迹一致性
3. **注入模式测试**：验证控制指令对 Docker 位姿的跟踪能力
4. **参数统一**：将 Orin 的 `wheelbase` 从 3.0 改为 2.79
5. **性能优化**：根据 MCAP 数据分析偏差来源，优化控制器参数
6. **文档完善**：编写用户操作手册和调试指南

---

**当前状态**：代码实现完成，语法检查通过，待编译和实车验证。
