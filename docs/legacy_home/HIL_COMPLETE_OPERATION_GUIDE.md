# HiL Docker/Orin 对比录制完整操作指南

## 问题背景

用户反馈："太短了，对错分辨不出来"

原因分析：
1. 之前的录制只有 10-20 秒
2. 车辆静止（v=0, s=0），控制指令恒定
3. 无法体现 Docker 和 Orin 的算法差异

## 系统状态检查

### 1. 检查 Docker 容器

```bash
docker ps | grep autoware_sim
```

预期输出：应该显示 autoware_sim 容器正在运行

### 2. 检查 hil_gateway 节点

```bash
docker exec autoware_sim bash -lc 'ps aux | grep hil_gateway | grep -v grep'
```

预期输出：显示 hil_gateway_node 进程

### 3. 检查 Orin 进程

```bash
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep'
```

预期输出：显示 hil_main_v3 进程

### 4. 检查 RVIZ

```bash
docker exec autoware_sim bash -lc 'ps aux | grep rviz2 | grep -v grep'
```

预期输出：显示 rviz2 进程（排除 defunct 僵尸进程）

### 5. 检查端口 5503

```bash
ss -ulpn | grep ":5503 "
```

如果端口被占用，清理：

```bash
pkill -f "mcap_recorder.py"
sleep 2
ss -ulpn | grep ":5503 "  # 应该无输出
```

## 录制操作流程

### 步骤 1：让车辆移动

**在 RVIZ 界面中操作：**

1. 点击 "Set Start Point" 按钮设置起点
2. 点击 "Start Navigation" 开始导航
3. 使用以下方式之一让车辆移动：
   - 键盘控制：使用方向键控制油门/刹车
   - 自动驾驶：点击 "Autonomous" 模式按钮

**验证车辆是否移动：**

```bash
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; timeout 3 ros2 topic echo /vehicle/status/velocity_status --once 2>/dev/null' | grep longitudinal_velocity
```

预期：应该看到非零的速度值

### 步骤 2：录制 90 秒数据

**方法 A：使用简单脚本（推荐）**

```bash
bash /home/wayne/record_now.sh
```

**方法 B：使用带检查的脚本**

```bash
bash /home/wayne/hil_record_90s.sh /home/wayne/hil_compare_$(date +%Y%m%d_%H%M%S).mcap
```

**录制过程中：**
- 脚本会显示实时统计（每 15 秒）
- 继续操作 RVIZ 让车辆移动
- 可以按 Ctrl+C 提前停止
- 等待 90 秒自动停止

**预期输出：**
```
[mcap_recorder] listening on 0.0.0.0:5503
[mcap_recorder] channel: /hil/compare/docker/vehicle_state
[mcap_recorder] channel: /hil/compare/orin/vehicle_state
[mcap_recorder] channel: /hil/compare/orin/control_cmd
[mcap_recorder] packets=150 t5_s1=60 t5_s2=50 t6_s2=40
...
```

### 步骤 3：分析录制结果

```bash
python3 /home/wayne/analyze_hil_mcap.py /home/wayne/hil_compare_*.mcap
```

**预期输出：**

```
=== HiL MCAP 数据分析 ===
文件: /home/wayne/hil_compare_20261229_092500.mcap
大小: 450.2 KB

Channel 数量: 3
消息总数: 2500

=== Docker 数据 ===
车辆状态消息: 1200
  速度范围: 0.000 - 3.500 m/s
  弧长 s 范围: 10.500 - 250.300 m
  轨迹移动距离: 239.800 m
  ✓ 车辆已移动 (239.8 m)

=== Orin 数据 ===
车辆状态消息: 800
  速度范围: 0.000 - 3.200 m/s
  弧长 s 范围: 10.800 - 248.900 m

控制指令消息: 800
  方向盘转角: -0.2500 - 0.3200 rad
  加速度: -0.5000 - 1.2000 m/s²
  转角变化范围: 0.5700 rad

=== 录制质量评估 ===
✓ 时长充足 (90s >= 60s)
✓ 数据量充足 (2500 条消息)
✓ 车辆有效运动

总体评分: 3/3
✓ 录制质量良好，可用于分析
```

### 步骤 4：在 Foxglove 中查看

```bash
foxglove-cli /home/wayne/hil_compare_*.mcap
```

或在 Foxglove Studio 中打开 MCAP 文件。

## 成功标准

高质量录制应满足：

1. **时长**: >= 60 秒（推荐 90 秒）
2. **消息数**: >= 1000 条
3. **车辆移动**: > 10 米（推荐 > 100 米）
4. **控制变化**: 方向盘转角和加速度有波动
5. **数据完整性**: Docker 和 Orin 数据都有记录

## 故障排除

### 问题 1：端口 5503 被占用

```bash
# 查看占用进程
ss -ulpn | grep ":5503 "
ps aux | grep mcap | grep -v grep

# 清理
pkill -f "mcap_recorder.py"
sleep 2
```

### 问题 2：没有数据

检查：
1. Docker hil_gateway 是否在运行
2. Orin hil_main_v3 是否在运行
3. 网络连接：`ping 192.168.100.2`
4. 端口转发：`ss -ulpn | grep -E ":550[0-3]"`

### 问题 3：车辆不移动

检查：
1. RVIZ 是否显示地图和轨迹
2. 是否设置了起点（Set Start Point）
3. 是否启动了导航（Start Navigation）
4. 操作模式是否为 AUTONOMOUS

```bash
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; timeout 2 ros2 topic echo /api/operation_mode/state --once 2>/dev/null'
```

### 问题 4：录制文件太小（< 100KB）

可能原因：
- 录制时间太短
- 网络丢包严重
- 进程已停止

解决：
- 延长录制时间到 90 秒
- 检查网络连接稳定性
- 确认 Docker 和 Orin 进程持续运行

## 文件说明

### 录制工具

- `/home/wayne/record_now.sh` - 简单录制脚本（推荐）
- `/home/wayne/hil_record_90s.sh` - 带前置检查的录制脚本
- `/home/wayne/run_hil_recording.sh` - 备用录制脚本

### 分析工具

- `/home/wayne/analyze_hil_mcap.py` - MCAP 数据分析和质量评估

### 文档

- `/home/wayne/HIL_RECORDING_GUIDE.md` - 录制指南
- `/home/wayne/HIL_COMPLETE_OPERATION_GUIDE.md` - 本文档

## 完整工作流示例

```bash
# 1. 检查系统状态
docker ps | grep autoware_sim
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep'
docker exec autoware_sim bash -lc 'ps aux | grep rviz2 | grep -v grep'

# 2. 清理端口（如果需要）
pkill -f "mcap_recorder.py" 2>/dev/null
sleep 2

# 3. 在 RVIZ 中操作车辆移动
# （手动操作：Set Start Point -> Start Navigation -> 控制车辆）

# 4. 录制 90 秒
bash /home/wayne/record_now.sh

# 5. 分析结果
python3 /home/wayne/analyze_hil_mcap.py /home/wayne/hil_compare_*.mcap

# 6. 在 Foxglove 中查看
foxglove-cli /home/wayne/hil_compare_*.mcap
```

## 关键技术细节

### 数据流向

```
Docker (autoware_sim)
  └─ hil_gateway_node
      ├─ 订阅: /localization/kinematic_state
      ├─ 订阅: /control/command/control_cmd
      └─ 镜像: UDP -> 127.0.0.1:5503
                  ↓
              NUC Host (端口 5503)
                  ↑
              Orin (hil_main_v3)
                  └─ 镜像: UDP -> 192.168.100.1:5503
```

### MCAP Channel 结构

- `/hil/compare/docker/vehicle_state` - Docker 车辆状态
- `/hil/compare/docker/control_cmd` - Docker 控制指令（如果启用）
- `/hil/compare/orin/vehicle_state` - Orin 车辆状态
- `/hil/compare/orin/control_cmd` - Orin 控制指令

### 消息频率

- 目标频率：50 Hz
- Docker 状态：~50 Hz
- Orin 状态：~50 Hz
- Orin 控制：~50 Hz

90 秒录制预期：
- Docker 状态：~4500 条
- Orin 状态：~4500 条
- Orin 控制：~4500 条
- 总计：~13500 条消息

## 下一步

录制完成后，可以：

1. 分析 Docker 和 Orin 的控制差异
2. 计算轨迹偏差（横向/纵向）
3. 识别算法不一致的位置
4. 优化 Orin 算法参数
5. 生成对比报告

