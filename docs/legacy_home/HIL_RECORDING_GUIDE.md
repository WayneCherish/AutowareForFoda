# HiL Docker/Orin 对比录制指南

## 问题背景

之前的录制文件（约 10-20 秒）太短，无法有效对比 Docker 和 Orin 的控制差异。
用户反馈："太短了，对错分辨不出来"

## 解决方案

### 1. 录制 90 秒的对比数据

运行以下脚本进行录制：

```bash
bash /home/wayne/hil_record_90s.sh /home/wayne/hil_compare_90s_$(date +%Y%m%d_%H%M%S).mcap
```

**前提条件：**
- Docker `autoware_sim` 容器运行中
- `hil_gateway` 节点正在镜像数据到 NUC 端口 5503
- Orin `hil_main_v3` 正在运行并镜像数据到 192.168.100.1:5503
- 端口 5503 可用

**录制过程中：**
- 脚本会显示实时统计信息（每 15 秒）
- 你可以在 RVIZ 中操作车辆移动
- 按 Ctrl+C 可提前停止
- 等待 90 秒自动停止

### 2. 分析录制数据

录制完成后，运行分析脚本：

```bash
python3 /home/wayne/analyze_hil_mcap.py /home/wayne/hil_compare_90s_*.mcap
```

分析脚本会输出：
- 录制时长和数据量
- Docker 车辆状态（速度、弧长、移动距离）
- Orin 车辆状态和控制指令
- 录制质量评估

### 3. 使用 Foxglove 查看

```bash
foxglove-cli /home/wayne/hil_compare_90s_*.mcap
```

或在 Foxglove Studio 中打开 MCAP 文件。

## 关键指标

好的录制应该满足：

1. **时长 >= 60 秒**：覆盖多个轨迹段
2. **消息数 >= 1000**：足够的数据密度
3. **车辆移动距离 > 10m**：证明车辆在轨迹上运动
4. **控制指令有变化**：方向盘转角、加速度有波动

## 当前状态

根据最新分析：
- ✓ Docker hil_gateway 运行中
- ✓ Orin hil_main_v3 运行中（已运行 15+ 小时）
- ✗ 车辆当前静止（v=0, s 不变）
- ⚠ 需要让车辆动起来才能有效对比

## 让车辆移动的方法

1. **在 RVIZ 中操作**：
   - 点击 "Set Start Point" 设置起点
   - 点击 "Start Navigation" 开始导航
   - 使用键盘控制或自动驾驶模式

2. **通过命令行设置路由**：
   ```bash
   docker exec autoware_sim bash -lc '
   source /opt/ros/jazzy/setup.bash
   # 需要设置具体的路由点
   '
   ```

3. **检查操作模式**：
   ```bash
   docker exec autoware_sim bash -lc '
   source /opt/ros/jazzy/setup.bash
   ros2 topic echo /api/operation_mode/state --once
   '
   ```

## 文件说明

- `/home/wayne/hil_record_90s.sh` - 录制脚本
- `/home/wayne/analyze_hil_mcap.py` - 分析脚本
- `/home/wayne/run_hil_recording.sh` - 备用录制脚本（带延时）

## 示例工作流

```bash
# 1. 确保 Docker 和 Orin 都在运行
docker ps | grep autoware_sim
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep'

# 2. 录制 90 秒
bash /home/wayne/hil_record_90s.sh /home/wayne/hil_compare_$(date +%Y%m%d_%H%M%S).mcap

# 3. 分析结果
python3 /home/wayne/analyze_hil_mcap.py /home/wayne/hil_compare_*.mcap

# 4. 在 Foxglove 中查看
foxglove-cli /home/wayne/hil_compare_*.mcap
```

## 故障排除

**问题：端口 5503 被占用**
```bash
ss -ulpn | grep :5503
# 找到占用进程并停止
```

**问题：没有数据**
- 检查 Docker hil_gateway 是否在镜像到 127.0.0.1:5503
- 检查 Orin 是否在镜像到 192.168.100.1:5503
- 检查网络连接：`ping 192.168.100.2`

**问题：车辆不移动**
- 检查 RVIZ 中的操作模式按钮
- 确认已设置路由（Set Start Point）
- 检查 /api/operation_mode/state 是否为 AUTONOMOUS
