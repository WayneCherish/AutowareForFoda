# HiL 环境管理和互锁机制

## 问题背景

1. **端口占用问题**：旧程序可能占用端口 5503，需要清理
2. **Docker 频繁重启**：autoware_sim 需要频繁 stop/start 才能恢复
3. **组件依赖关系**：Docker、Orin、Map Editor 之间有严格的启动依赖

## 解决方案

### 1. 环境检查和清理脚本

**文件：`/home/wayne/hil_start_and_check.sh`**

功能：
- 清理旧的 MCAP recorder 进程
- 清理残留的 hil 相关进程
- 检查并释放端口 5503
- 验证 Docker autoware_sim 运行状态
- 检查 hil_gateway 节点
- 验证 Orin 连接和进程
- 检查 RVIZ 状态
- 验证数据流完整性

使用方法：
```bash
bash /home/wayne/hil_start_and_check.sh
```

### 2. 实时监控脚本

**文件：`/home/wayne/hil_monitor.sh`**

功能：
- 实时监控 Docker、Orin、RVIZ 状态
- 显示 hil_gateway 进程状态
- 监控 Orin 网络连接和进程
- 显示端口 5503 状态
- 显示网络连接统计
- 每 5 秒刷新一次

使用方法：
```bash
bash /home/wayne/hil_monitor.sh
```

### 3. 完整工作流脚本

**文件：`/home/wayne/hil_full_workflow.sh`**

功能：
- 一键完成环境检查
- 提示用户操作 RVIZ
- 自动录制 90 秒数据
- 自动分析录制结果

使用方法：
```bash
bash /home/wayne/hil_full_workflow.sh
```

## 组件依赖关系

### 启动顺序

```
1. Docker autoware_sim
   └─ hil_gateway (必须运行)
      └─ 镜像数据到 127.0.0.1:5503

2. Orin hil_main_v3
   └─ 接收 Docker 的全局规划
      └─ 镜像数据到 192.168.100.1:5503

3. RVIZ
   └─ 显示地图和轨迹
      └─ 用户操作（Set Start Point, Start Navigation）

4. Map Editor (可选)
   └─ 接收 Docker 和 Orin 数据
      └─ 显示对比可视化

5. MCAP Recorder
   └─ 监听端口 5503
      └─ 录制对比数据
```

### 互锁机制

#### Docker -> Orin 依赖

**问题：** Orin 需要接收 Docker 的全局规划才能工作

**解决方案：**
1. Docker hil_gateway 启动后，会发布全局规划
2. Orin hil_main_v3 启动后，会等待接收全局规划
3. 如果 Orin 未收到全局规划，会处于 WAIT_MAP 状态

**检查方法：**
```bash
# 检查 Orin 日志
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'tail -20 /tmp/hil_orin_final.log'

# 预期看到：
# [GLOBAL_TRAJ] Received (traj_valid=1, waypoints=...)
# [STATE] x=... y=... theta=... v=... steer=...
```

#### Docker -> Map Editor 依赖

**问题：** Map Editor 需要接收 Docker 和 Orin 的数据才能显示对比

**解决方案：**
1. Map Editor 监听端口 5503
2. Docker hil_gateway 镜像数据到 127.0.0.1:5503
3. Orin hil_main_v3 镜像数据到 192.168.100.1:5503
4. Map Editor 接收两路数据并显示对比

**检查方法：**
```bash
# 检查端口 5503 是否有数据
python3 << 'PYTHON'
import socket
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('0.0.0.0', 5503))
sock.settimeout(3.0)
try:
    while True:
        data, addr = sock.recvfrom(65536)
        print(f"收到 {len(data)} 字节从 {addr}")
except socket.timeout:
    print("超时：没有收到数据")
PYTHON
```

#### RVIZ 操作依赖

**问题：** 车辆不会自动移动，需要用户操作

**解决方案：**
1. 用户在 RVIZ 中点击 "Set Start Point"
2. 用户点击 "Start Navigation"
3. 用户使用键盘控制或自动驾驶模式

**检查方法：**
```bash
# 检查车辆速度
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; timeout 3 ros2 topic echo /vehicle/status/velocity_status --once 2>/dev/null' | grep longitudinal_velocity

# 预期：非零速度值
```

## Docker 频繁重启问题

### 可能原因

1. **内存泄漏**：长时间运行导致内存不足
2. **DDS 配置问题**：CycloneDDS 配置不正确
3. **网络问题**：UDP 端口冲突或网络中断
4. **进程残留**：旧进程未正确清理

### 解决方案

#### 1. 定期清理和重启

创建定时任务（可选）：
```bash
# 每 4 小时重启一次（可选）
0 */4 * * * docker restart autoware_sim
```

#### 2. 监控内存使用

```bash
# 检查 Docker 容器内存使用
docker stats autoware_sim --no-stream
```

#### 3. 检查 DDS 配置

```bash
# 检查 CycloneDDS 配置文件
docker exec autoware_sim cat /cyclonedds.xml
```

#### 4. 清理进程残留

```bash
# 清理所有相关进程
pkill -f "mcap_recorder.py"
pkill -f "hil_main"
docker exec autoware_sim pkill -f "rviz2.*defunct"
```

## 故障排除

### 问题 1：端口 5503 被占用

**症状：**
```
bind failed: Address already in use
```

**解决：**
```bash
# 查找占用进程
ss -ulpn | grep ":5503 "
ps aux | grep mcap | grep -v grep

# 清理
pkill -f "mcap_recorder.py"
sleep 2

# 验证
ss -ulpn | grep ":5503 "  # 应该无输出
```

### 问题 2：Orin 未收到全局规划

**症状：**
```
[Orin] [WAIT_MAP] Waiting for map...
```

**解决：**
1. 检查 Docker hil_gateway 是否运行
2. 检查网络连接：`ping 192.168.100.2`
3. 重启 Orin hil_main_v3：
```bash
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2
pkill -f hil_main_v3
/home/jetson/hil_main_v3 --peer-ip=192.168.100.1 --peer-port=5500 \
  --local-port=5500 --mirror-ip=192.168.100.1 --mirror-port=5503 \
  --freq=50 --mode=injected --config=/home/jetson/vehicle_params.conf
```

### 问题 3：RVIZ 僵尸进程

**症状：**
```
[rviz2] <defunct>
```

**解决：**
```bash
# 清理僵尸进程
docker exec autoware_sim bash -lc 'pkill -9 -f "rviz2.*defunct" || true'

# 重启 RVIZ
docker exec -d autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; export CYCLONEDDS_URI=file:///cyclonedds.xml; export DISPLAY=:0; rviz2 -d /home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/rviz/rtk_simulation.rviz'
```

### 问题 4：数据流不完整

**症状：**
- 只收到 Docker 数据，没有 Orin 数据
- 或只收到 Orin 数据，没有 Docker 数据

**解决：**
```bash
# 检查 Docker hil_gateway
docker exec autoware_sim ps aux | grep hil_gateway | grep -v grep

# 检查 Orin hil_main_v3
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep'

# 检查网络连接
ping -c 3 192.168.100.2

# 检查端口监听
ss -ulpn | grep -E ":(5500|5501|5502|5503) "
```

## 最佳实践

### 1. 每次运行前检查环境

```bash
bash /home/wayne/hil_start_and_check.sh
```

### 2. 使用监控脚本实时监控

```bash
# 在一个终端运行监控
bash /home/wayne/hil_monitor.sh

# 在另一个终端运行录制
bash /home/wayne/record_now.sh
```

### 3. 定期清理和重启

如果遇到问题，按以下顺序清理：

```bash
# 1. 清理录制器
pkill -f "mcap_recorder.py"

# 2. 清理 RVIZ 僵尸进程
docker exec autoware_sim bash -lc 'pkill -9 -f "rviz2.*defunct" || true'

# 3. 重启 Docker（如果需要）
docker restart autoware_sim

# 4. 重启 Orin（如果需要）
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'pkill -f hil_main_v3; sleep 2; /home/jetson/hil_main_v3 --peer-ip=192.168.100.1 --peer-port=5500 --local-port=5500 --mirror-ip=192.168.100.1 --mirror-port=5503 --freq=50 --mode=injected --config=/home/jetson/vehicle_params.conf > /tmp/hil_orin_final.log 2>&1 &'
```

### 4. 使用完整工作流

```bash
bash /home/wayne/hil_full_workflow.sh
```

## 工具清单

- `/home/wayne/hil_start_and_check.sh` - 环境检查和清理
- `/home/wayne/hil_monitor.sh` - 实时监控
- `/home/wayne/hil_full_workflow.sh` - 完整工作流
- `/home/wayne/record_now.sh` - 录制脚本
- `/home/wayne/analyze_hil_mcap.py` - 分析工具

