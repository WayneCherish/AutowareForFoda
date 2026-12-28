# HiL 清洁启动指南

**版本**: v1.0  
**日期**: 2026-12-28  
**目的**: 从零开始，按正确顺序清理、检查、配置、启动并验证 HiL 系统

---

## 系统架构概览

```
[NUC Host]                    [Docker autoware_sim]           [Orin]
                              (RTK 仿真 + HiL 网关)            (纯 C++ 对比)
Map Editor (:5503) ←───────── hil_gateway ───────────────→ hil_main
                              (UDP 5500 → Orin)              (接收轨迹，计算控制)
     ↓
 对比可视化
 (Docker vs Orin)
```

**网络拓扑**:
- NUC 直连网口: `enp88s0` = `192.168.100.1/24`
- Orin: `192.168.100.2` (需先验证连通性)
- Docker 内: `autoware_sim` 容器，host 网络模式

---

## 一、前期清理（必须先执行）

### 1.1 清理 Docker 内旧进程

**操作位置**: `[Host]` (NUC 主机)

```bash
docker exec autoware_sim bash -lc '
  # 终止所有 HiL 和 RTK 相关进程
  pkill -9 -f "ros2 launch rtk_demos" || true
  pkill -9 -f "hil_gateway_node" || true
  pkill -9 -f "rtk_waypoint_follower" || true
  
  # 清理僵尸进程（等待 2 秒让内核回收）
  sleep 2
  
  # 验证清理结果
  echo "=== 剩余进程检查 ==="
  ps -ef | grep -E "hil|rtk|ros2 launch" | grep -v grep || echo "无残留进程"
'
```

**预期输出**: `无残留进程` 或仅剩当前 shell 相关进程

**如果仍有残留**: 记录进程 ID，使用 `kill -9 <PID>` 强制终止

---

### 1.2 清理 NUC 上的 Map Editor 进程

**操作位置**: `[Host]`

```bash
# 终止可能残留的 Map Editor
pkill -f "gps_map_editor" || true

# 检查 5503 端口是否释放
ss -ulpn | grep :5503 || echo "端口 5503 已释放"
```

**预期输出**: `端口 5503 已释放`

---

### 1.3 清理 Orin 上的旧进程（可选，需先验证连通性）

**前置条件**: 先执行"二、环境检查"中的 Orin 连通性测试

**操作位置**: `[Orin SSH]`

```bash
# SSH 登录后执行
pkill -f "hil_main" || true
pkill -f "orin8g_in_loop" || true

echo "=== Orin 清理完成 ==="
ps -ef | grep hil | grep -v grep || echo "无残留进程"
```

---

## 二、环境检查（启动前必须全部通过）

### 2.1 检查 NUC 网络接口

**操作位置**: `[Host]`

```bash
echo "=== NUC 网络状态 ==="
ip addr show enp88s0 | grep "inet "
ip addr show wlo1 | grep "inet "

echo ""
echo "=== 路由表 ==="
ip route | grep -E "192.168.100|172.16"
```

**预期输出**:
```
inet 192.168.100.1/24 brd 192.168.100.255 scope global enp88s0
inet 172.16.21.250/23 brd 172.16.21.255 scope global wlo1

192.168.100.0/24 dev enp88s0 proto kernel scope link src 192.168.100.1
172.16.20.0/23 dev wlo1 proto kernel scope link src 172.16.21.250
```

**如果 `enp88s0` 无 IP**: 执行 `sudo ip addr add 192.168.100.1/24 dev enp88s0`

---

### 2.2 检查 Docker 容器状态

**操作位置**: `[Host]`

```bash
echo "=== Docker 容器状态 ==="
docker ps --format 'table {{.Names}}\t{{.Status}}\t{{.Image}}' | grep -E "autoware_sim|aw_dev|mlp_dev"

echo ""
echo "=== autoware_sim 网络配置 ==="
docker exec autoware_sim bash -lc 'ip addr show eth0 2>/dev/null | grep "inet " || echo "使用 host 网络"'
```

**预期输出**: 三个容器均为 `Up` 状态

---

### 2.3 检查地图文件

**操作位置**: `[Host]`

```bash
MAP_FILE="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap"

echo "=== 地图文件检查 ==="
ls -lh "$MAP_FILE"
echo ""
echo "地图前 5 行:"
head -5 "$MAP_FILE"
```

**预期输出**: 文件存在，大小约 144KB，首行包含 `format: hil_map_v1`

---

### 2.4 检查 Map Editor 可执行文件

**操作位置**: `[Host]`

```bash
EDITOR_DIR="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build-debug"

echo "=== Map Editor 检查 ==="
ls -lh "$EDITOR_DIR/gps_map_editor"
echo ""
echo "依赖库检查:"
cd "$EDITOR_DIR"
LD_LIBRARY_PATH=".deps/root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH" \
  ldd ./gps_map_editor 2>/dev/null | grep "not found" || echo "所有依赖库已找到"
```

**预期输出**: 可执行文件存在，无 `not found` 提示

**如果有依赖缺失**: 确保在正确目录运行，或使用 `.deps/root/usr/lib/x86_64-linux-gnu` 路径

---

### 2.5 检查 Orin 连通性（关键步骤）

**操作位置**: `[Host]`

```bash
echo "=== Orin 连通性测试 ==="
ping -c 3 -W 2 192.168.100.2

if [ $? -eq 0 ]; then
  echo ""
  echo "✓ Orin 可达，尝试 SSH..."
  ssh -F /tmp/ssh_clean_config -o ConnectTimeout=5 jetson@192.168.100.2 'echo "Orin SSH 成功"; uname -m'
else
  echo ""
  echo "✗ Orin 不可达，可能原因:"
  echo "  1. Orin eth0 未配置 IP"
  echo "  2. 网线未连接或故障"
  echo "  3. Orin 防火墙阻止 ICMP"
  echo ""
  echo "解决方案:"
  echo "  - 在 Orin 上执行: sudo ip addr add 192.168.100.2/24 dev eth0"
  echo "  - 或改用 WiFi 链路 (172.16.21.112)，但需修改 Docker 启动参数"
fi
```

**如果 Orin 不可达**:

2026年12月28日
**方案 A**: 修复直连网络（推荐）
- 在 Orin 上执行: `sudo ip addr add 192.168.100.2/24 dev eth0`
- 检查网线连接
- 重试 ping

**方案 B**: 使用 WiFi 链路（备选）
- 确认 Orin WiFi IP: `172.16.21.112`
- 后续 Docker 启动参数改为: `hil_target_ip:=172.16.21.112 hil_mirror_ip:=172.16.21.250`

---

### 2.6 检查端口占用

**操作位置**: `[Host]`

```bash
echo "=== HiL 相关端口检查 ==="
ss -ulpn | grep -E ":550[0-9]" || echo "所有 HiL 端口空闲"

echo ""
echo "说明:"
echo "  5500: Orin 接收端口 (hil_main)"
echo "  5502: Docker 镜像输出 (旧配置)"
echo "  5503: Map Editor 对比端口 (hil_compare_hub)"
```

**预期输出**: 如果已清理，应显示 `所有 HiL 端口空闲`

---

## 三、依次配置各个环境

**在 NUC 终端执行**：
docker stop autoware_sim
docker ps 
```bash
# 1.1 授权 X11 转发
xhost +local:

# 1.2 启动容器（如果未运行）
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  autoware-sim:custom -lc 'sleep infinity'

# 1.3 进入容器
docker exec -it -u aw autoware_sim bash

### 3.1 启动 Docker 内的 RTK 仿真 + HiL 网关

**操作位置**: `[Host]`

**步骤 1**: 打开 Docker 终端

```bash
docker exec -it autoware_sim bash
```

**步骤 2**: 在容器内设置环境并启动

```bash
# 容器内执行
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 启动 RTK 仿真 + HiL 网关（使用直连网络）
ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  launch_rviz:=true \
  enable_hil:=true \
  hil_target_ip:=192.168.100.2 \
  hil_target_port:=5500 \
  hil_mirror_ip:=127.0.0.1 \
  hil_mirror_port:=5503
```

**预期输出**:
- RViz 窗口弹出（可能需等待 10-20 秒）
- 日志显示 `rtk_waypoint_follower` 和 `hil_gateway` 节点启动
- 无 `[ERROR]` 级别的错误

**验证命令**（新开终端）:

```bash
docker exec autoware_sim bash -lc '
  ps -ef | grep -E "hil_gateway|rtk_waypoint" | grep -v grep
'
```

**预期输出**: 两个进程均在运行
2026年12月28日
wayne@wayne-NUC:~/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build-debug$ docker exec autoware_sim bash -lc '
  ps -ef | grep -E "hil_gateway|rtk_waypoint" | grep -v grep
'
aw           116      35  1 07:11 pts/0    00:00:00 /home/aw/ws/autoware/install/rtk_planner/lib/rtk_planner/rtk_waypoint_follower --ros-args -r __node:=rtk_waypoint_follower -p use_sim_time:=False -p wheel_radius:=0.383 -p wheel_width:=0.235 -p wheel_base:=2.79 -p wheel_tread:=1.64 -p front_overhang:=1.0 -p rear_overhang:=1.1 -p left_overhang:=0.128 -p right_overhang:=0.128 -p vehicle_height:=2.5 -p max_steer_angle:=0.7 -p use_sim_time:=False -p use_sim_time:=False --params-file /tmp/launch_params_p8wqtd2v --params-file /tmp/launch_params_3cm3rivz --params-file /tmp/launch_params_2cqe3g3q --params-file /tmp/launch_params_93d3a4py
aw           117      35  1 07:11 pts/0    00:00:00 /home/aw/ws/autoware/install/hil_gateway/lib/hil_gateway/hil_gateway_node --ros-args -r __node:=hil_gateway -p use_sim_time:=False -p wheel_radius:=0.383 -p wheel_width:=0.235 -p wheel_base:=2.79 -p wheel_tread:=1.64 -p front_overhang:=1.0 -p rear_overhang:=1.1 -p left_overhang:=0.128 -p right_overhang:=0.128 -p vehicle_height:=2.5 -p max_steer_angle:=0.7 -p use_sim_time:=False -p use_sim_time:=False --params-file /tmp/launch_params_y10q996_ --params-file /tmp/launch_params_z9akv6vn --params-file /tmp/launch_params_jgi7v71r --params-file /tmp/launch_params_adnqox4e --params-file /tmp/launch_params_ex1j3pm8 --params-file /tmp/launch_params_l89xh9j2 --params-file /tmp/launch_params_47zt9kv1


---

### 3.2 启动 Map Editor

**操作位置**: `[Host]` (新终端)

**步骤 1**: 设置库路径并启动

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build-debug

export LD_LIBRARY_PATH="$PWD/.deps/root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"

./gps_map_editor \
  /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap
```

**预期输出**: Map Editor GUI 窗口打开，显示轨迹地图

**步骤 2**: 在 Map Editor 中启动 HiL 对比

在 Map Editor 底部的命令行输入框中输入:

```
:hil start 5503
```

**预期输出**: 显示 `HiL comparison hub listening on port 5503`
2026年12月28日：HiL hub listening on port 5503

**验证命令**（新开终端）:

```bash
ss -ulpn | grep :5503
```

**预期输出**: 显示 `UNCONN ... 0.0.0.0:5503`
2026年12月28日
UNCONN 0      0                                 0.0.0.0:5503       0.0.0.0:*    users:(("gps_map_editor",pid=704688,fd=10))                                                                                                                                                                       
---

### 3.3 启动 Orin 端 hil_main

**前置条件**: 步骤 2.5 中 Orin 连通性测试通过

**操作位置**: `[Orin SSH]`

**步骤 1**: SSH 登录 Orin

```bash
# 在 NUC 上执行
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2
```
2026年12月28日：
wayne@wayne-NUC:~/下载$ ssh -F /tmp/ssh_clean_config jetson@192.168.100.2
ssh: connect to host 192.168.100.2 port 22: No route to host

方案 A：修复直连（推荐，延迟低、带宽稳定）
需要在 Orin 上通过 WiFi SSH 过去重新配置 eth0：
ssh jetson@172.16.21.112 'sudo ip addr add 192.168.100.2/24 dev eth0; sudo ip link set eth0 up'
方案 B：改用 WiFi 链路（当前可用，但延迟高）
Docker 启动参数改为 hil_target_ip:=172.16.21.112，但 50ms 延迟对控制对比影响较大。
**步骤 2**: 终止旧进程（如果有）

```bash
pkill -f "hil_main" || true
pkill -f "orin8g_in_loop" || true
sleep 1
```

**步骤 3**: 启动 hil_main（后台运行）

```bash
# 使用 nohup 后台运行，日志输出到文件
nohup /home/jetson/hil_main_new \
  192.168.100.1 \
  5500 \
  5500 \
  192.168.100.1 \
  5503 \
  1.0 \
  > /tmp/hil_orin.log 2>&1 &

# 记录进程 ID
echo "hil_main PID: $!"
```

**参数说明**:
- 第 1 个 `192.168.100.1`: NUC IP（Docker 所在主机）
- 第 2 个 `5500`: Orin 接收端口
- 第 3 个 `5500`: Orin 发送端口
- 第 4 个 `192.168.100.1`: 镜像目标 IP（Map Editor 所在主机）
- 第 5 个 `5503`: 镜像目标端口
- 第 6 个 `1.0`: 控制频率（Hz）
2026年12月28日
jetson@nano8g:~$ # 使用 nohup 后台运行，日志输出到文件
jetson@nano8g:~$ nohup /home/jetson/hil_main_new \
>   192.168.100.1 \
>   5500 \
>   5500 \
>   192.168.100.1 \
>   5503 \
>   1.0 \
>   > /tmp/hil_orin.log 2>&1 &
[1] 143634
jetson@nano8g:~$ 
jetson@nano8g:~$ # 记录进程 ID
jetson@nano8g:~$ echo "hil_main PID: $!"
hil_main PID: 143634


**步骤 4**: 验证进程启动

```bash
ps -ef | grep hil_main_new | grep -v grep

echo ""
echo "=== 最新日志 ==="
tail -20 /tmp/hil_orin.log
```

**预期输出**:
- 进程在运行
- 日志显示 `[INIT]` 和 `[WAIT_MAP]` 状态

---

## 四、启动验证（按顺序检查）

### 4.1 验证 Docker → Orin 数据流

**操作位置**: `[Orin SSH]`

```bash
# 查看最新日志
tail -50 /tmp/hil_orin.log | grep -E "\[GLOBAL_TRAJ\]|\[INIT\]|\[STATE\]"
```

**预期输出**:
- `[INIT]`: 初始化消息
- `[GLOBAL_TRAJ]`: 收到全局轨迹（约 12346 个航点）
- `[STATE]`: 状态更新（位置、速度）

**如果未收到 GLOBAL_TRAJ**:
- 检查 Docker 日志: `docker exec autoware_sim bash -lc 'tail -50 /tmp/hil_docker_launch.log'`
- 检查网络连通性: `ping 192.168.100.1`

---

### 4.2 验证 Orin → Map Editor 镜像数据流

**操作位置**: `[Host]`

```bash
# 检查 5503 端口是否有数据接收
echo "=== 5503 端口统计 ==="
ss -ulpn | grep :5503

echo ""
echo "=== 使用 tcpdump 监听（需 sudo）==="
sudo timeout 5 tcpdump -i any -n udp port 5503 -c 10 2>/dev/null || echo "tcpdump 不可用或无数据"
```

**预期输出**: 能看到来自 `192.168.100.2` 的 UDP 数据包

**如果无数据**:
- 检查 Orin 日志是否有发送错误
- 检查 NUC 防火墙: `sudo iptables -L INPUT -n | grep 5503`

---

### 4.3 验证 Map Editor 对比显示

**操作位置**: `[Host]` (Map Editor GUI)

**检查项**:
1. Map Editor 窗口是否显示两条轨迹（Docker 绿色、Orin 红色）
2. 底部状态栏是否显示 RMS 偏差值
3. 偏差值是否在合理范围（初始 < 5.0m，稳定后 < 2.0m）

**如果未显示对比**:
- 在 Map Editor 命令行输入: `:hil status`
- 检查是否显示 "Receiving data from Docker and Orin"

---

### 4.4 验证车辆运动（Docker 端）

**操作位置**: `[Host]` (RViz 窗口)

**检查项**:
1. RViz 中是否显示车辆模型
2. 车辆是否沿轨迹移动
3. 是否能在闸机点（5020/7080）交互

**如果车辆不动**:
- 检查 RViz 中的 `Operation Mode` 按钮状态
- 点击 `AUTO` 按钮切换到自动模式
- 查看 Docker 日志: `docker exec autoware_sim bash -lc 'tail -100 /tmp/hil_docker_launch.log'`

---

## 五、常见问题排查

### Q1: Docker 内进程清理后仍显示残留

**症状**: `ps -ef` 显示 `[defunct]` 僵尸进程

**解决**:
```bash
# 查找僵尸进程的父进程
docker exec autoware_sim bash -lc '
  ps -ef | grep defunct | grep -v grep | awk "{print \$3}" | sort -u | \
  xargs -r kill -9
'

# 如果无效，重启容器
docker restart autoware_sim
```

---

### Q2: Orin ping 不通

**症状**: `ping 192.168.100.2` 100% 丢包

**排查步骤**:
1. 检查网线连接（物理层）
2. 在 Orin 上检查 IP 配置: `ip addr show eth0`
3. 检查 Orin 防火墙: `sudo iptables -L INPUT -n | grep icmp`
4. 尝试从 Orin ping NUC: `ping 192.168.100.1`

**解决方案**:
```bash
# 在 Orin 上重新配置 IP
sudo ip addr add 192.168.100.2/24 dev eth0
sudo ip link set eth0 up
```

---

### Q3: Map Editor 启动失败，提示缺少库

**症状**: `error while loading shared libraries: libpugixml.so.1`

**解决**:
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build-debug
export LD_LIBRARY_PATH="$PWD/.deps/root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
./gps_map_editor <map_file>
```

---

### Q4: 收到 GLOBAL_TRAJ 但车辆不动

**可能原因**:
1. Docker 未发送 `POSE_CMD`（开环模式限制）
2. RViz 中 `Operation Mode` 未切换到 `AUTO`
3. 轨迹规划器未启动

**排查**:
```bash
# 检查 Docker 日志
docker exec autoware_sim bash -lc '
  tail -100 /tmp/hil_docker_launch.log | grep -E "POSE_CMD|operation_mode|planning"
'

# 检查 ROS2 话题
docker exec autoware_sim bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  ros2 topic list | grep -E "planning|localization"
'
```

---

### Q5: RMS 偏差过大（> 5.0m）

**可能原因**:
1. 启动时序错误（Orin 在 Docker 之前启动）
2. 网络延迟或丢包
3. 控制参数不匹配

**排查**:
```bash
# 检查启动顺序
# 正确顺序: Docker → Map Editor → Orin

# 检查 Orin 初始位置
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'grep "\[INIT\]" /tmp/hil_orin.log'

# 检查 Docker 初始位置
docker exec autoware_sim bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  ros2 topic echo /localization/kinematic_state --once
'
```

---

## 六、完整启动脚本（一键执行）

**注意**: 此脚本假设所有前置条件已满足（网络连通、进程清理）

**操作位置**: `[Host]`

```bash
#!/bin/bash
# HiL 一键启动脚本

set -e

echo "=== HiL 系统启动 ==="
echo ""

# Step 1: 启动 Docker
echo "[1/3] 启动 Docker RTK 仿真..."
docker exec -d autoware_sim bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  ros2 launch rtk_demos rtk_nav.launch.xml \
    map_path:=/home/aw/autoware_data/maps/sample-map-planning \
    waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
    launch_rviz:=true \
    enable_hil:=true \
    hil_target_ip:=192.168.100.2 \
    hil_target_port:=5500 \
    hil_mirror_ip:=127.0.0.1 \
    hil_mirror_port:=5503 \
    > /tmp/hil_docker_launch.log 2>&1
'

echo "等待 Docker 启动 (15 秒)..."
sleep 15

# Step 2: 启动 Map Editor
echo "[2/3] 启动 Map Editor..."
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build-debug
export LD_LIBRARY_PATH="$PWD/.deps/root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
./gps_map_editor \
  /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap &

echo "等待 Map Editor 启动 (5 秒)..."
sleep 5

# Step 3: 启动 Orin（需手动输入 :hil start 5503）
echo "[3/3] 启动 Orin..."
echo "请在 Orin 上手动执行:"
echo "  ssh -F /tmp/ssh_clean_config jetson@192.168.100.2"
echo "  nohup /home/jetson/hil_main_new 192.168.100.1 5500 5500 192.168.100.1 5503 1.0 > /tmp/hil_orin.log 2>&1 &"
echo ""
echo "然后在 Map Editor 中输入: :hil start 5503"

echo ""
echo "=== 启动完成 ==="
```

**使用方法**:
```bash
# 保存为 ~/hil_start.sh
chmod +x ~/hil_start.sh
~/hil_start.sh
```

---

## 七、参考文档

- [HIL_STARTUP_AND_DEBUG_GUIDE1228.md](HIL_STARTUP_AND_DEBUG_GUIDE1228.md) - 详细调试手册
- [HDMAP 格式说明](../tools/gps_map_editor/docs/HDMAP_FORMAT.md)
- [配对可视化快速开始](../tools/gps_map_editor/docs/PAIRED_COMPARISON_QUICKSTART.md)
- [RTK Stage4 调试手册](rtk_stage4_manual.md)

---

**文档维护**: 每次修改启动流程后更新本文档  
**问题反馈**: 记录到 `docs/DEVELOPMENT_NOTES.md`
