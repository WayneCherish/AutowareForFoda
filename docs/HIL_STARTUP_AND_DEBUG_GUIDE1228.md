# HiL 启动时序与调试手册

**版本**: v1.0  
**日期**: 2026-12-25  
**目标**: 解决 Docker-Orin 轨迹对比中的启动时序依赖和闭环反馈问题

---

## 0. 2026-12-28 当前状态校正

本节记录 2026-12-28 本地检查到的实际状态，后续排查前先以本节为准。

### 0.1 已确认正常的部分

| 项目 | 当前状态 | 说明 |
|---|---|---|
| NUC 直连网口 | 正常 | `enp88s0` 已配置 `192.168.100.1/24` |
| NUC WiFi | 正常 | `wlo1` 为 `172.16.21.250/23` |
| Map Editor `5503` | 正常 | 本机可见 `0.0.0.0:5503` UDP 监听 |
| RViz | 正常显示 | RTK 自定义 RViz 界面可打开 |
| Docker 容器 | 运行中 | `autoware_sim` / `aw_dev` / `mlp_dev` 均在运行 |

### 0.2 当前不正常或需要重新验证的部分

| 项目 | 当前状态 | 影响 |
|---|---|---|
| NUC -> Orin ping | 异常 | `192.168.100.2` 不可达，说明直连链路或 Orin `eth0` 配置未恢复 |
| Orin HiL 输入 | 可疑 | 指南记录 Orin 收到 `type=12` / `LOCAL_PLAN`，但 ping 又不通，说明可能混入 WiFi/旧链路或历史进程数据 |
| Docker 进程 | 有冲突 | 容器内同时存在旧的 `172.16.21.x` HiL 进程和新的 `192.168.100.2` 启动进程 |
| 车辆运动 | 未验证 | 当前不能把“不动”归因于速度规划，需要先恢复干净网络链路和单一启动链 |

### 0.3 当前架构边界

当前 `orin8g_in_loop` 不是内部车辆模型自行积分的旧方案。它的主要输入是：

- `GLOBAL_TRAJ`: 全局轨迹
- `MAP_META`: 地图标识
- `GATE_POINTS`: 闸机点
- `POSE_CMD`: Docker 注入的参考位姿
- `SPEED_CMD`: 速度限制

它的主要输出是：

- `CONTROL_CMD`: 控制指令
- `VEHICLE_STATE`: 基于 `POSE_CMD` 投影得到的状态镜像
- `DIAG_SNAPSHOT`: Map Editor 对比用诊断快照

因此在当前 HiL 模式下，如果 Docker 没有向 Orin 注入有效 `POSE_CMD`，Orin 不应期待车辆自己从轨迹起点运动起来。`hil_main` / `orin8g_in_loop` 的价值主要是比较 Orin 端核心算法在相同参考位姿下的决策输出，而不是替代完整车辆仿真。

### 0.4 已知进程冲突

当前 Docker 内至少存在两类 HiL/RTK 进程：

1. 旧的无 RViz 启动，使用 WiFi 地址：

```text
hil_target_ip:=172.16.21.112
hil_mirror_ip:=172.16.21.250
hil_mirror_port:=5503
```

2. 新的带 RViz 启动，使用直连地址：

```text
hil_target_ip:=192.168.100.2
hil_mirror_ip:=127.0.0.1
hil_mirror_port:=5503
```

这会导致日志中看起来“有数据”，但来源不一定属于当前验证链路。后续每次验证前，建议先清理旧进程，只保留一套目标链路。

---

## 一、启动时序依赖分析

### 1.1 正确的启动顺序

```
Step 1: Docker autoware_sim (hil_gateway)
  - 加载地图，发送 GLOBAL_TRAJ + MAP_META
  - 等待：Orin 连接后才能开始控制循环
         |
Step 2: Map Editor (监听 5503)
  - 绑定 UDP 5503，准备接收对比数据
  - 等待：Docker/Orin 的镜像包到达
         |
Step 3: Orin hil_main_new
  - 接收 GLOBAL_TRAJ，初始化车辆位置到轨迹起点
  - 开始执行，镜像 VEHICLE_STATE 到 NUC:5503
         |
Step 4: Map Editor GUI (:hil start 5503)
  - 开始接收和配对，显示对比结果
```

### 1.2 依赖关系说明

| 组件 | 依赖 | 被依赖 | 超时行为 |
|------|------|--------|----------|
| **hil_gateway** | 地图文件加载完成 | Orin 连接请求 | 无 Orin 时持续广播 GLOBAL_TRAJ |
| **Map Editor** | 无强依赖 | Docker/Orin 镜像数据 | 5503 未绑定时丢弃包 |
| **hil_main** | GLOBAL_TRAJ 接收 | 无 | 10秒超时后从原点开始 |

### 1.3 常见时序错误

**错误 1**: Orin 先于 Docker 启动  
- **现象**: Orin 日志显示 `[GLOBAL_TRAJ] timeout`，车辆从原点 (0,0) 开始  
- **原因**: Orin 未收到地图，无法初始化到轨迹起点  
- **解决**: 确保 Docker 先启动并发送 GLOBAL_TRAJ

**错误 2**: Map Editor 未监听 5503  
- **现象**: Docker/Orin 正常发送，但 NUC 无数据显示  
- **原因**: UDP 包到达 NUC 但无人接收  
- **解决**: 在 Orin 启动前执行 `:hil start 5503`

---

## 二、完整启动流程（命令行级别）

### 前置条件检查

**在 NUC 终端执行**：

```bash
# 1. 检查网络接口
ip addr show | grep -E '192\.168\.100|172\.16\.21'
# 预期输出：
#   inet 192.168.100.1/24  (与 Orin 直连)
#   inet 172.16.21.250/23  (WiFi)
2026年12月28日
    inet 192.168.100.1/24 brd 192.168.100.255 scope global noprefixroute enp88s0
    inet 172.16.21.250/23 brd 172.16.21.255 scope global dynamic noprefixroute wlo1

# 2. 检查 5503 端口是否被占用
ss -ulpn | grep ':5503'
# 预期：无输出（端口空闲）

# 3. 检查 Docker 镜像
docker images | grep autoware-sim
# 预期：autoware-sim:custom 存在
2026年12月28日
WARNING: This output is designed for human readability. For machine-readable output, please use --format.
autoware-sim:custom                                             621ce0599b21       11.5GB         2.59GB   U 

# 4. 检查 Orin 连通性
ping -c 3 192.168.100.2
# 预期：0% packet loss
```
2026年12月28日
$ ping -c 3 192.168.100.2
PING 192.168.100.2 (192.168.100.2) 56(84) bytes of data.
From 192.168.100.1 icmp_seq=1 Destination Host Unreachable
From 192.168.100.1 icmp_seq=2 Destination Host Unreachable
From 192.168.100.1 icmp_seq=3 Destination Host Unreachable

--- 192.168.100.2 ping statistics ---
3 packets transmitted, 0 received, +3 errors, 100% packet loss, time 2086ms
pipe 3


---

### Step 1: 启动 Docker autoware_sim

**在 NUC 终端执行**：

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
```

**在容器内执行**（复制粘贴）：

```bash
# 2.1 配置环境
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 2.2 启动 RTK 导航 + HiL Gateway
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

**验证 Step 1**：

```bash
# 在 NUC 新终端执行
# 检查 hil_gateway 进程
docker exec autoware_sim bash -lc 'ps -ef | grep hil_gateway | grep -v grep'
# 预期：看到 hil_gateway_node 进程
2026年12月28日
aw          4218       1  0 Dec25 ?        00:00:01 [hil_gateway_nod] <defunct>
aw          4276       1  0 Dec25 ?        00:00:07 [hil_gateway_nod] <defunct>
aw          4770       1  0 Dec25 ?        00:00:01 [hil_gateway_nod] <defunct>
aw          4830       1  0 Dec25 ?        00:00:00 bash -lc source /opt/ros/jazzy/setup.bash && source /home/aw/ws/autoware/install/setup.bash && nohup ros2 run hil_gateway hil_gateway_node --ros-args -p use_sim_time:=false -p target_ip:=172.16.21.112 -p target_port:=5500 -p mirror_ip:=172.16.21.250 -p mirror_port:=5502 -p pose_target_ip:=172.16.21.112 -p pose_target_port:=5500 > /tmp/hil_gw5.log 2>&1 &
aw          4846    4830  0 Dec25 ?        00:00:00 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 run hil_gateway hil_gateway_node --ros-args -p use_sim_time:=false -p target_ip:=172.16.21.112 -p target_port:=5500 -p mirror_ip:=172.16.21.250 -p mirror_port:=5502 -p pose_target_ip:=172.16.21.112 -p pose_target_port:=5500
aw          4849    4846  1 Dec25 ?        01:04:02 /home/aw/ws/autoware/install/hil_gateway/lib/hil_gateway/hil_gateway_node --ros-args -p use_sim_time:=false -p target_ip:=172.16.21.112 -p target_port:=5500 -p mirror_ip:=172.16.21.250 -p mirror_port:=5502 -p pose_target_ip:=172.16.21.112 -p pose_target_port:=5500
aw          5037    4936  3 05:54 pts/0    00:00:00 /home/aw/ws/autoware/install/hil_gateway/lib/hil_gateway/hil_gateway_node --ros-args -r __node:=hil_gateway -p use_sim_time:=False -p wheel_radius:=0.383 -p wheel_width:=0.235 -p wheel_base:=2.79 -p wheel_tread:=1.64 -p front_overhang:=1.0 -p rear_overhang:=1.1 -p left_overhang:=0.128 -p right_overhang:=0.128 -p vehicle_height:=2.5 -p max_steer_angle:=0.7 -p use_sim_time:=False -p use_sim_time:=False --params-file /tmp/launch_params_yxhoupmf --params-file /tmp/launch_params_uc65_lzd --params-file /tmp/launch_params_tgib_c_i --params-file /tmp/launch_params__1v861ah --params-file /tmp/launch_params_370a6wez --params-file /tmp/launch_params_hwvejvk2 --params-file /tmp/launch_params_db5sz6n5


# 检查 RVIZ 窗口
# 预期：RVIZ GUI 出现，显示绿色轨迹

# 检查 GLOBAL_TRAJ 发送（查看日志）
docker exec autoware_sim bash -lc 'timeout 5 ros2 topic echo /rtk_nav/status --once 2>/dev/null | head -10'
# 预期：看到轨迹信息
```

**等待条件**：RVIZ 窗口出现，且终端显示 hil_gateway 相关日志。

---

### Step 2: 启动 Map Editor

**在 NUC 新终端执行**：

```bash
# 2.1 进入地图编辑器目录
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build-debug

# 2.2 启动编辑器并加载地图
./gps_map_editor /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap
```

**在 Map Editor GUI 中操作**：

```
# 等待地图加载完成（看到轨迹显示）

# 输入以下命令启动 HiL 监听
:hil start 5503

# 预期输出：
# UDP listener started on port 5503
```

**验证 Step 2**：

```bash
# 在 NUC 新终端执行
# 检查 5503 端口监听
ss -ulpn | grep ':5503'
# 预期：看到 gps_map_editor 进程监听 5503
```

**等待条件**：Map Editor 显示 `UDP listener started on port 5503`，且 GUI 显示地图轨迹。

---

### Step 3: 启动 Orin hil_main

**在 Orin 终端执行**：

```bash
# 3.1 停止之前的进程（如果有）
pkill -f hil_main_new
sleep 2

# 3.2 启动 hil_main（后台运行，输出到日志）
/home/jetson/hil_main_new 192.168.100.1 5500 5500 192.168.100.1 5503 1.0 \
  > /tmp/hil_orin.log 2>&1 &

# 3.3 等待启动
sleep 3

# 3.4 查看日志确认启动成功
tail -50 /tmp/hil_orin.log
```

**预期日志输出**：

```
[GLOBAL_TRAJ] Received 1234 waypoints, total_length=2468.92 m
[CURVE_CAP] min cap=0.332361 m/s @ s=2466.31
[MAP_META] scene_id=... checksum=...
[INIT] Vehicle snapped to trajectory start: x=-323.93 y=80.57 theta=...
[STATE] x=-323.93 y=80.57 theta=... v=0.0 steer=0.0
```
2026年12月28日
wayne@wayne-NUC:~/下载$ ssh jetson@172.16.21.112
** WARNING: connection is not using a post-quantum key exchange algorithm.
** This session may be vulnerable to "store now, decrypt later" attacks.
** The server may need to be upgraded. See https://openssh.com/pq.html
Welcome to Ubuntu 20.04.6 LTS (GNU/Linux 5.10.104-tegra aarch64)

 * Documentation:  https://help.ubuntu.com
 * Management:     https://landscape.canonical.com
 * Support:        https://ubuntu.com/pro

This system has been minimized by removing packages and content that are
not required on a system that users do not log into.

To restore this content, you can run the 'unminimize' command.

Expanded Security Maintenance for Applications is not enabled.

162 updates can be applied immediately.
120 of these updates are standard security updates.
To see these additional updates run: apt list --upgradable

83 additional security updates can be applied with ESM Apps.
Learn more about enabling ESM Apps service at https://ubuntu.com/esm


The list of available updates is more than a week old.
To check for new updates run: sudo apt update
Last login: Fri Dec 25 06:07:19 2026 from 172.16.21.250
jetson@nano8g:~$ pkill -f hil_main_new
jetson@nano8g:~$ sleep 2
jetson@nano8g:~$ /home/jetson/hil_main_new 192.168.100.1 5500 5500 192.168.100.1 5503 1.0 \
>   > /tmp/hil_orin.log 2>&1 &
[1] 5387
jetson@nano8g:~$ tail -50 /tmp/hil_orin.log
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
jetson@nano8g:~$ tail -50 /tmp/hil_orin.log
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[LOCAL_PLAN] Received (ignored in open-loop mode)
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44
[RECV] Unknown/ignored message type=12 payload_len=44


**验证 Step 3**：

```bash
# 在 Orin 终端执行
# 检查进程
ps -ef | grep hil_main | grep -v grep
# 预期：看到 hil_main_new 进程

# 检查日志关键行
grep -E "\[GLOBAL_TRAJ\]|\[INIT\]|\[STATE\]" /tmp/hil_orin.log | tail -5
# 预期：看到 GLOBAL_TRAJ 接收和 INIT 初始化
2026年12月28日
jetson@nano8g:~$ ps -ef | grep hil_main | grep -v grep
jetson      5387    2935  0 23:29 pts/0    00:00:00 /home/jetson/hil_main_new 192.168.100.1 5500 5500 192.168.100.1 5503 1.0
jetson@nano8g:~$ grep -E "\[GLOBAL_TRAJ\]|\[INIT\]|\[STATE\]" /tmp/hil_orin.log | tail -5


# 检查网络连接
ss -an | grep 192.168.100.1
# 预期：看到到 NUC 的 UDP 连接
```

**等待条件**：日志显示 `[INIT] Vehicle snapped to trajectory start`，且 `[STATE]` 行持续输出。

---

### Step 4: 观察对比结果

**在 Map Editor GUI 中操作**：

```
# 输入状态查询
:hil status

# 预期输出示例：
# HiL: 1234 packets, last seq 567 | states 500 ENU x[...] y[...] | lat RMS 0.234 max 0.567 | hdg RMS 0.012 rad | thr 0.100 m PASS

# 调整阈值（如果需要）
:hil threshold 0.5
```

**观察 GUI**：
- **蓝色轨迹**: Docker (source_id=1)
- **红色轨迹**: Orin (source_id=2)
- **绿色/黄色/红色线段**: 配对偏差（按距离着色）

---

## 三、A 方案：闭环反馈修复计划

### 3.1 问题诊断

**当前架构**：
- **Docker 侧**: `rtk_waypoint_follower` 是**闭环**控制
  - 接收车辆状态，计算局部轨迹，发送控制命令
  - 实时反馈，误差不会累积

- **Orin 侧**: `hil_main` 是**开环**模拟
  - 接收 GLOBAL_TRAJ + SPEED_CMD，内部模拟车辆运动学
  - **忽略 LOCAL_PLAN**，初始误差累积，轨迹发散

**日志证据**：
```
[LOCAL_PLAN] Received (ignored in open-loop mode)  # 重复出现
[STATE] x=-591.383 y=121.192 theta=-2.58063 v=2.7041  # 位置偏差大
```

### 3.2 修复方案

**方案 A1**: 启用 Orin 的闭环模式（推荐）

修改 `hil_main.cpp`，让它使用 Docker 发来的 `LOCAL_PLAN` 做反馈：

```cpp
// 当前代码（hil_main.cpp 约 300 行）
} else if (msg_type == MsgType::LOCAL_PLAN) {
    std::cout << "[LOCAL_PLAN] Received (ignored in open-loop mode)" << std::endl;
    // 忽略
}

// 修改为
} else if (msg_type == MsgType::LOCAL_PLAN) {
    // 解析 LOCAL_PLAN
    HilLocalPlan plan{};
    std::memcpy(&plan, effective_payload, sizeof(HilLocalPlan));
    
    // 使用 Docker 的局部轨迹作为反馈
    // 调整 current_state 以跟踪目标轨迹
    applyLocalPlanFeedback(plan);
    
    std::cout << "[LOCAL_PLAN] Applied feedback: " << plan.point_count 
              << " points, lookahead=" << plan.lookahead_distance << "m" << std::endl;
}
```

**方案 A2**: 接受开环差异，参数补偿

如果闭环修改复杂度高，可以：
1. 记录两端的系统性偏差（如固定的横向偏移）
2. 在 Orin 端添加补偿项
3. 调整控制参数（预瞄距离、速度增益）

### 3.3 开发任务分解

| 任务 | 优先级 | 预计时间 | 验证方式 |
|------|--------|----------|----------|
| 1. 分析 LOCAL_PLAN 消息结构 | P0 | 1h | 查看 protocol.hpp |
| 2. 实现 applyLocalPlanFeedback() | P0 | 3h | 单元测试 |
| 3. 修改 hil_main.cpp 调用反馈 | P0 | 2h | 日志输出 |
| 4. 重新编译 Orin 端 | P0 | 0.5h | make hil_main |
| 5. 真实环境验证 | P0 | 2h | 对比 RMS |
| 6. 参数调优（如需要） | P1 | 2h | 逐步调整 |

---

## 四、调试检查清单

### 启动前检查

- [ ] NUC 网络接口正常（192.168.100.1）
- [ ] Orin 可 ping 通（192.168.100.2）
- [ ] 5503 端口空闲
- [ ] Docker 镜像存在
- [ ] 地图文件存在（.hdmap）

### Docker 启动后检查

- [ ] RVIZ 窗口出现
- [ ] hil_gateway 进程运行
- [ ] 终端显示 GLOBAL_TRAJ 发送日志
- [ ] `/rtk_nav/status` topic 有数据

### Map Editor 启动后检查

- [ ] GUI 显示地图轨迹
- [ ] `:hil start 5503` 无报错
- [ ] 状态栏显示 `UDP listener started`

### Orin 启动后检查

- [ ] 日志显示 `[GLOBAL_TRAJ] Received`
- [ ] 日志显示 `[INIT] Vehicle snapped`
- [ ] `[STATE]` 行持续输出
- [ ] 进程无崩溃

### 数据流验证

- [ ] Map Editor 状态栏 `states` 数字增长
- [ ] GUI 显示两条轨迹（蓝 + 红）
- [ ] `:hil status` 显示 RMS 值
- [ ] RMS < 1.0m（基本同步）

---

## 五、常见问题排查

### Q1: Orin 日志显示 `[GLOBAL_TRAJ] timeout`

**原因**: Docker 未发送或 Orin 未收到 GLOBAL_TRAJ  
**排查**:
```bash
# 检查 Docker 是否发送
docker exec autoware_sim bash -lc 'timeout 3 ros2 topic echo /rtk_nav/status --once'

# 检查 Orin 是否接收
ssh jetson@192.168.100.2 'grep "GLOBAL_TRAJ" /tmp/hil_orin.log'

# 检查网络
ssh jetson@192.168.100.2 'ping -c 3 192.168.100.1'
```

### Q2: Map Editor 状态栏 `states 0`

**原因**: 5503 未监听或数据未到达  
**排查**:
```bash
# 检查端口监听
ss -ulpn | grep ':5503'

# 检查是否有包到达（临时抓包）
sudo tcpdump -i any udp port 5503 -c 10

# 检查 Docker 镜像配置
docker exec autoware_sim bash -lc 'ps -ef | grep hil_gateway | grep mirror'
```

### Q3: RMS > 5.0m（轨迹发散）

**原因**: 开环模式误差累积或参数不匹配  
**排查**:
```bash
# 查看两端初始位置
# Orin 日志
grep "\[INIT\]" /tmp/hil_orin.log

# Docker 日志
docker exec autoware_sim bash -lc 'grep "initial" /tmp/rtk_nav.log'

# 对比同一时刻状态
# Orin
tail -100 /tmp/hil_orin.log | grep "\[STATE\]" | tail -1

# Docker
docker exec autoware_sim bash -lc 'ros2 topic echo /localization/kinematic_state --once'
```

### Q4: Orin 进程崩溃

**原因**: 内存错误、协议解析失败  
**排查**:
```bash
# 查看完整日志
cat /tmp/hil_orin.log | tail -200

# 检查 core dump
ls -lh /tmp/core.* 2>/dev/null

# 使用调试版本
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_orin/build_dbg
./hil_main 192.168.100.1 5500 5500 192.168.100.1 5503 1.0
```

---

## 六、下一步开发计划

### 阶段 1: 启动时序验证（C 方案）

**目标**: 确保正确的启动顺序后，轨迹偏差 < 2.0m

**任务**:
1. 按本手册顺序启动系统
2. 记录每步的日志输出
3. 验证 `:hil status` 的 RMS 值
4. 如果 RMS < 2.0m，进入阶段 2
5. 如果 RMS > 2.0m，执行调试检查清单

**交付物**:
- 启动日志截图
- `:hil status` 输出
- 偏差分析报告

### 阶段 2: 闭环反馈实现（A 方案）

**目标**: RMS < 0.5m，实现真正的算法一致性对比

**任务**:
1. 分析 `LOCAL_PLAN` 消息结构
2. 实现 `applyLocalPlanFeedback()` 函数
3. 修改 `hil_main.cpp` 集成反馈
4. 重新编译并部署到 Orin
5. 验证 RMS 改善

**交付物**:
- 代码修改 diff
- 单元测试报告
- 真实环境对比数据

### 阶段 3: 参数调优与文档

**目标**: 稳定的对比环境，完善的文档

**任务**:
1. 调整控制参数（预瞄距离、速度增益）
2. 记录最优参数组合
3. 编写自动化测试脚本
4. 更新用户手册

**交付物**:
- 参数配置文件
- 自动化测试脚本
- 更新后的文档

---

## 七、参考文档

- [HDMAP 格式说明](../tools/gps_map_editor/docs/HDMAP_FORMAT.md)
- [三方地图同步手册](../tools/gps_map_editor/docs/HDMAP_THREE_WAY_SYNC_MANUAL.md)
- [配对可视化快速开始](../tools/gps_map_editor/docs/PAIRED_COMPARISON_QUICKSTART.md)
- [RTK Stage4 调试手册](rtk_stage4_manual.md)

---

**文档维护**: 每次修改启动流程或发现新问题后更新本文档  
**反馈渠道**: 记录到 `docs/DEVELOPMENT_NOTES.md`
