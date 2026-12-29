# HiL 分步命令行调试手册

**版本**: v1.0
**日期**: 2026-12-29
**目的**: 逐步验证各模块的实现细节，用于定位具体问题

---

## 适用场景

- 大脚本启动失败，需要定位具体环节
- 某个模块功能异常，需要单独调试
- 首次部署，需要验证每个组件都能独立工作
- 性能调优，需要观察单个环节的延迟和丢包

---

## 阶段 0：环境基线验证

### 0.1 网络连通性

**目的**: 确认 NUC 和 Orin 之间的以太网直连正常

**操作位置**: `[Host]` (NUC)

```bash
# 1. 检查 NUC 直连网口配置
ip addr show | grep -A 3 "192.168.100"
# 预期: 显示 enp88s0 或 eth0 接口，IP 为 192.168.100.1/24

# 2. Ping Orin
ping -c 10 192.168.100.2
# 预期: 0% packet loss, RTT < 1ms (有线直连)

# 3. 检查路由表
ip route | grep 192.168.100
# 预期: 192.168.100.0/24 dev enp88s0 proto kernel scope link src 192.168.100.1
```

**如果 NUC 无 IP**:
```bash
# 临时配置（重启后失效）
sudo ip addr add 192.168.100.1/24 dev enp88s0
sudo ip link set enp88s0 up

# 验证
ip addr show enp88s0 | grep "inet "
```

**操作位置**: `[Orin SSH]`

```bash
# SSH 登录 Orin
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2

# 检查 eth0 配置
ip addr show eth0 | grep "inet "
# 预期: inet 192.168.100.2/24

# 如果没有 IP，重新配置
sudo ip addr add 192.168.100.2/24 dev eth0
sudo ip link set eth0 up

# 检查路由
ip route | grep 192.168.100
# 预期: 192.168.100.0/24 dev eth0 proto kernel scope link src 192.168.100.2
```

**验证标准**:
- NUC 和 Orin 互相 ping 通
- RTT < 1ms
- 无丢包

---

### 0.2 Docker 容器状态

**目的**: 确认 `autoware_sim` 容器可用

**操作位置**: `[Host]`

```bash
# 1. 检查容器是否存在
docker ps -a | grep autoware_sim
# 预期: 显示容器，状态为 Created 或 Exited

# 2. 如果容器不存在，创建容器
docker create \
  --name autoware_sim \
  --network host \
  --env DISPLAY=$DISPLAY \
  --env XDG_RUNTIME_DIR=/tmp/xdg \
  --env CYCLONEDDS_URI=file:///cyclonedds.xml \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
  --volume /home/wayne/.cache/awtest/ws:/home/aw/ws \
  --volume /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  --volume /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  --device /dev/dri:/dev/dri \
  --entrypoint bash \
  autoware-sim:custom \
  -lc 'sleep infinity'

# 3. 启动容器
docker start autoware_sim

# 4. 验证容器运行
docker exec autoware_sim bash -lc 'echo "Container OK"; uname -m'
# 预期: 输出 "Container OK" 和 "x86_64"
```

**验证标准**:
- 容器状态为 `Up`
- 可以执行 `docker exec` 命令
- 容器内能看到 ROS 2 Jazzy

---

### 0.3 ROS 2 环境

**目的**: 确认容器内 ROS 2 环境可用

**操作位置**: `[Container]` (进入容器)

```bash
# 进入容器
docker exec -it autoware_sim bash

# 在容器内执行
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 检查 ROS 2 版本
ros2 --help | head -3
# 预期: 显示 ROS 2 Jazzy 帮助信息

# 检查 DDS 配置
echo $CYCLONEDDS_URI
# 预期: file:///cyclonedds.xml

# 检查网络接口
ros2 doctor --report 2>&1 | grep -A 5 "Discovery"
# 预期: 显示 wlan0 接口的多播发现信息
```

**验证标准**:
- `ros2` 命令可用
- `CYCLONEDDS_URI` 环境变量正确
- ROS 2 话题列表不为空

---

### 0.4 地图文件验证

**目的**: 确认 `.hdmap` 地图文件格式正确

**操作位置**: `[Host]`

```bash
MAP_FILE="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap"

# 1. 检查文件存在
ls -lh "$MAP_FILE"
# 预期: 文件大小约 144KB

# 2. 检查文件格式
head -10 "$MAP_FILE"
# 预期: 首行包含 "format: hil_map_v1"

# 3. 检查容器内路径
docker exec autoware_sim ls -lh /home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap
# 预期: 文件存在
```

**验证标准**:
- 文件存在且大小合理
- 格式正确
- 容器内路径映射正确

---

## 阶段 1：Docker 侧启动与验证

### 1.1 启动 RTK 导航栈

**目的**: 单独启动 Docker 内的 RTK 导航，不启动 HiL

**操作位置**: `[Container]` (在容器内)

```bash
# 进入容器
docker exec -it autoware_sim bash

# 在容器内启动
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

export CYCLONEDDS_URI=file:///cyclonedds.xml

ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  launch_rviz:=true \
  enable_hil:=false \
  > /tmp/rtk_nav.log 2>&1 &

# 等待启动
sleep 15

# 检查日志
tail -50 /tmp/rtk_nav.log
# 预期: 显示 "RViz started" 和 "RTK navigation stack ready"
```

**验证标准**:
- RViz2 窗口显示
- 地图加载成功
- 无 ERROR 日志

---

### 1.2 检查 ROS 2 话题

**目的**: 确认 RTK 导航栈发布的话题正常

**操作位置**: `[Container]`

```bash
# 在容器内执行
source /opt/ros/jazzy/setup.bash

# 1. 列出所有话题
ros2 topic list
# 预期: 包含 /rtk_nav/full_route, /current_pose, /planning/trajectory

# 2. 检查全局轨迹话题
ros2 topic info /rtk_nav/full_route
# 预期: 显示 Publisher 数量 >= 1

# 3. 检查轨迹内容（前 3 个点）
ros2 topic echo /rtk_nav/full_route --once
# 预期: 显示 nav_msgs/Path 消息，包含多个 pose

# 4. 检查当前位姿
ros2 topic echo /current_pose --once
# 预期: 显示 geometry_msgs/PoseStamped 消息
```

**验证标准**:
- 话题列表包含关键话题
- 话题有数据发布
- 消息格式正确

---

### 1.3 启动 hil_gateway 节点

**目的**: 单独启动 HiL 网关，测试 UDP 通信

**操作位置**: `[Container]`

```bash
# 在容器内执行（如果 RTK 导航栈仍在运行）
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 启动 hil_gateway（不启动 RViz）
ros2 launch hil_gateway hil_gateway.launch.py \
  target_ip:=192.168.100.2 \
  target_port:=5600 \
  mirror_ip:=127.0.0.1 \
  mirror_port:=5603 \
  map_request_port:=5601 \
  > /tmp/hil_gateway.log 2>&1 &

sleep 5

# 检查日志
tail -30 /tmp/hil_gateway.log
# 预期: 显示 "MAP_REQUEST server listening on port 5601"
```

**验证标准**:
- `hil_gateway` 节点启动
- UDP 5601 端口绑定成功
- 无 ERROR 日志

**检查端口绑定**:

```bash
# 操作位置: [Host]
ss -ulpn | grep :5601
# 预期: 显示 Docker 容器内的进程绑定了 5601 端口
```

---

### 1.4 手动测试 UDP 通信

**目的**: 验证 Docker -> Orin 的 UDP 通信

**操作位置**: `[Host]` (监听 Docker 的镜像输出)

```bash
# 在 NUC 上监听 5603 端口
python3 <<'PYEOF'
import socket
import struct

HEADER_FMT = '<IHHIqHH'
HEADER_SIZE = struct.calcsize(HEADER_FMT)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(('0.0.0.0', 5603))
sock.settimeout(5.0)

print("Listening on 0.0.0.0:5603...")
print("Waiting for data (5s timeout)...")

try:
    while True:
        data, addr = sock.recvfrom(65536)
        if len(data) < HEADER_SIZE:
            continue
        magic, ver, msg_type, seq, ts_us, src_id, plen = struct.unpack(HEADER_FMT, data[:HEADER_SIZE])
        if magic != 0x48494C31:
            continue
        print(f"Got packet: magic=0x{magic:08X} type={msg_type} seq={seq} src={src_id} len={len(data)}")
except socket.timeout:
    print("Timeout: no data received")
except KeyboardInterrupt:
    print("Stopped by user")
PYEOF
```

**预期输出**:
- 如果 Docker 在发送 `VEHICLE_STATE` 镜像，应该收到数据包
- 如果 5 秒内无数据，说明 Docker 未配置 mirror 或 mirror 配置错误

---

## 阶段 2：Map Editor 启动与验证

### 2.1 单独启动 Map Editor

**目的**: 测试 Map Editor 能否加载地图并监听端口

**操作位置**: `[Host]`

```bash
# 设置环境变量
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1
export LD_LIBRARY_PATH="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/.deps/root/usr/lib/x86_64-linux-gnu"

# 启动 Map Editor
/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor \
  /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  --hil-port 5603 \
  --hil-map-port 5601 \
  > /tmp/gps_map_editor_debug.log 2>&1 &

MAP_EDITOR_PID=$!
echo "Map Editor PID: $MAP_EDITOR_PID"

# 等待启动
sleep 3

# 检查进程
ps -p $MAP_EDITOR_PID
# 预期: 进程存在

# 检查日志
tail -20 /tmp/gps_map_editor_debug.log
# 预期: 显示 "HIL_STARTED" 或类似信息
```

**验证标准**:
- Map Editor 窗口显示
- 地图加载成功（显示轨迹曲线）
- 进程持续运行

---

### 2.2 检查 Map Editor 端口绑定

**目的**: 确认 Map Editor 监听了 5603 端口

**操作位置**: `[Host]`

```bash
# 检查 5603 端口
ss -ulpn | grep :5603
# 预期: 显示 Map Editor 进程绑定了 5603 端口

# 检查 5601 端口（如果 Map Editor 也监听）
ss -ulpn | grep :5601
# 预期: 可能被 Docker 占用，Map Editor 可能不监听此端口
```

---

### 2.3 测试 Map Editor 数据接收

**目的**: 手动发送测试数据到 Map Editor

**操作位置**: `[Host]` (另一个终端)

```bash
# 发送测试 VEHICLE_STATE 到 Map Editor
python3 <<'PYEOF'
import socket
import struct
import time

HEADER_FMT = '<IHHIqHH'
STATE_FMT = '<dddddddddII'

# 构造测试数据
magic = 0x48494C31
version = 1
msg_type = 5  # VEHICLE_STATE
seq = 1
ts_us = int(time.time() * 1e6)
source_id = 1  # Docker
payload = struct.pack(STATE_FMT,
    0.0, 0.0, 0.0,  # x, y, theta
    1.0, 0.0, 0.0, 0.0,  # v, delta, gear, beta
    ts_us,  # ts_us
    0.0, 0, 0  # s, waypoint_index, flags
)
plen = len(payload)

header = struct.pack(HEADER_FMT, magic, version, msg_type, seq, ts_us, source_id, plen)
packet = header + payload

# 发送到 127.0.0.1:5603
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
for i in range(10):
    sock.sendto(packet, ('127.0.0.1', 5603))
    print(f"Sent packet {i+1}/10")
    time.sleep(0.1)
sock.close()
print("Done")
PYEOF
```

**预期现象**:
- Map Editor 状态栏显示 "Docker: 10 Hz" 或类似
- Map Editor 界面显示蓝色车辆标记

---

## 阶段 3：Orin 侧启动与验证

### 3.1 检查 Orin 二进制文件

**目的**: 确认 Orin 上的可执行文件存在且可运行

**操作位置**: `[Orin SSH]`

```bash
# SSH 登录 Orin
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2

# 检查二进制文件
ls -lh /home/jetson/hil_main_new
# 预期: 文件存在，大小约 100-200KB

# 检查执行权限
file /home/jetson/hil_main_new
# 预期: ELF 64-bit LSB executable, ARM aarch64

# 测试运行（显示帮助）
/home/jetson/hil_main_new --help
# 预期: 显示用法说明
```

---

### 3.2 单独启动 Orin

**目的**: 测试 Orin 能否接收 Docker 的轨迹并运行控制循环

**操作位置**: `[Orin SSH]`

```bash
# 在 Orin 上执行
pkill -f hil_main || true
sleep 1

# 启动 hil_main（injected 模式）
nohup /home/jetson/hil_main_new \
  --peer-ip=192.168.100.1 \
  --peer-port=5600 \
  --local-port=5600 \
  --mirror-ip=192.168.100.1 \
  --mirror-port=5603 \
  --freq=50 \
  --a-lat-max=1.0 \
  --mode=injected \
  --config=/home/jetson/vehicle_params.conf \
  > /tmp/hil_orin_debug.log 2>&1 &

ORIN_PID=$!
echo "Orin PID: $ORIN_PID"

# 等待启动
sleep 3

# 检查日志
tail -50 /tmp/hil_orin_debug.log
# 预期: 显示 "[MIRROR] mirroring to 192.168.100.1:5603"
#       显示 "[MAP_REQUEST] Sent to 192.168.100.1:5601"
#       显示 "Starting main loop..."
```

**验证标准**:
- 进程持续运行
- 日志显示 MIRROR 和 MAP_REQUEST 初始化
- 无 ERROR 日志

---

### 3.3 检查 Orin 日志

**目的**: 确认 Orin 收到 Docker 的轨迹和位姿

**操作位置**: `[Orin SSH]`

```bash
# 实时查看日志
tail -f /tmp/hil_orin_debug.log
```

**预期日志序列**:

1. **启动阶段**:
   ```
   === hil_orin: bare-metal HiL program ===
   Peer: 192.168.100.1:5600
   Local port: 5600
   Control freq: 50 Hz
   [MIRROR] mirroring to 192.168.100.1:5603
   [MAP_REQUEST] Sent to 192.168.100.1:5601 request_id=1
   Starting main loop...
   ```

2. **接收 GLOBAL_TRAJ** (如果 Docker 已启动):
   ```
   [GLOBAL_TRAJ] Received 12346 waypoints, interval=0.20m
   ```

3. **接收 POSE_CMD** (injected 模式):
   ```
   [POSE_INJECT] x=0.123 y=4.567 theta=1.234 v=2.5
   ```

4. **控制循环输出**:
   ```
   [STATE] x=0.123 y=4.567 theta=1.234 v=2.5 steer=0.05
   [CYCLE] elapsed=20ms
   ```

**如果日志卡在 "Starting main loop..."**:
- 说明 Orin 未收到 Docker 的 GLOBAL_TRAJ
- 检查 Docker 是否启动了 `hil_gateway`
- 检查 Docker 的 `target_ip` 是否配置为 `192.168.100.2`

---

### 3.4 检查 Orin 端口绑定

**目的**: 确认 Orin 绑定了 5600 端口

**操作位置**: `[Orin SSH]`

```bash
# 检查 5600 端口
ss -ulpn | grep :5600
# 预期: 显示 hil_main_new 进程绑定了 5600 端口

# 检查网络连接
netstat -an | grep 5600
# 预期: 显示 UDP 0.0.0.0:5600 LISTENING (或类似)
```

---

### 3.5 测试 Orin 控制循环

**目的**: 观察 Orin 的控制循环是否正常运行

**操作位置**: `[Orin SSH]`

```bash
# 查看控制循环统计
tail -100 /tmp/hil_orin_debug.log | grep "\[CYCLE\]"
# 预期: 显示周期统计信息

# 查看状态输出
tail -100 /tmp/hil_orin_debug.log | grep "\[STATE\]"
# 预期: 显示车辆状态 (x, y, theta, v, steer)

# 检查是否有错误
tail -100 /tmp/hil_orin_debug.log | grep -i "error\|fail\|timeout"
# 预期: 无错误信息
```

---

## 阶段 4：端到端数据流验证

### 4.1 检查数据流完整性

**目的**: 确认 Docker -> Orin -> Map Editor 的完整数据流

**操作位置**: `[Host]` (三个终端)

**终端 1: 监听 Docker 镜像输出**:
```bash
# 监听 5603 端口，显示收到的数据包
python3 <<'PYEOF'
import socket, struct, time

HEADER_FMT = '<IHHIqHH'
HEADER_SIZE = struct.calcsize(HEADER_FMT)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('0.0.0.0', 5603))
sock.settimeout(1.0)

print("Monitoring port 5603...")
counts = {}
t0 = time.time()

while True:
    try:
        data, addr = sock.recvfrom(65536)
        if len(data) < HEADER_SIZE: continue
        magic, ver, mt, seq, ts, src, plen = struct.unpack(HEADER_FMT, data[:HEADER_SIZE])
        if magic != 0x48494C31: continue
        key = f"src={src} type={mt}"
        counts[key] = counts.get(key, 0) + 1
        el = time.time() - t0
        if int(el) % 5 == 0 and int(el) > 0:
            print(f"[{int(el)}s] " + " ".join(f"{k}={v}" for k,v in sorted(counts.items())))
    except socket.timeout:
        continue
PYEOF
```

**终端 2: 查看 Orin 日志**:
```bash
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'tail -f /tmp/hil_orin_debug.log'
```

**终端 3: 查看 Map Editor 状态**:
```bash
# 观察 Map Editor 窗口的状态栏
# 预期: 显示 Docker 和 Orin 的数据频率
```

**验证标准**:
- 终端 1 显示 `src=1 type=5` (Docker VEHICLE_STATE) 和 `src=2 type=5` (Orin VEHICLE_STATE)
- 终端 2 显示 Orin 的 `[STATE]` 输出
- 终端 3 显示 Map Editor 状态栏有数据频率

---

### 4.2 测量端到端延迟

**目的**: 测量 Docker -> Orin -> Map Editor 的延迟

**操作位置**: `[Host]`

```bash
# 使用 tcpdump 抓取 UDP 数据包（需要 sudo）
sudo tcpdump -i any udp port 5600 or udp port 5603 -w /tmp/hil_capture.pcap

# 运行 30 秒后停止
# Ctrl+C

# 使用 Wireshark 分析 /tmp/hil_capture.pcap
# 或者使用 tshark 命令行分析
tshark -r /tmp/hil_capture.pcap -Y "udp.port==5600" -T fields -e frame.time_relative -e ip.src -e ip.dst | head -20
```

**预期延迟**:
- Docker -> Orin: < 1ms (以太网直连)
- Orin -> Map Editor: < 1ms (同一台机器)
- 总延迟: < 5ms

---

### 4.3 检查丢包率

**目的**: 确认 UDP 通信无丢包

**操作位置**: `[Orin SSH]`

```bash
# 检查 socket 统计
netstat -su | grep -E "receive|send"
# 预期: receive errors = 0, receive buffer errors = 0

# 检查 socket buffer 配置
cat /proc/sys/net/core/rmem_max
# 预期: >= 16777216 (16MB)

# 如果 buffer 不足，增加
sudo sysctl -w net.core.rmem_max=16777216
sudo sysctl -w net.core.rmem_default=16777216
```

**操作位置**: `[Host]`

```bash
# 同样检查 NUC 的 socket buffer
cat /proc/sys/net/core/rmem_max
sudo sysctl -w net.core.rmem_max=16777216
```

---

## 阶段 5：性能调优

### 5.1 调整控制频率

**目的**: 测试不同控制频率下的性能

**操作位置**: `[Orin SSH]`

```bash
# 停止当前 Orin
pkill -f hil_main

# 以 30 Hz 启动
nohup /home/jetson/hil_main_new \
  --peer-ip=192.168.100.1 --peer-port=5600 --local-port=5600 \
  --mirror-ip=192.168.100.1 --mirror-port=5603 \
  --freq=30 --a-lat-max=1.0 --mode=injected \
  --config=/home/jetson/vehicle_params.conf \
  > /tmp/hil_orin_30hz.log 2>&1 &

# 观察日志中的周期统计
tail -f /tmp/hil_orin_30hz.log | grep "\[CYCLE\]"
# 预期: 周期约 33ms (1000/30)
```

---

### 5.2 调整 GLOBAL_TRAJ 重发频率

**目的**: 减少 GLOBAL_TRAJ 重发频率，降低网络负载

**操作位置**: `[Container]`

```bash
# 重启 hil_gateway，降低重发频率到 0.01 Hz (100秒一次)
ros2 launch hil_gateway hil_gateway.launch.py \
  target_ip:=192.168.100.2 \
  target_port:=5600 \
  mirror_ip:=127.0.0.1 \
  mirror_port:=5603 \
  map_request_port:=5601 \
  global_traj_resend_hz:=0.01
```

**注意**: 重发频率过低可能导致 Orin 在丢包后无法及时恢复

---

### 5.3 监控网络负载

**目的**: 观察 UDP 数据包的速率和大小

**操作位置**: `[Host]`

```bash
# 使用 nload 或 iftop 监控网络流量
sudo nload enp88s0
# 或
sudo iftop -i enp88s0 -f "udp port 5600 or udp port 5603"

# 预期: 显示实时流量，GLOBAL_TRAJ 发送时会有突发高峰
```

---

## 阶段 6：MCAP 录制与离线分析

### 6.1 录制 MCAP

**目的**: 录制对比数据用于离线分析

**操作位置**: `[Host]`

```bash
# 启动录制
python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \
  5603 /tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10

# 运行 60 秒后停止 (Ctrl+C)
```

**预期输出**:
```
[mcap_recorder] listening on 0.0.0.0:5603
[mcap_recorder] channel: /hil/compare/docker/vehicle_state
[mcap_recorder] channel: /hil/compare/orin/vehicle_state
[mcap_recorder] packets=3000 docker=1500 orin=1500
```

---

### 6.2 使用 Foxglove Studio 分析

**目的**: 可视化分析录制的 MCAP 数据

**操作**:
1. 安装 Foxglove Studio: https://foxglove.dev/download
2. 打开 MCAP 文件: File -> Open MCAP
3. 添加 Panel:
   - **3D Panel**: 显示轨迹曲线 (x, y, theta)
   - **Plot Panel**: 显示速度曲线 (v), 转向角 (delta)
   - **State Machine Panel**: 显示状态变化

**分析要点**:
- Docker 和 Orin 的轨迹是否重合
- 速度曲线是否一致
- 转向角是否有系统性偏差
- 是否存在周期性震荡

---

## 附录：常见问题速查

### A.1 Orin 无法 ping 通

**症状**: `ping 192.168.100.2` 超时

**排查**:
```bash
# 1. 检查物理连接
# 确认 RJ45 网线插紧

# 2. 检查 NUC 网口状态
ip link show enp88s0
# 预期: state UP

# 3. 检查 Orin 网口状态
ssh jetson@172.16.21.112 'ip link show eth0'  # 通过 WiFi 登录
# 预期: state UP

# 4. 重新配置 IP
sudo ip addr add 192.168.100.1/24 dev enp88s0
sudo ip link set enp88s0 up
ssh jetson@172.16.21.112 'sudo ip addr add 192.168.100.2/24 dev eth0; sudo ip link set eth0 up'
```

---

### A.2 Docker 容器无法启动

**症状**: `docker start autoware_sim` 失败

**排查**:
```bash
# 1. 查看容器日志
docker logs autoware_sim

# 2. 检查镜像是否存在
docker images | grep autoware-sim

# 3. 如果镜像不存在，重新导入
docker load -i /path/to/autoware-sim-custom.tar

# 4. 删除旧容器，重新创建
docker rm autoware_sim
docker create ... (参考阶段 0.2)
```

---

### A.3 Map Editor 无法显示

**症状**: Map Editor 进程启动但无窗口

**排查**:
```bash
# 1. 检查 DISPLAY 环境变量
echo $DISPLAY
# 预期: :0

# 2. 检查 X11 转发
xhost +local:
# 预期: non-zero name for display :0

# 3. 检查依赖库
ldd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor | grep "not found"
# 预期: 无 "not found" 输出

# 4. 手动启动并查看错误
export LIBGL_ALWAYS_SOFTWARE=1
export LD_LIBRARY_PATH="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/.deps/root/usr/lib/x86_64-linux-gnu"
/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor \
  /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  --hil-port 5603
```

---

### A.4 Orin 控制循环不同步

**症状**: Orin 日志显示 `[STATE]` 但位置不更新

**排查**:
```bash
# 1. 检查是否收到 POSE_CMD (injected 模式)
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'tail -100 /tmp/hil_orin_debug.log | grep POSE_INJECT'
# 预期: 持续收到 POSE_CMD

# 2. 检查 Docker 是否发布了 /current_pose
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic echo /current_pose --once'

# 3. 检查 hil_gateway 是否订阅了 /current_pose
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic info /current_pose'
# 预期: 显示 Subscriber 数量 >= 1 (hil_gateway)
```

---

**文档结束**
