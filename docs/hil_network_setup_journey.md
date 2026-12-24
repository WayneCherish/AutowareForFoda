# HiL 网络配置调试记录：从 WiFi 到有线直连

> 日期：2026-12-24  
> 状态：已解决，当前配置稳定运行  
> 关联文档：`hil_cross_platform_plan.md`, `hil_e2e_verification_manual.md`

---

## 问题背景

HiL（Hardware-in-the-Loop）系统需要上位机（NUC/Docker）与下位机（Orin 8G）之间进行实时 UDP 通信，传输：
- 全局轨迹（GLOBAL_TRAJ）：~600KB，分 22 个数据报
- 车辆状态（VEHICLE_STATE）：64 字节/包，50Hz
- 控制指令（CONTROL_CMD）：32 字节/包，50Hz
- 速度指令（SPEED_CMD）、闸机指令（GATE_CMD）

**初始假设**：两台设备在同一 WiFi 网络下即可通信。  
**实际情况**：WiFi 环境存在严重问题，最终改为有线直连。

---

## 阶段 1：WiFi 网络尝试（已废弃）

### 1.1 初始配置

- **NUC**：`172.16.21.250/23`（Wi-Fi，连接到实验室 AP）
- **Orin**：`172.16.21.112/23`（Wi-Fi，`wlan0`）
- **子网**：`172.16.20.0/23`（覆盖 172.16.20.0 - 172.16.21.255）

### 1.2 发现的问题

#### 问题 1：AP 隔离（AP Isolation）

**现象**：
- NUC ping Orin：`0% packet loss, RTT 0.07ms` ✅
- Orin ping NUC：`9-163ms RTT`，抖动大 ⚠️
- UDP 大文件传输（600KB GLOBAL_TRAJ）：严重丢包，无法完整接收 ❌

**根因**：
实验室 WiFi AP 启用了 **AP 隔离**（客户端隔离），同一 AP 下的设备之间无法直接通信，只能通过 AP 转发。这导致：
1. 延迟抖动大（9-163ms）
2. 大 UDP 包容易被丢弃（AP 缓冲区有限）
3. 多播/广播被限制

**验证方法**：
```bash
# 在 Orin 上
ping -c 20 172.16.21.250
# 如果 RTT 波动大（>100ms），说明经过 AP 转发

# 在 NUC 上抓包
sudo tcpdump -i <wifi_interface> -n udp port 5500
# 如果看不到 Orin 的直接通信，说明被 AP 隔离
```

#### 问题 2：UDP 缓冲区不足

**现象**：
Orin 接收 GLOBAL_TRAJ 时，日志显示：
```
failed to increase socket receive buffer size to at least 10485760 bytes, 
current is 8388608 bytes
```

**根因**：
- 默认 `net.core.rmem_max = 212992`（208KB）
- 请求 8MB 缓冲区被内核限制
- 22 个 28KB 数据报突发到达时，内核缓冲区溢出，丢包

**临时修复**（在 WiFi 环境下仍不稳定）：
```bash
# 在 Orin 上（需要 sudo）
sudo sysctl -w net.core.rmem_max=16777216
sudo sysctl -w net.core.rmem_default=16777216
```

### 1.3 结论

WiFi 环境不适合 HiL 实时通信：
- 延迟抖动不可接受（控制周期 20ms，抖动 100ms+ 会导致控制不稳定）
- 大文件传输不可靠
- AP 隔离限制了多播/广播功能

**决策**：放弃 WiFi，改用有线直连。

---

## 阶段 2：有线直连配置（当前方案）

### 2.1 物理连接

**拓扑**：
```
NUC (enp88s0) ←— RJ45 网线直连 —→ Orin (eth0)
192.168.100.1/24              192.168.100.2/24
```

**优点**：
- 零配置交换机/路由器，延迟 <1ms，无抖动
- 不受 AP 隔离影响
- 带宽充足（千兆以太网）
- 适合大文件传输和实时控制

### 2.2 IP 配置

#### NUC 端（已配置）

```bash
# 查看接口
ip addr show enp88s0
# 输出：192.168.100.1/24

# 如果需要手动配置（重启后失效）
sudo ip addr add 192.168.100.1/24 dev enp88s0
sudo ip link set enp88s0 up
```

#### Orin 端（已配置）

```bash
# 查看接口
ip addr show eth0
# 输出：192.168.100.2/24

# 如果需要手动配置
sudo ip addr add 192.168.100.2/24 dev eth0
sudo ip link set eth0 up
```

**持久化配置**（可选，避免重启后失效）：

编辑 `/etc/netplan/01-netcfg.yaml`（Orin）或 NetworkManager 配置（NUC）：

```yaml
# Orin: /etc/netplan/01-netcfg.yaml
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: no
      addresses:
        - 192.168.100.2/24
```

```bash
sudo netplan apply
```

### 2.3 UDP 缓冲区配置

**Orin 端（必须）**：

```bash
# 临时配置（重启后失效）
sudo sysctl -w net.core.rmem_max=16777216
sudo sysctl -w net.core.rmem_default=16777216

# 持久化配置
echo 'net.core.rmem_max=16777216' | sudo tee -a /etc/sysctl.d/99-hil.conf
echo 'net.core.rmem_default=16777216' | sudo tee -a /etc/sysctl.d/99-hil.conf
sudo sysctl -p /etc/sysctl.d/99-hil.conf
```

**验证**：
```bash
cat /proc/sys/net/core/rmem_max
# 应输出：16777216
```

**为什么需要 16MB？**
- GLOBAL_TRAJ：600KB，分 22 个 28KB 数据报
- 突发到达时，内核需要在应用层读取前缓冲所有数据报
- 8MB 是最低要求，16MB 留有余量

### 2.4 防火墙配置

**检查防火墙状态**：
```bash
# Orin
sudo iptables -L INPUT -n -v --line-numbers | head -30
sudo iptables -L OUTPUT -n -v --line-numbers | head -30

# NUC
sudo iptables -L INPUT -n -v --line-numbers | head -30
sudo iptables -L OUTPUT -n -v --line-numbers | head -30
```

**预期输出**（如果防火墙未启用）：
```
Chain INPUT (policy ACCEPT 131K packets, 35M bytes)
num   pkts bytes target     prot opt in     out     source               destination

Chain OUTPUT (policy ACCEPT 27887 packets, 2652K bytes)
num   pkts bytes target     prot opt in     out     source               destination
```

**如果有规则阻止 UDP**：
```bash
# 允许 UDP 5500-5502（临时）
sudo iptables -I INPUT -p udp --dport 5500:5502 -j ACCEPT
sudo iptables -I OUTPUT -p udp --dport 5500:5502 -j ACCEPT

# 持久化（Ubuntu/Debian）
sudo apt install iptables-persistent
sudo netfilter-persistent save
```

### 2.5 连通性验证

#### 基础连通性

```bash
# NUC → Orin
ping -c 10 192.168.100.2
# 预期：0% packet loss, RTT <1ms

# Orin → NUC
ping -c 10 192.168.100.1
# 预期：0% packet loss, RTT <1ms
```

#### UDP 大文件传输测试

**NUC 端（发送方）**：
```bash
python3 -c "
import socket, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.sendto(b'x' * 28000, ('192.168.100.2', 5500))
print('Sent 28KB packet')
"
```

**Orin 端（接收方）**：
```bash
python3 -c "
import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(('0.0.0.0', 5500))
s.settimeout(5)
data, addr = s.recvfrom(65536)
print(f'Received {len(data)} bytes from {addr}')
"
```

**预期**：成功接收 28000 字节。

#### 实际 HiL 通信测试

1. **启动 Docker Gateway**（在 NUC 上）：
```bash
docker exec autoware_sim bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  ros2 run hil_gateway hil_gateway_node --ros-args \
    -p target_ip:=192.168.100.2 \
    -p target_port:=5500
'
```

2. **启动 Orin hil_orin**（在 Orin 上）：
```bash
cd ~/hil_orin_deploy/bin
./hil_orin 192.168.100.1 5500 5500
```

3. **验证日志**：

**Gateway 日志**（Docker 内）：
```
[INFO] [hil_gateway]: Target: 192.168.100.2:5500, Source ID: 1
[INFO] [hil_gateway]: Cached + sent GLOBAL_TRAJ with 12346 waypoints
```

**Orin 日志**：
```
[MAP_REQUEST] Sent to 192.168.100.1:5501 request_id=1
[GLOBAL_TRAJ] Received 12346 waypoints, total_length=2468.78 m
[INIT] Vehicle snapped to trajectory start: x=-591.841 y=109.498 theta=0.324859
[STATE] x=-520.97 y=-86.7087 theta=-1.24296 v=6 steer=-6.83458e-06
```

---

## 阶段 3：遇到的问题与解决方案

### 3.1 问题：Docker 容器内无法解析主机名

**现象**：
```bash
docker exec autoware_sim ping 192.168.100.2
# 正常

docker exec autoware_sim ping orin.local
# unknown host
```

**解决方案**：
- 直接使用 IP 地址，不使用主机名
- 或在 Docker 启动时添加 `--add-host`：
```bash
docker run --add-host orin.local:192.168.100.2 ...
```

### 3.2 问题：CYCLONEDDS_URI 冲突

**现象**：
```bash
docker exec autoware_sim ros2 topic list
# 报错：rmw_create_node: failed to create domain, error Error
```

**根因**：
容器内继承了 `/cyclonedds.xml` 配置，指向不存在的网络接口。

**解决方案**：
```bash
docker exec autoware_sim bash -lc '
  unset CYCLONEDDS_URI
  source /opt/ros/jazzy/setup.bash
  ros2 topic list
'
```

或启动容器时不挂载 `cyclonedds.xml`。

### 3.3 问题：Orin 端 UDP 丢包

**现象**：
Orin 接收 GLOBAL_TRAJ 时，只收到部分分块，日志显示：
```
[GLOBAL_TRAJ] payload truncated: need 605000 bytes, got 28000 (count=12346)
```

**根因**：
- UDP 缓冲区不足（默认 208KB）
- 22 个 28KB 数据报突发到达，内核丢弃后续包

**解决方案**：
1. 增大 `rmem_max` 到 16MB（见 2.3 节）
2. 在 `hil_transport` 中设置 `SO_RCVBUF=8MB`
3. 在 `udp_transport.cpp` 中添加缓冲区增大逻辑：
```cpp
int rcvbuf = 8 * 1024 * 1024;
setsockopt(socket_fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
```

### 3.4 问题：重复进程占用端口

**现象**：
```bash
./hil_orin 192.168.100.1 5500 5500
# bind() failed: Address already in use
```

**排查**：
```bash
# 查看占用端口的进程
sudo lsof -i :5500
# 或
ss -lunp | grep 5500
```

**解决方案**：
```bash
# 终止旧进程
sudo kill -9 <PID>

# 或使用不同端口
./hil_orin 192.168.100.1 5500 5502
```

---

## 最终配置总结

### 网络拓扑

```
┌─────────────────────────────────────────────────────────────┐
│  NUC (x86_64, Ubuntu 22.04)                                 │
│  ├─ enp88s0: 192.168.100.1/24                              │
│  ├─ Docker: autoware_sim (host network)                     │
│  │   └─ hil_gateway: 发送 GLOBAL_TRAJ/SPEED_CMD 到 Orin   │
│  └─ hil_compare_hub: 监听 5502（镜像汇聚点，已实现）       │
└─────────────────────────────────────────────────────────────┘
                         │
                         │ RJ45 直连
                         │ UDP 5500-5502
                         │
┌─────────────────────────────────────────────────────────────┐
│  Orin 8G (aarch64, JetPack 5.1, Ubuntu 20.04)              │
│  ├─ eth0: 192.168.100.2/24                                │
│  ├─ rmem_max=16777216                                      │
│  └─ hil_orin: 监听 5500，发送到 192.168.100.1:5500        │
└─────────────────────────────────────────────────────────────┘
```

### 端口分配

| 端口 | 用途 | 方向 | 说明 |
|------|------|------|------|
| 5500 | 主通信 | NUC ↔ Orin | GLOBAL_TRAJ, VEHICLE_STATE, CONTROL_CMD |
| 5501 | MAP_REQUEST | Orin → NUC | Orin 请求地图，NUC 回复 GLOBAL_TRAJ + MAP_META |
| 5502 | 镜像端口（已实现） | NUC ← Docker/Orin | hil_compare_hub 监听，用于对比分析 |

### 关键参数

| 参数 | 值 | 说明 |
|------|-----|------|
| `rmem_max` | 16777216 (16MB) | UDP 接收缓冲区上限 |
| `SO_RCVBUF` | 8MB | hil_orin 请求的接收缓冲区 |
| `kMaxChunkPayload` | 28000 字节 | 单个 UDP 数据报最大载荷 |
| `control_freq_hz` | 50 Hz | Orin 控制循环频率 |
| `global_traj_resend_hz` | 0.2 Hz | Gateway 重发全局轨迹频率 |

---

## 经验教训

1. **WiFi 不适合实时控制**：
   - AP 隔离、延迟抖动、丢包问题无法根本解决
   - 有线直连是工业/实验环境的首选

2. **UDP 缓冲区必须调优**：
   - 默认配置无法应对大文件突发传输
   - 必须根据应用需求调整 `rmem_max` 和 `SO_RCVBUF`

3. **端口规划要提前**：
   - 主通信端口（5500）和控制端口（5501）分离
   - 预留镜像端口（5502）用于调试和对比

4. **文档化网络配置**：
   - 记录每次配置变更和遇到的问题
   - 便于后续复现和 troubleshooting

---

## 参考命令速查

```bash
# 查看网络接口
ip addr show

# 查看路由表
ip route show

# 查看 UDP 连接
ss -lunp | grep 5500

# 查看 UDP 统计
netstat -su | grep -A 5 "Udp:"

# 抓包分析
sudo tcpdump -i eth0 -n udp port 5500 -w /tmp/hil_capture.pcap

# 查看进程占用的端口
sudo lsof -i :5500

# 测试 UDP 连通性
nc -u -l 5500  # 接收方
echo "test" | nc -u 192.168.100.2 5500  # 发送方
```

---

## 镜像对比链路（2026-12-24 落地）

在三端网络打通后，增加了“被动镜像对比”通道，用于在同一时刻采集 Docker 参考轨迹与 Orin 实际输出，避免与主控制链路争抢 5500 端口。

### 数据流

```
Docker hil_gateway ──(GLOBAL_TRAJ/SPEED_CMD/GATE_CMD/VEHICLE_STATE 回显)──▶ Orin hil_orin (5500)
      │                                                                       │
      │ mirror_ip:mirror_port                                                  │ mirror_ip:mirror_port
      ▼                                                                       ▼
   NUC hil_compare_hub (5502)  ◀──────────── 汇聚两端镜像数据，计算横向/航向偏差 ─────────────
```

- **Docker 侧**：`hil_gateway` 新增 `mirror_ip` / `mirror_port` 参数。设置后，每个发往 Orin 的数据报都会同步复制一份到镜像端点（默认关闭）。
- **Orin 侧**：`hil_orin` 新增第 4/5 个命令行参数 `mirror_ip mirror_port`。设置后，每个回传的 `VEHICLE_STATE` / `CONTROL_CMD` 都会同步复制到镜像端点。
- **NUC 侧**：`hil_compare_hub` 监听 5502，被动接收两端镜像，投影计算横向偏差与航向偏差，输出 RMS/最大值与 PASS/FAIL，并写出 `/tmp/hil_compare.csv`。

### 启用方式

**Docker（autoware_sim 容器内，host network）：**

```bash
ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  launch_rviz:=false enable_hil:=true \
  hil_target_ip:=192.168.100.2 hil_target_port:=5500 \
  hil_mirror_ip:=127.0.0.1 hil_mirror_port:=5502
```

> 注意：容器是 host network，`127.0.0.1` 即 NUC 宿主机；若 hub 跑在别的机器，这里填那台机器的 IP。

**Orin（SSH 到 192.168.100.2）：**

```bash
cd ~/hil_orin_deploy
./bin/hil_orin 192.168.100.1 5500 5500 192.168.100.1 5502
#              上位机IP     端口  本地端口  镜像IP        镜像端口
```

**NUC（宿主机）：**

```bash
# 编译 hub（一次性）
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
g++ -std=c++17 -O2 -I hil_core/include -I hil_transport/include \
  hil_orin/tools/hil_compare_hub.cpp hil_core/src/consistency.cpp \
  hil_transport/src/udp_transport.cpp -o /tmp/hil_compare_hub -lpthread

# 运行 60 秒采集
/tmp/hil_compare_hub 5502 60 0.3
```

### 实测结果（demo_waypoints_debug_match1212，6 m/s）

| 指标 | 数值 |
|------|------|
| 采样数 | 4730 |
| 横向偏差 RMS | 0.224 m |
| 横向偏差最大 | 1.078 m |
| 航向偏差 RMS | 1.76° |
| 航向偏差最大 | 13.66° |
| 阈值 | 0.3 m |
| 结论 | PASS |

大偏差集中在弧长约 1815–1852 m 的连续急弯段（航向从约 -69° 变化到 +39°，约 108° 转弯），与已知的“弯道航向偏差”问题一致，属于预瞄/控制参数在急弯下的表现，非链路或坐标问题。

---

**文档维护**：本文档记录从 WiFi 到有线直连的完整调试过程，供后续参考。如有新的网络配置变更，请及时更新。
