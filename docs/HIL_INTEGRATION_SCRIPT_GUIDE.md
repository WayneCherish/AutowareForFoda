# HiL 集成测试脚本使用指南

**版本**: v1.0
**日期**: 2026-12-29
**目的**: 使用互锁启动脚本验证完整系统，快速启动所有组件并验证数据流

---

## 一、前置条件检查清单

在运行大脚本前，确保以下条件全部满足：

### 1.1 硬件连接

- NUC `eth0` (或 `enp88s0`) 通过 RJ45 网线直连 Orin `eth0`
- NUC 已配置 IP: `192.168.100.1/24`
- Orin 已永久配置 IP: `192.168.100.2/24` (通过 `nmcli`)

**验证命令**: `[Host]`
```bash
ping -c 3 192.168.100.2
# 预期: 0% packet loss, RTT < 1ms
```

### 1.2 软件环境

- Docker 容器 `autoware_sim` 已创建并可启动
- 镜像 `autoware-sim:custom` 存在
- Map Editor 可执行文件存在且有执行权限
- Orin 上的 `hil_main_new` 二进制文件存在

**验证命令**: `[Host]`
```bash
# Docker 镜像
docker images | grep autoware-sim

# Map Editor 二进制
ls -lh /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor

# Orin 二进制（需要先能 SSH 登录 Orin）
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ls -lh /home/jetson/hil_main_new'
```

### 1.3 地图文件

- `.hdmap` 地图文件存在
- Docker 容器内路径与 Host 路径映射正确

**默认地图路径**:
- Host: `/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap`
- Container: `/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap`

**验证命令**: `[Host]`
```bash
MAP_FILE="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap"
ls -lh "$MAP_FILE"
head -3 "$MAP_FILE"
# 预期: 文件存在，首行包含 "format: hil_map_v1"
```

### 1.4 SSH 配置

- 已创建 `/tmp/ssh_clean_config` (用于绕过 Orin SSH 代理配置问题)
- 可通过密钥认证无密码登录 Orin

**创建 SSH 配置**: `[Host]`
```bash
cat > /tmp/ssh_clean_config <<'EOF'
Host *
  ProxyCommand none
  IdentityFile ~/.ssh/id_ed25519
EOF

chmod 600 /tmp/ssh_clean_config

# 测试登录
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'echo "Orin SSH OK"'
# 预期: 输出 "Orin SSH OK"
```

### 1.5 端口可用性

- 端口 `5600`, `5601`, `5603` 未被占用

**验证命令**: `[Host]`
```bash
for port in 5600 5601 5603; do
  if ss -ulpn | grep -q ":$port "; then
    echo "WARNING: Port $port is already in use"
    ss -ulpn | grep ":$port "
  else
    echo "Port $port is free"
  fi
done
```

**如果端口被占用**:
```bash
# 查找占用进程
sudo lsof -i :5600 -i :5601 -i :5603
# 或
sudo fuser -v 5600/udp 5601/udp 5603/udp

# 强制清理（如果确定是残留进程）
sudo fuser -k 5600/udp 5601/udp 5603/udp
```

### 1.6 手动关闭 Map Editor（推荐）

为避免重复启动的 Map Editor 同时占用 `5603` 对比端口，运行大脚本前建议先手动关闭旧实例。此操作只影响当前用户启动的 `gps_map_editor`，不会删除镜像、地图或 Docker 容器。

**操作位置**: `[Host]` (NUC 主机)

```bash
MAP_EDITOR_BIN="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor"
MAP_EDITOR_REAL="$(readlink -f "$MAP_EDITOR_BIN")"

# 先正常关闭；等待 3 秒后仍未退出的实例再强制关闭。
for proc in /proc/[0-9]*; do
  pid="${proc##*/}"
  exe="$(readlink -f "$proc/exe" 2>/dev/null || true)"
  [[ "$exe" == "$MAP_EDITOR_REAL" ]] || continue
  kill "$pid" 2>/dev/null || true
done
sleep 3

for proc in /proc/[0-9]*; do
  pid="${proc##*/}"
  exe="$(readlink -f "$proc/exe" 2>/dev/null || true)"
  [[ "$exe" == "$MAP_EDITOR_REAL" ]] || continue
  kill -KILL "$pid" 2>/dev/null || true
done

# 最终校验：预期输出 Map Editor count: 0
count=0
for proc in /proc/[0-9]*; do
  exe="$(readlink -f "$proc/exe" 2>/dev/null || true)"
  [[ "$exe" == "$MAP_EDITOR_REAL" ]] && count=$((count + 1))
done
echo "Map Editor count: $count"
```

也可以直接关闭 Map Editor 窗口。窗口关闭后，再执行上面的校验命令，确认 `Map Editor count: 0`。只有校验通过后，才继续执行下文的启动脚本。

`tools/hil_start_all.sh` 自身也会执行一次精确清理，并在清理失败或启动后发现多于 1 个实例时停止；手动关闭是推荐的第一道操作，脚本清理是第二道保护。

---

## 二、脚本位置与权限

**当前脚本路径**: `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/tools/hil_start_all.sh`

`/home/wayne/hil_interlocked_start.sh` 是早期手工整合脚本，已不再作为本手册的推荐入口。除非明确进行旧脚本对照测试，否则不要运行它。

**确认执行权限**:
```bash
HIL_SCRIPT="/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/tools/hil_start_all.sh"
chmod +x "$HIL_SCRIPT"
```

---

## 三、启动流程

### 3.1 执行脚本

**操作位置**: `[Host]` (在 NUC 上运行，不在容器内)

```bash
HIL_SCRIPT="/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/tools/hil_start_all.sh"
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
bash "$HIL_SCRIPT"
```

**脚本执行步骤**:

1. **配置显示**: 打印当前使用的容器名、IP、端口、模式
2. **环境清理**:
   - 精确清理当前用户启动的 `build_hil/gps_map_editor`
   - 清理本地残留 `hil_compare_hub` / `hil_gateway`
   - 清理 Orin 上的旧 `hil_main_new`
   - 重置并重新创建 Docker 容器 `autoware_sim`
3. **Docker 启动**:
   - 启动容器 `autoware_sim`
   - 在容器内启动 ROS 2 launch (`rtk_nav.launch.xml`)
   - 加载 lanelet2 地图 + hdmap 地图
   - 启动 `hil_gateway` 节点 (绑定 UDP 5601 监听 MAP_REQUEST)
   - 启动 RViz2 (显示 OperationMode 按钮)
   - 等待 15 秒让服务就绪
4. **Map Editor 启动**:
   - 加载 `.hdmap` 地图
   - 绑定 UDP 5603 (对比镜像监听端口)
   - 等待 3 秒绑定端口
5. **Orin 启动**:
   - 配置 socket buffer (解决 GLOBAL_TRAJ 分块丢包)
   - SSH 启动 `hil_main_new` (命名参数格式)
   - 绑定 UDP 5600 (控制平面)
   - 发送 MAP_REQUEST 到 Docker:5601
   - 进入 50 Hz 主循环
6. **数据流验证**:
   - 检查 Docker 日志确认 mirror 启动
   - 检查 Orin 日志确认收到 `[STATE]` 输出
   - 最长等待 30 秒

### 3.2 预期输出示例

```
========================================
HiL 互锁启动脚本
========================================
配置：
  Docker 容器: autoware_sim
  Orin: jetson@192.168.100.2 (192.168.100.2)
  模式: injected
  端口: 控制=5600, 地图请求=5601, 对比=5603

=== 环境清理 ===
[INFO] 清理本地进程...
[INFO] 清理 Orin 进程...
[INFO] 重置 Docker 容器 autoware_sim...

=== 启动 Docker RTK + HiL ===
[INFO] 启动 Docker 容器 autoware_sim...
[INFO] 启动 ROS 2 launch (rtk_nav.launch.xml)...
[INFO] 等待 Docker 服务就绪...
[INFO] Docker hil_gateway 已启动 (MAP_REQUEST server listening on 5601)

=== 启动 Map Editor ===
[INFO] 启动 gps_map_editor (PID 12345)...
[INFO] 等待 Map Editor 绑定端口...
[INFO] Map Editor 已启动 (comparison port 5603)

=== 启动 Orin ===
[INFO] 配置 Orin socket buffer (16MB)...
[INFO] 启动 hil_main_new...
[INFO] Orin 已启动 (PID 67890)

=== 验证数据流 ===
[INFO] 检查 Docker mirror 输出...
[INFO] 检查 Orin STATE 输出...
[INFO] 数据流验证通过（Docker + Orin 均有输出）

========================================
启动完成
========================================
```

---

## 四、启动后操作

### 4.1 RViz 操作

**Docker 容器内 RViz2 会自动启动，界面包含以下控件**:

1. **Reset 按钮**: 将车辆重置到轨迹起点
2. **Initialize 按钮**: 初始化定位系统 (等待 GPS/RTK 收敛)
3. **OperationMode 按钮**: 切换模式 (STOP -> AUTO)
4. **导航按钮**: 开始/停止导航

**操作顺序**:
```
Reset -> Initialize -> (等待 "定位就绪") -> OperationMode=AUTO -> 点击导航按钮
```

**预期现象**:
- RViz 中显示车辆模型 (红色三角形)
- 地图加载后显示轨迹曲线
- 车辆开始沿轨迹运动
- 速度表显示当前车速

### 4.2 Map Editor 查看对比

**Map Editor 界面会自动打开，显示以下内容**:

1. **地图显示**: `.hdmap` 地图的轨迹曲线
2. **实时对比**:
   - **蓝色曲线**: Docker 端车辆状态 (source_id=1)
   - **红色曲线**: Orin 端车辆状态 (source_id=2)
3. **状态栏**:
   - Docker 数据接收频率 (Hz)
   - Orin 数据接收频率 (Hz)
   - 横向偏差 RMS (如果已配对)
   - 航向偏差 RMS

**预期现象**:
- 如果 Docker 和 Orin 都在运行，状态栏显示两个数据源的频率
- 轨迹曲线上显示蓝色/红色的车辆位置标记
- 如果偏差 < 0.1m，曲线几乎重合；如果偏差较大，曲线明显分离

**注意**:
- Map Editor 的对比数据来自 UDP 5603 端口的镜像
- Docker 和 Orin 都必须将 `VEHICLE_STATE` 镜像到 `192.168.100.1:5603` (NUC 的 IP)
- 如果只看到一个颜色，检查另一个端的镜像配置

### 4.3 MCAP 录制

**操作位置**: `[Host]` (在 NUC 上运行，不在容器内)

**启动录制**:
```bash
python3 /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_gateway/tools/mcap_recorder.py \
  5603 /tmp/hil_compare_$(date +%Y%m%d_%H%M%S).mcap --stats-seconds 10
```

**预期输出**:
```
[mcap_recorder] listening on 0.0.0.0:5603
[mcap_recorder] channel: /hil/compare/docker/vehicle_state
[mcap_recorder] channel: /hil/compare/orin/vehicle_state
[mcap_recorder] packets=150 docker=75 orin=75
```

**停止录制**: `Ctrl+C`

**MCAP 文件用途**:
- 使用 Foxglove Studio 打开 `.mcap` 文件
- 回放轨迹曲线、速度曲线、控制指令曲线
- 离线分析偏差、时序对齐、丢包率

---

## 五、故障排查

### 5.1 Docker 启动失败

**症状**: 脚本在 "启动 Docker RTK + HiL" 步骤卡住或报错

**排查步骤**:
```bash
# 1. 检查容器是否在运行
docker ps | grep autoware_sim

# 2. 查看容器日志
docker logs autoware_sim

# 3. 手动进入容器测试
docker exec -it autoware_sim bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  launch_rviz:=true

# 4. 检查 ROS 2 话题
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic list | grep rtk_nav'
```

**常见问题**:
- **DDS 配置错误**: 确认 `CYCLONEDDS_URI=file:///cyclonedds.xml` 已设置
- **地图文件不存在**: 确认容器内路径映射正确
- **端口占用**: 确认 5600/5601/5603 未被占用

### 5.2 Map Editor 未显示

**症状**: 脚本显示 "Map Editor 已启动"，但窗口未出现

**排查步骤**:
```bash
# 1. 检查进程是否存在
ps aux | grep gps_map_editor

# 2. 查看日志
tail -50 /tmp/gps_map_editor_hil.log

# 3. 手动启动测试
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1
export LD_LIBRARY_PATH="/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/.deps/root/usr/lib/x86_64-linux-gnu"

/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build_hil/gps_map_editor \
  /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  --hil-port 5603 --hil-map-port 5601
```

**常见问题**:
- **DISPLAY 未设置**: 确认 `export DISPLAY=:0`
- **依赖库缺失**: 确认 `.deps/root/usr/lib/x86_64-linux-gnu` 路径正确
- **地图文件路径错误**: 确认使用绝对路径

### 5.3 Orin 无响应

**症状**: 脚本显示 "Orin 已启动"，但日志无输出或无法 ping 通

**排查步骤**:
```bash
# 1. 检查网络连通性
ping -c 3 192.168.100.2

# 2. 检查 Orin eth0 是否有 IP
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ip addr show eth0 | grep "inet "'

# 3. 如果没有 IP，重新配置
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 '
  sudo ip addr add 192.168.100.2/24 dev eth0
  sudo ip link set eth0 up
  ip addr show eth0 | grep "inet "
'

# 4. 检查 hil_main_new 进程
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ps aux | grep hil_main'

# 5. 查看 Orin 日志
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'tail -50 /tmp/hil_orin.log'
```

**常见问题**:
- **Orin eth0 无 IP**: 使用 `nmcli` 永久配置或手动 `ip addr add`
- **socket buffer 不足**: 运行 `sudo sysctl -w net.core.rmem_max=16777216`
- **MAP_REQUEST 无回复**: 确认 Docker `hil_gateway` 已监听 5601

### 5.4 对比数据不显示

**症状**: Map Editor 状态栏显示 "Docker: 0 Hz" 或 "Orin: 0 Hz"

**排查步骤**:
```bash
# 1. 检查 Docker mirror 配置
docker exec autoware_sim bash -lc '
  source /opt/ros/jazzy/setup.bash
  ros2 param get /hil_gateway mirror_ip
  ros2 param get /hil_gateway mirror_port
'
# 预期: mirror_ip=127.0.0.1, mirror_port=5603

# 2. 检查 Orin mirror 配置
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 '
  grep MIRROR /tmp/hil_orin.log | head -5
'
# 预期: [MIRROR] mirroring to 192.168.100.1:5603

# 3. 手动测试 UDP 连通性
# 在 NUC 上监听 5603
python3 -c "
import socket
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('0.0.0.0', 5603))
print('Listening on 5603...')
while True:
    data, addr = sock.recvfrom(65536)
    print(f'Got {len(data)} bytes from {addr}')
"

# 预期: 如果 Docker/Orin 都在发送，应该持续收到数据
```

**常见问题**:
- **Docker mirror_ip 配置为 127.0.0.1**: 这是正确的，因为 Map Editor 和 Docker 在同一台机器
- **Orin mirror_ip 配置错误**: 必须是 `192.168.100.1` (NUC 的 IP)
- **防火墙阻止**: 确认 `iptables -L INPUT` 策略为 `ACCEPT`

---

## 六、脚本配置选项

### 6.1 环境变量覆盖

可以通过环境变量覆盖默认配置：

```bash
HIL_SCRIPT="/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/tools/hil_start_all.sh"

# 示例：使用 injected 模式，降低控制频率到 30 Hz
HIL_MODE=injected CONTROL_FREQ_HZ=30 bash "$HIL_SCRIPT"

# 示例：跳过 Orin 启动（仅测试 Docker + Map Editor）
SKIP_ORIN=1 bash "$HIL_SCRIPT"
```

**关键环境变量或参数**:
- `HIL_MODE`: `injected` 或 `autonomous` (脚本默认 `autonomous`)
- `CONTROL_FREQ_HZ`: 控制循环频率 (默认 `50`)
- `--mode=injected|autonomous`: 通过命令行指定模式
- `--skip-orin`: 跳过 Orin 启动
- `--skip-orin-start`: 只校验 Orin 已部署版本，不重启 Orin 进程

### 6.2 修改脚本默认值

编辑脚本头部的配置区域：

```bash
# 示例：修改默认端口
CONTROL_PORT="${CONTROL_PORT:-5700}"  # 改为 5700
MAP_REQUEST_PORT="${MAP_REQUEST_PORT:-5701}"
COMPARE_PORT="${COMPARE_PORT:-5703}"
```

---

## 七、性能指标

### 7.1 启动时间

**预期总启动时间**: 30-45 秒

- Docker 启动: 15-20 秒
- Map Editor 启动: 3-5 秒
- Orin 启动: 5-10 秒
- 数据流验证: 5-10 秒

### 7.2 运行性能

**预期运行时性能**:

- **控制频率**: 50 Hz (每 20ms 一个周期)
- **Docker -> Orin 延迟**: < 1ms (以太网直连)
- **状态镜像频率**: 50 Hz (Docker + Orin 各 50 Hz)
- **Map Editor 渲染帧率**: 30-60 FPS (取决于 GPU 性能)

---

## 八、快速验证清单

启动脚本后，按以下清单验证：

1. Docker 容器 `autoware_sim` 正在运行 (`docker ps`)
2. RViz2 窗口显示，车辆模型可见
3. Map Editor 窗口显示，地图加载成功
4. 端口 5600/5601/5603 已绑定 (`ss -ulpn | grep -E ':560[0-3]'`)
5. Orin 日志显示 `[STATE]` 输出 (`ssh ... tail /tmp/hil_orin.log`)
6. Map Editor 状态栏显示 Docker/Orin 数据频率
7. RViz 中车辆开始运动 (点击导航按钮后)
8. Map Editor 中显示蓝色/红色轨迹曲线

**如果所有项都通过，系统集成测试成功。**

---

## 九、清理与重启

### 9.1 停止所有组件

```bash
# 停止 Docker 容器
docker stop autoware_sim

# 停止 Map Editor
pkill -f gps_map_editor

# 停止 Orin hil_main
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'pkill -f hil_main'

# 停止 MCAP 录制
pkill -f mcap_recorder.py
```

### 9.2 完全重启

```bash
# 使用当前脚本的清理功能。脚本会自动执行：
# 1. 重置 Docker 容器
# 2. 精确清理 Map Editor
# 3. 清理本地及 Orin 残留进程
# 4. 按 Docker -> Map Editor -> Orin 的顺序重新启动

HIL_SCRIPT="/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/tools/hil_start_all.sh"
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
bash "$HIL_SCRIPT"
```

---

**文档结束**
