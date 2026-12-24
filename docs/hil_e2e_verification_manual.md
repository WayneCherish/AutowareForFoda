# HiL 端到端验证操作手册

> 版本: 1.1 | 日期: 2026-12-24
> 目标: 验证 Map Editor ↔ Docker(autoware_sim) ↔ Orin 三方 UDP 通信与轨迹对比
> 更新: 新增有线直连网络（192.168.100.0/24）与镜像对比链路（hil_compare_hub, 5502）的验证方式

## 0. 架构概览

```
┌─────────────────┐         UDP 5500          ┌──────────────┐
│  Map Editor     │◄─────────────────────────►│  hil_gateway  │
│  (Host/NUC)     │   VEHICLE_STATE(5)        │  (Docker sim) │
│                 │   CONTROL_CMD(6)          │              │
│  Port 5500:     │                           │              │
│  HilClient      │         UDP 5501          │              │
│  Port 5501:     │◄────────────────────────►│              │
│  MapRequestSrv  │   MAP_REQUEST(10)         │              │
└──────┬──────────┘   GLOBAL_TRAJ(1)          └──────┬───────┘
       │          MAP_META(9)                         │
       │                                              │
       │              UDP 5500                        │
       │         ┌──────────────────┐                 │
       └────────►│  hil_orin (Orin)  │◄────────────────┘
                 │  Port 5500(local) │
                 │  sends STATE/CMD  │
                 └──────────────────┘
```

**数据流:**
1. Map Editor 加载 `.hdmap` → `:hil start 5500` 启动两个服务
2. Orin `hil_main` 启动 → 向 Map Editor(5501) 发 `MAP_REQUEST`
3. Map Editor 回复 `GLOBAL_TRAJ` + `MAP_META` 到 Orin
4. Docker `hil_gateway` 订阅 ROS2 topic → 通过 UDP(5500) 发 `GLOBAL_TRAJ`/`SPEED_CMD`/`GATE_CMD` 到 Orin
5. Orin 运行 `hil_core` 算法 → 发 `VEHICLE_STATE`/`CONTROL_CMD` 回 Docker(5500)
6. Map Editor `HilClient` 接收 `VEHICLE_STATE` → CompareMode 计算偏差 → C 键切换显示

## 1. 前置条件

| 项目 | 要求 |
|------|------|
| Orin | `192.168.100.2:5500` (eth0, 有线直连), g++ 9.4, cmake 3.16 |
| NUC (Docker host) | `192.168.100.1` (enp88s0), `autoware_sim` 容器运行 (host network) |
| Map Editor | Host 编译, 加载 `.hdmap` 文件 |
| 网络 | Orin 与 NUC 有线直连，同一网段 `192.168.100.0/24` |

> 网络细节与踩坑记录见 `docs/hil_network_setup_journey.md`。

## 2. Phase 1: Map Editor MapRequestServer 验证

### 2.1 编译 Map Editor (含 MapRequestServer)

**[Host]** 在 NUC 上编译:

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor

# 方法 A: 使用容器内编译 (推荐, 避免主机缺少依赖)
docker exec aw_dev bash -lc '
  cd /home/aw/ws/autoware/src/local/tools/gps_map_editor
  mkdir -p build && cd build
  cmake .. -DCMAKE_BUILD_TYPE=Release
  make -j$(nproc) gps_map_editor
'

# 方法 B: 主机直接编译 (需要 .deps 中的依赖)
# cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor
# LD_LIBRARY_PATH=.deps/root/usr/lib/x86_64-linux-gnu make -C build gps_map_editor
```

**预期:** 编译成功, 生成 `build/gps_map_editor` 可执行文件。

### 2.2 启动 Map Editor 并测试 MapRequestServer

**[Host]** 启动 Map Editor:

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build
./gps_map_editor
```

在 Map Editor 中:

1. **加载地图**: `:open map/demo_waypoints_debug_match1212.hdmap`
2. **启动 HiL 模式**: `:hil start 5500`
   - 预期输出: `HiL started: VEHICLE_STATE on port 5500, MapRequestServer on port 5501`
3. **验证端口监听**:
   ```bash
   # 新开终端
   ss -ulnp | grep -E '5500|5501'
   ```
   - 预期: 两个 UDP 端口都在监听

4. **模拟 MAP_REQUEST** (用 Python 脚本):
   ```bash
   # 新开终端, 在 NUC 上
   python3 -c "
   import socket, struct, time
   sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
   sock.settimeout(2)
   # HilHeader: magic(4) + version(2) + msg_type(2) + seq(4) + ts(8) + src(2) + len(2) = 24 bytes
   # HilMapRequest: request_id(4) + ts(8) = 12 bytes
   header = struct.pack('<IHHIqHH', 0x48494C31, 1, 10, 1, int(time.time()*1e6), 2, 12)
   payload = struct.pack('<Iq', 1, int(time.time()*1e6))
   sock.sendto(header + payload, ('127.0.0.1', 5501))
   print('MAP_REQUEST sent to 127.0.0.1:5501')
   try:
       data, addr = sock.recvfrom(65536)
       print(f'Response: {len(data)} bytes from {addr}')
       if len(data) >= 24:
           magic, ver, msg_type = struct.unpack('<IHH', data[:8])
           print(f'  magic=0x{magic:08X} ver={ver} msg_type={msg_type}')
           if msg_type == 1:
               print('  -> GLOBAL_TRAJ received!')
           elif msg_type == 9:
               print('  -> MAP_META received!')
   except socket.timeout:
       print('Timeout: no response (check if map has valid origin + centerline)')
   "
   ```
   - 预期: 收到 `GLOBAL_TRAJ` (msg_type=1) 和/或 `MAP_META` (msg_type=9)
   - 如果超时: 检查地图是否有有效的 `origin` 和 `centerline`

5. **检查状态**: 在 Map Editor 中输入 `:hil status`
   - 预期: 显示 `MapReqServer: 1 requests`

6. **停止**: `:hil stop`
   - 预期: `HiL UDP listener + MapRequestServer stopped`

### 2.3 验证要点

- [ ] `:hil start 5500` 同时启动 HilClient(5500) 和 MapRequestServer(5501)
- [ ] MAP_REQUEST 收到后, Map Editor 回复 GLOBAL_TRAJ + MAP_META
- [ ] `:hil status` 显示请求计数
- [ ] `:hil stop` 同时停止两个服务

## 3. Phase 2: Docker hil_gateway 验证

### 3.1 编译 hil_gateway (在 aw_dev 中)

**[Container: aw_dev]**

```bash
docker exec -it aw_dev bash
source /opt/ros/jazzy/setup.bash
cd /home/aw/ws/autoware
colcon build --packages-select hil_transport hil_gateway --symlink-install
source install/setup.bash
```

**预期:** 编译成功, `install/hil_gateway/lib/hil_gateway/hil_gateway_node` 存在。

### 3.2 单独测试 hil_gateway

**[Container: autoware_sim]** (需要 ROS2 环境)

```bash
docker exec -it autoware_sim bash
# 容器内已设置 CYCLONEDDS_URI=file:///cyclonedds.xml
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 单独启动 gateway (不启动完整 RTK 仿真)
ros2 launch hil_gateway hil_gateway.launch.py
```

**预期:** 节点启动, 输出 `HiL Gateway starting... Target: 172.16.21.112:5500`

### 3.3 通过 rtk_nav.launch.xml 启动 (含 gateway)

**[Container: autoware_sim]**

```bash
docker exec -it autoware_sim bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  launch_rviz:=true \
  enable_hil:=true \
  hil_target_ip:=172.16.21.112 \
  hil_target_port:=5500
```

**预期:** 
- RViz 启动, 地图加载
- `hil_gateway` 节点启动, 输出订阅信息
- 当有 `/planning/trajectory` 发布时, gateway 通过 UDP 发送到 Orin

### 3.4 验证 UDP 发送 (无 Orin 时)

**[Container: autoware_sim]** 用一个简单的 UDP 监听器模拟 Orin:

```bash
# 在 NUC 主机上 (不是容器内)
python3 -c "
import socket, struct
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('0.0.0.0', 5500))
sock.settimeout(30)
print('Listening on 0.0.0.0:5500 for 30s...')
count = 0
while count < 10:
    try:
        data, addr = sock.recvfrom(65536)
        if len(data) >= 24:
            magic, ver, msg_type, seq = struct.unpack('<IHHI', data[:12])
            print(f'[{count}] {len(data)}B from {addr}: magic=0x{magic:08X} msg_type={msg_type} seq={seq}')
            count += 1
    except socket.timeout:
        print('Timeout, no packets received')
        break
"
```

**预期:** 收到来自 Docker 的 UDP 包, msg_type 可能是 1(GLOBAL_TRAJ), 2(LOCAL_PLAN), 4(SPEED_CMD) 等。

### 3.5 验证要点

- [ ] `enable_hil:=true` 时 gateway 节点启动
- [ ] `enable_hil:=false` (默认) 时 gateway 不启动
- [ ] gateway 正确订阅 ROS2 topic 并通过 UDP 发送
- [ ] UDP 包格式正确 (magic=0x48494C31)

## 4. Phase 3: Orin hil_orin 编译与测试

### 4.1 传输源码到 Orin

**[Host]** 将必要的源码复制到 Orin:

```bash
# 在 NUC 上
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
tar czf /tmp/hil_packages.tar.gz hil_core/ hil_transport/ hil_orin/
scp /tmp/hil_packages.tar.gz jetson@172.16.21.112:~/
```

**[Orin]** 解压:

```bash
ssh jetson@172.16.21.112
cd ~
tar xzf hil_packages.tar.gz
```

### 4.2 在 Orin 上编译

**[Orin]**

```bash
cd ~/hil_orin
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

**预期:** 编译成功, 生成 `build/hil_main`。

**如果编译失败:**
- 检查 g++ 版本: `g++ --version` (需要 >= 7.0 支持 C++17)
- 检查 cmake 版本: `cmake --version` (需要 >= 3.16)
- 如果缺少依赖: `sudo apt install cmake g++`

### 4.3 测试 Orin 通信

**[Orin]** 启动 hil_orin (指向 NUC 的 IP):

```bash
# 先确认 NUC 的 IP
# 在 NUC 上: hostname -I | awk '{print $1}'
# 假设 NUC IP 是 172.16.21.x

cd ~/hil_orin/build
./hil_main 172.16.21.x 5500 5500
```

**预期输出:**
```
=== hil_orin: bare-metal HiL program ===
Peer: 172.16.21.x:5500
Local port: 5500
Control freq: 50.0 Hz
Map editor port (for MAP_REQUEST): 5501
[MAP_REQUEST] Sent to 172.16.21.x:5501 request_id=1
Starting main loop...
```

如果 Map Editor 在运行且已加载地图, 应该会收到 `GLOBAL_TRAJ`:
```
[GLOBAL_TRAJ] Received XXXX waypoints, total_length=XXXX m
```

### 4.4 验证要点

- [ ] Orin 编译成功
- [ ] Orin 启动后发送 MAP_REQUEST 到 Map Editor
- [ ] 收到 GLOBAL_TRAJ 后, hil_core 算法开始运行
- [ ] Orin 发送 VEHICLE_STATE 回 NUC

## 5. Phase 4: 端到端联调

### 5.1 启动顺序

1. **[Container: autoware_sim]** 启动 RTK 仿真 + gateway（含镜像输出到 NUC 5502）:
   ```bash
   ros2 launch rtk_demos rtk_nav.launch.xml \
     map_path:=/home/aw/autoware_data/maps/sample-map-planning \
     waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
     launch_rviz:=false enable_hil:=true \
     hil_target_ip:=192.168.100.2 hil_target_port:=5500 \
     hil_mirror_ip:=127.0.0.1 hil_mirror_port:=5502
   ```
   > 容器为 host network，`127.0.0.1` 即 NUC 宿主机；hub 在其他机器时填对应 IP。

2. **[Container: autoware_sim]** 持续发布限速（否则 SPEED_CMD 只发一次）:
   ```bash
   ros2 topic pub --rate 2 /planning/scenario_planning/max_velocity \
     autoware_internal_planning_msgs/msg/VelocityLimit "{max_velocity: 6.0}"
   ```

3. **[Orin]** 启动 hil_orin（带镜像参数）:
   ```bash
   cd ~/hil_orin_deploy
   ./bin/hil_orin 192.168.100.1 5500 5500 192.168.100.1 5502
   #              上位机IP     端口  本地端口  镜像IP        镜像端口
   ```

4. **[Host/NUC]** 启动对比 hub（被动监听 5502）:
   ```bash
   /tmp/hil_compare_hub 5502 60 0.3
   #                       端口  时长s  阈值m
   ```

> 说明：当前验证以 Docker `hil_gateway` 作为地图/指令源（Orin 通过 MAP_REQUEST 向 gateway 5501 要地图），Map Editor 可不启动。若需要 Map Editor 参与，见 Phase 1。

### 5.2 验证数据流

**[Host]** 监控 UDP 流量:

```bash
# 安装 tcpdump (如果未安装)
sudo tcpdump -i any udp port 5500 or udp port 5501 -n
```

**预期:** 看到三方之间的 UDP 包流动。

**[Map Editor]** 检查状态:

在 Map Editor 中输入 `:hil status`
- 预期: 显示接收到的包数、状态数、偏差指标

按 `C` 键切换 Compare 模式显示:
- 预期: 显示参考轨迹 (地图中心线) + 实际轨迹 (车辆状态历史)
- 绿色: 偏差在阈值内
- 红色: 偏差超过阈值
- 垂直短线: 偏差大小可视化

### 5.3 验证要点

- [ ] Map Editor 收到 VEHICLE_STATE, CompareMode 有数据
- [ ] 偏差计算合理 ( lateral RMS < 1m 初始)
- [ ] C 键切换显示正常
- [ ] 轨迹对比可视化正确 (参考 vs 实际)

### 5.4 镜像对比（hil_compare_hub）验证

**[Host/NUC]** 运行 hub 采集 60 秒：

```bash
/tmp/hil_compare_hub 5502 60 0.3
```

**预期输出（实测 2026-12-24）：**

```
========== HIL COMPARE REPORT ==========
GLOBAL_TRAJ received : 12 (from 127.0.0.1)
VEHICLE_STATE recv   : 4933
CONTROL_CMD recv     : 2532
Other msgs           : 120
Reference points     : 12346

-- Lateral deviation (Orin state projected onto Docker reference) --
  samples      : 4730
  mean         : -0.0098 m
  RMS          : 0.2237 m
  max abs      : 1.0780 m
  heading RMS  : 0.0307 rad (1.76 deg)
  heading max  : 0.2384 rad (13.66 deg)
  threshold    : 0.300 m
  RESULT       : PASS

CSV written: /tmp/hil_compare.csv (4933 rows)
```

**判读：**
- `GLOBAL_TRAJ received > 0`：Docker 镜像正常，参考轨迹已收到。
- `VEHICLE_STATE recv` 持续增长：Orin 镜像正常。
- `lat RMS` / `max abs`：横向偏差；`heading RMS/max`：航向偏差。
- 大偏差通常集中在急弯段（弧长约 1815–1852 m，约 108° 转弯），属控制参数问题，非链路问题。
- 结果写入 `/tmp/hil_compare.csv`，可用 Python/MATLAB 离线绘图对比。

**常见异常：**
- `GLOBAL_TRAJ=0`：Docker 未开镜像，或 `hil_mirror_ip` 配置错误。检查 gateway 日志应有 `Comparison mirror enabled: ...`。
- `VEHICLE_STATE=0`：Orin 未带镜像参数启动，或镜像 IP/端口错误。检查 Orin 日志应有 `[MIRROR] mirroring to ...`。
- hub 提前退出：确认未被 shell 会话回收（用 `setsid`/独立终端运行），或改用有限时长参数。

## 6. 故障排查

### 6.1 MapRequestServer 无响应

**症状:** Orin 发送 MAP_REQUEST 后无回复

**排查:**
1. 检查 Map Editor 是否运行 `:hil start 5500`
2. 检查端口 5501 是否监听: `ss -ulnp | grep 5501`
3. 检查地图是否有有效 origin: 在 Map Editor 中查看状态栏
4. 检查防火墙: `sudo ufw status` (应该允许 UDP 5500-5501)

### 6.2 Gateway 无 UDP 输出

**症状:** hil_gateway 启动但无 UDP 包发送

**排查:**
1. 检查 ROS2 topic 是否有数据: `ros2 topic hz /planning/trajectory`
2. 检查 gateway 日志: 应该看到订阅信息
3. 检查网络: Orin 和 NUC 是否在同一网段

### 6.3 Orin 编译失败

**症状:** cmake 或 make 报错

**排查:**
1. 检查 C++ 标准: `g++ -dumpversion` (需要 >= 7.0)
2. 检查依赖: `cmake --version` (需要 >= 3.16)
3. 检查头文件路径: `ls ../hil_core/include/hil_core/`

### 6.4 偏差指标异常

**症状:** lateral RMS 很大 (> 10m) 或 PASS/FAIL 不合理

**排查:**
1. 检查坐标系: Map Editor 使用 ENU, Orin 也应该使用 ENU
2. 检查 origin: 三方必须使用相同的 ENU origin
3. 检查地图一致性: `:map fingerprint` 显示 scene_id 和 checksum

## 7. 下一步

- [ ] Phase 1-2 验证通过后, 进行 Phase 3 (Orin 编译)
- [ ] Phase 3 通过后, 进行 Phase 4 (端到端联调)
- [ ] 记录验证结果, 更新 `docs/hil_phase4_verification_manual.md`
- [ ] 根据验证结果调整算法参数 (如控制频率、速限等)

---

**文档维护:** 每次验证后更新此文档, 记录实际结果和发现的问题。
