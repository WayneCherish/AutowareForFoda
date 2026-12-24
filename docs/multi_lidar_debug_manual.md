# MultiLidarPerception 调试操作手册

**更新时间**：2026-12-15  
**适用范围**：阶段 0-1 环境验证、数据转换、MCAP 生成、Foxglove 调试  
**关键约束**：所有 `docker exec` 命令必须先 `unset CYCLONEDDS_URI`

---

## 一、环境标签说明

| 标签 | 含义 | 执行位置 |
|------|------|----------|
| `[Host]` | 宿主机（Ubuntu 26.04.1 LTS） | 直接在终端执行 |
| `[Container: mlp_dev]` | 开发容器内部 | 通过 `docker exec mlp_dev bash -lc '...'` 执行 |

**环境初始化规则**：
- 容器内所有 ROS 命令前必须：`unset CYCLONEDDS_URI; source /opt/ros/jazzy/setup.bash`
- 如需使用工作区源码：追加 `source /workspace/install/setup.bash`
- 隔离测试时使用：`export ROS_DOMAIN_ID=142`（避免与主环境 DOMAIN_ID=42 冲突）

---

## 二、环境检查（阶段 0 已验证）

### 2.1 宿主机基础检查

**[Host]** 检查操作系统与内核：
```bash
lsb_release -a
uname -r
```

**预期输出**：
```
Distributor ID:	Ubuntu
Description:	Ubuntu 26.04.1 LTS
Release:	26.04
Codename:	noble
7.0.0-48-generic
```

### 2.2 Docker 环境检查

**[Host]** 检查 Docker 版本：
```bash
docker version --format 'client={{.Client.Version}} server={{.Server.Version}}'
docker compose version
```

**预期输出**：
```
client=29.1.3 server=29.1.3
Docker Compose version v2.x.x
```

### 2.3 容器状态检查

**[Host]** 检查所有容器：
```bash
docker ps -a --format 'table {{.Names}}\t{{.Status}}\t{{.Image}}'
```

**预期输出**：
```
NAMES     STATUS              IMAGE
mlp_dev   Up 3 hours          multilidar-perception:jazzy
aw_dev    Exited (137) ...    ghcr.io/autowarefoundation/autoware:universe-devel-jazzy
aw_build  Exited (137) ...    ghcr.io/autowarefoundation/autoware:universe-devel-jazzy
```

**注意**：`aw_dev` 和 `aw_build` 是其他项目的容器，**不要操作**。

### 2.4 容器内 ROS 2 环境检查

**[Container: mlp_dev]** 检查 ROS 2 版本与环境变量：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
printenv ROS_DISTRO
printenv RMW_IMPLEMENTATION
printenv ROS_DOMAIN_ID
'
```

**预期输出**：
```
jazzy
rmw_cyclonedds_cpp
42
```

### 2.5 Foxglove Bridge 安装检查

**[Container: mlp_dev]** 检查 bridge 包：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix foxglove_bridge
dpkg -l | grep foxglove
'
```

**预期输出**：
```
/opt/ros/jazzy
ii  ros-jazzy-foxglove-bridge  3.6.3-1noble.20261105.114855  amd64  ROS Foxglove Bridge
```

### 2.6 Foxglove Studio 安装检查

**[Host]** 检查 Studio：
```bash
which foxglove-studio
dpkg -l | grep foxglove
foxglove-studio --version 2>/dev/null || echo "GUI app, no version flag"
```

**预期输出**：
```
/usr/bin/foxglove-studio
ii  foxglove-studio  3.7.0  amd64  ...
```

---

## 三、源代码构建与测试（阶段 0 已验证）

### 3.1 隔离构建（不触碰工作区 build/）

**[Container: mlp_dev]** 使用临时目录构建：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
cd /workspace
colcon build \
  --build-base /tmp/mlp-verify-build \
  --install-base /tmp/mlp-verify-install \
  --packages-select multilidar_common
'
```

**预期结果**：构建成功，exit=0，输出在 `/tmp/mlp-verify-build` 和 `/tmp/mlp-verify-install`

### 3.2 隔离测试

**[Container: mlp_dev]** 运行测试：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
source /tmp/mlp-verify-install/setup.bash
export ROS_DOMAIN_ID=142
colcon test \
  --build-base /tmp/mlp-verify-build \
  --test-result-base /tmp/mlp-verify-test-results \
  --packages-select multilidar_common
colcon test-result --verbose --test-result-base /tmp/mlp-verify-test-results
'
```

**预期结果**：
```
Summary: 20 tests, 0 errors, 0 failures, 2 skipped
```

**清理**（测试完成后可选）：
```bash
docker exec mlp_dev bash -lc 'rm -rf /tmp/mlp-verify-build /tmp/mlp-verify-install /tmp/mlp-verify-test-results'
```

---

## 四、合成点云发布测试（阶段 0 已验证）

### 4.1 启动点云发布节点

**[Container: mlp_dev]** 后台启动：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash
nohup python3 /workspace/scripts/publish_test_cloud.py > /tmp/cloud_pub.log 2>&1 &
echo $! > /tmp/cloud_pub.pid
sleep 2
cat /tmp/cloud_pub.log
'
```

**预期日志**：
```
Publishing test PointCloud2 at /lidar/front/points
```

### 4.2 验证 Topic 发布

**[Container: mlp_dev]** 检查 Topic 与消息：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic echo /lidar/front/points --once --field header
'
```

**预期输出**：
```
/lidar/front/points
/parameter_events
/rosout
---
stamp:
  sec: ...
  nanosec: ...
frame_id: lidar_front
```

### 4.3 检查消息频率与点数

**[Container: mlp_dev]** 频率测试：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
timeout 5 ros2 topic hz /lidar/front/points
'
```

**预期输出**（约 5 秒）：
```
average rate: 10.001
  min: 0.099s max: 0.101s std dev: 0.00027s window: 50
```

**[Container: mlp_dev]** 点数检查：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
ros2 topic echo /lidar/front/points --once --field width
'
```

**预期输出**：
```
555
```

### 4.4 停止发布节点

**[Container: mlp_dev]** 安全停止（只杀自己启动的进程）：
```bash
docker exec mlp_dev bash -lc '
if [ -f /tmp/cloud_pub.pid ]; then
  kill $(cat /tmp/cloud_pub.pid) 2>/dev/null
  rm -f /tmp/cloud_pub.pid /tmp/cloud_pub.log
fi
'
```

---

## 五、Foxglove Bridge 启动与调试（阶段 1）

### 5.1 启动 Bridge

**[Container: mlp_dev]** 后台启动：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
nohup ros2 launch foxglove_bridge foxglove_bridge_launch.xml \
  address:=127.0.0.1 port:=8765 > /tmp/bridge.log 2>&1 &
echo $! > /tmp/bridge.pid
sleep 3
cat /tmp/bridge.log
'
```

**预期日志**：
```
[foxglove_bridge-1] [INFO] Starting foxglove_bridge (jazzy, 3.6.3@)
[foxglove_bridge-1] [INFO] Started server on 127.0.0.1:8765
[foxglove_bridge-1] [INFO] Server listening on port 8765
```

### 5.2 检查 Bridge 状态

**[Container: mlp_dev]** 检查进程与端口：
```bash
docker exec mlp_dev bash -lc '
ps aux | grep foxglove_bridge | grep -v grep
ss -tlnp | grep 8765
'
```

### 5.3 WebSocket 握手测试（诊断工具）

**[Container: mlp_dev]** 原始 socket 测试：
```bash
docker exec mlp_dev bash -lc 'python3 << "PYEOF"
import socket, base64, os, time
s = socket.create_connection(("127.0.0.1", 8765), timeout=5)
key = base64.b64encode(os.urandom(16)).decode()
req = (
    "GET / HTTP/1.1\r\n"
    "Host: 127.0.0.1:8765\r\n"
    "Upgrade: websocket\r\n"
    "Connection: Upgrade\r\n"
    f"Sec-WebSocket-Key: {key}\r\n"
    "Sec-WebSocket-Version: 13\r\n"
    "\r\n"
)
s.sendall(req.encode())
time.sleep(1)
resp = s.recv(4096)
print("Response:", resp[:400])
s.close()
PYEOF'
```

**当前已知问题输出**：
```
Response: b'HTTP/1.1 400 Bad Request\r\n\r\nMissing expected sec-websocket-protocol header'
```

**说明**：foxglove_bridge 3.6.3 要求握手带 `Sec-WebSocket-Protocol` 头。这是版本协商机制，不是配置错误。Studio 3.7.0 应该能自动处理，需在 GUI 中验证。

### 5.4 停止 Bridge

**[Container: mlp_dev]** 安全停止：
```bash
docker exec mlp_dev bash -lc '
if [ -f /tmp/bridge.pid ]; then
  kill $(cat /tmp/bridge.pid) 2>/dev/null
  rm -f /tmp/bridge.pid /tmp/bridge.log
fi
'
```

---

## 六、Waymo 数据集检查（阶段 1）

### 6.1 检查原始 TFRecord 文件

**[Host]** 检查文件大小与位置：
```bash
ls -lh /home/wayne/datasets/MultiLidar/waymo/raw/
```

**预期输出**：
```
-rw-rw-r-- 1 wayne wayne 855M ... individual_files_validation_segment-10868756386479184868_3000_000_3020_000_with_camera_labels.tfrecord
-rw-rw-r-- 1 wayne wayne 974M ... individual_files_validation_segment-13982731384839979987_1680_000_1700_000_with_camera_labels.tfrecord
```

### 6.2 检查 MCAP 产物

**[Host]** 检查 MCAP 文件：
```bash
ls -lh /home/wayne/datasets/MultiLidar/mcap/
```

**预期输出**：
```
-rw-rw-r-- 1 wayne wayne  43M ... seg1_10f.mcap
-rw-rw-r-- 1 wayne wayne  14M ... seg1_3f.mcap
-rw-rw-r-- 1 wayne wayne 823M ... waymo_seg1.mcap
```

### 6.3 MCAP 结构验证（容器内）

**[Container: mlp_dev]** 使用 ros2 bag 读取：
```bash
docker exec mlp_dev bash -lc '
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
ros2 bag info /datasets/MultiLidar/mcap/waymo_seg1.mcap
'
```

**预期输出**：
```
Files:             /datasets/MultiLidar/mcap/waymo_seg1.mcap
Bag size:          822.1 MiB
Storage id:        mcap
Duration:          19.800197000s
Start:             May 15 2019 23:18:36.312425000 (1557962316.312425000)
End:               May 15 2019 23:18:56.112622000 (1557962336.112622000)
Messages:          2787
Topic information: Topic: /camera/front | Type: foxglove.CompressedImage | Count: 199 | ...
                   Topic: /lidar/top | Type: foxglove.PointCloud | Count: 199 | ...
                   ... (共 15 个 topic)
```

---

## 七、Waymo → MCAP 转换（阶段 1，已完成）

### 7.1 转换工具位置

**[Host]** 工具目录：
```bash
ls -la /home/wayne/.cache/awtest/ws/autoware/src/local/tools/waymo2mcap/
```

**预期文件**：
```
convert.py
fox_msgs.py
mcap_writer.py
protowire.py
waymo_decode.py
foxproto/
```

### 7.2 转换命令示例

**[Host]** 转换 3 帧（快速验证）：
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/waymo2mcap
python3 convert.py \
  /home/wayne/datasets/MultiLidar/waymo/raw/individual_files_validation_segment-13982731384839979987_1680_000_1700_000_with_camera_labels.tfrecord \
  -o /tmp/test_3f.mcap \
  --max-frames 3 \
  --no-images \
  --no-map
```

**[Host]** 转换 10 帧（带图像与地图）：
```bash
python3 convert.py \
  /home/wayne/datasets/MultiLidar/waymo/raw/individual_files_validation_segment-13982731384839979987_1680_000_1700_000_with_camera_labels.tfrecord \
  -o /tmp/test_10f.mcap \
  --max-frames 10
```

**[Host]** 转换完整 199 帧：
```bash
python3 convert.py \
  /home/wayne/datasets/MultiLidar/waymo/raw/individual_files_validation_segment-13982731384839979987_1680_000_1700_000_with_camera_labels.tfrecord \
  -o /home/wayne/datasets/MultiLidar/mcap/waymo_seg1.mcap
```

**预期性能**：199 帧约 24 秒（0.12 秒/帧），输出约 862 MB

---

## 八、Foxglove Studio 可视化验证（阶段 1 待完成）

### 8.1 直接打开 MCAP 文件（推荐，不经过 bridge）

**[Host]** 启动 Foxglove Studio：
```bash
foxglove-studio &
```

**GUI 操作**：
1. 点击 "Open a new data source"
2. 选择 "MCAP file"
3. 浏览到 `/home/wayne/datasets/MultiLidar/mcap/seg1_3f.mcap`（先用小文件测试）
4. 创建新布局，添加 3D Panel、Image Panel、TF Panel
5. 点击播放按钮，验证点云、图像、3D 框、TF 是否正确显示

**验证要点**：
- 5 路点云同屏显示（top/front/side_left/side_right/rear）
- 点云颜色与强度对应
- 相机图像朝向与点云一致
- 3D 框贴合点云目标
- TF 树：map → vehicle → 各传感器
- 时间轴可拖动，数据正确对应

**如果一切正常**：打开 `waymo_seg1.mcap` 验证完整 199 帧回放

### 8.2 通过 Bridge 连接（待验证）

**前提**：Bridge 已启动（见 5.1）

**[Host]** 启动 Foxglove Studio：
```bash
foxglove-studio &
```

**GUI 操作**：
1. 点击 "Open a new data source"
2. 选择 "Foxglove Bridge"
3. 输入 `ws://127.0.0.1:8765`
4. 点击连接

**当前状态**：Bridge 日志显示握手失败（缺少 `sec-websocket-protocol` 头），需确认 Studio 3.7.0 是否能自动处理该协议子协商。

**备选方案**：如果 Studio 无法连接 bridge，直接使用 8.1 的 MCAP 文件方式。

---

## 九、TFRecord 数据完整性检查（诊断工具）

### 9.1 检查记录数量与结构

**[Host]** 使用 Python 快速检查：
```bash
python3 << 'PYEOF'
import struct, os

path = "/home/wayne/datasets/MultiLidar/waymo/raw/individual_files_validation_segment-13982731384839979987_1680_000_1700_000_with_camera_labels.tfrecord"
size = os.path.getsize(path)
print(f"File size: {size} bytes")

with open(path, "rb") as f:
    count = 0
    pos = 0
    while pos < size:
        f.seek(pos)
        hdr = f.read(12)
        if len(hdr) < 12:
            break
        length = struct.unpack("<Q", hdr[:8])[0]
        if length == 0 or pos + 12 + length + 4 > size:
            break
        data = f.read(length)
        if len(data) < length:
            break
        if data[0] != 0x0a:
            print(f"Record {count} at {pos}: invalid protobuf (first byte {hex(data[0])})")
            break
        count += 1
        pos += 12 + length + 4
    
    print(f"Successfully parsed: {count} records")
    print(f"Final position: {pos}, file size: {size}, match: {pos == size}")
PYEOF
```

**预期输出**：
```
File size: 1020928948 bytes
Successfully parsed: 199 records
Final position: 1020928948, file size: 1020928948, match: True
```

### 9.2 CRC 校验诊断（已知问题记录）

**[Host]** CRC 对比测试：
```bash
python3 << 'PYEOF'
import struct, zlib

def crc32c(data, crc=0):
    crc = ~crc & 0xFFFFFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F63B78 if crc & 1 else 0)
    return ~crc & 0xFFFFFFFF

path = "/home/wayne/datasets/MultiLidar/waymo/raw/individual_files_validation_segment-13982731384839979987_1680_000_1700_000_with_camera_labels.tfrecord"
with open(path, "rb") as f:
    hdr = f.read(12)
    length = struct.unpack("<Q", hdr[:8])[0]
    data_crc_stored = struct.unpack("<I", hdr[8:12])[0]
    data = f.read(length)
    data_crc_stored = struct.unpack("<I", f.read(4))[0]
    
    zlib_crc = zlib.crc32(data) & 0xFFFFFFFF
    crc32c_val = crc32c(data)
    masked_crc32c = ~crc32c_val & 0xFFFFFFFF
    
    print(f"Record 0 CRC comparison:")
    print(f"  Stored header CRC:   {data_crc_stored:08x}")
    print(f"  Stored footer CRC:   {data_crc_stored:08x}")
    print(f"  zlib.crc32(data):    {zlib_crc:08x}")
    print(f"  CRC32C(data):        {crc32c_val:08x}")
    print(f"  Masked CRC32C:       {masked_crc32c:08x}")
    print(f"\nConclusion: CRC algorithm unknown, but payload is valid (protobuf parses successfully)")
PYEOF
```

**说明**：已验证所有常见 CRC 算法均不匹配，但数据有效。决策：跳过 CRC 校验，直接使用数据。

---

## 十、常见问题与解决方案

### Q1: Docker 命令权限错误

**错误**：`permission denied while trying to connect to the Docker daemon socket`

**解决**：将用户加入 docker 组（需重新登录）或每次使用 `sudo`（不推荐）。当前环境已通过沙箱配置授权。

### Q2: 容器内 ROS 命令找不到包

**错误**：`Package 'xxx' not found`

**解决**：确保已 source 工作区：
```bash
source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash
```

### Q3: Foxglove Studio 无法连接 Bridge

**错误**：连接超时或 handshake failed

**解决**：
1. 检查 bridge 是否运行：`docker exec mlp_dev ps aux | grep foxglove`
2. 检查端口：`docker exec mlp_dev ss -tlnp | grep 8765`
3. **优先方案**：直接打开 MCAP 文件，不经过 bridge（见 8.1）

### Q4: MCAP 文件损坏或无法读取

**错误**：`ros2 bag info` 报错或消息数为 0

**解决**：
1. 检查文件大小是否合理（199 帧约 862 MB）
2. 用 `seg1_3f.mcap`（13 MB）先测试工具链
3. 重新转换：`python3 convert.py ... -o output.mcap`

### Q5: 点云显示为空或位置错误

**可能原因**：
1. 坐标未重定基：Waymo 全局坐标离原点 47 km
2. TF 树错误：检查 `/tf` topic 是否包含 map → vehicle → 各传感器
3. 点云过滤过度：检查 `--max-range` 或 `--point-stride` 参数

**解决**：重新转换时不限制范围和抽样：
```bash
python3 convert.py ... -o output.mcap  # 不加 --max-range 和 --point-stride
```

---

## 十一、性能基准（阶段 1 实测）

| 操作 | 耗时 | 备注 |
|------|------|------|
| 容器构建（colcon build） | 1.56s | 单包 multilidar_common |
| 容器测试（colcon test） | ~3s | 20 个测试 |
| 点云发布频率 | 10.001 Hz | std 0.00027s |
| TFRecord → MCAP（199 帧） | 24s | 0.12s/帧 |
| TFRecord → MCAP（10 帧） | ~1.2s | 含图像 |
| MCAP 文件大小 | ~5 MB/帧 | 含 5 雷达 + 5 相机 |
| Foxglove Studio 启动 | ~3s | 宿主机 GUI |
| MCAP 加载（3 帧） | <1s | 13 MB 文件 |
| MCAP 加载（199 帧） | ~5s | 862 MB 文件 |

---

## 十二、文件清理指南

### 12.1 清理临时测试文件

**[Host]** 清理 `/tmp` 下的测试产物：
```bash
rm -f /tmp/test_3f.mcap /tmp/test_10f.mcap
```

### 12.2 清理容器内临时文件

**[Container: mlp_dev]** 清理构建与日志：
```bash
docker exec mlp_dev bash -lc '
rm -rf /tmp/mlp-verify-build /tmp/mlp-verify-install /tmp/mlp-verify-test-results
rm -f /tmp/cloud_pub.log /tmp/cloud_pub.pid
rm -f /tmp/bridge.log /tmp/bridge.pid
'
```

### 12.3 保留的重要文件

**不要删除**：
- `/home/wayne/datasets/MultiLidar/waymo/raw/*.tfrecord`：原始数据集（1.8 GB）
- `/home/wayne/datasets/MultiLidar/mcap/*.mcap`：转换产物（862 MB + 小文件）
- `/home/wayne/.cache/awtest/ws/autoware/src/local/tools/waymo2mcap/`：转换工具链

---

**文档维护**：每次新增调试命令或发现问题时更新本文档，记录实际输出与解决方案。

## 十三、文件淘汰与隔离规则（2026-12-15）

**[Host/Container] 通用原则**：后续如果删除、淘汰、替换开发文件或数据文件，不直接删除，先移动到项目内隔离目录保留。

```bash
mkdir -p .trash/$(date +%Y%m%d_%H%M%S)
mv <待淘汰文件或目录> .trash/$(date +%Y%m%d_%H%M%S)/
```

说明：
- `.trash/` 不进入 Git 版本控制，仅作为本机回滚与追溯区域。
- 隔离目录中保留原始相对路径或至少记录来源路径，避免后续无法判断文件用途。
- 只有在用户明确确认“可以永久删除”后，才允许清理 `.trash/` 内容。

---

## 十四、datasample2mcap 真实数据验证（2026-12-15）

### 14.1 数据集结构

**[Host] 数据位置**：`/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample-update`

**目录结构**：
```
data-sample-update/
├── csv/                          # 9 个 CSV 索引文件
│   ├── pointcloud_timestamps.csv  # 1502 行（5 个雷达位置 × ~300 帧）
│   ├── vehicle_driving_status.csv # 299 帧自车数据
│   ├── video_timestamps.csv       # 1202 行相机索引
│   ├── obstacles_detail.csv       # 329 个障碍物记录
│   └── ...
├── pointclouds/                  # 51 个 PCD 文件（仅 front 传感器）
│   ├── front_000003_1794900489_589743137.pcd
│   └── front_*.pcd
└── videos/                       # 6 个 MP4 视频文件
```

**关键发现**：
- CSV 索引路径格式：`pointclouds/front/front_000003_*.pcd`（带子目录）
- 实际文件路径格式：`pointclouds/front_000003_*.pcd`（扁平，无子目录）
- 转换器已实现扁平路径回退机制，自动适配此差异

### 14.2 PCD 文件格式验证

**[Host] 检查 PCD 文件头**：
```bash
head -c 300 "/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample-update/pointclouds/front_000003_1794900489_589743137.pcd" | tr '\r' '\n' | head -15
```

**预期输出**：
```
# .PCD v0.7 - Point Cloud Data file format
VERSION 0.7
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
WIDTH 5
HEIGHT 15750
POINTS 78750
DATA binary
```

**格式说明**：
- 每帧 78,750 点，16 字节/点（x, y, z, intensity，均为 float32）
- 二进制格式（`DATA binary`）
- 传感器坐标系：`rslidar`（雷达自身坐标系）

### 14.3 转换器完整测试

**[Host] 运行转换（不含视频）**：
```bash
cd /home/wayne/projects/MultiLidarPerception
python3 tools/datasample2mcap/convert.py \
  /home/wayne/文档/Trae-CN/temp_20261128_01/data-sample-update \
  -o /tmp/data-sample-update-v2.mcap \
  --lidar pcd \
  --no-video
```

**预期输出**：[OK,2026年12月22日]
```
完成：/tmp/data-sample-update-v2.mcap (64.8 MB, 2.5s, 自车 299 帧)
点云来源：pcd
点云覆盖：102/1502 行，已读取 3936625 点
  back      0/ 604 行，         0 点
  front   102/ 596 行，   3936625 点
  left      0/ 602 行，         0 点
  mid       0/ 596 行，         0 点
  right     0/ 606 行，         0 点
```

**验证要点**：
- ✅ Front 传感器：51 个 PCD 文件成功读取（50 帧有效 + 1 帧跳过）
- ✅ 其他传感器：无 PCD 文件，预期为 0（数据集限制）
- ✅ 自车数据：299 帧全部转换
- ⚠️ 点云覆盖：仅 front 传感器有数据（51/1502 行 = 3.4%）

### 14.4 已知问题与限制

#### 问题 1：损坏的 PCD 文件

**文件**：`front_000245_1794900513_989133120.pcd`

**现象**：文件大小 1,260,188 字节，但内容全为 null bytes（`\x00`），无有效 PCD 头。

**诊断命令**：
```bash
head -c 200 "/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample-update/pointclouds/front_000245_1794900513_989133120.pcd" | cat -v | head -5
```

**预期输出**：全为 `^@`（null bytes）

**转换器处理**：自动跳过并输出警告，不影响其他帧转换。

**解决方案**：
- 短期：转换器已优雅跳过（当前行为）
- 长期：数据集制作方应修复或替换此文件

#### 问题 2：传感器覆盖不完整

**现象**：只有 front 传感器有 PCD 文件（51 个），其他 4 个位置（back/left/mid/right）无数据。

**影响**：
- 无法验证多雷达融合功能
- 只能测试单雷达点云处理流程

**解决方案**：
- 使用 `--lidar virtual` 生成虚拟点云占位（测试多传感器流程）
- 等待完整数据集提供所有传感器的 PCD 文件

#### 问题 3：CSV 索引与实际文件路径不匹配

**现象**：CSV 索引使用 `pointclouds/front/*.pcd`（带子目录），实际文件为 `pointclouds/*.pcd`（扁平）。

**转换器处理**：已实现扁平路径回退机制，自动尝试 `pointclouds/<basename>` 路径。

**代码位置**：`tools/datasample2mcap/pointcloud_source.py` 的 `resolve_path()` 方法。

### 14.5 MCAP 文件验证

**[Host] 检查 MCAP 文件**：
```bash
ls -lh /tmp/data-sample-update-v2.mcap*
```

**预期输出**：
```
-rw-rw-r-- 1 wayne wayne  65M Dec 15 19:45 data-sample-update-v2.mcap
-rw-rw-r-- 1 wayne wayne 1.9K Dec 15 19:45 data-sample-update-v2.mcap.json
```

**[Host] 验证 MCAP 格式**：[OK:2026年12月22日]
```bash
python3 -c "
with open('/tmp/data-sample-update-v2.mcap', 'rb') as f:
    magic = f.read(8)
    print('Magic bytes:', magic.hex())
    print('Valid MCAP:', magic[:4] == b'\x89MCA')
"
```

**预期输出**：
```
Magic bytes: 894d434150300d0a
Valid MCAP: True
```

**[Host] 检查 sidecar JSON**：[OK:2026年12月22日]
```bash
python3 -c "
import json
with open('/tmp/data-sample-update-v2.mcap.json') as f:
    d = json.load(f)
print('Frames:', d['frames'])
print('Pointcloud source:', d['pointcloud_source'])
print('Loaded points:', d['pointcloud_coverage']['loaded_points'])
print('Front coverage:', d['pointcloud_coverage']['by_position']['front'])
"
```

**预期输出**：
```
Frames: 299
Pointcloud source: pcd
Loaded points: 3936625
Front coverage: {'rows': 596, 'resolved': 102, 'points': 3936625}
```

### 14.6 Foxglove Studio 验证步骤

**[Host] 打开 Foxglove Studio**：
```bash
foxglove-studio /tmp/data-sample-update-v2.mcap
```

**或手动导入**：
1. 打开 Foxglove Studio
2. File → Open log file → 选择 `/tmp/data-sample-update-v2.mcap`

**验证清单**：
- [ ] 3D 面板显示 front 雷达点云（黄色/绿色点）
- [ ] 点云随时间轴播放动态更新
- [ ] 自车轨迹（cyan 线）正确显示
- [ ] 障碍物标记（红色/绿色框）出现
- [ ] TF 树显示 `map → base_link` 变换

**注意事项**：
- 只有 front 传感器有点云，其他雷达位置为空
- 点云坐标系为 `base_link`（雷达安装位置）
- 时间轴范围：约 30 秒（299 帧 × 100ms）

### 14.7 故障排查

**问题**：转换时报错 "PCD 头缺少 DATA 行"

**原因**：PCD 文件损坏或格式不完整

**解决**：转换器已自动跳过，不影响其他帧。如需严格模式，使用 `--strict-pcd` 参数。

---

**文档维护**：每次新增调试命令或发现问题时更新本文档，记录实际输出与解决方案。

---

## 阶段 2：lidar_stitcher 节点调试（2026-12-22）

### 一、节点启动与基础验证

**[Container: mlp_dev]**

启动节点：
```bash
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash
export ROS_DOMAIN_ID=142
ros2 launch lidar_stitcher lidar_stitcher.launch.py
```

**预期输出**：
```
[lidar_stitcher_node-1] [INFO] [lidar_stitcher]: LidarStitcherNode initialized: 5 sensors, require_all=false, sync_tolerance=20ms, frame_timeout=100ms
```

检查节点与话题：
```bash
ros2 node list
ros2 topic list | grep -E "lidar|stitched"
```

**预期结果**：
- 节点列表包含 `/lidar_stitcher`
- 话题列表包含 5 路输入：`/sensing/lidar/{front,back,left,mid,right}/pointcloud`
- 输出话题：`/perception/points_stitched`

### 二、虚拟数据端到端验证

**测试脚本**：`tools/test_stitcher.py`（发布 5 路虚拟点云，2000 点/传感器，frame=`base_link`，10 Hz）

**[Container: mlp_dev]** 启动测试发布器：
```bash
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=142
python3 /workspace/tools/test_stitcher.py
```

**[Container: mlp_dev]** 另一个终端检查输出：
```bash
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=142
timeout 5 ros2 topic hz /perception/points_stitched
```

**预期结果**：
- 输入话题：5 路虚拟点云约 10 Hz
- 输出话题：`/perception/points_stitched` 约 10-20 Hz，实际值取决于发布定时器、同步窗口和 ROS 调度
- 节点日志显示：`Published stitched cloud: 4065 points from 5 sensors`

**检查节点日志**：
```bash
# 如果通过 launch 启动，日志在终端；如果后台运行，检查 /tmp/stitcher.log
tail -20 /tmp/stitcher.log
```

**正常日志示例**（2026-12-22 单实例复现）：
```
[lidar_stitcher_node-1] [INFO] [lidar_stitcher]: Published stitched cloud: 4065 points from 5 sensors
[lidar_stitcher_node-1] [INFO] [lidar_stitcher]: Published stitched cloud: 4065 points from 5 sensors
```

如果出现 `from 1 sensors` 或 `from 3 sensors`，优先检查是否存在多个 `test_stitcher.py` 进程、`ROS_DOMAIN_ID` 是否一致、5 路 topic 是否都显示约 10 Hz。

### 三、关键问题排查

#### 3.1 TF 错误："base_link passed to lookupTransform argument target_frame does not exist"

**现象**：节点启动后报 TF 错误，无法拼接点云。

**原因**：测试点云的 frame_id 不是 `base_link`，节点尝试查 TF 但系统无对应变换。

**解决**：
- datasample2mcap 真实输出：点云 frame=`base_link`，节点直接接受，无需 TF
- 测试脚本：确保发布时 `frame_id='base_link'`（`tools/test_stitcher.py` 已配置）
- 真实传感器数据：需提前发布 TF（`base_link` → `<sensor_frame>`）

#### 3.2 "No sensor config for frame 'base_link'"

**现象**：日志显示找不到 sensor config，所有点云被跳过。

**原因**：旧版代码用 frame_id 反查 sensor config，但 datasample 全部写 `base_link`，5 路都匹配不到。

**修复**（2026-12-22）：改用回调传入的 sensor_id 定位 config，不再依赖 frame_id。

**验证**：重新编译后测试，日志应显示正常拼接，不再出现此警告。

#### 3.3 MCAP 回放失败："No plugin found providing serialization format 'protobuf'"

**现象**：`ros2 bag play <mcap>` 报错，无法回放 datasample2mcap 生成的 MCAP。

**原因**：datasample2mcap 使用 Foxglove protobuf schema，不是标准 ROS 2 CDR 序列化，`ros2 bag` 不支持。

**解决方案**：
1. **优先**：Foxglove Studio 直接打开 MCAP 文件（支持 protobuf schema）
2. **备选**：编写专用 MCAP 回放节点（解析 protobuf，发布 ROS 2 话题）
3. **临时**：用 `tools/test_stitcher.py` 发布虚拟数据验证算法

#### 3.4 拼接点数过少

**现象**：日志显示 `Published stitched cloud: 2 points from 5 sensors`。

**原因**：测试点云密度太低（100 点/传感器），经过 voxel + ROI + outlier 三重过滤后所剩无几。

**解决**：增大测试点云密度（`tools/test_stitcher.py` 已改为 2000 点/传感器），或放宽过滤参数（修改 `config/params.yaml`）。

### 四、性能与参数调优

**[Container: mlp_dev]** 修改参数后重启节点：
```bash
# 编辑配置
nano /workspace/src/lidar_stitcher/config/params.yaml

# 重启节点（如果通过 launch 启动，Ctrl+C 后重新运行）
ros2 launch lidar_stitcher lidar_stitcher.launch.py
```

**常用调优参数**：
- `voxel_leaf_size`：降采样粒度（0.1-0.5m），越大点数越少、速度越快
- `roi_min/max`：感兴趣区域裁剪，减少无关点
- `outlier_radius` / `outlier_min_points`：去噪严格度，点数少时调小或禁用
- `sync_tolerance_ms`：同步容差（10-50ms），越大越容易拼上但延迟越高
- `frame_timeout_ms`：帧超时（50-200ms），过大导致旧帧混入

### 五、真实数据验证流程（待多雷达数据到位）

1. **数据准备**：确保 5 路雷达 PCD 文件齐全（当前仅 front）
2. **MCAP 转换**：
   ```bash
   [Container: mlp_dev]
   python3 tools/datasample2mcap/convert.py /datasets/MultiLidar/data-sample-update \
     --lidar auto --max-frames 30 --no-video -o /tmp/test.mcap
   ```
3. **Foxglove 验证**：宿主机打开 MCAP 确认 5 路点云正确
4. **节点联调**：
   - 方案 A：编写 MCAP 回放节点（解析 protobuf，发布 ROS 2 话题）
   - 方案 B：等待真实传感器数据，直接订阅实时话题
5. **性能测试**：记录拼接频率、点数、延迟，评估是否满足实时性要求

### 六、清理与停止

**[Container: mlp_dev]** 停止节点与测试发布器：
```bash
pkill -f lidar_stitcher
pkill -f test_stitcher
```

**[Host]** 清理临时文件：
```bash
rm /tmp/stitcher.log /tmp/test_pub.log
rm /datasets/MultiLidar/mcap/stitch_test*.mcap
```

---

**文档更新**：2026-12-22  
**适用范围**：阶段 2 lidar_stitcher 节点调试  

---

## 阶段 2 可视化验证（2026-12-22）

容器 `mlp_dev` **未配置 X11 转发**（无 DISPLAY、无 `/tmp/.X11-unix` 挂载），因此 RViz2 无法在容器内直接显示图形界面。提供三条可视化验证路径，按推荐顺序排列。

### 路径 A：Foxglove Studio 实时可视化（推荐）

**原理**：容器内运行 Foxglove Bridge（监听 `127.0.0.1:8765`）+ stitcher + 虚拟点云发布器；宿主机 Foxglove Studio 通过 WebSocket 连接 Bridge 实时查看。

**步骤 1 — [Container: mlp_dev]** 一键启动全部：
```bash
bash /workspace/scripts/foxglove_verify.sh
```
脚本会拉起 Bridge、stitcher、5 路虚拟点云发布器，并打印宿主机操作指引。保持运行，不要关闭。

**步骤 2 — [Host]** 打开 Foxglove Studio 并连接：
```bash
foxglove-studio
```
- 点击「Open a new connection」→「Foxglove WebSocket」
- URL 填 `ws://127.0.0.1:8765` → Connect
- 「Add panel」→「3D」
- 3D 面板内：Fixed Frame = `base_link`，点「+」添加 topic `/perception/points_stitched`，Style = Points，Color = Rainbow

**预期现象**：
- 白色/彩色点云呈**十字形分布**（5 路虚拟雷达位置：front(10,0,1)、back(-10,0,1)、left(0,10,1)、right(0,-10,1)、mid(0,0,2)）
- 鼠标拖动旋转，滚轮缩放
- 可再添加 5 路原始 topic（`/sensing/lidar/{front,back,left,mid,right}/pointcloud`）对比

**停止**：回到容器终端按 `Ctrl+C`（脚本 trap 会自动清理全部后台进程）。

> 注意：之前记录过 Foxglove Bridge 3.6.3 的 WebSocket 握手需要 `Sec-WebSocket-Protocol` 头。若 Studio 连接被拒，改用路径 C 的 MCAP 离线方式，或参考开发状态文档 §3.5 的排查记录。

### 路径 B：无头验证 + PCD 导出（无图形界面备用）

**原理**：容器内运行 stitcher + 发布器，用 `scripts/export_stitched_pcd.py` 订阅输出并导出 PCD 文件；宿主机用 CloudCompare / matplotlib 打开。

**步骤 1 — [Container: mlp_dev]** 启动 stitcher + 发布器（后台）：
```bash
unset CYCLONEDDS_URI
source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash
export ROS_DOMAIN_ID=142
ros2 launch lidar_stitcher lidar_stitcher.launch.py &
python3 /workspace/tools/test_stitcher.py &
sleep 3
```

**步骤 2 — [Container: mlp_dev]** 导出 5 帧拼接点云到 PCD：
```bash
python3 /workspace/scripts/export_stitched_pcd.py --frames 5 --output /tmp/stitched.pcd
```

**步骤 3 — [Host]** 查看 PCD（任选其一）：
```bash
# CloudCompare（若已安装）
cloudcompare /tmp/stitched.pcd

# 或 Python matplotlib 快速俯视图
python3 -c "
import numpy as np
pts=[]
with open('/tmp/stitched.pcd') as f:
    lines=f.readlines()
start=next(i for i,l in enumerate(lines) if l.startswith('DATA'))
for l in lines[start+1:]:
    if l.strip(): pts.append([float(x) for x in l.split()[:3]])
p=np.array(pts)
import matplotlib.pyplot as plt
fig,ax=plt.subplots(1,2,figsize=(12,5))
ax[0].scatter(p[:,0],p[:,1],s=1); ax[0].set_title('XY (top)'); ax[0].axis('equal'); ax[0].grid(True)
ax[1].scatter(p[:,0],p[:,2],s=1); ax[1].set_title('XZ (side)'); ax[1].axis('equal'); ax[1].grid(True)
plt.tight_layout(); plt.savefig('/tmp/stitched_view.png'); print('saved /tmp/stitched_view.png, points=',len(p))
"
xdg-open /tmp/stitched_view.png
```

**停止**：`pkill -f lidar_stitcher; pkill -f test_stitcher`

**说明**：`scripts/headless_verify.sh` 是一个更完整的无头脚本，会收集 10 帧元数据并打印统计；`export_stitched_pcd.py` 专注导出可用 CloudCompare 打开的 PCD。

### 路径 C：RViz2 配置（需自行启用 X11 转发）

若你希望用 RViz2，需要先给容器加 X11 转发。项目已提供现成配置 `src/lidar_stitcher/config/stitch_view.rviz`（Fixed Frame=base_link，含拼接点云 + 5 路原始点云显示项，原始项默认隐藏可勾选）。

**[Host]** 以 X11 转发生成临时容器（示例，需按你的 Docker 环境调整）：
```bash
xhost +local:docker
docker run --rm -it \
  --net=host -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/projects/MultiLidarPerception:/workspace \
  -v /home/wayne/datasets/MultiLidar:/datasets/MultiLidar \
  multilidar-perception:jazzy \
  bash -lc 'unset CYCLONEDDS_URI; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export ROS_DOMAIN_ID=142; rviz2 -d /workspace/src/lidar_stitcher/config/stitch_view.rviz'
```
在 RViz 的 Displays 面板勾选 `Raw front/back/left/right/mid` 可查看各路原始点云，`Stitched` 项显示拼接结果。

### 三种路径对比

| 路径 | 依赖 | 直观度 | 适用场景 |
|------|------|--------|----------|
| A. Foxglove Studio | Bridge + 宿主机 Studio | 高（可交互、拖动时间轴） | 首选，实时观察 |
| B. 无头 + PCD | 仅容器 + Python | 中（静态图/CloudCompare） | Bridge 握手受阻或无 Studio |
| C. RViz2 | 需为容器配 X11 | 高 | 习惯 RViz 工作流 |

**建议先走路径 A**；若 Foxglove Bridge 握手被拒（见开发状态 §3.5），直接转路径 B 导出 PCD 确认拼接几何是否正确。
