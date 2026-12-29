# HiL 互锁机制设计文档

## 问题描述

HiL 系统包含多个组件（Docker、Orin、Map Editor），它们之间有严格的依赖关系：

1. **Docker -> Orin**: Orin 需要接收 Docker 的全局规划
2. **Docker -> Map Editor**: Map Editor 需要接收 Docker 的数据
3. **Orin -> Map Editor**: Map Editor 需要接收 Orin 的数据
4. **所有组件 -> MCAP Recorder**: Recorder 需要监听所有数据

## 互锁机制设计

### 1. 启动时互锁

#### 1.1 Docker 启动检查

**检查项：**
- Docker 容器是否运行
- hil_gateway 节点是否运行
- DDS 配置是否正确

**实现：**
```bash
# 检查 Docker
docker ps | grep autoware_sim

# 检查 hil_gateway
docker exec autoware_sim ps aux | grep hil_gateway | grep -v grep

# 检查 DDS 配置
docker exec autoware_sim cat /cyclonedds.xml
```

#### 1.2 Orin 启动检查

**检查项：**
- 网络连通性（ping 192.168.100.2）
- hil_main_v3 进程是否运行
- 是否收到 Docker 的全局规划

**实现：**
```bash
# 检查网络
ping -c 3 192.168.100.2

# 检查进程
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'ps aux | grep hil_main_v3 | grep -v grep'

# 检查日志（是否收到全局规划）
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'grep "GLOBAL_TRAJ" /tmp/hil_orin_final.log | tail -1'
```

**预期输出：**
```
[GLOBAL_TRAJ] Received (traj_valid=1, waypoints=12346)
```

#### 1.3 Map Editor 启动检查

**检查项：**
- 是否收到 Docker 数据
- 是否收到 Orin 数据
- 是否在状态栏显示连接状态

**实现：**
Map Editor 应该在状态栏显示：
```
Docker: ✓ Connected (50 Hz)
Orin: ✓ Connected (50 Hz)
Status: ACTIVE
```

如果未收到数据：
```
Docker: ✗ Disconnected
Orin: ✗ Disconnected
Status: WAITING_DATA
```

### 2. 运行时互锁

#### 2.1 数据流监控

**监控内容：**
- Docker 数据频率（预期 50 Hz）
- Orin 数据频率（预期 50 Hz）
- 数据完整性（是否有丢包）

**实现：**
```python
import socket
import time

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('0.0.0.0', 5503))
sock.settimeout(1.0)

docker_count = 0
orin_count = 0
start_time = time.time()

while time.time() - start_time < 10:  # 监控 10 秒
    try:
        data, addr = sock.recvfrom(65536)
        if len(data) >= 24:
            magic = int.from_bytes(data[0:4], 'little')
            if magic == 0x48494C31:
                source_id = int.from_bytes(data[12:14], 'little')
                if source_id == 1:
                    docker_count += 1
                elif source_id == 2:
                    orin_count += 1
    except socket.timeout:
        pass

docker_hz = docker_count / 10
orin_hz = orin_count / 10

print(f"Docker: {docker_hz:.1f} Hz {'✓' if docker_hz >= 45 else '✗'}")
print(f"Orin: {orin_hz:.1f} Hz {'✓' if orin_hz >= 45 else '✗'}")
```

#### 2.2 状态同步检查

**检查内容：**
- Docker 和 Orin 是否在同一轨迹上
- 位置偏差是否在可接受范围内

**实现：**
```python
# 从 MCAP 或实时数据中读取
docker_x, docker_y = get_docker_position()
orin_x, orin_y = get_orin_position()

distance = ((docker_x - orin_x)**2 + (docker_y - orin_y)**2)**0.5

if distance < 1.0:  # 1 米以内
    print(f"✓ 位置同步正常 (偏差 {distance:.2f} m)")
else:
    print(f"✗ 位置偏差过大 ({distance:.2f} m)")
```

### 3. 故障检测和恢复

#### 3.1 自动重启机制

**触发条件：**
- 数据流中断超过 5 秒
- 进程崩溃
- 网络中断

**恢复策略：**
```bash
# 检测数据流中断
if data_stream_timeout > 5; then
    echo "数据流中断，尝试重启..."
    
    # 重启 Orin
    ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'pkill hil_main_v3; sleep 2; /home/jetson/hil_main_v3 ...'
    
    # 或者重启 Docker（如果需要）
    docker restart autoware_sim
fi
```

#### 3.2 Map Editor 状态提示

**状态栏显示：**

```
┌─────────────────────────────────────────┐
│ HiL Status                              │
├─────────────────────────────────────────┤
│ Docker:  ✓ Connected (50.2 Hz)         │
│ Orin:    ✓ Connected (49.8 Hz)         │
│ Sync:    ✓ OK (deviation: 0.15 m)      │
│ Mode:    ACTIVE                         │
│ Duration: 45.2 s                        │
└─────────────────────────────────────────┘
```

**异常状态：**

```
┌─────────────────────────────────────────┐
│ HiL Status                              │
├─────────────────────────────────────────┤
│ Docker:  ✗ Disconnected (timeout)      │
│ Orin:    ✓ Connected (50.1 Hz)         │
│ Sync:    ✗ NO DATA FROM DOCKER         │
│ Mode:    ERROR                          │
│ Action:  Check Docker hil_gateway      │
└─────────────────────────────────────────┘
```

## 实现建议

### 1. 启动脚本改进

在 `hil_complete_setup.sh` 中添加更严格的检查：

```bash
# 检查 Orin 是否收到全局规划
echo "检查 Orin 是否收到 Docker 的全局规划..."
if ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'grep -q "GLOBAL_TRAJ.*Received" /tmp/hil_orin_final.log'; then
    echo "✓ Orin 已收到全局规划"
else
    echo "✗ Orin 未收到全局规划"
    echo "请检查："
    echo "  1. Docker hil_gateway 是否发布全局规划"
    echo "  2. 网络连接是否正常"
    echo "  3. Orin 是否正确配置 peer-ip"
    exit 1
fi
```

### 2. Map Editor 状态栏改进

Map Editor 应该：
1. 实时显示 Docker 和 Orin 的连接状态
2. 显示数据频率
3. 显示位置同步状态
4. 在异常时提供解决建议

### 3. 监控脚本改进

创建更智能的监控脚本：

```bash
#!/bin/bash
# hil_smart_monitor.sh

while true; do
    # 检查数据流
    DOCKER_HZ=$(check_docker_frequency)
    ORIN_HZ=$(check_orin_frequency)
    
    # 检查同步状态
    SYNC_STATUS=$(check_sync_status)
    
    # 如果异常，提供建议
    if [ "$DOCKER_HZ" -lt 45 ]; then
        echo "警告：Docker 数据频率过低 ($DOCKER_HZ Hz)"
        echo "建议：检查 Docker hil_gateway 状态"
    fi
    
    if [ "$ORIN_HZ" -lt 45 ]; then
        echo "警告：Orin 数据频率过低 ($ORIN_HZ Hz)"
        echo "建议：检查 Orin hil_main_v3 状态"
    fi
    
    sleep 5
done
```

## 总结

互锁机制的核心是：
1. **启动时检查**：确保所有组件都正确启动和配置
2. **运行时监控**：实时检查数据流和同步状态
3. **故障恢复**：自动检测和处理常见问题
4. **用户提示**：在状态栏清晰显示系统状态

这些机制可以大大减少"太短了，对错分辨不出来"的问题，因为：
- 可以确保录制时所有组件都在正常工作
- 可以及时发现和解决数据流问题
- 可以提供清晰的错误提示和解决建议
