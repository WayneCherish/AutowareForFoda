# HiL Phase 4.2-4.3 验证操作手册

**版本**：1.0  
**日期**：2026-12-23  
**适用对象**：验证人员、测试工程师

---

## 目录

1. [环境准备](#1-环境准备)
2. [编译验证](#2-编译验证)
3. [单元测试验证](#3-单元测试验证)
4. [UDP 集成测试](#4-udp-集成测试)
5. [GUI 对比模式验证](#5-gui-对比模式验证)
6. [性能测试](#6-性能测试)
7. [问题排查](#7-问题排查)

---

## 1. 环境准备

### 1.1 系统要求

- **操作系统**：Ubuntu 20.04/22.04 或兼容 Linux
- **编译器**：g++ 9.0+ (支持 C++17)
- **依赖库**：
  - GLFW 3.3+
  - GLEW
  - OpenGL 3.3+
  - pugixml
  - nlohmann-json
  - CURL

### 1.2 工作目录

```bash
# 进入项目根目录
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk

# 确认目录结构
ls -d hil_transport hil_core hil_orin hil_gateway tools docs
```

**预期输出**：
```
docs  hil_core  hil_gateway  hil_orin  hil_transport  tools
```

### 1.3 地图文件准备

```bash
# 检查示例地图文件
ls -lh /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/*.yaml
```

**预期输出**（示例）：
```
-rw-rw-r-- 1 wayne wayne  12K Dec 12 10:32 demo_waypoints_debug.yaml
```

如果没有地图文件，使用以下命令生成一个简单测试地图：

```bash
cat > /tmp/test_map.yaml << 'YAMLEOF'
format_version: "1.0"
name: test_track
projection:
  type: enu
  origin:
    latitude: 31.2304
    longitude: 121.4737
    altitude: 0.0
segments:
  - id: segment_1
    direction: forward
    speed_limit_mps: 1.0
    points:
      - {x: 0.0, y: 0.0}
      - {x: 10.0, y: 0.0}
      - {x: 20.0, y: 5.0}
      - {x: 30.0, y: 10.0}
pois: []
YAMLEOF
echo "测试地图已创建：/tmp/test_map.yaml"
```

---

## 2. 编译验证

### 2.1 编译 gps_map_editor

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor

# 设置库路径（仅编译时需要）
export LD_LIBRARY_PATH="$PWD/.deps/root/usr/lib/x86_64-linux-gnu"

# 配置 CMake（Debug 模式）
.deps/root/usr/bin/cmake -S . -B build-debug -DCMAKE_BUILD_TYPE=Debug

# 编译
.deps/root/usr/bin/cmake --build build-debug -j4
```

**预期输出**：
```
-- HiL compare mode: using hil_transport at /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_transport
-- Configuring done
-- Generating done
-- Build files have been written to: /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/build-debug
[ 16%] Building CXX object CMakeFiles/gme_core.dir/src/core/compare_mode.cpp.o
[ 20%] Building CXX object CMakeFiles/gme_core.dir/src/io/hil_client.cpp.o
...
[100%] Linking CXX executable gps_map_editor
[100%] Built target gps_map_editor
```

**验证要点**：
- ✅ 无编译错误
- ✅ 无警告（或仅有无关警告）
- ✅ 显示 "HiL compare mode: using hil_transport"

### 2.2 确认产物

```bash
ls -lh build-debug/gps_map_editor build-debug/gme_core_tests
```

**预期输出**：
```
-rwxrwxr-x 1 wayne wayne 8.7M Dec 23 11:30 build-debug/gps_map_editor
-rwxrwxr-x 1 wayne wayne 6.8M Dec 23 11:30 build-debug/gme_core_tests
```

---

## 3. 单元测试验证

### 3.1 CompareMode 单元测试

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor

# 编译测试
g++ -std=c++17 -Isrc -I../../../local-rtk/hil_transport/include \
    -DGME_ENABLE_COMPARE_MODE=1 \
    tests/compare_mode_test.cpp src/core/compare_mode.cpp \
    -o tests/compare_mode_test

# 运行测试
./tests/compare_mode_test
```

**预期输出**：
```
=== Test CompareMode ===
Test 1 passed: initially empty
Test 2 passed: reference set
Test 3 passed: states pushed
Test 4 passed: metrics computed (lateral_rms=0.0538516 m)
Test 5 passed: buffer capped at 1000
Test 6 passed: clear works
=== All CompareMode tests passed ===
```

**验证要点**：
- ✅ 所有 6 个测试通过
- ✅ `lateral_rms` 值在合理范围（0.01-0.1 m）
- ✅ 无崩溃、无断言失败

### 3.2 HilClient 集成测试

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor

# 编译测试
g++ -std=c++17 -Isrc -I../../../local-rtk/hil_transport/include \
    -DGME_ENABLE_COMPARE_MODE=1 \
    tests/hil_client_test.cpp \
    src/io/hil_client.cpp \
    src/core/compare_mode.cpp \
    ../../../local-rtk/hil_transport/src/udp_transport.cpp \
    -pthread -o tests/hil_client_test

echo "HilClient 测试编译完成"
```

**验证要点**：
- ✅ 编译成功，无错误
- ✅ 生成可执行文件 `tests/hil_client_test`

---

## 4. UDP 集成测试

### 4.1 启动 UDP 模拟器（终端 1）

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk

# 启动模拟器，监听端口 15500，持续 10 秒
python3 tools/hil_udp_simulator.py --target 127.0.0.1 --port 15500 --duration 10 --rate 50
```

**预期输出**：
```
=== HiL UDP Simulator ===
Target: 127.0.0.1:15500
Duration: 10.0s @ 50.0 Hz
Source ID: 2

[  1.0s] seq=50 pos=(  10.0,   1.0) hdg=  95.7 v=1.0
[  2.0s] seq=100 pos=(   9.8,   2.0) hdg= 101.5 v=1.0
[  3.0s] seq=150 pos=(   9.6,   3.0) hdg= 107.2 v=1.0
...
[ 10.0s] seq=500 pos=(  10.0,  -1.0) hdg=  84.3 v=1.0

Done: 499 packets in 10.0s (49.9 Hz)
```

**验证要点**：
- ✅ 模拟器正常启动
- ✅ 每秒发送约 50 包
- ✅ 位置坐标在合理范围（圆形轨迹，半径 10m）
- ✅ 无错误消息

### 4.2 运行 HilClient 测试（终端 2）

在模拟器运行期间，打开新终端：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor

# 运行测试（等待 3 秒后自动停止）
./tests/hil_client_test
```

**预期输出**：
```
=== HilClient Integration Test ===
Starting HilClient on port 15500...
HilClient running, waiting for packets...

Received 150 states
Client received count: 150
Last seq: 149
Cached states: 150
Last state: x=9.8 y=2.0 theta=1.77 v=1

✅ Test PASSED: received 150 states in 3s
```

**验证要点**：
- ✅ 接收计数 > 100（3 秒 × 50 Hz = 150 包）
- ✅ 最后序列号连续（无大量丢包）
- ✅ 缓存状态数 = 接收计数
- ✅ 测试通过（退出码 0）

### 4.3 检查丢包率（可选）

```bash
# 在模拟器终端按 Ctrl+C 停止
# 查看最终统计

# 计算丢包率（假设发送 500 包，接收 495 包）
python3 -c "sent=500; recv=495; loss=(sent-recv)/sent*100; print(f'丢包率：{loss:.2f}%')"
```

**验证要点**：
- ✅ 丢包率 < 5%（本地回环通常 0%）

---

## 5. GUI 对比模式验证

### 5.1 启动地图编辑器（需要图形界面）

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor

# 加载测试地图
./build-debug/gps_map_editor /tmp/test_map.yaml
```

**预期行为**：
- ✅ 窗口标题显示 "GPS Track Map Editor"
- ✅ 地图轨迹显示在窗口中央
- ✅ 状态栏显示 "routes (1) active #1"

### 5.2 启用对比模式

**操作步骤**：
1. 在地图编辑器窗口中按键盘 `C` 键
2. 观察状态栏消息

**预期输出**（状态栏）：
```
HiL compare mode on: :hil <port> to start UDP listener
```

**验证要点**：
- ✅ 状态栏显示提示信息
- ✅ 无错误消息

### 5.3 启动 UDP 监听器

**操作步骤**：
1. 在地图编辑器底部命令行输入：
   ```
   :hil start 15500
   ```
2. 按 Enter 执行

**预期输出**（状态栏）：
```
HiL UDP listener started on port 15500
```

**验证要点**：
- ✅ 命令执行成功
- ✅ 无错误消息（如 "bind failed"）

### 5.4 启动模拟器发送数据（新终端）

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk

# 启动模拟器，持续 30 秒
python3 tools/hil_udp_simulator.py --target 127.0.0.1 --port 15500 --duration 30 --rate 50
```

**预期行为**（地图编辑器窗口）：
- ✅ 地图上出现绿色或红色轨迹
- ✅ 轨迹随模拟器更新而延伸
- ✅ 最后位置有圆圈标记

**验证要点**：
- 🔄 **关键验证点**：轨迹是否显示？
- 🔄 轨迹颜色：绿色=PASS，红色=FAIL
- 🔄 轨迹位置：是否与地图轨迹大致对齐？

### 5.5 查看状态信息

**操作步骤**：
1. 在地图编辑器命令行输入：
   ```
   :hil status
   ```
2. 按 Enter 执行

**预期输出**（状态栏）：
```
HiL: 150 packets, last seq 149 | lateral RMS 0.045 m PASS
```

**验证要点**：
- ✅ 接收计数递增
- ✅ 序列号连续
- ✅ 显示一致性指标（lateral RMS）
- ✅ 显示 PASS 或 FAIL

### 5.6 停止监听器

**操作步骤**：
1. 在地图编辑器命令行输入：
   ```
   :hil stop
   ```
2. 按 Enter 执行

**预期输出**（状态栏）：
```
HiL UDP listener stopped
```

**验证要点**：
- ✅ 命令执行成功
- ✅ 轨迹停止更新

### 5.7 关闭对比模式

**操作步骤**：
1. 按键盘 `C` 键

**预期输出**（状态栏）：
```
HiL compare mode off
```

**验证要点**：
- ✅ 轨迹消失
- ✅ 状态栏显示关闭消息

---

## 6. 性能测试

### 6.1 帧率监控

```bash
# 在地图编辑器运行时，打开新终端
# 使用 top 或 htop 监控 CPU 占用

top -p $(pgrep gps_map_editor)
```

**验证要点**：
- ✅ CPU 占用 < 30%（空闲时）
- ✅ CPU 占用 < 50%（接收数据时）
- ✅ 无内存泄漏（内存稳定）

### 6.2 长时间运行测试

```bash
# 启动模拟器，持续 5 分钟
python3 tools/hil_udp_simulator.py --target 127.0.0.1 --port 15500 --duration 300 --rate 50 &
SIM_PID=$!

# 在地图编辑器中启动监听
# :hil start 15500

# 等待 5 分钟后，检查内存
ps -p $(pgrep gps_map_editor) -o pid,ppid,cmd,%mem,%cpu,vsz,rss

# 停止模拟器
kill $SIM_PID
```

**验证要点**：
- ✅ 内存占用 < 200 MB
- ✅ 内存增长平稳（无泄漏）
- ✅ 帧率保持流畅（≥30 FPS）

### 6.3 高频率测试（可选）

```bash
# 测试 100 Hz 发送
python3 tools/hil_udp_simulator.py --target 127.0.0.1 --port 15500 --duration 10 --rate 100
```

**验证要点**：
- ✅ 地图编辑器不崩溃
- ✅ 轨迹更新流畅
- ✅ CPU 占用可接受（< 60%）

---

## 7. 问题排查

### 7.1 编译失败

**问题**：`fatal error: hil_transport/transport.hpp: No such file or directory`

**解决**：
```bash
# 确认 hil_transport 路径存在
ls -d /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_transport

# 如果不存在，检查项目结构
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
find . -name "transport.hpp"
```

### 7.2 绑定端口失败

**问题**：`bind() failed: Address already in use`

**解决**：
```bash
# 检查端口占用
lsof -i :15500

# 如果使用其他端口
:hil start 15501
python3 tools/hil_udp_simulator.py --port 15501
```

### 7.3 轨迹不显示

**可能原因**：
1. 地图文件缺少 `origin` 字段
2. 坐标转换错误
3. 轨迹点超出视图范围

**排查步骤**：
```bash
# 1. 检查地图文件
cat /tmp/test_map.yaml | grep -A 3 "origin"

# 2. 确认有 origin.latitude 和 origin.longitude
# 输出应类似：
#   origin:
#     latitude: 31.2304
#     longitude: 121.4737

# 3. 在地图编辑器中按 F 键适应视图
# 4. 缩放地图查看轨迹是否在视野内
```

### 7.4 接收计数为 0

**可能原因**：
1. 模拟器未启动
2. 端口不匹配
3. 防火墙阻止

**排查步骤**：
```bash
# 1. 确认模拟器在运行
ps aux | grep hil_udp_simulator

# 2. 检查端口
netstat -uln | grep 15500

# 3. 测试端口连通性
nc -u 127.0.0.1 15500 < /dev/null

# 4. 检查防火墙
sudo ufw status
```

### 7.5 轨迹位置偏移

**可能原因**：
1. ENU 原点不匹配
2. 坐标系转换错误

**排查步骤**：
```bash
# 1. 确认地图文件的 origin 与实际 ENU 原点一致
# 2. 检查模拟器发送的坐标范围
#    模拟器输出：pos=(10.0, 1.0) 表示 x=10m, y=1m（相对于原点）
# 3. 在地图上确认原点位置（通常在地图中心或起点）
```

### 7.6 性能问题

**问题**：帧率低、卡顿

**解决**：
```bash
# 1. 降低发送频率
python3 tools/hil_udp_simulator.py --rate 20

# 2. 关闭底图显示
# 在地图编辑器中按 B 键

# 3. 关闭其他叠加层
# 按 G 关闭 guidance，按 K 关闭 speed profile
```

---

## 8. 验证清单

使用此清单记录验证结果：

| 测试项 | 预期结果 | 实际结果 | 状态 |
|--------|----------|----------|------|
| 编译成功 | 无错误，生成可执行文件 | | ☐ |
| CompareMode 单元测试 | 6 个测试全部通过 | | ☐ |
| HilClient 编译 | 编译成功 | | ☐ |
| UDP 模拟器启动 | 正常发送数据 | | ☐ |
| HilClient 接收 | 接收 ≥100 包/3秒 | | ☐ |
| GUI 启动 | 窗口显示，地图加载 | | ☐ |
| 启用对比模式 | 状态栏提示 | | ☐ |
| 启动 UDP 监听 | 命令成功 | | ☐ |
| **轨迹显示** | **绿色/红色轨迹** | | ☐ |
| **轨迹位置** | **与地图对齐** | | ☐ |
| 查看状态 | 显示计数和指标 | | ☐ |
| 停止监听 | 命令成功 | | ☐ |
| 关闭对比模式 | 轨迹消失 | | ☐ |
| 性能（CPU） | < 50% | | ☐ |
| 性能（内存） | < 200 MB | | ☐ |
| 长时间运行 | 无崩溃，无泄漏 | | ☐ |

**验证人员**：__________________  
**验证日期**：__________________  
**总体结论**：☐ 通过  ☐ 部分通过  ☐ 失败

---

## 9. 反馈模板

如果发现问题，请使用以下模板反馈：

```
**问题描述**：
[简要描述问题现象]

**复现步骤**：
1. [步骤 1]
2. [步骤 2]
3. [问题出现]

**预期行为**：
[应该发生什么]

**实际行为**：
[实际发生了什么]

**环境信息**：
- 操作系统：[Ubuntu 版本]
- 编译器：[g++ 版本]
- 地图文件：[文件路径]

**日志输出**：
[粘贴相关错误消息或日志]

**截图**（如适用）：
[如有截图，请附上]
```

---

## 10. 联系方式

如遇到问题，请提供：
1. 完整的错误消息
2. 复现步骤
3. 环境信息（操作系统、编译器版本）
4. 相关日志输出

---

**文档版本**：1.0  
**最后更新**：2026-12-23  
**维护人员**：HiL 开发团队
