# GUI 可视化验证报告

**日期**: 2026-12-25  
**状态**: ✅ 端到端链路验证通过（CLI模式）

## 测试结果摘要

### 完整链路验证（CLI编排器）

**测试脚本**: `/tmp/hil_full_test.py`  
**地图文件**: `demo_waypoints_debug_match1212.hdmap` (1236 waypoints, 2468.92m)

**结果**: **PASS**
- ✅ MAP_REQUEST 接收并响应
- ✅ GLOBAL_TRAJ 发送成功 (60576B, 1236点)
- ✅ POSE_CMD 注入正常 (50次, 5秒)
- ✅ DIAG_SNAPSHOT 捕获: 15个诊断包, 12个ACTIVE状态
- ✅ 局部轨迹提取: 33-98点
- ✅ 控制输出计算: 转向角、曲率、速度均非零

**关键指标** (最后一帧):
```
Lifecycle: ACTIVE
Local path: 33 points
Target speed: 7.93 m/s
Curvature: 0.015902 (R=62.89m)
Steering: 0.0477 rad
Lookahead: 4.00m @ (4.27, 0.07)
Pose: (-489.23, -354.28, -2.529)
```

### Orin 侧日志确认

```
[RX] GLOBAL_TRAJ: 1236 waypoints, 2468.92 m
[MAP_REQUEST] route received after 1 retries
[CTRL] pose=(-587.062,110.239) v=2 steer=3e-09 v_target=10
[CTRL] pose=(-576.072,80.7928) v=2 steer=0.0327621 v_target=9.56747
[CTRL] pose=(-471.38,-345.736) v=2 steer=0.0474103 v_target=7.95173
...
```

**观察**:
1. Orin 成功接收地图并开始控制循环 (50Hz)
2. 初始阶段曲率接近零（直线路段），转向角微小
3. 弯道处曲率增大，转向角相应调整
4. 速度从10 m/s 逐渐降低到7.93 m/s（曲率限速生效）

## GUI 可视化（手动启动）

由于沙箱环境无法访问桌面显示，GUI 验证需手动执行：

### 前置条件
- NUC 桌面环境已登录 (DISPLAY=:0)
- Map Editor 编译完成: `build_hil/gps_map_editor`
- Orin 可通过 SSH 访问: `jetson@172.16.21.112`

### 启动步骤

**终端 1 - Map Editor (NUC)**:
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor
export LD_LIBRARY_PATH="$PWD/.deps/root/usr/lib/x86_64-linux-gnu"
./build_hil/gps_map_editor map/demo_waypoints_debug_match1212.hdmap
```

在 Map Editor 中输入命令启用 HiL 模式:
```
:hil start 5503
```
这会启动:
- HilClient 监听 5503 端口 (DIAG_SNAPSHOT + VEHICLE_STATE)
- MapRequestServer 监听 5504 端口 (MAP_REQUEST)

**终端 2 - Orin (172.16.21.112)**:
```bash
ssh jetson@172.16.21.112
cd ~/orin8g_in_loop/build
./orin8g_in_loop 172.16.21.250 5503 5500
```

**终端 3 - Docker 模拟器 (NUC)**:
```bash
# 修改 /tmp/simulate_docker.py 中的目标端口为 5503
python3 /tmp/simulate_docker.py 30
```

### GUI 预期显示

1. **主视图**: 
   - 蓝色轨迹: Docker 参考轨迹 (source_id=1)
   - 红色轨迹: Orin 实际轨迹 (source_id=2)
   - 绿/黄/红偏差线段: 配对点之间的欧氏距离

2. **左下角自车坐标系视图** (320×240, 固定比例):
   - 红色轨迹: Orin 局部路径 (ego frame)
   - 蓝色标记: Docker 参考点在 Orin ego frame 中的位置
   - 预瞄点标记
   - 信息文本: lifecycle, speed, curvature, steering, lookahead

3. **状态栏**: 
   - 接收的 DIAG 包数量
   - ACTIVE 状态计数
   - 横向偏差 RMS / Max

## 后续工作

1. **闭环集成**: 当前为开环模式（Orin 内部模拟运动学），下一步接收 Docker 的 LOCAL_PLAN 反馈
2. **参数同步**: 确保两端车辆模型参数一致 (wheelbase, max_steer, preview_time)
3. **实车数据回灌**: 支持 replay 模式对比历史数据

## 文件清单

- 测试脚本: `/tmp/hil_full_test.py` (已提交到 `orin8g_in_loop/tools/`)
- 输出日志: `/tmp/hil_full_output.log`, `/tmp/orin_out.log`
- 地图文件: `/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap`
- Orin 二进制: `jetson@172.16.21.112:~/orin8g_in_loop/build/orin8g_in_loop` (81624 bytes, aarch64)

## 验证命令

快速重新运行测试:
```bash
# 1. 在 Orin 上启动
ssh jetson@172.16.21.112 'cd ~/orin8g_in_loop/build && ./orin8g_in_loop 172.16.21.250 5500 5500 "" 0 50 &'

# 2. 在 NUC 上运行编排器
python3 /tmp/hil_full_test.py /home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap

# 3. 停止 Orin
ssh jetson@172.16.21.112 'pkill orin8g_in_loop'
```
