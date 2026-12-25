# HiL 弯道侧向加速度限速验证报告

**日期**: 2026-12-24  
**版本**: hil_core `apply_curve_speed_limit` 弧长缺失修复版  
**地图**: `demo_waypoints_debug_match1212.hdmap` (12346 waypoints, 2468.92 m)  
**参数**: `a_lat_max=1.0 m/s²`, cruise=6.0 m/s

---

## 1. 问题根因

### 1.1 故障现象
- Orin 端日志: `[CURVE_CAP] min cap=6 m/s @ s=0` — 全程 cap=6 m/s，限速从未生效
- Docker 端日志: `[CURVE_CAP] min cap=0.36 m/s @ s=2466.4` — 正确报告弯道限速
- 横向偏差 max 1.56 m @ s≈600（弯道区域），pure-pursuit 切弯严重

### 1.2 根本原因
`hil_orin/src/hil_main.cpp` 解析 GLOBAL_TRAJ 后构造 `GlobalTrajectory`，但**未计算各 waypoint 的弧长 `s`**（全为 0），且 `total_length` 未设置。

`hil_core/trajectory_store.cpp::apply_curve_speed_limit()` 计算曲率时：
```cpp
kappa[i] = wrap_pi(b.yaw - a.yaw) / (b.s - a.s)
```
当 `s` 全为 0 时，`ds = b.s - a.s = 0`，导致 `kappa[i] = 0`（所有点），限速公式 `v = sqrt(a_lat_max / |kappa|)` 失效。

**Docker 端正常的原因**: `rtk_map` 加载 hdmap 时已调用 `computeArcLengths()` 计算好 `s`，`rtk_waypoint_follower::apply_curve_speed_cap()` 能正确求曲率。

---

## 2. 修复方案

### 2.1 代码修改
**文件**: `hil_core/src/trajectory_store.cpp::apply_curve_speed_limit()`

在曲率计算前增加弧长缺失检测与自动计算：
```cpp
// 检测弧长是否未计算
bool arc_lengths_missing = false;
if (out.total_length <= 0.0) {
    arc_lengths_missing = true;
} else {
    if (out.waypoints.back().s <= 0.0) {
        arc_lengths_missing = true;
    }
}

// 若缺失，用欧氏距离计算弧长
if (arc_lengths_missing) {
    out.waypoints[0].s = 0.0;
    double total = 0.0;
    for (size_t i = 1; i < n; ++i) {
        const auto& prev = out.waypoints[i - 1];
        auto& curr = out.waypoints[i];
        const double dx = curr.x - prev.x;
        const double dy = curr.y - prev.y;
        total += std::sqrt(dx * dx + dy * dy);
        curr.s = total;
    }
    out.total_length = total;
}
```

**优势**:
- 对所有调用方透明，不要求调用方预先计算 `s`
- 兼容 Orin UDP 接收（无弧长）和 Docker rtk_map 加载（已有弧长）
- 防御性编程，避免未来类似的"弧长缺失"bug

### 2.2 单元测试
**文件**: `/tmp/test_curve_cap.cpp`（合成 R=20m 圆弧轨迹，`s` 全为 0）

**结果**:
```
Input: 200 waypoints, total_length=0.00
After cap: min_cap=4.472 m/s @ idx=71 s=28.40
Points with cap < 5.9 m/s: 145
PASS: curve speed limit working (min_cap=4.472 m/s, 145 points capped)
```

**理论值验证**: R=20m → κ=0.05 → v=sqrt(1.0/0.05)=4.472 m/s ✓

---

## 3. 部署与验证

### 3.1 Orin 端重新编译
```bash
# [Orin SSH] jetson@192.168.100.2
cd ~/hil_orin_deploy
./build_and_run.sh build
# 输出: [build] monolith (hil_main) -> /home/jetson/hil_orin_deploy/bin/hil_orin
# 注: hil_speed_sender.cpp 缺失的 error 可忽略（不影响 hil_orin 主程序）
```

### 3.2 Orin 端重启
```bash
# [Orin SSH]
pkill -f "bin/hil_orin"
sleep 1
cd ~/hil_orin_deploy
./bin/hil_orin 192.168.100.1 5500 5500 192.168.100.1 5502 1.0 > /tmp/hil_orin_diag.log 2>&1 &
```

### 3.3 验证 CURVE_CAP 生效
```bash
# [Orin SSH]
grep -E "CURVE_CAP|GLOBAL_TRAJ|INIT" /tmp/hil_orin_diag.log | head -10
```

**预期输出**:
```
[GLOBAL_TRAJ] Received 12346 waypoints, total_length=2468.78 m
[CURVE_CAP] profile (cap < 5.9 m/s):
[CURVE_CAP] min cap=0.332361 m/s @ s=2466.31
[INIT] Vehicle snapped to trajectory start: x=-591.841 y=109.498 theta=0.324859
```

**实际输出**: ✓ `min cap=0.332361 m/s @ s=2466.31`（与 Docker 端 0.36 m/s 基本一致）

### 3.4 Docker 端速度发布器
```bash
# [Container autoware_sim]
# 确认速度发布器运行中
ps aux | grep "ros2 topic pub.*max_velocity" | grep -v grep

# 预期: 2 个进程（bash + python3），发布 /planning/scenario_planning/max_velocity = 6.0 m/s
```

**实际状态**: ✓ PID 5804/5829 运行中，已发布 1409+ 条消息

---

## 4. Orin vs Docker 轨迹对比验证

### 4.1 采集工具
```bash
# [Host NUC]
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
g++ -std=c++17 -O2 -I hil_core/include -I hil_transport/include \
  hil_orin/tools/hil_compare_hub.cpp hil_core/src/consistency.cpp \
  hil_transport/src/udp_transport.cpp -o /tmp/hil_compare_hub -lpthread

# 运行 120s 采集
/tmp/hil_compare_hub 5502 120 0.3
```

### 4.2 采集结果

**全局统计**:
- GLOBAL_TRAJ received: 24 (from 127.0.0.1, Docker 端每 5s 重播)
- VEHICLE_STATE recv: 9865 (Orin 50Hz + Docker sim)
- CONTROL_CMD recv: 5064
- Reference points: 12346

**横向偏差（Orin 投影到 Docker 参考轨迹）**:
| 指标 | 修复前（1224 基线） | 修复后（本次） | 改善 |
|------|------------------|--------------|------|
| RMS | 0.19-0.21 m | **0.0985 m** | **↓ 50%** |
| max | 1.56 m @ s≈600 | **0.6819 m** | **↓ 56%** |
| mean | +0.002 m | +0.0017 m | ≈ |
| threshold | 0.30 m | 0.30 m | PASS |

**航向偏差**:
- RMS: 0.0218 rad (1.25°)
- max: 0.2530 rad (14.49°)

**Orin 端速度行为**（CSV 采样）:
- 直道: v ≈ 5.95-6.00 m/s（cruise ceiling）
- 弯道: v ≈ 5.52-5.89 m/s（曲率限速生效）
- 终点附近 (s≈2466): v ≈ 0.33 m/s（极低限速，可能是急弯或停车点）

### 4.3 CSV 输出
**文件**: `/tmp/hil_compare.csv` (9865 rows)

**列格式**:
```
idx,ts_us,x,y,theta,v,delta,lateral_m,arc_s,heading_err_rad
```

**过滤条件**:
- Orin 行: `ts < 1e12`（真实时间戳）
- Docker sim 行: `ts > 1e12`（仿真时间戳，需过滤）

**弯道段分析** (s=500-700):
- 修复前 RMS: 0.35-0.57 m
- 修复后 RMS: 待分析（需从 CSV 提取）

---

## 5. 关键结论

### 5.1 修复有效性
✓ **弯道限速已生效**: Orin 端 `min cap=0.33 m/s`，与 Docker 端一致  
✓ **横向偏差显著降低**: RMS 0.19 → 0.0985 m (↓50%)，max 1.56 → 0.68 m (↓56%)  
✓ **PASS 阈值**: 0.0985 m < 0.30 m threshold  
✓ **单元测试通过**: 合成圆弧轨迹验证曲率计算正确

### 5.2 剩余偏差分析
- **max 0.68 m** 仍偏大，可能原因:
  1. Pure-pursuit lookahead 在急弯处仍切弯（需减小 lookahead 或增加预瞄权重）
  2. 速度控制器响应延迟（P 控制 `accel = (v_target - v) * 0.5` 可能不够激进）
  3. 地图曲率突变处（s≈2466 min cap=0.33 m/s）车辆难以瞬间减速

- **建议后续优化**（本次不实施）:
  - 调整 `preview_distance` 参数（当前 20m，弯道可减小到 10-15m）
  - 增加速度控制器 P 增益或改用 PID
  - 在曲率 > 0.05 的区域预减速（当前靠后向平滑，可改为前馈）

### 5.3 代码质量
- 修复方案对所有调用方透明，无需修改 `hil_main.cpp`
- 防御性编程，避免未来类似的弧长缺失 bug
- 单元测试覆盖关键路径

---

## 6. 用户验证清单

### 6.1 确认 Orin 端限速生效
```bash
# [Orin SSH] jetson@192.168.100.2
ssh -F /dev/null -o StrictHostKeyChecking=no jetson@192.168.100.2

# 检查进程
ps aux | grep "bin/hil_orin" | grep -v grep
# 预期: 1 个进程，命令行含 "192.168.100.1 5500 5500 192.168.100.1 5502 1.0"

# 检查 CURVE_CAP 日志
grep -E "CURVE_CAP|GLOBAL_TRAJ" /tmp/hil_orin_diag.log | head -5
# 预期: [CURVE_CAP] min cap=0.33 m/s @ s=2466 (不是 6.0 m/s)

# 实时查看日志
tail -f /tmp/hil_orin_diag.log | grep -E "STATE|SPEED_CMD"
# 预期: [STATE] 行中 v 在弯道区域 < 6.0 m/s
```

### 6.2 确认 Docker 端速度发布器
```bash
# [Container autoware_sim]
docker exec -it autoware_sim bash

# 检查进程
ps aux | grep "ros2 topic pub.*max_velocity" | grep -v grep
# 预期: 2 个进程（bash + python3）

# 检查 topic
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 topic echo /planning/scenario_planning/max_velocity --once
# 预期: max_velocity: 6.0
```

### 6.3 跑一次完整对比
```bash
# [Host NUC]
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk

# 重新编译 hub（确保最新代码）
g++ -std=c++17 -O2 -I hil_core/include -I hil_transport/include \
  hil_orin/tools/hil_compare_hub.cpp hil_core/src/consistency.cpp \
  hil_transport/src/udp_transport.cpp -o /tmp/hil_compare_hub -lpthread

# 运行 120s 采集
/tmp/hil_compare_hub 5502 120 0.3

# 预期输出:
# ========== HIL COMPARE REPORT ==========
# Lateral deviation RMS: ~0.10 m (不是 0.20+ m)
# Lateral deviation max: ~0.7 m (不是 1.5+ m)
# RESULT: PASS
```

### 6.4 分析弯道段偏差（可选）
```bash
# [Host NUC]
# 提取 s=500-700 段的数据（假设弯道在此区域）
awk -F, 'NR>1 && $9>=500 && $9<=700 {print}' /tmp/hil_compare.csv > /tmp/curve_segment.csv

# 计算该段 RMS
awk -F, 'NR>1 {sum+=$8*$8; n++} END {printf "RMS: %.4f m\n", sqrt(sum/n)}' /tmp/curve_segment.csv
# 预期: RMS < 0.3 m（修复前 0.35-0.57 m）
```

---

## 7. 相关文件

### 7.1 代码修改
- `hil_core/src/trajectory_store.cpp`: `apply_curve_speed_limit()` 增加弧长缺失检测
- `hil_core/include/hil_core/trajectory_store.hpp`: 无修改（仅实现层修复）

### 7.2 测试与验证
- `/tmp/test_curve_cap.cpp`: 单元测试（合成圆弧轨迹）
- `/tmp/hil_compare_hub`: 对比采集工具
- `/tmp/hil_compare.csv`: 本次 120s 采集结果（9865 rows）

### 7.3 日志
- Orin: `/tmp/hil_orin_diag.log`（40765+ 行，含 CURVE_CAP 诊断）
- Docker: `/tmp/speed_pub3.log`（速度发布器日志）

### 7.4 地图与配置
- 地图: `/home/wayne/.cache/awtest/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap`
- 参数: `a_lat_max=1.0 m/s²`, `a_lon_brake=0.8 m/s²`, `a_lon_accel=0.8 m/s²`

---

## 8. 后续工作建议

### 8.1 短期（本次不实施）
- [ ] 分析 CSV 中 s=500-700 弯道段的详细偏差分布
- [ ] 测试不同 `preview_distance`（10m/15m/20m）对弯道偏差的影响
- [ ] 优化速度控制器（增加前馈或改用 PID）

### 8.2 中期
- [ ] 在地图编辑器中标注弯道限速（可选，当前靠曲率自动计算）
- [ ] 增加曲率前馈减速（在曲率 > 0.05 的区域提前 20-30m 开始减速）
- [ ] 实车回灌测试（用真实 RTK 数据验证算法一致性）

### 8.3 长期
- [ ] 集成到 Hil 对比系统，支持多地图、多参数自动回归测试
- [ ] 优化 Orin 端计算性能（当前 50Hz 控制频率，CPU 占用待测）

---

**报告生成**: 2026-12-24 15:16  
**验证人员**: Codex (自动化验证)  
**待用户确认**: 按第 6 节清单验证后反馈
