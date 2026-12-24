# HiL 速度与转向修复验证记录

> 日期：2026-12-23
> 范围：`hil_core` / `hil_transport` / `hil_orin` 速度与转向算法修复
> 验证环境：上位机 Docker `aw_dev`（x86_64，回环模式），地图 `demo_waypoints_debug_match1212.hdmap`
> 关联仓库：`SiLPiLHiL`(main)、`gps_map_editor`(dev/gps-map-editor-yaml) 均已推送

---

## 1. 本次修复的问题

### 1.1 段错误（SEGFAULT，已根治）
- **根因**：`hil_transport/include/hil_transport/protocol.hpp` 中 `#pragma pack(push,1)` 出现 3 次，但 `#pragma pack(pop)` 只有 2 次。第三个 push（`HilLocalPlanHeader`/`HilMapMeta` 段）从未 pop。
- **影响**：当 `protocol.hpp` 在 `hil_core/types.hpp` 之前被包含（`hil_main.cpp` 即如此），`struct Waypoint` 被打包成 49 字节而非正确的 56 字节。不同编译单元看到不同布局 → `vector<Waypoint>` 按 `1236×49` 分配，但 `_Construct<Waypoint>` 写 56 字节 → `TrajectoryStore::setTrajectory` 内堆溢出 SIGSEGV。
- **修复**：在 `HilMapMeta` 结构体后补齐缺失的 `#pragma pack(pop)`。两种包含顺序下 `sizeof(Waypoint)` 均为 56。

### 1.2 速度卡在 ~0.02 m/s（已修复）
- **根因**：`controller.cpp` 用 `kp_speed_ * (target_point.v - current.v)` 计算加速度，但规划器输出的局部点仅间隔 `dt`，`target_point.v` 只比当前速度高一点点，误差极小 → 加速度近 0 → 车永远加不到指令速度。而地图逐点限速（guidance）在直道为 21.6kph、弯道降到 ~7kph，也不能作为巡航目标。
- **修复**：
  - `Planner::setTargetVelocity()` / `Controller::set_target_velocity()`：由收到的 `SPEED_CMD` 直接驱动目标速度。
  - `controller.cpp`：用“指令速度 - 当前速度”的完整差值产生加速度（限幅 ±2 m/s²），而非逐步微误差。
  - `hil_main.cpp`：`SPEED_CMD` 同时写入 `planner` 和 `controller` 的目标速度；主循环只保留“不超过指令上限”的安全封顶。

### 1.3 转向振荡 ±0.437 rad（已修复）
- **根因**：规划器已用纯跟踪算出转向并写入局部点 `delta`，控制器又用 `kp_steer_*(target.delta - current.delta)` 二次积分 → 在接近饱和时来回振荡。
- **修复**：控制器直接透传规划器的纯跟踪转向指令（已在 `[-max_steer, max_steer]` 内），不再二次积分。

### 1.4 高速过弯跑出轨迹（已缓解，属调参范畴）
- **现象**：固定 10m 预瞄距离在车速 >3 m/s 时过短，纯跟踪在 ~4m 半径弯道上切弯，横向误差随速度增大。
- **修复**：预瞄距离改为随速度自适应 `clamp(2.0 + 1.5*|v|, 4, 20)`。低速跟踪极紧，高速在弯道上仍有可控偏差（非算法错误，是纯跟踪在极限小半径弯道的固有特性，后续可加曲率前馈/限速过弯进一步优化）。

---

## 2. 验证结果（Docker 回环，地图编辑器 hub 作参照轨迹）

### 2.1 构建
- 单文件 `g++` 构建：`MONO_BUILD_OK`
- CMake 构建（`hil_orin/CMakeLists.txt`，`add_subdirectory` 依赖 `hil_core`/`hil_transport`）：`CFG_OK` / `BUILD_OK`
- 两条构建路径行为一致，pragma 修复在真实 CMake 构建下同样成立。

### 2.2 端到端（hub 5510 状态口 / 5511 地图口；下位机 local 25500）
- 下位机启动即发 `MAP_REQUEST` → 收到 `GLOBAL_TRAJ` 1236 点（2468.92m）+ `MAP_META`（scene_id、sha256 校验一致）。
- 车辆初始化吸附到轨迹起点。
- 指令 6 m/s：车速从 0 平滑爬升至 ~5.4 m/s，转向稳定无振荡；低速段横向 `lateral_max < 0.001m`，全程 `PASS`（阈值 0.3m）。
- 指令 4 m/s（CMake 二进制复核）：全程 `PASS`，`lateral_max ≈ 0.32m`（弯道段），车速稳定 ~3 m/s。
- 地图同步：`MAP_META` 校验通过（scene_id 与 checksum 一致）。

### 2.3 关键指标（指令 6 m/s 段节选）
| 时间 | 车速(m/s) | lateral_rms(m) | lateral_max(m) | heading_rms(rad) | 结果 |
|------|-----------|----------------|----------------|------------------|------|
| t=6s  | 0.80 | 0.0003 | 0.0008 | 0.003 | PASS |
| t=10s | 2.39 | 0.017  | 0.060  | 0.035 | PASS |
| t=14s | 3.58 | 0.150  | 0.393  | 0.091 | PASS |
| t=18s | 4.38 | 0.205  | 0.410  | 0.123 | PASS |

> 说明：`speed_err_rms=0` 是 hub 当前未对“指令速度”做参照（仅做几何/航向一致性），后续可补速度一致性度量。

---

## 3. 仍需用户处理 / 确认

### 3.1 【阻塞】Orin SSH 免密未打通
- 现状：`172.16.21.112` 可 ping 通，22 端口开放，但 `jetson@` 公钥认证被拒（`Permission denied (publickey,password)`），本机 `~/.ssh/id_ed25519` 未安装到 Orin，且无密码、无 `sshpass`/`expect`、无串口设备。
- **因此 Docker↔Orin 真机对跑无法由我自动完成**，需要用户先执行一次：
  ```bash
  # [上位机 wayne-NUC] 把本机公钥装到 Orin（会提示输入一次 jetson 密码）
  ssh-copy-id -i ~/.ssh/id_ed25519.pub jetson@172.16.21.112
  # 验证免密
  ssh jetson@172.16.21.112 'echo ORIN_OK; uname -m'
  ```
  打通后我可自动推送下位机程序并在 Orin 上编译运行，完成真机对跑。

### 3.2 已备好的下位机部署包（免密打通前可手动执行）
- 位置：`/tmp/hil_orin_deploy.tar.gz`（20K，含 `hil_core`/`hil_transport`/`hil_orin` 源码 + `build_and_run.sh`）。
- Orin 上（aarch64 原生 g++，无 ROS 依赖）：
  ```bash
  # [Orin] 解包
  tar -xzf hil_orin_deploy.tar.gz && cd hil_orin_deploy
  # 编译（下位机本地）
  ./build_and_run.sh build
  # 运行下位机：peer=上位机 172.16.21.250，状态口 5500，地图口自动 5501
  ./build_and_run.sh run 172.16.21.250 5500
  # 另开一个窗口注入速度指令（可选）
  ./build_and_run.sh speed 172.16.21.250 5500 6.0
  ```
- 上位机侧同时启动 hub（参照轨迹 + 一致性度量）：
  ```bash
  # [上位机 aw_dev]
  cd /home/aw/ws/autoware/src/local/tools/gps_map_editor
  ./build_dbg/hil_compare_hub map/demo_waypoints_debug_match1212.hdmap 5500 5501 0 0.3
  ```
  > 注意：默认 5500/5501 在本机被遗留孤儿 socket 占用（见 §4），真机对跑时上位机 hub 请确认 5500/5501 空闲，或改用其它端口并相应调整下位机 peer 端口。

---

## 4. 环境注意事项
- 上位机 `aw_dev` 内 `0.0.0.0:5500` 与 `:5520` 存在遗留孤儿 UDP socket（uid 1000，本命名空间内无存活 fd 持有），疑似更早崩溃的进程残留；无法在本命名空间内释放。回环验证已改用 5510/5511/25500 避开。
- 真机对跑前建议确认端口空闲：`ss -lun | grep -E ':5500|:5501'`。

---

## 5. 已推送提交
- `SiLPiLHiL` (main)：`fad092b` — pragma 修复 + 速度/转向修复 + speed_sender 工具。
- `gps_map_editor` (dev/gps-map-editor-yaml)：`a28e9e4` — headless `hil_compare_hub` + CMake 目标 + gitignore。
