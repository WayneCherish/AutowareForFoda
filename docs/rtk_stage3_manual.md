# RTK-Waypoint 阶段 3+ 调试手册

> 前置：阶段 0（脚手架）、阶段 1（RTK 定位 + lanelet-only 仿真）、阶段 2（地图格式 / 插值 / 校验）均已验收。
> 环境、容器、编译屏蔽等通用步骤见 [rtk_phase0_manual.md](rtk_phase0_manual.md)，本手册不再重复。
>
> 本手册用于记录 **阶段 3（轨迹发布 + RViz 交互）** 与 **阶段 4（demo 地图 + 端到端）** 的开发调试过程。
> 约定：🖥 宿主机 / 🐳 容器；每条命令给期望与验收；实测结果直接贴在对应小节末尾。

---

## 1. 当前状态

| 项 | 状态 |
|---|---|
| 阶段 2 示例地图校验（`rtk_map_tool --stats`） | ✅ 已测试（2026-12-10，见 phase0 手册 §9.3） |
| `rtk_planner` waypoint_follower | ✅ 已实现并验证（2026-12-10） |
| `rtk_rviz_plugin` 面板（暂停/设起点/闸机） | ✅ 已实现，RViz 加载成功（按钮行为等价于已实测的服务/话题） |
| 阶段 3 集成 launch（关闭上游 planning + 专用诊断图） | ✅ 已实现并验证 |
| 阶段 4 demo 地图生成 / 端到端 | ⏳ 未开始 |

---

## 2. 接口约定（阶段 3）

| 接口 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/planning/trajectory` | `autoware_planning_msgs/msg/Trajectory` | 发布 10 Hz | 直接作为控制层输入，绕过 behavior/motion planner |
| `/rtk_nav/set_pause` | `std_srvs/srv/SetBool` | 订阅 | `data:true` 停车（速度全置 0），`false` 恢复 |
| `/rtk_nav/set_start` | `std_msgs/msg/Int32` | 订阅 | waypoint index，从该点开始发布轨迹 |
| `/gate/open` | `std_msgs/msg/String` | 订阅 | `data: left` / `right`，放行对应 `gate_wait` POI |
| `/rtk_nav/status` | `std_msgs/msg/String` | 发布 1 Hz | JSON 文本：`index/s/paused/segment/opened_gates` |

节点参数（`rtk_planner`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `map_path` | 空 | waypoint YAML 路径（必填） |
| `waypoint_interval_m` | 0.20 | 插值间距 |
| `publish_rate_hz` | 10.0 | 轨迹发布频率 |
| `frame_id` | `map` | 轨迹坐标系 |

---

## 3. 代码结构（计划）

```
rtk_planner/
  src/rtk_waypoint_follower.cpp   # 地图加载 → 轨迹发布 → 暂停/设起点/闸机
rtk_rviz_plugin/
  src/rtk_nav_panel.cpp           # 面板：暂停/继续、起点 index、闸机开门、状态显示
rtk_demos/
  launch/rtk_nav.launch.xml       # rtk_simulation(launch_planning=false) + waypoint_follower
  config/diagnostics/rtk-main.yaml  # RTK 专用诊断图（AUTONOMOUS 不要求上游 planning）
```

关键点：

1. `rtk_simulation.launch.xml` 增加 `launch_planning` 参数并透传给 `autoware.launch.xml`；阶段 3 传 `false`，避免上游 planner 同时向 `/planning/trajectory` 发布。
2. `rtk_planner` 直接复用 `rtk_map::load_map()`（`rtk_map_lib` 已 install/export：`ament_export_targets(rtk_map_lib_targets HAS_LIBRARY_TARGET)`）。
3. 闸机逻辑：`gate_wait` 类型 POI 吸附的 waypoint 速度置 0；收到 `/gate/open {id}` 后，后续轨迹恢复该点原速度。
4. 设起点：`/rtk_nav/set_start` 只裁剪发布的 waypoint 区间（开环），阶段 4 再接定位反馈做闭环进度。
5. **诊断图**：关闭上游 planning 后 `/autoware/planning` 诊断必然 ERROR，而 AUTONOMOUS 可用性依赖它；若沿用 `autoware-main.yaml`，ADAPI 拒绝切换且 MRM 触发舒适停车。`rtk-main.yaml` 只是把 planning 从 `/autoware/modes/autonomous`（及 pull_over / comfortable_stop）的依赖中移除，其余诊断保持不变；轨迹安全仍由 control 侧 `control_validator` 和 engage 检查保证。

---

## 4. 构建

🖥 宿主机进入编译容器：

```bash
docker exec -it -u aw aw_dev bash
```

🐳 容器 `aw_dev` 内编译：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/aw/ws/autoware
colcon build --symlink-install \
  --packages-select rtk_map rtk_planner rtk_rviz_plugin rtk_demos \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

期望：`Summary: 4 packages finished`。

---

## 5. 启动与验证

### 5.1 🐳 启动（阶段 3 集成）

```bash
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/maps/example_waypoints.yaml
```

> 注：`map_path` 是 lanelet2（仿真/车辆模型用），`waypoint_map` 是 RTK waypoint 地图；阶段 4 两者坐标需对齐。
> `rtk_nav.launch.xml` 默认 `launch_rviz=true`、`diagnostic_graph_aggregator_graph_path=$(find-pkg-share rtk_demos)/config/diagnostics/rtk-main.yaml`，无需额外传参。

期望：RViz 弹出；`/planning/trajectory` 有输出；上游 planning 节点不存在。

> **已知问题**：RViz 右下角 RTK Nav 面板中文显示为方框（□），因 Qt5 默认字体不支持中文。解决方案：
> 1. 容器内安装中文字体：`apt-get install -y fonts-wqy-zenhei`；（先采用这个方法也出了问题，2026年12月10日，容器关闭后需要重新安装吗？直接改为英文字吧）
aw@wayne-NUC:~/ws/autoware$ sudo apt-get install -y fonts-wqy-zenhei
Reading package lists... Done
Building dependency tree... Building dependency tree... Building dependency tree... Building dependency tree... Building dependency tree... Done
Reading state information...Reading state information...Reading state information... Done
Package fonts-wqy-zenhei is not available, but is referred to by another package.
This may mean that the package is missing, has been obsoleted, or
is only available from another source

E: Package 'fonts-wqy-zenhei' has no installation candidate
> 2. 或在 `rtk_nav_panel.cpp` 中设置全局字体：`QFont font("WenQuanYi Zen Hei"); qApp->setFont(font);`。
> 英文/数字显示正常，功能不受影响。

### 5.2 🐳 轨迹频率

```bash
ros2 topic hz /planning/trajectory
```

期望：约 10 Hz；`frame_id=map`；点数 = 地图 waypoint 数（设起点后为其后续点数）。

实测（2026-12-10）：

```text
average rate: 10.000
        min: 0.099s max: 0.101s std dev: 0.00013s window: 324
average rate: 10.000
        min: 0.099s max: 0.101s std dev: 0.00013s window: 334
average rate: 10.000
        min: 0.099s max: 0.101s std dev: 0.00013s window: 344
```
        
### 5.3 🐳 暂停 / 继续

```bash
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /planning/trajectory --once   # 所有点 longitudinal_velocity_mps 应为 0
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: false}"
```

验收：暂停后车辆减速停止；恢复后继续行驶。

### 5.4 🐳 设起点

```bash
ros2 topic pub --once /rtk_nav/set_start std_msgs/msg/Int32 "{data: 100}"
```

验收：轨迹首点变为第 100 个 waypoint（`s ≈ 20.0 m`）；车辆从该点附近起步。

### 5.5 🐳 闸机放行

```bash
ros2 topic pub --once /gate/open std_msgs/msg/String "{data: left}"
```

验收：`gate_left_in` 处速度由 0 恢复为所在 segment 限速；车辆通过。

### 5.6 🐳 状态

```bash
ros2 topic echo /rtk_nav/status --once
```

期望示例：

```json
{"index":100,"s":20.0,"paused":false,"segment":"main_lane","opened_gates":["left"]}
```

---

## 6. 阶段 3 验收清单

| 验收项 | 命令 | 结果 |
|---|---|---|
| 轨迹 10 Hz | `ros2 topic hz /planning/trajectory` | ✅ average 10.000，min 0.100 / max 0.100 |
| 暂停后车停 | §5.3 | ✅ 3.36 → 0 m/s，恢复后 2.79 m/s |
| 设起点后从该点起步 | §5.4 | ✅ 121 点，首点 x=20.0（s=20.0） |
| 闸机开门后放行 | §5.5 | ✅ 静止在闸机，放行后 3.13 m/s 再次行驶 |
| RViz 面板按钮可用 | 面板操作 | ✅ 面板加载成功（日志 `RTK nav panel initialized`）；按钮下发与 §5.2~5.5 已实测接口一致 |

---

## 7. 阶段 4 预告

- `rtk_demos/scripts/gen_demo_map.py` 参数化生成 plan §7 的 3 km demo 地图。
- 端到端：出车位 → 汇入 → 主道 → 闸机 → 场站矩形 → 闸机 → 返回 → 倒车入位。
- 需补齐：定位反馈闭环进度、轨迹裁剪窗口、倒车段控制（gear=REVERSE）、waypoint 地图与 lanelet2 坐标对齐。
- 阶段 3 实测遗留：
  - 起点停车位速度为 0，需实现"出车位"触发（当前测试用 `set_start` 跳过）。
  - 倒车段当前按正向速度发布，车辆正向驶入车位（终点 (36,8) 仍能到达），阶段 4 改为倒车。

---

## 8. 调试记录

### 8.1 2026-12-10 环境确认

- 阶段 2 示例地图已验收（见 phase0 手册 §9.3）。
- 本手册创建，阶段 3 代码已实现并完成初步验证。

### 8.2 2026-12-10 编译与无头接口验证

🐳 `aw_dev`：

```text
Starting >>> rtk_map
Finished <<< rtk_map [0.62s]
Starting >>> rtk_planner
Finished <<< rtk_planner [15.6s]
Starting >>> rtk_demos
Finished <<< rtk_demos [1.23s]
Summary: 3 packages finished [19.3s]
```

`rtk_rviz_plugin` 单独编译：`Summary: 1 package finished [17.6s]`。

🐳 `autoware_sim`（`launch_rviz:=false`）：

```text
$ ros2 topic info /planning/trajectory
Type: autoware_planning_msgs/msg/Trajectory
Publisher count: 1
Subscription count: 8

$ timeout 8 ros2 topic hz /planning/trajectory
average rate: 10.000
	min: 0.100s max: 0.100s std dev: 0.00006s window: 64
```

轨迹内容（`--truncate-length 1000`）：

```text
header.frame_id: map
第一点: x=0.0 y=0.0 yaw=0 (w=1.0)
normal:      points=221 zeros=3      # s=0 停车位 / s=26 闸机 / s=44 终点
pause=true:  points=221 zeros=221    # 所有 longitudinal_velocity_mps=0
pause=false: points=221 zeros=3
set_start=100: points=121 zeros=2, 首点 x=20.0
gate/open left: zeros=1              # 闸机点速度恢复
status: {"index":100,"s":20,"paused":false,"segment":"main_lane","opened_gates":["left"]}
```

### 8.3 2026-12-10 车辆实际行驶验证

```text
初始位姿: (6.03, 0.01, yaw=0)，set_start=30（s=6.0，main_lane）
change_to_autonomous: success=True
velocity: 2.21 → 2.44 m/s（向 3.0 加速）

暂停后: longitudinal_velocity = 0.0
恢复后: longitudinal_velocity = 2.79 m/s（另一次 3.08 m/s）

闸机（未开门）: 车辆停在 s≈26 附近，速度 0
/gate/open left 后: 3.13 m/s → 减速停在终点停车位 (x=35.6, y=7.6)
```

### 8.4 踩坑与修正

1. ❌ ~~`launch_planning=false` 后直接调用 `/api/operation_mode/change_to_autonomous`~~
   现象：`The target mode is not available`，`/system/operation_mode/availability` 中 `autonomous: false`。
   原因：`autoware-main.yaml` 中 `/autoware/modes/autonomous` 依赖 `/autoware/planning`；上游 planning 未启动，诊断 ERROR。
   修正：新增 `rtk_demos/config/diagnostics/rtk-main.yaml`（仅移除 planning 依赖），经 `diagnostic_graph_aggregator_graph_path` 传入。修正后 `autonomous: true`，ADAPI 切换成功。

2. ❌ ~~绕过 ADAPI，直接调用 `/system/operation_mode/change_operation_mode {mode: 2}`~~
   现象：切换成功（`mode: 2`），但 MRM 仍进入舒适停车，车速恒 0。
   原因：MRM 依据 `/system/operation_mode/availability` 判断当前模式是否可用；availability 仍为 false。绕过 ADAPI 不能绕过 MRM。
   结论：不要绕过 ADAPI，必须让诊断图给出 `autonomous: true`。

3. ❌ ~~从 `set_start=0` 直接起步~~
   现象：AUTONOMOUS 已切换，车辆不动。
   原因：`s=0` 为 `parking_start`（停车类 POI），轨迹速度 0。
   修正：测试时用 `set_start=30`（`s=6.0`）+ 初始位姿 `(6.0, 0)`；阶段 4 需实现"出车位"触发逻辑。

4. ❌ ~~RViz 面板加载报 `undefined symbol: _ZTVN15rtk_rviz_plugin11RtkNavPanelE`~~
   原因：缺少 `PLUGINLIB_EXPORT_CLASS`，且头文件未加入 AUTOMOC 扫描。
   修正：`src/rtk_nav_panel.cpp` 末尾加 `PLUGINLIB_EXPORT_CLASS(rtk_rviz_plugin::RtkNavPanel, rviz_common::Panel)`；`add_library` 源列表加入 `include/rtk_rviz_plugin/rtk_nav_panel.hpp`。修正后日志出现 `RTK nav panel initialized`。

5. ⚠️ 倒车段（`reverse_parking`）当前按正向速度发布，车辆会正向驶入车位；阶段 4 需按 `reverse` 标记设置倒车控制。

---

## 附录：常见问题（阶段 3 起）

| 现象 | 原因 | 处理 |
|---|---|---|
| `/planning/trajectory` 有两个发布者 | 未关闭上游 planning | `rtk_nav.launch.xml` 传 `launch_planning:=false` |
| 车辆不动，但轨迹正常 | 未切 AUTONOMOUS / 未 engage | 先 `ros2 topic pub /initialpose` 初始化，再 `change_to_autonomous` |
| 设起点后车往反方向走 | 开环裁剪，控制器就近吸附 | 起点选车辆前方；阶段 4 接定位反馈 |
