# RTK 仿真环境配置与操作对应表

> 日期：2026-12-23（按当前自定义 RViz 面板源码复核）  
> 范围：Docker 环境启动、RViz 启动后的面板按钮、命令行等价操作与验收清单  
> 关联文档：[rtk_stage4_manual.md](rtk_stage4_manual.md)（主流程）、[rtk_rviz_panel_buttons.md](rtk_rviz_panel_buttons.md)（按钮详解）

> **当前结论**：原步骤 3 及之后的初始化、导航、闸机和控速操作，已经集成到自定义 RViz 面板。正常 GUI 验证时优先使用 RViz；命令行仅用于等价验证、异常排查和自动化测试，不是每次操作的必需步骤。

---

## 1. 环境准备

### 1.1 宿主机配置

```bash
# 允许本地 Docker 容器访问 X11
xhost +local:
```

### 1.2 启动 autoware_sim 容器

```bash
docker run -d --rm --name autoware_sim \
  --network host \
  --entrypoint bash \
  -e DISPLAY=:0 \
  -e QT_X11_NO_MITSHM=1 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  autoware-sim:custom \
  -lc 'sleep infinity'
```

**关键挂载说明：**

| 宿主机路径 | 容器路径 | 用途 |
|-----------|---------|------|
| `/home/wayne/.cache/awtest/data` | `/home/aw/autoware_data` | lanelet2 地图（`sample-map-planning`） |
| `/home/wayne/.cache/awtest/ws` | `/home/aw/ws` | Autoware 工作空间（含 `.hdmap` 地图） |
| `/home/wayne/.cache/awtest/cyclonedds-wlan.xml` | `/cyclonedds.xml` | DDS 配置（绑定 `wlo1` 网卡） |

### 1.3 DDS 配置核对

当前容器通过 `-e CYCLONEDDS_URI=file:///cyclonedds.xml` 和只读挂载 `cyclonedds-wlan.xml:/cyclonedds.xml:ro` 使用专用 DDS 配置。不要在容器内执行 `unset CYCLONEDDS_URI`，否则会退回默认 DDS 环境，可能重新遇到 `lo` 无组播能力、`rmw_create_node` 创建 domain 失败或节点互相不可见的问题。

当前 `cyclonedds-wlan.xml` 中实际绑定的网卡是 `wlo1`。后续若宿主机无线网卡改名为 `wlan0`，必须同步修改该文件并重建/重启容器，否则 DDS 接口配置会失效。

```bash
ip -br link
grep -n "NetworkInterface" /home/wayne/.cache/awtest/cyclonedds-wlan.xml
docker exec autoware_sim printenv CYCLONEDDS_URI
docker exec autoware_sim test -r /cyclonedds.xml && echo DDS_CONFIG_OK
```

### 1.4 进入容器

```bash
docker exec -it -u aw autoware_sim bash
```

---

## 2. 启动 RTK 仿真（单一实例）

### 2.1 清理重复进程（可选但推荐）

```bash
# 检查是否有残留 launch
ps -eo pid,ppid,cmd | grep "ros2 launch" | grep -v grep

# 检查是否有孤儿节点（父进程=1）
ps -eo pid,ppid,cmd | awk '$2==1' | grep -iE "autoware|rtk_" | grep -v defunct | grep -v grep

# 如有孤儿节点，清理
for p in $(ps -eo pid,ppid,cmd | awk '$2==1' | grep -iE "autoware|rtk_|component_container|rviz2|robot_state_publisher" | awk '{print $1}'); do
  kill -TERM "$p"
done
sleep 3
```

### 2.2 启动 launch（容器内）

```bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  launch_rviz:=true
```

**期望日志：**
```
[INFO] [rtk_waypoint_follower]: rtk waypoint follower ready: rtk_demo_debug, 12346 waypoints, 2468.92 m, 10.0 Hz
```

RViz 窗口自动弹出，显示：
- **FullRoute**：完整调试路线（2468.92 m）
- **KeyPoints**：START / GATE LEFT / GATE RIGHT / GOAL 标注
- **RTK Nav 面板**：右侧控制面板

---

## 3. 初始化与启动流程

### 3.1 初始位姿自动发布（已自动完成）

> **2026-12-23 更新**：`rtk_waypoint_follower` 现在在节点启动后 5 秒自动发布 `/initialpose`，将仿真车辆放到轨迹起点（`(-323.9, 80.5)`）。`reset` 和 `next_round` 也会重新发布初始位姿。
>
> **验证方法**：启动后等待约 8 秒，执行：
> ```bash
> ros2 topic echo /localization/initialization_state --once
> ```
> 期望输出：`state: 3`（已初始化）。如果 `state: 1`，说明 DDS 发现尚未完成，可手动执行下方命令。

**手动设置初始位姿**（自动发布失败或需要调整位置时）：

**RViz 操作**：在 RViz 左侧工具栏点击 `2D Pose Estimate`，在地图起点附近按住鼠标左键并拖到目标航向后松开，即发布一次初始位姿。

**命令行操作**（GUI 不便时用于等价验证；连发可避免 DDS 发现延迟）：

```bash
ros2 topic pub -r 5 -t 10 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: -323.9, y: 80.5, z: 0.0}, orientation: {w: 1.0, x: 0.0, y: 0.0, z: 0.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0.068,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}"
```

**验证**：

```bash
ros2 topic echo /localization/initialization_state --once
```

期望输出：`state: 3`（已初始化）

**失败表现**：
- 仿真器日志持续打印 `waiting initialization...`
- 车辆无法移动，即使切 AUTONOMOUS 也无效

---

### 3.2 启动导航

**RViz 操作**：点击 `Start navigation` 按钮。该按钮已经封装“启动导航 + 请求 AUTONOMOUS + 失败重试”，正常流程不需要再单独切换操作模式。

**命令行操作**：

```bash
ros2 service call /rtk_nav/start std_srvs/srv/Trigger
```

**按钮行为**（源码实现）：
1. 调用 `/rtk_nav/start` 服务
2. 解除暂停（`paused=false`）
3. 400 ms 后自动请求 AUTONOMOUS 模式
4. 1.5 s 后若未切换成功，再重试一次

**验证**：

```bash
ros2 topic echo /rtk_nav/status --once
```

期望字段：
- `started: true`
- `paused: false`
- `index` 开始增长

---

### 3.3 切换到 AUTONOMOUS 模式

**RViz 操作**：`Start navigation` 按钮会在 400 ms 后自动请求 AUTONOMOUS；如果仍未进入 `AUTO`，1.5 s 后再重试一次。只有命令行单独调用 `/rtk_nav/start` 时，才需要额外执行以下模式切换。

**命令行操作**（手动切换）：

```bash
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode
```

**前提条件**：
1. 已设置初始位姿（`initialization_state: 3`）
2. 已启动导航（`/rtk_nav/start` 已调用）
3. RTK follower 正在发布 `/planning/trajectory`

**失败表现**：
- 返回 `success: False, message='The target mode is not available'`
- 车辆状态行显示 `mode STOP`

**排查顺序**：
```bash
# 1. 检查 AUTONOMOUS 可用性
ros2 topic echo /system/operation_mode/availability --once | grep autonomous

# 2. 检查诊断图错误节点
ros2 topic echo /diagnostics_graph/status --once
ros2 topic echo /diagnostics_graph/struct --once

# 3. 常见问题：
#    - duplicated_node_checker = ERROR（重复 launch）
#    - localization/state = ERROR（未初始化）
#    - control_command_gate timeout（导航未启动）
```

---

## 4. RViz 面板按钮与命令行对应表

> 说明：下表中的“命令行等价”用于证明按钮背后的真实接口，或用于 GUI 故障时替代操作。日常验证请优先通过 RViz 面板执行，避免命令行重复请求导致时序差异。

### 4.1 导航控制

| RViz 按钮 | 命令行等价 | 话题/服务 | 备注 |
|-----------|-----------|----------|------|
| `Start navigation` | `ros2 service call /rtk_nav/start std_srvs/srv/Trigger` | `/rtk_nav/start` | 自动切 AUTONOMOUS（400ms+1.5s 重试） |
| `Reset` | `ros2 service call /rtk_nav/reset std_srvs/srv/Trigger` | `/rtk_nav/reset` | 清进度/闸机，不移动车辆 |
| `Pause` / `Resume` | `ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true/false}"` | `/rtk_nav/set_pause` | 同一按钮切换文本 |
| `Next round` | `ros2 service call /rtk_nav/next_round std_srvs/srv/Trigger` | `/rtk_nav/next_round` | 车辆回起点，保持暂停 |
| `Recover to start` | 见下方组合命令 | 多个服务组合 | 暂停 → STOP → 回起点 |

**`Recover to start` 命令行等价**：

```bash
# 1. 暂停
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true}"

# 2. 切 STOP
ros2 service call /api/operation_mode/change_to_stop autoware_adapi_v1_msgs/srv/ChangeOperationMode

sleep 2

# 3. 回起点
ros2 service call /rtk_nav/next_round std_srvs/srv/Trigger
```

---

### 4.2 起终点设置

| RViz 按钮 | 命令行等价 | 话题 | 备注 |
|-----------|-----------|------|------|
| `Start:` 输入 + `Set` | `ros2 topic pub --once /rtk_nav/set_start std_msgs/msg/Int32 "{data: <index>}"` | `/rtk_nav/set_start` | 不传送车辆 |
| `End:` 输入 + `Set` | `ros2 topic pub --once /rtk_nav/set_end std_msgs/msg/Int32 "{data: <index>}"` | `/rtk_nav/set_end` | 超出范围自动钳制 |

---

### 4.3 地图切换

| RViz 按钮 | 命令行等价 | 话题 | 备注 |
|-----------|-----------|------|------|
| `Map:` 下拉框 | 由 `/rtk_nav/map_list` 自动填充 | `/rtk_nav/map_list` | Transient Local QoS |
| `Apply map` | `ros2 topic pub --once /rtk_nav/load_map std_msgs/msg/String "{data: <full_path>}"` | `/rtk_nav/load_map` | 自动回起点，保持暂停 |

**查看可用地图列表**：

```bash
ros2 topic echo /rtk_nav/map_list --once --field data
```

返回 JSON 格式，包含每个地图的 `file`、`path`、`valid`、`waypoints`、`length`、`bounds`。

---

### 4.4 闸机控制

| RViz 按钮 | 命令行等价 | 话题 | 触发条件 |
|-----------|-----------|------|---------|
| `Open left gate` | `ros2 topic pub --once /gate/open std_msgs/msg/String "{data: left}"` | `/gate/open` | 仅 `gates.left=waiting` 时可点 |
| `Open right gate` | `ros2 topic pub --once /gate/open std_msgs/msg/String "{data: right}"` | `/gate/open` | 仅 `gates.right=waiting` 时可点 |

**按钮颜色含义**：
- 灰色：`idle`（未接近或已放行）
- 红色：`waiting`（等待确认，可点击）
- 绿色：`open`（已放行，禁用）

**确认范围**：距闸机零点 `-4 m ~ +30 m` 内触发 `waiting` 状态。

---

### 4.5 速度控制（键盘限速）

首次点击 `-` / `+` 时，面板会自动检查 `/keyboard_speed_control`；若不存在，则后台启动：

```bash
ros2 run keyboard_speed_control keyboard_speed_node \
  --ros-args -p enable_keyboard_stdin:=false
```

该后台进程由 RViz 持有，输出被丢弃；节点启动后约 1.8 s 会补发一次目标速度和使能，降低 DDS 发现阶段的丢消息影响。

| RViz 按钮 | 命令行等价 | 话题 | 备注 |
|-----------|-----------|------|------|
| `-` | `ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: <speed>}"` | `/keyboard_speed/target_speed` | 首次点击自动拉起 `keyboard_speed_control` 节点 |
| `+` | 同上 | 同上 | 每次 ±0.5 m/s，范围 0~10 m/s |
| `Auto` | `ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: false}"` | `/keyboard_speed/enable` | 恢复规划速度 |

**手动启动键盘节点**（仅在需要查看节点日志或使用终端按键时）：

```bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 run keyboard_speed_control keyboard_speed_node
```

按键：`w/s` 每次 ±0.5 m/s，空格切换键盘/自动，`0` 立即停车，`r` 复位，`q` 退出。

**验证节点是否运行**：

```bash
ros2 node list | grep keyboard_speed_control
ros2 topic echo /keyboard_speed/target_speed --once
```

---

### 4.6 视图控制

| RViz 按钮 | 功能 | 实现方式 |
|-----------|------|---------|
| `Fit route / reset view` | 恢复正向全路线视图 | 按地图包围盒计算 Scale 和中心，修复负 Scale 导致的倒置 |

**手动视图操作**（TopDownOrtho）：
- 左键拖拽：绕 Z 轴旋转（文字会跟着转）
- 中键/Shift+左键：平移
- 滚轮/右键拖拽：缩放

**画面倒置时**：点击 `Fit route / reset view`，或手动把 `Views → Current View → Scale` 改为正数。

---

## 5. 状态监控与诊断

### 5.1 RTK 导航状态

```bash
ros2 topic echo /rtk_nav/status --once
```

**关键字段**：
- `map` / `map_file`：当前地图名/文件
- `index` / `s`：当前 waypoint 索引 / 累计里程
- `start` / `end`：本轮起点/终点索引
- `started` / `paused` / `goal_reached`：运行状态
- `gates.left/right`：闸机状态（`idle/waiting/open`）
- `opened_gates`：已放行闸机列表

---

### 5.2 操作模式状态

```bash
ros2 topic echo /api/operation_mode/state --once
```

**关键字段**：
- `mode`：`1`=STOP, `2`=AUTONOMOUS, `3`=LOCAL, `4`=REMOTE
- `is_autonomous_mode_available`：是否可切 AUTONOMOUS

---

### 5.3 车辆状态

```bash
ros2 topic echo /vehicle/status/velocity_status --once | grep longitudinal
ros2 topic echo /vehicle/status/steering_status --once
ros2 topic echo /vehicle/status/gear_status --once
```

---

### 5.4 诊断图（排查模式切换失败）

```bash
# 查看诊断图结构
ros2 topic echo /diagnostics_graph/struct --once

# 查看各节点状态
ros2 topic echo /diagnostics_graph/status --once

# 查看具体诊断消息
ros2 topic echo /diagnostics --once
```

**常见错误节点**：
- `/autoware/system/duplicated_node_checker`：重复 launch
- `/autoware/localization/state`：未初始化
- `/autoware/control/node_alive_monitoring/control_command_gate`：控制命令超时
- `/autoware/modes/autonomous/available`：AUTONOMOUS 不可用

---

## 6. 故障排查速查表

| 现象 | 可能原因 | 解决方法 |
|------|---------|---------|
| 车辆不动，`started:true` | 未设置初始位姿 | 发 `/initialpose`，检查 `initialization_state: 3` |
| 车辆不动，`mode STOP` | 未切 AUTONOMOUS | 手动调用 `change_to_autonomous` 服务 |
| `change_to_autonomous` 返回失败 | 诊断图有 ERROR | 检查 `/diagnostics_graph/status`，常见：重复节点、控制超时 |
| `duplicated_node_checker = ERROR` | 多个 launch 实例 | 清理孤儿进程，只保留一个 launch |
| `waiting initialization...` 持续打印 | 初始位姿未发送或 DDS 发现未完成 | 连发 `/initialpose`（`-r 5 -t 10`） |
| 面板按钮灰色不可点 | 运行中保护 | 先 `Pause`，或等 `goal_reached` |
| 闸机按钮一直灰色 | 未进入确认范围（`-4m~+30m`） | 车辆靠近闸机后变红 |
| 切图后地图不显示 | YAML/HDMAP 格式错误 | 检查 `/rtk_nav/map_list` 的 `valid` 字段 |
| 键盘限速无效 | 节点未启动 | 点 `+`/`-` 自动拉起，或手动启动节点 |
| 画面/文字倒置 | 滚轮缩放导致负 Scale | 点 `Fit route / reset view` |

---

## 7. 完整操作流程（从零开始）

### 7.1 宿主机

```bash
# 1. 允许 X11 访问
xhost +local:

# 2. 启动容器
docker run -d --rm --name autoware_sim \
  --network host --entrypoint bash \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  autoware-sim:custom -lc 'sleep infinity'

# 3. 进入容器
docker exec -it -u aw autoware_sim bash
```

### 7.2 容器内

```bash
# 4. Source 环境
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 5. 启动 launch（单一实例）
ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/src/local/tools/gps_map_editor/map/demo_waypoints_debug_match1212.hdmap \
  launch_rviz:=true
```

**等待 RViz 窗口弹出，RTK Nav 面板显示 `waiting for status...`。**

确认插件和环境：

```bash
ros2 node list | grep -E '^/rviz$|rtk_waypoint_follower|keyboard_speed_control'
ros2 topic echo /rtk_nav/status --once
ros2 topic echo /rtk_nav/map_list --once --field data
```

### 7.3 初始化：优先使用 RViz

当前 GUI 流程应在 RViz 左侧点击 `2D Pose Estimate`，在 `.hdmap` 起点设置位姿，然后确认：

```bash
ros2 topic echo /localization/initialization_state --once
```

期望为 `state: 3`。若 GUI 点击未触发，或 DDS 尚未发现 `/initialpose` 订阅方，再从容器内新终端执行以下命令：

```bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash

# 仅在 RViz 的 2D Pose Estimate 未生效时执行；不要与 GUI 同时反复点击
ros2 topic pub -r 5 -t 10 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: -323.9, y: 80.5, z: 0.0}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0.068,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}"

# 验证初始化完成
ros2 topic echo /localization/initialization_state --once
```

### 7.4 RViz 面板操作（主操作入口）

```
9. 确认 RViz 中 FullRoute / KeyPoints 已显示，RTK Nav 面板已收到状态
10. 点击 Start navigation
   - 按钮变灰（运行中）
   - 400ms 后自动请求 AUTONOMOUS
   - 1.5s 后仍为 STOP 时再重试一次
   - 车辆开始移动，速度行显示 mode AUTO

11. 观察车辆沿路线行驶
    - 接近闸机时按钮变红
    - 点击 Open left/right gate 放行

12. 如需暂停：点击 Pause
    - 车辆停稳
    - 按钮文本变为 Resume

13. 如需回起点：点击 Recover to start
    - 车辆传送回地图起点
    - 状态变为 paused:true, mode STOP

14. 如需新一轮：点击 Next round
    - 清进度和闸机状态
    - 车辆回起点，保持暂停
    - 再点 Start navigation 开始
```

---

## 8. 关键源码参考

| 文件 | 功能 |
|------|------|
| `rtk_rviz_plugin/src/rtk_nav_panel.cpp` | 面板实现（666 行） |
| `rtk_planner/src/rtk_waypoint_follower.cpp` | 轨迹发布、闸机逻辑 |
| `rtk_map/src/interpolation.cpp` | POI 到 waypoint 匹配 |
| `autoware_simple_planning_simulator/src/simple_planning_simulator_core.cpp` | 仿真器初始化判断 |

---

## 9. 逐项验收清单

以下命令均在宿主机执行，通过 `docker exec` 进入当前 `autoware_sim` 容器。每条命令旁记录“通过/失败/实际输出”，失败时先停止重复点击按钮，再收集对应状态。

```bash
# A. 容器和 DDS
docker inspect autoware_sim --format '{{.State.Status}} {{.Config.User}}'
docker exec autoware_sim printenv CYCLONEDDS_URI
docker exec autoware_sim test -r /cyclonedds.xml && echo DDS_CONFIG_OK

# B. 单一实例和核心节点
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ps -eo pid,ppid,cmd | grep "ros2 launch rtk_demos" | grep -v grep'
docker exec autoware_sim bash -lc "source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 node list | grep -E '^/rviz$|rtk_waypoint_follower|keyboard_speed_control'"
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /rtk_nav/status --once'

# C. 地图与 RViz 显示
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /rtk_nav/map_list --once --field data'
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /rtk_nav/full_route --once --no-arr | head -20'

# D. 初始位姿（RViz 2D Pose Estimate 后执行）
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /localization/initialization_state --once'

# E. Start navigation 后
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /rtk_nav/status --once'
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /api/operation_mode/state --once | grep -E "mode|autonomous"'
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /vehicle/status/velocity_status --once | grep longitudinal'

# F. 闸机：只有 status.gates.left/right 为 waiting 时测试
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /rtk_nav/status --once'
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; timeout 5 ros2 topic echo /gate/open'

# G. 控速：点击 + / - / Auto 后
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 node list | grep keyboard_speed_control'
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /keyboard_speed/target_speed --once'
docker exec autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/aw/ws/autoware/install/setup.bash; ros2 topic echo /planning/scenario_planning/max_velocity --once'
```

推荐验收顺序：先验证 A-D，确认环境、地图和初始化；再验证 E 的车辆运动；随后在闸机点验证 F；最后验证 G，避免控速节点状态影响起步判断。

---

## 10. 附录：DDS 配置说明

**文件**：`/home/wayne/.cache/awtest/cyclonedds-wlan.xml`

**作用**：绑定 Docker 容器内的 DDS 通信到宿主机的 `wlo1` 网卡（有组播能力），避免默认的 `lo` 网卡导致 `rmw_create_node failed`。

**关键配置**：
```xml
<Interface><name>wlo1</name></Interface>
<AllowMulticast>false</AllowMulticast>
```

**验证**：
```bash
# 容器内检查 DDS 是否正常工作
ros2 node list  # 应列出节点，无错误
ros2 topic list  # 应列出话题
```

---

**文档维护**：本文档基于 2026-12-23 的实际调试结果整理，与 `rtk_stage4_manual.md` 和 `rtk_rviz_panel_buttons.md` 互为补充。遇到新的故障模式或操作变更时，请同步更新本文档。
