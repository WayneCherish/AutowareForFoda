# Autoware 自定义 RViz · 配置与修复记录

> 对象：`keyboard_speed_controller` 自带的 `keyboard_demo.rviz`
> 环境：Autoware 2.0 universe（镜像 `ghcr.io/autowarefoundation/autoware:universe-jazzy`）
> 配套：`Autoware_节点开发教程_键盘控速.md`（开发）、`Autoware_键盘控速_调试手册.md`（调试）
> 本文只讲 **RViz 这一层**：改了什么、为什么改、怎么验证、出问题怎么查。

---

## 0. 一句话结论

自定义 RViz 的修复都不是"仿真/规划坏了"，而是**可视化图层缺失或配置错类型**。原则是：

- **能复用就复用**：直接用官方 `autoware.rviz` 里的显示插件与话题，不造新轮子；
- **只补必要图层**：地图、车辆、位姿、路线、目标、轨迹，够用即可；
- **QoS 必须和发布端对齐**：Autoware 大量话题是 `Transient Local + Reliable`，RViz 工具默认 `Volatile` 会收不到。

---

## 1. 文件位置与生效方式

| 用途 | 路径 |
|---|---|
| 源文件（**改这个**） | `/home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_controller/config/keyboard_demo.rviz` |
| 容器内同文件（bind mount） | `/home/aw/ws/autoware/src/local/keyboard_speed_controller/config/keyboard_demo.rviz` |
| launch 实际加载（install） | `/home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz` |

- `colcon build --symlink-install` 下，`install/` 里的是**指向 `src/` 的软链**，改 `src` 的 rviz 文件即可，**不用重新编译**。
- 宿主机 `/home/wayne/.cache/awtest/ws` ↔ 容器 `/home/aw/ws` 是同一份文件，IDE 改完容器立即可见。
- **注意**：如果在 RViz 界面里点了 `File → Save Config`，会覆盖这个文件。手工改的内容以最后一次保存为准。

---

## 2. 当前显示配置总览

### 2.1 图层（Displays）

| 显示名 | 类型 | 订阅话题 | 关键 QoS | 作用 |
|---|---|---|---|---|
| `Grid` | `rviz_default_plugins/Grid` | — | — | 参考网格 |
| `TF` | `rviz_default_plugins/TF` | — | — | 坐标树 |
| `PointCloudMap` | `PointCloud2` | `/map/pointcloud_map` | Transient Local + Reliable | 点云地图（Alpha 0.25） |
| `Lanelet2VectorMap` | `MarkerArray` | `/map/vector_map_marker` | Transient Local + Reliable | 矢量车道线（设点参考） |
| `VehicleModel` | `RobotModel` | `/robot_description` | Transient Local + Reliable | 车辆模型 |
| `CurrentPose` | `PoseWithCovariance` | `/simulation/debug/localization/pose_estimator/pose_with_covariance` | Volatile + Reliable | 当前位姿箭头 |
| `RouteArea` | `MarkerArray` | `/planning/mission_planning/route_marker` | Transient Local + Reliable | **全局路线**（车道着色） |
| `GoalPose` | `Pose` | `/planning/mission_planning/echo_back_goal_pose` | Volatile + Reliable | 目标点坐标轴 |
| `Trajectory` | `rviz_plugins/Trajectory` | `/planning/trajectory` | Volatile + Reliable | **局部规划轨迹** |
| `SteeringAngle` | `rviz_plugins/SteeringAngle` | `/vehicle/status/steering_status` | — | **方向盘转角**（deg） |
| `VelocityHistory` | `rviz_plugins/VelocityHistory` | `/localization/kinematic_state` | — | **速度历史色带** |
| `ConsoleMeter` | `rviz_plugins/ConsoleMeter` | 车辆状态话题 | — | **综合仪表**（速度/转向等） |

> `rviz_plugins/Trajectory` 是 Autoware 自带插件（官方 `autoware.rviz` 也用），**必须 source `/opt/autoware/setup.bash` 后启动 RViz**，否则插件加载失败、该图层报错。

### 2.2 面板（Panels）

左侧可点击面板，替代手敲服务命令：

| 面板名 | 类型（配置文件里的 Class） | 作用 | 背后调用 |
|---|---|---|---|
| `OperationMode` | `tier4_adapi_rviz_plugins::OperationModeDebugPanel` | 按钮切 AUTONOMOUS / STOP / LOCAL / REMOTE | `/api/operation_mode/change_to_autonomous` 等 5 个服务 |
| `Route` | `tier4_adapi_rviz_plugins::RoutePanel` | 清路线 / 设路线 | `/api/routing/clear_route`、`set_lanelet_route` |
| `AutowareState` | `rviz_plugins::AutowareStatePanel` | 车辆/路线/模式状态总览 | 订阅状态话题 |

> **档位（gear）没有现成 RViz 面板**。仿真里只需开始时设一次 `DRIVE(2)`，用 `/home/aw/ws/demo_reset.sh` 自动完成。

### 2.3 工具（Tools）

| 工具 | 类型 | 发布话题 | QoS |
|---|---|---|---|
| 2D Pose Estimate | `SetInitialPose` | `/initialpose` | Reliable + Volatile |
| 2D Goal Pose | `SetGoal` | `/planning/mission_planning/goal` | Reliable + Volatile |

### 2.4 视图与全局

| 项 | 值 | 说明 |
|---|---|---|
| Global Options → Fixed Frame | `map` | 所有显示以地图为基准 |
| Views → TopDownOrtho | Target Frame `map`、X 3880、Y 73815、Scale 10 | 俯视正交，便于对准车道设点 |
| Background | `48;48;48` | 深灰，衬车道线 |

---

## 3. 修复记录（问题 → 原因 → 做法 → 验证）

### 修复 1：没有矢量地图、无法俯视，点位对不准

- **现象**：RViz 只有点云，没有车道线，无法判断车头和路径方向；视角是 3D 透视，放点位置偏。
- **原因**：配置里没有矢量地图图层，视图不是俯视。
- **做法**：加 `MarkerArray` 订阅 `/map/vector_map_marker`（Transient Local + Reliable），打开 `lanelet direction`、`left/right_lane_bound`、`traffic_light` 等命名空间；视图改 `TopDownOrtho`。
- **验证**：`ros2 topic info /map/vector_map_marker` 订阅数 0→1，界面出现车道线。

### 修复 2：设了起始位姿却看不到车

- **现象**：拖完 2D Pose Estimate，车道对齐了但看不到车模型。
- **原因**：配置里没有车辆模型显示；`/robot_description` 订阅数为 0。
- **做法**：加 `RobotModel`，`Description Source: Topic`、话题 `/robot_description`、**Durability: Transient Local**（latched 消息必须 Persistent 才收得到）。
- **验证**：`ros2 topic info /robot_description` 订阅数 0→1，车模型出现。

### 修复 3：位姿箭头不显示 + 话题"一个话题多种类型"

- **现象**：`CurrentPose` 箭头一直不出；`ros2 topic echo /localization/kinematic_state` 报
  `contains more than one type: [PoseWithCovarianceStamped, Odometry]`。
- **原因**：`PoseWithCovariance` 显示订阅 `/localization/kinematic_state`，但该话题实际是 `nav_msgs/Odometry`。RViz 的这条订阅把错误类型带进了话题，造成类型冲突。
- **做法**：把该显示改指到**同类型**的仿真位姿话题
  `/simulation/debug/localization/pose_estimator/pose_with_covariance`（`PoseWithCovarianceStamped`）。
- **验证**：`ros2 topic echo /localization/kinematic_state` 恢复正常；位姿箭头随车移动。
- **注**：真实车辆没有这个仿真话题，实车应改用 `Odometry` 显示订阅 `/localization/kinematic_state`。

### 修复 4：设终点没有全局路线（核心问题）

- **现象**：起点能设，2D Goal Pose 点终点后没有任何路径出现，换几个位置都一样。
- **排查结论**（用命令行与抓包对照）：
  1. RViz 的 2D Goal Pose **确实把 `PoseStamped` 发到了** `/planning/mission_planning/goal`（抓包得到 `frame_id: map` 与坐标）；
  2. 用同一坐标命令行重发，`/api/routing/state` = `state: 2`（SET）、`/planning/trajectory` ≈ 10 Hz——**规划链路完全正常**；
  3. 真正原因：**`keyboard_demo.rviz` 没有任何显示全局路线/轨迹的图层**，所以规划出来了也看不见，被误判为"设不上"。
- **做法**：从官方 `autoware.rviz` 抄来三套显示加入配置：

```yaml
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: RouteArea
      Namespaces:
        goal_lanelets: true
        lane_start_bound: false
        left_lane_bound: false
        right_lane_bound: false
        route_lanelets: true
      Topic:
        Depth: 5
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /planning/mission_planning/route_marker
      Value: true
    - Class: rviz_default_plugins/Pose
      Axes Length: 1
      Axes Radius: 0.3
      Color: 255; 25; 0
      Enabled: true
      Head Length: 0.3
      Head Radius: 0.5
      Name: GoalPose
      Shaft Length: 3
      Shaft Radius: 0.2
      Shape: Axes
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /planning/mission_planning/echo_back_goal_pose
      Value: true
    - Class: rviz_plugins/Trajectory
      Color Border Vel Max: 3
      Enabled: true
      Name: Trajectory
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /planning/trajectory
      Value: true
      View Path:
        Alpha: 0.999
        Color: 0; 0; 0
        Constant Color: false
        Value: true
        Width: 2
      View Velocity:
        Alpha: 0.999
        Color: 0; 0; 0
        Constant Color: false
        Scale: 0.3
        Value: true
```

- **验证**：重启 RViz 后三个图层订阅生效（`route_marker` 1 订阅、`echo_back_goal_pose` 1 订阅、`trajectory` 含 RViz），界面出现全局路线、目标坐标轴、规划轨迹。

### 修复 5：节点都在但 RViz 没窗口

- **现象**：launch 日志正常、100+ 节点在，但桌面上没有 RViz 窗口；容器内报 `qt.qpa.xcb: could not connect to display :0`。
- **原因**：宿主机 X11 未授权容器访问，`xhost` 在重启/重登后被清空。
- **做法**（🖥 宿主机）：

```bash
xhost +local:
xhost        # 应出现一行 LOCAL:
```

- **注**：这是"假失败"，仿真栈照常在跑，补授权后重启 RViz 即可。

### 修复 6：路线一闪就没 / 终点设不上（重复仿真栈）

- **现象**：偶发路线刚出现又消失，或设终点无效。
- **原因**：同一套仿真被启动了两份（如既跑了 `planning_simulator.launch.xml`，又跑了内含它的 `keyboard_demo.launch.py`）。两个 `simple_planning_simulator` 抢发 `/localization/kinematic_state`、两个 mission_planner 抢发 `/planning/mission_planning/route`，位姿和路线互相覆盖。
- **排查与清理**（🐳 容器内）：

```bash
ros2 node list | wc -l                                        # 正常约 110；200+ = 重复栈
pgrep -af "bin/ros2 launch"                                   # 出现两条 = 重复
ros2 topic info /localization/kinematic_state | grep "Publisher count"    # 正常 1
ros2 topic info /planning/mission_planning/route | grep "Publisher count" # 正常 1
pkill -INT -f "bin/ros2 launch"                               # 全部停掉，只启动一份
```

- **注**：`keyboard_demo.launch.py` 内部已含 planning_simulator，**不要再单独起一份**。

---

### 修复 7：加了 Panel 后 RViz 报 `failed to load` / 面板不显示

**现象**：配置文件里写了面板，启动 RViz 日志报：

```
PluginlibFactory: The plugin for class 'tier4_adapi_rviz_plugins/OperationModeDebugPanel' failed to load.
Error: ... the class ... does not exist. Declared types are:
  ... tier4_adapi_rviz_plugins::OperationModeDebugPanel tier4_adapi_rviz_plugins::RoutePanel ...
```

**原因**：**Panel 和 Display 的类名分隔符不一样**：

| 类型 | 写法 | 例 |
|---|---|---|
| Panel（`rviz_common::Panel`） | `包名::类名` | `tier4_adapi_rviz_plugins::OperationModeDebugPanel` |
| Display（`rviz_common::Display`） | `包名/类名` | `rviz_plugins/SteeringAngle` |

写成 `tier4_adapi_rviz_plugins/OperationModeDebugPanel`（斜杠）就加载失败。**报错信息里 `Declared types are ...` 列出的才是正确写法**，照抄即可。

**做法**：Panels 段改为：

```yaml
Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Views
    Name: Views
  - Class: tier4_adapi_rviz_plugins::OperationModeDebugPanel
    Name: OperationMode
  - Class: tier4_adapi_rviz_plugins::RoutePanel
    Name: Route
  - Class: rviz_plugins::AutowareStatePanel
    Name: AutowareState
```

**验证**：重启 RViz 后日志无 `failed to load`，左侧出现三个新面板。

> 修改的是 `src/local/.../config/keyboard_demo.rviz`，install 下是符号链接，改完重启 RViz 即生效，不用重编。

---

## 4. 关键配置为什么这么写

| 配置 | 必须这样的原因 |
|---|---|
| `Fixed Frame: map` | Autoware 规划都发在 `map` 坐标系，其它坐标系会导致 TF 报错/显示错位 |
| 点云 / 矢量地图 / 路线：`Transient Local` | 发布端用 latched（保留最后一条），Volatile 订阅只有在发布后才连上会一直空白 |
| 工具 Topic 写全 `Reliable + Volatile` | 不写全 RViz 会用默认 QoS，可能与发布端不匹配，工具"点了没发出去" |
| `Description Source: Topic` + `/robot_description` + Transient Local | 车辆模型来自 latched 的 `std_msgs/String`，必须 Persistent |
| `rviz_plugins/Trajectory` | 轨迹是 `autoware_planning_msgs/Trajectory`，RViz 默认 `Path` 显示不了，需 Autoware 插件 |
| `TopDownOrtho` + `Target Frame: map` | 俯视才能沿车道精确设起点/终点的位置与朝向 |

---

## 5. 只重启 RViz（不动仿真栈）

仿真栈跑着时，改完 rviz 配置只重启 RViz 即可：

```bash
# 🐳 autoware_sim（必须 source Autoware，否则 rviz_plugins/Trajectory 插件加载不到）
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz
```

若已有旧窗口，先关掉，避免两个 RViz 抢同一个窗口位置。

后台方式（无交互）：

```bash
# 🖥 宿主机
docker exec -d autoware_sim bash -lc \
  'source /opt/autoware/setup.bash; source /home/aw/ws/autoware/install/setup.bash; \
   exec rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz \
   > /tmp/rviz.log 2>&1'
```

> **不要**在 `aw_dev` 里起 RViz：它没接 X，会报 `Couldn't open X display`。

---

## 6. 验证图层是否真的在工作

```bash
# 🐳 autoware_sim
source /opt/autoware/setup.bash

# 每个话题都应有 1(发布) + ≥1(RViz 订阅)
for t in /map/pointcloud_map /map/vector_map_marker /robot_description \
         /planning/mission_planning/route_marker /planning/trajectory \
         /planning/mission_planning/echo_back_goal_pose; do
  echo "== $t =="; ros2 topic info $t | grep -E "Publisher count|Subscription count"
done

# 路线是否设置：2 = SET
ros2 topic echo /api/routing/state --once
```

判断"终点设成功"的三件套：
1. `/planning/mission_planning/goal` 抓到一条 `PoseStamped`（`frame_id: map`）；
2. `/api/routing/state` = `state: 2`；
3. RViz 里 `RouteArea` 出现路线、`Trajectory` 出现轨迹。

---

## 7. 常见问题速查

| 现象 | 原因 | 处理 |
|---|---|---|
| RViz 无窗口，`qt.qpa.xcb: could not connect to display :0` | X11 未授权 | 宿主机 `xhost +local:` 后重启 RViz |
| 没有车道线 / 地图空白 | 图层缺失或 QoS 不是 Transient Local | 检查 `Lanelet2VectorMap` 图层与 QoS |
| 看不到车 | 无 `RobotModel` 或 `/robot_description` 非 Persistent | 补 `RobotModel`，Transient Local |
| 位姿箭头不动 / 报"多种类型" | 位姿显示订阅类型不匹配 | 指向 `.../pose_with_covariance`，实车用 `Odometry` 显示 |
| 设终点后没有路线 | 无 `RouteArea` 图层（看不见≠没规划） | 补 `RouteArea`、`GoalPose`、`Trajectory` |
| 路线一闪就没 / 多点无效 | 重复仿真栈 | `pgrep -af "bin/ros2 launch"` 清理，只留一份 |
| `rviz_plugins/Trajectory` 报插件找不到 | 启动前没 source Autoware | `source /opt/autoware/setup.bash` |
| 工具点了没反应 | 工具 Topic 的 QoS 没写全 | `Reliability: Reliable` + `Durability: Volatile` |

---

## 8. 界面布局与 HUD 显示设置

### 8.1 调整面板布局并设为默认

RViz2 的**停靠布局**（面板高度、先后顺序、谁在左谁在下）**不保存在 `.rviz` 文件里**，而是保存在本机 QSettings：

```
容器内：/home/aw/.config/rviz2/rviz2.conf
宿主机：~/.config/rviz2/rviz2.conf（若在宿主机跑 rviz2）
```

**操作步骤（拖一次，永久记住）**：

1. 拖动 `Displays` / `Views` / `OperationMode` / `Route` / `AutowareState` 之间的**分隔条**到合适大小
   - 想让 Displays 显示更多项 → 把 Displays 下边线往下拖
   - 想让 AutowareState 显示完整 → 把它的上边线往上拖
2. **正常关闭 RViz**（点窗口 ×，不要 `kill -9`），关闭时会自动写入 QSettings
3. 下次启动 RViz 自动恢复这个布局 —— 这就是“设为默认”

**注意（容器重建丢失的问题已解决）**：

`keyboard_demo.launch.py` 里给 RViz 节点加了：

```python
additional_env={"XDG_CONFIG_HOME": "/home/aw/ws/.config"}
```

Qt 会把 QSettings 写到 **bind mount 内**的 `/home/aw/ws/.config/rviz2/rviz2.conf`（宿主机 `~/.cache/awtest/ws/.config/rviz2/rviz2.conf`），容器重建也不丢。

| 场景 | 结果 |
|---|---|
| 重启 RViz（同一容器） | ✅ 布局保留 |
| 容器重建 / `--rm` 后重起 | ✅ 布局保留（落在 bind mount） |
| 手动 `docker exec` 起 rviz2 | ⚠️ 记得先 `export XDG_CONFIG_HOME=/home/aw/ws/.config`，否则写到容器内 `~/.config`，重建即丢 |

前提：`/home/aw/ws/.config` 必须存在且属主为 uid 1000：

```bash
mkdir -p /home/aw/ws/.config && chown -R 1000:1000 /home/aw/ws/.config
```

> `.rviz` 文件里的 `Panels:` 段只决定**有哪些面板**，不决定它们的大小和位置。

### 8.2 HUD（速度表 / 方向盘）在 RViz2 里不显示

**现象**：`Displays` 里 `ConsoleMeter`、`SteeringAngle` 已勾选、`Status: Ok`、`Topic` 正确、`Left/Top` 也设了，但 3D 视图上看不到任何仪表。

**原因**：这两个显示是 `jsk_rviz_plugins` 的 **OverlayObject**（基于 Ogre 1.x 的叠加层）。RViz2 使用 **Ogre 2.x**，叠加层不渲染。这是已知限制——Autoware 官方 `autoware.rviz` 里也带着这两个显示，但同样不显示。

**结论**：不要在 RViz2 里指望这两个 HUD，改看数据：

```bash
# 车速（m/s）
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity
# 前轮转角（rad）
ros2 topic echo /vehicle/status/steering_status --once --field steering_tire_angle
```

或图形化曲线（容器内）：

```bash
source /opt/autoware/setup.bash
rqt_plot /vehicle/status/velocity_status/longitudinal_velocity \
          /vehicle/status/steering_status/steering_tire_angle
```

`VelocityHistory` 同理，在 RViz2 中可能显示 `Status: Error` 或不渲染。

### 8.3 降低 RViz 负载（避免拖慢规划器）

小地图 + 点云 + 30 fps 时 RViz 可能只有 8 fps，CPU 抢占会拖慢规划器，导致轨迹频率不达标（进而触发 emergency）。

配置里已把 `Frame Rate` 从 30 降到 **10**。还可以：

1. `Displays` 里取消 `PointCloudMap`（点云最吃 GPU/CPU）
2. 减小窗口尺寸
3. 用 `docker stats` 看容器 CPU 是否长期 > 200%

---

## 9. 本次变更清单

- **新增显示**：`RouteArea`、`GoalPose`、`Trajectory`（修复 4）。
- **新增显示**：`VehicleModel`（修复 2）、`CurrentPose`（修复 3，并修正订阅话题类型）。
- **修改**：`CurrentPose` 订阅话题 → `/simulation/debug/localization/pose_estimator/pose_with_covariance`。
- **保持**：`Fixed Frame: map`、`TopDownOrtho`、点云/矢量地图图层、两个设点工具的 Topic 与 QoS。
- **未改代码**：所有修复仅在 `config/keyboard_demo.rviz`，不涉及 C++ 节点，`--symlink-install` 下改完只需重启 RViz。
