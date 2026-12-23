# RTK-Waypoint 阶段 4 调试与验收手册

> 日期：2026-12-10  
> 范围：仅 `src/local-rtk`。本手册独立于阶段 3 文档，用于验证自定义 demo 地图、起终点设置、闭环进度、双闸机、返程及倒车入位。  
> 命令标记：🖥 宿主机执行；🐳 在指定容器内执行。

## 1. 本次交付内容

- RViz 面板可见文本固定为英文，避免容器缺少中文字体导致方框。
- 面板及话题均支持设置起点、终点、暂停、继续、开始和重置。
- 定位反馈闭环更新 waypoint 进度；终点前主动减速，低速确认到达后持续发布零速终点。
- 每次只发布当前位置后 100 m 的轨迹前视窗口，避免全部 3.3 万个闭环/倒车 waypoint 同时进入控制器优化。
- 自制 22 段 waypoint 地图：停车位 → 三车道主道 → 3 km 复合路线 → 左闸机 → 500 m 倒角矩形 → 右闸机 → 对向车道返程 → 倒车入原停车位。
- 左、右闸机未放行时持续停车，收到放行命令后继续。
- 前进转倒车时先停稳，再切换 `DRIVE/REVERSE`；倒车时车头保持朝北。
- 新增 `/rtk_nav/full_route`（整条路线，Transient Local）与 `/rtk_nav/key_points`（START / GATE LEFT / GATE RIGHT / GOAL 标注）；RViz 默认关闭 lanelet2 底图，按全路线范围 fit-all 显示。
- 提供两张结构相同的地图：`demo_waypoints_debug.yaml`（500 m 直道、全路线 3.17 km，日常调试默认）与 `demo_waypoints.yaml`（3 km 主道、全路线 6.74 km，最终验收）。支持 launch 参数切换，也支持暂停后在 RViz 中直接切换（见 §4.3、§6.4）。
- 新增 `Next round`：本轮到终点或暂停后，一键清空进度/闸机状态并把车辆放回当前地图起点，再点击 Start 即可开始下一轮。
- 运行中 `Start/End`、`Reset`、`Next round`、`Apply map` 自动置灰；暂停或本轮结束后恢复，后端也会拒绝运行中的修改。
- 新增 `Recover to start`：任意状态下暂停、切 STOP、清空进度/闸机并把车辆放回当前地图起点，再点 Start 即可恢复运动。
- 面板状态行显示 `mode STOP/AUTO`；`Start navigation` 会先启动导航、再自动请求 AUTONOMOUS，避免“Start 了但车不动”。
- 闸机按钮与点位联动：接近未放行闸机时变红并可点击；放行后变绿；远离或尚未接近时置灰。
- 新增 `Fit route / reset view`：修复 Scale 被滚轮缩成负数导致的画面/文字倒置，并按当前地图恢复正向全路线视图。

**地图类型说明：**本次自制的是实际参与规划和控制的 waypoint 地图。`map_path` 指向的 `sample-map-planning` 仍只是仿真/API 所需 lanelet2 背景，不是本次行驶路线；RViz 已默认不显示该背景。

## 2. 原问题、原因与修复

| 原问题 | 原因 | 当前处理 |
|---|---|---|
| 面板中文方框 | 容器 Qt 字体依赖 | 可见文本改为英文，不再依赖额外字体包 |
| 只能设起点，不能设终点 | 缺少终点输入与处理 | 新增 `End` 输入和 `/rtk_nav/set_end`；终点限制在当前起点至地图末尾 |
| 起步后突然转向、绕转 | 前向最近点搜索窗口达 20 m，可能吸附到邻近的非当前路段 | 前向搜索缩小到 4 m；设起点时同步当前进度；进度只前进 |
| 回转时未到倒车段却报到达 | 回转路线靠近最终停车位，进度跳到末尾 | 缩小搜索窗，并要求低速进入终点范围才确认到达 |
| 短终点仍继续滑行 | 到点即置零但没有提前减速，且旧进度可能冻结 | 终点参考减速度 `0.5 m/s²`；到点低速阈值 `0.15 m/s`；持续发布零速终点 |
| 闸机零速点被穿过 | 只把单个 waypoint 置零，越过后零速点从剩余轨迹消失 | 未放行闸机及其后续轨迹全部零速；闸机前按 `0.8 m/s²` 参考减速度接近 |
| 起点停车位速度为 0，无法出车位 | `parking` POI 被正确设为零速，但没有起步恢复逻辑 | 第一次 Start 时，对起点停车 POI 临时恢复 `1 m/s` |
| 倒车时车辆反而向前加速 | 原 `shift_decider` 依赖上游 `AutowareState::DRIVING`，RTK 无 routing 时一直给出 DRIVE | RTK launch 隔离原档位输出，由路线方向直接决策；方向切换前先零速停稳 |
| 全程测试在 6 m/s 直道偏航并停滞 | 每帧发布剩余全部 32664 个 waypoint，横向 MPC 出现求解精度告警与转角饱和 | 默认只发布 100 m 前视窗口；可用参数 `trajectory_lookahead_m` 调整 |
| 短终点（如 §6.1 的 index 100）到点不报到达 | 进度到达终点后剩余轨迹只有 1 个点，控制层判为无效轨迹并沿用上一帧指令，车辆带速滑过终点；越过 2 m 判定窗后永远不报 goal | 终点处至少发布 2 个点（终点前一个 + 终点）；进度不超过终点；到点判定同时接受欧氏 1 m 或纵向剩余 0.5 m |
| 一个测试中状态突然被重置 | 容器内残留多个 launch，状态互相覆盖 | 每次只保留一个实例；停止时需向容器内 launch PID 发 `SIGINT` |
| 按 §7.1 重置后车辆完全不动 | `ros2 topic pub --once /initialpose` 在 DDS 发现完成前发出，消息丢失；仿真器持续 `waiting initialization...` | §5.2 改为连发（`-r 5 -t 10`）；用 `/localization/initialization_state` 是否为 3 判定 |
| RViz 中旧 lanelet 背景与自定义路线混淆 | 底图默认显示，且坐标与路线不同 | `Lanelet2VectorMap` 默认关闭；新增 `FullRoute` 全路线显示与 `KeyPoints` 关键节点标注 |
| 滚轮缩放后整个画面与文字倒置，且不会自动恢复 | 实测异常时 `Views → Current View → Scale` 为负数（如 `-2.06889`）；负 Scale 使正交视图翻转，朝向相机的文字也一起倒置 | 点击面板 `Fit route / reset view`，或手动把 Scale 改为当前地图的正数（调试 `0.8`、完整 `0.22`）；同时恢复 `Angle=0` |
| 运行中误改起终点/切图/重置导致状态突变 | 原接口没有运行状态保护 | 运行中相关按钮置灰，后端同样拒绝；先 Pause，等待停稳后再操作 |
| 不知道何时需要确认哪个闸机 | 原按钮始终相同，未关联路线位置 | 状态新增 `gates.left/right`：`idle/waiting/open`；红色表示等待确认，绿色表示已放行 |

终点判定的两种正常情况：低速进入终点前 `1 m` 范围；或低速越过终点但距离不超过 `2 m`。后者用于吸收少量制动越界，不能替代提前减速。

## 3. 自定义地图结构与关键坐标

地图采用局部 ENU，生成后整体偏移 `(3875, 73844)` 到仿真 `map` 坐标。插值间隔 `0.20 m`。

| 项目 | 数值 |
|---|---:|
| segment 数 | 22 |
| 插值后 waypoint 数 | 33706 |
| 最大 index | 33705 |
| 出方向五段主道 | 精确 3000 m |
| 场内倒角矩形 | 精确 500 m |
| 插值后全路线 | 6740.89 m |
| 起点停车位 | `(3875, 73836)`，车头朝北，yaw=90° |
| 最终停车位 | 同起点，倒车 3 m 入位 |

### 3.1 出车位与三车道

1. `egress_parking`：直行 3 m 后以 R5 连续圆弧出车位，限速 1 m/s。
2. `center_stabilize`：中间双向超车道稳定行驶 30 m，限速 1.5 m/s。
3. `merge_right`：20 m smoothstep 平滑向右汇入，横向偏移 3 m。
4. 三车道概念：两侧分别为两个方向的右侧通行车道，中间为双向超车道；返程沿全局切线偏移生成对向车道。

### 3.2 出方向 3 km 主道

> 下表按完整地图描述；调试地图只把最后一段长直道缩短为 500 m，其余段完全相同（§4.3）。

| segment | 几何 | 长度 | 限速 |
|---|---|---:|---:|
| `main_straight_1` | 直道 | 500 m | 6 m/s |
| `main_curve` | R50、90° 弯道 | 78.54 m | 1.5 m/s |
| `main_s_curve` | R80、双 45° S 弯 | 125.66 m | 2 m/s |
| `main_right_angle` | R8、90° 直角弯轨迹 | 12.57 m | 0.8 m/s |
| `main_straight_2` | 剩余直道 | 2283.24 m | 6 m/s |

主道末端右转至场站大门。左闸机等待进入；场内倒角矩形的倒角 `c=10 m`、高 `H=50 m`，反解宽度 `W=211.7157 m`，周长为 500 m。完成后从右闸机出门。

### 3.3 返程与停车

- `return_merge`：先进入中间车道稳定 30 m，再用 20 m 向右汇入对向行车道，最后稳定 10 m。
- 返程依次通过与来时对应的直道、直角弯、S 弯、弯道和直道。
- `return_arrival`：从对向行车道回到中间车道。
- `parking_turnaround`：小环线调整车头至朝北，到达停车位北侧 3 m 的准备点。
- `reverse_parking`：轨迹行进方向朝南，车辆车头朝北，以约 `-0.5 m/s` 倒车入位。

## 4. 编译与地图再生成

### 4.1 编译当前版本

🖥 宿主机：

```bash
docker exec -u aw -w /home/aw/ws/autoware aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash &&
source /opt/autoware/setup.bash &&
colcon build --symlink-install \
  --packages-select rtk_map rtk_planner rtk_rviz_plugin rtk_demos \
  --cmake-args -DCMAKE_BUILD_TYPE=Release'
```

期望：`Summary: 4 packages finished`。修改代码后必须重新编译并重启仿真 launch。
aw@wayne-NUC:~/ws/autoware$ colcon build --symlink-install \
  --packages-select rtk_map rtk_planner rtk_rviz_plugin rtk_demos \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
Starting >>> rtk_map 
Starting >>> rtk_rviz_plugin
Finished <<< rtk_map [0.13s]
Starting >>> rtk_planner
Finished <<< rtk_rviz_plugin [0.24s]
Finished <<< rtk_planner [0.12s]
Starting >>> rtk_demos
Finished <<< rtk_demos [1.28s]

Summary: 4 packages finished [3.39s]

### 4.2 如需重新生成地图

🐳 `aw_dev`：

```bash
python3 /home/aw/ws/autoware/src/local-rtk/rtk_demos/scripts/gen_demo_map.py \
  /home/aw/ws/autoware/src/local-rtk/rtk_demos/maps/demo_waypoints.yaml \
  3875 73844
```

期望输出包含：`段数: 22`、`出方向主道: 3000.000 m`、`场内倒角矩形: 500.000 m`。生成后重新编译 `rtk_demos`，使安装目录地图同步更新。

2026年12月10日
aw@wayne-NUC:~/ws/autoware$ python3 /home/aw/ws/autoware/src/local-rtk/rtk_demos/scripts/gen_demo_map.py \
  /home/aw/ws/autoware/src/local-rtk/rtk_demos/maps/demo_waypoints.yaml \
  3875 73844
Demo 地图已生成: /home/aw/ws/autoware/src/local-rtk/rtk_demos/maps/demo_waypoints.yaml
  段数: 22
  POI 数: 4
  出方向主道: 3000.000 m
  场内倒角矩形: 500.000 m
  全路线累计（段长求和）: 6740.894 m
  坐标偏移: (3875.0, 73844.0)

### 4.3 两张地图与切换方式

仓库内有两张自定义地图，**日常调试用 500 m 直道版本**，最终验收用 3 km 完整版本：

| 地图文件 | 用途 | 出方向主道 | 全路线 | waypoint 数 | 末索引 `end` |
|---|---|---|---|---|---|
| `demo_waypoints_debug.yaml` | 日常调试（默认） | 500 + 500 m 直道，合计 1216.76 m | 3174.41 m | 15874 | 15873 |
| `demo_waypoints.yaml` | 完整验收 | 3000 m 主道 | 6740.89 m | 33706 | 33705 |

两张地图的段结构、POI、闸机与倒车逻辑完全相同，只有直角弯后的长直道长度不同。

**地图文件位置：**

- 🖥 源文件目录：`src/local-rtk/rtk_demos/maps/`（宿主机完整路径为 `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/rtk_demos/maps/`）。
- 🐳 安装后运行目录：`/home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/maps/`。
- YAML 格式说明：[rtk_navigation_plan.md §4](rtk_navigation_plan.md#4-地图数据格式mapyaml)，其中 `pois` 定义停车位/闸机，`segments` 定义方向、限速和稀疏路径点。
- 地图加载与校验记录：[rtk_phase0_manual.md §9](rtk_phase0_manual.md#9-阶段-2地图格式与校验工具-已测试2026-12-10)。

切换地图有两种方式：

1. **launch 重启切换**：停止当前 launch，重新执行 §5.1 并修改 `waypoint_map` 参数。适用于仿真进程已经停止的情况。
2. **运行中热切换**：先 Pause，RViz 选择地图后点击 `Apply map`；或向 `/rtk_nav/load_map` 发布完整 YAML 路径。切换成功后自动清空本轮状态、回到新地图起点并保持暂停，点击 Start 即可。详细命令见 §6.4。

RViz 的地图下拉框不再写死，而是由节点启动时扫描地图目录生成：`rtk_waypoint_follower` 对目录内每个 `*.yaml` 调用 `rtk_map::load_map` 做可用性检测，把文件名、路径、名称、waypoint 数、总长和包围盒发布到 `/rtk_nav/map_list`（Transient Local）。只有通过校验的地图会出现在下拉框，失败项保留 `error` 字段供排查。`Fit route / reset view` 按包围盒计算 Scale 和中心，任意新增地图都能一屏显示。新增 YAML 后重启 launch，或先切一次已有地图触发重新扫描。

当前目录实测会列出 3 个可用地图：`demo_waypoints.yaml`（33706 点、6740.89 m）、`demo_waypoints_debug.yaml`（15874 点、3174.41 m）、`example_waypoints.yaml`（221 点、44 m，早期示例）。

```bash
# 调试地图（快速验证，推荐日常使用）
waypoint_map:=/home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/maps/demo_waypoints_debug.yaml

# 完整 3 km 地图（最终验收）
waypoint_map:=/home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/maps/demo_waypoints.yaml
```

RViz 视图参数（Views 面板）随地图调整：

| 地图 | Scale | X | Y |
|---|---|---|---|
| 调试地图（默认配置） | `0.8` | `4199` | `73755` |
| 完整 3 km 地图 | `0.22` | `3368` | `73755` |

切图后点击 `Fit route / reset view` 会自动使用上表参数，无需手动填写。

再生成两张地图：

```bash
# 调试地图：第 4 个参数是直角弯后的直道长度（m）
python3 /home/aw/ws/autoware/src/local-rtk/rtk_demos/scripts/gen_demo_map.py \
  /home/aw/ws/autoware/src/local-rtk/rtk_demos/maps/demo_waypoints_debug.yaml 3875 73844 500

# 完整地图：省略第 4 个参数，主道总长保持 3000 m
python3 /home/aw/ws/autoware/src/local-rtk/rtk_demos/scripts/gen_demo_map.py \
  /home/aw/ws/autoware/src/local-rtk/rtk_demos/maps/demo_waypoints.yaml 3875 73844
```

生成后重新编译 `rtk_demos`，并重启 launch（waypoint 数、`end` 索引都会变化）。

## 5. 启动与 RViz 直观验证

### 5.1 启动单个实例

🖥 宿主机：

```bash
xhost +local:

docker run -d --rm --name autoware_sim --network host --entrypoint bash   -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1   -e CYCLONEDDS_URI=file:///cyclonedds.xml   -v /tmp/.X11-unix:/tmp/.X11-unix   -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data   -v /home/wayne/.cache/awtest/ws:/home/aw/ws   -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro   autoware-sim:custom   -lc 'sleep infinity'

docker exec -it -u aw autoware_sim bash
```

🐳 `autoware_sim`：

```bash
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 launch rtk_demos rtk_nav.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  waypoint_map:=/home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/maps/demo_waypoints_debug.yaml \
  launch_rviz:=true
```

期望日志：`rtk waypoint follower ready: rtk_demo_debug, 15874 waypoints, 3174.30 m, 10.0 Hz`。

RViz 启动后应看到：

- **Lanelet2 底图不显示**（`Lanelet2VectorMap` 已关闭，避免与自定义路线混淆）；
- `FullRoute`：整条 3174.30 m 调试路线（绿色），启动即全部显示；
- `KeyPoints`：`START` / `GATE LEFT` / `GATE RIGHT` / `GOAL` 四处关键节点标注；
- 初始视图已按调试地图范围设置（Scale `0.8`、中心 `(4199, 73755)`）；若被拖动、旋转或缩放异常，点击 `Fit route / reset view` 恢复；
- 切换到完整 3 km 地图后也点击该按钮，会自动改为 Scale `0.22`、中心 `(3368, 73755)`。

无头验证可将 `launch_rviz` 改为 `false`。

### 5.2 设置初始位姿

> ⚠️ 必须先设初始位姿，否则仿真器一直打印 `waiting initialization...`，车辆完全不会动。
> `ros2 topic pub --once` 只发一次，DDS 发现未完成时会丢消息，**请连发**。

🐳 `autoware_sim`：

```bash
# 连发 2 秒，确保 DDS 发现后仍能送达
ros2 topic pub -r 5 -t 10 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: 3875.0, y: 73836.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.70710678, w: 0.70710678}}, covariance: [0.01,0,0,0,0,0,0,0.01,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.01]}}"
ros2 topic echo /localization/initialization_state --once
```

期望：`state: 3`，且仿真器日志不再打印 `waiting initialization...`。
2026年12月10日
aw@wayne-NUC:~$ ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: 3875.0, y: 73836.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.70710678, w: 0.70710678}}, covariance: [0.01,0,0,0,0,0,0,0.01,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.01]}}"
ros2 topic echo /localization/initialization_state --once
publisher: beginning loop
publishing #1: geometry_msgs.msg.PoseWithCovarianceStamped(header=std_msgs.msg.Header(stamp=builtin_interfaces.msg.Time(sec=0, nanosec=0), frame_id='map'), pose=geometry_msgs.msg.PoseWithCovariance(pose=geometry_msgs.msg.Pose(position=geometry_msgs.msg.Point(x=3875.0, y=73836.0, z=0.0), orientation=geometry_msgs.msg.Quaternion(x=0.0, y=0.0, z=0.70710678, w=0.70710678)), covariance=array([0.01, 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.01, 0.  , 0.  , 0.  ,
       0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  ,
       0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  , 0.  ,
       0.  , 0.  , 0.01])))

stamp:
  sec: 1796885151
  nanosec: 119460942
state: 3
### 5.3 RViz 推荐显示

1. 配置已默认关闭 `Lanelet2VectorMap`，避免把 lanelet2 背景误认为本次路线；无需手动操作。
2. 默认显示：`FullRoute`（整条路线）、`KeyPoints`（START / GATE LEFT / GATE RIGHT / GOAL）、`TF`、`CurrentPose`、`Trajectory`。
3. 在 RTK Nav 面板点击 `Start navigation` 后，`Trajectory` 显示当前位置后 100 m 的自定义路线窗口，并随车辆向前滑动；它不是完整路线全图，完整路线看 `FullRoute`。
4. RTK Nav 面板上半部分是**多行状态框**，自动换行显示 `map/index/s/start/end/started/paused/goal_reached/segment/reverse/opened_gates/gates`；下方一行实时显示车辆状态：`speed x.xx m/s  steer x.x deg  gear D/R/N/P  mode STOP/AUTO`。
5. `Start/End`、`Reset`、`Next round`、`Apply map` 在运行中置灰；Pause 或到达终点后恢复。`Fit route / reset view` 始终可用。
6. 闸机按钮颜色：灰色=未接近/不可操作；红色=等待确认、可点击；绿色=已放行。下一轮、Reset 或切图后恢复灰色。
7. 在 AutowareState 面板切换 AUTONOMOUS，或执行下节命令。
8. 关键节点文字标注尺寸按地图跨度自动缩放（全图视角下约 6~10 px），不会遮挡路线；`GATE LEFT/RIGHT` 标签会上下错开避免重叠。缩放时文字仍会随世界坐标变化，这是 RViz 文字标注的固有行为。

> `FullRoute` / `KeyPoints` 使用 Transient Local QoS 只发布一次，RViz 晚启动也会自动收到；若手动删除这两个 Display，需要重新添加对应话题。

> 面板每个按钮的可用条件、点击效果和推荐巡检顺序，见附属文档 [rtk_rviz_panel_buttons.md](rtk_rviz_panel_buttons.md)。

**视图操作（TopDownOrtho）：**

| 操作 | 效果 |
|---|---|
| 左键拖拽 | 绕 Z 轴**旋转视图**（文字也会跟着转，容易误以为标注倒了） |
| 中键拖拽 或 Shift+左键拖拽 | 平移视图 |
| 滚轮 / 右键拖拽 | 缩放 |

若滚轮缩放后整个画面和文字倒置，先打开 `Views → Current View` 检查 `Scale`；实测异常时为负数。优先点击 RTK Nav 面板的 `Fit route / reset view`，它会同时恢复正 Scale、`Angle=0` 和当前地图的全路线中心。也可手动把 Scale 改为正数（调试 `0.8`、完整 `0.22`）、Angle 改为 `0`。如果只是左键拖拽造成旋转，该按钮同样可恢复，无需重启 RViz。

### 5.4 开始自动驾驶

> 前置：§5.2 已完成（`state: 3`）。否则 Start 成功但切 AUTONOMOUS 无效、车辆不动。

🐳 `autoware_sim`：

```bash
ros2 service call /rtk_nav/start std_srvs/srv/Trigger
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 topic echo /rtk_nav/status --once
ros2 topic echo /localization/kinematic_state --once
```

预期：Start 返回 `success: true`；切换 AUTONOMOUS 成功；`started:true`，车辆开始运动。

> **顺序要求**：必须先 Start 产生 `/planning/trajectory`，再切 AUTONOMOUS。反序会返回
> `The target mode is not available`，之后 Start 也不会自动补切。
>
> RViz 面板的 `Start navigation` 已按此顺序自动处理，并在 1.5 s 内失败重试一次；车辆状态行会显示 `mode STOP/AUTO`，可直接判断是否真的进入自动驾驶。

aw@wayne-NUC:~$ ros2 service call /rtk_nav/start std_srvs/srv/Trigger
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 topic echo /rtk_nav/status --once
ros2 topic echo /localization/kinematic_state --once
requester: making request: std_srvs.srv.Trigger_Request()

response:
std_srvs.srv.Trigger_Response(success=True, message='导航开始')

requester: making request: autoware_adapi_v1_msgs.srv.ChangeOperationMode_Request()

response:
autoware_adapi_v1_msgs.srv.ChangeOperationMode_Response(status=autoware_adapi_v1_msgs.msg.ResponseStatus(success=True, code=0, message=''))

data: '{"index":2,"s":0.4,"start":0,"end":33705,"started":true,"paused":false,"goal_reached":false,"segment":"egress_parking","reverse"...'
---
header:
  stamp:
    sec: 1796885602
    nanosec: 449484662
  frame_id: map
child_frame_id: base_link
pose:
  pose:
    position:
      x: 3875.0324835585766
      y: 73838.1406765534
      z: 0.0
    orientation:
      x: -0.0007124980549523201
      y: 0.0007608917017946532
      z: 0.6835128226445335
      w: 0.7299377608199498
  covariance:
  - 0.0001
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0001
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
twist:
  twist:
    linear:
      x: 1.091655628167727
      y: 0.0
      z: 0.0
    angular:
      x: 0.0
      y: 0.0
      z: -0.10683859669281418
  covariance:
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
---
## 6. 验收用例

### 6.1 短线：设终点与出车位

先按 §7.1 重置并设置初始位姿。
2026年12月10日
ros2 service call /api/operation_mode/change_to_stop \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 service call /rtk_nav/reset std_srvs/srv/Trigger
aw@wayne-NUC:~$ ros2 service call /api/operation_mode/change_to_stop \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 service call /rtk_nav/reset std_srvs/srv/Trigger
requester: making request: autoware_adapi_v1_msgs.srv.ChangeOperationMode_Request()

response:
autoware_adapi_v1_msgs.srv.ChangeOperationMode_Response(status=autoware_adapi_v1_msgs.msg.ResponseStatus(success=True, code=0, message=''))

requester: making request: std_srvs.srv.Trigger_Request()

response:
std_srvs.srv.Trigger_Response(success=True, message='已重置')

后车辆停了下来，但是下面的操作有又动了起来，在转圈

> 若重置后车辆重新起步或原地打转，先按 §9.3 检查重复实例与初始位姿，再继续下面的步骤。

🐳 `autoware_sim`：

```bash
ros2 topic pub --once /rtk_nav/set_start std_msgs/msg/Int32 "{data: 0}" [这个data的意义-2026年12月10日]
ros2 topic pub --once /rtk_nav/set_end std_msgs/msg/Int32 "{data: 100}"
ros2 service call /rtk_nav/start std_srvs/srv/Trigger
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 topic echo /rtk_nav/status --once
```
aw@wayne-NUC:~$ ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
requester: making request: autoware_adapi_v1_msgs.srv.ChangeOperationMode_Request()

response:
autoware_adapi_v1_msgs.srv.ChangeOperationMode_Response(status=autoware_adapi_v1_msgs.msg.ResponseStatus(success=True, code=60001, message='The mode is the same as the current.'))

aw@wayne-NUC:~$ ros2 topic echo /rtk_nav/status --once
data: '{"index":0,"s":0,"start":0,"end":100,"started":true,"paused":false,"goal_reached":false,"segment":"egress_parking","reverse":fal...'

也可在面板输入 `Start=0`、`End=100` 后分别点击两个 `Set`。注意：**100 是 waypoint index，约为 s=20 m，不是 100 m**。若点击后状态没有变化或车辆原地打转，见 §9.3。

验收：车辆先朝北出车位，经 R5 圆弧进入中间车道并继续到中间车道 20 m 处；最终 `index:100`、`goal_reached:true`，车速降为 0。正常约 17 s 到达，触发时距终点约 0.7 m。若长时间停在 100 附近而没有 `goal_reached:true`，检查是否使用了修复前的二进制（见 §8.2）。

---
### 6.2 全程：双闸机与倒车

恢复完整终点并重新初始化：

🐳 `autoware_sim`：

```bash
ros2 topic pub --once /rtk_nav/set_start std_msgs/msg/Int32 "{data: 0}"
ros2 topic pub --once /rtk_nav/set_end std_msgs/msg/Int32 "{data: 15873}"
```

> 上例为调试地图的末尾索引；完整 3 km 地图请用 `33705`。以 `/rtk_nav/status` 中的 `end` 为准。

按 §5.4 开始。到达左闸机时，确认车辆速度为 0，再点击 `Open left gate` 或执行：

```bash
ros2 topic pub --once /gate/open std_msgs/msg/String "{data: left}"
```

完成 500 m 场内环线并在右闸机停稳后：

```bash
ros2 topic pub --once /gate/open std_msgs/msg/String "{data: right}"
```

验收顺序：

- `opened_gates` 依次出现 `left`、`right`；未放行时车辆不会自行穿过。
- 返程经过对向直角弯、S 弯和弯道。
- 最后 `segment:"reverse_parking"`、`reverse:true`，档位为 REVERSE，车辆向南倒退而车头朝北。
- 最终 `index` 等于当前地图末尾（调试地图 `15873`、完整地图 `33705`），`goal_reached:true`、速度 0，位置接近 `(3875,73836)`。

> **备注：键盘控速（可选，仅供调试，不参与标准验收）**
>
> 需要人工降速检查弯道、闸机对位时，可另开终端：
>
> 🐳 `ros2 run keyboard_speed_control keyboard_speed_node`
>
> 该功能也已做成面板 `Speed limit` 行的 `-` / `+` / `Auto` 按钮：首次点击会自动在后台拉起 `keyboard_speed_control`（跳过 TTY），无需手动开终端；按钮细节见 [rtk_rviz_panel_buttons.md §8](rtk_rviz_panel_buttons.md#8-键盘限速面板按钮与终端)。
>
> 默认 `limit` 模式只下调规划限速（`w/s` 每次 ±0.5 m/s，空格切换“键盘控速/自动”，`0` 立即停车，`r` 复位，`q` 退出），转向和纵向跟踪仍由 RTK follower 完成，适合低速观察。`override` 模式可以超过规划速度，但需要先把容器内 `vehicle_cmd_gate` 的 `input/control_cmd` 改为 `/keyboard/merged_control_cmd`，仅限台架调试，不作为验收配置。
>
> 无 TTY（后台运行）时改用话题：
>
> ```bash
> ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 2.0}"
> ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"
> ```
>
> 使用键盘限速后，到达终点前仍按轨迹限速减速，`goal_reached` 判定不受影响；验收前记得按空格切回自动或 `r` 复位。

### 6.3 暂停与继续

🐳 `autoware_sim`：

```bash
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true}"
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: false}"
```

预期：暂停后轨迹速度全部为 0，车辆制动停稳；恢复后继续。暂停不是瞬时急停。

### 6.4 下一轮与切换地图

先区分三种状态：**继续本轮**用 `Resume`；**重新开始本轮**用 `Next round`；**整个 launch 进程已停止**时服务已不存在，必须按 §5.1 重启，不能只点 Start。

`Next round` 与 `Reset` 不同：Next round 会把车辆放回当前地图起点、起终点恢复为全图、清空闸机并保持暂停；Reset 只清导航状态，不传送车辆（§7.1）。

#### RViz：开始下一轮

1. 若仍在运行，点击 `Pause` 并等待车辆停稳；已经 `goal_reached=true` 时可省略。
2. 点击 `Next round`。状态应回到 `index=0`、`start=0`、`end=地图末索引`、`started=false`、`paused=true`，闸机恢复灰色。
3. 点击 `Start navigation` 开始下一轮；Start 会自动解除暂停。若之前手动切过 STOP，再按 §5.4 切回 AUTONOMOUS。

#### 命令行：开始下一轮

🐳 `autoware_sim`：

```bash
# 尚在运行时先暂停；已到终点时本条可省略
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true}"

# 清空本轮进度和闸机，车辆回到当前地图起点，保持暂停
ros2 service call /rtk_nav/next_round std_srvs/srv/Trigger
ros2 topic echo /rtk_nav/status --once

# 开始下一轮（自动解除暂停）
ros2 service call /rtk_nav/start std_srvs/srv/Trigger
```

期望 Next round 返回：`success=True, message='已回到地图起点并保持暂停，Start 后开始下一轮'`。运行中调用会返回 `success=False`，提示先暂停。

#### RViz：暂停后热切换地图

1. 点击 `Pause` 并等待停稳（已到终点时无需再暂停）。
2. 在 `Map` 下拉框选择目标 YAML。列表自动来自 `/rtk_nav/map_list`，只包含通过校验的地图；悬停可看名称、点数和总长。
3. 点击 `Apply map`。约 1.2 s 后视图自动 fit；若未恢复，再点 `Fit route / reset view`。
4. 状态框确认 `map_file` 和 `end` 已变化（调试 `15873`、完整 `33705`），然后点击 `Start navigation`。切图会清空进度和闸机、把车辆放到新图起点并保持暂停。

顺序要点：**Pause → 选图 → Apply map → Start**。不需要先 `Reset` 或 `Next round`，`Apply map` 内部已完成这些清理；也不需要先切 STOP，判断依据是 `started/paused`，不是操作模式。

运行中 `Start/End`、`Reset`、`Next round`、`Apply map` 均置灰；即使绕过面板直接发命令，后端也会拒绝。

#### 命令行：暂停后热切换地图

🐳 `autoware_sim`：

```bash
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true}"

# 切到完整 3 km 地图
ros2 topic pub --once /rtk_nav/load_map std_msgs/msg/String \
  "{data: /home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/maps/demo_waypoints.yaml}"

# 若切回调试地图，把上面的文件名改为 demo_waypoints_debug.yaml
ros2 topic echo /rtk_nav/status --once
ros2 service call /rtk_nav/start std_srvs/srv/Trigger
```

完整地图应显示 `map_file: demo_waypoints.yaml`、`end: 33705`；调试地图应为 `demo_waypoints_debug.yaml`、`end: 15873`。切图成功后节点会重新扫描目录并刷新 `/rtk_nav/map_list`。切图后在 RViz 点击 `Fit route / reset view`（面板会自动执行一次）。若 YAML 路径或格式错误，节点记录 `load_map failed` 并保留旧地图。

#### 整个仿真 launch 已停止

按 §5.1 重新启动，并在 launch 命令中把 `waypoint_map` 指到所需地图；随后按 §5.2 连发初始位姿、§5.4 Start + AUTONOMOUS。此方法同时完成“重开一轮”和“启动时选图”，不需要再调用 Next round 或 load_map。

## 7. 重测与状态检查

### 7.1 正确重置一次测试

`Reset` 只重置导航状态，**不会把车辆传送回停车位**。重测前先切 STOP，再重置、设初始位姿。

🐳 `autoware_sim`：

```bash
ros2 service call /api/operation_mode/change_to_stop \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 service call /rtk_nav/reset std_srvs/srv/Trigger
```

然后执行 §5.2。面板 `Reset` 等价于第二条服务命令。

### 7.2 设起点的约束

- `set_start` 只改变路线进度，不传送车辆；分段测试时，初始位姿必须对应该 waypoint。
- 新起点大于旧终点时，终点自动恢复为地图末尾。
- `set_end` 小于起点时会被限制为起点；大于地图末尾时限制为当前地图末尾（调试 `15873`、完整 `33705`）。
- 面板 End 默认 `1000000`，点击 Set 后会被节点钳制为地图末尾。

### 7.3 档位与发布者检查

🐳 `autoware_sim`：

```bash
ros2 topic echo /control/command/gear_cmd --once
ros2 topic echo /vehicle/status/gear_status --once
ros2 topic info /control/command/gear_cmd --verbose
```

前进应为 `command/report: 2`（DRIVE）；倒车应为 `20`（REVERSE）。`/control/command/gear_cmd` 应只有一个发布者 `rtk_waypoint_follower`。

## 8. 已完成的分段实测

以下均为 2026-12-10 在 `autoware_sim` 的实际车辆运动结果，不是仅检查 YAML。

| 用例 | 实测结果 |
|---|---|
| 出车位 + 500 m 主直道（100 m 前视窗口） | 通过此前偏航位置，直道稳定约 6 m/s；goal=true，最终速度 0，最大近邻 waypoint 偏差约 0.323 m |
| 直角弯 + 高速短终点 | 弯中约 0.8 m/s；提前减速成功，终点目标与最终位置纵向差约 0.41 m；goal=true，最终速度 0 |
| 左闸机 + 500 m 环线 | 左闸机前实测速度 0，放行后完成整圈；goal=true；最大近邻 waypoint 偏差约 0.61 m，出现在场内角部 |
| 右闸机 + 返程汇入 | 右闸机前实测速度 0；放行后进入中间车道并右汇入返程车道；最大近邻 waypoint 偏差约 0.30 m；goal=true |
| 静止直接倒车 | 档位 20，实际速度约 -0.5 m/s；最终 `(3875.000,73836.063)`，yaw=90°，速度 0 |
| 前进回转后倒车 | 先在 DRIVE 下减速停稳，再切 REVERSE；最终 `(3875.090,73836.062)`，yaw=91.38°，速度 0 |
| 档位链路 | `/control/command/gear_cmd` 仅 `rtk_waypoint_follower` 一个发布者，避免双发布者冲突 |

“近邻 waypoint 偏差”是测试脚本计算的车辆位置到局部最近插值点的距离，用于发现明显偏航，不等同于严格的多段线横向误差。

### 8.1 完整自定义地图端到端结果

✅ **2026-12-10 全程实测通过**。测试从 `egress_parking` 的起点开始，到 `reverse_parking` 的地图末尾结束；不是分段拼接结果。车辆在两个闸机停稳后由测试驱动自动放行，其余路线连续自主行驶。

| 项目 | 实测结果 |
|---|---|
| 最终状态 | `goal=true`，`index=33705`，`s=6740.89 m`，`segment=reverse_parking` |
| 左闸机 | `index=15430`，速度 `0.0 m/s`，随后记录 `opened_left` |
| 右闸机 | `index=18009`，速度 `0.0 m/s`，随后记录 `opened_right` |
| 返程 | 连续通过对向直角弯、S 弯、R50 弯道、直道及停车回转 |
| 倒车 | 到点采样时 `gear_command=20`、`gear_report=20`，实际纵向速度为负；最终速度 `0.0 m/s` |
| 最终位置 | `(3875.093, 73836.061)`，yaw=`91.50°`，接近目标 `(3875,73836)` 且车头朝北 |
| 全程最大绝对速度 | `6.355 m/s` |
| 全程最大近邻 waypoint 偏差 | `0.597 m`，位于 `yard_loop` 角部 |
| AUTONOMOUS 至到点采样时间 | 约 `1890.3 s` |

本轮修复前，第一次全程测试曾在 `main_straight_1` 的 `index=1042` 偏航并停滞；当时单帧剩余轨迹有 32664 点。改为 100 m 前视窗口后，先通过“出车位 + 500 m 主直道”回归，再完成上述全程测试。全程运行时确认单帧轨迹为 501 点。

### 8.2 短终点到达修复与回归

2026-12-10 按 §6.1 原样复现（`set_start=0`、`set_end=100`）时发现：车辆接近终点后轨迹点数变为 1，控制层日志出现 `received invalid trajectory. ignore.`，车辆带速滑过终点；首次复现滑过约 0.6 m 后才补报 goal，若滑过超过 2 m 则永不报 goal。

修复内容：

- `publish_trajectory()`：当剩余窗口不足 2 个点时，退到 `end_index_-1` 发布，保证控制层始终收到有效轨迹。
- `update_progress()`：进度钳制在 `end_index_`，不再出现 `index > end`。
- 到点判定新增“纵向剩余距离 < 0.5 m”，与欧氏 1 m 判定并列。

修复后实测：

| 用例 | 结果 |
|---|---|
| §6.1 短终点 100 | 17.3 s 到达；`goal_reached:true`，`index=100`、`s=20.0`；触发时距终点 0.67 m、速度 0.13 m/s；轨迹保持 10 Hz 且点数 ≥2 |
| 倒车段终点回归（`parking_turnaround` → `reverse_parking`） | `goal=true`，`index=33705`，`gear_command/report=20`，最终 `(3875.090, 73836.073)`、yaw 91.44°、速度 0 |

说明：§8.1 的全程结果在本次终点修复前测得；本次改动只影响终点前最后约 1 m 的轨迹与判定，倒车段终点已单独回归通过。

### 8.3 初始位姿丢失与 RViz 全图显示

2026-12-10 反馈“重新进入 RViz 后执行 §7.1→§5.4，车辆不动”。现场检查：

- `simple_planning_simulator` 持续打印 `waiting initialization...`；
- `/vehicle/status/velocity_status`、`/tf (map→base_link)`、`/control/command/control_cmd` 全部 `NotReceived/Timeout`；
- `/system/operation_mode/availability` 中 `autonomous: false`。

原因：`ros2 topic pub --once /initialpose` 只发 1 帧，DDS 发现尚未完成时消息被丢弃，`rtk_sim_pose` 没有转发 `/initialpose3d`，仿真器一直未初始化。

按 §5.2 连发 5 帧后：`/localization/initialization_state` 变为 `state: 3`，`autonomous: true`，`velocity_status` 恢复 30 Hz。手册 §5.2 已改为 `-r 5 -t 10` 连发。

同时新增显示能力并在无头实例验证：

| 项目 | 实测结果 |
|---|---|
| `/rtk_nav/full_route` | `nav_msgs/Path`，33706 点，总长 `6740.64 m`，`frame_id=map`，Transient Local |
| `/rtk_nav/key_points` | 8 个 marker：球体 + 文字，`START`、`GATE LEFT`、`GATE RIGHT`、`GOAL`；起终点同坐标时 GOAL 标签上移 120 m 防重叠 |
| RViz 配置 | `Lanelet2VectorMap` 默认关闭；新增 `FullRoute`、`KeyPoints`；视图 Scale `0.22`、中心 `(3368, 73755)`，启动即全路线显示 |

### 8.4 500 m 直道调试地图

2026-12-10 新增 `demo_waypoints_debug.yaml`：结构、POI、闸机、场内环线与倒车段与完整地图一致，仅把直角弯后的长直道由 2283.24 m 缩短为 500 m。

| 项目 | 实测结果 |
|---|---|
| 生成命令 | `gen_demo_map.py ... demo_waypoints_debug.yaml 3875 73844 500` |
| 段数 / POI | 22 / 4 |
| 出方向主道 | 1216.76 m（500 直道 + 弯道 + S 弯 + 直角弯 + 500 直道） |
| 场内倒角矩形 | 500.000 m |
| 全路线 | 3174.41 m，waypoint 数 `15874`，末索引 `end=15873` |
| 包围盒 | x `3865.0~4532.9`（667.9 m）、y `73663.9~73847.0`（183.1 m） |
| 启动验证 | `rtk_demo_debug, 15874 waypoints, 3174.30 m`；`/rtk_nav/full_route` 实测 15874 点 / 3174.3 m |
| RViz 视图 | Scale `0.8`、中心 `(4199, 73755)`，一屏显示全部 |
| 关键节点 | `START`、`GATE LEFT`、`GATE RIGHT`、`GOAL` 正常发布，闸机坐标 `(4010.9, 73689.9)` / `(4020.9, 73689.9)` |

### 8.5 RViz 面板与标注可读性

2026-12-10 反馈“轨迹文字太大、RTK Nav 文字显示不全、看不到车速与转角”，调整如下：

| 问题 | 修改 | 实测 |
|---|---|---|
| 关键节点文字过大 | 标注尺寸改为按地图跨度自适应：`label_size = clamp(地图对角线/60, 8, 40)` m，球体 `0.3×`、文字高度 `1×` | 调试地图 `11.5 m`（Scale 0.8 下约 9 px）；完整地图 `39 m`（Scale 0.22 下约 8.6 px） |
| RTK Nav 状态被截断 | 状态改为固定高度 96 px 的多行只读文本框，自动换行 | JSON 完整换行显示，不再截断 |
| 看不到车速/转角 | 面板新增一行车辆状态，订阅 `/vehicle/status/velocity_status`、`/steering_status`、`/gear_status`（best effort QoS） | 显示 `speed x.xx m/s  steer x.x deg  gear D/R/N/P` |
| 起终点标签重叠 | 同坐标标签自动错开 80 m | `START` 与 `GOAL` 分开显示 |

`rtk_rviz_plugin` 新增 `autoware_vehicle_msgs` 依赖，编译 `rtk_planner rtk_rviz_plugin` 均通过。

### 8.6 下一轮、热切图与闸机联动

2026-12-10 后端接口实测结果：

| 用例 | 实测结果 |
|---|---|
| 运行中修改终点 | 发布 `set_end=100` 被后端拒绝，状态仍保持调试地图 `end=15873` |
| 运行中开始下一轮 | `/rtk_nav/next_round` 返回 `success=False`，提示先暂停 |
| 暂停后修改并下一轮 | `set_end=100` 生效；Next round 后恢复 `index=0/start=0/end=15873/started=false/paused=true` |
| 调试地图 → 完整地图 | `map_file=demo_waypoints.yaml`、`end=33705`；`/rtk_nav/full_route` 为 33706 点、约 6740.64 m |
| 完整地图 → 调试地图 | `map_file=demo_waypoints_debug.yaml`、`end=15873`；无重复 follower/launch 节点 |
| 左闸机状态联动 | 接近左闸机且未放行时 `gates.left=waiting`；发布 `left` 后变为 `open` |
| 到终点后直接下一轮 | `index=6560/goal_reached=true` 时 Next round 成功；状态清空，车辆回 `(3875,73836)` 附近 |
| 编译与插件加载 | `rtk_planner`、`rtk_rviz_plugin` 编译通过；新 RViz 日志含 `RTK nav panel initialized`，无插件加载错误 |
| 地图自动枚举 | 启动日志 `map list published: 3 yaml files`；`/rtk_nav/map_list` 返回 3 项且均 `valid:true`（33706 点/6740.89 m、15874 点/3174.41 m、221 点/44 m），含 `bounds`；面板下拉仅显示通过校验项 |
| 三图热切换 | 最终版本实测 `demo_waypoints.yaml` → `end:33705`、`example_waypoints.yaml` → `end:220`、`demo_waypoints_debug.yaml` → `end:15873`，均为 `started:false`、`paused:true`、车辆在新图起点 |
| 键盘节点自动拉起 | 在容器内用面板相同的启动命令实测：`/keyboard_speed_control` 节点出现并打印 `mode=limit` 启动日志；停止后图清理干净。面板按钮的实际点击效果仍需本机确认 |
| 面板控速链路 | 根因：`/planning/scenario_planning/max_velocity` 原订阅数为 0，限速无人消费。已在 follower 增加订阅并夹紧轨迹速度；实测目标 0.5 m/s 时车速 `0.507 m/s`、轨迹点 `0.5`，切 `Auto` 后车速升至 `1.57 m/s` 并继续加速 |

按钮的 `waiting→红色可点击`、`open→绿色` 以及 `Fit route / reset view` 的代码和插件加载已验证；受当前环境截图限制，最终颜色与点击后的画面恢复效果仍需在本机 RViz 做一次视觉确认，不能仅凭后端状态视为视觉验收完成。

2026-12-10 追加：面板新增 `Speed limit` 行的 `-` / `+` / `Auto` 控速按钮，通过 `/keyboard_speed/target_speed`、`/keyboard_speed/enable` 控制，不依赖终端 TTY；`rtk_rviz_plugin` 编译通过，重启 RViz 后日志含 `RTK nav panel initialized`。

同日故障与修复：用户反馈“当前状态无法恢复车辆运动”。实测 `/api/operation_mode/state` 为 `mode: 1`（STOP），且 `is_autonomous_mode_available: false`，同时诊断报 `/rviz` 重复。两条原因：

1. 先请求 AUTONOMOUS、后 Start，轨迹尚未发布，模式切换被拒；正确顺序必须先 Start。
2. 宿主机停止 RViz 后，容器内旧 `rviz2` 仍在运行，`/rviz` 重名使诊断持续 ERROR。

处理：结束旧 RViz 进程、保持单实例；面板新增 `Recover to start`（暂停→STOP→回起点→保持暂停）；`Start navigation` 自动按“先 Start 后 AUTONOMOUS”执行并重试。处理后实测 `mode: 2`、`speed 1.02 m/s`、`index` 前进；再执行暂停+STOP+Next round 回到 `index:0`、`paused:true`、`mode:1`、`speed 0`。完整状态矩阵与不可恢复操作清单见 [rtk_rviz_panel_buttons.md §9](rtk_rviz_panel_buttons.md#9-任意状态恢复到初始状态)。

## 9. 异常排查

| 现象 | 优先检查 | 处理 |
|---|---|---|
| Start 后没有轨迹 | `/rtk_nav/status` 的 `started` | 必须点击 Start 或调用 `/rtk_nav/start`；未开始时节点不发布轨迹 |
| AUTONOMOUS 不可用 | 是否已 Start、是否使用 `rtk-main.yaml` 诊断图、诊断图是否报 `Duplicated nodes detected` | 使用本手册 launch，不绕过 ADAPI；若存在重复实例，按 §9.1 清理后重启 |
| 车辆不动 | 初始化状态、AUTONOMOUS、起点/终点关系；仿真器日志是否一直 `waiting initialization...` | 确认 `state:3`（未设位姿就按 §5.2 连发 `/initialpose`），终点大于起点，停车 POI 已执行 Start |
| 车辆不动且面板 `mode STOP` | `/api/operation_mode/state` 的 `mode` | 点 `Start navigation`（会自动切 AUTONOMOUS）；或按 §5.4 先 Start 再切模式 |
| 切 AUTONOMOUS 返回 `target mode is not available` | 是否先 Start、`/planning/trajectory` 是否在发布、`is_autonomous_mode_available` | 先 Start 产生轨迹再切模式；检查诊断是否报重复节点 |
| 诊断报 `/rviz node is duplicated` | 是否有残留 `rviz2` 进程 | 按 §9.1 只保留一个 RViz；宿主机停止 `docker exec` 不保证杀掉容器内子进程 |
| 任意状态想回到初始 | — | 面板 `Recover to start`，或按 [按钮文档 §9](rtk_rviz_panel_buttons.md#9-任意状态恢复到初始状态) 的命令顺序 |
| 滚轮缩放后画面/文字整体倒置 | `Views → Current View → Scale` 是否变成负数；左键拖拽也可能改变 Angle | 点击 `Fit route / reset view`；或手动恢复正 Scale（调试 `0.8`、完整 `0.22`）和 `Angle=0`，无需重启 |
| 闸机按钮灰色、不能点击 | 尚未进入该闸机前 30 m 至零点后 4 m 的确认范围，或已经放行 | 灰色属正常联动；到待确认位置应变红，点击放行后变绿 |
| 终点已过但一直不 goal | 车速是否低于 0.15 m/s、是否使用旧二进制、轨迹点数是否只有 1 | 重新编译并重启；检查是否残留第二个 follower；旧版本到点后会滑行越过判定窗 |
| 闸机未开却穿过 | 是否当前版本、是否有重复实例 | 重新编译；确认未放行时闸机后续轨迹也全部零速 |
| 倒车向前加速 | 档位命令/报告是否仍为 2 | 立即切 STOP；正确版本进入倒车段前应先停稳再变为 20 |
| 进度突然回到 0 | 是否有多个 launch/follower | 按 §9.1 清理重复实例 |
| RViz 看到旧示例路线 | 当前显示的是 lanelet2 背景 | 隐藏 `Lanelet2VectorMap`、`RouteArea`，观察 `Trajectory` |
| 面板文字是英文 | 无 | 这是为避免容器字体问题而做的固定设计，不是资源加载失败 |

### 9.1 清理重复仿真实例

🐳 `autoware_sim`：

```bash
pgrep -af 'ros2 launch rtk_demos|rtk_waypoint_follower'
kill -INT <launch_PID>
```

等待进程退出后再次 `pgrep`。**只停止宿主机的 `docker exec` 进程，不一定会停止容器内 launch 子进程。**确认只剩一个 launch 后再开始验收。

RViz 同理，残留进程会让 `/rviz` 重名：

```bash
pgrep -af rviz2
kill <旧PID>
```

只保留一个 `rviz2`，等待约 10 秒后 `ros2 node list | grep -c "^/rviz$"` 应为 `1`。不要用 `pkill -f rviz2`，它会连同执行命令的 shell 一起杀掉。

### 9.2 异常运动时立即停车

🐳 `autoware_sim`：

```bash
ros2 service call /api/operation_mode/change_to_stop \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 service call /rtk_nav/reset std_srvs/srv/Trigger
```

不要在车辆尚未停稳时反复切换 AUTONOMOUS 或修改起终点。

### 9.3 面板点击无反应或车辆原地打转

按顺序检查：

1. **是否单实例**：`ros2 node list | sort | uniq -d` 应无输出。重复实例会互相覆盖状态、交替发布轨迹，表现为 Set 没反应、车辆原地左右打方向或“转圈”。按 §9.1 清理。
2. **是否已设初始位姿**：`ros2 topic echo /localization/initialization_state --once` 必须为 `state: 3`；仿真器日志不应再出现 `waiting initialization...`（§5.2 连发 `/initialpose`）。
3. **状态是否真的变了**：`ros2 topic echo /rtk_nav/status --once` 的 `start`/`end` 应等于面板输入。面板 `Set` 是通过话题发布的，单实例下应立即生效。
4. **是否在 AUTONOMOUS**：`/api/operation_mode/state` 的 `mode` 应为 2；STOP 下车辆不会动。
5. 仍异常时按 §9.2 停车，`kill -INT` 重启 launch，再按 §5.2→§5.4 重来。

## 10. 相关源码

- 地图生成：`rtk_demos/scripts/gen_demo_map.py`
- 地图文件：`rtk_demos/maps/demo_waypoints_debug.yaml`（调试）、`rtk_demos/maps/demo_waypoints.yaml`（完整）
- 插值、段归属、POI 吸附：`rtk_map/src/interpolation.cpp`
- 进度、终点、闸机、倒车和档位：`rtk_planner/src/rtk_waypoint_follower.cpp`
- RTK 控制/档位 launch：`rtk_demos/launch/rtk_simulation.launch.xml`
- 集成 launch：`rtk_demos/launch/rtk_nav.launch.xml`
- 英文面板：`rtk_rviz_plugin/src/rtk_nav_panel.cpp`
