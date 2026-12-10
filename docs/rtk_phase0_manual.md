# 阶段 0\~1 操作手册：Docker 环境、5 个包骨架与仿真启动

> 项目：Autoware RTK-Waypoint 导航（屏蔽 LiDAR/SLAM）
> 分支：`feature/rtk-navigation`
> 工作区：`src/local-rtk`（宿主机 `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk`）
> 参考计划：`docs/rtk_navigation_plan.md` §8.1、§10 阶段 0/1、§11.1 编译唯一性
> 实测日期：2026-12-09
> 实测状态：阶段 0 的步骤 1.3 \~ 6 已全部通过（✅ 已测试）；阶段 1 仿真基线（§8.2 \~ §8.7）已于 2026-12-09 实测通过（✅），阶段 1 RTK 代码尚待开发

***

## 0. 环境说明（先读）

### 0.1 用哪个容器

| 容器             | 用途                   | 图形界面           | 使用阶段           |
| -------------- | -------------------- | -------------- | -------------- |
| `aw_dev`       | 编译、跑无界面 ROS 节点、gdb   | ❌ 无 X          | ✅ 阶段 0、阶段 1 编译 |
| `autoware_sim` | 仿真栈、RViz、plotjuggler | ✅ `DISPLAY=:0` | ✅ 阶段 1 仿真      |

结论：

- **建包、编译、无界面冒烟测试在 `aw_dev` 里完成（阶段 0）。**
- **阶段 1 运行 `planning_simulator` + RViz 时不在 `aw_dev`，而是在 `autoware_sim` 容器。**
  `aw_dev` 没有接 X，强行起 RViz 会报 `Couldn't open X display`。
  `autoware_sim` 的启动、进入和仿真命令见 §8。

### 0.2 路径对应关系

所有容器内命令都使用容器路径：

| 🖥 宿主机                                                | 🐳 容器                                |
| ----------------------------------------------------- | ------------------------------------ |
| `/home/wayne/.cache/awtest/ws`                        | `/home/aw/ws`                        |
| `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk` | `/home/aw/ws/autoware/src/local-rtk` |

### 0.3 前置状态

- 5 个包骨架已创建：`rtk_map`、`rtk_localization`、`rtk_planner`、`rtk_rviz_plugin`、`rtk_demos`（均为 `ament_cmake`）。
- 按 §11.1 已屏蔽数据工作区的 keyboard 包：
  `src/local/keyboard_speed_controller/COLCON_IGNORE`、`src/local/keyboard_speed_control/COLCON_IGNORE`。
  两个文件是空标记文件，只影响 colcon 发现，不修改 `src/local` 的代码。

***

## 1. 🖥 宿主机：确认并进入 aw\_dev

### 1.1 查看容器状态 ✅ 已测试

🖥 宿主机

```bash
docker ps -a --filter name=aw_dev
```

期望：能看到 `aw_dev`，STATUS 为 `Up ...`（本次实测为 `Up 11 minutes`）。
若为 `Exited ...`，执行 1.2。

### 1.2 启动容器（仅当已退出）⏳ 未测试（本次容器本就在运行）

🖥 宿主机

```bash
docker start aw_dev
```

期望：终端输出 `aw_dev`，再次执行 1.1 状态变为 `Up ...`。

注意：**不要启动 `aw_build`**。它的启动命令会执行 `rm -rf autoware`，会清空工作区源码和编译产物。

### 1.3 进入容器命令行 ✅ 已测试

🖥 宿主机

```bash
docker exec -it -u aw aw_dev bash -l
```

期望：提示符从宿主机变为容器内用户，`whoami` 为 `aw`。本次实测提示符：

```
aw@wayne-NUC:~$
```

❌ 错误做法（不要用）：

```
~~docker exec -it aw_dev bash~~
```

原因：省略 `-u aw` 时容器默认以 **root** 进入，`colcon build` 生成的 `build/`、`install/` 属主会变成 `root`，回到宿主机后用普通用户再次编译会报权限错误。本阶段已实际出现过一次：清理 `build/rtk_*`、`install/rtk_*` 后以 `aw` 用户重建才恢复。

### 1.4 确认身份与工作区 ✅ 已测试

🐳 容器 `aw_dev`

```bash
whoami
pwd
ls /home/aw/ws/autoware/src/local-rtk
```

本次实测输出：

```
aw
/home/aw
README.md  keyboard_speed_control     rtk_demos         rtk_map      rtk_rviz_plugin
docs       keyboard_speed_controller  rtk_localization  rtk_planner
```

期望：`whoami` 为 `aw`，且能看到 `rtk_demos`、`rtk_localization`、`rtk_map`、`rtk_planner`、`rtk_rviz_plugin` 五个目录。

***

## 2. 🐳 aw\_dev：加载 ROS 环境并检查包唯一性 ✅ 已测试

🐳 容器 `aw_dev`

```bash
source /opt/ros/jazzy/setup.bash
cd /home/aw/ws/autoware
colcon list | grep -E "^(keyboard|rtk_)"
```

本次实测输出：

```
keyboard_speed_control	src/local-rtk/keyboard_speed_control	(ros.ament_python)
keyboard_speed_controller	src/local-rtk/keyboard_speed_controller	(ros.ament_cmake)
rtk_demos	src/local-rtk/rtk_demos	(ros.ament_cmake)
rtk_localization	src/local-rtk/rtk_localization	(ros.ament_cmake)
rtk_map	src/local-rtk/rtk_map	(ros.ament_cmake)
rtk_planner	src/local-rtk/rtk_planner	(ros.ament_cmake)
rtk_rviz_plugin	src/local-rtk/rtk_rviz_plugin	(ros.ament_cmake)
```

期望：

1. keyboard 只有一份，且路径为 `src/local-rtk/...`；
2. 5 个 `rtk_*` 包全部被识别；
3. 没有出现 `src/local/keyboard_*`。

若出现 `src/local/keyboard_*`，说明 §11.1 屏蔽未生效，补执行：

```bash
touch /home/aw/ws/autoware/src/local/keyboard_speed_controller/COLCON_IGNORE
touch /home/aw/ws/autoware/src/local/keyboard_speed_control/COLCON_IGNORE
```

***

## 3. 🐳 aw\_dev：编译 5 个包 ✅ 已测试

🐳 容器 `aw_dev`

```bash
source /opt/ros/jazzy/setup.bash
cd /home/aw/ws/autoware
colcon build --symlink-install \
  --packages-select rtk_map rtk_localization rtk_planner rtk_rviz_plugin rtk_demos \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

本次实测输出（末尾）：

```
Starting >>> rtk_localization
Starting >>> rtk_map
Starting >>> rtk_planner
Starting >>> rtk_rviz_plugin
Finished <<< rtk_planner [0.12s]
Finished <<< rtk_localization [0.14s]
Finished <<< rtk_map [0.15s]
Finished <<< rtk_rviz_plugin [0.17s]
Starting >>> rtk_demos
Finished <<< rtk_demos [0.06s]

Summary: 5 packages finished [1.89s]
```

期望：最后一行是 `Summary: 5 packages finished [...]`，且没有 `Failed`、没有 `error`。

说明：增量编译时单个包 0.1\~3 秒都属正常，耗时不是验收指标。

***

## 4. 🐳 aw\_dev：校验安装产物 ✅ 已测试

### 4.1 检查包注册

🐳 容器 `aw_dev`

```bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 pkg list | grep "^rtk_"
```

本次实测输出：

```
rtk_demos
rtk_localization
rtk_map
rtk_planner
rtk_rviz_plugin
```

### 4.2 检查可执行文件与插件库

🐳 容器 `aw_dev`

```bash
ls /home/aw/ws/autoware/install/rtk_map/lib/rtk_map
ls /home/aw/ws/autoware/install/rtk_localization/lib/rtk_localization
ls /home/aw/ws/autoware/install/rtk_planner/lib/rtk_planner
ls /home/aw/ws/autoware/install/rtk_rviz_plugin/lib
ls /home/aw/ws/autoware/install/rtk_rviz_plugin/share/rtk_rviz_plugin/plugin_description.xml
```

本次实测输出：

```
rtk_map_node
rtk_localization_node
rtk_planner_node
librtk_rviz_plugin.so
/home/aw/ws/autoware/install/rtk_rviz_plugin/share/rtk_rviz_plugin/plugin_description.xml
```

### 4.3 关于 `local_setup.bash not found` 提示

`source install/setup.bash` 时本次实测出现以下提示：

```
not found: ".../autoware_cuda_utils/share/autoware_cuda_utils/local_setup.bash"
not found: ".../autoware_tensorrt_common/share/autoware_tensorrt_common/local_setup.bash"
...（共 8 条，均为 autoware_cuda_* / bevdet_vendor / cuda_blackboard 等）
```

这是该工作空间既有的残留 install 记录（对应包未安装/被清理），**与本次 5 个 rtk 包无关**，不影响 `ros2 pkg list` 和后续编译，可忽略。

***

## 5. 🐳 aw\_dev：节点冒烟测试 ✅ 已测试

🐳 容器 `aw_dev`

```bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
timeout 3 ros2 run rtk_map rtk_map_node
```

本次实测输出：

```
[INFO] [1796815759.277866534] [rtk_map]: rtk_map skeleton ready
[INFO] [1796815762.036544060] [rclcpp]: signal_handler(SIGINT/SIGTERM)
```

期望：看到 `rtk_map skeleton ready` 即通过。

说明：`timeout 3` 会在 3 秒后主动结束节点，命令退出码为 `124`，属正常，不代表失败。

***

## 6. 阶段 0 验收清单

| # | 检查项    | 期望                                                         | 实测结果        |
| - | ------ | ---------------------------------------------------------- | ----------- |
| 1 | 进入容器用户 | `whoami` = `aw`                                            | ✅ 通过        |
| 2 | 包发现唯一性 | 只有一份 keyboard，5 个 `rtk_*`                                  | ✅ 通过        |
| 3 | 编译结果   | `Summary: 5 packages finished`                             | ✅ 通过（1.89s） |
| 4 | 包注册    | `ros2 pkg list` 有 5 个 `rtk_*`                              | ✅ 通过        |
| 5 | 产物     | 3 个节点 + `librtk_rviz_plugin.so` + `plugin_description.xml` | ✅ 通过        |
| 6 | 节点启动   | 打印 `rtk_map skeleton ready`                                | ✅ 通过        |

结论：阶段 0 验收通过，可进入阶段 1（RTK 定位替换）。

***

## 7. 按需：切回数据工作区时的反向屏蔽 ⏳ 未测试

只在回到 `src/local`（数据工作区）开发时执行；当前 RTK 阶段不要执行。

🐳 容器 `aw_dev`

```bash
rm /home/aw/ws/autoware/src/local/keyboard_speed_controller/COLCON_IGNORE
rm /home/aw/ws/autoware/src/local/keyboard_speed_control/COLCON_IGNORE
touch /home/aw/ws/autoware/src/local-rtk/keyboard_speed_controller/COLCON_IGNORE
touch /home/aw/ws/autoware/src/local-rtk/keyboard_speed_control/COLCON_IGNORE
```

规则：同一时刻，全工作空间内同名包只允许一份未被 `COLCON_IGNORE` 屏蔽。

***

## 8. 阶段 1：仿真启动步骤（`autoware_sim`）

### 8.1 分工与当前代码状态

- 阶段 1 目标：屏蔽 LiDAR/SLAM，用 RTK 定位替代，并在 `planning_simulator` + RViz 中观察。
- **编译在 `aw_dev`，运行仿真在 `autoware_sim`**；两者共用 `/home/aw/ws`，`aw_dev` 编出的 `install/` 在 `autoware_sim` 里可直接 `source`。
- 当前代码状态（2026-12-09 已完成）：
  - `rtk_sim_pose` 已实现：订阅 `/simulation/debug/localization/pose_estimator/pose_with_covariance`（仿真 ground truth），叠加水平高斯噪声（默认 σ=0.015 m），发布 `/localization/pose_estimator/pose_with_covariance`（map 帧）。
  - `rtk_demos/launch/rtk_simulation.launch.xml` 已实现：`launch_map:=false` 后单独加载 lanelet2（`use_pointcloud_map:=false`），不启动 NDT、不发布 `/map/pointcloud_map`。
- 因此本节分三部分：
  - §8.2 \~ §8.4：环境准备（容器 / X11 / ROS 环境）；
  - §8.5：旧基线（`keyboard_demo.launch.py`，仍加载点云地图，仅作对照）；
  - §8.5.1：阶段 1 **改造版**（`rtk_simulation.launch.xml`）；§8.8 为实测验收结果。

### 8.2 🖥 宿主机：确认 / 启动 `autoware_sim`

🖥 宿主机

```bash
docker ps -a --filter name=autoware_sim
```

按输出分三种情况：

1. 无输出（容器不存在）→ 执行 8.2.1 创建容器；
2. 状态为 `Up ...` → 直接进入 §8.3；
3. 状态为 `Exited ...` → 执行 `docker start autoware_sim`，再进入 §8.3。

#### 8.2.1 创建并启动仿真容器

🖥 宿主机：先放行容器访问 X（宿主机重启 / 重新登录后需重做，否则 RViz 起不来）

```bash
xhost +local:
```

期望：输出 `non-network local connections being added to access control list`；再执行 `xhost`，应能看到一行 `LOCAL:`。

🖥 宿主机：创建容器

```bash
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  autoware-sim:custom \
  -lc 'sleep infinity'
```

期望：终端打印一串 64 位十六进制容器 ID。

若提示 `name "autoware_sim" is already in use`，先删旧容器再重跑：

```bash
docker rm -f autoware_sim
```

说明：`--rm` 表示容器停止后自动删除；源码、`build/`、`install/` 都在 bind mount 里，不会丢。

### 8.3 🖥 宿主机：进入仿真容器

🖥 宿主机

```bash
docker exec -it -u aw autoware_sim bash
```

期望提示符：

```
aw@wayne-NUC:~$
```

🐳 容器 `autoware_sim`

```bash
echo $DISPLAY
```

期望：`:0`。若为空或后续 RViz 报 `Couldn't open X display`，先确认宿主机处于桌面图形会话，并在宿主机执行 `ls /tmp/.X11-unix`（期望能看到 `X0`）。

### 8.4 🐳 容器内：加载 ROS 与工作空间环境

🐳 容器 `autoware_sim`

```bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
cd /home/aw/ws/autoware
```

期望：加载完成，无报错。可能再次出现 §4.3 的 `autoware_cuda_* local_setup.bash not found` 提示，属既有残留，可忽略。

### 8.5 🐳 容器内：启动仿真基线（现有 demo）✅ 已测试

🐳 容器 `autoware_sim`

```bash
ros2 launch keyboard_speed_controller keyboard_demo.launch.py \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  mode:=limit
```

本次实测结果（2026-12-09，执行 `xhost +local:` 之后）：

- RViz 正常弹出，能看到 lanelet2 地图与车辆；
- 可在 RViz 中设置起点 / 终点；
- 未再出现 `rviz2 ... exit code -6`；
- 键盘控制见 §8.6。

#### 8.5.0 重复节点告警的处理（2026-12-10 实测）

现象：

```text
[autoware_duplicated_node_checker_node-3] [WARN] [1796866245.587156632]
[system.duplicated_node_checker]: /control/trajectory_follower/controller_node_exe node is duplicated.
```

原因：上一次仿真实例没有完全退出。`Ctrl+C` / `pkill -f ros2 launch` 只杀 launch 父进程，子节点会被 PID 1 收养继续运行；再启动第二个实例就会出现同名节点重复。

🐳 清理（容器 `autoware_sim`，启动新实例前执行）：

```bash
# 1) 先看还有哪些残留
ps -eo pid,etime,cmd | grep -E '[a]utoware/install|[r]os2 launch|[r]viz2'

# 2) 彻底清理（先优雅、再强杀）
pkill -INT -f '[r]os2 launch'; sleep 3
pkill -9 -f '[a]utoware/install'
pkill -9 -f '[/]opt/ros/jazzy/lib'
pkill -9 -f '[r]viz2'
pkill -9 -f '[r]os2-daemon'
sleep 2

# 3) 验收：应输出 0
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash 2>/dev/null
ros2 node list 2>/dev/null | wc -l
```

2026-12-10 实测：清理后 `ros2 node list | wc -l` = `0`；重新启动 `rtk_simulation.launch.xml` 后未再出现 duplicated 告警。

❌ 踩坑：~~只执行 `pkill -f rtk_simulation` 或 `pkill -f keyboard_demo` 后立刻重启~~
原因：匹配的是 launch 命令行，子节点不匹配，仍会残留；必须按上面的进程路径清理，或在启动终端 `Ctrl+C` 后确认 `ros2 node list` 为空再启动。

期望：

1. 终端持续打印大量节点启动日志，无 `Failed`、无进程退出；
2. 弹出 RViz 窗口，能看到 lanelet2 地图和车辆模型；
3. 无 `Failed to load map` / `Couldn't open X display` 报错。

说明：

- 该 launch 包含 `planning_simulator` + 自定义 RViz，**不包含键盘控速节点**（键盘节点需要独立 TTY，见 §8.6）；
- 这是**基线**：仍会加载点云地图（`pointcloud_map.pcd`），且没有 `/localization/pose_estimator/pose_with_covariance`。这两点正是阶段 1 要改掉的；
- 不要额外传 `use_sim_time:=true`，`keyboard_demo.launch.py` 已按墙上时钟设计。

❌ 本次实测遇到的问题（2026-12-09）：~~跳过 `xhost +local:` 直接启动本 launch~~

现象：

- 仿真栈其它节点正常启动（能看到 lanelet2 地图加载成功）；
- `rviz2` 约 3 秒后退出，日志为 `process has died [pid ..., exit code -6 ...]`；
- 单独在容器内启动 RViz 报：

```
Authorization required, but no authorization protocol specified

qt.qpa.xcb: could not connect to display :0
qt.qpa.plugin: Could not load the Qt platform plugin "xcb" in "" even though it was found.
This application failed to start because no Qt platform plugin could be initialized.
```

原因：宿主机 X11 访问控制开启，容器没有授权，RViz 无法连接 `:0`。
处理：在宿主机执行 §8.2.1 的 `xhost +local:`，再重新启动本 launch。

### 8.5.1 🐳 容器内：启动阶段 1 改造版（RTK）✅ 已测试

🐳 容器 `autoware_sim`（先按 §8.4 加载环境）

```bash
ros2 launch rtk_demos rtk_simulation.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning
```

本次实测（2026-12-09）：

- 56 个进程全部启动，RViz 正常弹出（日志 `OpenGl version: 4.5`）；
- `rtk_sim_pose` 日志：
  `rtk_sim_pose ready: /simulation/debug/localization/pose_estimator/pose_with_covariance -> /localization/pose_estimator/pose_with_covariance (horizontal sigma=0.015 m)`；
- `autoware_lanelet2_map_loader` 正常加载，日志 `Succeeded to load lanelet2_map. Map is published.`；
- 没有 `pointcloud_map_loader`，没有 NDT。

启动后需要初始化（与基线流程一致）：

1. RViz 工具栏 **2D Pose Estimate** 设起点（本次 sample 地图实测位姿：`x=3875.445, y=73844.168, qz=-0.5177, qw=0.8555`）；
2. 等日志出现 `AutowareState: Initializing => Planning => WaitingForEngage`；
3. RViz 右侧 **OperationMode** 面板点 **AUTONOMOUS**；
4. 工具栏 **2D Goal Pose** 设终点，规划出轨迹后车辆自动行驶。

命令行等价流程（可选）：

```bash
# 1) 设初始位姿：必须走 /initialpose（经 ADAPI），不要直接发 /initialpose3d
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"

# 2) 切自动驾驶
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"

# 3) 设目标点（约 60 m 前方）
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
"{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: -0.5177, w: 0.8555}}}"
```

实测结果：`change_to_autonomous` 返回 `success=True`；`/planning/trajectory` 约 10 Hz；`/vehicle/status/velocity_status` 的 `longitudinal_velocity` 从 0 上升至 **4.17 m/s**，车辆沿规划轨迹行驶。

❌ 踩坑（已修正，勿重复）：~~直接 `ros2 topic pub --once /initialpose3d ...` 设初始位姿~~

原因：`/initialpose3d` 只是仿真器输入，绕过了 ADAPI。此时 `/autoware/localization/state` 保持 ERROR，MRM 每 3 秒进入一次 `EMERGENCY_STOP`（日志 `MRM State changed: NORMAL -> MRM_OPERATING`、`vehicle_cmd_gate: Emergency!`），车速恒为 0。必须发 `/initialpose`（与 RViz 2D Pose Estimate 同路径）。

### 8.6 🖥 可选：另开终端启动键盘控速 ✅ 已测试

需要键盘控速时，在宿主机**另开一个终端**：

🖥 宿主机

```bash
docker exec -it -u aw autoware_sim bash
```

🐳 容器 `autoware_sim`

```bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 run keyboard_speed_controller keyboard_speed_controller_node \
  --ros-args -p mode:=limit -p initial_speed:=3.0
```

期望：节点启动并打印状态；按键生效：

| 按键  | 作用        |
| --- | --------- |
| `w` | 加速        |
| `s` | 减速        |
| 空格  | 切换键盘 / 自动 |
| `0` | 立即停车      |
| `r` | 复位到初始速度   |
| `q` | 退出        |

注意：必须用 `docker exec -it` 进入（有 TTY），键盘才生效；用 `ros2 launch` 后台启动会自动禁用键盘。

本次实测结果（2026-12-09）：键盘控制效果与既有测试一致（加速、减速、切换、停车均正常）。

### 8.7 🐳 基线验证（另开终端）

🐳 容器 `autoware_sim`（新终端，先按 §8.4 加载环境）

```bash
ros2 node list | grep -E "simple_planning_simulator|rviz2"
```

期望：能看到仿真器节点和 RViz 节点，节点名类似：

```
/simulation/simple_planning_simulator
/rviz2
```

🐳 容器 `autoware_sim`

```bash
ros2 topic list | grep -E "localization|pose_with_covariance|pointcloud_map"
```

基线期望包含：

```
/localization/kinematic_state
/localization/acceleration
/simulation/debug/localization/pose_estimator/pose_with_covariance
/map/pointcloud_map
```

🐳 容器 `autoware_sim`

```bash
ros2 topic echo /simulation/debug/localization/pose_estimator/pose_with_covariance --once
```

期望：输出一条 `PoseWithCovarianceStamped` 消息，`header.frame_id` 为 `map`。

关键对照：基线阶段

- **没有** `/localization/pose_estimator/pose_with_covariance`（阶段 1 的 `rtk_sim_pose` 才发布）；
- **有** `/map/pointcloud_map`（阶段 1 的 launch 改造后才消失）。

#### 8.7.1 基线实测原始输出（2026-12-09）

```text
2026年12月9日
wayne@wayne-NUC:~/.cache/awtest/ws/autoware$ docker exec -it -u aw autoware_sim bash
aw@wayne-NUC:~$ source /opt/ros/jazzy/setup.bash
aw@wayne-NUC:~$ source /home/aw/ws/autoware/install/setup.bash
not found: "/home/aw/ws/autoware/install/autoware_cuda_utils/share/autoware_cuda_utils/local_setup.bash"
not found: "/home/aw/ws/autoware/install/autoware_tensorrt_common/share/autoware_tensorrt_common/local_setup.bash"
not found: "/home/aw/ws/autoware/install/autoware_tensorrt_classifier/share/autoware_tensorrt_classifier/local_setup.bash"
not found: "/home/aw/ws/autoware/install/autoware_tensorrt_plugins/share/autoware_tensorrt_plugins/local_setup.bash"
not found: "/home/aw/ws/autoware/install/bevdet_vendor/share/bevdet_vendor/local_setup.bash"
not found: "/home/aw/ws/autoware/install/cuda_blackboard/share/cuda_blackboard/local_setup.bash"
not found: "/home/aw/ws/autoware/install/autoware_cuda_pointcloud_preprocessor/share/autoware_cuda_pointcloud_preprocessor/local_setup.bash"
not found: "/home/aw/ws/autoware/install/autoware_ground_segmentation_cuda/share/autoware_ground_segmentation_cuda/local_setup.bash"
aw@wayne-NUC:~$ ros2 node list | grep -E "simple_planning_simulator|rviz2"
/rviz2
/simulation/simple_planning_simulator
```

### 8.8 🐳 阶段 1 验收（✅ 已测试，2026-12-09）

🐳 容器 `autoware_sim`（先按 §8.5.1 启动 RTK 改造版仿真）

```bash
ros2 topic echo /localization/pose_estimator/pose_with_covariance --once
ros2 node list | grep -i ndt
ros2 topic list | grep -i pointcloud_map
```

实测输出：

```yaml
# ros2 topic echo /localization/pose_estimator/pose_with_covariance --once
header:
  stamp:
    sec: 1796819105
    nanosec: 616727807
  frame_id: map
pose:
  pose:
    position:
      x: 3875.4818231334034
      y: 73844.1669185241
      z: 0.0
    orientation:
      x: -0.000412492480161854
      y: -0.0006816444210517019
      z: -0.5177273950475495
      w: 0.8555452703557631
  covariance:
  - 0.000225   # X 方差 = (0.015 m)^2
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.000225   # Y 方差
  # ... 其余为 0
```

- 同一时刻 ground truth：`x=3875.445, y=73844.168`；RTK 输出 `x=3875.4818, y=73844.1669`，即 X 偏差约 **3.7 cm**、Y 偏差约 **0.1 cm**，符合 σ=1.5 cm 高斯噪声；
- 话题频率约 **40 Hz**（`ros2 topic hz`）；
- `ros2 node list | grep -i ndt` → 无输出；
- `ros2 topic list | grep -i pointcloud_map` → 无输出。

| 验收项                       | 结果                                                  |
| ------------------------- | --------------------------------------------------- |
| pose 在 map 帧、连续、噪声 1–2 cm | ✅ frame\_id=map，40 Hz，σ=1.5 cm，协方差 0.000225         |
| 无 NDT                     | ✅ 空输出                                               |
| 无点云地图                     | ✅ 空输出                                               |
| RViz / 起终点 / 自动驾驶         | ✅ RViz 弹出；设起点后 `WaitingForEngage`；切自动驾驶后车速 4.17 m/s |
| 键盘控速                      | ✅ 流程与基线一致（§8.6），控制链未改动                              |

### 8.9 停止仿真

1. 在 `ros2 launch` 所在终端按 `Ctrl+C`；
2. 键盘节点终端按 `q` 退出（或 `Ctrl+C`）；
3. 🖥 宿主机停止并删除容器：

```bash
docker stop autoware_sim
```

期望：终端输出 `autoware_sim`。容器因 `--rm` 会自动删除，下次按 §8.2.1 重新创建即可。

***

## 9. 阶段 2：地图格式与校验工具（✅ 已测试，2026-12-10）

### 9.1 已实现能力

| 能力 | 说明 |
|---|---|
| 地图加载 | `load_map()` 读取 plan §4 的 YAML（`format_version` / `projection` / `pois` / `segments`） |
| GPS→XY | 小范围近似 ENU：`x=(lon-lon0)·cos(lat0)·111320`，`y=(lat-lat0)·110540` |
| 20cm 插值 | 各段点列首尾相接（重合点去重）→ 累计弧长 → 等距采样；段内线性插值 |
| yaw | 前向差分（plan §6） |
| POI | 吸附到最近 waypoint；`parking` / `standby` / `gate_wait` / `charging` 处速度置 0 |
| 倒车段 | `direction: reverse` 写入 waypoint 的 `reverse` 标志 |
| 校验工具 | `rtk_map_tool --map <yaml> --stats`，间距超差时返回码 3 |

> 当前仅实现 `projection.type: enu`；`utm` 留到实车阶段（plan §5）。

### 9.2 🐳 aw_dev：编译

```bash
source /opt/ros/jazzy/setup.bash
cd /home/aw/ws/autoware
colcon build --symlink-install --packages-select rtk_map rtk_demos \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

实测：`Summary: 2 packages finished`。

2026年12月10日-9时57分

aw\@wayne-NUC:\~/ws/autoware\$ colcon build --symlink-install --packages-select rtk\_map rtk\_demos \
\--cmake-args -DCMAKE\_BUILD\_TYPE=Release
Starting >>> rtk\_map
Finished <<< rtk\_map \[0.45s]
Starting >>> rtk\_demos
Finished <<< rtk\_demos \[3.94s]

Summary: 2 packages finished \[6.11s]

### 9.3 🐳 aw_dev：校验示例地图

```bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 run rtk_map rtk_map_tool -- \
  --map /home/aw/ws/autoware/src/local-rtk/rtk_demos/maps/example_waypoints.yaml --stats
```

实测输出（2026-12-10）：

```text
[rtk_map] map: stage2_example (format 1.0)
[rtk_map] projection: enu origin=(31.230400, 121.473700, 4.000000)
[rtk_map] segments: 3
[rtk_map] total_length_m: 44.000000
[rtk_map] waypoints: 221
[rtk_map] spacing_arc_m: min=0.200000 max=0.200000 mean=0.200000
[rtk_map] spacing_euclid_m: min=0.200000 max=0.200000
[rtk_map] spacing_ok(arc 0.19~0.21m): true
[rtk_map] yaw_jump_rad: intra_segment_max=0.000000 junction_max=1.570796
[rtk_map] pois: 3
[rtk_map]   - parking_start [parking] xy=(0.000000, 0.000000) speed=0.000000
[rtk_map]   - gate_left_in [gate_wait] xy=(26.000000, 0.000000) speed=0.000000
[rtk_map]   - parking_end [parking] xy=(36.000000, 8.000000) speed=0.000000
[rtk_map] segment_ends_s: 6.000000 36.000000 44.000000
```

反向段检查（`--dump`）：

```text
[rtk_map] wp[180] s=36.000000 xy=(36.000000, 0.000000) yaw=1.570796 v=0.500000 seg=reverse_parking poi= reverse
[rtk_map] wp[220] s=44.000000 xy=(36.000000, 8.000000) yaw=1.570796 v=0.000000 seg=reverse_parking poi=parking_end reverse
```

| 验收项 | 结果 |
|---|---|
| 段数 / 总弧长 / waypoint 数 | 3 / 44.000 m / 221 |
| 相邻间距误差 < 1cm | ✅ 弧长间距恒为 0.200 m |
| yaw 连续 | ✅ 段内最大跳变 0.000 rad |
| yaw 段交界 | 1.5708 rad（90° 倒车入位转角，按设计计入交界） |
| POI 全部解析 | ✅ 3/3，`parking*` 与 `gate_wait` 处速度 0 |
| 反向段标记 | ✅ `reverse_parking` 的 waypoint 均带 `reverse` |

说明：`spacing_euclid_m` 在折线拐角处会略小于 0.2 m（弦长 < 弧长），验收以**弧长间距**为准，与 plan §6 的等距定义一致。

2026年12月10日-9时59分

aw\@wayne-NUC:\~/ws/autoware\$ colcon build --symlink-install --packages-select rtk\_map rtk\_demos \
\--cmake-args -DCMAKE\_BUILD\_TYPE=Release
Starting >>> rtk\_map
Finished <<< rtk\_map \[0.45s]
Starting >>> rtk\_demos
Finished <<< rtk\_demos \[3.94s]

Summary: 2 packages finished \[6.11s]
aw\@wayne-NUC:~~/ws/autoware\$ ros2 run rtk\_map rtk\_map\_tool -- \
\--map /home/aw/ws/autoware/src/local-rtk/rtk\_demos/maps/example\_waypoints.yaml --stats
\[rtk\_map] map: stage2\_example (format 1.0)
\[rtk\_map] projection: enu origin=(31.230400, 121.473700, 4.000000)
\[rtk\_map] segments: 3
\[rtk\_map] total\_length\_m: 44.000000
\[rtk\_map] waypoints: 221
\[rtk\_map] spacing\_arc\_m: min=0.200000 max=0.200000 mean=0.200000
\[rtk\_map] spacing\_euclid\_m: min=0.200000 max=0.200000
\[rtk\_map] spacing\_ok(arc 0.19~~0.21m): true
\[rtk\_map] yaw\_jump\_rad: intra\_segment\_max=0.000000 junction\_max=1.570796
\[rtk\_map] pois: 3
\[rtk\_map] - parking\_start \[parking] xy=(0.000000, 0.000000) speed=0.000000
\[rtk\_map] - gate\_left\_in \[gate\_wait] xy=(26.000000, 0.000000) speed=0.000000
\[rtk\_map] - parking\_end \[parking] xy=(36.000000, 8.000000) speed=0.000000
\[rtk\_map] segment\_ends\_s: 6.000000 36.000000 44.000000

## 附录 A：阶段 1 仿真常见问题

| 现象                                                                                                                                            | 原因                                                                 | 处理                                                                                           |
| --------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------ | -------------------------------------------------------------------------------------------- |
| `Couldn't open X display` / `qt.qpa.xcb: could not connect to display :0` / `Authorization required, but no authorization protocol specified` | 宿主机 X11 访问控制开启，容器未授权                                               | 宿主机执行 `xhost +local:`，确认 `xhost` 输出里有 `LOCAL:`，再重启 RViz / launch                             |
| `rviz2` 报 `process has died [pid ..., exit code -6 ...]`，其它节点仍在运行                                                                             | RViz 连不上 X（同上）                                                     | 按上一行处理；这是 RViz 单进程退出，不代表仿真栈失败                                                                |
| `name "autoware_sim" is already in use`                                                                                                       | 同名容器已存在                                                            | `docker rm -f autoware_sim` 后重跑 §8.2.1                                                       |
| `source: .../local_setup.bash: No such file`                                                                                                  | 工作空间既有残留 install 记录                                                | 忽略，不影响 rtk 包与仿真                                                                              |
| RViz 里看不到车                                                                                                                                    | VehicleModel 参数未加载                                                 | `rtk_simulation.launch.xml` 已从 `vehicle_info.param.yaml` 传入参数；旧基线用 `keyboard_demo.launch.py` |
| 键盘无反应                                                                                                                                         | 启动方式没有 TTY                                                         | 用 `docker exec -it` 前台 `ros2 run`，不要用 `ros2 launch` 后台启动键盘节点                                 |
| 启动后车不动，日志 `simple_planning_simulator: waiting initialization...`                                                                              | 未设置初始位姿                                                            | RViz **2D Pose Estimate**，或发 `/initialpose`                                                  |
| `duplicated_node_checker` 报 `/control/trajectory_follower/controller_node_exe node is duplicated`                                                    | 上一实例未完全退出，子节点被 PID 1 收养                                        | 按 §8.5.0 清理到 `ros2 node list` 为 0 再启动                                                   |
| 设了位姿仍不动，日志反复 `MRM State changed: NORMAL -> MRM_OPERATING` / `vehicle_cmd_gate: Emergency!`                                                    | 用 `/initialpose3d` 绕过 ADAPI，`/autoware/localization/state` 仍 ERROR | 改发 `/initialpose`，再调 `/api/operation_mode/change_to_autonomous`                              |
| `launch configuration 'scenario_simulation' does not exist`                                                                                   | `tier4_simulator_component.launch.xml` 内部引用该变量，父 launch 未声明        | 在父 launch 声明 `<arg name="scenario_simulation" default="false"/>`（本包已修正）                      |
| RViz 不启动，`process started` 只到 `rtk_sim_pose`                                                                                                  | 父 launch 的 `rviz` 参数与 include 内同名 arg 冲突，被覆盖为 `false`              | 参数改名为 `launch_rviz`（本包已修正）                                                                   |

### 附录 A.1 基线实测原始输出（2026-12-09，`keyboard_demo` / 旧流程）

```text
aw@wayne-NUC:~$ ros2 node list | grep -E "simple_planning_simulator|rviz2"
/rviz2
/simulation/simple_planning_simulator
aw@wayne-NUC:~$ ^C
aw@wayne-NUC:~$ ros2 topic list | grep -E "localization|pose_with_covariance|pointcloud_map"
/api/localization/initialization_state
/localization/acceleration
/localization/initialization_state
/localization/kinematic_state
/map/pointcloud_map
/map/pointcloud_map_metadata
/simulation/debug/localization/pose_estimator/pose_with_covariance
/system/component_state_monitor/component/autonomous/localization
/system/component_state_monitor/component/launch/localization
aw@wayne-NUC:~$ ros2 topic echo /simulation/debug/localization/pose_estimator/pose_with_covariance --once
header:
  stamp:
    sec: 1796818287
    nanosec: 73725556
  frame_id: map
pose:
  pose:
    position:
      x: 3883.156554145314
      y: 73830.37353753143
      z: 19.228385796664497
    orientation:
      x: 0.000844690180659238
      y: 0.0013718760918059404
      z: 0.5243032595865837
      w: -0.8515300913305242
  covariance:
  - 0.0225
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0225
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0225
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.000625
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.000625
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.000625
---
```
