# Autoware 节点开发实战：键盘控速 + 自动驾驶轨迹跟随

> 目标：从零写一个 Autoware 节点，实现「纵向速度用键盘控制、横向转向仍由自动驾驶的轨迹跟随完成」，并能一键切回全自动。
> 环境：Autoware 2.0（universe，镜像 `ghcr.io/autowarefoundation/autoware:universe-jazzy`）+ planning simulator。
> 本文全部命令都实测过，实测数据见每节末尾的「实测」表。被划掉的命令是走过但失败的路，保留原因供排错。

***

## 0. 结论

| 问题        | 答案                                                                                        |
| --------- | ----------------------------------------------------------------------------------------- |
| 演示叫什么     | `keyboard_speed_control`，Python 节点，约 220 行，含两种模式                                          |
| 方案 A      | 发布 `/planning/scenario_planning/max_velocity`（官方外部限速）。**不改容器任何文件**，但只能让车比规划速度更慢           |
| 方案 B      | 把 `vehicle_cmd_gate` 的输入换成节点输出，只改纵向速度、横向原样透传。**可超过规划速度**，代价是改容器内 1 个 launch（容器重建即复原）      |
| 实测        | A：限速 1.0 → 实际 0.9998 m/s；切自动 → 限速 20.0、车速回升<br>B：指令 6.0 → 实际 5.99 m/s（规划上限 4.17，**成功超速**） |
| 是否需要 RViz | 不需要。本文用命令行设起点/终点，`rviz:=false` 跑仿真                                                        |
| 代码位置      | `/home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_control`                  |

***

## 1. 控制链

Autoware 的驾驶指令是一条单行道，从规划一路流到车辆接口：

```
/planning/trajectory                       (10 Hz, autoware_planning_msgs/Trajectory)
        │
        ▼
[ trajectory_follower ]  pure pursuit / MPC 算出「横向转角 + 纵向速度」
        │  /control/trajectory_follower/control_cmd   (33 Hz, autoware_control_msgs/Control)
        ▼
[ vehicle_cmd_gate ]  ← 也接收外部指令、限速、MRM 紧急停车
        │  /control/command/control_cmd               (33 Hz)
        ▼
[ simple_planning_simulator ] → /vehicle/status/*  （实车时是车辆接口）
```

`Control` 消息的关键字段：

```
longitudinal:
  velocity, acceleration, jerk
  is_defined_acceleration, is_defined_jerk
lateral:
  steering_tire_angle, steering_tire_rotation_rate
```

由此得到两个可以「插一脚」的位置：

1. **限速旁路**：`/planning/scenario_planning/max_velocity`，由 `velocity_smoother` 消费，不需要动控制链拓扑；
2. **门控入口**：`vehicle_cmd_gate` 的 `input/control_cmd`，把这一步的输入换成自己的话题，就能完整接管纵向速度。

***

## 2. 两个方案

|         | 方案 A：外部限速       | 方案 B：改写纵向指令                            |
| ------- | --------------- | -------------------------------------- |
| 改容器文件   | 不需要             | 改 1 行：`command_gate.launch.xml` 的输入默认值 |
| 能超过规划速度 | 不能              | 能（实测规划 4.17 → 键盘 6.0）                  |
| 横向转向    | 完全由 Autoware 控制 | 节点原样透传，仍由 Autoware 控制                  |
| 安全边界    | 官方接口，最稳         | 绕过门控的指令来源检查，需要自己保证合理                   |
| 容器重建后   | 无影响             | 补丁丢失，恢复原状（等于自动回滚）                      |
| 建议      | **主推，日常调速够用**   | 需要「超规划速度」时再用                           |

***

## 3. 准备工作

### 3.1 确认容器和源码

```bash
docker ps --format '{{.Names}}\t{{.Status}}'
# aw_dev  Up ...    （编译容器，常驻）
```

源码工作区（宿主机）：`/home/wayne/.cache/awtest/ws/autoware`，自研包统一放 `src/local/`，这样 `vcs import` 不会覆盖。

```bash
ls /home/wayne/.cache/awtest/ws/autoware/src
# core  launcher  local  sensor_component  universe
```

### 3.2 建包（也可以直接用本文附录里的完整文件）

```bash
docker exec -it aw_dev bash
source /opt/ros/jazzy/setup.bash
cd /home/aw/ws/autoware/src/local
ros2 pkg create --build-type ament_python keyboard_speed_control \
  --dependencies rclpy std_msgs nav_msgs autoware_control_msgs autoware_internal_planning_msgs
exit
```

> 注意：`ros2 pkg create` 生成的模板会带 `test/`，本文不需要测试，直接删掉即可。`package.xml` 里的 `tier4_planning_msgs` 不是本文用的，限速消息在 `autoware_internal_planning_msgs`（见第 9 节踩坑 1）。

***

## 4. 代码：三段核心逻辑

完整代码在附录 A，这里只讲「为什么这么写」。

### 4.1 参数与两种模式的接线

```python
self.mode = self.declare_parameter("mode", "limit").value   # limit / override

if self.mode == "limit":
    self.pub_limit = self.create_publisher(
        VelocityLimit, "/planning/scenario_planning/max_velocity", 1)
    self.create_timer(0.1, self._publish_limit)              # 10 Hz 持续发
else:
    self.create_subscription(Odometry, "/localization/kinematic_state", self._on_odometry, 10)
    self.create_subscription(Control, "/control/trajectory_follower/control_cmd",
                             self._on_control, 10)
    self.pub_control = self.create_publisher(Control, "/keyboard/merged_control_cmd", 1)
```

要点：

- 限速必须**持续发布**，`velocity_smoother` 的超时机制会让限速自动失效；
- 车速从 `/localization/kinematic_state`（`nav_msgs/Odometry`）取，用来算一个简单的比例加速度。

### 4.2 方案 A 的核心：只发限速

```python
def _publish_limit(self):
    with self._lock:
        target = self._target
        keyboard_mode = self.keyboard_mode

    msg = VelocityLimit()
    msg.stamp = self.get_clock().now().to_msg()
    # 自动模式给一个大值，等于取消外部限速，回到规划自己的速度
    msg.max_velocity = float(target if keyboard_mode else self.auto_speed_limit)
    msg.use_constraints = False
    msg.sender = "keyboard_demo"
    self.pub_limit.publish(msg)
```

### 4.3 方案 B 的核心：只改纵向，横向透传

```python
def _on_control(self, msg: Control):
    with self._lock:
        target = self._target
        keyboard_mode = self.keyboard_mode

    if keyboard_mode:
        # 只改纵向速度；lateral（转角、角速率）和时间戳保持原样
        msg.longitudinal.velocity = float(target)
        msg.longitudinal.acceleration = max(
            -1.0, min(1.0, 2.0 * (target - self._current_speed)))
        msg.longitudinal.is_defined_acceleration = True
        msg.longitudinal.is_defined_jerk = False
    self.pub_control.publish(msg)
```

这里没有 `if not keyboard_mode: return`——自动模式时消息**原封不动**转发，这样切换是「无感」的，不需要重启节点。

### 4.4 键盘输入

终端默认是行缓冲，必须切成字符模式（`tty.setcbreak`），否则按 `w` 要回车才生效：

```python
fd = sys.stdin.fileno()
old_settings = termios.tcgetattr(fd)
try:
    tty.setcbreak(fd)
    while rclpy.ok() and not self._quit:
        readable, _, _ = select.select([sys.stdin], [], [], 0.2)
        ...
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)   # 退出时必须还原
```

同时保留**话题控速**：

```bash
ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 6.0}"
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"
```

这样无 TTY（launch 后台、ssh 非交互）也能测，本文的实测就是走话题。

***

## 5. 编译

```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
cd /home/aw/ws/autoware
source install/setup.bash
colcon build --symlink-install --packages-select keyboard_speed_control'
# Summary: 1 package finished [5.2s]
```

编译后把属主交回宿主机用户（容器里是 root）：

```bash
docker exec -u 0 aw_dev chown -R 1000:1000 \
  /home/aw/ws/autoware/src/local /home/aw/ws/autoware/build /home/aw/ws/autoware/install
```

检查：

```bash
docker exec aw_dev bash -lc '
source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 pkg prefix keyboard_speed_control'
# /home/aw/ws/autoware/install/keyboard_speed_control
```

***

## 6. 跑起来（方案 A，实测通过）

### 6.1 启动无界面仿真

```bash
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy \
  -lc 'source /opt/autoware/setup.bash; exec ros2 launch autoware_launch planning_simulator.launch.xml \
       map_path:=/home/aw/autoware_data/maps/sample-map-planning \
       vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit rviz:=false'
```

等待约 50 秒：

```bash
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash; ros2 node list | wc -l'
# 108
```

### 6.2 用命令行设起点和终点

示例地图是 MGRS 54SVE，下面坐标是「最长车道的起点/60 m 处」，已实测可用：

```bash
docker exec autoware_sim bash -lc '
source /opt/autoware/setup.bash
# 初始位姿：x=3875.445 y=73844.168 yaw=-1.0895
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0.0}, \
   orientation: {x: 0.0, y: 0.0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"

sleep 4
# 目标点：60 m 前方
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0.0}, \
   orientation: {x: 0.0, y: 0.0, z: -0.5177, w: 0.8555}}}"'
```

验证：

```bash
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash
ros2 topic echo --once /localization/kinematic_state --field pose.pose.position
ros2 topic echo --once /planning/mission_planning/route --field segments | head -3
timeout 5 ros2 topic hz /planning/trajectory'
# 10 Hz 左右说明规划在出轨迹（本版本话题是 /planning/trajectory，不是 .../scenario_planning/trajectory）
```

### 6.3 切自动驾驶

```bash
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode'
# success=True
```

此时车会按规划速度（本图 4.17 m/s）起步。

### 6.4 启动键盘节点

**有图形终端时**（能看到按键反馈）：

```bash
docker exec -it autoware_sim bash
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 run keyboard_speed_control keyboard_speed_node --ros-args -p mode:=limit -p initial_speed:=3.0
```

**没有 TTY 时**（本文实测用的方式）：

```bash
docker exec -d autoware_sim bash -lc '
source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
exec ros2 run keyboard_speed_control keyboard_speed_node \
  --ros-args -p mode:=limit -p initial_speed:=1.0 \
             -p start_in_keyboard_mode:=true -p enable_keyboard_stdin:=false'
```

按键：

| 键         | 作用         |
| --------- | ---------- |
| `w` / `↑` | 加速 0.5 m/s |
| `s` / `↓` | 减速 0.5 m/s |
| 空格        | 键盘控速 ↔ 自动  |
| `0`       | 目标 0，停车    |
| `r`       | 复位         |
| `q`       | 退出         |

#### 6.4.1 速度相关参数（实测后建议）

| 参数 | 默认 | 说明 |
|---|---|---|
| `initial_speed` | 3.0 | 启动时的目标速度 |
| `max_speed` | 10.0 | 键盘能加到的上限 |
| `speed_step` | 0.5 | 每次按 `w`/`s` 的步长 |
| `min_speed` | 0.0 | 下限 |
| `start_in_keyboard_mode` | true | 启动即键盘模式 |
| `enable_keyboard_stdin` | true | 是否启用键盘线程；没有 TTY 时设 false 改用话题控制 |

**小地图 demo 建议降速**（默认 3 m/s 起步在小地图里偏快，冲出车道会触发 MRM 紧急停车，而该状态只能重启仿真栈恢复）：

```bash
ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args \
  -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2
```

### 6.5 验证（方案 A 实测）

```bash
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash
ros2 topic echo --once /planning/scenario_planning/current_max_velocity --field max_velocity
ros2 topic echo --once /vehicle/status/velocity_status --field longitudinal_velocity'
```

| 状态                   | `current_max_velocity` | 实际车速                  |
| -------------------- | ---------------------- | --------------------- |
| 键盘限速 1.0             | 1.0                    | **0.9998 m/s**        |
| 发 `enable=false` 切自动 | 20.0（等于取消限速）           | 回升（观察到 2.45 m/s 并在加速） |

结论：方案 A 生效，且横向始终由轨迹跟随控制（转向角由 `trajectory_follower` 输出）。

***

## 7. 附录 B：改写纵向控制指令（可超规划速度）

### 7.1 改哪里

`vehicle_cmd_gate` 的输入话题在 `command_gate.launch.xml` 里用参数给默认值：

```bash
docker exec autoware_sim bash -lc '
F=/opt/autoware/autoware_control_launch/share/autoware_control_launch/launch/command_gate/command_gate.launch.xml
grep -n "input/control_cmd" $F'
# <arg name="input/control_cmd" default="/control/trajectory_follower/control_cmd"/>
```

把它换成节点输出：

```bash
docker exec autoware_sim bash -lc '
F=/opt/autoware/autoware_control_launch/share/autoware_control_launch/launch/command_gate/command_gate.launch.xml
sed -i "s|<arg name=\"input/control_cmd\" default=\"/control/trajectory_follower/control_cmd\"/>|<arg name=\"input/control_cmd\" default=\"/keyboard/merged_control_cmd\"/>|" $F
grep -n "input/control_cmd" $F'
```

> 只改这一处。不要再去改 `trajectory_follower.launch.xml` 的输出重映射——那会让 `topic_state_monitor` 监控不到 `/control/trajectory_follower/control_cmd`，系统判定 `is_autonomous_mode_available: false`，无法进入自动驾驶（本文实测踩到，见第 9 节踩坑 2）。

### 7.2 必须在启动 launch 前改

launch 只在启动时读参数。容器 CMD 直接拉 launch 的话，进容器改已经晚了。正确顺序：

```bash
# 1) 用 sleep infinity 起容器，不让它直接 launch
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy -lc 'sleep infinity'

# 2) 打补丁（见 7.1）

# 3) 再手动 launch
docker exec -d autoware_sim bash -lc 'source /opt/autoware/setup.bash
exec ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit rviz:=false \
  > /tmp/sim.log 2>&1'
```

### 7.3 启动节点并验证

顺序很重要：**先起节点，再切自动驾驶**，否则门控没有输入，会触发超时保护。

```bash
docker exec -d autoware_sim bash -lc '
source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
exec ros2 run keyboard_speed_control keyboard_speed_node \
  --ros-args -p mode:=override -p initial_speed:=6.0 \
             -p start_in_keyboard_mode:=true -p enable_keyboard_stdin:=false'
```

实测数据（规划上限 4.17 m/s）：

| 观测项                                    | 数值                                            |
| -------------------------------------- | --------------------------------------------- |
| `/keyboard/merged_control_cmd` 频率      | 33.4 Hz                                       |
| `is_autonomous_mode_available`         | true，`change_to_autonomous` 返回 `success=True` |
| `/control/command/control_cmd` 纵向速度    | **6.0 m/s**                                   |
| `/vehicle/status/velocity_status` 实际车速 | **5.99 m/s**（超过规划上限）                          |
| 横向转角                                   | 由 follower 输出，节点未改写                           |

切回自动：

```bash
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: false}"'
```

此时节点把 follower 的原始消息原样转发，速度回到规划值。

### 7.4 恢复

容器是 `--rm`，`docker stop` 后重建即恢复原 launch，不需要手工还原。

***

## 8. 开发调试常用手法

```bash
# 1. 节点是否活着、订阅/发布对不对
ros2 node list | grep keyboard
ros2 node info /keyboard_speed_control

# 2. 话题的发布者/订阅者、QoS（QoS 不兼容时收不到数据）
ros2 topic info /keyboard/merged_control_cmd -v

# 3. 看频率（判断是否持续发布）
timeout 5 ros2 topic hz /planning/trajectory

# 4. 只看一个字段，避免刷屏
ros2 topic echo --once /control/command/control_cmd --field longitudinal.velocity

# 5. 手动触发一次
ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 2.0}"

# 6. 运行图，看自己的节点插在链路哪里
rqt_graph          # 需要 X11；没有图形时用 ros2 node info 代替

# 7. 节点日志（后台方式启动时）
docker exec autoware_sim tail -20 /tmp/kb.log

# 8. 编译只出错时看尾部，不要看全量
colcon build --packages-select keyboard_speed_control 2>&1 | tail -20
```

改代码后的最小循环：

```bash
docker exec aw_dev bash -lc 'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; \
  cd /home/aw/ws/autoware; source install/setup.bash; \
  colcon build --symlink-install --packages-select keyboard_speed_control'
# 然后重启节点即可（--symlink-install 下 Python 改动甚至不用重编）
```

***

## 9. 踩坑记录（本次真实遇到）

1. **限速消息类型不是 `tier4_planning_msgs`**
   ```bash
   ~~from tier4_planning_msgs.msg import VelocityLimit~~
   # 现象：节点能发，但 /planning/scenario_planning/max_velocity 上出现两种类型，
   #      current_max_velocity 一直是 4.17，限速不生效
   # 原因：本版本外部限速接口用 autoware_internal_planning_msgs/msg/VelocityLimit
   # 处理：换 import，并设置 msg.sender = "keyboard_demo"
   ```
2. **改了两处重映射导致无法进入自动驾驶**
   ```bash
   ~~同时改 trajectory_follower 输出 + gate 输入~~
   # 现象：is_autonomous_mode_available: false，change_to_autonomous 失败
   # 原因：topic_state_monitor 监控 /control/trajectory_follower/control_cmd，
   #      把 follower 输出改走后监控超时，系统禁止自动驾驶
   # 处理：只改 gate 输入，follower 仍发布原名话题，节点去订阅它
   ```
3. **节点订阅了不存在的话题**
   现象：`/keyboard/merged_control_cmd` 有发布者但 0 Hz。
   原因：代码还订阅着上一版方案的 `/keyboard/follower_control_cmd`。
   处理：`ros2 topic info -v` 对一下话题名，订阅端要和 follower 实际输出一致。
4. **先切自动驾驶再起节点**
   现象：门控无输入，`/control/command/control_cmd` 超时，模式管理器报 `Subscribed control_cmd is timed out`。
   处理：先起节点让它稳定出 33 Hz，再 `change_to_autonomous`。
5. **键盘按了没反应**
   原因：stdin 是行缓冲，或进程跑在 `docker exec -d` 里没有 TTY。
   处理：`docker exec -it`，代码里 `tty.setcbreak`；无 TTY 时用话题控速。
6. **规划轨迹话题名**
   `~~ros2 topic hz /planning/scenario_planning/trajectory~~` 在本版本没有数据，
   实际是 `/planning/trajectory`（10 Hz）。

***

## 10. 实测命令一键回放（最短路径）

```bash
# 0) 编译
docker exec aw_dev bash -lc 'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; cd /home/aw/ws/autoware; source install/setup.bash; colcon build --symlink-install --packages-select keyboard_speed_control'

# 1) 起仿真（无界面）
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy \
  -lc 'source /opt/autoware/setup.bash; exec ros2 launch autoware_launch planning_simulator.launch.xml map_path:=/home/aw/autoware_data/maps/sample-map-planning vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit rviz:=false'

# 2) 设起点 + 终点（等 50 秒后）
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"
sleep 4
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: -0.5177, w: 0.8555}}}"'

# 3) 起键盘节点（限速模式，1 m/s）
docker exec -d autoware_sim bash -lc 'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; source /home/aw/ws/autoware/install/setup.bash; exec ros2 run keyboard_speed_control keyboard_speed_node --ros-args -p mode:=limit -p initial_speed:=1.0 -p start_in_keyboard_mode:=true -p enable_keyboard_stdin:=false'

# 4) 切自动驾驶，观察限速与车速
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode'
sleep 8
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash
ros2 topic echo --once /planning/scenario_planning/current_max_velocity --field max_velocity
ros2 topic echo --once /vehicle/status/velocity_status --field longitudinal_velocity'
```

***

## 附录 A：完整代码

### A.1 目录结构

```
src/local/keyboard_speed_control/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/keyboard_speed_control
├── launch/keyboard_speed.launch.py
└── keyboard_speed_control/
    ├── __init__.py
    └── keyboard_speed_node.py
```

### A.2 `keyboard_speed_control/keyboard_speed_node.py`

```python
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""键盘控速演示节点（Autoware 2.0 / universe）。

两种工作模式（参数 mode）：

  limit    发布 /planning/scenario_planning/max_velocity（官方外部限速接口）。
           转向、纵向仍由 Autoware 的轨迹跟随完成，改的只是规划速度上限。
           限制：只能在规划速度以内降速或恢复，不能超过规划速度。

  override 订阅轨迹跟随节点输出的 /control/trajectory_follower/control_cmd，
           把纵向速度换成键盘目标值、转向角原样透传，再发布到
           /keyboard/merged_control_cmd，由 vehicle_cmd_gate 接收。
           需要按教程把容器内 command_gate.launch.xml 的 input/control_cmd
           默认值改成 /keyboard/merged_control_cmd 后才生效，
           可以超过规划速度（例如规划 4 m/s，键盘给 6 m/s）。

按键（stdin 需要 TTY，直接 ros2 run 出来的终端即可）：
  w / ↑   加速一个步长（默认 0.5 m/s）
  s / ↓   减速一个步长
  空格     切换「键盘控速 / 自动」
  0        目标速度置 0（立刻停车）
  r        复位到 initial_speed 并回到键盘模式
  q        退出节点

没有 TTY 时（例如写在 launch 里后台跑），键盘线程会自动禁用，
可以用话题代替按键：
  ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 6.0}"
  ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"
"""

import select
import sys
import threading

import rclpy
from rclpy.node import Node

from autoware_control_msgs.msg import Control
from autoware_internal_planning_msgs.msg import VelocityLimit
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32

try:  # termios/tty 只在 Linux 上存在
    import termios
    import tty
except ImportError:  # pragma: no cover
    termios = None
    tty = None


class KeyboardSpeedControl(Node):
    def __init__(self):
        super().__init__("keyboard_speed_control")

        self.mode = self.declare_parameter("mode", "limit").value
        self.speed_step = float(self.declare_parameter("speed_step", 0.5).value)
        self.min_speed = float(self.declare_parameter("min_speed", 0.0).value)
        self.max_speed = float(self.declare_parameter("max_speed", 10.0).value)
        self.auto_speed_limit = float(self.declare_parameter("auto_speed_limit", 20.0).value)
        self.initial_speed = float(self.declare_parameter("initial_speed", 3.0).value)
        self.keyboard_mode = bool(self.declare_parameter("start_in_keyboard_mode", True).value)
        self.enable_keyboard_stdin = bool(self.declare_parameter("enable_keyboard_stdin", True).value)

        if self.mode not in ("limit", "override"):
            raise ValueError("mode 只能是 limit 或 override，当前是: " + str(self.mode))

        self._lock = threading.Lock()
        self._target = self.initial_speed
        self._current_speed = 0.0
        self._quit = False

        # 除了键盘，也允许用话题控制，方便无界面测试和录制
        self.create_subscription(Float32, "/keyboard_speed/target_speed", self._on_target, 10)
        self.create_subscription(Bool, "/keyboard_speed/enable", self._on_enable, 10)

        if self.mode == "limit":
            self.pub_limit = self.create_publisher(
                VelocityLimit, "/planning/scenario_planning/max_velocity", 1
            )
            self.create_timer(0.1, self._publish_limit)  # 10 Hz 持续发布
        else:
            self.create_subscription(
                Odometry, "/localization/kinematic_state", self._on_odometry, 10
            )
            self.create_subscription(
                Control, "/control/trajectory_follower/control_cmd", self._on_control, 10
            )
            self.pub_control = self.create_publisher(
                Control, "/keyboard/merged_control_cmd", 1
            )

        self.create_timer(1.0, self._log_status)

        if self.enable_keyboard_stdin:
            threading.Thread(target=self._keyboard_loop, daemon=True).start()

        self.get_logger().info(
            "keyboard_speed_control 启动: mode=%s, 初始目标=%.1f m/s, 键盘模式=%s"
            % (self.mode, self._target, self.keyboard_mode)
        )

    # ---------- 话题回调 ----------
    def _on_target(self, msg: Float32):
        with self._lock:
            self._target = max(self.min_speed, min(self.max_speed, float(msg.data)))
            target = self._target
        self.get_logger().info("话题设置目标速度: %.1f m/s" % target)

    def _on_enable(self, msg: Bool):
        with self._lock:
            self.keyboard_mode = bool(msg.data)
            mode = self.keyboard_mode
        self.get_logger().info("话题切换键盘模式: %s" % mode)

    def _on_odometry(self, msg: Odometry):
        self._current_speed = float(msg.twist.twist.linear.x)

    # ---------- limit 模式 ----------
    def _publish_limit(self):
        with self._lock:
            target = self._target
            keyboard_mode = self.keyboard_mode

        msg = VelocityLimit()
        msg.stamp = self.get_clock().now().to_msg()
        # 自动模式下给一个大值，相当于取消外部限速，回到规划自己的速度
        msg.max_velocity = float(target if keyboard_mode else self.auto_speed_limit)
        msg.use_constraints = False
        msg.sender = "keyboard_demo"
        self.pub_limit.publish(msg)

    # ---------- override 模式 ----------
    def _on_control(self, msg: Control):
        with self._lock:
            target = self._target
            keyboard_mode = self.keyboard_mode

        if keyboard_mode:
            # 只改纵向速度，横向转向角、时间戳全部保留，所以轨迹跟随仍然是 Autoware 的
            msg.longitudinal.velocity = float(target)
            msg.longitudinal.acceleration = max(
                -1.0, min(1.0, 2.0 * (target - self._current_speed))
            )
            msg.longitudinal.is_defined_acceleration = True
            msg.longitudinal.is_defined_jerk = False
        self.pub_control.publish(msg)

    # ---------- 键盘 ----------
    def _keyboard_loop(self):
        if termios is None or not sys.stdin.isatty():
            self.get_logger().warning(
                "stdin 不是 TTY，键盘输入已禁用；请用 /keyboard_speed/target_speed 话题控速"
            )
            return

        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while rclpy.ok() and not self._quit:
                readable, _, _ = select.select([sys.stdin], [], [], 0.2)
                if not readable:
                    continue
                char = sys.stdin.read(1)
                if char == "\x1b":  # 方向键：ESC [ A/B
                    seq = sys.stdin.read(2)
                    char = "w" if seq == "[A" else ("s" if seq == "[B" else "")
                self._handle_key(char)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    def _handle_key(self, char):
        with self._lock:
            if char in ("w", "W"):
                self._target = min(self.max_speed, self._target + self.speed_step)
            elif char in ("s", "S"):
                self._target = max(self.min_speed, self._target - self.speed_step)
            elif char == " ":
                self.keyboard_mode = not self.keyboard_mode
            elif char == "0":
                self._target = 0.0
            elif char == "r":
                self._target = self.initial_speed
                self.keyboard_mode = True
            elif char == "q":
                self._quit = True
                return
            else:
                return
            target = self._target
            keyboard_mode = self.keyboard_mode
        self.get_logger().info(
            "目标=%.1f m/s, 键盘模式=%s" % (target, keyboard_mode)
        )

    # ---------- 状态 ----------
    def _log_status(self):
        with self._lock:
            target = self._target
            keyboard_mode = self.keyboard_mode
        self.get_logger().debug(
            "target=%.2f current=%.2f keyboard_mode=%s"
            % (target, self._current_speed, keyboard_mode)
        )
        if self._quit:
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardSpeedControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
```

### A.3 `package.xml`

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>keyboard_speed_control</name>
  <version>0.1.0</version>
  <description>键盘控速演示节点：limit 模式改外部限速，override 模式改写纵向控制指令</description>
  <maintainer email="wayne@example.com">wayne</maintainer>
  <license>Apache-2.0</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>nav_msgs</exec_depend>
  <exec_depend>autoware_control_msgs</exec_depend>
  <exec_depend>autoware_internal_planning_msgs</exec_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

### A.4 `setup.py`

```python
from setuptools import find_packages, setup

package_name = "keyboard_speed_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/keyboard_speed.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="wayne",
    maintainer_email="wayne@example.com",
    description="键盘控速演示节点：limit 模式改外部限速，override 模式改写纵向控制指令",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "keyboard_speed_node = keyboard_speed_control.keyboard_speed_node:main",
        ],
    },
)
```

### A.5 `setup.cfg`

```ini
[develop]
script_dir=$base/lib/keyboard_speed_control
[install]
install_scripts=$base/lib/keyboard_speed_control
```

### A.6 `launch/keyboard_speed.launch.py`

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="limit",
                                  description="limit: 外部限速接口；override: 改写纵向控制指令"),
            DeclareLaunchArgument("initial_speed", default_value="3.0"),
            DeclareLaunchArgument("auto_speed_limit", default_value="20.0"),
            DeclareLaunchArgument("start_in_keyboard_mode", default_value="true"),
            DeclareLaunchArgument("enable_keyboard_stdin", default_value="true"),
            Node(
                package="keyboard_speed_control",
                executable="keyboard_speed_node",
                name="keyboard_speed_control",
                output="screen",
                parameters=[
                    {
                        "mode": LaunchConfiguration("mode"),
                        "initial_speed": LaunchConfiguration("initial_speed"),
                        "auto_speed_limit": LaunchConfiguration("auto_speed_limit"),
                        "start_in_keyboard_mode": LaunchConfiguration("start_in_keyboard_mode"),
                        "enable_keyboard_stdin": LaunchConfiguration("enable_keyboard_stdin"),
                    }
                ],
            ),
        ]
    )
```

### A.7 扩展练习

1. 把 `mode` 做成运行时可切换：加一个服务，收到请求后重新建 publisher/subscriber；
2. 键盘控制转向：仿照 `_on_control`，把 `lateral.steering_tire_angle` 也换成键盘值（注意这会破坏轨迹跟随，只在封闭场地用）；
3. 限速做成「平滑曲线」：`max_velocity` 按 0.2 m/s² 的加速度逐步逼近目标，避免突变；
4. 用 `rqt_plot` 把 `target`、`current_speed`、`max_velocity` 画在同一张图里，观察响应。

***

# 第二部分：C++ 生产版与实车部署

> 第一部分的 Python 包是**原型验证版**：启动快、改得快，适合快速试错。
> 本部分是面向**集成与实车部署**的 C++ 版：与 Autoware 主体同语言、无 Python 运行时依赖、线程/锁/QoS 按生产规范写。
> 两个包**话题与参数接口完全一致**，验证方法通用，可无缝替换。

### 路径对照：宿主机 vs 容器（必读）

同一个工作区因为被挂载进容器，存在**两套路径**。混淆这两套是新手最常犯的错，先记住这张表：

| 视角 | 路径 | 用在哪 |
|---|---|---|
| **宿主机**（IDE、宿主 bash） | `/home/wayne/.cache/awtest/ws/autoware` | IDE 打开文件、宿主机 `ls`/`git` |
| **容器内**（`aw_dev`、仿真容器） | `/home/aw/ws/autoware` | `docker exec ... bash -lc '...'` 单引号里的命令 |

挂载关系：`/home/wayne/.cache/awtest/ws` → `/home/aw/ws`（bind mount，**同一份文件**，改哪边都即时生效）。

三条规则：

1. **IDE 用宿主机绝对路径**。IDE 跑在宿主机上，看不到容器内路径，所以打开 `/home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_controller` 即可。改完容器里立刻可见，反之亦然，不用复制。
2. **`docker exec` 的单引号里用容器内路径**。`docker exec aw_dev bash -lc 'cd /home/aw/ws/autoware && colcon build ...'` 这就是**常规 bash**，只是这个 bash 在容器里执行；把宿主机路径塞进去会报 `No such file or directory`。这不是"偏离常规用法"，而是"同一句 bash 换了执行位置"。
3. **别混用**。宿主机 bash 里 `cd /home/aw/ws` 不存在；容器里 `cd /home/wayne/...` 也不存在。看到 `No such file or directory`，先检查是不是路径拿错了视角。

> 一句话：**IDE 看宿主机路径，`docker exec` 里写容器内路径，两者是同一份文件。**

**同步是真的，但属主要注意**：容器里写文件，宿主机立刻能看到、能读到内容，这一点没问题。真正的坑是**属主**——`aw_dev` 的 entrypoint 被覆盖为 `sleep infinity`，所以 `docker exec -it aw_dev bash` 进来默认是 **root**，编译出的 `build/` `install/` 属主变成 `0:0`，宿主机（uid 1000）既改不动、IDE 也存不了。正确进入方式：

```bash
# 关键：-u 1000，让容器内 uid 与宿主机 wayne(1000) 对齐
docker exec -it -u 1000 aw_dev bash
# 进容器后 id 应显示 uid=1000(aw)，此时写出的 build/install 属主是 1000:1000
```

实测：`-u 1000` 下写出的文件，宿主机 `wayne` 可直接编辑，双向同步无缝。如果之前已经用 root 编译过，补一句修属主即可：

```bash
docker exec -u 0 aw_dev chown -R 1000:1000 /home/aw/ws/autoware/{build,install,log}
```

> IDE 提示：`build/` `install/` `log/` 有几十万文件（502 个包），建议在 IDE 里把这三个目录加入排除/索引忽略，只索引 `src/`，否则文件树和搜索会明显卡顿。

## 11. 节点开发：复用 / 修改 / 新增

这是整个自定义开发流程的核心——不要重写 Autoware，只在必要处开刀。

| 分类     | 内容                                                                                                             | 位置                                      | 是否要动            |
| ------ | -------------------------------------------------------------------------------------------------------------- | --------------------------------------- | --------------- |
| **复用** | `planning_simulator` / `vehicle_cmd_gate` / `trajectory_follower` / `velocity_smoother` / 官方 rviz 插件 / RViz 本身 | 镜像内 `/opt/autoware`                     | ❌ 不动            |
| **修改** | 仅 override 模式：把 `command_gate` 的 `input/control_cmd` 指到 `/keyboard/merged_control_cmd`                         | `autoware_control_launch` 的 launch（1 处） | ✅ 仅 override 需要 |
| **新增** | C++ 包 `keyboard_speed_controller`、组合 launch、自定义 rviz                                                           | 工作区 `src/local/`                        | ✅ 本次新增          |

`limit` 模式**完全零修改**，是实车首次上车的首推。

## 12. C++ 包结构与接口

包路径（放在 `src/local/` 下，`vcs import` 不会覆盖）：

```
src/local/keyboard_speed_controller/
├── package.xml
├── CMakeLists.txt
├── src/keyboard_speed_controller_node.cpp
├── launch/
│   ├── keyboard_speed_controller.launch.py   # 单独起节点
│   └── keyboard_demo.launch.py               # 仿真栈 + 节点 + 自定义 RViz 一键起
└── config/keyboard_demo.rviz                 # 最简自定义 RViz 配置
```

**话题接口**（仿真 / 实车完全一致，这是能直接部署的关键）：

| 方向 | 话题                                         | 类型                                              | QoS      | 说明                       |
| -- | ------------------------------------------ | ----------------------------------------------- | -------- | ------------------------ |
| 订阅 | `/keyboard_speed/target_speed`             | `std_msgs/Float32`                              | 默认       | 设置目标速度（无 TTY 时用它控速）      |
| 订阅 | `/keyboard_speed/enable`                   | `std_msgs/Bool`                                 | 默认       | true=键盘控速，false=回到自动     |
| 订阅 | `/localization/kinematic_state`            | `nav_msgs/Odometry`                             | 默认       | override 模式取实际车速算加速度     |
| 订阅 | `/control/trajectory_follower/control_cmd` | `autoware_control_msgs/Control`                 | Reliable | override 模式取跟随指令         |
| 发布 | `/planning/scenario_planning/max_velocity` | `autoware_internal_planning_msgs/VelocityLimit` | 默认       | limit 模式，10 Hz           |
| 发布 | `/keyboard/merged_control_cmd`             | `autoware_control_msgs/Control`                 | Reliable | override 模式，透传频率         |
| 发布 | `/keyboard_speed/status`                   | `std_msgs/String`                               | 默认       | 1 Hz JSON 状态遥测，实车可接录制/监控 |

**参数**：

| 参数                        | 默认             | 说明                               |
| ------------------------- | -------------- | -------------------------------- |
| `mode`                    | `limit`        | `limit`=外部限速；`override`=改写纵向控制指令 |
| `speed_step`              | `0.5`          | 每次按键的速度步长（m/s）                   |
| `min_speed` / `max_speed` | `0.0` / `10.0` | 目标速度上下限                          |
| `auto_speed_limit`        | `20.0`         | 自动模式下发布的限速值（等效取消外部限速）            |
| `initial_speed`           | `3.0`          | 启动初始目标速度                         |
| `start_in_keyboard_mode`  | `true`         | 启动即处于键盘控速                        |
| `enable_keyboard_stdin`   | `true`         | stdin 非 TTY 时自动禁用键盘              |

## 13. 构建

```bash
# 在编译容器（aw_dev）里
docker exec aw_dev bash -lc 'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; \
  cd /home/aw/ws/autoware; source install/setup.bash; \
  colcon build --symlink-install --packages-select keyboard_speed_controller'

# 修复属主（容器内是 aw，宿主机是 1000）
docker exec -u 0 aw_dev chown -R 1000:1000 /home/aw/ws/autoware/src/local \
  /home/aw/ws/autoware/build /home/aw/ws/autoware/install
```

## 14. 一键组合 demo（仿真）

`keyboard_demo.launch.py` 同时拉起：Autoware 仿真栈（`rviz:=false`，规避官方 `rviz_respawn`）+ 键盘控速节点 + 自定义 RViz。

```bash
# 1) 起仿真容器（一次性）
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy \
  -lc 'sleep infinity'

# 2) 一条命令起整条 demo（仿真栈约 40-60s 就绪，RViz 会先弹出来）
docker exec -it autoware_sim bash -lc 'source /opt/autoware/setup.bash; source /home/aw/ws/autoware/install/setup.bash; \
  ros2 launch keyboard_speed_controller keyboard_demo.launch.py \
    map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit'

# 3) 另开终端：设起点 + 终点（sample-map-planning 实测坐标）
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"
sleep 4
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}}"'

# 4) 起节点之后再切自动驾驶（override 模式尤其要先让节点 33Hz 稳定输出）
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash; \
  ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode'

# 5) 在起 demo 的那个终端按键（因为 emulate_tty，stdin 是 TTY）：
#    w/s 加减 0.5 m/s，空格 切换键盘/自动，0 停车，r 复位，q 退出节点
```

**自定义 RViz 说明**：`config/keyboard_demo.rviz` 保留 `Grid` / `TF` / `PointCloud2（/map/pointcloud_map）` / `Lanelet2VectorMap（/map/vector_map_marker）` 四个 Display，Fixed Frame 固定为 `map`。

- **矢量地图必开**：`Lanelet2VectorMap` 是 `rviz_default_plugins/MarkerArray`，订阅 `/map/vector_map_marker`（QoS `Transient Local` + `Reliable`）。它提供车道线、车道方向箭头、停止线、人行横道、红绿灯等参考，**没有它就没法判断车该朝哪、路在哪**。sample-map-planning 实测单条消息含 4363 个 marker。
- **视图用俯视图**：`TopDownOrtho`（不是 `Orbit`）。俯视无透视变形，`2D Pose Estimate` 点下去的方向就是车头朝向，放点才准。初始视野已对准 sample-map 中心（X=3880, Y=73815，Scale=10）。
- **放点工具 QoS 要写全**：`2D Pose Estimate` / `2D Goal Pose` 的 `Topic` 必须是完整结构（`Reliability Policy: Reliable` + `Durability Policy: Volatile`），只写 `Topic: /initialpose` 这种简写会导致工具发不出消息。
- **点云透明度调低到 0.25**：否则点云地图会盖住车道线。

已实测：RViz 加载无插件报错，并成功订阅 `/map/vector_map_marker` 与 `/initialpose`。需要更多 Display（轨迹、车模等）时，在 RViz 里加好后 `File → Save Config` 覆盖即可。

**实测结果（C++ 节点，limit 模式，sample-map-planning）**：设位姿/目标 → 切自动驾驶（`success=True`）→ 用 `/keyboard_speed/target_speed` 改目标速度，实际车速闭环跟随：

| 目标速度 (m/s) | 实际车速 (m/s) | `current_max_velocity` |
| ---------- | ---------- | ---------------------- |
| 1.0        | **1.0012** | 1.0                    |
| 2.5        | **2.5021** | 2.5                    |

`current_max_velocity` 精确等于键盘目标，证明 C++ 节点发布的 `/planning/scenario_planning/max_velocity` 被规划正常采纳并限制了车速。

> **组合 launch 的两个踩坑（已修）**：
>
> 1. 用 `IncludeLaunchDescription` 包含 `.xml` 启动文件时，必须用 `FrontendLaunchDescriptionSource`，**不能**用 `PythonLaunchDescriptionSource`（否则报 `invalid syntax (planning_simulator.launch.xml, line 1)`）；
> 2. **不要**给 `planning_simulator.launch.xml` 传 `use_sim_time:=true`。它默认走墙上时钟；强制 sim\_time 会让 100+ 节点等一个无人发布的 `/clock` 而全部冻结（表现：所有话题有发布者但无数据、`/clock` Publisher count 为 0）。

## 15. 键盘控制与自动驾驶切换操作

跑 demo 时**最容易卡住的就在这里**。先讲清一个关键概念：这里有**两个互相独立**的开关，很多人把它们混成一个，结果按键盘没反应、或者车根本不动。

### 15.1 先分清两个开关

| 开关                | 谁控制            | 作用                  | 命令                                          |
| ----------------- | -------------- | ------------------- | ------------------------------------------- |
| **Autoware 运行模式** | Autoware 模式管理器 | 车是「按规划轨迹跑」还是「手动/待机」 | `change_to_autonomous` / `change_to_manual` |
| **键盘控速使能**        | 我们的节点          | 纵向速度用「键盘目标」还是「规划速度」 | `/keyboard_speed/enable`（true/false）        |

两者关系：

- **运行模式 = 自动驾驶是前提**。只有这个模式下，控制指令才会沿「轨迹跟随 → 门控 → 车」流动，键盘节点限制/改写速度才有意义。
- **键盘使能 = true**：纵向速度听键盘的；**= false**：纵向速度回到规划自己的决定（limit 模式改发 20.0 解除外部限速，override 模式原样透传）。
- 运行模式切回手动后，键盘节点再怎么发速度也不会让车动，因为控制链已不在自动驾驶上。

一句话：**先切自动驾驶让车跑起来，再打开键盘使能接管速度。**

### 15.2 完整操作时序（limit 模式，一步一步）

> 下面都是纯 `ros2` 命令。仿真里在命令外包一层 `docker exec autoware_sim bash -lc '...'`；实车终端直接执行。前提：`keyboard_demo.launch.py` 已起来（仿真栈 + 键盘节点 + RViz）。

**第 1 步：确认键盘节点已在线**

```bash
ros2 node list | grep keyboard
# 期望：/keyboard_speed_controller
```

节点必须在切自动驾驶**之前**就在线，否则切过去后控制指令没人接，模式管理器会报超时。

**第 2 步：在 RViz 里设起始位姿**

工具栏点 **2D Pose Estimate** → 在车道中心**单击并拖出车头方向**。俯视图下拖拽的方向就是航向，配合矢量地图能对准车道。

**第 3 步：等定位收敛**

```bash
ros2 topic hz /localization/kinematic_state     # 期望约 40 Hz
ros2 run tf2_ros tf2_echo map base_link         # 能看到变换输出
```

RViz 里点云、车道线与车的位置应当重合，不再漂移，再往下走。

**第 4 步：设目标点**

工具栏点 **2D Goal Pose** → 点目标位置并拖出到达朝向。

```bash
ros2 topic hz /planning/trajectory              # 期望有数据（约 10 Hz）
```

**第 5 步：切自动驾驶**

```bash
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
# 期望：status=...success=True
```

返回 `success=False` 时看 message。常见 `The target mode is not available` 表示位姿/目标/定位还没就绪，回第 2–4 步。确认当前模式：

```bash
ros2 topic echo /api/operation_mode/state --once
# 期望 is_autonomous_mode_available: true
```

**第 6 步：打开键盘控速**

节点参数 `start_in_keyboard_mode=true`，启动即处于键盘模式，这一步通常不用做。若之前手动关过，重新打开：

```bash
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"
```

**第 7 步：按键调速**

在起 demo 的那个终端（有 TTY）直接按键：

| 按键        | 作用                          |
| --------- | --------------------------- |
| `w` / `↑` | 目标速度 +0.5 m/s               |
| `s` / `↓` | 目标速度 -0.5 m/s               |
| `0`       | 目标速度置 0（立即减速停车）             |
| `空格`      | 切换「键盘控速 / 自动」               |
| `r`       | 复位到 `initial_speed` 并回到键盘模式 |
| `q`       | 退出节点                        |

没有 TTY（实车 SSH、后台跑）时改用话题：

```bash
ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 2.0}"
```

确认生效：

```bash
ros2 topic echo /planning/scenario_planning/current_max_velocity --once --field max_velocity
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity
```

期望 `current_max_velocity` ≈ 键盘目标，车速逐步跟上（实测 1.0→1.0012、2.5→2.5021 m/s）。

**第 8 步：把速度交回规划**

```bash
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: false}"
```

limit 模式下节点改发 20.0 解除外部限速，`current_max_velocity` 回到规划自己算的值（**不是 20**，20 只是"不额外限制"）。也可以直接按 `空格`。

**第 9 步：退出自动驾驶**

```bash
ros2 service call /api/operation_mode/change_to_manual \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
```

### 15.3 三种典型场景速查

| 想做的事     | 操作                                                | 观察指标                               |
| -------- | ------------------------------------------------- | ---------------------------------- |
| 让车按规划自动跑 | 位姿 + 目标 + `change_to_autonomous` + `enable=false` | 车速跟随规划，`current_max_velocity` 为规划值 |
| 键盘接管纵向速度 | `enable=true`，按 `w`/`s` 或发 `target_speed`         | `current_max_velocity` = 键盘目标，车速跟上 |
| 紧急停车     | 按 `0`（目标 0），或 `change_to_manual`                  | 车速降到 0；手动模式下控制链断开                  |

### 15.4 override 模式的切换差异

override 模式多一条硬性要求：**节点必须先起并稳定输出，再切自动驾驶**。

```bash
# 顺序不能反
ros2 topic hz /keyboard/merged_control_cmd   # 1) 节点已起，确认约 33 Hz
# 2) 设位姿、目标
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode   # 3) 最后才切
```

原因：override 下 `vehicle_cmd_gate` 的输入已改成 `/keyboard/merged_control_cmd`；节点没起就没有输入，`topic_state_monitor` 报 `control_cmd` 超时，模式管理器拒绝进入自动驾驶。

`enable` 的语义也不同：`enable=false` 时节点原样透传轨迹跟随的原始指令（等价纯自动驾驶），而不是发 20.0。

### 15.5 切换失败怎么排查

| 现象                                                        | 原因                                   | 处理                                                      |
| --------------------------------------------------------- | ------------------------------------ | ------------------------------------------------------- |
| `change_to_autonomous` 返回 `success=False` / not available | 位姿没设、定位没收敛、没发目标                      | 回第 2–4 步，先确认 `kinematic_state` 有数据                      |
| 切了自动驾驶车不动                                                 | 没发目标点，或规划无轨迹                         | `ros2 topic hz /planning/trajectory` 确认有轨迹              |
| 按键盘没反应                                                    | 节点不在线 / 无 TTY / `enable=false`       | `ros2 node list \| grep keyboard`；检查 `enable`；无 TTY 用话题 |
| 切自动驾驶后报 `control_cmd is timed out`                        | override 模式下节点没起或没输出                 | 先起节点，确认 `merged_control_cmd` 有频率再切                      |
| `ros2 service call` 报 `rcl node's context is invalid`     | CLI 守护进程上下文失效（反复超时后常见）               | `ros2 daemon stop` 后重试，或改用 rclpy 小脚本调服务                 |
| 话题都有发布者但都没数据                                              | 误传 `use_sim_time:=true` 且没有 `/clock` | 去掉该参数（见第 14 节踩坑）                                        |

### 15.6 一句话记住顺序

```
起栈 → 起节点 → 2D Pose Estimate → 等定位收敛 → 2D Goal Pose
     → 等轨迹 → change_to_autonomous → enable=true → w/s 调速
     → enable=false → change_to_manual
```

## 16. 实车集成与部署

### 16.1 部署形态

把 `src/local/keyboard_speed_controller/` 整个目录拷进**实车的 Autoware 工作区** `src/local/` 下，然后：

```bash
cd ~/autoware      # 实车工作区根
colcon build --symlink-install --packages-select keyboard_speed_controller
source install/setup.bash
```

节点的话题/参数与仿真完全一致，**代码零改动**即可上车。

### 16.2 limit 模式（首推，零侵入）

`limit` 模式只发布 `/planning/scenario_planning/max_velocity`，Autoware 原生就监听这个外部限速话题，**不需要改任何 Autoware 文件**。在实车的顶层 launch 里加一个 Node 即可：

```python
# your_vehicle.launch.py 片段
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    return LaunchDescription([
        # 你自己车的 Autoware 启动（参数按实车填）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                FindPackageShare("autoware_launch"), "/launch/autoware.launch.xml"
            ]),
            launch_arguments={
                "map_path": "/path/to/your/map",
                "vehicle_model": "your_vehicle",
                "sensor_model": "your_sensor_kit",
            }.items(),
        ),
        # 键盘控速节点（limit，零侵入）
        Node(
            package="keyboard_speed_controller",
            executable="keyboard_speed_controller_node",
            name="keyboard_speed_controller",
            parameters=[{"mode": "limit", "max_speed": 5.0}],  # 实车把上限设保守些
            output="screen",
            emulate_tty=True,
        ),
    ])
```

实车通常没有本地键盘 TTY（远程 SSH / 手柄），用话题控速更稳：

```bash
ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 3.0}"
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"
```

### 16.3 override 模式（需改一处 launch）

`override` 要让 `vehicle_cmd_gate`（command\_gate）改读 `/keyboard/merged_control_cmd`。现状是 `control.launch.xml` → `command_gate.launch.xml` 这条链**没有把 `input/control_cmd` 参数往上转发**，所以有两种接法：

**接法 A（推荐，可复现）：在源码里转发参数，随工作区编译**

1. `autoware_control_launch/launch/control.launch.xml` 顶部声明参数：
   ```xml
   <arg name="input/control_cmd" default="/control/trajectory_follower/control_cmd"/>
   ```
2. 同文件里 command\_gate 的 include 块加一行转发：
   ```xml
   <include file="$(find-pkg-share autoware_control_launch)/launch/command_gate/command_gate.launch.xml">
     ...
     <arg name="input/control_cmd" value="$(var input/control_cmd)"/>   <!-- 新增 -->
   </include>
   ```
3. `autoware_launch/launch/components/component_control.launch.xml` 同样声明并转发 `input/control_cmd`；
4. 你的顶层 launch 传参：`input/control_cmd:=/keyboard/merged_control_cmd`。
5. `colcon build --packages-select autoware_control_launch autoware_launch` 重新编译部署。

**接法 B（最快，改安装文件，不重建）**：

```bash
# 实车工作区 install 下（或 /opt/autoware 下，取决于你的部署方式）
F=$(ros2 pkg prefix autoware_control_launch)/share/autoware_control_launch/launch/command_gate/command_gate.launch.xml
sed -i 's|<arg name="input/control_cmd" default="/control/trajectory_follower/control_cmd"/>|<arg name="input/control_cmd" default="/keyboard/merged_control_cmd"/>|' $F
```

> ⚠️ 接法 B 是改安装产物，**重新 `colcon build` 会被覆盖**，仅适合快速验证；长期部署用接法 A。

### 16.4 启动顺序（override 必守）

必须**先起键盘节点**（让 `/keyboard/merged_control_cmd` 有 33 Hz 稳定输出），**再** `change_to_autonomous`。顺序反了门控输入会超时，模式管理器报 `Subscribed control_cmd is timed out`，无法切自动驾驶。

## 17. 实车安全注意事项

1. **首次上车只用 `limit` 模式**：它只能在规划速度以内降速，不会超规划上限，风险最低。
2. **`override` 会绕过规划速度上限**（规划 4 m/s 时键盘可给 6 m/s），仅限封闭场地、有人值守、随时能 `enable=false` 或踩急停。
3. **节点崩溃有保护**：`override` 时若节点挂了，`/keyboard/merged_control_cmd` 停止，`topic_state_monitor` 会报 `control_cmd` 超时，触发安全停车——这是 Autoware 的原生保护，利用好它。
4. **把 `max_speed` 设保守**：实车 launch 里把 `max_speed` 压到场地允许值以内。
5. **状态遥测接监控**：`/keyboard_speed/status` 是 1 Hz JSON，可直接接 rosbag 录制或上位机显示，留证。

## 18. 仿真 → 实车迁移验证清单

- [ ] C++ 包在实车工作区 `colcon build` 通过，`ros2 pkg prefix keyboard_speed_controller` 能找到；
- [ ] limit 模式：`ros2 topic echo /planning/scenario_planning/max_velocity` 随 `/keyboard_speed/target_speed` 变化；
- [ ] override 模式：`ros2 topic hz /keyboard/merged_control_cmd` ≈ 输入频率，且纵向速度=目标、横向转角透传；
- [ ] 自定义 rviz：`rviz2 -d keyboard_demo.rviz` 能加载并订阅 `/map/pointcloud_map`（无 "Failed to load" 报错）；
- [ ] 实车空载：先 `limit` 低速，确认车速被限制在目标值；
- [ ] 实车低速 `override`：确认横向仍沿轨迹、纵向按键盘目标走，随时能切回自动。
