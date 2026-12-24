# Autoware 键盘控速节点 · 调试手册 v2

> 配套包：`keyboard_speed_controller`（C++ / ament_cmake）
> 配套教程：`Autoware_节点开发教程_键盘控速.md`（怎么开发）
> 旧版（v1）：`Autoware_键盘控速_调试手册.md`（保留，含历史排查记录）
>
> **本版基于已验证的正确环境**：
> - 自定义镜像 `autoware-sim:custom` 预装 tmux / gdb / vim / net-tools
> - 话题发 `max_velocity_candidates`（TRANSIENT_LOCAL QoS），不直接碰 `max_velocity`
> - 键盘节点从 launch 里分离（TTY 在 tmux 另一个窗口）
> - gear 需手动切 DRIVE(2)
> - selector 仲裁逻辑：**所有候选中最小的胜出**

---

## 核心约束（必读，踩坑总结）

下面 5 条是实际调试中 100% 踩过的坑，**一次讲透，后面步骤默认你已知**：

### ① 话题架构：发 candidates，不碰 max_velocity

Autoware Universe 的外部限速接口是**多层仲裁**：

```
keyboard_speed_controller ──发──→ max_velocity_candidates ──┐
motion_velocity_planner   ──发──→ max_velocity_candidates ──┤
mrm_comfortable_stop      ──发──→ max_velocity_candidates ──┤
                                                            ↓
                                      external_velocity_limit_selector
                                      （选所有候选中最小的那个）
                                                            ↓
                                             max_velocity ──→ velocity_smoother
```

本节点发布 `max_velocity_candidates`，**绝不直接发 `max_velocity`**——那样会和 selector 抢发同一话题，selector 的消息把键盘的覆盖掉，按什么键都没反应。

### ② QoS：必须 TRANSIENT_LOCAL

selector 用 `QoS{10}.transient_local()` 订阅 candidates。如果 keyboard 节点用默认的 VOLATILE 发：

- 在 DDS 层 publisher/subscriber **根本不会配对**
- selector 的 subscription 永远看不到 keyboard 的任何消息
- 表现：按 w/s/0 全都没反应，`ros2 topic info -v /planning/scenario_planning/max_velocity_candidates` 的 Publishers 列表里能看到 keyboard，但 QoS Durability 栏 **不匹配**

**L1 测试里有硬性断言，必须过**。

### ③ TTY：键盘节点不能在 launch 里起

ROS 2 launch 的 `Node` action 会把子进程 stdin 做 **pipe 重定向**（即使 `emulate_tty=True` 也不会把子进程 stdin 接到父进程 PTY）。这导致 `isatty(STDIN_FILENO)` 返回 false，键盘线程直接 return——按任何键都没反应。

**验证**：
```bash
# launch 里起的节点：stdin 是 pipe
readlink /proc/<PID>/fd/0   # → pipe:[xxxxxxx]

# tmux 里 ros2 run 起的节点：stdin 是 PTY
readlink /proc/<PID>/fd/0   # → /dev/pts/1
```

所以 `keyboard_demo.launch.py` **不再包含 keyboard_node**。键盘节点用 `ros2 run` 在 tmux 另一个窗口起。

### ④ gear 默认 PARK：必须先切 DRIVE(2)

仿真启动后档位是 PARK(22)。Autoware 不允许在 PARK 档切 AUTONOMOUS——必须先手动切到 DRIVE(2)：

```bash
ros2 topic pub --once /control/command/gear_cmd autoware_vehicle_msgs/msg/GearCommand "{command: 2}"
# 确认：gear_status report 变成 2
ros2 topic echo /vehicle/status/gear_status --field report --once
```

这个是仿真的特性，实车上由 ECU 自动管理档位，不需要手动切。

### ⑤ selector 会选最小的候选值

| 时刻 | keyboard target | motion_planner | selector 输出 | 原因 |
|---|---|---|---|---|
| 起步 | 3.0 | 4.17 | **3.0** | 键盘更严格 |
| 速度调高 | 5.0 | 4.17 | **4.17** | 规划器更严格 |
| 停车键 `0` | 0.0 | 4.17 | **0.0** | 键盘强行限速 0 |
| 切自动模式 | 20.0（解除）| 4.17 | **4.17** | 键盘让权 |

`current_max_velocity` 有时跟键盘 target 对不上，**不是 bug**——是 selector 在仲裁。

---

## 0. 镜像与容器工作流（新环境）

### 0.1 我们有什么

```
物理镜像（3 个 tag 别名不算）
├── ghcr.io/...universe-jazzy        基础运行时（11.2GB，/opt/autoware + ROS 2）
├── ghcr.io/...universe-devel-jazzy  基础编译（11.6GB，同运行时 + ccache + gcc）
├── autoware-sim:custom              ✅ 自定义运行时（基础 + tmux/gdb/vim/net-tools）
└── autoware-dev:custom              （build 后可用）自定义编译
```

Dockerfile 在 [Dockerfile.autoware-sim](file:///home/wayne/文档/Trae-CN/temp_20261128_01/Dockerfile.autoware-sim) 和 [Dockerfile.autoware-dev](file:///home/wayne/文档/Trae-CN/temp_20261128_01/Dockerfile.autoware-dev)。

### 0.2 什么持久什么不持久

```
docker run --rm 容器重建时：
✅ 持久：bind mount 的 /home/aw/ws/（源码、build/、install/、colcon 产物）
✅ 持久：autoware-sim:custom 镜像（tmux/gdb 已固化，容器重建也在）
✅ 持久：RViz 面板布局（XDG_CONFIG_HOME → /home/aw/ws/.config，见 §4.7）
❌ 丢失：tmux session 状态（不是镜像的一部分，是容器进程状态）
❌ 丢失：容器内 apt-get install 的东西（如果没用 custom 镜像）
❌ 丢失：容器内手动改的文件（如果不在 bind mount 里）
```

### 0.3 起容器命令（用 custom 镜像）

```bash
# 🖥 宿主机：autoware_sim（带图形）
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  autoware-sim:custom \
  -lc 'sleep infinity'

# 🖥 宿主机：aw_dev（编译，不需要图形）
docker run -d --rm --name aw_dev --network host --entrypoint bash \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/ccache-backup/.ccache:/home/aw/.ccache \
  autoware-dev:custom \
  -lc 'sleep infinity'
```

### 0.4 自定义镜像维护

```bash
# 想装新工具 → Dockerfile 里加一行 → 重建
docker build -f Dockerfile.autoware-sim -t autoware-sim:custom .

# 基础镜像升级 → 改 Dockerfile 里的 ARG TAG → rebuild
# 基础镜像升级后，custom 镜像只多一层 RUN，tmux 等工具依然在

# 磁盘满了 → 清
docker system prune                 # 清停止的容器、悬空镜像
docker rmi ghcr.1ms.run/...universe-jazzy   # 删国内加速站别名（不占额外空间）

# 换机器 → 打包带走
docker save autoware-sim:custom | gzip > aw-custom.tar.gz
```

### 0.5 查活跃容器状态（6 条命令）

```bash
docker ps -a                           # 谁在跑、谁死了
docker inspect <name> --format '...'  # 详细：Image / AutoRemove / Binds
docker top <name>                     # 容器内进程
docker stats --no-stream              # 资源快照
docker logs -f <name>                 # 实时日志
docker exec -it -u 1000 <name> bash   # 交互式进去
```

---

## 1. 容器分工与命令位置

| 容器 | 用途 | 图形 |
|---|---|---|
| `aw_dev`（universe-devel-jazzy 或 custom） | colcon build、gdb 断点 | ❌ |
| `autoware_sim`（autoware-sim:custom） | 仿真栈、RViz、ros2 run 节点、plotjuggler | ✅ `DISPLAY=:0` |

**编译、gdb 在 aw_dev；跑节点、RViz 在 autoware_sim。**

| 标记 | 执行位置 |
|---|---|
| 🖥 宿主机 | Ubuntu 桌面终端直接敲 |
| 🐳 aw_dev | `docker exec -it -u 1000 aw_dev bash` |
| 🐳 autoware_sim | `docker exec -it -u 1000 autoware_sim bash` |

---

## 2. IDE 打开目录

IDE 跑在宿主机，路径是：
```
/home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_controller
```

映射：宿主机 `/home/wayne/.cache/awtest/ws` ↔ 容器 `/home/aw/ws`，同一份文件。

**必须**：把 `build/`、`install/`、`log/` 加入 IDE 排除索引（502 个包，几十万文件）。

---

## 3. 容器内编译

```bash
# 🖥 宿主机
docker exec -it -u 1000 aw_dev bash
# 🐳 aw_dev
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
cd /home/aw/ws/autoware
source install/setup.bash
colcon build --symlink-install --packages-select keyboard_speed_controller
# 成功：Summary: 1 package finished，退出码 0
```

一条命令版（免进容器）：
```bash
docker exec -u 1000 aw_dev bash -lc '
  source /opt/ros/jazzy/setup.bash && source /opt/autoware/setup.bash &&
  cd /home/aw/ws/autoware && source install/setup.bash &&
  colcon build --symlink-install --packages-select keyboard_speed_controller'
```

> 改 C++ 必须重编；改 Python / launch / rviz 配置文件不用重编（symlink-install）。

---

## 4. L1-L4 分级测试

刚编译完不必直接上仿真。逐级测，出问题好定位：

| 级别 | 测什么 | 要不要仿真栈 | 耗时 |
|---|---|---|---|
| L1 冒烟 | 节点能起、话题能发、**QoS 正确** | ❌ | 秒级 |
| L2 limit 语义 | 目标速度/使能逻辑 | ❌ | 秒级 |
| L3 override 语义 | 纵向改写、横向透传 | ❌ | 秒级 |
| L4 全链路 | 和 Autoware 一起跑 | ✅ | 60 秒起 |

### 4.1 L1 冒烟：节点能起、话题发得对、QoS 兼容

```bash
# 🖥 宿主机：确保容器存在
docker ps --filter name=autoware_sim --format '{{.Names}} {{.Status}}' || \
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

```bash
# 🖥 宿主机：进容器
docker exec -it -u 1000 autoware_sim bash
# 🐳 autoware_sim：起节点
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 run keyboard_speed_controller keyboard_speed_controller_node \
  --ros-args -p mode:=limit -p initial_speed:=3.0
```

**三个硬性断言（都要过）**：

```bash
# 🐳 autoware_sim（另开一个终端 exec 进去）

# 断言 1：节点在
ros2 node list | grep keyboard                            # /keyboard_speed_controller

# 断言 2：话题发的是 candidates（不是 max_velocity），值对
ros2 topic echo /planning/scenario_planning/max_velocity_candidates \
  --once --field max_velocity                            # 3.0

# 断言 3（最关键）：QoS 必须是 TRANSIENT_LOCAL
# selector 用 TRANSIENT_LOCAL 订阅 candidates，VOLATILE 会在 DDS 层配对失败
ros2 topic info /planning/scenario_planning/max_velocity_candidates -v \
  | awk '/Node name: keyboard_speed_controller/,/Liveliness/' | grep Durability
# 期望：Durability: TRANSIENT_LOCAL
```

> ⚠️ **不要用 `grep -A8`**。新版 ROS 2 的 `topic info -v` 在 `Topic type` 后多了一行
> `Topic type hash: ...`，把 `Durability` 挤到了匹配行之后的第 9 行，`-A8` 会把它截掉，
> 结果是**明明 QoS 正确却 grep 不到**。用上面的 `awk` 区间写法，或至少 `-A12`。
>
> 顺带：L1 阶段该话题 `Subscription count: 0` 是**正常**的（selector 在 L4 仿真栈里，L1 没起）。
> L4 起来后应 ≥ 1。

断言 3 不过 → L4 selector 完全收不到消息，按什么键都没反应。回改 `keyboard_speed_controller_node.cpp` 里的 QoS 设置：

```cpp
// ❌ 错：默认 QoS（VOLATILE）
pub_limit_ = nh_->create_publisher<Float32>("/planning/scenario_planning/max_velocity_candidates", 10);

// ✅ 对：TRANSIENT_LOCAL + 可靠传输
pub_limit_ = nh_->create_publisher<Float32>(
  "/planning/scenario_planning/max_velocity_candidates",
  rclcpp::QoS(10).reliable().transient_local());
```

### 4.2 L2 limit 语义：目标速度 + 使能

节点保持运行，另一个终端：

```bash
# 🐳 autoware_sim
ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 7.0}"
ros2 topic echo /planning/scenario_planning/max_velocity_candidates --once --field max_velocity
# 期望：7.0

ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: false}"
ros2 topic echo /planning/scenario_planning/max_velocity_candidates --once --field max_velocity
# 期望：20.0（解除外部限制）

ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"
# 期望：回到 7.0
```

> **别被 1 Hz 日志误导**：日志 `target=9.50 current=0.00 keyboard_mode=false` 里的 `target`
> 是**键盘目标速度**（按 w/s 调的那个值，关掉键盘模式后依然保留），**不是实际发布的限速**。
> 实际发布值是 `keyboard_mode ? target : auto_speed_limit(默认 20.0)`。
> 所以 `keyboard_mode=false` 时日志里 `target` 仍显示旧值，但 candidates 上发的是 20.0——**判断只看 echo**。

### 4.3 L3 override 语义：纵向改写 + 横向透传

```bash
# 🐳 autoware_sim：Ctrl+C 停掉 limit 节点，换成 override
ros2 run keyboard_speed_controller keyboard_speed_controller_node \
  --ros-args -p mode:=override -p initial_speed:=6.0

# 另一个终端：10Hz 模拟 trajectory_follower 输出
ros2 topic pub -r 10 --qos-reliability reliable /control/trajectory_follower/control_cmd \
  autoware_control_msgs/msg/Control \
  "{longitudinal: {velocity: 1.0, acceleration: 0.0, is_defined_acceleration: true, is_defined_jerk: false}, lateral: {steering_tire_angle: 0.2, steering_tire_rotation_rate: 0.0, is_defined_steering_tire_rotation_rate: false}}"

# 第三个终端：看 merged
ros2 topic echo /keyboard/merged_control_cmd --once
# 期望：longitudinal.velocity = 6.0（被改成键盘目标）
#       lateral.steering_tire_angle = 0.2（原样透传）
```

### 4.4 L4 全链路：和 Autoware 一起跑

**tmux 已预装**（custom 镜像），直接用。

**本节的两种操作方式**：每个操作都给「RViz 点哪里」和「命令行怎么敲」，二选一即可。先看总表：

| 操作 | RViz 方式（推荐，少敲命令） | 命令行方式 |
|---|---|---|
| 设起点 | 工具栏 **2D Pose Estimate**，在车道上点住拖出车头方向 | `ros2 topic pub --once /initialpose ...` |
| 设终点 | 工具栏 **2D Goal Pose**，在车道中心点点住拖出朝向 | `ros2 topic pub --once /planning/mission_planning/goal ...` |
| 画整条路线 | 工具栏 **RouteTool**（按 lanelet 走线更准） | `ros2 service call /api/routing/set_lanelet_route ...` |
| 清路线 | 左侧 **Route** 面板 → Clear | `ros2 service call /api/routing/clear_route ...` |
| 切自动驾驶 / 停车 | 左侧 **OperationMode** 面板 → 点 AUTONOMOUS / STOP | `ros2 service call /api/operation_mode/change_to_autonomous ...` |
| 切档位 | ❌ 没有面板（仿真里只需设一次） | `ros2 topic pub /control/command/gear_cmd ... {command: 2}` |
| 看模式/路线/状态 | 左侧 **AutowareState** 面板 | `ros2 topic echo /api/operation_mode/state` 等 |
| 看车速 | **VelocityHistory** / **ConsoleMeter** 显示 | `ros2 topic echo /vehicle/status/velocity_status ...` |
| 看方向盘转角 | **SteeringAngle** 显示 | `ros2 topic echo /vehicle/status/steering_status ...` |
| 看轨迹/路线/终点 | **Trajectory** / **RouteArea** / **GoalPose** 图层 | `ros2 topic echo /planning/trajectory ...` |
| 小地图降速 | ❌ 只能改启动参数 | `-p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2` |

> RViz 能做“操作”和“看”，**档位和降速参数只能命令行**（没有对应面板/服务）。剩下的都可以在 RViz 里点。

#### 步骤 1（🖥）授权图形

```bash
xhost +local:
```
宿主机**重启或重新登录桌面后必须重做**，否则 RViz 会静默退出（症状见本节末尾排查）。

#### 步骤 1.2（🖥 宿主机）准备带图形的容器

已有带 `DISPLAY` 的容器可跳过；没有就重建（L1 的无图形容器不能看 RViz，必须删掉重建）：

```bash
docker rm -f autoware_sim 2>/dev/null
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy \
  -lc 'sleep infinity'

docker ps --filter name=autoware_sim --format '{{.Names}} {{.Status}}'   # 期望 Up
```

> 若本步重建了容器，回到步骤 0 **重新安装 tmux**（`--rm` 容器重建后【旧安装丢失-已解决？】）。

#### 步骤 2（🐳）进 tmux，两窗口起服务

```bash
# 🖥 宿主机
docker exec -it -u 1000 autoware_sim bash
# 🐳 容器内
tmux new-session -d -s aw -n autoware    # window 0：Autoware + RViz
tmux new-window -t aw -n keyboard         # window 1：键盘节点

# —— window 0 ——
tmux send-keys -t aw:0 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:0 "source /home/aw/ws/autoware/install/setup.bash 2>/dev/null" Enter
tmux send-keys -t aw:0 "ros2 launch keyboard_speed_controller keyboard_demo.launch.py map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit" Enter

# —— window 1（等 60 秒仿真初始化完再起）——
tmux send-keys -t aw:1 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:1 "source /home/aw/ws/autoware/install/setup.bash 2>/dev/null" Enter
# 降速参数（重要）：默认 max_speed=10 太快，小地图里容易冲出车道触发 MRM 锁死
tmux send-keys -t aw:1 "ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2" Enter
```

> **只起一个键盘节点**。重复起会出现两个同名节点，日志报
> `duplicated_node_checker: /keyboard_speed_controller node is duplicated.`，
> 且 candidates 会有两个发布者。

| 参数 | 默认 | 建议（小地图 demo） | 作用 |
|---|---|---|---|
| `initial_speed` | 3.0 | 1.0 | 起步目标速度 |
| `max_speed` | 10.0 | 2.0 | 键盘能加到的上限，防冲出车道 |
| `speed_step` | 0.5 | 0.2 | 每次按 w/s 的步长 |

**tmux 常用操作**（tmux 会话活在容器里，必须在容器内操作）：

| 操作 | 命令/按键 |
|---|---|
| 从宿主机进容器 | `docker exec -it -u 1000 autoware_sim bash` |
| 恢复会话 | `tmux attach -t aw` |
| 列出会话 | `tmux ls`（应显示 `aw: 2 windows`） |
| 切窗口 | `Ctrl+B` 松开，再按 `0`（仿真）或 `1`（键盘） |
| 脱离（不中断） | `Ctrl+B` 松开，再按 `D` |
| 结束会话 | `tmux kill-session -t aw` |

> **必须 `-u 1000`**。用 root 进容器 `tmux ls` 会报
> `error connecting to /tmp/tmux-0/...`，看不到 aw 用户的会话。

#### 步骤 3（🖥 → 🐳）状态检查

```bash
docker exec -it -u 1000 autoware_sim bash
source /opt/autoware/setup.bash
```

| 检查 | 命令 | 期望 | RViz 对应 |
|---|---|---|---|
| launch 进程 | `pgrep -af "keyboard_demo.launch"` | 有输出 | 窗口还在即正常 |
| 节点数 | `ros2 node list \| wc -l` | ~110（200+=重复栈） | — |
| 定位 | `timeout 8 ros2 topic hz /localization/kinematic_state` | ~40 Hz | 能看到车模型/位姿箭头 |
| 地图 | `ros2 topic info /map/pointcloud_map \| grep Publisher count` | 1~2 | 左侧 Displays 里 `PointCloudMap` 绿点 |

> 图形化确认：左侧 **AutowareState** 面板会显示模式/路线/车辆状态，比逐条 echo 直观。

#### 步骤 4（RViz 或 🐳）设起点 + 终点

**方式 A（RViz，推荐）**

1. 工具栏点 **2D Pose Estimate** → 在车道上按住左键拖出车头方向 → 松开
2. 工具栏点 **2D Goal Pose** → 在车道**中心线**上按住拖出朝向（与 lanelet 箭头一致）→ 松开
3. 看左侧 **Route** 面板状态，或 **RouteArea** 图层出现着色路线、**GoalPose** 出现红色坐标轴

**方式 B（命令行兜底）**

起点：
```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"
```

终点：
```bash
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}}"

# 确认路线
ros2 topic echo /api/routing/state --once    # state: 2 = SET
```

RViz 里看：`keyboard_demo.rviz` 已包含 RouteArea / GoalPose / Trajectory 三层显示（详见 [Autoware_RViz配置与修复记录.md](file:///home/wayne/文档/Trae-CN/temp_20261128_01/Autoware_RViz配置与修复记录.md)）。

#### 步骤 5（RViz + 🐳）切档 → 切自动驾驶

**档位只能用命令行**（没有面板，仿真里设一次即可）：

```bash
ros2 topic pub --once /control/command/gear_cmd autoware_vehicle_msgs/msg/GearCommand "{command: 2}"
ros2 topic echo /vehicle/status/gear_status --field report --once   # 期望 2 = DRIVE
```

**切自动驾驶，两种方式二选一**：

| 方式 | 操作 |
|---|---|
| **RViz** | 左侧 **OperationMode** 面板 → 点 **AUTONOMOUS** 按钮 |
| **命令行** | `ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode` |

```bash
# 命令行方式的完整写法与确认
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
# 期望 success=True
# 若返回 code=60001 "mode is the same" → 你已经在 AUTONOMOUS 了，跳过

ros2 topic echo /api/operation_mode/state --once | grep mode    # 2 = AUTONOMOUS
```

> RViz 的 **OperationMode** 面板同时有 STOP（停车）按钮，比敲 `change_to_stop` 快。

#### 步骤 6（🐳）键盘调速

按键必须在 **tmux window 1**（或 `ros2 run` 的前台终端）里按。

**按键表**：

| 键 | 效果 |
|---|---|
| `w` / `↑` | target +0.5 m/s |
| `s` / `↓` | target -0.5 m/s |
| 空格 | 切 keyboard_mode（true/false） |
| `0` | target = 0.0（停车） |
| `q` | 退出节点 |

**观测方式 A（RViz，边开边看）**：

| 想看的 | RViz 位置 |
|---|---|
| 当前车速 | `VelocityHistory` 色带 / `ConsoleMeter` 仪表 |
| 方向盘转角 | `SteeringAngle` 显示（单位 deg） |
| 规划轨迹 / 限速 | `Trajectory` 图层（颜色代表速度） |
| 模式 / 路线 / 档位 | 左侧 `AutowareState` 面板 |

**观测方式 B（命令行 echo，任意终端）**：

```bash
# 1) 键盘发的候选值（直接反映 target_speed）
timeout 3 ros2 topic echo /planning/scenario_planning/max_velocity_candidates --once --field max_velocity

# 2) selector 聚合后的最终限速（Autoware 下游实际用的）
timeout 3 ros2 topic echo /planning/scenario_planning/max_velocity --once --field max_velocity

# 3) 下游看到的限速
timeout 3 ros2 topic echo /planning/scenario_planning/current_max_velocity --once --field max_velocity

# 4) 车速
timeout 3 ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity

# 5) 节点状态遥测（1Hz JSON）
ros2 topic echo /keyboard_speed/status
# {"mode":"limit","target":2.5,"current":2.49,"keyboard_mode":true}
```

**用话题验证（不需要 TTY）**：
```bash
ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 2.0}"
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: false}"
timeout 3 ros2 topic echo /planning/scenario_planning/max_velocity --once --field max_velocity
```

#### 步骤 7（RViz + 🐳）到达终点后重设 / 退出

**到达终点后想继续开**（`routing state` 变 `3 ARRIVED`、车自动停）：

| 方式 | 操作顺序 |
|---|---|
| **RViz** | 左侧 **Route** 面板点 **Clear** → 工具栏重新 **2D Goal Pose** → **OperationMode** 面板点 **AUTONOMOUS** |
| **命令行** | `clear_route` → 重发 goal → `change_to_autonomous` |

```bash
ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute
# 再设终点（步骤 4），再切模式（步骤 5）
```

**退出 / 重起节点**（这一步只能命令行）：

```bash
# 停整套栈
docker exec -u 0 autoware_sim pkill -INT -f "keyboard_demo.launch"

# 只重起键盘节点（Autoware 仿真栈保持运行）
# tmux attach -t aw → Ctrl+B 1 → Ctrl+C 停旧节点 → 重新 ros2 run
docker exec autoware_sim pkill -f keyboard_speed_controller_node
```

> 不要 `docker stop autoware_sim`——容器是 `--rm`，stop 会删容器。
>
> **一键替代**：容器内 `bash /home/aw/ws/demo_reset.sh` = 清路线 + 设起点终点 + 档位 + 切模式 + 自检，等于把步骤 4/5/7 串起来跑一遍。

### 4.5 RViz 面板/显示完整清单

> §4.4 已给出每个 L4 步骤对应的 RViz 操作；这里只列面板和显示的完整清单，方便查各自订阅的话题和用途。

`keyboard_demo.rviz` 已预置以下面板/显示，启动 RViz 就能看到，不用每次敲服务命令：

**左侧 Panels（可点击操作）**

| 面板 | 能做什么 | 对应命令 |
|---|---|---|
| **OperationMode** | 按钮切 AUTONOMOUS / STOP / LOCAL / REMOTE | `change_to_autonomous` / `change_to_stop` 等 |
| **Route** | 清路线 / 设路线 | `clear_route` / `set_lanelet_route` |
| **AutowareState** | 车辆/路线/模式状态总览 | — |

**Displays（车辆运动信息）**

| 显示 | 内容 | 订阅话题 |
|---|---|---|
| **SteeringAngle** | 方向盘转角（deg） | `/vehicle/status/steering_status` |
| **VelocityHistory** | 速度历史色带 | `/localization/kinematic_state` |
| **ConsoleMeter** | 综合仪表（速度/转向等） | 车辆状态话题 |
| Trajectory / RouteArea / GoalPose | 轨迹 / 全局路线 / 终点 | 见 §4.4 步骤 4 |

> **注意**：`SteeringAngle` / `VelocityHistory` / `ConsoleMeter` 这类 jsk Overlay HUD 在 RViz2 中**不渲染**（Ogre2 兼容问题），看车速/转角请用命令行或 `rqt_plot`，详见 §4.6.5 和《Autoware_RViz配置与修复记录.md》§8.2。

**档位（gear）没有现成面板**——仿真里只需在开始时设一次 DRIVE(2)，用 `/home/aw/ws/demo_reset.sh` 自动完成。

> 配置类名的坑：Panel 用 `::`（`tier4_adapi_rviz_plugins::OperationModeDebugPanel`），Display 用 `/`（`rviz_plugins/SteeringAngle`），写错会 `failed to load`。详见《Autoware_RViz配置与修复记录.md》。

---

### 4.6 RViz 操作全流程（启动 → 控制 → 观测 → 重设路径）

#### 4.6.1 布局速览

RViz 界面分三块，下面所有操作都在这三块里：

```
┌──────────────────────────────────────────────────────────────┐
│ 顶部工具栏:  Interact | MoveCamera | Select |                │
│              2D Pose Estimate | 2D Goal Pose | RouteTool     │
├───────────────┬──────────────────────────────────────────────┤
│ 左侧面板停靠区 │                                              │
│ ┌───────────┐ │                                              │
│ │ Displays  │ │              3D 主视图                       │
│ │ 显示层列表 │ │     （俯视正交：点云 + 车道线 + 车 + 轨迹） │
│ │ ·Grid     │ │                                              │
│ │ ·TF       │ │                                              │
│ │ ·PointCloudMap                                            │
│ │ ·Lanelet2VectorMap                                        │
│ │ ·VehicleModel                                             │
│ │ ·CurrentPose                                              │
│ │ ·RouteArea                                                │
│ │ ·GoalPose                                                 │
│ │ ·Trajectory                                               │
│ │ ·SteeringAngle                                            │
│ │ ·VelocityHistory                                          │
│ │ ·ConsoleMeter                                             │
│ ├───────────┤ │                                              │
│ │Operation  │ │                                              │
│ │  Mode     │ │   ← 切 AUTONOMOUS / STOP                    │
│ ├───────────┤ │                                              │
│ │  Route    │ │   ← 清路线 / 设路线                         │
│ ├───────────┤ │                                              │
│ │Autoware   │ │   ← 状态总览（模式/路线/车辆）              │
│ │  State    │ │                                              │
│ └───────────┘ │                                              │
├───────────────┴──────────────────────────────────────────────┤
│ 底部: 时间 / 帧率 / 鼠标位置（状态栏）                        │
└──────────────────────────────────────────────────────────────┘
```

> 面板默认停靠在左侧，可拖动重排。如果没看到某个面板：菜单 `Panels → Add New Panel` 重新加。

#### 4.6.2 调出 RViz

**方式 A（推荐）**：起仿真栈时自动弹出（`keyboard_demo.launch.py` 内含 RViz）。

**方式 B**：仿真栈已在跑，只想单独开/重开 RViz（不影响其他节点）：

```bash
# 🖥 宿主机：先授权图形（桌面重启/重新登录后必须重做）
xhost +local:

# 🖥 宿主机 → 🐳 容器
docker exec -it -u 1000 autoware_sim bash

# 🐳 容器内（必须 source Autoware，否则 rviz_plugins/* 插件加载失败）
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz
```

**没弹窗排查**：

```bash
# 🐳 容器内
pgrep -x rviz2 || echo "RViz 没在跑"
# 看日志报什么（典型：qt.qpa.xcb: could not connect to display :0 → 回宿主机 xhost +local:）
```

#### 4.6.3 调出 tmux 键盘控制终端

RViz 负责“看和控制”，**键盘按键在另一个 tmux 窗口**：

```bash
# 🖥 宿主机 → 🐳 容器
docker exec -it -u 1000 autoware_sim bash

# 🐳 容器内：恢复会话
tmux ls                 # 应看到 aw: 2 windows
tmux attach -t aw
# 切到键盘窗口：Ctrl+B 松开，再按 1
```

| 窗口 | 内容 | 用途 |
|---|---|---|
| window 0 | `ros2 launch ...` | 仿真栈日志、RViz 由它启动 |
| window 1 | `ros2 run keyboard_speed_controller_node ...` | **在这里按键** |

按键：`w/↑` 加速、`s/↓` 减速、空格切键盘/自动、`0` 停车、`q` 退出。
`Ctrl+B` 松开再按 `0`/`1` 切窗口，`Ctrl+B` 松开再按 `D` 脱离（不中断）。

#### 4.6.4 RViz 控制与设置

| 想做的事 | RViz 操作 | 注意事项 |
|---|---|---|
| 设起点 | 工具栏 **2D Pose Estimate** → 车道内按住拖出车头方向 | 松开后等 3–5 秒车与车道对齐 |
| 设终点 | 工具栏 **2D Goal Pose** → 车道**中心线**上按住拖出行驶朝向 | 朝向要和车道箭头一致，否则轨迹退化 |
| 画整条路线 | 工具栏 **RouteTool** → 依次点 lanelet | 比 2D Goal Pose 更贴合车道 |
| 切自动驾驶 | 左侧 **OperationMode** 面板 → 点 **AUTONOMOUS** | 前提：档位已是 DRIVE(2)、路线已设 |
| 停车 | 左侧 **OperationMode** 面板 → 点 **STOP** | 等价于 `change_to_stop` |
| 清路线 | 左侧 **Route** 面板 → **Clear** | 等价于 `clear_route` |
| 开关图层 | 左侧 **Displays** 列表勾选/取消 | 点云太卡可关 `PointCloudMap` |
| 调视角 | 鼠标左键拖拽旋转、中键平移、滚轮缩放；或工具栏 MoveCamera | 设点时建议用俯视正交视图 |

#### 4.6.5 RViz 状态观测

| 显示 / 面板 | 位置 | 看什么 | 正常值 |
|---|---|---|---|
| **AutowareState** 面板 | 左侧 | 模式、路线状态、车辆状态 | mode=2、route=2 |
| **OperationMode** 面板 | 左侧 | 当前模式按钮高亮 | AUTONOMOUS 高亮 |
| **VehicleModel** | 3D 视图 | 车模型位置/朝向 | 在车道上 |
| **RouteArea** | 3D 视图 | 全局路线（车道着色） | 设终点后出现 |
| **GoalPose** | 3D 视图 | 目标点红色坐标轴 | 与设的终点一致 |
| **Trajectory** | 3D 视图 | 局部规划轨迹（颜色代表速度） | 10 Hz 持续刷新 |
| **SteeringAngle** | 3D 视图上的 **HUD 叠加层**（方向盘图标 + `X.Xdeg` 文字） | 方向盘转角，单位 **deg** | 直行约 0°，转弯时图标旋转 |
| **VelocityHistory** | 3D 场景里车身后的**轨迹带** | 颜色代表速度（越暖越快） | 车开过才出现、会越拉越长 |
| **ConsoleMeter** | 3D 视图上的 **HUD 仪表**（速度表指针 + `X.XXkm/h`） | 车速，单位 **km/h**（内部 m/s × 3.6） | 与 `velocity_status` 一致 |

**重要：这三个 HUD 在 RViz2 里基本不显示（已知限制）**

`ConsoleMeter` / `SteeringAngle` 是 `jsk_rviz_plugins` 的 **OverlayObject**（基于 Ogre 1.x），RViz2 使用 Ogre 2.x，叠加层不渲染。Displays 里 `Status` 可能显示 Ok，但 3D 视图上看不到，调 `Left`/`Top` 也没用。

**所以车速/转角以命令行或 `rqt_plot` 为准**：

```bash
# 图形化曲线（容器内）
rqt_plot /vehicle/status/velocity_status/longitudinal_velocity \
          /vehicle/status/steering_status/steering_tire_angle
```

**单位陷阱（最容易混淆的地方）**：

| 量 | 话题/字段 | 单位 | RViz 显示 | 换算 |
|---|---|---|---|---|
| 车速 | `/vehicle/status/velocity_status` → `longitudinal_velocity` | **m/s** | ConsoleMeter 显示 **km/h** | km/h = m/s × 3.6 |
| 方向盘转角 | `/vehicle/status/steering_status` → `steering_tire_angle` | **rad** | SteeringAngle 显示 **deg** | deg = rad × 57.296 |

**命令行直接查（最可靠，不用找 HUD）**：

```bash
# 车速（m/s）—— 实测示例 1.4018
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity

# 方向盘转角（rad）—— 实测直行 0.00489 rad ≈ 0.28°
ros2 topic echo /vehicle/status/steering_status --once --field steering_tire_angle

# 想同时连续看，每秒一行（Ctrl+C 停）
ros2 topic echo /vehicle/status/velocity_status --field longitudinal_velocity
```

> **键盘目标不等于实际车速**：selector 会在键盘目标、规划限速、MRM 之间取**最小值**。
> 键盘设 3.0，若规划只允许 1.4，实际就是 1.4。所以 `VelocityHistory` 的车速可能低于你按出来的目标，这不是 bug（详见「核心约束 ⑤」）。

#### 4.6.6 恢复路径 / 重新设置路径

**场景 1：到达终点后继续开**（route state 变 3 ARRIVED，车自动停）

| 步骤 | RViz 操作 | 命令行等价 |
|---|---|---|
| 1. 清旧路线 | Route 面板 → **Clear** | `ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute` |
| 2. 重设终点 | 2D Goal Pose（车道中心线 + 正确朝向） | 重发 `/planning/mission_planning/goal` |
| 3. 重新切模式 | OperationMode → **AUTONOMOUS** | `change_to_autonomous` |

**场景 2：路线丢失 / 车停但没到终点**（比如冲出车道后）

先确认不是 emergency 锁死：

```bash
ros2 topic echo /system/emergency/hazard_status --once | grep -E "^  level|^  emergency:"
# level 3 + emergency true → 只能重启栈（见 §7.10）
```

不是锁死就走场景 1 的三步。

**场景 3：一键重置**（清路线 + 起点 + 终点 + 档位 + 切模式 + 自检）

```bash
# 🐳 autoware_sim
bash /home/aw/ws/demo_reset.sh
```

> RViz 面板只能做“清路线/设路线/切模式”，**档位和降速参数没有面板**，仍用命令行或脚本。

---

## 4.7 RViz 配置持久化（容器重建不丢布局）

### 4.7.1 两类配置，存的位置不同

| 配置 | 存在哪 | 容器重建后 |
|---|---|---|
| Displays / Topics / Fixed Frame | `.rviz` 文件（在 `install/`，bind mount 内） | ✅ 保留 |
| **面板布局**（谁多高、谁在哪） | Qt QSettings `rviz2.conf` | ❌ 默认会丢 |

QSettings 默认路径是 `~/.config/rviz2/rviz2.conf`，在**容器可写层**，`--rm` 容器一停就没了。这就是“重建容器后布局变回默认”的原因。

### 4.7.2 解决方案：XDG_CONFIG_HOME 指向 bind mount

`keyboard_demo.launch.py` 里已配置：

```python
rviz_node = Node(
    package="rviz2", executable="rviz2", name="rviz2",
    arguments=["-d", rviz_config],
    additional_env={"XDG_CONFIG_HOME": "/home/aw/ws/.config"},
)
```

Qt 读 `XDG_CONFIG_HOME` 决定 QSettings 写到哪里，于是配置落在：

```
容器内：/home/aw/ws/.config/rviz2/rviz2.conf
宿主机：~/.cache/awtest/ws/.config/rviz2/rviz2.conf   ← bind mount，持久
```

**前提（已执行过）**：

```bash
mkdir -p /home/aw/ws/.config && chown -R 1000:1000 /home/aw/ws/.config
```

属主必须是 uid 1000，否则 RViz（aw 用户）写不进去。

### 4.7.3 保存布局的完整操作步骤

#### 步骤 1：找到分隔条

RViz 左侧栏从上到下依次停靠了 5 个面板，**相邻两个面板的交界处**就是分隔条：

```
┌──────────────────────────┐
│  Displays                │
│   ├ Global Options       │
│   ├ Grid / TF            │
│   ├ PointCloudMap ...    │
│   └ SteeringAngle ...    │
├──────────────────────────┤ ← 分隔条 A（Displays / Views 交界）
│  Views                   │
├──────────────────────────┤ ← 分隔条 B（Views / OperationMode 交界）
│  OperationMode           │
├──────────────────────────┤ ← 分隔条 C
│  Route                   │
├──────────────────────────┤ ← 分隔条 D
│  AutowareState           │
└──────────────────────────┘
```

**怎么确认找到了分隔条**：鼠标悬停在交界线上，光标变成**上下双箭头 ↕**，此时按住左键上下拖动即可。

#### 步骤 2：按需拖动

| 面板 | 拖动哪个分隔条 | 建议效果 |
|---|---|---|
| **Displays**（最重要） | 分隔条 A **往下拖** | 至少能看到 8–12 个显示项，不用频繁滚动 |
| Views | 分隔条 B 往上拖（压缩 Views） | 留 3–4 行即可 |
| OperationMode | 分隔条 C 往上拖 | 完整露出 AUTO / STOP / LOCAL / REMOTE + Enable |
| Route | 分隔条 D 往上拖 | 完整露出 clear / set / change 两组按钮 |
| **AutowareState** | 分隔条 D 往上拖（把自己的上边界下移） | 完整露出 4 个模式按钮，不被裁切 |

> 如果某个面板被完全压扁找不到，把相邻的分隔条往回拖就行，不会丢面板。

#### 步骤 3：正常关闭 RViz（关键）

必须让 RViz 走**正常退出流程**，它才会把布局写进 QSettings：

| 关闭方式 | 是否会保存布局 |
|---|---|
| 点窗口右上角 **×** | ✅ 会 |
| 菜单 `File → Quit` | ✅ 会 |
| 终端里 `Ctrl+C`（RViz 在前台运行） | ✅ 会（走 Qt 退出流程） |
| `kill -9 <pid>` / `pkill -9 rviz2` | ❌ **不会**，布局丢失 |

> 注意：如果 RViz 是 `keyboard_demo.launch.py` 起的，关掉 RViz **不会**自动重启，其余节点继续跑。需要重开时按 §4.7.4 手动起，或重启整个栈。

#### 步骤 4：确认配置文件已生成

```bash
# 🐳 autoware_sim
ls -la /home/aw/ws/.config/rviz2/rviz2.conf
# 应看到文件，且属主是 aw（uid 1000），大小通常几 KB
```

文件里布局相关段落叫 `[Dock]` / `[Panels]`，可以搜一下确认：

```bash
grep -A3 "Dock" /home/aw/ws/.config/rviz2/rviz2.conf | head -10
```

#### 步骤 5：重开 RViz 验证布局恢复

```bash
# 🐳 autoware_sim
export XDG_CONFIG_HOME=/home/aw/ws/.config    # 关键，见 §4.7.4
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz &
```

打开后检查：面板高度和刚才拖的是否一致。一致即保存成功。

#### 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `rviz2.conf` 没生成 | 用了 `kill -9`，或不是正常关窗 | 重新拖一次，用 × 或 File→Quit 关闭 |
| 文件生成了但重启后布局没变 | 启动时没设 `XDG_CONFIG_HOME`，读的是容器内旧配置 | 按 §4.7.4 加 `export` |
| 文件属主是 root | 没用 `-u 1000` 起 RViz | `docker exec -u 0 chown -R 1000:1000 /home/aw/ws/.config` |
| 想把布局重置为初始 | 配置文件损坏/想重来 | `rm /home/aw/ws/.config/rviz2/rviz2.conf`，重开 RViz 即恢复默认停靠 |

> 容器重建后再起 RViz，只要 launch 用的还是这份配置、且 `XDG_CONFIG_HOME` 指向 bind mount，布局一样能恢复。

### 4.7.4 手动起 RViz 时别忘了 export

```bash
export XDG_CONFIG_HOME=/home/aw/ws/.config   # 必须
rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz
```

不加这行，布局会写回容器内 `~/.config`，重建即丢。

## 5. 调试手段

### 5.1 日志 + 话题（90% 的问题靠这个）

```bash
ros2 node list | grep keyboard                                    # 节点在不在
ros2 topic info -v /planning/scenario_planning/max_velocity      # 谁发谁收、QoS
ros2 topic hz /planning/scenario_planning/max_velocity           # 频率
ros2 topic delay /planning/scenario_planning/max_velocity        # 延迟
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity
rqt_graph                                                         # 运行图
```

### 5.2 gdb 断点

Debug 编译（一次即可，custom 镜像已有 gdb）：
```bash
docker exec -u 1000 aw_dev bash -lc '
  source /opt/ros/jazzy/setup.bash && source /opt/autoware/setup.bash &&
  cd /home/aw/ws/autoware && source install/setup.bash &&
  colcon build --symlink-install --packages-select keyboard_speed_controller \
    --cmake-args -DCMAKE_BUILD_TYPE=Debug'
```

起 gdb：
```bash
docker exec -it autoware_sim bash -lc '
  source /opt/autoware/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  BIN=$(ros2 pkg prefix keyboard_speed_controller)/lib/keyboard_speed_controller/keyboard_speed_controller_node
  gdb --args $BIN --ros-args -p mode:=limit'
```

gdb 常用：`break keyboard_speed_controller_node.cpp:150`（按行号）、`break KeyboardSpeedController::onControl`（按函数）、`run`、`bt`、`print target_speed_`、`continue`。

调完恢复 Release：
```bash
docker exec -u 1000 aw_dev bash -lc '... colcon build ... -DCMAKE_BUILD_TYPE=Release'
```

### 5.3 rosbag 录制 / 回放

```bash
# 录
mkdir -p /home/aw/ws/bags
ros2 bag record -o /home/aw/ws/bags/kb_run1 \
  /keyboard_speed/target_speed /keyboard_speed/enable /keyboard_speed/status \
  /planning/scenario_planning/max_velocity_candidates /planning/scenario_planning/max_velocity /planning/scenario_planning/current_max_velocity \
  /vehicle/status/velocity_status /localization/kinematic_state \
  /control/trajectory_follower/control_cmd /planning/trajectory /tf /tf_static

# 回放（慢放 + 时间偏移）
ros2 bag play /home/aw/ws/bags/kb_run1 --rate 0.2 --start-offset 12.5
```

标准闭环：录 bag → 关栈 → gdb 起节点 → 另一个终端 bag play → 断点命中 → 定位 → 改代码 → 重编 → 回放同一 bag 验证。

### 5.4 PlotJuggler 曲线

```bash
ros2 run plotjuggler plotjuggler
# 实时订阅：Streaming → ROS2 Topic Subscriber → 选话题拖进绘图区
# 加载 bag：Data Loader → ROS2 Bag → 可拖时间轴
```

期望曲线形状：
- `target_speed`：阶跃上升（每次按 w 抬 0.5）
- `current_max_velocity`：紧贴 target 台阶
- `longitudinal_velocity`：滞后跟随，有加速斜坡

### 5.5 RViz PoseHistory（历史轨迹）

RViz Add → By topic → `/localization/kinematic_state` → `PoseHistory`。配合 bag 慢放，直观看"哪里加速、哪里减速"。

---

## 6. 速查表

| 目的 | 在哪 | 命令 |
|---|---|---|
| IDE 打开 | 🖥 | `/home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_controller` |
| 进 autoware_sim | 🖥 | `docker exec -it -u 1000 autoware_sim bash` |
| 起 autoware_sim 容器 | 🖥 | `docker run -d --rm ... autoware-sim:custom -lc 'sleep infinity'` |
| tmux 两窗口起 L4 | 🐳 autoware_sim | tmux new-session -d -s aw -n autoware → send-keys launch → new-window keyboard → send-keys ros2 run |
| L1 起节点 + 断言 QoS | 🐳 autoware_sim | `ros2 run ... mode:=limit` → `ros2 topic info ... -v \| grep Durability`（必须 TRANSIENT_LOCAL） |
| L2 limit 语义 | 🐳 autoware_sim | 发 `/keyboard_speed/target_speed` → 看 candidates 跟随 |
| L3 override 语义 | 🐳 autoware_sim | 发 `/control/trajectory_follower/control_cmd` → 看 merged 纵向改写 |
| 切档 | 🐳 autoware_sim | `ros2 topic pub /control/command/gear_cmd GearCommand {command: 2}` |
| 切自动驾驶 | 🐳 autoware_sim | `ros2 service call /api/operation_mode/change_to_autonomous` |
| 查 selector 输出 | 🐳 autoware_sim | `ros2 topic echo /planning/scenario_planning/max_velocity --once --field max_velocity` |
| 查下游限速 | 🐳 autoware_sim | `ros2 topic echo /planning/scenario_planning/current_max_velocity --once` |
| 查车速 | 🐳 autoware_sim | `ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity` |
| 节点状态 JSON | 🐳 autoware_sim | `ros2 topic echo /keyboard_speed/status` |
| 停整套栈 | 🖥 | `docker exec -u 0 autoware_sim pkill -INT -f "keyboard_demo.launch"` |
| 只重起键盘节点 | 🐳 autoware_sim | `pkill -f keyboard_speed_controller_node` → `ros2 run ... -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2` |
| 查是否 emergency 锁死 | 🐳 autoware_sim | `ros2 topic echo /system/emergency/hazard_status --once \| grep -E "^  level\|^  emergency:"` |
| 切模式（图形） | RViz | 左侧 OperationMode 面板点按钮 |
| 清路线（图形） | RViz | 左侧 Route 面板点 Clear |
| 一键重置 demo | 🐳 autoware_sim | `bash /home/aw/ws/demo_reset.sh` |
| 保存 RViz 布局 | RViz | 拖分隔条 → **正常关窗**（写入 `/home/aw/ws/.config/rviz2/rviz2.conf`，重建不丢） |
| 重启后完整验证 | 🐳 autoware_sim | 按 §7.12：六项检查 → 起终点 → **gear 先于 AUTONOMOUS** → 五项验收 |
| 录 bag | 🐳 autoware_sim | `ros2 bag record -o /home/aw/ws/bags/run1 <话题...>` |
| 慢放 bag | 🐳 autoware_sim | `ros2 bag play /home/aw/ws/bags/run1 --rate 0.2` |
| PlotJuggler | 🐳 autoware_sim | `ros2 run plotjuggler plotjuggler` |
| gdb 断点 | 🐳 autoware_sim | gdb --args $BIN --ros-args -p mode:=limit |

---

## 7. 常见问题速查

### 7.1 按键盘完全没反应

从下往上查：
1. **在哪按的？** 必须在 tmux window 1 / 前台 `ros2 run` 的那个终端按（有 TTY）。后台 `docker exec -d` 或 launch Node action 起的节点 stdin 是 pipe，按了没用。
2. **keyboard_mode=true？** `ros2 topic echo /keyboard_speed/status` 看字段。
3. **candidates 跟着 target 变？** 看 `/planning/scenario_planning/max_velocity_candidates --once --field max_velocity`。
4. **selector 输出跟着 candidates 变？** 看 `/planning/scenario_planning/max_velocity --once --field max_velocity`。不跟着 → **selector 选了别的候选**（motion_planner 更严格）或 **QoS 不兼容**（回 L1 查 Durability）。

### 7.2 change_to_autonomous 返回 success=True 但车不动

- `success=True` 只代表模式切到 AUTONOMOUS，**不代表车会动**
- 查 gear：是不是 DRIVE(2)
- 查 route_state：是不是 SET(2)
- 查 trajectory：是不是有效长轨迹（不是 1-2m 退化轨迹）
- 退化轨迹处理：终点要点在**车道中心线**上、朝向与 lanelet 行驶方向一致；到达终点后先 clear_route → 重设终点 → **再调用一次** change_to_autonomous

### 7.3 重复栈（节点数 200+）

`keyboard_demo.launch.py` 内部已包含 planning_simulator，**不要再另外单独起 planning_simulator**，否则两份仿真抢发 `/localization/kinematic_state`、`/planning/mission_planning/route`。

```bash
# 查：两个 launch 进程
pgrep -af "bin/ros2 launch"           # 两条 = 重复
ros2 topic info /localization/kinematic_state | grep "Publisher count"   # 应为 1

# 全停
docker exec -u 0 autoware_sim pkill -INT -f "bin/ros2 launch"
# 重启一份
```

### 7.4 RViz CurrentPose 箭头不显示

配置里该话题已经改到 `/simulation/debug/localization/pose_estimator/pose_with_covariance`（PoseWithCovarianceStamped 类型）。若还是不显示 → 重启 RViz。详细排查见 [Autoware_RViz配置与修复记录.md](file:///home/wayne/文档/Trae-CN/temp_20261128_01/Autoware_RViz配置与修复记录.md)。

### 7.5 容器里 `source install/setup.bash` 报一串 GPU 包 not found

**不是错误**——本机没有 CUDA，8 个 GPU 加速包被跳过，只留了空壳 install 目录。planning_simulator 和键盘节点都是纯 CPU，完全可以忽略。

```bash
source install/setup.bash 2>/dev/null    # 干净输出
```

### 7.6 change_to_autonomous 返回 code=60001 "mode is the same"

**不是报错**——意思是你当前已经在 AUTONOMOUS 模式里了。看 `/api/operation_mode/state` 确认 mode=2。

### 7.7 MRM 舒适停车 / COMFORTABLE_STOP

现象：日志 `MRM State changed`、车速 0。某个必需模块失效/超时触发最小风险停车。处理：clear_route → 重设起点终点 → change_to_autonomous；反复触发 → 重启仿真栈。

### 7.8 RViz 窗口没弹（启动后静默退出）

先 `xhost +local:`（宿主机桌面重启后要重做）。容器内报 `qt.qpa.xcb: could not connect to display :0`。这是"假失败"——launch 其余节点照常运行，只是没窗口。

### 7.9 退出时大量 `class_loader.ClassLoader: SEVERE WARNING`

**正常**——ROS 2 组件容器关闭时的已知无害提示。只有 `exit code 负数`（-6 段错误、-11 崩溃）才是真异常。

### 7.10 车被 emergency 锁死（速度太快冲出车道后最常见）

**现象**：车速 0、按键盘完全没反应、`change_to_autonomous` 也切不回来。

**判断**（一条命令）：

```bash
ros2 topic echo /system/emergency/hazard_status --once | grep -E "^  level|^  emergency:"
# level: 3 + emergency: true  → 已锁死
```

再看根因条目：

```bash
ros2 topic echo /system/emergency/hazard_status --once | grep -B2 -A2 'level: "\\\\x03"'
# 常见：control_command_gate: timeout_output / timeout_builtin
#       Duplicated Node Name: /keyboard_speed_controller
ros2 topic echo /api/fail_safe/mrm_state --once     # state: 3 = MRM_SUCCEEDED（终态）
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once   # true = 强制停车
```

**处理**：`set_pause` / `clear_external_emergency_stop` **都清不掉**（实测返回 success 但状态不变），唯一可靠方式是**重启仿真栈**。

```bash
# 1) 停栈（tmux window 0 里 Ctrl+C，或：）
docker exec -u 0 autoware_sim pkill -INT -f "bin/ros2 launch"
sleep 10
# 2) 重启（降速！）
#    见 §4.4 步骤 2，键盘节点用 -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2
# 3) 重新设起点/终点/档位/模式（§4.4 步骤 4-5，或跑 /home/aw/ws/demo_reset.sh）
```

**预防**：把 `max_speed` 限到 2.0、`speed_step` 调到 0.2；不要把终点设在急弯或窄车道。

> 顺带：`route state` 变回 `1 (UNSET)` 也是冲出路线后的常见伴随现象，重启后重设即可。

### 7.11 切了 AUTONOMOUS 但车不动 / AUTO 状态来回跳

**现象**：
- OperationMode 面板 `AUTONOMOUS` 高亮（或 AUTO 按钮来回跳）
- 车完全不动，手动发 `gear_cmd {command: 2}` 也切不到 DRIVE
- `gear_status` 一直是 `22`（PARK）

**诊断（按顺序敲）**：

```bash
# 1. 最关键：gate 是否被暂停
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once
# True → 车一定不动，后面不用往下查了

# 2. emergency 状态（level ≥ 2 即 emergency=true）
ros2 topic echo /system/emergency/hazard_status --once | grep -E "^  level|^  emergency:"

# 3. 哪些诊断项在报 WARN
ros2 topic echo /system/emergency/hazard_status --once | grep -B1 -A1 'level: "\\x02"'
# 常见：
#   /autoware/planning/topic_rate_check/trajectory      ← 轨迹频率不达标
#   /autoware/control/node_alive_monitoring/control_command_gate
#   /autoware/modes/autonomous                           ← 自动驾驶模式不可用

# 4. 轨迹频率是否稳定
ros2 topic hz /planning/trajectory
# 应稳定 ≈10 Hz；忽快忽慢（std dev 大）会触发 topic_rate_check WARN
```

**因果链**：

```
轨迹频率波动 / 节点诊断 WARN
  → hazard_status level 2
  → emergency = true
  → vehicle_cmd_gate is_paused = true
  → gate 强制输出 gear=PARK(22)、速度=0
  → 车不动
```

**为什么手动发 gear_cmd 没用**：
`/control/command/gear_cmd` 的**唯一 publisher 是 `vehicle_cmd_gate`**。你 `ros2 topic pub` 发进去的消息不会被 gate 转发——它只按自己的 `is_paused` 状态输出 PARK。所以 gate 一旦 pause，gear 就锁死在 PARK。

**对策（按优先级）**：

| 顺序 | 做法 | 说明 |
|---|---|---|
| 1 | **降低 RViz 负载**：关 `PointCloudMap`、Frame Rate 降到 10、缩小窗口 | CPU 抢占是轨迹频率不稳的常见原因（8 fps 就说明负载高） |
| 2 | **重启仿真栈** | 清掉 emergency 的唯一可靠方式 |
| 3 | 重启后严格按顺序：等 60 秒 → 设起点/终点 → **先发 gear_cmd DRIVE** → 再切 AUTONOMOUS | 顺序错了会被 gate 重新锁回 PARK |
| 4 | `docker stats` 看 CPU 是否长期 > 200% | 过载要减节点/减显示 |

**恢复验证**：

```bash
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once            # False
ros2 topic echo /vehicle/status/gear_status --field report --once                  # 2
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity  # > 0
```

> 相关：RViz2 里 `ConsoleMeter`/`SteeringAngle` HUD 不显示是已知限制（jsk Overlay 在 Ogre2 下不渲染），要看车速/转角请用命令行，详见《Autoware_RViz配置与修复记录.md》§8.2。

---

### 7.12 重启仿真栈后的完整验证流程

**适用场景**：emergency 锁死、容器重建、改了 launch/rviz 配置之后。

#### 步骤 1：停栈

```bash
pkill -INT -f "keyboard_demo.launch"
sleep 20
pgrep -af "keyboard_demo.launch|rviz2 -d" || echo "已全部停止"
```

若有单独起的 rviz2 残留（不在 launch 里）：`pkill -9 -f "rviz2 -d"`

#### 步骤 2：起栈（tmux window 0）

```bash
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 launch keyboard_speed_controller keyboard_demo.launch.py \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit
```

**等 60 秒**再往下做。

#### 步骤 3：六项健康检查

| # | 命令 | 期望 |
|---|---|---|
| 1 | `pgrep -af "keyboard_demo.launch"` | 恰好 **1** 行 |
| 2 | `ros2 node list \| wc -l` | **~110**（200+ = 重复栈，见 §7.3） |
| 3 | `ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once` | `False` |
| 4 | `ros2 topic echo /system/emergency/hazard_status --once \| grep "^  emergency:"` | `false` |
| 5 | `ros2 topic echo /api/operation_mode/state --once \| grep "^mode:"` | 初始 `1 (STOP)` |
| 6 | `pgrep -af keyboard_speed_controller_node` | 恰好 **1** 个 |

#### 步骤 4：设起点 / 终点

```bash
# 起点
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"
sleep 3
# 终点
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
"{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}}"
sleep 6
ros2 topic echo /api/routing/state --once | grep state     # 期望 2 (SET)
```

#### 步骤 5：先 gear，再 AUTONOMOUS（顺序不能反）

```bash
ros2 topic pub --once /control/command/gear_cmd autoware_vehicle_msgs/msg/GearCommand "{command: 2}"
sleep 2
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode
sleep 6
```

#### 步骤 6：验收（五项全绿）

```bash
ros2 topic echo /vehicle/status/gear_status --field report --once                      # 2
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once                # False
ros2 topic echo /api/operation_mode/state --once | grep "^mode:"                       # 2
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity   # > 0
ros2 topic echo /system/emergency/hazard_status --once | grep "^  emergency:"          # false
```

全绿后，在 tmux window 1 起键盘节点：

```bash
ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args \
  -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2
```

**一键版**：`bash /home/aw/ws/demo_reset.sh`（清路线 → 设起终点 → gear → 切模式 → 自检）。

> **顺序铁律**：起点终点 → **gear DRIVE** → AUTONOMOUS。反过来会被 gate 锁回 PARK，见 §7.11。

## 8. 已验证的坐标对（map frame）

| 位置 | x | y | z | qw | qz | yaw 近似 |
|---|---|---|---|---|---|---|
| 起点 | 3875.445 | 73844.168 | 0.0 | 0.8555 | -0.5177 | ~-1.09 rad |
| 终点 A | 3903.214 | 73790.981 | 0.0 | 0.8555 | -0.5177 | ~-1.09 rad |

实测路线：起点 → 终点 A，路线正常 → state=2 → trajectory 10Hz → speed 3.0 m/s。

---

## 9. 关键源码速览

```cpp
// keyboard_speed_controller_node.cpp
// 话题（核心！）
pub_limit_ = nh_->create_publisher<Float32>(
  "/planning/scenario_planning/max_velocity_candidates",    // 发 candidates，不碰 max_velocity
  rclcpp::QoS(10).reliable().transient_local());             // TRANSIENT_LOCAL 兼容 selector

// 话题订阅
sub_target_ = nh_->create_subscription<Float32>("/keyboard_speed/target_speed", ...);
sub_enable_ = nh_->create_subscription<Bool>("/keyboard_speed/enable", ...);

// QoS 默认就行（selector 用 reliable+transient_local 收，但 sub 端 QoS 宽松）
sub_control_ = nh_->create_subscription<Control>(
  "/control/trajectory_follower/control_cmd", ...)           // override 模式用
```
