# Autoware 键盘控速节点 · 调试手册

> 配套包：`keyboard_speed_controller`（C++ / ament_cmake）
> 配套教程：`Autoware_节点开发教程_键盘控速.md`（怎么开发）
> 本文只讲**怎么调**：IDE 看代码、容器内编译、断点、rosbag 录放、时间轴观测、和现有组件联调。

---

## 0. 先分清两个容器的分工（很重要）

| 容器 | 用途 | `docker exec` 默认用户 | 图形界面 |
|---|---|---|---|
| `aw_dev` | 改代码、编译、看源码、跑 gdb | root | ❌ 没接 X |
| `autoware_sim` | 跑仿真、RViz、rosbag、PlotJuggler | root（用 `--entrypoint bash` 启动时） | ✅ `DISPLAY=:0` |

**结论**：编译、gdb 在 `aw_dev`；RViz / PlotJuggler / rosbag 录制回放在 `autoware_sim`。
不要在 `aw_dev` 里起 RViz，会报 `Couldn't open X display`。

```bash
docker start aw_dev 2>/dev/null        # 编译容器按需启动
docker ps --format '{{.Names}}\t{{.Status}}'
```

### 命令执行位置图例

本文每条命令都标了在哪执行，按这个标记看：

| 标记 | 执行位置 | 怎么进去 |
|---|---|---|
| 🖥 **宿主机** | Ubuntu 桌面终端 | 直接敲 |
| 🐳 **aw_dev** | 编译容器 | `docker exec -it -u 1000 aw_dev bash` |
| 🐳 **autoware_sim** | 仿真容器 | `docker exec -it autoware_sim bash` |

记不住也没关系，按这个规律：**`docker run/start/exec` 在宿主机敲；编译、gdb 在 `aw_dev`；跑节点、RViz、rosbag、PlotJuggler 在 `autoware_sim`。** 标了 🐳 的代码块，都是"先 exec 进容器、再在容器里执行"，不要直接在宿主机敲（宿主机没有 `/opt/autoware`，也没有 `/home/aw/ws`）。

---

## 1. IDE 里看代码：打开哪个目录

IDE 跑在宿主机，只能看宿主机路径。打开：

```
/home/wayne/.cache/awtest/ws/autoware
```

如果只想看自己的包（更轻）：

```
/home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_controller
```

**必须做的两件事**：

1. 把 `build/`、`install/`、`log/` 加入 IDE 的排除/索引忽略（502 个包、几十万文件，不排除会明显卡）。
2. 记住映射：宿主机 `/home/wayne/.cache/awtest/ws` ↔ 容器 `/home/aw/ws`，**同一份文件**，IDE 改完容器立即可见。

在 IDE 里跳转源码后，容器内编译用的还是 `/home/aw/ws/...`。两个路径指向同一份，不用复制。

---

## 2. 容器内编译：一条指令

推荐带 `-u 1000`，否则产物属主是 root，宿主机 IDE 改不动：

```bash
# 以 uid=1000 进容器（与宿主机 wayne 对齐）
docker exec -it -u 1000 aw_dev bash
```

进去后一条指令编译：

```bash
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
cd /home/aw/ws/autoware
source install/setup.bash
colcon build --symlink-install --packages-select keyboard_speed_controller
```

成功标志：`Summary: 1 package finished`，退出码 0。

不需要交互时，用一条命令直接编译（免进容器）：

```bash
docker exec -u 1000 aw_dev bash -lc '
  source /opt/ros/jazzy/setup.bash && source /opt/autoware/setup.bash &&
  cd /home/aw/ws/autoware && source install/setup.bash &&
  colcon build --symlink-install --packages-select keyboard_speed_controller'
```

> `--symlink-install` 下改 Python/launch/rviz 配置文件不用重编；改 C++ 源码必须重编。

---

## 3. 编译后的分级测试

刚编译完不必直接上仿真。按 L1 → L4 逐级测，出问题好定位在哪一层：

| 级别 | 测什么 | 要不要仿真栈 | 耗时 |
|---|---|---|---|
| L1 冒烟 | 节点能起、话题能发 | ❌ 不需要 | 秒级 |
| L2 limit 语义 | 目标速度/使能逻辑对不对 | ❌ 不需要 | 秒级 |
| L3 override 语义 | 纵向被改、横向透传 | ❌ 不需要 | 秒级 |
| L4 全链路 | 和 Autoware 一起跑 | ✅ 需要 | 60 秒起 |

L1–L3 只需要一个普通容器，不用地图、不用 RViz，是最快的验证方式。

### 3.1 L1 冒烟测试：只起节点

```bash
# 🖥 宿主机：没有仿真容器时先起一个（已存在则跳过）
docker start autoware_sim 2>/dev/null || docker run -d --rm --name autoware_sim \
  --network host --entrypoint bash \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy -lc 'sleep infinity'
```

> **`-d` 是后台启动**：命令输出容器名 `autoware_sim` 就代表起好了，**它不会自动进入容器**，终端会直接回到宿主机提示符。这是正常的，下一步用 `docker exec` 进去。

```bash
# 🖥 宿主机：进入容器（-u 1000 让写出的文件属主与宿主机一致）
docker exec -it -u 1000 autoware_sim bash
```

```bash
# 🐳 autoware_sim（容器内）：起节点（limit 模式，初始 3.0 m/s）
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 run keyboard_speed_controller keyboard_speed_controller_node \
  --ros-args -p mode:=limit -p initial_speed:=3.0
```

```bash
# 🐳 autoware_sim（另开一个终端 exec 进去）
ros2 node list | grep keyboard                                  # /keyboard_speed_controller
ros2 topic list | grep keyboard_speed                           # 应有 3 个话题
ros2 topic echo /planning/scenario_planning/max_velocity_candidates --once --field max_velocity   # 3.0

# ⚠️ 关键断言：QoS 必须是 TRANSIENT_LOCAL（selector 用这个 QoS 订阅 candidates）
# 若这里不是 TRANSIENT_LOCAL → L4 selector 完全收不到你的消息，按什么键都没用
ros2 topic info /planning/scenario_planning/max_velocity_candidates -v 2>&1 \
  | grep -A8 "keyboard_speed_controller" | grep Durability
# 期望输出：Durability: TRANSIENT_LOCAL
```

期望输出 `3.0` + `Durability: TRANSIENT_LOCAL`。到这一步说明：编译产物能跑、DDS 通、话题发得对、**QoS 与 Autoware selector 兼容**（不兼容会在 L4 里表现为 selector 收不到任何候选值、按 w/s/0 全都没反应）。

> **为什么是 `max_velocity_candidates` 而不是 `max_velocity`？**
>
> Autoware Universe 有一个官方的外部限速接口架构：
>
> ```
> keyboard_speed_controller ──发──→ max_velocity_candidates ──┐
> motion_velocity_planner   ──发──→ max_velocity_candidates ──┤
> mrm_comfortable_stop      ──发──→ max_velocity_candidates ──┤
>                                                            ↓
>                                      external_velocity_limit_selector（选最小速度）
>                                                            ↓
>                                             max_velocity ──→ velocity_smoother / 规划
> ```
>
> selector 用 `QoS{10}.transient_local()` 订阅 candidates，用 VOLATILE 发布最终 max_velocity。
> 本节点发布 candidates（TRANSIENT_LOCAL），不直接碰 max_velocity——避免与 selector 抢发。

> **也可以在 `aw_dev` 里跑**（编译完就在同一个 shell，最省事），但 `aw_dev` 没有图形界面，L1–L3 可以、L4 的 RViz 不行。前提是它的 DDS 配置正确——如果报 `failed to create domain` 或 `selected interface "lo"`，先按 §11.2 修一下。
>
> ```bash
> # 🐳 aw_dev（就在编译完的这个终端里直接跑）
> source /opt/ros/jazzy/setup.bash
> source /opt/autoware/setup.bash
> source /home/aw/ws/autoware/install/setup.bash
> ros2 run keyboard_speed_controller keyboard_speed_controller_node \
>   --ros-args -p mode:=limit -p initial_speed:=3.0
> ```

### 3.2 L2 limit 语义：目标速度与使能

节点保持运行，另一个终端操作：

```bash
# 🐳 autoware_sim
# 目标 7.0 → candidates 应发 7.0；但 L2 无 selector 存在，直接看 candidates
ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 7.0}"
ros2 topic echo /planning/scenario_planning/max_velocity_candidates --once --field max_velocity

# 关掉键盘模式 → candidates 应发 20.0（解除外部限制）
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: false}"
ros2 topic echo /planning/scenario_planning/max_velocity_candidates --once --field max_velocity

# 重新打开
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"
```

期望依次看到 `7.0` → `20.0` → 回到 `7.0`。这就是实测过的 limit 语义。

> **L2 只验"节点逻辑对不对"，不验"selector 能不能看见你"**。selector 是 L4 仿真栈里的节点，L2 不启动它；而 QoS 兼容性（TRANSIENT_LOCAL，L1 已断言）决定了 selector 会不会在 DDS 层看见你——这个 L2 也看不到。所以 L2 全绿但 L4 还是没反应，**90% 是 QoS 问题（回 L1 查）或话题路径问题**。

### 3.3 L3 override 语义：纵向改写 + 横向透传

```bash
# 🐳 autoware_sim：Ctrl+C 停掉 L1 的节点，换成 override
ros2 run keyboard_speed_controller keyboard_speed_controller_node \
  --ros-args -p mode:=override -p initial_speed:=6.0
```

```bash
# 🐳 autoware_sim：另一个终端，以 10 Hz 模拟轨迹跟随输出（纵向 1.0、横向 0.2）
ros2 topic pub -r 10 --qos-reliability reliable /control/trajectory_follower/control_cmd \
  autoware_control_msgs/msg/Control \
  "{longitudinal: {velocity: 1.0, acceleration: 0.0, is_defined_acceleration: true, is_defined_jerk: false}, lateral: {steering_tire_angle: 0.2, steering_tire_rotation_rate: 0.0, is_defined_steering_tire_rotation_rate: false}}"
```

```bash
# 🐳 autoware_sim（第三个终端）
ros2 topic echo /keyboard/merged_control_cmd --once
# 期望：longitudinal.velocity = 6.0（被改成键盘目标）
#       lateral.steering_tire_angle = 0.2（横向原样透传）
```

这一步同样不需要仿真栈，就能验证 override 的核心逻辑——这也是"只改纵向、不动横向"这条设计是否成立的直接证据。

> **常见报错**：`ros2 topic echo` 输出
> `The message type 'autoware_control_msgs/msg/Control' is invalid`
> 这不是节点问题，是**这个终端没 source Autoware 环境**（只 source 了 `/opt/ros/jazzy/setup.bash`，里面有 `std_msgs` 但没有 Autoware 自定义消息）。补 source 并清一下 daemon 缓存即可：
>
> ```bash
> # 🐳 autoware_sim
> source /opt/autoware/setup.bash
> source /home/aw/ws/autoware/install/setup.bash
> ros2 daemon stop          # 让 CLI 重新加载包索引
> ros2 topic echo /keyboard/merged_control_cmd --once
> ```
>
> 判断类型是否可见：`ros2 interface show autoware_control_msgs/msg/Control` 能打印出字段就没问题。
>
> 另外，截图里如果看到 `current=0.00` 是正常的——L3 没有真实的 `/localization/kinematic_state`，节点算加速度时用的"当前速度"是 0，但不影响 `velocity` 被改写成 6.0。

### 3.4 L4 全链路：和 Autoware 一起跑

按下面 **0~9 共 10 步**执行，别跳步。每步标了执行位置。

#### 步骤 0（🖥 → 🐳）准备：在容器内安装 tmux（先装，说明作用与原因）

L4 的 launch 终端是整套仿真的"命门"：它一关（Ctrl+C／关窗口），所有节点、RViz、规划立刻消失；而键盘按键又必须在**有 TTY 的终端**里按。**tmux 一次解决这两个矛盾**，所以放在 L4 流程最前面：

- **会话可脱离/重连**：关掉终端窗口，tmux 里的 launch 继续跑，重新 `attach` 回来即可——不会因为关窗口把整套仿真弄没。
- **提供真正的 TTY**：键盘节点能读到 `w`/`s`/空格等按键（后台 `docker exec -d` 没有 TTY，按了没反应）。
- **一个会话多窗口**：可分别跑 launch、`ros2 topic echo` 观测、按键操作，互不干扰。

```bash
# 🖥 宿主机：进容器（默认 root，装包用）
docker exec -it autoware_sim bash
# 🐳 容器内：安装 tmux（容器是 --rm，重建后需重装）
apt-get update && apt-get install -y tmux
tmux -V            # 期望打印 tmux 版本号
```

> **装包需要 root**：`docker exec -it autoware_sim bash` 默认就是 root。若你已在容器内是 `aw` 用户、`apt-get` 报权限不足，退出后用上面的 root 方式进，或从宿主机一条命令装：
> ```bash
> docker exec -u 0 autoware_sim bash -lc 'apt-get update && apt-get install -y tmux'
> ```
>
> **`sudo` 只作用于一条命令**：`sudo apt-get update && apt-get install -y tmux` 里第二条仍是 `aw`，会报 `Could not open lock file /var/lib/dpkg/lock-frontend ... are you root?`。要么分别加 sudo，要么 `sudo bash -c 'apt-get update && apt-get install -y tmux'`，或直接用上面的 root 方式。

> **顺序提醒**：容器是 `--rm`，若步骤 2 重建了 `autoware_sim`，tmux 会随旧容器一起消失——这种情况请在**步骤 2 之后**再执行本步安装。装 tmux 不影响正在跑的节点；正式起 L4 前先按步骤 3 停掉旧栈。

#### 步骤 1（🖥 宿主机）授权图形访问

```bash
xhost +local:
xhost            # 期望多出一行 LOCAL:
```

宿主机**重启或重新登录桌面后必须重做**，否则 RViz 会静默退出（症状见本节末尾排查）。

#### 步骤 2（🖥 宿主机）准备带图形的容器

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

> 若本步重建了容器，回到步骤 0 **重新安装 tmux**（`--rm` 容器重建后旧安装丢失）。

#### 步骤 3（🖥 → 🐳）起整条链路

**这个会话窗口就等于整套仿真**：launch 一停（Ctrl+C、关窗口），所有节点、RViz、规划全部消失，车也停。所以用步骤 0 装好的 **tmux** 来跑。

**先停旧栈**（之前有在跑的话必须停，否则会变成两套仿真）：

```bash
# 🐳 autoware_sim 容器内
pkill -INT -f "keyboard_demo.launch"; sleep 10
pgrep -af "keyboard_demo.launch"     # 无输出才算停干净
```

> **若报 `pkill: killing pid ... failed: Operation not permitted`**：这套栈是 **root** 启动的（例如之前用 `docker exec -d` 默认 root 起的），你现在是 `aw`（uid 1000），普通用户不能给 root 进程发信号。用 root 停：
> ```bash
> docker exec -u 0 autoware_sim pkill -INT -f "keyboard_demo.launch"
> ```
> - 已在容器内、当前是 `aw`：先 `exit` 出来，再 `docker exec -it -u 0 autoware_sim bash` 以 root 进，`pkill -INT -f "keyboard_demo.launch"`。
> - 10 秒还没退：`pkill -9 -f "keyboard_demo.launch"`（强杀）。
> - **不要用 `docker stop autoware_sim`**：容器带 `--rm`，stop 会直接删除容器（tmux、已装包全没）。
> - 用 tmux 以 `-u 1000 aw` 启动的新栈，之后 `aw` 自己就能 `pkill`。

**tmux 两窗口工作流**（Autoware 仿真栈在 window 0，键盘节点在 window 1——**不能合在一个 launch 里**，原因见下方"重要：为什么键盘节点不能在 launch 里起"）：

```bash
# 🖥 宿主机
docker exec -it -u 1000 autoware_sim bash
# 🐳 容器内
tmux new-session -d -s aw -n autoware    # window 0：Autoware 仿真 + RViz
tmux new-window -t aw -n keyboard         # window 1：键盘控速节点

# —— window 0（autoware）：起 Autoware + RViz ——
tmux send-keys -t aw:0 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:0 "source /home/aw/ws/autoware/install/setup.bash 2>/dev/null" Enter
tmux send-keys -t aw:0 "ros2 launch keyboard_speed_controller keyboard_demo.launch.py map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit" Enter

# —— window 1（keyboard）：等 window 0 初始化完（60 秒）后再起键盘节点 ——
#   为什么等？因为 keyboard_demo.launch 里**已经不包含** keyboard_node 了
#   （ROS 2 launch 的 Node action 会把子进程 stdin 重定向为 pipe，不是 PTY）
tmux send-keys -t aw:1 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:1 "source /home/aw/ws/autoware/install/setup.bash 2>/dev/null" Enter
tmux send-keys -t aw:1 "ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit -p initial_speed:=3.0" Enter
```

> **重要：为什么键盘节点不能在 launch 里起？**
>
> ROS 2 launch 的 `Node` action 会给子进程的 stdin 做 **pipe 重定向**（即使 `emulate_tty=True` 也不会把子进程 stdin 接到父进程 PTY）。这导致 keyboard 节点的 `isatty(STDIN_FILENO)` 返回 false，键盘线程打印"stdin 不是 TTY，键盘输入已禁用"后直接 return——按任何键都没反应。
>
> **验证**：
> ```bash
> # launch 里起的节点：stdin 是 pipe（键盘线程直接 return）
> readlink /proc/<PID>/fd/0   # → pipe:[xxxxxxx]
>
> # tmux 里 ros2 run 起的节点：stdin 是 PTY（键盘线程正常工作）
> readlink /proc/<PID>/fd/0   # → /dev/pts/1
> ```
>
> 所以键盘节点必须单独 `ros2 run`，放在 tmux 另起一个前台窗口。

- **查看/切换窗口**：`Ctrl+B` 再按 `0`（autoware）或 `1`（keyboard）
- **脱离**：`Ctrl+B` 再按 `D`
- **回来**：`tmux attach -t aw`

RViz 窗口应弹出（点云 + 矢量车道线）。日志持续滚动，**滚动不代表失败**。

#### 步骤 4（🖥 另开终端 → 🐳）运行状态检查：等 60 秒后确认就绪

```bash
docker exec -it -u 1000 autoware_sim bash
source /opt/autoware/setup.bash
```

逐项确认，**都满足才算就绪**：

| 检查 | 命令 | 期望 | 不满足说明 |
|---|---|---|---|
| launch 进程 | `pgrep -af "keyboard_demo.launch"` | 有输出 | 无输出＝栈没了，重跑步骤 3 |
| 节点数 | `ros2 node list \| wc -l` | 约 110 | 个位数＝栈停；200+＝重复栈（见附 C） |
| 定位 | `timeout 8 ros2 topic hz /localization/kinematic_state` | 约 40 Hz | 无数据＝未到 60 秒或位姿未初始化 |
| 规划 | `timeout 8 ros2 topic hz /planning/trajectory` | 约 10 Hz | 需先设起点+终点（步骤 5/6） |
| 地图 | `ros2 topic info /map/pointcloud_map \| grep "Publisher count"` | 1~2 | 0＝地图未加载 |
| 服务 | `ros2 service list \| grep change_to_autonomous` | 有输出 | 无＝adapi 未起 |

一条命令批量看：

```bash
ros2 node list | wc -l
timeout 8 ros2 topic hz /localization/kinematic_state
grep -iE "process has died|terminate|traceback" /tmp/demo.log | tail -5   # 仅后台启动时有此文件
```

> **后台启动看不到滚动日志？** 另开一个只读窗口跟日志，**关掉它不影响仿真**：
>
> ```bash
> docker exec -it autoware_sim bash -lc 'tail -f /tmp/demo.log'
> ```

> **只想换 RViz 配置、不想重启仿真**：另起一个终端，用新配置单独起 RViz（先关掉旧窗口，避免两个窗口混淆）：
>
> ```bash
> docker exec -it -u 1000 autoware_sim bash
> source /opt/autoware/setup.bash
> source /home/aw/ws/autoware/install/setup.bash
> rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz
> ```
>
> 详见《Autoware_RViz配置与修复记录.md》。

#### 步骤 5（🐳）设起始位姿

RViz 里点 **2D Pose Estimate** 在车道上单击并拖出车头方向；或命令行兜底：

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"
```

等 3–5 秒，RViz 里车应与车道对齐。

#### 步骤 6（🐳）设目标点

RViz 里点 **2D Goal Pose** 并拖出到达朝向；或命令行兜底：

```bash
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}}"

# 确认有规划轨迹
timeout 5 ros2 topic hz /planning/trajectory
```

**在 RViz 里看什么**：`keyboard_demo.rviz` 已包含三个相关显示（左侧 Displays 面板可勾选）：

| 显示名 | 订阅话题 | 看什么 |
|---|---|---|
| `RouteArea` | `/planning/mission_planning/route_marker` | 全局路线（车道着色） |
| `GoalPose` | `/planning/mission_planning/echo_back_goal_pose` | 目标点红色坐标轴 |
| `Trajectory` | `/planning/trajectory` | 局部规划轨迹线 |

点完终点后：这三层出现内容 + `/api/routing/state` 为 `state: 2`，才算设置成功。
如果只看到 `GoalPose` 却没有 `RouteArea`，说明终点不在可行驶 lanelet 上（换到车道线上、朝向沿车道）。

> 终点本身发不出去的情况极少：RViz 的 2D Goal Pose 固定发到 `/planning/mission_planning/goal`，可 `ros2 topic echo` 该话题确认收到 `PoseStamped`。

#### 步骤 7（🐳）切自动驾驶

仿真启动后档位默认是 **PARK(22)**，Autoware 不允许在 PARK 档切 AUTONOMOUS——必须先手动切到 DRIVE(2)：

```bash
# 🐳 autoware_sim：先切档（仿真启动后 gear 默认 PARK）
ros2 topic pub --once /control/command/gear_cmd autoware_vehicle_msgs/msg/GearCommand "{command: 2}"
# 确认：gear_status 的 report 应变成 2
ros2 topic echo /vehicle/status/gear_status --field report --once   # 2
```

档位切到 DRIVE 后再切自动驾驶：

```bash
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
# 期望 success=True
```

若还是失败（`success=False, code=1, message='The target mode is not available'`），先查：

```bash
# gear 是不是 DRIVE(2) 了
timeout 3 ros2 topic echo /vehicle/status/gear_status --field report --once

# 诊断条目（有没有 ERROR/WARN）
timeout 5 ros2 topic echo /diagnostics 2>&1 | grep -E "level.*[1-3]|name:|message:"

# vehicle_cmd_gate 是否放行
timeout 3 ros2 topic echo /control/vehicle_cmd_gate/is_start_requested --field data --once
```

若报 `rcl node's context is invalid`，先 `ros2 daemon stop` 再重试。

> **关键：设终点 ≠ 自动开动。** 只有调用 `change_to_autonomous` 把操作模式从 `STOP` 切到 `AUTONOMOUS`，车才会走。确认当前模式：
>
> ```bash
> # 🐳 autoware_sim（OperationModeState：1=STOP，2=AUTONOMOUS）
> ros2 topic echo /api/operation_mode/state --once | grep "mode:"
> ```
>
> **到达终点后系统会回到 `STOP`**（`/api/routing/state` = `3` ARRIVED），车停下是正常的。要继续开：先 `clear_route`，再设新终点（离车远一点、点在车道中心线上），然后**再次** `change_to_autonomous`。若只设终点不切模式，`state` 可能一直不是 2 或车不动。

#### 步骤 8（🐳）键盘调速并观测

**在哪个窗口按键？** 按键（`w`/`s`/空格/`0`）必须在**有 TTY、且运行着键盘节点的那个终端**里输入：

| 启动方式 | 在哪按键 | 说明 |
|---|---|---|
| tmux 两窗口（步骤 3，推荐） | `tmux attach -t aw` → 切到 window 1 (`Ctrl+B 1`) 按 | 关终端不断、能按键 |
| 前台直接 `ros2 run` | 跑键盘节点的那个终端 | 关窗口即停 |
| 后台 `docker exec -d` 或 launch Node action | ❌ 无处可按（stdin 不是 TTY） | 改用下面的"话题方式" |

> **为什么 launch Node action 起的键盘节点按不动？** 它的 stdin 是 pipe 不是 PTY（见步骤 3 "重要"段落），`isatty()` 返回 false，键盘线程直接 return。

**全链路观测命令**（任意 `autoware_sim` 终端）：

```bash
# 1) 键盘节点发的候选值（直接反映 target_speed）
timeout 3 ros2 topic echo /planning/scenario_planning/max_velocity_candidates --once --field max_velocity

# 2) selector 聚合后的最终限速（Autoware 内部使用）
timeout 3 ros2 topic echo /planning/scenario_planning/max_velocity --once --field max_velocity

# 3) Autoware 下游实际看到的限速（velocity_smoother 订阅的）
timeout 3 ros2 topic echo /planning/scenario_planning/current_max_velocity --once --field max_velocity

# 4) 车速（仿真输出）
timeout 3 ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity
```

**关键：selector 会选所有候选中最小的值**（最严格限速）。举例：

| 时刻 | keyboard target | motion_planner | selector 输出 | 原因 |
|---|---|---|---|---|
| 起步 | 3.0 | 4.17 | **3.0** | 键盘更严格 |
| 起步后 | 5.0 | 4.17 | **4.17** | 规划器更严格 |
| 停车键 `0` | 0.0 | 4.17 | **0.0** | 键盘强行限速 0 |
| 切自动模式 | 20.0（解除）| 4.17 | **4.17** | 键盘让权 |

所以 `current_max_velocity` 有时跟键盘 target 对不上，不是 bug——是 selector 在仲裁。

**用话题验证（不需要 TTY）：**

```bash
# 改键盘目标速度
ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 2.0}"
# 切键盘/自动模式
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"

# 立即看 selector 输出
timeout 3 ros2 topic echo /planning/scenario_planning/max_velocity --once --field max_velocity
```

**按键表**（仅 tmux window 1 / 前台 `ros2 run` 有效）：`w`/`↑` 加速 0.5、`s`/`↓` 减速 0.5、空格 切键盘/自动、`0` 停车、`q` 退出。

#### 步骤 9（🐳）退出

- tmux / 前台：在会话里按 `Ctrl+C`；tmux 也可 `tmux kill-session -t aw`。
- 后台 `docker exec -d`：容器内 `pkill -INT -f "keyboard_demo.launch"`（不要用 `docker stop`，会把容器和 tmux 一起停掉）。

刷出的 `class_loader ... SEVERE WARNING` 等属正常（见附 B）。

---

#### 附：本节常见异常

**A. 节点都在但 RViz 没窗口**

```bash
docker exec autoware_sim bash -lc 'pgrep -af rviz2'   # 无输出 = RViz 已退出
```

先回步骤 1 执行 `xhost +local:`。容器内 RViz 报的是：

```
qt.qpa.xcb: could not connect to display :0
```

这是"假失败"——launch 其余节点照常运行，所以会看到 100+ 节点、服务都在，就是没窗口。

**B. 退出时大量 `class_loader.ClassLoader: SEVERE WARNING`**

`signal_handler(SIGINT/SIGTERM)`、`process has finished cleanly`、`class_loader ... SEVERE WARNING` 全是**正常现象**：

- `SIGINT` = 你的 Ctrl+C；
- `finished cleanly` = 正常退出；
- `class_loader` 警告 = ROS 2 组件容器关闭时的已知无害提示，官方栈同样会刷。

只有 `process has died [pid ... exit code 负数]`（-6 段错误、-11 崩溃）才是真异常。

**C. 设了终点但没有全局路线 / 轨迹**

先看路线状态：

```bash
# 🐳 autoware_sim
source /opt/autoware/setup.bash
ros2 topic echo /api/routing/state --once
# state: 2 = 路线已设置（SET）；1 = 未设置（UNSET）
```

`state: 2` 且 `ros2 topic hz /planning/trajectory` 有 ~10 Hz，说明规划正常。若不是，按顺序查：

1. **仿真栈还在不在**：`ros2 node list | wc -l` 正常约 110。只剩个位数说明 launch 那个终端被 Ctrl+C 或退出，只留下单独开的 RViz——此时点终点当然没反应。重启步骤 3。
2. **是否存在重复栈（最隐蔽）**：节点数明显多于 ~110（如 200+），且 `ros2 node list` 报 `there are nodes in the graph that share an exact name`。这是同一套仿真被启动了两份：两个 `simple_planning_simulator` 抢发 `/localization/kinematic_state`、两个 mission_planner 抢发 `/planning/mission_planning/route`，位姿和路线互相覆盖，表现为"终点设不上、路线一闪就没"。

   ```bash
   # 🐳 autoware_sim
   pgrep -af "bin/ros2 launch"                                              # 出现两条 = 重复
   ros2 topic info /localization/kinematic_state | grep "Publisher count"   # 正常为 1
   ros2 topic info /planning/mission_planning/route | grep "Publisher count" # 正常为 1
   pkill -INT -f "bin/ros2 launch"                                          # 全部停掉
   # 然后只启动一份（步骤 3）
   ```

   > `keyboard_demo.launch.py` 内部已经包含 planning_simulator，**不要再另外单独起 planning_simulator**，否则就是两份。

3. **终点到底发没发**：RViz 的 2D Goal Pose 会发到 `/planning/mission_planning/goal`，抓包确认：

   ```bash
   # 🐳 autoware_sim
   timeout 30 ros2 topic echo /planning/mission_planning/goal
   ```

   点一次终点会打印一条 `PoseStamped`（`frame_id: map`）。**有输出但 state 仍不为 2**，多半是终点不在可行驶 lanelet 上——换到车道线上、朝向沿车道再试。

4. **`change_to_autonomous` 返回 success=True，但车不动**（`state: 2`、`mode: 2`）：`success=True` 只代表操作模式切到了 AUTONOMOUS，**不代表车会动**；车辆要走还要求局部轨迹是"可跟随的有效路径"。典型症状是 `/planning/trajectory` 退化成很短一段（首尾点相距 1–2 m）、`/control/trajectory_follower/control_cmd` 的 `velocity` 为 0。检查轨迹长度：

   ```bash
   # 🐳 autoware_sim
   ros2 topic echo /planning/trajectory --once > /tmp/t.txt
   grep -A3 "position:" /tmp/t.txt | head -4     # 轨迹首点
   grep -A3 "position:" /tmp/t.txt | tail -4     # 轨迹末点（与首点相距 <3 m 即为退化）
   ```

   **处理**：终点要点在**车道中心线**上、**朝向与车道行驶方向一致**（RViz 矢量地图里的 `lanelet direction` 箭头就是行驶方向）；到达终点后先 `clear_route`、再设新终点，并**再调用一次 `change_to_autonomous`**。用一个已验证的坐标对快速自检：起点 `(3875.445, 73844.168)`、终点 `(3903.214, 73790.981)`（朝向 `z=-0.5177, w=0.8555`），应能起步到约 3 m/s。

**D. RViz 当前位姿箭头不显示 / 报"一个话题多种类型"**

若 `ros2 topic echo /localization/kinematic_state` 报
`contains more than one type: [PoseWithCovarianceStamped, Odometry]`，是 RViz 的当前位姿显示把该话题（实际 `nav_msgs/Odometry`）误当 `PoseWithCovarianceStamped` 订阅造成的类型冲突。配置已把该显示改指到同类型的 `/simulation/debug/localization/pose_estimator/pose_with_covariance`，**重启 RViz 后生效**。

**E. tmux 常用操作（安装见步骤 0）**

| 操作 | 命令 |
|---|---|
| 新建会话 | `tmux new -s aw` |
| 脱离（会话继续跑） | `Ctrl+B` 然后按 `D` |
| 重新接入 | `tmux attach -t aw` |
| 列出会话 | `tmux ls` |
| 结束会话 | `tmux kill-session -t aw`（或在会话里 `exit`） |
| 会话内分屏（同屏看日志+操作） | `Ctrl+B` 然后按 `%`（左右）/ `"`（上下） |

> 关掉宿主机终端窗口不会结束 tmux 里的 launch；重新 `docker exec` 进容器后 `tmux attach -t aw` 即可回来。

**F. 后台启动后看不到输出 / 判断是否还在跑**

现象：用方式 B（`docker exec -d`）启动后，没有任何窗口滚动日志，怀疑它停了。

- **本质**：进程在后台，输出重定向到容器内 `/tmp/demo.log`，不显示在任何窗口。**这不影响调试**（话题/服务/TF/断点都照常）。
- **看实时日志**（关掉它不影响仿真）：

  ```bash
  docker exec -it autoware_sim bash -lc 'tail -f /tmp/demo.log'
  ```

- **判断是否真的还活着**：

  ```bash
  # 🐳 宿主机/容器均可
  docker exec autoware_sim bash -lc 'pgrep -af "keyboard_demo.launch"'   # 有输出=存活
  docker exec autoware_sim bash -lc 'ls -l /tmp/demo.log'                # mtime 应在持续更新
  # 🐳 容器内
  ros2 node list | wc -l                                                 # 约 110
  ```

**G. 车被"舒适停车"：日志出现 `MRM_OPERATING` / `COMFORTABLE_STOP is operated`**

- 现象：日志 `MRM State changed: NORMAL -> MRM_OPERATING`、`COMFORTABLE_STOP is operated`，车速降为 0。
- 原因：某个必需模块失效/超时（或路线/定位异常）触发 MRM 最小风险停车。
- 处理：先按附 C 排除重复栈与退化轨迹；确认路线和模式正常后，`clear_route` → 重设起点终点 →`change_to_autonomous` 解除；仍反复触发则重启步骤 3 的栈。

### 3.5 L4 补充：只重起自己的节点

调参时最常用：Autoware 仿真栈和 RViz 保持运行，只反复重起键盘节点。

**因为键盘节点已从 launch 里移除**，L4 现在用 tmux 两窗口：window 0 跑 launch，window 1 跑键盘节点。所以重起就是 window 1 里的 kill + 再启动：

```bash
# 🐳 autoware_sim：进入 tmux window 1（或 attach 后 Ctrl+B 1）
tmux send-keys -t aw:1 C-c        # 先停掉旧的键盘节点（或直接 pkill）
# 或者宿主机直接：docker exec autoware_sim pkill -f keyboard_speed_controller_node

# 再起
tmux send-keys -t aw:1 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:1 "source /home/aw/ws/autoware/install/setup.bash 2>/dev/null" Enter
tmux send-keys -t aw:1 "ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit -p initial_speed:=3.0" Enter
```

```bash
# 🐳 确认插进了现有链路（任意终端）
source /opt/autoware/setup.bash 2>/dev/null
source /home/aw/ws/autoware/install/setup.bash 2>/dev/null
ros2 node list | grep keyboard
ros2 topic info /planning/scenario_planning/max_velocity_candidates -v   # 应看到 keyboard_speed_controller 作 Publisher（TRANSIENT_LOCAL）
```

---

## 4. 调试手段一：日志 + 话题观测（零成本，先做这个）

90% 的问题不需要断点，看话题就能定位。

```bash
# 节点在不在
ros2 node list | grep keyboard

# 谁发谁收、QoS 是否兼容
ros2 topic info -v /planning/scenario_planning/max_velocity

# 频率（判断是否持续发布）
ros2 topic hz /planning/scenario_planning/max_velocity

# 延迟（消息 header 时间戳与当前差，判断是否卡顿/时间源不一致）
ros2 topic delay /planning/scenario_planning/max_velocity

# 只看一个字段，避免刷屏
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity

# 运行图，看自己的节点插在链路哪里
rqt_graph        # 若有图形界面；或 ros2 run rqt_graph rqt_graph
```

节点状态遥测（1 Hz JSON）也在这里：

```bash
ros2 topic echo /keyboard_speed/status
# {"mode":"limit","target":2.5,"current":2.49,"keyboard_mode":true}
```

---

## 5. 调试手段二：gdb 断点（需要装 gdb + Debug 编译）

### 5.1 一次性准备

容器内没有 gdb，装一条命令（需联网）：

```bash
apt-get update && apt-get install -y gdb
```

Debug 编译（关键：`-DCMAKE_BUILD_TYPE=Debug` 才有行号断点）：

```bash
docker exec -u 1000 aw_dev bash -lc '
  source /opt/ros/jazzy/setup.bash && source /opt/autoware/setup.bash &&
  cd /home/aw/ws/autoware && source install/setup.bash &&
  colcon build --symlink-install --packages-select keyboard_speed_controller \
    --cmake-args -DCMAKE_BUILD_TYPE=Debug'
```

### 5.2 起 gdb 调试

gdb 要在 `autoware_sim` 里跑（它才接得到 ROS 图）：

```bash
docker exec -it autoware_sim bash -lc '
  source /opt/autoware/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  BIN=$(ros2 pkg prefix keyboard_speed_controller)/lib/keyboard_speed_controller/keyboard_speed_controller_node
  gdb --args $BIN --ros-args -p mode:=limit'
```

gdb 里常用命令：

```gdb
break keyboard_speed_controller_node.cpp:150   # 按行号下断点（行号以实际文件为准）
break KeyboardSpeedController::onControl       # 按函数名下断点（override 模式）
run                                            # 启动节点
bt                                             # 断住后看调用栈
print target_speed_                            # 看成员变量
print *msg                                     # 看消息内容
continue                                       # 继续
quit
```

> 断点落在回调里时，节点会卡住不再发布，仿真里看到的是"速度不再更新"——这是正常的，不是 bug。

### 5.3 调试完恢复 Release

Debug 产物会拖慢运行，调完重编回 Release：

```bash
docker exec -u 1000 aw_dev bash -lc '
  source /opt/ros/jazzy/setup.bash && source /opt/autoware/setup.bash &&
  cd /home/aw/ws/autoware && source install/setup.bash &&
  colcon build --symlink-install --packages-select keyboard_speed_controller \
    --cmake-args -DCMAKE_BUILD_TYPE=Release'
```

> 如果嫌 Release/Debug 来回重编麻烦，可以用独立构建目录：`--build-base build-debug --install-base install-debug`，两套产物并存（启动前 source 对应目录即可）。

---

## 6. 调试手段三：rosbag 录制与回放（复现 + 定点观测）

这一节对应你说的"用 rosbag 打断点"。它有两层含义，都覆盖：

- **时间点断点**：把 bag 停在/慢放到某个时刻，反复看那一刻前后发生了什么；
- **代码断点配合**：用 bag 稳定复现，再在 gdb 里打断点，避免每次手动开仿真。

### 6.1 录制关键话题

> 容器内 rosbag2 默认存储格式是 **mcap**（不是 sqlite3）。bag 存在挂载目录里，宿主机能直接拿到。

```bash
# 在 autoware_sim 里
mkdir -p /home/aw/ws/bags            # 宿主机即 ~/.cache/awtest/ws/bags
ros2 bag record -o /home/aw/ws/bags/kb_run1 \
  /keyboard_speed/target_speed \
  /keyboard_speed/enable \
  /keyboard_speed/status \
  /planning/scenario_planning/max_velocity_candidates \
  /planning/scenario_planning/max_velocity \
  /planning/scenario_planning/current_max_velocity \
  /vehicle/status/velocity_status \
  /localization/kinematic_state \
  /control/trajectory_follower/control_cmd \
  /planning/trajectory \
  /tf /tf_static
```

录完 `Ctrl+C`。查看内容与时长：

```bash
ros2 bag info /home/aw/ws/bags/kb_run1
```

### 6.2 回放（两种模式）

```bash
# 模式一：按墙钟回放，RViz 实时看空间状态
ros2 bag play /home/aw/ws/bags/kb_run1 --rate 0.5

# 模式二：按 bag 时间轴回放（节点/RViz 需 use_sim_time:=true）
ros2 bag play /home/aw/ws/bags/kb_run1 --clock
```

模式二里，RViz 启动时要带 `--ros-args -p use_sim_time:=true`，否则时空坐标系对不上。

### 6.3 "时间点断点"的三个用法

```bash
# 1) 从第 12.5 秒开始放（跳过前面无关段）
ros2 bag play /home/aw/ws/bags/kb_run1 --start-offset 12.5

# 2) 慢放 0.2 倍，肉眼逐帧看速度怎么变的
ros2 bag play /home/aw/ws/bags/kb_run1 --rate 0.2

# 3) 只回放某几个话题（比如只看速度和限速，画面清爽）
ros2 bag play /home/aw/ws/bags/kb_run1 \
  --topics /vehicle/status/velocity_status \
           /planning/scenario_planning/current_max_velocity \
           /keyboard_speed/target_speed \
           /tf /tf_static
```

### 6.4 配合 gdb 的标准闭环

```text
1) 正常跑一遍，录 bag（复现问题）
2) 关掉仿真栈，只留 bag + 节点
3) gdb 起节点（见第 5 节），在回调里下断点
4) 另一个终端 ros2 bag play --rate 0.2
5) 断点命中 → 单步/看变量 → 定位
6) 改代码 → 重编 → 再回放同一 bag 验证（数据完全可复现）
```

这是最省时间的调试方式：不用每次重新摆位姿、等 60 秒仿真。

---

## 7. 调试手段四：在时间轴上观测信号（PlotJuggler / RViz）

先澄清一个常见误解：**RViz 本身没有时间轴拖动回放**（拖时间轴是 Foxglove 那种工具的能力）。RViz 负责"空间状态"，时间序列曲线交给 PlotJuggler。好消息是这个镜像里 **PlotJuggler 已安装**。

### 7.1 PlotJuggler 看曲线（推荐，已装）

```bash
# 在 autoware_sim 里
ros2 run plotjuggler plotjuggler
```

两种用法：

- **实时订阅**：窗口里 `Start → Streaming → ROS2 Topic Subscriber`，勾选
  `/keyboard_speed/target_speed`、`/planning/scenario_planning/current_max_velocity`、
  `/vehicle/status/velocity_status`，拖进绘图区。
- **加载 bag（可拖时间轴）**：`Start → Data Loader → ROS2 Bag`，选
  `/home/aw/ws/bags/kb_run1`，加载后可在时间轴上拖动、缩放、逐点读数。

期望看到的三条曲线形状：

| 曲线 | 期望 |
|---|---|
| `target_speed` | 阶跃上升（每次按 `w` 抬 0.5） |
| `current_max_velocity` | 紧贴 target_speed 台阶 |
| `longitudinal_velocity` | 滞后跟随，有加速斜坡 |

### 7.2 rqt_plot（可选，轻量）

如果只是想快速画两条线：

```bash
apt-get install -y ros-jazzy-rqt-plot     # 一次性
ros2 run rqt_plot rqt_plot \
  /planning/scenario_planning/current_max_velocity/data \
  /vehicle/status/velocity_status/longitudinal_velocity
```

### 7.3 RViz 里看"时间上的痕迹"：PoseHistory

RViz 看不了曲线，但能看车走过的历史轨迹，直观反映速度变化：

1. RViz 左下 `Add` → `By topic` → `/localization/kinematic_state` → 选 `PoseHistory`
   （Autoware 插件 `rviz_plugins::PoseHistory`；没有的话用官方 `autoware.rviz` 里的同名 Display 拷过来）
2. 调大 `Line Width`，颜色设醒目色。

配合 `ros2 bag play --rate 0.3`，车在俯视图里一条条画出行进轨迹，能直观看出"哪里加速、哪里减速"。

### 7.4 三者怎么配合

| 想回答的问题 | 用哪个 |
|---|---|
| 车在哪、朝哪、轨迹对不对 | RViz（俯视 + 矢量地图） |
| 某个信号随时间怎么变、有没有台阶/毛刺 | PlotJuggler（可拖时间轴） |
| 节点到底有没有发、发的什么值 | `ros2 topic echo/hz` |
| 代码里某个分支进没进、变量是多少 | gdb 断点 |

---

## 8. 完整实例：调一个"键盘调速不生效"

假设现象：按 `w` 后 RViz 里车速不变。

**第 1 步：确认节点状态**

```bash
ros2 topic echo /keyboard_speed/status
# 看 target 是否随按键变化、keyboard_mode 是否 true
```

- `target` 不变 → 按键没进去。检查是否在**有 TTY 的终端**按键；无 TTY 改用
  `ros2 topic pub --once /keyboard_speed/target_speed std_msgs/msg/Float32 "{data: 2.0}"`。
- `keyboard_mode=false` → 发 `ros2 topic pub --once /keyboard_speed/enable std_msgs/msg/Bool "{data: true}"`。

**第 2 步：确认限速有没有发出去**

```bash
# keyboard 节点发的候选值（直接反映 target）
ros2 topic echo /planning/scenario_planning/max_velocity_candidates --once --field max_velocity
# selector 聚合后的最终限速（Autoware 下游实际用的）
ros2 topic echo /planning/scenario_planning/max_velocity --once --field max_velocity
```

- candidates **不跟随 target** → keyboard 节点没正常发（回 L1/L2 查）。
- candidates 跟随但 selector 输出**不跟随 candidates** → selector 选了别的更严格候选（motion_planner 或 MRM），或 selector 根本没在收 candidates（QoS 不兼容？回 L1 查 Durability 必须 TRANSIENT_LOCAL）。
- selector 输出话题的发布者永远是 `/planning/scenario_planning/external_velocity_limit_selector`，**键盘节点不直接发这个话题**——这是正常的，不要在 `max_velocity` 的发布者列表里找 `keyboard_speed_controller`。

**第 3 步：确认规划有没有采纳**

```bash
ros2 topic echo /planning/scenario_planning/current_max_velocity --once
```

- `max_velocity` 变了但 `current_max_velocity` 不变 → 大概率**没在自动驾驶模式**。
  外部限速只在自动驾驶行驶中生效。切模式见教程第 15 节：

```bash
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
```

**第 4 步：确认车速闭环**

```bash
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity
```

正常应逐步逼近 target（实测 1.0→1.0012、2.5→2.5021）。

**第 5 步：还不对就上 bag + 断点**

录一段 bag（第 6 节），在 `publishLimit()`（limit 模式）或 `onControl()`（override 模式）
下 gdb 断点，回放复现，看进入函数时 `target_speed_`、`keyboard_mode_` 的实际值。

---

## 9. 速查表

| 目的 | 在哪 | 命令 |
|---|---|---|
| IDE 打开 | 🖥 宿主机 | `/home/wayne/.cache/awtest/ws/autoware` |
| 进编译容器 | 🖥 宿主机 | `docker exec -it -u 1000 aw_dev bash` |
| 编译本包 | 🐳 aw_dev | `colcon build --symlink-install --packages-select keyboard_speed_controller` |
| Debug 编译 | 🐳 aw_dev | 同上加 `--cmake-args -DCMAKE_BUILD_TYPE=Debug` |
| 装 gdb | 🐳 aw_dev | `apt-get update && apt-get install -y gdb` |
| **L1 冒烟：只起节点** | 🐳 autoware_sim | `ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit` |
| L1 验证发布 + QoS | 🐳 autoware_sim | `ros2 topic echo .../max_velocity_candidates --once --field max_velocity` + `ros2 topic info ... -v \| grep -A8 "keyboard_speed" \| grep Durability`（必须 TRANSIENT_LOCAL） |
| **L2 测 limit 语义** | 🐳 autoware_sim | 发 `/keyboard_speed/target_speed` → 看 candidates 是否跟随 |
| **L3 测 override 语义** | 🐳 autoware_sim | 发 `/control/trajectory_follower/control_cmd`，看 `/keyboard/merged_control_cmd` 纵向是否改写 |
| L4 一键起链路 | 🖥 宿主机 | `docker exec -it autoware_sim ... ros2 launch keyboard_speed_controller keyboard_demo.launch.py map_path:=... mode:=limit` |
| 只重起节点 | 🐳 autoware_sim | `ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit` |
| 看节点状态 | 🐳 autoware_sim | `ros2 topic echo /keyboard_speed/status` |
| 看限速 | 🐳 autoware_sim | `ros2 topic echo /planning/scenario_planning/current_max_velocity --once` |
| 看车速 | 🐳 autoware_sim | `ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity` |
| 录 bag | 🐳 autoware_sim | `ros2 bag record -o /home/aw/ws/bags/run1 <话题...>` |
| 慢放 bag | 🐳 autoware_sim | `ros2 bag play /home/aw/ws/bags/run1 --rate 0.2` |
| 从某秒开始 | 🐳 autoware_sim | `ros2 bag play ... --start-offset 12.5` |
| 时间轴曲线 | 🐳 autoware_sim | `ros2 run plotjuggler plotjuggler` |
| 历史轨迹 | 🐳 autoware_sim | RViz 加 `PoseHistory`（`/localization/kinematic_state`） |

---

## 10. 三条经验

1. **先看话题，再上断点**。`ros2 topic echo/hz/info -v` 能解决大部分"没生效"问题，比 gdb 快得多。
2. **能复现再调试**。手动开仿真一次要 60 秒且状态不可重复；录一次 bag，之后回放是秒级且完全可复现。
3. **注意时间源**。`--clock` 回放时节点/RViz 都要 `use_sim_time:=true`；不设就是两套时钟，RViz 里会看到莫名其妙的延迟或跳变。

---

## 11. 常见「非错误」输出（看到不用慌）

### 11.1 `source install/setup.bash` 报一串 `not found: .../local_setup.bash`

```
not found: "/home/aw/ws/autoware/install/autoware_cuda_utils/share/autoware_cuda_utils/local_setup.bash"
not found: "/home/aw/ws/autoware/install/autoware_tensorrt_common/share/autoware_tensorrt_common/local_setup.bash"
...
Starting >>> keyboard_speed_controller
Finished <<< keyboard_speed_controller [13.7s]
Summary: 1 package finished [15.4s]
```

**这不是错误，编译也没失败。** 这 8 个包都属于 GPU 加速组件（`autoware_cuda_utils`、`autoware_tensorrt_common`、`autoware_tensorrt_classifier`、`autoware_tensorrt_plugins`、`bevdet_vendor`、`cuda_blackboard`、`autoware_cuda_pointcloud_preprocessor`、`autoware_ground_segmentation_cuda`）。本机没有 CUDA 环境，colcon 编译时跳过了它们，`install/` 下只留了空壳 `share/` 目录（没有 `local_setup.bash`）。`source install/setup.bash` 聚合所有包环境时找不到这些文件，就逐条打印 `not found`。

判断是否真的成功，看三点：

- 末尾有 `Summary: 1 package finished`，退出码 0；
- `ros2 pkg prefix keyboard_speed_controller` 能打印出路径；
- `ros2 pkg list | grep keyboard` 能列出你的包。

planning_simulator 和键盘控速节点都是**纯 CPU**，不依赖这些 GPU 包，所以完全可以忽略。

想让输出干净一点（仅交互时用，排查环境问题时要保留 stderr）：

```bash
source install/setup.bash 2>/dev/null
```

**不要**为了消警告去删 `install/` 下那几个空目录——它们属于工作区依赖图，删了可能让后续 `colcon build` 的依赖解析出问题。

### 11.2 `failed to create domain` / `selected interface "lo" is not multicast-capable`

完整报错长这样：

```
keyboard_s: selected interface "lo" is not multicast-capable: disabling multicast
keyboard_s: failed to increase socket receive buffer size to at least 10485760 bytes, current is 8388608 bytes
[ERROR] [rmw_cyclonedds_cpp]: rmw_create_node: failed to create domain, error Error
[ERROR] [keyboard_speed_controller]: 异常退出: failed to initialize rcl node
```

**这是 DDS 配置问题，不是节点或编译的问题。** 视频里两个原因叠加：

1. **绑了 `lo`**：本机 `lo` 不支持组播。`aw_dev` 自带的 `/home/aw/cyclonedds.xml` 早期版本绑的就是 `lo`。
2. **socket buffer 要求 10MB，但系统上限是 8MB**（8388608 字节），CycloneDDS 初始化直接失败。

修复（宿主机执行，一次性改好 `aw_dev` 的默认配置）：

```bash
docker exec -u 0 aw_dev bash -lc '
  cp /home/aw/cyclonedds.xml /home/aw/cyclonedds.xml.bak
  sed -i "s|name=\"lo\"|name=\"wlo1\"|; s|min=\"10MB\"|min=\"1MB\"|" /home/aw/cyclonedds.xml
  grep -E "NetworkInterface|SocketReceiveBufferSize" /home/aw/cyclonedds.xml'
# 期望：NetworkInterface name="wlo1"；SocketReceiveBufferSize min="1MB"
```

改完不用 export，直接在 `aw_dev` 里 `ros2 run` 即可（已实测通过）。

> 注意网卡名要和你的机器一致：用 `ip -br link` 看，本机是 `wlo1`（无线）。换机器要改成对应的有线/无线网卡名，**不能写 `lo`**。

临时绕过（不改文件，只对当前 shell 生效）：`export CYCLONEDDS_URI=file:///tmp/cyc.xml`（前提是该文件存在且绑对了网卡）。

**同样的坑在 `autoware_sim` 上不会出现**——它启动时通过 `-v .../cyclonedds-wlan.xml:/cyclonedds.xml:ro` 挂载的是正确配置，所以文档默认让你在 `autoware_sim` 里跑。
