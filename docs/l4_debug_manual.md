# Autoware L4 运行期调试操作手册

> **定位**：L1–L3（节点自身话题/QoS/语义）已验证通过，进入 **L4 联调与节点反复调试** 阶段后使用。
> **不包含**：分层验证步骤（见《Autoware_键盘控速_调试手册_v2.md》）。
> **包含**：日常操作细节 —— 容器 / tmux / source / colcon / RViz / 命令行观测 / 状态判读 / 故障决策树。
>
> 约定：🖥 = 宿主机执行；🐳 = `autoware_sim` 容器内执行。

---

## 目录

1. [环境与容器](#1-环境与容器)
2. [tmux 操作细节](#2-tmux-操作细节)
3. [source 与 colcon](#3-source-与-colcon)
4. [启动 / 停止 / 重启](#4-启动--停止--重启)
5. [RViz 使用细节](#5-rviz-使用细节)
6. [命令行观测](#6-命令行观测)
7. [状态判读速查](#7-状态判读速查)
8. [故障决策树](#8-故障决策树)
9. [键盘节点专项](#9-键盘节点专项)
10. [命令卡片](#10-命令卡片)
11. [环境退出与重建](#11-环境退出与重建)

---

## 1. 环境与容器

### 1.1 两个容器，职责不同

| 容器 | 镜像 | 用途 | 有多用户编译链 |
|---|---|---|---|
| `autoware_sim` | `autoware-sim:custom` | 跑仿真栈 + RViz + 键盘节点 | ❌（runtime） |
| `aw_dev` | `universe-devel-jazzy` | `colcon build` | ✅ |

**不要在两个容器里同时编译**，也不要同时跑两套仿真栈。

### 1.2 docker 常用命令

```bash
# 🖥 看谁在跑
docker ps
docker ps -a                          # 含已退出

# 🖥 详细状态
docker inspect autoware_sim --format '{{.State.Status}} {{.Config.Image}} {{.HostConfig.AutoRemove}}'

# 🖥 看容器内进程
docker top autoware_sim
docker exec autoware_sim ps -eo pid,ppid,user,stat,cmd --sort=-%cpu | head -15

# 🖥 资源占用
docker stats --no-stream

# 🖥 日志
docker logs --tail 100 autoware_sim
docker logs -f autoware_sim           # 跟随

# 🖥 进容器（日常最常用）
docker exec -it -u 1000 autoware_sim bash     # 当 aw 用户
docker exec -it autoware_sim bash             # 当 root

# 🖥 后台执行（不进交互）
docker exec -d -u 1000 autoware_sim bash -lc '<命令>'

# 🖥 拷文件
docker cp autoware_sim:/tmp/foo.log ./foo.log
```

### 1.3 三条铁律

| 铁律 | 原因 |
|---|---|
| **永远不要 `docker stop autoware_sim`** | 容器是 `--rm`，停了就删除 → tmux、临时安装全没 |
| **停栈只用 `pkill -INT -f "keyboard_demo.launch"`** | 只杀进程，保留容器 |
| **进容器写文件用 `-u 1000`** | root 写的文件在宿主机变成 root 所有，IDE 改不了 |

> 如果已经用 root 写脏了：`docker exec -u 0 autoware_sim chown -R 1000:1000 /home/aw/ws`

### 1.4 路径映射

```
宿主机                                 容器内
/home/wayne/.cache/awtest/ws      ↔    /home/aw/ws        （源码 + build + install）
/home/wayne/.cache/awtest/ws/.config ↔  /home/aw/.config 被 XDG_CONFIG_HOME 指向（RViz 布局）
/home/wayne/.cache/awtest/cyclonedds-wlan.xml ↔ /cyclonedds.xml（DDS 配置）
```

**改了宿主机 `ws/src` 下的代码，容器内立即可见**；但 C++ 必须重新编译。

---

## 2. tmux 操作细节

### 2.1 为什么用 tmux

| 问题 | tmux 解决方式 |
|---|---|
| 关掉终端，launch 就没了 | 会话在容器内，detach 后继续跑 |
| 键盘节点需要 TTY | tmux window 是真实 PTY，`isatty()` 为真 |
| 要同时看日志和按键 | 两个 window：0 看栈、1 按键 |

### 2.2 本项目的标准布局

```
tmux 会话 aw
├── window 0  "autoware"  → ros2 launch keyboard_demo.launch.py ...（前台，看日志）
└── window 1  "keyboard"  → ros2 run keyboard_speed_controller ...（前台，按键）
```

### 2.3 进入 / 恢复

```bash
# 🖥 第一步：从宿主机进容器（必须 -u 1000，且这个终端本身不要已在 tmux 里）
docker exec -it -u 1000 autoware_sim bash

# 🐳 第二步：恢复会话
tmux attach -t aw
```

#### 先判断：我现在在不在 tmux 里？

```bash
echo $TMUX        # 有输出 = 已经在 tmux 里；空 = 不在
tmux ls           # 看会话列表，aw 存在就不用再建
```

| 当前状态 | 正确做法 |
|---|---|
| 不在 tmux 里 | `tmux attach -t aw` |
| **已在 tmux 里** | 直接 `Ctrl+B 0` / `Ctrl+B 1` 切窗口，**不要再 attach** |
| 会话不存在 | 按 §4.1 新建 |

#### 常见报错

| 报错 | 含义 | 解决 |
|---|---|---|
| `duplicate session: aw` | 会话 `aw` **已经存在** | 不要 `new-session`，直接 `tmux attach -t aw` |
| `no sessions` | 会话不存在（容器重建过/`kill-session` 过） | 按 §4.1 新建 |
| `sessions should be nested with care, unset $TMUX to force` | **你已经在一个 tmux 里**，正在嵌套 attach | 用 `Ctrl+B 0/1` 切窗口即可；确需强制嵌套才 `unset TMUX && tmux attach -t aw` |
| `error connecting to /tmp/tmux-0/...` | 用了 root 进容器（root 看不到 aw 的 socket） | 加 `-u 1000` |

#### 为什么“明明刚进容器，却说我在 tmux 里”？

常见原因：**你在宿主机的 tmux 里执行了 `docker exec -it ... bash`**。`docker exec` 默认继承调用者的环境变量，`$TMUX` 被带进容器，于是容器里的 shell 也“以为”自己在 tmux 会话中。

解决：从**宿主机普通终端**（不在 tmux 里）执行 `docker exec`；或进容器后 `unset TMUX`。

> 快速记忆：**`duplicate session` = 会话已存在；`nested` = 你已经在里面。** 两者都说明“不用再建/再进”，直接用 `Ctrl+B 0/1` 或 `Ctrl+B d` 即可。

### 2.4 快捷键（前缀键默认 `Ctrl+B`）

**用法：按住 Ctrl 按 B，松开，再按下一个键。**

| 快捷键 | 作用 |
|---|---|
| `Ctrl+B` `0` | 切到 window 0（Autoware） |
| `Ctrl+B` `1` | 切到 window 1（键盘） |
| `Ctrl+B` `n` / `p` | 下一个 / 上一个窗口 |
| `Ctrl+B` `d` | **detach**（离开但会话继续跑） |
| `Ctrl+B` `c` | 新建窗口 |
| `Ctrl+B` `,` | 重命名当前窗口 |
| `Ctrl+B` `w` | 窗口列表（方向键选择） |
| `Ctrl+B` `[` | **进入滚动模式**（看历史日志） |
| `Ctrl+B` `%` | 左右分屏 |
| `Ctrl+B` `"` | 上下分屏 |
| `Ctrl+B` `方向键` | 在分屏间切换 |
| `Ctrl+B` `x` | 关闭当前分屏/窗口（需确认 y） |

### 2.5 看历史日志（最常用）

```
Ctrl+B [        → 进入 copy mode
PageUp/PageDown → 翻页
↑ ↓             → 逐行
q               → 退出 copy mode
```

### 2.6 命令形式（可脚本化）

```bash
# 🐳 列出会话/窗口
tmux ls
tmux list-windows -t aw

# 🐳 向窗口发命令（自动化）
tmux send-keys -t aw:0 "ros2 topic list" Enter

# 🐳 抓取窗口当前内容（远程排查用）
tmux capture-pane -t aw:0 -p | tail -30

# 🐳 新建标准会话
tmux new-session -d -s aw -n autoware
tmux new-window -t aw -n keyboard

# 🐳 杀会话（等于杀掉里面所有进程）
tmux kill-session -t aw
```

### 2.7 注意事项

- **每个 window 是独立 shell**，source 不会跨 window 继承 → 新 window 必须重新 source（见 §3.1）
- 在 tmux 里 `Ctrl+C` 只中断当前前台进程，不会退出 tmux
- 键盘节点**必须在 window 1 前台运行**，在后台跑收不到按键

---

## 3. source 与 colcon

### 3.1 source 顺序（必须按这个顺序）

```bash
# 🐳 autoware_sim 或 aw_dev
source /opt/ros/jazzy/setup.bash                       # ① ROS 2 基础
source /opt/autoware/setup.bash                        # ② Autoware 预编译包
source /home/aw/ws/autoware/install/setup.bash         # ③ 我们自己编的包（覆盖 ②）
```

| 顺序 | 作用 |
|---|---|
| ① 最底层，提供 `ros2` 命令本身 |
| ② 提供 `/opt/autoware` 下约 200 个包 |
| ③ 提供 `keyboard_speed_controller`，同名包以 ③ 为准 |

**验证是否 source 成功**：

```bash
which ros2                                            # /opt/ros/jazzy/bin/ros2
ros2 pkg prefix keyboard_speed_controller             # /home/aw/ws/autoware/install/keyboard_speed_controller
echo $AMENT_PREFIX_PATH | tr ':' '\n' | tail -3
```

### 3.2 常见 source 问题

| 现象 | 原因 | 解决 |
|---|---|---|
| `ros2: command not found` | 没 source ① | 重新 source |
| `Package 'xxx' not found` | 没 source ②/③，或包没编译 | 按顺序 source；确认 install 下有该包 |
| `message type invalid`（echo 报错） | 终端没 source ②，或 daemon 缓存旧索引 | source 后 `ros2 daemon stop && ros2 daemon start` |
| `source install/setup.bash` 报一堆 GPU 包 not found | 宿主机无 CUDA，8 个 GPU 包空 share | **无害**，忽略 |
| 改了代码但运行还是老行为 | 没重编，或节点没重启 | colcon build + 重启节点（§3.4） |

### 3.3 colcon 编译

```bash
# 🐳 aw_dev（有编译链）
cd /home/aw/ws/autoware
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
source install/setup.bash

# 只编键盘包（日常最快）
colcon build --symlink-install --packages-select keyboard_speed_controller

# Debug 版（要 gdb 时）
colcon build --symlink-install --packages-select keyboard_speed_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug

# 看详细编译输出（排查编译错误）
colcon build --symlink-install --packages-select keyboard_speed_controller \
  --event-handlers console_direct+
```

| 参数 | 作用 |
|---|---|
| `--symlink-install` | install 里放 symlink，**launch / rviz / yaml 改完不用重编** |
| `--packages-select` | 只编指定包，避免全量（全量很慢） |
| `--cmake-args -DCMAKE_BUILD_TYPE=Debug` | 带调试符号，gdb 用 |
| `--parallel-workers N` | 限制并行度（内存不足时设 2–4） |

### 3.4 编译后必须重启节点

**C++ 改动的生效链**：

```
改 .cpp → colcon build → install 下二进制更新
                              ↓
                     重启节点进程（不是重启容器！）
                              ↓
                      新代码生效
```

```bash
# 🐳 只重启键盘节点
pkill -f keyboard_speed_controller_node
ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args \
  -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2
```

> launch / rviz / yaml 因 `--symlink-install` **不需要重编**，但 launch 需要重启才读新文件。

### 3.5 编译常见错误

| 错误 | 原因 | 解决 |
|---|---|---|
| `Could not find a package configuration file provided by "xxx"` | 依赖包没 source | 按 §3.1 顺序 source 后重编 |
| `Permission denied` 写 build/install | 之前 root 编译过 | `docker exec -u 0 chown -R 1000:1000 /home/aw/ws` |
| `fatal error: xxx.hpp: No such file` | package.xml / CMakeLists 缺 depend | 补 `<depend>` + `find_package` |
| `Killed` / 编译中途退出 | 内存不足（OOM） | `--parallel-workers 2` |
| 链接错误 `undefined reference` | 库没链接 | CMakeLists 补 `target_link_libraries` |

---

## 4. 启动 / 停止 / 重启

### 4.1 标准启动（tmux 两窗口）

```bash
# 🐳 autoware_sim
tmux new-session -d -s aw -n autoware
tmux new-window -t aw -n keyboard

# window 0：仿真栈 + RViz
tmux send-keys -t aw:0 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:0 "source /home/aw/ws/autoware/install/setup.bash" Enter
tmux send-keys -t aw:0 "ros2 launch keyboard_speed_controller keyboard_demo.launch.py map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit" Enter

# window 1：键盘节点（等栈起来 60 秒后再执行）
tmux send-keys -t aw:1 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:1 "source /home/aw/ws/autoware/install/setup.bash" Enter
tmux send-keys -t aw:1 "ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2" Enter

# 进入会话
tmux attach -t aw
```

### 4.2 停止

**`pkill launch` 不会停键盘节点**——键盘节点是 `ros2 run` 独立起的（为了拿真 TTY），不属于 launch 的子进程树。完整停止要两条：

```bash
# 🖥 1) 停 launch（连带 110 个 ROS 节点 + RViz）
docker exec -u 0 autoware_sim pkill -INT -f "keyboard_demo.launch"

# 🖥 2) 停键盘节点（它独立于 launch）
docker exec -u 0 autoware_sim pkill -f keyboard_speed_controller_node

# 🖥 3) 若残留单独起的 rviz2
docker exec -u 0 autoware_sim pkill -9 -f "rviz2 -d"

# 🖥 4) 确认（忽略 defunct 僵尸）
docker exec autoware_sim bash -lc 'pgrep -af "keyboard_demo.launch|rviz2 -d|keyboard_speed_controller_node" | grep -v defunct || echo "已全部停止"'
```

**各进程的归属**：

| 进程 | 谁起的 | `pkill launch` 是否停它 |
|---|---|---|
| launch + ROS 节点 + RViz | `ros2 launch` | ✅ 作为子进程一起退出 |
| **键盘节点** | `ros2 run`（tmux window 1） | ❌ **不会**，需单独 pkill |
| ros2 daemon | 自动常驻 | ❌ 不应杀（杀了会自动重启） |

**关于 `[rviz2] <defunct>` 僵尸进程**：

RViz 已退出但未被回收，因为容器内 PID 1 是 `sleep infinity`，不像正常 init 会 `wait()` 子进程。僵尸**只占 PID 表一项，不占 CPU/内存，无害**，容器重建后自然消失，不需要也无法用 `pkill` 清掉。

### 4.3 重启（先确认要重启哪一层）

“重启”有四种粒度，**本节只做第 ② 种**：

| 粒度 | 操作 | 影响 | 场景 |
|---|---|---|---|
| ① 重启节点 | `pkill -f keyboard_speed_controller_node` + `ros2 run ...` | 只影响该节点 | 改了节点代码/参数 |
| ② **重启栈（本节）** | `pkill -INT -f keyboard_demo.launch` + 重新 launch | 所有 ROS 进程 + RViz，**容器不动** | 改 launch / 配置 |
| ③ 重启容器 | `docker stop` + `docker run`（`--rm` 下 stop 即删） | tmux 会话、容器内 `/tmp`、临时安装全丢 | 换镜像、容器异常 |
| ④ 重启 Docker 服务 | `sudo systemctl restart docker` | **所有容器全停**（含 aw_dev） | 极少用，daemon 故障时 |

**② 重启栈的完整流程**

#### 方式 A：宿主机一条条执行（推荐，可重复）

```bash
# ── 步骤 1：停（launch + 键盘节点）──
docker exec -u 0 autoware_sim bash -lc '
  pkill -INT -f "keyboard_demo.launch"
  pkill -f keyboard_speed_controller_node
'
sleep 20
docker exec autoware_sim bash -lc 'pgrep -af "keyboard_demo.launch|keyboard_speed_controller_node" | grep -v defunct || echo "已停干净"'

# ── 步骤 2：确保 tmux 会话存在，并往 window 0 发启动命令 ──
docker exec autoware_sim bash -lc 'su aw -c "tmux has-session -t aw 2>/dev/null || (tmux new-session -d -s aw -n autoware && tmux new-window -t aw -n keyboard)"'
docker exec autoware_sim bash -lc 'su aw -c "tmux send-keys -t aw:0 \"source /opt/autoware/setup.bash && source /home/aw/ws/autoware/install/setup.bash && ros2 launch keyboard_speed_controller keyboard_demo.launch.py map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit\" Enter"'

# ── 步骤 3：等 60 秒初始化 ──
sleep 60

# ── 步骤 4：往 window 1 发键盘节点命令 ──
docker exec autoware_sim bash -lc 'su aw -c "tmux send-keys -t aw:1 \"source /opt/autoware/setup.bash && source /home/aw/ws/autoware/install/setup.bash && ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2\" Enter"'

# ── 步骤 5：健康检查（§4.4）──
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash; ros2 node list | wc -l'
docker exec autoware_sim bash -lc 'source /opt/autoware/setup.bash; ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once'
```

重启后还要重新设起点/终点/档位/模式（§4.5）。

#### 方式 B：手动在 tmux 里操作

```bash
# 🖥 进容器
docker exec -it -u 1000 autoware_sim bash
# 🐳 恢复会话（没有则先按 §4.1 新建）
tmux attach -t aw
```

```
Ctrl+B 0   → 在 window 0 敲：
source /opt/autoware/setup.bash && source /home/aw/ws/autoware/install/setup.bash
ros2 launch keyboard_speed_controller keyboard_demo.launch.py map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit

（等 60 秒）

Ctrl+B 1   → 在 window 1 敲：
source /opt/autoware/setup.bash && source /home/aw/ws/autoware/install/setup.bash
ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2
```

#### 三种“起”的区别

| 起什么 | 命令 | 用于 |
|---|---|---|
| 起栈 | `ros2 launch ... keyboard_demo.launch.py` | 完整仿真（必须） |
| 起键盘节点 | `ros2 run ... keyboard_speed_controller_node` | 栈起来 60 秒后 |
| 起 RViz | 见 §5.7 | launch 没带 RViz 或单独重启时 |

> - **重启容器**（③）见 §11.5 / §11.6。`autoware_sim` 是 `--rm`，`docker stop` 会直接删除，必须重新 `docker run`；tmux 会话会丢（custom 镜像里 tmux 程序还在，只是没有会话）。
> - **重启 Docker 服务**（④）会连 `aw_dev` 一起停，编译环境中断，非必要不要用。
> - 只改了 `.rviz` 文件 → 用 §5.7 单独重启 RViz，比重启栈更轻。

### 4.4 栈健康检查（六项）

```bash
# 🐳
pgrep -af "keyboard_demo.launch" | wc -l          # 1
ros2 node list | wc -l                            # ~111（200+ = 重复栈）
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once   # False
ros2 topic echo /system/emergency/hazard_status --once | grep "^  emergency:"  # false
ros2 topic echo /api/operation_mode/state --once | grep "^mode:"          # 1 或 2
pgrep -af keyboard_speed_controller_node | wc -l  # 1
```

### 4.5 设起点 / 终点 / 档位 / 模式（顺序铁律）

```
起点 → 终点（routing=2）→ gear DRIVE → AUTONOMOUS
```

```bash
# 起点
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"
sleep 3
# 终点
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
"{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}}"
sleep 6
ros2 topic echo /api/routing/state --once | grep state    # 2

# 档位（必须命令行）
ros2 topic pub --once /control/command/gear_cmd autoware_vehicle_msgs/msg/GearCommand "{command: 2}"
sleep 2
# 模式
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode
```

> **顺序反了会被 gate 锁回 PARK**，详见 §8.1。

---

## 5. RViz 使用细节

## 只重启 RViz（不动仿真栈）

### 方式 1：宿主机一条命令（最快）

```
# 🖥 杀掉旧 RViz
docker exec -u 0 autoware_sim pkill -x rviz2

# 🖥 重新起（后台，带 DISPLAY 和 XDG）
docker exec -d -u 1000 autoware_sim bash -lc '
  export DISPLAY=:0
  export XDG_CONFIG_HOME=/home/aw/ws/.config
  source /opt/autoware/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz \
    > /tmp/rviz.log 2>&1'

```

### 方式 2：容器内交互

```
# 🖥 进容器
docker exec -it -u 1000 autoware_sim bash

# 🐳 杀旧进程
pkill -x rviz2
sleep 2

# 🐳 起新的
export DISPLAY=:0
export XDG_CONFIG_HOME=/home/aw/ws/.config
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz &

```

## 三个必须注意的点

| 点                            | 说明                                  |
| :--------------------------- | :---------------------------------- |
| **`XDG_CONFIG_HOME` 不能漏**    | 漏了布局会写回容器内 `~/.config`，重建即丢         |
| **launch 起的 RViz 被杀后不会自动回来** | launch 没有 respawn；其余节点继续跑，用上面命令单独补起 |
| **不要 `pkill -f rviz`**       | 会误杀其他含 rviz 字样的进程，用 `-x rviz2` 精确匹配 |

## 验证

```
# 🐳 进程在不在
pgrep -af "rviz2 -d"

# 🐳 日志有没有加载错误
grep -iE "failed to load|does not exist|could not connect" /tmp/rviz.log || echo "无错误"

# 🐳 是否订阅了关键话题（数应 ≥1，包含 rviz）
ros2 topic info /planning/trajectory | grep "Subscription count"

```

> 改的是 `.rviz` 文件（`--symlink-install` 下 install 指向 src），重启 RViz 就会读新配置；改的是 launch 文件才需要重启整个栈。

### 5.1 界面分区

```
┌─────────────────────────────────────────────────────────┐
│ 菜单栏：File / Panels / Help                            │
├────────────────┤────────────────────────────────────────┤
│ 左侧停靠区      │                                        │
│  Displays      │            3D 视图                     │
│  Views         │      （地图 / 车 / 轨迹 / 车道线）       │
│  OperationMode │                                        │
│  Route         │                                        │
│  AutowareState │                                        │
├────────────────┴────────────────────────────────────────┤
│ 状态栏：Fixed Frame / fps                                │
└─────────────────────────────────────────────────────────┘
```

### 5.2 五个面板

| 面板 | 功能 | 对应命令行 |
|---|---|---|
| **Displays** | 所有显示层开关、话题、属性 | — |
| **Views** | 视角（TopDownOrtho / ThirdPerson）、Scale | — |
| **OperationMode** | 点按钮切模式，显示当前模式 | `change_to_autonomous` / `change_to_stop` |
| **Route** | 清路线 / 设路线 / 自动清除 | `clear_route` |
| **AutowareState** | 车辆/路线/模式状态总览 | `/api/.../state` |

### 5.3 工具栏（顶部）

| 工具 | 作用 |
|---|---|
| Interact | 默认，拖动视角 |
| Move Camera | 平移视角 |
| Measure | 两点测距 |
| **2D Pose Estimate** | 设初始位姿（发 `/initialpose`） |
| **2D Goal Pose** | 设终点（发 `/planning/mission_planning/goal`） |

### 5.4 显示层清单

| 显示 | 看什么 | 话题 |
|---|---|---|
| Grid | 网格 | — |
| TF | 坐标变换 | `/tf` |
| PointCloudMap | 点云地图（最吃性能） | `/map/pointcloud_map` |
| Lanelet2VectorMap | 车道线 | `/map/vector_map_marker` |
| VehicleModel | 车模型 | `robot_description` |
| CurrentPose | 当前位置箭头 | `/simulation/debug/localization/.../pose_with_covariance` |
| RouteArea | 全局路线 | `/planning/mission_planning/route_marker` |
| GoalPose | 终点标记 | `/planning/mission_planning/echo_back_goal_pose` |
| Trajectory | 规划轨迹 | `/planning/trajectory` |
| SteeringAngle | ❌ RViz2 不渲染 | `/vehicle/status/steering_status` |
| VelocityHistory | ❌ 同上 | — |
| ConsoleMeter | ❌ 同上 | — |

### 5.5 常用操作

| 操作 | RViz | 命令行 |
|---|---|---|
| 设起点 | 工具栏 **2D Pose Estimate** → 地图上点+拖方向 | `/initialpose` |
| 设终点 | 工具栏 **2D Goal Pose** → 地图上点+拖方向 | `/planning/mission_planning/goal` |
| 切自动驾驶 | OperationMode 面板点 **AUTONOMOUS** | `change_to_autonomous` |
| 切停车 | OperationMode 面板点 **STOP** | `change_to_stop` |
| 清路线 | Route 面板点 **Clear** | `/api/routing/clear_route` |
| 视角复位 | Views 面板改 Scale / 或菜单 | — |
| 关某层 | Displays 里取消勾选 | — |

### 5.6 保存布局（容器重建不丢）

RViz 的**面板布局**存在 Qt QSettings，**不在 `.rviz` 文件里**。本项目已把 `XDG_CONFIG_HOME` 指到 bind mount：

```
容器内：/home/aw/ws/.config/rviz2/rviz2.conf
宿主机：~/.cache/awtest/ws/.config/rviz2/rviz2.conf    ← 持久
```

#### 步骤 1：找到分隔条

左侧停靠区从上到下是 5 个面板，**相邻两个面板的交界线**就是分隔条：

```
┌──────────────────────────┐
│  Displays                │
│   ├ Global Options       │
│   ├ Grid / TF            │
│   ├ PointCloudMap ...    │
│   └ SteeringAngle ...    │
├──────────────────────────┤ ← 分隔条 A（Displays / Views）
│  Views                   │
├──────────────────────────┤ ← 分隔条 B（Views / OperationMode）
│  OperationMode           │
├──────────────────────────┤ ← 分隔条 C
│  Route                   │
├──────────────────────────┤ ← 分隔条 D
│  AutowareState           │
└──────────────────────────┘
```

**怎么确认找到了**：鼠标悬停在交界线上，光标变成 **上下双箭头 ↕**，按住左键上下拖动。

#### 步骤 2：按需拖动

| 面板 | 拖哪条 | 建议效果 |
|---|---|---|
| **Displays** | 分隔条 A **往下拖** | 能看到 8–12 个显示项，少滚动 |
| Views | 分隔条 B 往上拖 | 留 3–4 行即可 |
| OperationMode | 分隔条 C 往上拖 | 露出 AUTO/STOP/LOCAL/REMOTE + Enable |
| Route | 分隔条 D 往上拖 | 露出 clear/set/change 两组按钮 |
| **AutowareState** | 分隔条 D 往上拖 | 露出 4 个模式按钮，不被裁切 |

> 面板被压扁找不到时，把相邻分隔条往回拖即可，不会丢面板。

#### 步骤 3：正常关闭（关键）

| 关闭方式 | 保存布局 |
|---|---|
| 点窗口 **×** | ✅ |
| 菜单 `File → Quit` | ✅ |
| 终端 `Ctrl+C`（前台运行时） | ✅ |
| `kill -9` / `pkill -9 rviz2` | ❌ **丢失** |

> launch 起的 RViz 关掉后**不会自动重启**，其余节点继续跑；重开见 §5.7。

#### 步骤 4：确认写入

```bash
# 🐳 autoware_sim
ls -la /home/aw/ws/.config/rviz2/rviz2.conf
grep -A3 "Dock" /home/aw/ws/.config/rviz2/rviz2.conf | head -10
```

#### 步骤 5：重开验证

```bash
# 🐳 用 §5.7 的命令重启 RViz，检查面板高度是否与拖动后一致
```

#### 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `rviz2.conf` 没生成 | 用了 `kill -9` | 重新拖一次，用 × 正常关闭 |
| 文件有但布局没恢复 | 启动没设 `XDG_CONFIG_HOME` | 见 §5.7 |
| 文件属主是 root | 没用 `-u 1000` 起 RViz | `docker exec -u 0 chown -R 1000:1000 /home/aw/ws/.config` |
| 想重置布局 | 配置损坏 | `rm /home/aw/ws/.config/rviz2/rviz2.conf` 后重开 |

### 5.7 单独重启 RViz（不动仿真栈）

改完 `.rviz` 配置后只需重启 RViz，不用重启整个栈。

**一条命令版（宿主机）**：

```bash
# 🖥 停
docker exec -u 0 autoware_sim pkill -x rviz2

# 🖥 起（后台）
docker exec -d -u 1000 autoware_sim bash -lc '
  export DISPLAY=:0
  export XDG_CONFIG_HOME=/home/aw/ws/.config
  export XDG_RUNTIME_DIR=/tmp/runtime-aw
  source /opt/autoware/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  rviz2 -d /home/aw/ws/autoware/install/keyboard_speed_controller/share/keyboard_speed_controller/config/keyboard_demo.rviz \
    --ros-args -p wheel_radius:=0.383 -p wheel_width:=0.235 -p wheel_base:=2.79 \
      -p wheel_tread:=1.64 -p front_overhang:=1.0 -p rear_overhang:=1.1 \
      -p left_overhang:=0.128 -p right_overhang:=0.128 \
      -p vehicle_height:=2.5 -p max_steer_angle:=0.7 \
    > /tmp/rviz.log 2>&1'
```

**三个环境变量的作用**：

| 变量 | 漏了会怎样 |
|---|---|
| `DISPLAY=:0` | 窗口弹不出来 |
| `XDG_CONFIG_HOME` | 布局写回容器内，重建即丢 |
| `XDG_RUNTIME_DIR` | 报 `QStandardPaths: XDG_RUNTIME_DIR not set`（无害但烦） |

**车辆参数的作用**：不传会报 `Failed to get vehicle_info: wheel_radius must be initialized`，**车模型不显示**。launch 里已内置这些参数，手动起时需显式加。

**验证**：

```bash
# 🐳
pgrep -af "rviz2 -d"                                          # 进程存在
grep -iE "wheel_radius|failed to load|could not connect" /tmp/rviz.log || echo "无警告无错误"
ros2 topic info /planning/trajectory | grep "Subscription count"   # ≥1，包含 rviz
```

> 改 `.rviz` 文件：`--symlink-install` 下 install 指向 src，重启 RViz 即生效。
> 改 launch 文件：需要重启整个栈（§4.3）。

### 5.8 已知限制

| 现象 | 原因 |
|---|---|
| ConsoleMeter / SteeringAngle 看不到 | jsk OverlayObject 基于 Ogre1，RViz2 用 Ogre2，不渲染 |
| 想重置布局 | `rm /home/aw/ws/.config/rviz2/rviz2.conf` 后重开 |

### 5.9 重启 RViz / 重启栈后的状态确认与恢复

#### 5.9.1 先搞清楚：谁能改变状态

| 操作 | 影响 ROS 状态吗 |
|---|---|
| **重启 RViz**（关掉再开） | ❌ **完全不影响**，RViz 只是订阅显示 + 发命令 |
| 点 OperationMode 的 AUTONOMOUS / STOP | ✅ 改模式 |
| 点 OperationMode 的 **LOCAL / REMOTE** | ⚠️ 会触发 MRM，**绝对不要点** |
| 点 Route 面板 adapi 的 **Clear** | ✅ **会清掉路线**（routing→1），进而触发 emergency |
| 工具栏 2D Pose Estimate / 2D Goal Pose | ✅ 设起点 / 终点 |

所以“重启 RViz 后不能自动驾驶”，几乎都不是 RViz 的问题，而是：

- 之前误点了 **Route 面板的 adapi Clear** → 路线被清 → `routing=1` → adapi routing 诊断报 ERROR → emergency
- 或者 RViz 只是**如实显示**了当时的真实状态

#### 5.9.2 六项状态确认（每次重启后必做）

```bash
# 🐳 autoware_sim
ros2 topic echo /api/operation_mode/state --once | grep "^mode:"
ros2 topic echo /api/routing/state --once | grep "^state:"
ros2 topic echo /vehicle/status/gear_status --once --field report
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once
ros2 topic echo /system/emergency/hazard_status --once | grep -E "^  level|^  emergency:"
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity
```

#### 5.9.3 状态 → 处置对照（命令已编号，直接复制）

**命令块**：

```bash
# ① 设起点
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: 3875.445, y: 73844.168, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}, covariance: [0.0]}}"

# ② 设终点
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
"{header: {frame_id: map}, pose: {position: {x: 3903.214, y: 73790.981, z: 0.0}, orientation: {x: 0, y: 0, z: -0.5177, w: 0.8555}}}"

# ③ 档位 DRIVE
ros2 topic pub --once /control/command/gear_cmd autoware_vehicle_msgs/msg/GearCommand "{command: 2}"

# ④ 切自动驾驶
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode

# ⑤ 重启仿真栈（停掉后在 tmux window 0 重新执行 launch）
pkill -INT -f "keyboard_demo.launch"

# ⑥ 解除门控暂停（仅 level ≤ 2 有效；level 3 期间会被 hazard 覆盖）
ros2 service call /control/vehicle_cmd_gate/set_pause tier4_control_msgs/srv/SetPause "{is_paused: false}"
```

**对照表**：

| 看到 | 含义 | 处置 |
|---|---|---|
| `routing=1` | 没有路线 | **① + ②** |
| `routing=3` | 已到终点（ARRIVED） | **②**（设新终点）→ **④** |
| **`level=3` + `routing=1`** | **假锁死**：无路线导致 adapi 报 ERROR | **① + ②**，level 通常自动降为 1 |
| `level=3` + `routing=2` | 真锁死 | **⑤** |
| `gear=22` | PARK | **③**；若仍不变 → 查 `is_paused` |
| `is_paused=true` | 门控暂停 | `level≤2` → **⑥**；`level=3` → **⑤** |
| `mode=1` | STOP | **④**（前提：routing=2 且 gear=2） |
| `mode=2` + `velocity=0` | 切了但不动 | 走 §8.1 决策树 |

**典型完整恢复**：**① → ② →（等 routing=2）→ ③ → ④ → 验证**

> **实测结论**：重启栈或清路线后出现的 `level 3 + emergency true`，多数是**假锁死**——因为 `routing=1` 让 adapi routing 诊断报 ERROR。**设好起点终点后自动降为 `level 1 / emergency false`，不需要重启栈。**
>
> 反例：本次实测中先设路线，`level` 从 3 直接降到 1、`emergency` 变 false、`is_paused` 变 false，车恢复行驶。

#### 5.9.4 恢复顺序（铁律）

```
① 设起点（RViz 2D Pose Estimate 或 /initialpose）
② 设终点（RViz 2D Goal Pose 或 /planning/mission_planning/goal）
③ 确认 routing=2
④ 发 gear DRIVE（只能命令行）
⑤ change_to_autonomous（OperationMode 面板点 AUTONOMOUS 或服务）
⑥ 确认 level=1 / emergency=false / is_paused=false
⑦ 确认键盘节点在跑（tmux window 1）
```

#### 5.9.5 面板操作禁区

| 禁止 | 原因 |
|---|---|
| ❌ 点 OperationMode 的 **LOCAL / REMOTE** | 触发 MRM 锁死 |
| ❌ 随手点 Route 的 **adapi Clear** | 清路线 = 车停 + 触发 emergency；清完必须立刻重设起终点 |
| ❌ `routing=1` 时反复点 AUTONOMOUS | 返回 `The target mode is not available`，不会成功 |
| ✅ 只点 AUTONOMOUS / STOP | — |

> `set_pause false` 服务在 level 3 期间**无效**（会被 hazard 覆盖），不要指望用它解锁。

#### 5.9.6 键盘节点可能也需要重起

重启栈时，`ros2 run` 起的键盘节点可能一起消失。检查：

```bash
pgrep -f keyboard_speed_controller_node | wc -l    # 应为 1
```

为 0 时在 tmux window 1 重起：

```bash
ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args \
  -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2
```

---

## 6. 命令行观测

### 6.1 状态类

```bash
# 模式：1=STOP 2=AUTONOMOUS 3=LOCAL 4=REMOTE
ros2 topic echo /api/operation_mode/state --once

# 路线：1=UNSET 2=SET 3=ARRIVED 4=CHANGING
ros2 topic echo /api/routing/state --once

# 档位：22=PARK 2=DRIVE 20=REVERSE 1=NEUTRAL
ros2 topic echo /vehicle/status/gear_status --once --field report

# MRM：state 1=NORMAL 3=SUCCEEDED；behavior 1=NONE 2=COMFORTABLE_STOP 3=EMERGENCY_STOP
ros2 topic echo /api/fail_safe/mrm_state --once

# 危险状态（emergency 是否 true）
ros2 topic echo /system/emergency/hazard_status --once | grep -E "^  level|^  emergency:"
```

### 6.2 控制链

```bash
# 规划器给的控制指令
ros2 topic echo /control/trajectory_follower/control_cmd --once

# 门控是否暂停（True = 车一定不动）
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once

# 实际车速（m/s）
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity

# 前轮转角（rad，不是方向盘角度）
ros2 topic echo /vehicle/status/steering_status --once --field steering_tire_angle

# 档位命令（gate 是唯一 publisher）
ros2 topic info /control/command/gear_cmd -v
```

### 6.3 规划链

```bash
# 限速候选（谁在限制速度）
ros2 topic echo /planning/scenario_planning/max_velocity_candidates

# selector 最终输出
ros2 topic echo /planning/scenario_planning/max_velocity --once --field max_velocity

# 下游限速
ros2 topic echo /planning/scenario_planning/current_max_velocity --once

# 轨迹频率（应稳定 ~10Hz）
ros2 topic hz /planning/trajectory

# 全局路线
ros2 topic echo /api/routing/state --once
```

### 6.4 定位

```bash
# 车辆里程计（Odometry）
ros2 topic echo /localization/kinematic_state --once

# 仿真位姿（PoseWithCovarianceStamped，RViz CurrentPose 用这个）
ros2 topic echo /simulation/debug/localization/pose_estimator/pose_with_covariance --once

# 只看坐标
ros2 topic echo /localization/kinematic_state --once --field pose.pose.position
```

### 6.5 话题工具

```bash
ros2 topic list -t                                   # 所有话题 + 类型
ros2 topic info /xxx -v                              # pub/sub 数量、QoS、节点名
ros2 topic hz /xxx                                   # 频率
ros2 topic delay /xxx                                # 延迟
ros2 topic bw /xxx                                   # 带宽
ros2 topic echo /xxx --once                          # 一条
ros2 topic echo /xxx --field a.b.c --once            # 只取字段
ros2 topic pub --once /xxx <type> "{...}"            # 发一条
ros2 interface show <type>                           # 看消息结构
```

### 6.6 服务与参数

```bash
ros2 service list | grep /api                        # ADAPI 服务
ros2 service type /api/operation_mode/change_to_autonomous
ros2 interface show autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute

ros2 param list /keyboard_speed_controller
ros2 param get /keyboard_speed_controller max_speed
ros2 param set /keyboard_speed_controller max_speed 1.5   # 运行时改
```

### 6.7 节点与图

```bash
ros2 node list
ros2 node info /keyboard_speed_controller
rqt_graph                                   # 图形化 pub/sub 关系
ros2 doctor                                 # 环境体检
```

### 6.8 诊断

```bash
ros2 topic echo /diagnostics --once | head -60
ros2 topic echo /system/emergency/hazard_status --once | grep -B2 -A3 'level: "\\x02"'
```

### 6.9 日志

```bash
ls -lt ~/.ros/log | head                            # 最近运行目录
tail -f ~/.ros/log/latest/launch.log
```

---

## 7. 状态判读速查

### 7.1 正常行驶时的标准值

| 状态量 | 正常值 | 异常含义 |
|---|---|---|
| `operation_mode/state.mode` | **2** | 1=STOP（没切成功） |
| `routing/state.state` | **2** | 1=无路线 3=已到达 |
| `gear_status.report` | **2** | 22=PARK（不动） |
| `vehicle_cmd_gate/is_paused` | **false** | true=门控暂停 |
| `hazard_status.emergency` | **false** | true=锁死 |
| `hazard_status.level` | **1**（OK） | 2=WARN 3=ERROR |
| `velocity.longitudinal_velocity` | **> 0** | 0=不动 |
| `/planning/trajectory` 频率 | **~10 Hz** | 波动大→触发 WARN |
| 节点数 | **~111** | 200+=重复栈 |
| launch 进程 | **1** | 2+=重复栈 |

### 7.2 关键枚举值

| 枚举 | 值 |
|---|---|
| OperationMode | 1=STOP, 2=AUTONOMOUS, 3=LOCAL, 4=REMOTE |
| RoutingState | 1=UNSET, 2=SET, 3=ARRIVED, 4=CHANGING |
| GearCommand | 1=NEUTRAL, 2=DRIVE, 20=REVERSE, 22=PARK |
| MRM State | 1=NORMAL, 2=OPERATING, 3=SUCCEEDED |
| MRM Behavior | 1=NONE, 2=COMFORTABLE_STOP, 3=EMERGENCY_STOP |
| Hazard Level | 1=OK, 2=WARN, 3=ERROR |

---

## 8. 故障决策树

### 8.1 车不动

```
车不动
├─ routing = 1 且 level = 3 ?
│   └─ 是 → **假锁死**：先设起点 + 终点，level 通常自动降为 1（§5.9.3）
├─ routing = 3 ?
│   └─ 是 → 已到终点，设新终点后再切 AUTONOMOUS
├─ is_paused = True ?
│   ├─ 是 → emergency 锁死
│   │       ├─ hazard level 3 且 routing=2 → 只能重启栈
│   │       └─ hazard level 2 → 看是哪个 WARN（常见 topic_rate_check/trajectory）
│   │              → 降 RViz 负载（关点云、Frame Rate 10）→ 重启栈
│   └─ 否 → 继续
├─ gear = 22 ?
│   ├─ 是 → 发 gear_cmd {command: 2}
│   │        仍不变 → gate 在 pause，回到第一分支
│   └─ 否 → 继续
├─ mode = 1 ?
│   ├─ 是 → change_to_autonomous（先确认 routing=2、gear=2）
│   └─ 否 → 继续
├─ routing = 1 ?
│   ├─ 是 → 设起点 + 终点
│   └─ 否 → 继续
├─ trajectory 无输出 / 频率 0 ?
│   ├─ 是 → 终点坐标不在车道上，重新设终点
│   └─ 否 → 继续
└─ control_cmd.velocity = 0 ?
    ├─ 是 → 看 max_velocity 是否为 0（键盘按了 0 / MRM 输出 0）
    └─ 否 → 车应该动了，查仿真器 /vehicle/status
```

### 8.2 键盘没反应

```
键盘按键无效
├─ 节点在跑吗？ pgrep -af keyboard_speed_controller_node
│   ├─ 0 个 → 起节点（必须前台、有 TTY）
│   ├─ 2 个+ → 重复，杀到只剩 1 个
│   └─ 1 个 → 继续
├─ 在 tmux window 1 里按键吗？
│   ├─ 否 → Ctrl+B 1 切过去
│   └─ 是 → 继续
├─ candidates 有 keyboard 的 sender 吗？
│   └─ 否 → 话题/QoS 错（应为 max_velocity_candidates + TRANSIENT_LOCAL）
└─ selector 输出是否等于 keyboard target？
    ├─ 否 → 被规划限速压住了（取最小值），正常
    └─ 是 → 看 is_paused / gear / mode
```

### 8.3 RViz 异常

```
RViz 不对
├─ 窗口没弹 → DISPLAY / xhost / XDG 问题（§5）
├─ 节点数 200+ → 重复栈
├─ 看不到轨迹 → Displays 里 Trajectory 没开 / 没设终点
├─ 看不到车 → VehicleModel 的 vehicle_info 参数缺失（手动起 rviz 时要传）
└─ HUD 看不到 → 已知限制，用命令行
```

### 8.4 编译失败

```
colcon build 失败
├─ 找不到包 → 按 §3.1 顺序 source
├─ 权限拒绝 → chown -R 1000:1000 /home/aw/ws
├─ OOM Killed → --parallel-workers 2
└─ 头文件缺失 → package.xml 补 depend + CMakeLists find_package
```

---

## 9. 键盘节点专项

### 9.1 参数

| 参数 | 默认 | 建议 | 说明 |
|---|---|---|---|
| `mode` | `limit` | `limit` / `override` | 限速 / 直接改写 |
| `initial_speed` | 3.0 | **1.0** | 起步速度 |
| `max_speed` | 10.0 | **2.0** | 键盘上限（防冲出车道） |
| `min_speed` | 0.0 | 0.0 | 下限 |
| `speed_step` | 0.5 | **0.2** | 每次按键步长 |
| `publish_rate` | 10.0 | 10.0 | 发布频率 |

### 9.2 按键

| 键 | 作用 |
|---|---|
| `w` | +speed_step |
| `s` | -speed_step |
| `0` | 目标速度归零 |
| `空格` | 切换 keyboard_mode（键盘接管 / 交还规划） |
| `q` | 退出节点 |

### 9.3 话题

| 话题 | 方向 | 类型 | QoS |
|---|---|---|---|
| `/planning/scenario_planning/max_velocity_candidates` | 发 | VelocityLimit | **TRANSIENT_LOCAL** |
| `/keyboard_speed/target_speed` | 发/订阅 | Float64 | — |
| `/keyboard_speed/enable` | 订阅 | Bool | — |
| `/keyboard_speed/status` | 发 | String(JSON) | — |
| `/control/trajectory_follower/control_cmd` | 订阅（override） | Control | — |
| `/control/command/control_cmd` | 发（override） | Control | — |

### 9.4 观测

```bash
# 节点状态（JSON）
ros2 topic echo /keyboard_speed/status --once

# 当前 candidates 里的键盘项
ros2 topic echo /planning/scenario_planning/max_velocity_candidates 2>/dev/null \
  | grep -E "^max_velocity:|^sender:" | paste - - | grep keyboard

# 键盘目标
ros2 topic echo /keyboard_speed/target_speed --once
```

---

## 10. 命令卡片

### 10.1 日常五条

```bash
pkill -INT -f "keyboard_demo.launch"                     # 停栈
ros2 node list | wc -l                                   # 健康检查
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity
tmux attach -t aw                                        # 回会话
```

### 10.2 状态六连

```bash
ros2 topic echo /api/operation_mode/state --once | grep "^mode:"
ros2 topic echo /api/routing/state --once | grep state
ros2 topic echo /vehicle/status/gear_status --once --field report
ros2 topic echo /control/vehicle_cmd_gate/is_paused --field data --once
ros2 topic echo /system/emergency/hazard_status --once | grep "^  emergency:"
ros2 topic echo /vehicle/status/velocity_status --once --field longitudinal_velocity
```

### 10.3 一键恢复

```bash
# 🐳 栈已启动的前提下
bash /home/aw/ws/demo_reset.sh
```

### 10.4 文件位置

| 内容 | 路径 |
|---|---|
| 节点源码 | `src/local/keyboard_speed_controller/src/keyboard_speed_controller_node.cpp` |
| launch | `src/local/keyboard_speed_controller/launch/keyboard_demo.launch.py` |
| RViz 配置 | `src/local/keyboard_speed_controller/config/keyboard_demo.rviz` |
| 一键脚本 | `ws/demo_reset.sh` |
| RViz 布局 | `ws/.config/rviz2/rviz2.conf` |
| 地图 | `/home/aw/autoware_data/maps/sample-map-planning` |

---

## 11. 环境退出与重建

### 11.1 三种“退出”，级别完全不同

| 级别 | 操作 | 保留 | 丢失 |
|---|---|---|---|
| **L1 离开 tmux** | `Ctrl+B d` | 栈继续跑 | 无 |
| **L2 停仿真栈** | `pkill` launch | 容器、tmux、编译产物 | 所有 ROS 进程 |
| **L3 销毁容器** | `docker stop`（`--rm` 直接删） | 镜像、bind mount（源码 / install / RViz 布局） | tmux 会话、apt 临时安装、`/tmp` 日志 |

> 日常调试用 L1/L2 就够；只有换镜像、彻底清理环境才用 L3。

### 11.2 退出仿真（保留容器）

```bash
# 🐳 1) 停栈和键盘节点
pkill -INT -f "keyboard_demo.launch"
pkill -f keyboard_speed_controller_node
sleep 20

# 🐳 2) 确认清空
pgrep -af "keyboard_demo.launch" || echo "launch 已停"
pgrep -af "rviz2 -d" || echo "rviz 已停"
pgrep -af "keyboard_speed_controller_node" || echo "键盘节点已停"

# 🐳 3) 清理 tmux 会话（可选）
tmux kill-session -t aw

# 🖥 4) 退出容器 shell
exit
```

> 只 `exit` 不杀进程的话，tmux 里的栈会继续跑（这是 tmux 的意义）。要停必须先 pkill。

### 11.3 编译节点并重新验证（aw_dev）

```bash
# 🖥 进编译容器
docker exec -it -u 1000 aw_dev bash

# 🐳 source 三层
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
cd /home/aw/ws/autoware
source install/setup.bash

# 🐳 编译（只编键盘包）
colcon build --symlink-install --packages-select keyboard_speed_controller \
  --event-handlers console_direct+

# 🐳 确认产物更新
ls -l install/keyboard_speed_controller/lib/keyboard_speed_controller/keyboard_speed_controller_node

# 🖥 退出
exit
```

**验证编译是否生效**（在 sim 容器里）：

```bash
# 🖥
docker exec -it -u 1000 autoware_sim bash
# 🐳
source /opt/autoware/setup.bash
source /home/aw/ws/autoware/install/setup.bash
ros2 pkg prefix keyboard_speed_controller
strings $(ros2 pkg prefix keyboard_speed_controller)/lib/keyboard_speed_controller/keyboard_speed_controller_node | grep -c max_velocity_candidates
```

### 11.4 重新构建仿真（从零起栈）

```bash
# 🖥 确认容器在跑
docker ps --filter name=autoware_sim --format '{{.Names}} {{.Status}}'

# 🖥 进容器
docker exec -it -u 1000 autoware_sim bash

# 🐳 起 tmux 两窗口
tmux new-session -d -s aw -n autoware
tmux new-window -t aw -n keyboard

# 🐳 window 0：仿真栈
tmux send-keys -t aw:0 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:0 "source /home/aw/ws/autoware/install/setup.bash" Enter
tmux send-keys -t aw:0 "ros2 launch keyboard_speed_controller keyboard_demo.launch.py map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit" Enter

# 🐳 等 60 秒后 window 1：键盘节点
tmux send-keys -t aw:1 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:1 "source /home/aw/ws/autoware/install/setup.bash" Enter
tmux send-keys -t aw:1 "ros2 run keyboard_speed_controller keyboard_speed_controller_node --ros-args -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2" Enter

# 🐳 进入会话
tmux attach -t aw
```

之后按 §4.4 六项健康检查 → §4.5 设起点终点 / gear / 模式。

### 11.5 彻底退出 Docker 并确认清理干净

```bash
# 🖥 1) 停容器（autoware_sim 是 --rm，stop 即删除）
docker stop autoware_sim

# 🖥 2) aw_dev 不是 --rm，停完还需删除
docker stop aw_dev
docker rm aw_dev

# 🖥 3) 确认容器已无残留
docker ps -a --filter name=autoware_sim --filter name=aw_dev
# 应无输出

# 🖥 4) 确认宿主机无残留 ROS 进程
pgrep -af "ros2|rviz2|_ros2_daemon|fastrtps|cyclonedds" | grep -v pgrep || echo "无残留进程"

# 🖥 5) 清理 DDS 共享内存（异常退出后偶有残留）
ls /dev/shm | grep -iE "fastrtps|cyclonedds|sem\." || echo "无 DDS 共享内存"
rm -f /dev/shm/fastrtps_* /dev/shm/cyclonedds_* 2>/dev/null

# 🖥 6) 确认资源占用归零
docker stats --no-stream          # 无容器输出

# 🖥 7) 可选：清理悬空镜像和停止的容器
docker system df                  # 先看占用
docker system prune -f            # 谨慎：会删所有停止的容器、悬空镜像

# 🖥 8) 确认镜像仍在（bind mount 数据也仍在）
docker images | grep -E "autoware-sim:custom|universe"
ls -d /home/wayne/.cache/awtest/ws/autoware/install/keyboard_speed_controller
```

**退出后什么一定还在**：

| 内容 | 位置 | 是否保留 |
|---|---|---|
| 编译产物 / 源码 | bind mount `~/.cache/awtest/ws` | ✅ |
| RViz 布局 | `~/.cache/awtest/ws/.config/rviz2` | ✅ |
| 自定义镜像（含 tmux） | Docker 镜像库 | ✅ |
| tmux 会话 / 容器内 `/tmp` 日志 | 容器可写层 | ❌ |
| 容器内临时 `apt install`（未 commit 的） | 容器可写层 | ❌ |

### 11.6 重建环境（容器删除后重来）

```bash
# 🖥 用 custom 镜像重建（完整参数见 §0.3，这里是最小版）
docker run -d --rm --name autoware_sim \
  --network host \
  --entrypoint bash \
  -e DISPLAY=$DISPLAY \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  autoware-sim:custom -lc 'sleep infinity'

# 🖥 X11 授权（每次登录桌面后需要一次）
xhost +LOCAL:

# 🖥 确认起来
docker ps --filter name=autoware_sim --format '{{.Names}} {{.Status}}'
```

> `XDG_CONFIG_HOME` 由 launch 内部设置（§5.6），不需要在 `docker run` 里传。
>
> 重建后 tmux 已有（custom 镜像固化），直接进容器起栈（§11.4）。

### 11.7 退出前 / 退出后检查清单

| 时机 | 检查 | 命令 |
|---|---|---|
| 退出前 | 栈已停 | `pgrep -af "keyboard_demo.launch"` 无输出 |
| 退出前 | 键盘节点已停 | `pgrep -af keyboard_speed_controller_node` 无输出 |
| 退出前 | 重要 bag 已存到 bind mount | `ls /home/aw/ws/bags/` |
| 退出后 | 无容器残留 | `docker ps -a` |
| 退出后 | 无 ROS 进程 | `pgrep -af ros2` |
| 退出后 | 无 DDS 共享内存 | `ls /dev/shm \| grep -i fastrtps` |
| 退出后 | 数据仍在 | `ls ~/.cache/awtest/ws/autoware/install/keyboard_speed_controller` |

---

## 附：与其他文档的关系

| 文档 | 用途 |
|---|---|
| 《Autoware_键盘控速_调试手册_v2.md》 | L1–L4 分级验证流程（首次搭建/验收） |
| **本文档** | L4 之后的日常操作与故障排查（日常调试） |
| 《Autoware_RViz配置与修复记录.md》 | RViz 配置项细节与历史修复 |
| 《Autoware_节点开发教程_键盘控速.md》 | 节点代码结构、参数、编译接入 |
