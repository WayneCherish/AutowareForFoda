# RTK Nav 面板按钮操作与验收（附属文档）

> 日期：2026-12-10
> 适用范围：`rtk_simulation.rviz` 中的 RTK Nav 面板。
> 主流程、命令行接口和完整验收见 [rtk_stage4_manual.md](rtk_stage4_manual.md)；本文只讲按钮。
> 面板可见文本固定为英文，本文用英文按钮名 + 中文说明。

## 1. 前提

按钮只是命令行接口的图形入口，以下条件不满足时，按钮点击也可能“看起来没反应”：

1. 只启动了一个 `ros2 launch rtk_demos rtk_nav.launch.xml` 实例（`ros2 node list | sort | uniq -d` 无输出）。
2. 已设置初始位姿，`ros2 topic echo /localization/initialization_state --once` 为 `state: 3`。
3. 已切到 `AUTONOMOUS`（`/api/operation_mode/state` 的 `mode: 2`）。

面板每 1 秒刷新一次 `/rtk_nav/status`，按钮灰/亮、闸机颜色都来自该消息。

> 任意状态无法恢复运动时，直接看 §9；`Recover to start` 是兜底入口。

## 2. 面板布局

从上到下：

```
┌──────────────────────────────────────────┐
│ 状态框（JSON，多行自动换行）              │
│ map / map_file / index / s / start / end │
│ started / paused / goal_reached / ...    │
├──────────────────────────────────────────┤
│ speed 0.00 m/s  steer 0.0 deg  gear D  mode AUTO │
├──────────────────────────────────────────┤
│ Speed limit:  - [ 3.0 m/s ] + [ Auto ]   │
├───────────────────┬──────────────────────┤
│ Start navigation  │ Reset                │
├───────────────────┼──────────────────────┤
│ Pause / Resume    │ Next round           │
├───────────────────┼──────────────────────┤
│ Start: [  0 ] Set │ End: [1000000] Set   │
├───────────┬───────┴──────────────────────┤
│ Map: [Debug (500 m straight) ▾] Apply map│
├──────────────────────────────────────────┤
│ Fit route / reset view                   │
├──────────────────────────────────────────┤
│ Recover to start                         │
├───────────────────┬──────────────────────┤
│ Open left gate    │ Open right gate      │
└───────────────────┴──────────────────────┘
```

## 3. 按钮逐个说明

| 按钮 | 何时可点 | 点击后发生什么 | 成功判据 |
|---|---|---|---|
| `Start navigation` | 未运行且未到终点 | 调 `/rtk_nav/start`；自动解除暂停；若起点是停车位，临时恢复 1 m/s 出车位；随后自动请求 `AUTONOMOUS`（失败会在 1.5 s 后重试一次） | `started:true`、`paused:false`，车辆状态行 `mode AUTO`，车辆起步 |
| `Reset` | 非运行中 | 调 `/rtk_nav/reset`：清进度、清闸机、终点恢复地图末尾，**不移动车辆** | `index:0`、`start:0`、`end:地图末索引`、`started:false`、`goal_reached:false` |
| `Pause` / `Resume` | `started:true` 且未到终点 | 同一按钮切换文本，调 `/rtk_nav/set_pause` | 暂停后轨迹全零速、车辆停稳；按钮文本同步变化 |
| `Next round` | 非运行中（含已到终点） | 调 `/rtk_nav/next_round`：清进度和闸机、起终点恢复全图、把车辆放回当前地图起点、保持暂停 | 车辆回到 `(3875,73836)` 附近；`index:0`、`paused:true`；再点 `Start navigation` 开始下一轮 |
| `Start:` 输入 + `Set` | 非运行中 | 发布 `/rtk_nav/set_start`（waypoint index，不传送车辆） | 状态框 `start` 变为输入值；`index` 同步 |
| `End:` 输入 + `Set` | 非运行中 | 发布 `/rtk_nav/set_end`；超出范围会被钳制到 `[start, 地图末索引]` | 调试图最大 `15873`，完整图最大 `33705` |
| `Map:` 下拉 + `Apply map` | 非运行中 | 下拉框由 `/rtk_nav/map_list` 自动填充，只列出通过加载校验的 YAML；`Apply map` 发布该文件的完整路径，随后自动清空本轮状态并把车辆放回新图起点 | `map_file`、`end` 变化；约 1.2 s 后自动 `Fit route`，车辆在新图起点保持暂停 |
| `Fit route / reset view` | 始终可用 | 按 `map_file` 恢复正 Scale（调试 `0.8`、完整 `0.22`）、`Angle=0`、全路线中心 | 倒置画面立即转正，文字恢复正向 |
| `Recover to start` | 始终可用 | 依次：暂停 → 切 STOP → 清进度/闸机 → 车辆放回当前地图起点 → 保持暂停；失败会自动补一次 | `index:0`、`paused:true`、`speed 0`、`mode STOP`；再点 `Start navigation` 即恢复运动 |
| `Open left gate` | 仅 `gates.left=waiting` | 发布 `/gate/open`，内容 `left` | 按钮变绿并禁用；车辆继续 |
| `Open right gate` | 仅 `gates.right=waiting` | 发布 `/gate/open`，内容 `right` | 按钮变绿并禁用；车辆继续 |
| `-` / `+` | 始终可用（需先启动键盘节点） | 目标速度 ±0.5 m/s（范围 0~10），发布 `/keyboard_speed/target_speed`，并自动切到键盘控速 | 标签由 `auto` 变为 `3.0 m/s` 等；`Auto` 按钮变可用 |
| `Auto` | 标签为具体速度时可用 | 发布 `/keyboard_speed/enable=false`，取消外部限速 | 标签变回 `auto`，`Auto` 按钮置灰 |

运行中（`started:true`、`paused:false`、`goal_reached:false`）以下控件置灰：`Start/End` 输入与 `Set`、`Reset`、`Next round`、`Map` 下拉、`Apply map`。后端也会拒绝，所以绕过面板发命令同样无效。`Recover to start` 在任何状态下都可点。

### 3.1 切换地图的准确顺序（重点）

先只看两个字段判断能不能切：

| 状态 | 能否直接切 |
|---|---|
| `started:true`、`paused:false` | **不能**，先点 `Pause` |
| `started:false` 或 `paused:true` | 可以 |
| `goal_reached:true` | 可以，不需要先 `Next round` |

RViz 五步：

1. 运行中点 `Pause`，等到 `paused:true`、`speed 0.00`（已暂停或已到终点可跳过）。
2. 在 `Map:` 下拉框选择目标地图。列表只显示通过校验的 YAML，鼠标悬停可看名称、waypoint 数和总长。选中后不会被 1 Hz 状态刷新拉回，可以从容点击 `Apply map`；若 3 秒内未 Apply，会自动退回实际地图。
3. 点 `Apply map`。
4. 等 1~2 秒，确认状态框 `map_file` 和 `end` 已变化（调试图 `15873`、完整图 `33705`）。视图会自动 fit；若没有，再点 `Fit route / reset view`。
5. 点 `Start navigation` 开始新一轮。此时 `started` 从 `false` 变为 `true`，再次启动会请求 AUTONOMOUS。

常见误区：

- **不需要先 `Reset` 或 `Next round`**：`Apply map` 内部已经清进度、清闸机、起终点恢复新图全图，并把车辆放回新图起点。
- **不需要先切 STOP**：`Pause` 就够了；STOP 只是操作模式，切图看的是导航是否处于运行态。
- 切图成功后是 `started:false`、`paused:true`，下一步是 `Start navigation`，不是 `Resume`。
- 运行中 `Apply map` 是灰色的；即使绕过面板发 `/rtk_nav/load_map`，后端也会拒绝。
- 切图失败（YAML 路径或格式错误）不会破坏当前地图，状态仍显示旧 `map_file`，节点日志记录 `load_map failed`。

命令行等价顺序：

```bash
# 1) 运行中先暂停
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true}"

# 2) 切图，必须是安装目录里的完整路径
ros2 topic pub --once /rtk_nav/load_map std_msgs/msg/String \
  "{data: /home/aw/ws/autoware/install/rtk_demos/share/rtk_demos/maps/demo_waypoints.yaml}"

# 3) 确认 map_file / end
ros2 topic echo /rtk_nav/status --once --field data

# 4) 开始（命令行 Start 不会自动切 AUTONOMOUS，需要单独调用）
ros2 service call /rtk_nav/start std_srvs/srv/Trigger
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
```

### 3.2 地图列表如何生成

`rtk_waypoint_follower` 启动时和每次切图成功后，会扫描当前地图所在目录的所有 `*.yaml`，逐个调用 `rtk_map::load_map` 做可用性检测，并把结果发布到 `/rtk_nav/map_list`（Transient Local）：

```bash
ros2 topic echo /rtk_nav/map_list --once --field data
```

返回示例：

```json
{"dir":".../rtk_demos/maps","maps":[
  {"file":"demo_waypoints.yaml","path":".../demo_waypoints.yaml","valid":true,"name":"rtk_demo_3km","waypoints":33706,"length":6740.89,"bounds":[2202.62,73663.9,4532.86,73847]},
  {"file":"demo_waypoints_debug.yaml","path":".../demo_waypoints_debug.yaml","valid":true,"name":"rtk_demo_debug","waypoints":15874,"length":3174.41,"bounds":[3865,73663.9,4532.86,73847]},
  {"file":"example_waypoints.yaml","path":".../example_waypoints.yaml","valid":true,"name":"stage2_example","waypoints":221,"length":44,"bounds":[0,0,36,8]}
]}
```

- 只有 `valid:true` 的地图会进入下拉框；`valid:false` 的条目保留 `error` 字段，供命令行排查。
- `bounds` 是该地图的 `[min_x, min_y, max_x, max_y]`，面板据此计算 `Fit route` 的 Scale 和中心，任意新增地图也能一屏显示；无 `bounds` 时回退到两张 demo 图的固定参数。
- 扫描目录是当前加载地图的父目录。从 `maps/` 目录启动时，新增 YAML 放在同一目录即可。
- 新增 YAML 后，列表不会实时监听：重启 launch，或先切到任一已有地图（切图成功会重新扫描）即可刷新。
- `example_waypoints.yaml` 是早期示例（44 m），会出现在列表里，可用于快速验证切图，不是演示路线。

### 3.3 到终点后点哪个

到终点时 `goal_reached:true`，此时点 `Start navigation` 会被后端拒绝（提示“已到达终点，请先 reset”）。正确做法是点 **`Next round`**，它会清状态并把车放回起点，再点 `Start navigation`。

不要用 `Reset` 代替 `Next round`：Reset 不传送车辆，后续 Start 会从车辆当前实际位置继续找进度，容易表现为“车在原地不动”或进度跳变。

## 4. 推荐按钮巡检顺序

按下面顺序点一遍即可覆盖全部按钮，用时约 5 分钟（调试地图）：

1. `Fit route / reset view`：确认全路线正向显示。
2. `Start navigation`：确认 `started:true`，车辆起步。
3. `Pause`：确认车辆停稳、状态 `paused:true`，同时起终点和切图控件恢复可用。
4. `Start:` 输入 `6400` → `Set`；`End:` 输入 `6560` → `Set`：确认状态框数值变化。
5. 向 `/initialpose` 连发 `(4016.768360, 73670.143201)` 附近的位姿（左闸机前），或直接让车辆从当前位置继续。
6. `Resume`：车辆驶向左闸机。
7. 接近左闸机时 `Open left gate` 应变红；点击后变绿。
8. 到 `index=6560` 后 `goal_reached:true`。
9. `Next round`：确认车辆回到 `(3875,73836)`，闸机按钮恢复灰色。
10. `Map:` 选 `demo_waypoints.yaml` → `Apply map`：确认 `end:33705`，视图自动切到完整图。
11. `Map:` 选 `demo_waypoints_debug.yaml` → `Apply map`：确认 `end:15873`，视图自动切回调试图。
12. `Start navigation`：开始新地图本轮。

### 4.2 测键盘限速按钮

先确认 `+`/`-` 能自动拉起节点（第一次点击后 `ros2 node list | grep keyboard_speed_control` 应出现该节点），然后：

1. 点 `+`：标签应从 `auto` 变为 `3.5 m/s`，`Auto` 按钮变为可用。
2. 再点 `+`、`-`：目标速度每次变化 0.5 m/s，到 `0.0 m/s` 时不再继续减。
3. 点 `Auto`：标签回到 `auto`，`Auto` 按钮置灰。
4. 车辆行驶中执行上述操作，确认限速生效；标准验收前保持 `auto`。

### 4.3 单独测倒置恢复

1. 在 RViz 视图中用滚轮持续放大/缩小，直到 `Views → Current View → Scale` 变成负数，画面和文字倒置。
2. 点击 `Fit route / reset view`。
3. 期望：Scale 变为当前地图正数、Angle 变 0，画面和文字立即恢复正向，无需重启 RViz。

## 5. 闸机按钮颜色

| 颜色 | 状态 | 可点击 | 触发条件 |
|---|---|---|---|
| 灰色（默认样式） | `idle` | 否 | 未开始，或尚未进入确认范围 |
| 红色 `#d32f2f` | `waiting` | 是 | 已开始，且距闸机零点在 `-4 m ~ +30 m` 内，且未放行 |
| 绿色 `#2e7d32` | `open` | 否 | 已收到该闸机放行命令 |

`Next round`、`Reset`、`Apply map` 后闸机回到灰色。

## 6. 状态框字段

| 字段 | 含义 |
|---|---|
| `map` / `map_file` | 地图名 / YAML 文件名 |
| `index` / `s` | 当前 waypoint 索引 / 累计里程 |
| `start` / `end` | 本轮起点 / 终点索引 |
| `started` | 是否已 Start |
| `paused` | 是否暂停 |
| `goal_reached` | 是否已到终点 |
| `segment` / `reverse` | 当前段 / 是否倒车段 |
| `opened_gates` | 已放行闸机列表 |
| `gates.left/right` | `idle` / `waiting` / `open` |

运行状态统一按 `started && !paused && !goal_reached` 判断。

## 7. 按钮无反应排查

| 现象 | 检查 |
|---|---|
| 状态框一直 `waiting for status...` | follower 未启动、或因异常退出；看 launch 日志和 `ros2 node list` |
| 点击后状态框显示 `... service is not ready` | 服务未就绪，通常是 follower 未启动；等待 1~2 秒或检查节点 |
| 按钮点击无变化且是灰色 | 当前处于运行中保护，先 `Pause` |
| `Start` 返回失败 | 已 `goal_reached`，改用 `Next round` |
| 车辆不动但 `started:true` | 初始位姿未设置、未 AUTONOMOUS，按主手册 §5.2/§5.4 |
| 闸机按钮一直是灰色 | 未进入 `-4 m ~ +30 m` 确认范围，或已经放行 |
| 面板出现两份状态互相跳变 | 存在重复 launch/follower，按主手册 §9.1 清理 |

## 8. 键盘限速：面板按钮与终端

### 8.1 为什么不能用按钮弹出终端

键盘控速节点 `keyboard_speed_control` 的原始按键需要 stdin TTY，而 `autoware_sim` 容器内没有安装任何终端模拟器（`xterm`、`gnome-terminal`、`konsole` 等均不存在）。RViz 按钮即使调用 `QProcess`，容器里也没有可执行的终端程序来承载 TTY，所以**目前不能一键弹出键盘终端**。

替代方案已实现为面板内的 `Speed limit` 行：不依赖终端和 TTY，直接调用该节点的话题接口，效果等同于按 `w/s/空格`。

### 8.2 使用面板按钮控速

**不需要预先启动键盘节点。** 第一次点击 `+` 或 `-` 时，面板会在后台自动执行：

```bash
ros2 run keyboard_speed_control keyboard_speed_node \
  --ros-args -p enable_keyboard_stdin:=false
```

具体行为：

- 启动前先检查 `/keyboard_speed_control` 是否已存在；已存在（例如你手动跑过）则直接复用，不会产生重名节点。
- 节点启动约需 1 s，面板会在 1.8 s 后补发一次目标速度和使能，避免首次点击丢消息。
- 该进程是 RViz 的子进程：关闭 RViz 时键盘节点一起退出；需要重新点 `+`/`-` 才会再次拉起。
- 节点输出被丢弃，避免污染 RViz 终端；需要看日志时用 §8.3 的终端方式手动启动。

操作：

1. 第一次点击 `+`：标签从 `auto` 变为 `3.5 m/s`，后台启动节点并进入键盘控速。
2. 继续 `+` / `-`：每次 ±0.5 m/s，范围 0~10 m/s。
3. 点击 `Auto`：恢复规划速度，标签变回 `auto`；键盘节点保持运行，便于再次调速。
4. 需要立即停车时，连点 `-` 到 `0.0 m/s`，或直接 `Pause`。

验证节点是否被拉起：

```bash
ros2 node list | grep keyboard_speed_control
ros2 topic echo /keyboard_speed/target_speed --once
```

限制：

- `limit` 模式下，RTK follower 直接订阅 `/planning/scenario_planning/max_velocity` 并夹紧轨迹速度，所以面板控速对 RTK 路线立即生效；实测目标 0.5 m/s 时车速 0.507 m/s，切 `Auto` 后释放。<br>该模式只能降速，不能超过路线规划速度；想超过需切 `override` 模式并改 `vehicle_cmd_gate` 输入，仅限台架调试。
- 面板标签是本地状态，不读节点回报；若同时用终端按键改过速度，面板显示可能不同步，点击 `+`/`-`/`Auto` 会重新对齐。
- 若后台启动失败（例如 `ros2` 不在 RViz 继承的环境里），按钮仍会发布话题但不会生效；用上面的 `node list` 检查，必要时按 §8.3 手动启动。
- 键盘限速只是调试观察手段，不参与标准验收；验收前点击 `Auto` 或按终端空格切回自动。

### 8.3 仍想用终端按键

🖥 宿主机：

```bash
docker exec -it -u aw autoware_sim bash -lc '
source /opt/ros/jazzy/setup.bash &&
source /opt/autoware/setup.bash &&
source /home/aw/ws/autoware/install/setup.bash &&
ros2 run keyboard_speed_control keyboard_speed_node'
```

按键：`w/s` 每次 ±0.5 m/s，空格切换键盘/自动，`0` 立即停车，`r` 复位，`q` 退出。注意不要与面板按钮同时操作同一目标速度。

## 9. 任意状态恢复到初始状态

### 9.1 初始状态定义

车辆位于当前地图起点，速度 0，`index:0`、`start:0`、`end:地图末索引`、`started:false`、`paused:true`、`goal_reached:false`、闸机 `idle`，操作模式 `STOP`。

### 9.2 一键 Recover

1. 点击 `Recover to start`。
2. 等待约 2 秒：车辆回到起点，状态行出现 `paused:true`、`mode STOP`、`speed 0.00`。
3. 点击 `Start navigation`：自动解除暂停并请求 `AUTONOMOUS`，车辆重新起步。

命令行等价流程（顺序不能反）：

```bash
ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true}"
ros2 service call /api/operation_mode/change_to_stop \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
sleep 2
ros2 service call /rtk_nav/next_round std_srvs/srv/Trigger

# 先 Start 产生轨迹，再切 AUTONOMOUS
ros2 service call /rtk_nav/start std_srvs/srv/Trigger
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode
```

**顺序为什么不能反**：`AUTONOMOUS` 要求已收到 `/planning/trajectory`。未 Start 时 RTK follower 不发布轨迹，先切模式会返回
`The target mode is not available`，随后再 Start 也不会自动补切。

### 9.3 常见状态与恢复动作

| 当前状态 | 恢复动作 |
|---|---|
| 正常行驶 | `Pause`（继续本轮）或 `Recover to start`（回到初始） |
| 暂停中 | `Resume` 继续；或 `Recover to start` 回起点 |
| `goal_reached:true` | `Next round` 或 `Recover to start`，再 `Start` |
| `mode STOP`、车辆不动 | 直接 `Start navigation`（会自动切 AUTONOMOUS） |
| `mode AUTO`、`paused:true`、`speed 0` | `Start navigation` |
| 车辆实际位置与 `start` 索引不一致 | `Recover to start`（会传送车辆并重发 `/initialpose`） |
| 初始位姿丢失（`initialization_state != 3`） | `Recover to start` 重发位姿；仍失败见 §9.4 |
| 重复 `/rviz` 节点 | 杀掉旧 RViz 进程，见 §9.5 |
| 重复 launch / follower | 停掉多余实例，见主手册 §9.1 |
| follower 不在、按钮提示 `service is not ready` | 重启 launch（主手册 §5.1） |
| 键盘限速把速度压到 0 | 点 `Auto`，或停止键盘节点 |

### 9.4 不能靠按钮恢复的操作（必须命令行/重启）

| 操作 | 后果 | 恢复方式 |
|---|---|---|
| 停止或关闭 `ros2 launch rtk_demos` | 所有服务消失，面板按钮全部无效 | 按主手册 §5.1 重启 launch；RViz 可保留 |
| 同时运行两个 launch/follower | 状态互相覆盖，Recover 可能刚成功又被另一个实例改回 | 主手册 §9.1 `kill -INT` 多余实例 |
| 停止 `autoware_sim` 容器 | 话题、服务全部消失 | 重新启动容器与 launch |
| 残留旧 RViz 进程（`/rviz` 重名） | 诊断报 duplicated node，可能使 `AUTONOMOUS` 不可用 | 按 §9.5 杀掉旧进程，只留一个 |
| 把 `vehicle_cmd_gate` 输入改为 `/keyboard/merged_control_cmd` 后键盘节点退出 | 控制链断开，车辆不动 | 恢复 gate 配置或重开容器；面板无法修复 |
| 手动删除 RViz 的 `FullRoute` / `KeyPoints` Display | 节点只缓存一份，不会自动重发 | 在 RViz 中重新 Add by topic |
| 修改地图 YAML 后未重编译 `rtk_demos` | `load_map` 读安装目录，仍是旧地图 | 重新 `colcon build --packages-select rtk_demos` |
| 故障时反复点 `Start`/`Reset` | 状态更混乱，不解决 STOP 或重复实例问题 | 先按本节判断，再执行对应恢复 |

`load_map` 路径或 YAML 错误不会破坏当前地图：节点记录 `load_map failed` 并保留旧图，修正路径后重试即可。

### 9.5 清理重复 RViz

🖥 宿主机：

```bash
docker exec -u aw autoware_sim bash -lc 'pgrep -af rviz2'
```

确认旧 PID 后逐个结束（不要用 `pkill -f rviz2`，会连同执行命令的 shell 一起杀掉）：

```bash
docker exec -u aw autoware_sim bash -lc 'kill <旧PID>'
```

只保留一个 `rviz2` 进程，等待约 10 秒让 DDS 图更新，再确认：

```bash
docker exec -u aw autoware_sim bash -lc '
source /opt/ros/jazzy/setup.bash && source /opt/autoware/setup.bash &&
source /home/aw/ws/autoware/install/setup.bash &&
ros2 node list | grep -c "^/rviz$"'
```

期望输出 `1`。**注意：在宿主机停止 `docker exec` 前台进程，不保证杀掉容器内的 `rviz2` 子进程**，这是本次出现重复节点的直接原因。
