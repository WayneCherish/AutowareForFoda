# RTK-Waypoint 导航系统 开发计划

> 目标：屏蔽激光雷达点云 / SLAM 建图定位，改用 **RTK-cm 级定位**；
> 新增**自定义 waypoint 地图**（采集 / 编辑关键点位 / GPS→XY / 20cm 均匀插值），
> 实现**全局轨迹行进 + RViz 交互（暂停、任意点启动）**，并制作一张 **demo 地图**端到端验证。
>
> 技术路线：**自研轻量 waypoint 导航**，替换 Autoware 的「定位 + 地图 + 规划」三层，
> 复用其「控制 + 门控 + 仿真」层。
>
> 建议分支：`feature/rtk-navigation`（独立于 keyboard / data_replay / web-viz）。

---

## 1. 背景与目标

现有 demo（`keyboard_demo.launch.py`）基于 `planning_simulator` + lanelet2 地图，
定位由仿真 ground truth 提供，规划由 `behavior_path_planner`（依赖 lanelet2）完成。

本需求要换成一条**不依赖激光点云高精地图**的路线：

| 层 | 原方案 | 新方案 |
|---|---|---|
| 定位 | NDT（点云匹配）/ 仿真 ground truth | **RTK-cm 级**（仿真=ground truth+噪声；实车=NMEA→gnss_poser） |
| 地图 | lanelet2（`.osm`）+ 点云地图 | **自定义 YAML waypoint 地图** |
| 规划 | behavior_path_planner | **自研 waypoint 跟随 + 站点/闸机逻辑** |
| 控制 | pure_pursuit / mpc | **复用不变** |
| 门控 | vehicle_cmd_gate | **复用不变** |
| 仿真 | simple_planning_simulator | **复用不变** |
| 交互 | RViz 标准工具 | **自定义 RViz 面板（暂停 / 设起点 / 闸机开门）** |

---

### 1.1 为什么自研 waypoint（而非直接上 lanelet2）

| 原因 | 说明 |
|---|---|
| 需求天然匹配 | 「采集地图、编辑关键点位、GPS→XY、20cm 插值、RViz 按钮」都是 waypoint 思路，lanelet2 没有对应概念 |
| 制作成本低 | lanelet2 需要带**车道拓扑 + 交通规则**的高精地图（`.osm`），制作/学习成本高；waypoint 只需折线 + 点位 |
| 场景适配 | 园区 / 场站 / 港口等路线相对固定、结构化程度低的场景，waypoint 已足够 |
| 业务逻辑易定制 | 站点停靠、闸机等待、汇入、倒车等业务规则，在 waypoint 上直接挂 POI 即可，不必改 behavior_path_planner |
| 依赖解耦 | 不依赖 behavior_path_planner 对 lanelet2 拓扑质量的强约束，调试链路短 |
| 渐进式 | 先把 RTK + waypoint 跑通验证，后续按需再升级（见 §1.2） |

### 1.2 后续转 lanelet2 的可行性

**结论：可行，且大部分工作可复用。** 关键在于**接口抽象**——只要 `map_loader` 与规划输出保持「`/planning/trajectory` + `pose`」这一契约不变，换地图/规划时下游零改动。

| 层 | 转 lanelet2 后是否复用 |
|---|---|
| 定位（RTK / gnss_poser） | ✅ 完全复用，**不必回到 NDT** |
| 控制（pure_pursuit / mpc） | ✅ 完全复用 |
| 门控 / 仿真 / 车辆模型 | ✅ 完全复用 |
| RViz 交互（暂停/设起点/闸机） | ✅ 大部分复用（改挂到 behavior 接口） |
| 地图 | ❌ 需重做为 lanelet2 `.osm` |
| 规划 | ❌ waypoint_follower → behavior_path_planner |

**迁移时需要补的工作**：

1. 用 JOSM 或自研工具把 waypoint 路径 + lane 段 + POI 转成 lanelet2 `.osm`（含车道拓扑、交规元素）。
   - waypoint 的 20cm centerline 可直接作为 lanelet 中心线参考；POI 映射为 regulatory element。
2. 规划切换到 `behavior_path_planner`，接入 mission_planning。
3. 地图/定位坐标系保持一致（都走 `map` 帧 + 同一投影原点）。

**为降低迁移成本，当前开发遵守两条抽象约定**：

- `rtk_map` 对外只暴露「waypoint 数组 + POI 查询」，不暴露内部 YAML 细节，便于日后换成 lanelet2 loader。
- `rtk_planner` 输出标准 `autoware_planning_msgs/Trajectory`，与 behavior_path_planner 输出同型，下游无感。

**主要风险**：lanelet2 地图制作是最大工作量；behavior_path_planner 对地图拓扑质量敏感，需充分验证。

---

## 2. 系统架构

```
        RTK 接收机（实车）                simple_planning_simulator（仿真）
              │ NMEA/NavSatFix                     │ ground truth pose
              ▼                                    ▼
   nmea_navsat_driver ──► autoware_gnss_poser   rtk_sim_pose（加噪声）
              │                                    │
              └──────────► rtk_pose_node ◄─────────┘
                            │  /localization/pose (map 帧, cm 级)
                            ▼
   map.yaml ──► map_loader ──► waypoint 数组（20cm 等距）
                            │
                            ▼
                   waypoint_follower（速度规划 + 站点/闸机暂停）
                            │  /planning/trajectory
                            ▼
              Autoware control（pure_pursuit / mpc）
                            │  /control/.../control_cmd
                            ▼
                   vehicle_cmd_gate ──► simple_planning_simulator（仿真执行）

   RViz 自定义面板 ──► /rtk_nav/set_pause、/rtk_nav/set_start、/gate/open
```

---

## 3. 模块划分（新包）

| 包 | 职责 | 语言 |
|---|---|---|
| `rtk_map` | 地图格式、加载、GPS→XY、20cm 插值、POI 查询 | C++（核心）+ Python（工具） |
| `rtk_localization` | RTK 定位：仿真噪声 pose / 实车 gnss_poser 接入 | C++ |
| `rtk_planner` | waypoint→trajectory、速度规划、站点/闸机暂停 | C++ |
| `rtk_rviz_plugin` | RViz 面板：暂停/继续、设起点、闸机开门 | C++（rviz plugin） |
| `rtk_demos` | demo 地图生成脚本、launch、RViz 配置 | Python/XML |

---

## 4. 地图数据格式（map.yaml）

```yaml
format_version: "1.0"
name: demo_station

projection:
  type: enu                  # enu（小范围近似）| utm（精确，用 pyproj）
  origin:                    # 投影原点：所有局部 x,y 相对此点
    latitude: 31.230400
    longitude: 121.473700
    altitude: 4.0

# 关键点位（POI）
pois:
  - id: parking_start
    type: parking            # 见下方 POI 类型枚举
    frame: geo               # geo=经纬度 | local=xy
    latitude: 31.230400
    longitude: 121.473700
    yaw_deg: 90.0            # 车头朝向（ENU：0=东, 90=北）
    note: "起始停车位，垂直主道"
  - id: merge_begin_out
    type: merge_start
    frame: local
    x: 12.0
    y: 3.0
    yaw_deg: 0.0
  - id: gate_left_in
    type: gate_wait
    frame: local
    x: 3050.0
    y: -8.0
    yaw_deg: 0.0
    gate_id: left            # 关联闸机，等待 /gate/open {id:left}

# 路径段（原始稀疏点，采集或编辑得到）
segments:
  - id: egress_parking       # 停车位 → 中间车道
    direction: forward       # forward | reverse（倒车段）
    speed_limit_mps: 1.0
    frame: local
    points:                  # 稀疏原始点
      - {x: 0.0, y: 0.0}
      - {x: 0.0, y: 6.0}
      - {x: 6.0, y: 9.0}
  - id: merge_to_right
    direction: forward
    speed_limit_mps: 2.0
    frame: local
    points:
      - {x: 6.0, y: 9.0}
      - {x: 20.0, y: 9.0}
      - {x: 30.0, y: 3.0}    # 右汇入右侧行车道
  # ... 后续段见 §7 demo 地图拆解
```

### POI 类型枚举

| type | 含义 | 行为 |
|---|---|---|
| `parking` | 停车位 | 终点可倒车入位 |
| `standby` | 机位等待 | 停靠等待 |
| `gate_wait` | 闸机等待 | 速度 0，等 `/gate/open` |
| `merge_start` | 汇入开始点 | 触发汇入行为 |
| `merge_end` | 汇入终点 | 汇入完成 |
| `charging` | 充电位 | 停靠 |
| `intersection` | 路口 | 减速/确认 |
| `reserve1`~`reserve5` | 预留 | 自定义 |

### 插值后的 waypoint（运行时生成，不写回 yaml）

```
waypoint = { x, y, z, yaw, speed, s(累计弧长), segment_id, poi_ref(可选) }
间隔 = 0.20 m
```

---

## 5. GPS → XY 投影

| 范围 | 方法 | 公式/库 |
|---|---|---|
| 小范围（<10km，demo 适用） | 近似 ENU | `x=(lon-lon0)*cos(lat0)*111320`；`y=(lat-lat0)*110540`；`z=alt-alt0` |
| 大范围/高精度 | UTM | `pyproj.Transformer`（WGS84→UTM 带） |

demo 3km 用近似 ENU 即可；实车建议 UTM（用 `autoware_geo_pose_projector` 或 pyproj）。
**约定**：局部坐标系 `map`，x=东、y=北、z=上，yaw=atan2 顺时针从东起算。

---

## 6. 20cm 均匀插值算法

```
输入：稀疏原始点列 P0..Pn（XY）
1. 计算累计弧长 s_i = Σ|Pi-Pi-1|
2. 目标间距 d=0.20m，总点数 N = floor(s_total/d)+1
3. 对每个目标弧长 s=k*d：
   - 定位所在段（二分查找）
   - 位置：段内线性插值（或三次样条，更平滑）
4. yaw_k = atan2(y_{k+1}-y_k, x_{k+1}-x_k)（前向差分）
5. speed_k = 所属 segment 的 speed_limit（POI 处按规则置 0）
输出：等距 waypoint 数组
```

验证：相邻点距离 ∈ [0.19, 0.21]m；yaw 连续无跳变（除 segment 交界处）。

---

## 7. Demo 地图拆解（参数化生成）

> 用 `rtk_demos/scripts/gen_demo_map.py` 参数化生成，各段长度/半径可调。

| # | 段 | 内容 | 长度/参数 | 关键 POI |
|---|---|---|---|---|
| 1 | 出车位 | 停车位(垂直主道)→中间车道 | ~10m | parking_start, merge_begin_out |
| 2 | 中间车道稳定 | 沿中间超车道直行 | ~20m | — |
| 3 | 右汇入 | 中间车道→右侧行车道 | ~15m | merge_end_out |
| 4 | 主道 3km | 直道1000 + 弯道(R50) + S弯 + 直角转弯 + 直道 | 3000m | intersection |
| 5 | 右转场站大门 | 直角转弯 | ~15m | — |
| 6 | 左闸机等待进入 | 速度 0 等开门 | — | gate_left_in |
| 7 | 场站内倒角矩形 | 闭合倒角矩形 | 500m | — |
| 8 | 右闸机等待出门 | 速度 0 等开门 | — | gate_right_out |
| 9 | 对向返回 | 入中间超车道→稳定→右汇入 | 3000m | merge_begin_back, merge_end_back |
| 10 | 回停车点 | 到原车位附近 | ~20m | — |
| 11 | 倒车入位 | direction=reverse | ~10m | parking_start |

主道三车道模型：两侧单向（右侧通行）、中间双向超车道。地图中用 segment 的 `lane` 字段标注所属车道，汇入段跨车道。

---

## 8. 定位替换方案

### 8.1 仿真

- `planning_simulator` 本就不启 NDT、不需点云地图 → **“屏蔽 LiDAR/SLAM”在仿真里 = 不加载点云地图 + 不启 ndt**。
- 新增 `rtk_sim_pose`：订阅 simulator ground truth → 叠加 RTK 噪声模型（水平 σ≈1–2cm，可配）→ 发 `/localization/pose_estimator/pose_with_covariance`（map 帧）。
- RViz 不加载 PointCloudMap 显示。

### 8.2 实车

```
RTK 设备 →(串口/网络 NMEA)→ nmea_navsat_driver → /fix(NavSatFix)
        → autoware_gnss_poser → /localization/pose (map 帧, 经 projection 一致)
```
可选再接 `ekf_localizer` 融合 IMU/轮速提升平滑度。

---

## 9. RViz 交互设计

自定义面板 `rtk_rviz_plugin`：

| 控件 | 作用 | 调用 |
|---|---|---|
| 暂停 / 继续 | 停车/恢复 | `POST /rtk_nav/set_pause {data:true/false}` |
| 设起点 | 在路径任意点启动 | 选 waypoint index → `/rtk_nav/set_start {index}` |
| 闸机开门 | 放行等待中的闸机 | 发 `/gate/open {id:left/right}` |
| 状态显示 | 当前 s、速度、所在 segment、最近 POI | 订阅 `/rtk_nav/status` |

设起点两种方式：面板上输入 waypoint index / 在 RViz 用工具点选路径点吸附最近 waypoint。

---

## 10. 分阶段实施计划

> 每阶段独立可验证，未通过验收不进下一阶段。命令区分 🖥 宿主机 / 🐳 容器。

### 阶段 0：脚手架与分支

- 建分支 `feature/rtk-navigation`，建 5 个包骨架（ament_cmake）。
- 验收：`colcon build --packages-select rtk_map rtk_localization rtk_planner` 通过。

### 阶段 1：RTK 定位替换（屏蔽 LiDAR/SLAM）

- 写 `rtk_sim_pose`（ground truth→带噪声 pose），改 launch 不加载点云地图。
- 验证：
  ```bash
  # 🐳
  ros2 topic echo /localization/pose_estimator/pose_with_covariance --once
  ros2 node list | grep -i ndt        # 应为空
  ros2 topic list | grep -i pointcloud_map   # 应无发布
  ```
- 验收：pose 在 map 帧连续、噪声在设定量级；无 ndt / 点云地图。

### 阶段 2：地图格式 + 工具 + 插值

- 写 `map_loader`（读 yaml）、GPS→XY、20cm 插值；写命令行工具 `rtk_map_tool`。
- 验证：
  ```bash
  # 🐳 校验地图并打印统计
  ros2 run rtk_map rtk_map_tool -- --map $(pwd)/map.yaml --stats
  # 期望：段数、总弧长、waypoint 数、相邻间距 min/max≈0.20m
  ```
- 验收：间距误差 <1cm；yaw 连续；POI 全部解析。

### 阶段 3：轨迹发布 + RViz 交互

- 写 `waypoint_follower`（发 trajectory、速度规划、站点/闸机暂停）、RViz 面板。
- 验证：
  ```bash
  # 🐳 暂停 / 继续 / 设起点
  ros2 service call /rtk_nav/set_pause std_srvs/srv/SetBool "{data: true}"
  ros2 topic pub --once /gate/open std_msgs/msg/String "{data: left}"
  ```
- 验收：轨迹 10Hz；暂停后车停；设起点后从该点起步；闸机开门后放行。

### 阶段 4：demo 地图 + 端到端

- 写 `gen_demo_map.py` 生成 §7 地图；端到端跑完整路径。
- 验证：RViz 观察全程，各 POI 行为正确（汇入、闸机等待、倒角矩形、倒车入位）。
- 验收：车按预期走完全程，无 emergency 锁死。

---

## 11. 协作约定（沿用项目规范）

- 命令可直接复制，区分 🖥/🐳；每步给期望输出与验收。
- 改动列文件清单；用 bind mount 验证。
- 独立分支提交，不碰 keyboard / data_replay / web-viz 专属文件。
- 阶段推进前跑验收命令；细节先查本机安装版本，不凭记忆编参数。
- 定位/投影/消息类型先用 `ros2 interface show`、`ros2 pkg list` 验证再写代码。

### 11.1 编译唯一性（重要）

本仓库用 worktree 分出多条开发线，`keyboard_speed_controller` / `keyboard_speed_control`
在 `src/local`（数据工作区）和 `src/local-rtk`（本 RTK 工作区）**各有一份**。
colcon 不允许同名包被同时发现，编译前必须屏蔽另一侧：

```bash
# 🐳 做 RTK 开发时：屏蔽数据工作区的 keyboard，只保留本工作区的
touch /home/aw/ws/autoware/src/local/keyboard_speed_controller/COLCON_IGNORE
touch /home/aw/ws/autoware/src/local/keyboard_speed_control/COLCON_IGNORE

# 🐳 编译（在 autoware 工作空间根）
cd /home/aw/ws/autoware
colcon build --symlink-install \
  --packages-select keyboard_speed_controller rtk_map rtk_localization rtk_planner \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# 🐳 回到数据工作区开发时：反过来屏蔽本工作区
rm  /home/aw/ws/autoware/src/local/keyboard_speed_controller/COLCON_IGNORE
rm  /home/aw/ws/autoware/src/local/keyboard_speed_control/COLCON_IGNORE
touch /home/aw/ws/autoware/src/local-rtk/keyboard_speed_controller/COLCON_IGNORE
touch /home/aw/ws/autoware/src/local-rtk/keyboard_speed_control/COLCON_IGNORE
```

规则：**同一时刻，全工作空间内同名包只允许一份未被 COLCON_IGNORE 屏蔽。**
