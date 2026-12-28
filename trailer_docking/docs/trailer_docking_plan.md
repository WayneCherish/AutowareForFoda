# 拖挂车挂接与倒车对齐（Trailer Docking）开发方案

> 目标：在封闭场站场景下，用后视/环视摄像头自动识别**拖钩（牵引销 / 牵引座）**与**挂车接口**，为拖拉机组合规划倒车轨迹并控制车辆完成"倒车对齐 → 上挂 → 锁止确认"。
> 部署原则：**核心算法与 ROS 解耦**（纯 C++ / 无 ROS 依赖的算法库），ROS 节点只做数据搬运与状态机；核心库可单独编译进嵌入式控制器（Orin / 域控 / MCU 网关）。
> 安全原则：倒车挂接是**低速、近距离、人机协同**操作，算法只做"引导 + 校验"，最终挂接动作保留人工确认与硬实时兜底（见 §8）。

---

## 0. 环境与可复用资产（已核对）

| 项目 | 现状 | 结论 |
|------|------|------|
| Autoware 版本 | `2.0.0`，`src/universe` 完整，`install/` 已构建 525 包 | 直接在此工作区新增 `src/local-rtk/trailer_docking` |
| 拖挂车原生支持 | 仅 `autoware_shape_estimation` 的 `TrailerFilter`（尺寸 bbox 过滤，宽 1.5–3.2m / 长≤25m）+ RViz `trailer-indicator` 网格 | **无**拖钩识别、无铰接状态、无倒车挂接栈 → 本次为空白补齐 |
| 车辆接口 msg | `autoware_vehicle_msgs`：`GearCommand/Report`、`SteeringReport`、`VelocityReport`、`ActuationCommand` | 倒车档位/车速/转向可直接复用 |
| 横向控制 | `autoware_mpc_lateral_controller`、`autoware_pure_pursuit`、`autoware_kinematic_evaluator` | 倒车横向引导可复用其轨迹跟踪接口 |
| 本地开发范式 | `src/local-rtk/gate_perception`：Python 原型 → ONNX → C++ TensorRT；CMake 在无 TRT 时自动跳过 | **直接沿用**该构建/部署骨架 |
| 运行环境 | `mlp_dev` 容器（`multilidar-perception:jazzy`）已起 4 天；`awtest/ws` 为宿主 Autoware | 训练/仿真在容器，集成在宿主工作区 |

> 结论：拖挂挂接是 Autoware 2.0 的空白区，需自建一个感知+规划+控制的垂直包。好消息是"感知部署骨架"和"低速控制/车辆接口"都能复用，真正从零的只有**拖钩视觉识别**和**铰接式倒车轨迹规划**。

---

## 1. 任务拆解与场景定义

拖挂倒车挂接本质是一个**铰接多体系统的位姿对齐 + 顺序动作**问题，拆成三个可独立验证的子能力：

1. **视觉识别（Perception）**：从后视/环视相机中定位
   - 牵引车侧：**牵引座 / 牵引销（fifth wheel / kingpin  receptacle）** 或牵引钩；
   - 挂车侧：**牵引销（kingpin）**、挂车前端轮廓、挂车连接板；
   - 输出两者相对位姿与"是否已进入可挂接范围 / 是否已挂上"。
2. **车辆轨迹规划（Planning）**：给定当前 tractor+trailer 铰接构型与目标挂接口位姿，生成**倒车可行的铰接轨迹**，处理** jackknife（折叠/死折）**、**反向（reverse-only）**、**扫掠包络**约束。
3. **车辆控制（Control）**：把轨迹转成低速档位（R）、车速、前轮转角指令，闭环跟踪到挂接口对齐；含**对齐保持**与**上挂动作**判定。

### 1.1 明确边界（先说清楚不做什么）
- 仅面向**封闭场站 / 低速（≤ 5 km/h 倒车）**，不做高速并道拖挂。
- 首版**只做 tractor 倒车去 align 静止或缓慢移动的 trailer**，不做挂车主动转向。
- 挂接的**最终机械锁止确认**优先用车辆已有传感器（锁止开关 / 载荷 / 气压）或人工确认，视觉只做辅助校验。

---

## 2. 总体架构（三层 + 解耦核心库）

```
                    ┌───────────────────────────────────────────┐
   相机/车速/档位 ──▶│  ROS 节点层（薄）  trailer_docking_node    │
                    │   - 订阅 image / gear / velocity / steer   │
                    │   - 调 core 库，发 trajectory / control    │
                    └───────────────┬───────────────────────────┘
                                    │ 纯 C++ 接口（无 rclcpp）
                    ┌───────────────▼───────────────────────────┐
                    │  核心算法库  trailer_docking_core（可移植） │
                    │  ┌────────────┐ ┌────────────┐ ┌─────────┐ │
                    │  │ Perception │ │  Planning  │ │ Control │ │
                    │  │ (ONNX/TRT) │ │ (铰接倒车) │ │(低速跟踪)│ │
                    │  └────────────┘ └────────────┘ └─────────┘ │
                    │   共享：铰接运动学模型 / 坐标系 / 类型      │
                    └───────────────────────────────────────────┘
                                    │
                    ┌───────────────▼───────────────────────────┐
                    │  嵌入式集成：core 库静态/动态库进域控       │
                    │  ROS 只作为开发期"数据外壳"，量产可剥离     │
                    └───────────────────────────────────────────┘
```

**解耦契约**（关键）：`trailer_docking_core` 只依赖标准库 + Eigen + 推理后端（ONNX Runtime / TensorRT），**不 include 任何 `rclcpp` / ROS 头**。输入输出都用纯 struct（见 §3.4）。ROS 节点负责 msg ↔ struct 转换。这样 core 库可以：
- 在宿主 Autoware 里被 ROS 节点调用（开发/仿真）；
- 在嵌入式侧被裸 C++ 主程序直接调用（无 ROS）；
- 被 GoogleTest 单独覆盖（无需起 ROS）。

---

## 3. 视觉识别方案（Perception）

### 3.1 目标定义与类别
拖钩识别是**小目标 + 强几何先验 + 近距离**的检测/关键点问题。推荐"检测 + 关键点"混合，而非纯框检测：

| 输出 | 形式 | 用途 |
|------|------|------|
| `hitch_receptacle`（牵引座/钩） | 2D 框 + 中心关键点 + 朝向 | 定义 tractor 侧接口 |
| `kingpin`（挂车牵引销） | 2D 框 + 关键点（销中心/销顶） | 定义 trailer 侧接口 |
| `trailer_front`（挂车前端轮廓） | 分割掩膜或 4 角点 | 估距离、判是否摆正 |
| 状态标签 | `aligned / near / far / coupled` | 驱动状态机（§3.5） |

### 3.2 方案选型（对齐 gate_perception 的 A/B/C/D 思路）

| 方案 | 思路 | 优势 | 劣势 | 结论 |
|------|------|------|------|------|
| A. 纯 2D 检测（YOLO 框） | 检测拖钩/销的框 | 最简单、ONNX/TRT 成熟 | 无亚像素位姿、近距尺度剧变易漂 | 仅够做"有无/远近" |
| **B. 检测 + 关键点 + 单目几何** | 检测拖钩/销 + 关键点，配合相机内外参反解 6D 位姿 | 得到**可用位姿**，直接喂给规划 | 需标定量角、需深度先验 | **推荐主线** |
| C. 单目深度估计网络（MiDaS/DepthAnything） | 单目估深度补 B 的距离 | 免激光、密集深度 | 绝对尺度不稳、TRT 导出重 | 作为 B 的距离增强 |
| D. 双目/环视多目 + 三角化 | 多相机三角化 kingpin | 位姿最稳、可给真实尺度 | 需多目标定、算力高 | 有环视相机时的**升级路线** |

**选择 B 为主线、C 为距离增强、D 为可选升级**：拖钩是**结构固定、外观可控（可贴编码/加反光）**的场站设备，几何先验强，检测+关键点+标定量角能在近距离给出稳定 6D 位姿；这条路线的推理链（YOLO 检测头 + 关键点头 → ONNX → TensorRT）与 `gate_perception` 完全同构，工程风险最低。

### 3.3 模型与训练
- **骨干/头**：YOLO11n/v8n-pose 或轻量检测网络 + 关键点分支；近距特化可 crop 后视 ROI 提升小目标分辨率。
- **数据**：后视相机采集**多距离（0.3–8m）、多光照（白天/夜间/逆光）、多挂车型号**样本；建议先用 `gate_perception/training/generate_dummy_dataset.py` 的同款思路造**合成拖钩数据集**打通训练/推理链路，再换真机数据。
- **增强**：运动模糊、低光、雨雾、镜头污点；关键点是**对称销**，要做旋转/翻转不变性。
- **标注**：牵引销中心 + 销顶（定朝向）+ 牵引座四角；可用半自动（先人工框、再传播）。

### 3.4 单目 6D 位姿估计（喂给规划的关键量）
已知相机内参 `K`、相机-后轴外参 `T_cam_veh`（标定得到），拖钩在图像关键点 `u`：
- 用检测尺寸 + 已知物理尺寸（销直径/座孔径）解**PnP** 得拖钩在相机系位姿 `T_cam_hitch`；
- 链式变换：`T_veh_hitch = T_veh_cam · T_cam_hitch`，得牵引车后轴系下的拖钩位姿；
- 距离 `d` 由 PnP 平移给出，`±误差` 用 C 的深度图交叉校验；
- 输出 struct：
  ```cpp
  struct HitchPose {
    bool valid;
    double confidence;
    double x, y, z;        // 车体后轴系 (m)
    double roll, pitch, yaw;
    double d_center;       // 到接口中心距离
    enum Status { FAR, NEAR, ALIGNED, COUPLED } status;
  };
  ```

### 3.5 时序状态机（安全优先，直接复用 gate 的"连续确认"范式）
`FAR → NEAR → ALIGNED → COUPLED` 每级翻转需**连续 N 帧一致** + 置信度门限，防单帧抖动误判挂上：
- `ALIGNED`：横向偏差 < `align_lat_tol`（默认 5cm）、航向偏差 < `align_yaw_tol`（默认 3°）、距离 < `align_dist`（默认 0.4m）；
- `COUPLED`：接口重合度 > 阈值 **且**（可选）车辆锁止传感器/载荷确认；
- 无法确认时保持 `引导 + 人工兜底`，绝不自动锁止。

---

## 4. 车辆轨迹规划方案（Planning）

### 4.1 问题本质：铰接式倒车
tractor+trailer 是**非完整、只能倒车对齐**的系统，核心难点：
- **Jackknife（折叠）**：铰接角 β 超过 `β_max`（典型 50–60°）会死折，必须约束；
- **反向唯一性**：倒车时"打多了要回一把"，轨迹不可前向简单外推；
- **扫掠包络**：挂车尾部摆幅大，需保证不撞牵引座/周边。

### 4.2 运动学模型（核心库共享，先定义）
铰接车运动学（后轴牵引 + 铰接角 β）：
```
 tractor 后轴:  x' = v·cos(θ)
               y' = v·sin(θ)
               θ' = v/L_t · tan(δ)          // δ 前轮转角, L_t 拖头轴距
 铰接角:       β' = v/L_t·tan(δ) - v/L_r·tan(β)   // L_r 挂车间距
```
这套模型**同时被规划和控制使用**，放在 `core/kinematics.cpp`，保证两者一致（避免"规划一套、控制一套"的对不上）。

### 4.3 方案选型

| 方案 | 思路 | 优势 | 劣势 | 结论 |
|------|------|------|------|------|
| A. 几何倒车（Reeds-Shepp 铰接版 / 圆弧+直线） | 用解析曲线拼出倒车路径 | 快、可解释、易验证 | 动态障碍弱、贴边精度一般 | **首版主线**（封闭场站够用） |
| **B. 采样式倒车（Hybrid A* / 倒车 RRT）** | 在构型空间搜索铰接可行路径 | 处理障碍/多解、工业成熟 | 算力高、需调参 | 有障碍/复杂场站的**升级路线** |
| C. 优化式（MPC 直接优化轨迹） | 在线优化铰接轨迹+控制 | 最优、约束强 | 需实时优化器、调参重 | 与 §5 控制耦合，作为**精调阶段** |

**选择 A 首版、B/C 递进**：封闭场站挂车对位是**结构化、低速**问题，几何倒车（多段圆弧+直线，含"回一把"补偿）足以覆盖 90% 工况且可解释、可 GoogleTest 验证；当出现动态障碍或极窄位时用 Hybrid A* 兜底；追求贴边精度时在控制层用 MPC 精调。

### 4.4 规划流程
1. 输入：当前构型 `[x, y, θ, β]`（来自定位+铰接角估计）、目标 `T_veh_hitch`（§3.4）；
2. 计算**目标铰接构型**（挂车直线对齐牵引座时的 `[x*,y*,θ*,β*]`）；
3. 生成倒车候选：分段"圆弧（定 δ）+ 换向直线"，每段积分铰接运动学，检查 `|β|<β_max` 与扫掠不碰撞；
4. 代价：末端对齐误差 + 换向次数 + 铰接角裕度 + 路径长度；
5. 输出**低速轨迹** `[t, x, y, θ, β, δ, v(≤倒车速)]`，含换向点标记；
6. 无法生成可行解 → 报 `INFEASIBLE`，请求人工介入或重新对位。

---

## 5. 车辆控制方案（Control）

### 5.1 复用 Autoware 控制栈
- **横向**：`autoware_mpc_lateral_controller` 或 `autoware_pure_pursuit`，跟踪 §4 输出的倒车轨迹；倒车时前馈铰接角，避免"追不上/冲过"。
- **纵向**：`autoware_pid_longitudinal_controller`，限速 ≤ 倒车安全车速（默认 1.4 m/s ≈ 5 km/h），换向点减速到 0。
- **档位**：通过 `autoware_vehicle_msgs/GearCommand` 发 `REVERSE`/`DRIVE`，换向点由规划器标记、控制层执行停车换挡。

### 5.2 控制回路
```
 规划轨迹 ─▶ 轨迹跟踪(δ,v) ─▶ GearCommand/SteeringCmd/VelocityCmd
    ▲                    │
    └── 铰接角/位姿反馈 ◀── 车辆反馈(SteeringReport/VelocityReport/GearReport)
```
- 反馈用 `autoware_vehicle_msgs` 现有 msg，不新增车辆接口；
- 铰接角 β：优先用车身 IMU/挂车角传感器；无传感器时由 §3 视觉 + 运动学**估计融合**（EKF），β 估计误差直接决定 jackknife 安全边界。

### 5.3 对齐保持与上挂动作
- **ALIGNED 后**：进入"慢速 creep"模式，v 降到 0.2–0.4 m/s，横向持续微调直到 `COUPLED`；
- **上挂**：直线微退，靠牵引座导入 kingpin；到位后停车、请求锁止确认；
- **失败回退**：任一回合物理量（偏差/铰接角/碰撞风险）越界 → 立即停车 → 回 `NEAR` 重新规划，禁止带病前进。

---

## 6. 代码结构与包布局（对齐 gate_perception）

```
src/local-rtk/trailer_docking/
├── trailer_docking_core/          # 纯 C++ 算法库（无 ROS，可移植/可嵌入式）
│   ├── include/trailer_docking_core/
│   │   ├── types.hpp              # 纯 struct 输入输出（HitchPose/State/...）
│   │   ├── kinematics.hpp/.cpp    # 铰接运动学（规划/控制共享）
│   │   ├── perception.hpp/.cpp    # 拖钩检测+关键点+PnP 位姿（后端可换）
│   │   ├── planner.hpp/.cpp       # 几何倒车规划（+ Hybrid A* 兜底）
│   │   ├── controller.hpp/.cpp    # 低速跟踪（薄封装，可接 Autoware 控制器）
│   │   └── fsm.hpp/.cpp           # FAR/NEAR/ALIGNED/COUPLED 时序状态机
│   ├── test/                      # GoogleTest（无需起 ROS）
│   ├── CMakeLists.txt             # 依赖仅 Eigen + (ONNXRuntime|TensorRT)
│   └── package.xml
├── trailer_docking/               # ROS 2 薄节点（数据外壳）
│   ├── src/trailer_docking_node.cpp   # msg↔struct，调 core，发 trajectory/control
│   ├── launch/trailer_docking.launch.py
│   ├── config/trailer_docking.param.yaml
│   ├── CMakeLists.txt             # 链接 core；无 TRT 时跳过 TRT 后端（同 gate）
│   └── package.xml
├── training/                      # 拖钩数据集生成 + 训练 + ONNX 导出
│   ├── generate_dummy_dataset.py  # 合成拖钩数据（打通链路）
│   ├── train_hitch.py
│   └── export_onnx.py
└── docs/
    ├── trailer_docking_plan.md    # 本文
    └── trailer_docking_manual.md  # 操作/调试手册（后续）
```

**core 库对外接口示例**（纯 struct，ROS 无关）：
```cpp
namespace trailer_docking {
  struct HitchPose { /* §3.4 */ };
  struct Config   { /* 轴距、β_max、对齐容差、倒车限速 */ };
  struct TrajPoint { double t,x,y,theta,beta,delta,v; bool gear_reverse; };

  class Perception {            // 后端可插：ONNX / TRT / mock
   public:
    virtual ~Perception() = default;
    virtual HitchPose estimate(const Frame& img, const Calib& c) = 0;
  };
  class Planner {
   public:
    bool plan(const State& s, const HitchPose& goal, std vector)& out);
  };
  class Controller { /* 跟踪，可对接 Autoware 控制器 */ };
  class Fsm { /* FAR/NEAR/ALIGNED/COUPLED，连续确认 */ };
}
```

---

## 7. 数据与验证计划

### 7.1 数据
- **感知**：后视相机多距离/多光照/多挂车；先合成打通，再真机微调（§3.3）。
- **规划/控制**：先用**运动学仿真**（在 `mlp_dev` 容器里跑纯 C++ 仿真，输入构型、检查轨迹是否收敛/不 jackknife），再上实车。

### 7.2 验证（分层，先离线后端到端）
1. **core 单元测试**（GoogleTest，无 ROS）：运动学积分、PnP 位姿、几何倒车解、FSM 翻转——每项都能脱离 ROS 跑；
2. **仿真集成**：合成图像 → 感知 → 规划 → 控制全链路，检查对齐收敛与 β 裕度；
3. **实车低速**：封闭场地、安全员在旁、限速 creep，逐级放开 FAR→COUPLED；
4. **回归**：把每次实车成功轨迹存成 golden trace，改算法后比对。

### 7.3 验收指标（建议）
- 感知：拖钩检测召回 ≥ 99%（近距），位姿误差 ≤ 3cm / 3°；
- 规划：单次倒车挂接成功率 ≥ 95%，`|β|<β_max` 100% 满足；
- 控制：末端对齐横向 ≤ 5cm、航向 ≤ 3°，换向冲击 ≤ 阈值。

---

## 8. 安全与人机协同（不可省）

拖挂倒车是**近距离、易夹伤、机械锁止关键**操作，安全边界必须硬：
- **视觉只做引导+校验，不替代人工锁止确认**；`COUPLED` 判定优先融合车辆锁止开关/载荷/气压，视觉只做二次确认；
- **限速 + 距离硬门限**：接近阶段速度上限随距离收紧（越近越慢），越过 `min_dist` 强制停车；
- **Jackknife 硬约束**：β 估计越界即停车，绝不靠"再倒一点试试"；
- **一键急停**：操作端保留物理急停，软件层收到即断 `ActuationCommand`；
- **失败即回退**：任一回合物理量越界 → 停车 → 回退重规划，禁止带病前进；
- **量产剥离 ROS**：core 库不依赖 ROS，嵌入式侧可裸 C++ 集成，安全逻辑（急停/锁止）留在硬实时层，不放进算法库。

---

## 9. 里程碑（建议顺序，可裁剪）

| 阶段 | 交付 | 依赖 |
|------|------|------|
| M0 骨架 | `trailer_docking_core` 空库 + ROS 节点跑通"透传"（图像进、调试图出），CMake 在无 TRT 时自动跳过 | 复用 gate 骨架 |
| M1 感知 | 合成数据打通训练→ONNX→推理；`HitchPose` 稳定输出；FSM 四级状态机 | M0 |
| M2 运动学+规划 | 铰接运动学 + 几何倒车规划，纯 C++ 仿真收敛、不 jackknife | M0 |
| M3 控制集成 | 接 Autoware MPC/pure_pursuit + 档位/限速，仿真闭环对齐 | M1+M2 |
| M4 实车 | 封闭场地低速挂接，安全员旁路，逐级放开 | M3 |
| M5 嵌入式 | core 库剥离 ROS，编进域控/MCU 网关，安全逻辑留硬实时层 | M4 |

---

## 10. 待确认问题（影响首版范围）

1. **相机配置**：是否已有后视/环视相机接入？有几个、如何标定？（决定 §3 走单目 B 还是多目 D）
2. **铰接角传感**：挂车角/牵引销姿态是否有车身传感器？（决定 β 是直测还是视觉+运动学估计）
3. **挂车类型**：几种挂车、牵引销/牵引座型号是否统一？（决定模型泛化与是否需贴编码/反光标）
4. **锁止确认**：车辆是否已有锁止开关/载荷/气压信号可读？（决定 `COUPLED` 是否可自动判定，还是必须人工）
5. **目标平台**：嵌入式集成目标是 Orin 域控还是独立 MCU 网关？算力/推理后端约束？（决定 TRT vs ONNX Runtime vs 更小模型）
6. **首版范围**：先做" tractor 倒 go align 静止 trailer"单场景，还是首版就要处理移动挂车/障碍？（影响 §4 走 A 还是直接上 B）

> 建议：先确认 Q1/Q2/Q4（相机、铰接角、锁止），这三个直接决定感知与控制路线；其余可在 M1–M3 迭代中收敛。
