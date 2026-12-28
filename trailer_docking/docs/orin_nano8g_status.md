# Orin Nano 8G 环境状态与操作手册

> 平台：NVIDIA Orin Nano 8GB（`nano8g`）  
> 连接：`ssh jetson@172.16.21.112`（密码见对话，建议轮换）  
> 更新：2026-12-22

---

## 一、当前环境状态

### 1.1 硬件与系统

| 项 | 值 |
|----|----|
| 主机名 | `nano8g` |
| 内核 | `5.10.104-tegra`（aarch64） |
| JetPack | 5.1（L4T R35.3.1） |
| 系统 | Ubuntu 20.04.6 LTS |
| GPU | Orin（SM 8.7 / Ampere） |
| 内存 | 7.2 GiB 总 / 约 4.6 GiB 可用 |
| 磁盘 | 97G 总，🔴 **97% 已用，仅剩 3.3G** |
| 温度 | CPU/GPU ~54°C（正常） |

### 1.2 软件栈

| 组件 | 版本 | 状态 |
|------|------|------|
| Python | 3.8.10 | ✅ |
| PyTorch | 1.12.0a0（CUDA 可用） | ✅ |
| TorchVision | 0.13.0 | ✅ |
| TensorRT | 8.5.2.2（Python + C++） | ✅ |
| trtexec | `/usr/src/tensorrt/bin/trtexec` | ✅（不在 PATH） |
| cuDNN | 8.6.0 | ✅ |
| CUDA | 11.4 | ✅ |
| OpenCV | C++ 4.5.4 / Python 4.2.0 | ✅ |
| Eigen3 | 3.3.7 | ✅ |
| g++ | 9.4.0（C++17） | ✅ |
| cmake | 3.16.3 | ✅ |
| ROS | **Noetic**（ROS 1，非 Jazzy） | ⚠️ |

### 1.3 已部署产物（`/home/jetson/`）

| 文件 | 大小 | 说明 |
|------|------|------|
| `best.onnx` | 11M | YOLO11n 拖钩检测模型（MD5 `3bfada79...`） |
| `best.engine` | 7.5M | TensorRT FP16 engine（输入 `[1,3,640,640]`，输出 `[1,5,8400]`） |
| `build_engine.log` | - | engine 构建日志 |
| `inference_benchmark.log` | - | 推理性能日志 |

### 1.4 已验证性能（FP16, 640x640）

| 指标 | 值 |
|------|----|
| GPU 延迟 | 7.24 ms |
| Host 延迟 | 7.74 ms |
| 吞吐量 | **137.9 fps** |
| 波动 | <3%（min 7.62 / max 7.80 ms） |

**结论**：性能远超倒车场景需求（>30 fps），实时性极佳。

### 1.5 关键约束

| 约束 | 影响 | 应对 |
|------|------|------|
| 🔴 磁盘仅剩 3.3G | 构建/编译需临时空间 | 已清理安装包；后续留意 |
| ⚠️ 无相机（无 `/dev/video*`） | 无法端到端验证 | 当前仅离线图像测试 |
| ⚠️ ROS 为 Noetic（ROS 1） | 不能用 Autoware 容器 | 核心库独立编译；节点另行封装 |
| ⚠️ 模型为 dummy 合成数据 | 不可实车部署 | 需真实拖钩数据集重训 |

---

## 二、操作与验证命令

> 所有命令区分 **Host**（x86_64 工作站）和 **Orin**（aarch64，通过 SSH）。  
> Host 侧连 Orin 用 `/tmp/ssh_orin.py "命令"`（绕过损坏的系统 ssh 配置）。

### 2.1 连接与环境确认

```bash
# Host 侧
python3 /tmp/ssh_orin.py "uname -a; cat /etc/os-release | head -2"
```
**预期**：`Linux nano8g ... aarch64` + `Ubuntu 20.04.6`

```bash
# Host 侧：一键环境体检
python3 /tmp/ssh_orin.py "python3 -c 'import torch; print(torch.__version__, torch.cuda.is_available(), torch.cuda.get_device_name(0))'; \
  python3 -c 'import tensorrt as trt; print(\"TRT\", trt.__version__)'; \
  pkg-config --modversion eigen3; df -h / | tail -1"
```
**预期**：`1.12.0... True Orin` / `TRT 8.5.2.2` / `3.3.7` / 磁盘行

### 2.2 模型：ONNX → TensorRT engine

```bash
# Host 侧：传输 ONNX（用 scp 脚本，已验证）
python3 /tmp/scp_orin.py /tmp/runs/detect/runs/kingpin/weights/best.onnx 172.16.21.112 jetson /home/jetson/
```
**预期**：传输进度到 100%，约 22s（~500KB/s）

```bash
# Orin 侧：校验完整性
python3 /tmp/ssh_orin.py "md5sum /home/jetson/best.onnx"
```
**预期**：`3bfada79f9a82f28c1cecff0e88e1bfc`（与 Host 一致）

```bash
# Orin 侧：构建 engine（FP16，约 12 分钟，后台跑）
python3 /tmp/ssh_orin.py "cd /home/jetson && nohup /usr/src/tensorrt/bin/trtexec \
  --onnx=best.onnx --saveEngine=best.engine --fp16 --workspace=1024 \
  > /home/jetson/build_engine.log 2>&1 & echo PID \$!"
```
**预期**：返回 `started PID <n>`

```bash
# Orin 侧：查构建进度
python3 /tmp/ssh_orin.py "tail -5 /home/jetson/build_engine.log; ps aux | grep -c '[t]rtexec'"
```
**预期**：日志推进；完成后末行 `&&&& PASSED TensorRT.trtexec`，`best.engine` 出现（~7.5M）

🔴 **注意**：构建中期 GPU 频率可能为 0%（CPU 做 tactic 选择），属正常，勿误判为卡死。

### 2.3 模型：推理性能验证

```bash
# Orin 侧：跑基准
python3 /tmp/ssh_orin.py "cd /home/jetson && /usr/src/tensorrt/bin/trtexec \
  --loadEngine=best.engine --iterations=200 --avgRuns=20 2>&1 | tail -20"
```
**预期**：
```
Throughput: ~137 qps
Latency: mean = 7.74 ms ...
&&&& PASSED
```

### 2.4 核心库：编译（待执行）

```bash
# Host 侧：打包 + 传输
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking
tar czf /tmp/trailer_docking_core.tar.gz trailer_docking_core/
python3 /tmp/scp_orin.py /tmp/trailer_docking_core.tar.gz 172.16.21.112 jetson /home/jetson/
```

```bash
# Orin 侧：解压 + 编译
python3 /tmp/ssh_orin.py "cd /home/jetson && tar xzf trailer_docking_core.tar.gz && \
  cd trailer_docking_core && mkdir -p build && cd build && \
  cmake .. -DCMAKE_BUILD_TYPE=Release && make -j4"
```
**预期**：`libtrailer_docking_core.so`（~50-100KB），无 Eigen3/C++17 报错

### 2.5 系统状态监控（按需）

```bash
# Orin 侧：GPU/内存/温度实时
python3 /tmp/ssh_orin.py "timeout 3 tegrastats --interval 1000 | head -3"
```
**预期**：`RAM x/7337MB ... GR3D_FREQ x% ... GPU xx C`

```bash
# Orin 侧：磁盘
python3 /tmp/ssh_orin.py "df -h /"
```
**预期**：Use% 不超 90%（当前 97%，🔴 需持续留意）

---

## 三、任务与计划

### 阶段 A：部署链路验证（进行中）

| # | 任务 | 状态 |
|---|------|------|
| A1 | 环境检查 | ✅ 完成 |
| A2 | 磁盘清理 | ✅ 完成（释放 1.3G） |
| A3 | ONNX 传输 + 校验 | ✅ 完成 |
| A4 | TensorRT engine 构建 | ✅ 完成（7.5M, FP16） |
| A5 | 推理性能验证 | ✅ 完成（138 fps） |
| A6 | 核心库传输 + 编译 | 🔲 待执行 |
| A7 | 闭环仿真测试 | 🔲 待执行（可选） |

### 阶段 B：感知集成（待开发）

| # | 任务 | 说明 |
|---|------|------|
| B1 | 实现 `TrtPerception::estimate()` | 当前为骨架；参考 `gate_detector_trt_node.cpp`（load_engine + 预处理 + YOLO 解码 + PnP） |
| B2 | CMake 接入 TensorRT/CUDA | 加 `find_package` + `TRAILER_DOCKING_USE_TRT` 宏 |
| B3 | 离线图像端到端推理 | dummy 图像 → 检测框/置信度输出 |

### 阶段 C：系统接入（待规划）

| # | 任务 | 说明 |
|---|------|------|
| C1 | 相机接入 | CSI（设备树 overlay）或 USB（UVC），确认 `/dev/video*` |
| C2 | ROS 节点封装 | ROS 1 Noetic 节点 或 Docker 化 ROS 2 Jazzy（二选一） |
| C3 | 规划/控制/FSM 集成 | 感知 → `HitchPose` → planner → controller |

### 阶段 D：实车化（远期）

| # | 任务 | 说明 |
|---|------|------|
| D1 | 真实拖钩数据集 | 替换 dummy 合成数据，重训模型 |
| D2 | 相机标定 + PnP | 内外参标定，提升位姿精度 |
| D3 | 实车闭环验证 | 静止 trailer 倒 go align 单场景 |
| D4 | 安全/看门狗 | 铰接角保护、急停、超时（MCU 侧） |

### 下一步建议

优先推进 **A6（核心库编译）**，打通"模型 + 算法库"在 Orin 上的完整编译链；随后 **B1（TrtPerception 实现）** 是感知集成的关键缺口。
