# 拖挂倒车挂接模块调试手册

> **版本**：1.1  
> **日期**：2026-12-21  
> **范围**：命令行级别调试流程，区分 Host 与 Container，覆盖"数据生成 → 训练 → 导出 → 推理 → 核心算法测试 → 端到端闭环验证"全链路

---

## 目录

1. [环境准备](#1-环境准备)
2. [Host 端调试流程](#2-host-端调试流程)
   - 2.1 [数据集生成](#21-数据集生成)
   - 2.2 [模型训练](#22-模型训练)
   - 2.3 [ONNX 导出](#23-onnx-导出)
   - 2.4 [推理测试](#24-推理测试)
3. [Container 端调试流程](#3-container-端调试流程)
   - 3.1 [核心库构建](#31-核心库构建)
   - 3.2 [单元测试](#32-单元测试)
   - 3.3 [端到端闭环测试](#33-端到端闭环测试)
4. [闭环验证清单](#4-闭环验证清单)
5. [常见问题与特殊反馈点](#5-常见问题与特殊反馈点)

---

## 1. 环境准备

### Host（宿主机）

| 组件 | 路径/版本 | 说明 |
|------|----------|------|
| Python venv | `/tmp/gate_test_venv` | Python 3.14.4, torch 2.16.0, ultralytics 8.4.251 |
| 训练脚本 | `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking/training/` | 数据集生成、训练、导出脚本 |
| 测试脚本 | `/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking/scripts/` | 推理测试脚本 |
| Autoware 源码 | `/home/wayne/.cache/awtest/ws/autoware` | 挂载到 Container 的 `/home/aw/ws` |

### Container（`aw_dev`）

| 组件 | 路径/版本 | 说明 |
|------|----------|------|
| 镜像 | `ghcr.io/autowarefoundation/autoware:universe-devel-jazzy` | ROS 2 Jazzy + Autoware 2.0 |
| 工作区 | `/home/aw/ws/autoware` | 挂载自 Host 的 `/home/wayne/.cache/awtest/ws/autoware` |
| colcon | 系统自带 | 构建工具 |
| Eigen3 / gtest | 系统包 | 核心库依赖 |

**启动 Container**（如未运行）：
```bash
docker start aw_dev
docker exec -it aw_dev bash  # 进入容器
```

---

## 2. Host 端调试流程

### 2.1 数据集生成

**目的**：生成 120 张合成拖钩图像（单类 kingpin，含关键点标注），用于模型训练验证。

**命令**（Host）：
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking
/tmp/gate_test_venv/bin/python3 training/generate_dummy_dataset.py \
  --output /tmp/kingpin_dummy \
  --samples 120
```

**预期输出**：
```
生成 120 张图像到 /tmp/kingpin_dummy/
  - images/train/ (96 张)
  - images/val/ (24 张)
  - labels/train/ (96 个 .txt + .pose)
  - labels/val/ (24 个 .txt + .pose)
  - kingpin.yaml (YOLO 数据集配置)
```

**验证**：
```bash
ls /tmp/kingpin_dummy/images/train/ | wc -l  # 应为 96
ls /tmp/kingpin_dummy/images/val/ | wc -l    # 应为 24
cat /tmp/kingpin_dummy/kingpin.yaml          # 检查路径配置
```

**🔴 特殊反馈点**：
- 如果样本数不足 120，检查 `/tmp/kingpin_dummy/` 是否存在残留文件，先 `rm -rf /tmp/kingpin_dummy` 再重新生成。
- 生成的图像为合成数据（几何图形模拟拖钩），仅用于跑通流程，**不可用于实车部署**。

---

### 2.2 模型训练

**目的**：在合成数据集上训练 YOLO11n 模型，验证训练流程可行性。

**命令**（Host）：
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking
/tmp/gate_test_venv/bin/python3 training/train_kingpin.py \
  --data /tmp/kingpin_dummy/kingpin.yaml \
  --epochs 30 \
  --batch 8 \
  --device cpu \
  --name kingpin \
  2>&1 | tee /tmp/train_kingpin_final.log
```

**训练时间**：CPU 约 10-15 分钟（30 epochs，每 epoch ~20s）。

**预期输出**：
- 训练过程中实时显示 loss 和验证指标。
- 最终生成：
  - `/tmp/runs/detect/runs/kingpin/weights/best.pt`（最优权重）
  - `/tmp/runs/detect/runs/kingpin/weights/last.pt`（最后一轮权重）
  - `/tmp/runs/detect/runs/kingpin/results.csv`（训练日志）
  - `/tmp/runs/detect/runs/kingpin/results.png`（损失曲线图）

**验证**：
```bash
# 检查权重文件
ls -lh /tmp/runs/detect/runs/kingpin/weights/best.pt
# 应存在，大小约 26MB

# 查看最终验证指标
tail -1 /tmp/runs/detect/runs/kingpin/results.csv
# 最后一行包含 mAP50, mAP50-95 等指标

# 预期指标（合成数据）：
# mAP50 > 0.9
# mAP50-95 > 0.5
```

**🔴 特殊反馈点**：
- **网络问题**：如果训练脚本尝试下载 `yolo11n.pt` 失败，脚本已修改为使用 `yolo11n.yaml`（从零训练），无需预训练权重。
- **训练中断**：如需中断，按 `Ctrl+C`，已完成的 epoch 权重保存在 `last.pt`，可从该权重恢复训练。
- **指标过低**：如 `mAP50 < 0.5`，检查：
  1. 数据集生成是否完整（120 张图像）。
  2. `kingpin.yaml` 中的路径是否正确。
  3. 训练日志中的 loss 是否下降（正常应持续下降）。

---

### 2.3 ONNX 导出

**目的**：将训练好的 `.pt` 权重导出为 ONNX 格式，用于嵌入式部署（TensorRT/Orin）。

**命令**（Host）：
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking
/tmp/gate_test_venv/bin/python3 training/export_onnx.py \
  --weights /tmp/runs/detect/runs/kingpin/weights/best.pt
```

**预期输出**：
```
ONNX 导出完成: /tmp/runs/detect/runs/kingpin/weights/best.onnx
ONNX 输入: images [1, 3, 640, 640] float32
ONNX 输出 shapes: [(1, 5, 8400)]
导出校验通过。
```

**验证**：
```bash
ls -lh /tmp/runs/detect/runs/kingpin/weights/best.onnx
# 应存在，大小约 5-10MB

file /tmp/runs/detect/runs/kingpin/weights/best.onnx
# 应识别为 ONNX 格式
```

**🔴 特殊反馈点**：
- **缺少 onnxruntime**：如提示"（可选）pip install onnxruntime 可做导出后校验"，导出已成功，仅跳过校验步骤。如需完整校验：
  ```bash
  /tmp/gate_test_venv/bin/pip install onnxruntime
  ```
- **导出失败**：检查 `.pt` 文件是否存在且完整，必要时重新训练。

---

### 2.4 推理测试

**目的**：验证训练好的模型能够正确检测拖钩，输出 bbox 和置信度。

#### 测试 ONNX 模型

**命令**（Host）：
```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking
/tmp/gate_test_venv/bin/python3 scripts/test_inference.py \
  --model /tmp/runs/detect/runs/kingpin/weights/best.onnx \
  --image /tmp/kingpin_dummy/images/val/kingpin_0096.jpg \
  --conf 0.5
```

**预期输出**：
```
模型: /tmp/runs/detect/runs/kingpin/weights/best.onnx
图像: /tmp/kingpin_dummy/images/val/kingpin_0096.jpg (640x480)
ONNX 推理完成，输出 shapes: [(1, 5, 8400)]
检测到 kingpin: conf=0.809, bbox=(254,238,305,310)
```

#### 测试 PyTorch 模型（备选）

**命令**（Host）：
```bash
/tmp/gate_test_venv/bin/python3 scripts/test_inference.py \
  --model /tmp/runs/detect/runs/kingpin/weights/best.pt \
  --image /tmp/kingpin_dummy/images/val/kingpin_0096.jpg \
  --conf 0.5
```

**预期输出**：
```
模型: /tmp/runs/detect/runs/kingpin/weights/best.pt
图像: /tmp/kingpin_dummy/images/val/kingpin_0096.jpg (640x480)
检测到 1 个目标:
  kingpin: conf=0.879, bbox=(249,238,313,308)
```

**验证清单**：
- [ ] 检测到 1 个目标（类别为 `kingpin`）。
- [ ] 置信度 > 0.5（合成数据预期 > 0.8）。
- [ ] bbox 坐标在图像范围内（0-640）。
- [ ] ONNX 与 PyTorch 结果一致（letterbox 预处理已修正；bbox 差异应在数像素内，conf 允许小幅差异）。

**🔴 特殊反馈点**：
- **未检测到目标**：
  1. 检查模型文件是否存在（`ls -lh best.onnx`）。
  2. 检查测试图像是否存在（`ls /tmp/kingpin_dummy/images/val/`）。
  3. 降低置信度阈值：`--conf 0.3`。
  4. 换一张测试图像重试。
- **ONNX 输出格式不支持**：检查 `export_onnx.py` 的 opset 版本（建议 12），重新导出。
- **ONNX 与 PyTorch bbox 不一致**：确认 `test_inference.py` 使用了 letterbox（保持宽高比、灰边 `(114,114,114)` 填充到 640x640），且后处理按 `pad_w/pad_h` 与 `scale` 反算回原图坐标。历史 bug 是直接 resize 导致坐标偏移，已修复。
- **推理速度慢**：CPU 推理约 50-100ms/张，正常。如需加速，使用 GPU 或 TensorRT。

---

## 3. Container 端调试流程

### 3.1 核心库构建

**目的**：在 Autoware 环境中编译核心算法库（纯 C++，无 ROS 依赖）。

**命令**（Container）：
```bash
docker exec -it aw_dev bash -lc '
  cd /home/aw/ws/autoware
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select trailer_docking_core
'
```

**预期输出**：
```
Starting >>> trailer_docking_core
Finished <<< trailer_docking_core [10.2s]

Summary: 1 package finished
```

**验证**：
```bash
docker exec aw_dev bash -lc 'ls /home/aw/ws/autoware/install/trailer_docking_core/lib/'
# 应输出：libtrailer_docking_core.so（动态库，约 56KB）

# 确认是 ELF 共享对象（动态库）而非 .a 静态库；容器内若无 `file`，用 `readelf -h`：
docker exec aw_dev bash -lc 'readelf -h /home/aw/ws/autoware/install/trailer_docking_core/lib/libtrailer_docking_core.so | head -3'
# 应输出：Type: DYN (Shared object file)，确认是动态库；若为 REL/RELOC 且体积大，多为静态库误建

docker exec aw_dev bash -lc 'ls /home/aw/ws/autoware/install/trailer_docking_core/include/'
# 应包含 trailer_docking_core/ 目录
```

docker exec aw_dev bash -lc 'ls /home/aw/ws/autoware/install/trailer_docking_core/include/'
# 应包含 trailer_docking_core/ 目录
```

**🔴 特殊反馈点**：
- **缺少 Eigen3**：如提示 `Could not find Eigen3`，在 Container 内安装：
  ```bash
  docker exec -it aw_dev bash
  apt-get update && apt-get install -y libeigen3-dev
  ```
- **编译警告**：当前代码有 unused 变量警告，不影响功能，后续优化。
- **库类型**：`CMakeLists.txt` 中 `add_library(${PROJECT_NAME} SHARED ...)` 保证产出 `.so` 动态库，供嵌入式集成动态链接；若误改为 `STATIC` 会产出 `.a`，闭环测试链接将失败。

---

### 3.2 单元测试

**目的**：验证核心运动学算法的正确性（直线倒车、转向、jackknife 检查、相对位姿计算）。

**命令**（Container）：
```bash
docker exec aw_dev bash -lc '
  cd /home/aw/ws/autoware
  source install/setup.bash
  
  # 编译测试
  g++ -std=c++17 \
    -I src/local-rtk/trailer_docking/trailer_docking_core/include \
    -I /usr/include/gtest \
    -o /tmp/test_kinematics \
    src/local-rtk/trailer_docking/trailer_docking_core/test/test_kinematics.cpp \
    src/local-rtk/trailer_docking/trailer_docking_core/src/kinematics.cpp \
    -lgtest -lgtest_main -pthread
  
  # 运行测试
  /tmp/test_kinematics
'
```

**预期输出**：
```
[==========] Running 4 tests from 1 test suite.
[----------] 4 tests from KinematicsTest
[ RUN      ] KinematicsTest.StraightLine
[       OK ] KinematicsTest.StraightLine (0 ms)
[ RUN      ] KinematicsTest.TurnWhileReversing
[       OK ] KinematicsTest.TurnWhileReversing (0 ms)
[ RUN      ] KinematicsTest.JackknifeCheck
[       OK ] KinematicsTest.JackknifeCheck (0 ms)
[ RUN      ] KinematicsTest.HitchRelativePose
[       OK ] KinematicsTest.HitchRelativePose (0 ms)
[----------] 4 tests from KinematicsTest (0 ms total)
[==========] 4 tests ran. (0 ms total)
[  PASSED  ] 4 tests.
```

**验证清单**：
- [ ] 4 个测试全部通过（`PASSED 4 tests`）。
- [ ] 无断言失败（`FAILED`）。

**🔴 特殊反馈点**：
- **缺少 gtest**：如提示 `fatal error: gtest/gtest.h: No such file or directory`，在 Container 内安装：
  ```bash
  docker exec -it aw_dev bash
  apt-get update && apt-get install -y libgtest-dev
  ```
- **测试失败**：检查运动学参数配置（`Config` 结构体中的 `L_t`, `L_r`, `beta_max`），参考 `test_kinematics.cpp` 中的注释。

---

### 3.3 端到端闭环测试

**目的**：验证完整核心算法链路收敛：`mock 感知 → 规划 → 控制 → 运动学 → 状态机`，模拟"tractor 倒go 对齐静止 trailer 挂口"单场景。这是算法闭环跑通的关键判据（纯 C++，无 ROS 依赖）。

**命令**（Container）：
```bash
docker exec aw_dev bash -lc '
  cd /home/aw/ws/autoware
  source install/setup.bash

  # 编译闭环测试（链接已构建的核心库）
  g++ -std=c++17 \
    -I src/local-rtk/trailer_docking/trailer_docking_core/include \
    -o /tmp/test_docking_loop \
    src/local-rtk/trailer_docking/trailer_docking_core/test/test_docking_loop.cpp \
    -L install/trailer_docking_core/lib -ltrailer_docking_core \
    -Wl,-rpath,/home/aw/ws/autoware/install/trailer_docking_core/lib

  # 运行测试
  /tmp/test_docking_loop
'
```

**预期输出**：
```
Closed-loop docking simulation
  final_dist=0.03252 m
  final_bearing=0.00583547 rad
  final_beta=-0.286068 rad
  fsm_state=near
```

**验证清单**：
- [ ] `final_dist < 0.4`（`cfg.align_dist`）：挂口距离收敛到对齐容差内。
- [ ] `|final_bearing| < 0.052`（`cfg.align_yaw_tol`）：航向偏差收敛。
- [ ] `final_beta` 在 `(-0.9, 0.9)` 内（`cfg.beta_max`）：全程无 jackknife。
- [ ] `fsm_state` 经历 `far → near`，最终在 `near` 附近触发对齐停车。
- [ ] 进程退出码为 0（`echo $?` 应输出 `0`）。

**🔴 特殊反馈点**：
- **`Planner rejected ...` / `JACKKNIFE_RISK`**：若在第 ~127 步附近报 jackknife 违规，通常是 planner 未对 bearing 做归一化。当挂口位于车体后方时 `bearing≈±π`，最短旋转方向判断会反向、转向符号出错。确认 `planner.cpp` 中调用了 `wrapAngle(bearing)` 后再进入控制律。
- **`symbol lookup error` 或运行即崩溃**：多为动态库路径未找到。确认已 `source install/setup.bash`，或显式加 `-Wl,-rpath` 指向 `install/trailer_docking_core/lib`。
- **链接报 `undefined reference`**：确认先执行了 3.1 核心库构建，且 `-ltrailer_docking_core` 在源文件之后。
- **数值与上面示例略有出入**：属正常（浮点/步长），只要满足验证清单阈值即判定通过。

---

## 4. 闭环验证清单

完成以下所有步骤，确认闭环跑通：

### Host 端
- [ ] **数据集生成**：`/tmp/kingpin_dummy/` 包含 120 张图像 + 标签。
- [ ] **模型训练**：`/tmp/runs/detect/runs/kingpin/weights/best.pt` 存在，`mAP50 > 0.9`。
- [ ] **ONNX 导出**：`/tmp/runs/detect/runs/kingpin/weights/best.onnx` 存在。
- [ ] **推理测试**：检测到 kingpin，置信度 > 0.5。

### Container 端
- [ ] **核心库构建**：`install/trailer_docking_core/lib/libtrailer_docking_core.so` 存在。
- [ ] **单元测试**：4 个测试全部通过。
- [ ] **端到端闭环测试**：`test_docking_loop` 退出码 0，`final_dist < 0.4`，`|final_bearing| < 0.052`，无 jackknife。

### 一键验证脚本（可选）

创建 `/tmp/verify_pipeline.sh`：
```bash
#!/bin/bash
set -e

echo "=== 验证数据集 ==="
[ -f /tmp/kingpin_dummy/kingpin.yaml ] && echo "✅ 数据集存在" || (echo "❌ 数据集缺失" && exit 1)

echo "=== 验证训练权重 ==="
[ -f /tmp/runs/detect/runs/kingpin/weights/best.pt ] && echo "✅ best.pt 存在" || (echo "❌ best.pt 缺失" && exit 1)

echo "=== 验证 ONNX ==="
[ -f /tmp/runs/detect/runs/kingpin/weights/best.onnx ] && echo "✅ best.onnx 存在" || (echo "❌ best.onnx 缺失" && exit 1)

echo "=== 验证核心库 ==="
docker exec aw_dev test -f /home/aw/ws/autoware/install/trailer_docking_core/lib/libtrailer_docking_core.so && \
  echo "✅ 核心库存在" || (echo "❌ 核心库缺失" && exit 1)

echo "=== 端到端闭环测试 ==="
docker exec aw_dev bash -lc '
  cd /home/aw/ws/autoware && source install/setup.bash
  g++ -std=c++17 -I src/local-rtk/trailer_docking/trailer_docking_core/include \
    -o /tmp/test_docking_loop \
    src/local-rtk/trailer_docking/trailer_docking_core/test/test_docking_loop.cpp \
    -L install/trailer_docking_core/lib -ltrailer_docking_core \
    -Wl,-rpath,/home/aw/ws/autoware/install/trailer_docking_core/lib
  /tmp/test_docking_loop
' && echo "✅ 闭环测试通过" || (echo "❌ 闭环测试失败" && exit 1)

echo "=== 运行推理测试 ==="
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking
/tmp/gate_test_venv/bin/python3 scripts/test_inference.py \
  --model /tmp/runs/detect/runs/kingpin/weights/best.onnx \
  --image /tmp/kingpin_dummy/images/val/kingpin_0096.jpg \
  --conf 0.5

echo ""
echo "🎉 闭环验证通过！"
```

运行：
```bash
chmod +x /tmp/verify_pipeline.sh
/tmp/verify_pipeline.sh
```

---

## 5. 常见问题与特殊反馈点

### Q1: 训练时提示 "CUDA not available"

**原因**：Host 无 GPU 或 CUDA 驱动未安装。

**解决**：使用 `--device cpu` 参数，当前脚本已默认使用 CPU。

---

### Q2: ONNX 导出后推理结果与 PyTorch 不一致

**原因**：预处理或后处理差异。

**排查步骤**：
1. 检查 `test_inference.py` 中的预处理逻辑（resize, normalize, BGR→RGB）。
2. 对比 `.pt` 和 `.onnx` 在同一输入下的输出（使用 `onnxruntime` 和 `ultralytics` 分别推理）。
3. 如差异 > 5%，重新导出 ONNX 并检查 opset 版本。

---

### Q3: Container 内编译失败，提示 "colcon: command not found"

**原因**：未 source ROS 2 环境。

**解决**：
```bash
docker exec -it aw_dev bash -lc '
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select trailer_docking_core
'
```

---

### Q4: 单元测试失败，断言错误

**排查步骤**：
1. 检查 `Config` 中的参数（`L_t=3.0`, `L_r=5.0`, `beta_max=0.9`）。
2. 检查运动学公式实现（`kinematics.cpp` 中的 `stepKinematics` 函数）。
3. 参考测试注释中的数学推导，验证计算过程。

---

### Q5: 推理速度太慢（> 200ms/张）

**原因**：CPU 推理或模型过大。

**优化方案**：
1. **使用 GPU**：修改 `--device 0`（需 CUDA 环境）。
2. **模型量化**：使用 ONNX 量化工具（`onnxruntime.quantization`）。
3. **TensorRT 加速**：在 Orin 上构建 TensorRT engine（需 NVIDIA 工具链）。

---

### Q6: 闭环测试在第 ~127 步报 JACKKNIFE_RISK（历史已修复，留档）

**现象**：`test_docking_loop` 输出 `Jackknife constraint violated at step 127, beta=...`，或 planner 直接返回 `JACKKNIFE_RISK`。

**根因**：tractor 倒go 对齐静止 trailer 时，挂口常位于车体后方，`hitchRelativePose` 计算出的 `bearing≈±π`。planner 控制律直接用未归一化的 bearing 计算 `delta = bearing * 0.5`，当 bearing 跨越 `±π` 边界时符号翻转，转向方向与期望相反，铰接角 `beta` 迅速增大直至超过 `beta_max`（约 51°），触发 jackknife。

**修复**：`planner.cpp` 增加 `wrapAngle()` 函数，在控制律前将 bearing 归一化到 `(-π, π]`：
```cpp
hitchRelativePose(s, hitch, dist, bearing);
bearing = wrapAngle(bearing);  // 关键修复
```

**验证**：修复后闭环在第 88 步收敛，`final_dist≈0.033m`，`final_beta≈-0.286rad`，全程 `|beta| < beta_max`。

**排查清单**（若复现）：
1. 确认 `trailer_docking_core/src/planner.cpp` 中 `planGeometricReverse` 循环内调用了 `wrapAngle(bearing)`。
2. 确认 `kinematics.cpp` 的 `stepKinematics` 对 `theta`、`beta` 做了 `wrap` 归一化。
3. 检查 `Config::beta_max`（默认 0.9 rad ≈ 51°）是否与车辆实际铰接角限制一致。

---

## 附录：完整命令速查表

### Host 端
```bash
# 1. 生成数据集
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking
/tmp/gate_test_venv/bin/python3 training/generate_dummy_dataset.py --output /tmp/kingpin_dummy

# 2. 训练模型
/tmp/gate_test_venv/bin/python3 training/train_kingpin.py --data /tmp/kingpin_dummy/kingpin.yaml --epochs 30 --device cpu

# 3. 导出 ONNX
/tmp/gate_test_venv/bin/python3 training/export_onnx.py --weights /tmp/runs/detect/runs/kingpin/weights/best.pt

# 4. 推理测试
/tmp/gate_test_venv/bin/python3 scripts/test_inference.py --model /tmp/runs/detect/runs/kingpin/weights/best.onnx --image /tmp/kingpin_dummy/images/val/kingpin_0096.jpg
```

### Container 端
```bash
# 1. 构建核心库
docker exec -it aw_dev bash -lc 'cd /home/aw/ws/autoware && source /opt/ros/jazzy/setup.bash && colcon build --packages-select trailer_docking_core'

# 2. 运行单元测试
docker exec aw_dev bash -lc 'cd /home/aw/ws/autoware && source install/setup.bash && g++ -std=c++17 -I src/local-rtk/trailer_docking/trailer_docking_core/include -o /tmp/test_kinematics src/local-rtk/trailer_docking/trailer_docking_core/test/test_kinematics.cpp src/local-rtk/trailer_docking/trailer_docking_core/src/kinematics.cpp -lgtest -lgtest_main -pthread && /tmp/test_kinematics'

# 3. 端到端闭环测试
docker exec aw_dev bash -lc 'cd /home/aw/ws/autoware && source install/setup.bash && g++ -std=c++17 -I src/local-rtk/trailer_docking/trailer_docking_core/include -o /tmp/test_docking_loop src/local-rtk/trailer_docking/trailer_docking_core/test/test_docking_loop.cpp -L install/trailer_docking_core/lib -ltrailer_docking_core -Wl,-rpath,/home/aw/ws/autoware/install/trailer_docking_core/lib && /tmp/test_docking_loop'
```

---

**文档维护**：如遇问题或改进建议，请更新本文档并标注修改日期。
