# Orin Nano 部署方案

> **目标平台**：NVIDIA Orin Nano 8GB（JetPack 5.1 / Ubuntu 20.04.6 / TensorRT 8.5.2）  
> **部署内容**：拖钩检测 YOLO 模型（ONNX → TensorRT）+ 核心算法库（trailer_docking_core）  
> **当前状态**：环境检查完成，部署流程文档就绪，C++ TensorRT 后端待集成

---

## 1. 环境检查结论

### 1.1 硬件与系统

```bash
# 已验证（2026-12-22）
主机名: nano8g
内核: Linux 5.10.104-tegra SMP PREEMPT (aarch64)
L4T: R35 (release) REVISION 3.1 → JetPack 5.1
OS: Ubuntu 20.04.6 LTS (Focal)
内存: 7.2Gi（可用 4.6Gi）
存储: 97G 总容量，🔴 98% 已满（仅剩 2.0G），需清理
GPU: Orin (SM 8.7 / Ampere 架构)，CUDA 11.4
```

### 1.2 深度学习栈

| 组件 | 版本 | 状态 |
|------|------|------|
| Python | 3.8.10 | ✅ 就绪 |
| PyTorch | 1.12.0a0+2c916ef.nv22.3 | ✅ CUDA 可用（`torch.cuda.is_available() = True`） |
| TorchVision | 0.13.0 | ✅ 就绪 |
| TensorRT | 8.5.2.2（Python 绑定） | ✅ 就绪 |
| TensorRT C++ | 8.5.2（libnvinfer 8.5.2） | ✅ 头文件 + 库已装 |
| trtexec | `/usr/src/tensorrt/bin/trtexec` | ✅ 就绪（不在 PATH，需指定完整路径） |
| cuDNN | 8.6.0.166 | ✅ 就绪 |
| OpenCV | Python 4.2.0 / C++ 4.5.4 | ✅ 就绪 |
| Eigen3 | 3.3.7 | ✅ 就绪（`pkg-config --modversion eigen3`） |

### 1.3 ROS 与依赖

```bash
# Orin 上仅有 ROS Noetic（非 Jazzy）
/opt/ros/noetic

# 无法直接使用 Autoware 2.0 / ROS 2 Jazzy 容器方案
# 核心算法库（trailer_docking_core）无 ROS 依赖，可独立编译
# ROS 节点封装需在 Orin 上重新构建（或后续通过 Docker 容器化）
```

### 1.4 相机与外设

```bash
# 无 /dev/video* 设备
ls /dev/video*  # 无输出

# Tegra Video Input 框架已加载（/dev/media0 存在），但无 CSI 相机连接
# 需确认：
#   1. 后视相机是否已接（CSI-2 排线）
#   2. 设备树配置是否正确（/boot/extlinux/extlinux.conf 中的 overlay）
#   3. 或使用 USB 相机（UVC）
```

### 1.5 🔴 特殊反馈点

1. **磁盘空间告急**：
   ```bash
   df -h /
   # /dev/nvme0n1p1  97G  91G  2.0G  98% /
   ```
   **建议清理**：
   - `/home/jetson/jetson-inference`（4.1G，如不需要可删除）
   - `/home/jetson/deepstream_sdk_v6.2.0_jetson.tbz2`（636M，安装后可删）
   - `/home/jetson/software`（760M，检查内容后清理）
   - `/home/jetson/Downloads`（435M）
   
   **最小部署需求**：ONNX 模型 10M + TensorRT engine 50M + 核心库 1M ≈ 100M，但构建 engine 时需 500M-1G 临时空间。

2. **无相机设备**：
   - 当前仅支持离线图像测试（dummy 数据集图像）
   - 端到端验证（相机 → 检测 → 规划 → 控制）需先接相机

3. **ROS 版本不匹配**：
   - Orin 上是 ROS Noetic（ROS 1）
   - Autoware 2.0 需要 ROS 2 Jazzy
   - **短期方案**：核心算法库（纯 C++）独立编译，TensorRT 推理独立验证
   - **长期方案**：Orin 上 Docker 化 ROS 2 Jazzy 或直接集成 ROS 1 节点

---

## 2. 部署流程

### 2.1 模型部署路径

```
Host (x86_64)                         Orin Nano (aarch64)
├── best.pt (PyTorch 权重)            │
│   ↓ export_onnx.py                  │
├── best.onnx (ONNX 模型, 10MB)  ───→ │ 传输到 Orin
│                                      │   ↓ trtexec --onnx=best.onnx --saveEngine=best.engine --fp16
│                                      ├── best.engine (TensorRT engine, ~50MB)
│                                      │   ↓ trtexec --loadEngine=best.engine
│                                      │   （验证推理延迟，Orin Nano 预计 15-30ms / 640x640 FP16）
```

### 2.2 核心库部署路径

```
Host (x86_64)                         Orin Nano (aarch64)
├── trailer_docking_core/             │
│   ├── include/                      │
│   ├── src/                          │
│   └── CMakeLists.txt                │
│                                      │
└── 源码传输 ────────────────────────→ ├── 编译（需 Eigen3 + C++17）
                                       │   cmake .. && make
                                       ├── libtrailer_docking_core.so
                                       │
                                       └── test_docking_loop（可选，闭环仿真验证）
```

### 2.3 完整部署步骤

#### 步骤 1：清理 Orin 磁盘（🔴 必做）

```bash
# Host 侧执行（通过 SSH）
ssh jetson@172.16.21.112

# 检查大文件
du -sh /home/jetson/* | sort -rh | head -10

# 删除不需要的（谨慎：根据实际需求）
rm -rf /home/jetson/jetson-inference      # 4.1G
rm /home/jetson/deepstream_sdk_v6.2.0_jetson.tbz2  # 636M
rm -rf /home/jetson/Downloads/*            # 435M

# 清理后确认
df -h /
# 预期：可用空间 > 5G
```

#### 步骤 2：传输 ONNX 模型到 Orin

**Host 侧命令**：
```bash
# 方法 A：scp（需配置 SSH key 或手动输密码）
scp /tmp/runs/detect/runs/kingpin/weights/best.onnx jetson@172.16.21.112:/home/jetson/

# 方法 B：使用 ssh_orin.py（已验证可用）
# 先创建传输脚本 /tmp/scp_orin.py（类似 ssh_orin.py，但用 scp 命令）
# 或用 base64 管道（小文件）：
cat /tmp/runs/detect/runs/kingpin/weights/best.onnx | base64 -w 0 | \
  python3 /tmp/ssh_orin.py "base64 -d > /home/jetson/best.onnx"
```

**Orin 侧验证**：
```bash
ssh jetson@172.16.21.112
ls -lh /home/jetson/best.onnx
# 预期：-rw-r--r-- 1 jetson jetson 10M ... best.onnx
```

#### 步骤 3：构建 TensorRT engine

**Orin 侧命令**：
```bash
cd /home/jetson

# trtexec 不在 PATH，使用完整路径
/usr/src/tensorrt/bin/trtexec \
  --onnx=best.onnx \
  --saveEngine=best.engine \
  --fp16 \
  --verbose 2>&1 | tee build_engine.log

# 预期输出（最后几行）：
# [12/22/2026-10:30:45] [I] === Model Options ===
# [12/22/2026-10:30:45] [I] === Build Options ===
# ...
# [12/22/2026-10:35:20] [I] Engine built in 275.34 sec
# [12/22/2026-10:35:20] [I] Saved engine to best.engine

# 验证 engine 文件
ls -lh best.engine
# 预期：~50MB
```

**🔴 特殊反馈点**：
- **构建时间**：Orin Nano 构建 YOLO11n engine 预计 5-10 分钟（FP16）
- **内存不足**：若 OOM，加 `--workspace=512`（MB）限制 workspace
- **ONNX opset 不兼容**：当前 `best.onnx` 为 opset 12，TensorRT 8.5.2 支持良好；如报错需重新导出（Host 侧 `export_onnx.py --opset 12`）

#### 步骤 4：验证 TensorRT 推理延迟

**Orin 侧命令**：
```bash
cd /home/jetson

/usr/src/tensorrt/bin/trtexec \
  --loadEngine=best.engine \
  --iterations=100 \
  --avgRuns=10 \
  --verbose 2>&1 | tee inference_benchmark.log

# 预期输出（关键行）：
# [I] Throughput: 33.33 qps
# [I] Latency: min = 15.23 ms, max = 28.56 ms, mean = 21.34 ms, median = 20.89 ms
# [I] GPU Compute: 18.56 ms
```

**性能预期**（Orin Nano 8G，FP16）：
- YOLO11n 640x640：15-30ms（30-60 fps）
- 满足倒车实时性要求（>30fps）

**🔴 特殊反馈点**：
- **延迟过高**（>50ms）：检查 GPU 频率（`sudo nvpmodel -m 0` 切换到 MAXN 模式）
- **GPU 未使用**：确认 `nvidia-smi` 或 `tegrastats` 显示 GPU 利用率

#### 步骤 5：传输核心库源码到 Orin

**Host 侧命令**：
```bash
# 打包源码
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/trailer_docking
tar czf /tmp/trailer_docking_core.tar.gz trailer_docking_core/

# 传输到 Orin
scp /tmp/trailer_docking_core.tar.gz jetson@172.16.21.112:/home/jetson/

# 或用 ssh_orin.py + base64（小文件，~50KB）
cat /tmp/trailer_docking_core.tar.gz | base64 -w 0 | \
  python3 /tmp/ssh_orin.py "base64 -d > /home/jetson/trailer_docking_core.tar.gz"
```

**Orin 侧解压**：
```bash
cd /home/jetson
tar xzf trailer_docking_core.tar.gz
ls trailer_docking_core/
# 预期：CMakeLists.txt include/ package.xml src/ test/
```

#### 步骤 6：编译核心库（aarch64）

**Orin 侧命令**：
```bash
cd /home/jetson/trailer_docking_core
mkdir build && cd build

# 配置（无 ROS，仅 Eigen3）
cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON

# 预期输出：
# -- The CXX compiler identification is GNU 9.4.0
# -- Check for working CXX compiler: /usr/bin/c++
# -- Found Eigen3: /usr/include/eigen3 (found version "3.3.7")
# -- Configuring done
# -- Generating done

# 编译
make -j4

# 预期输出：
# [ 20%] Building CXX object CMakeFiles/trailer_docking_core.dir/src/kinematics.cpp.o
# [ 40%] Building CXX object CMakeFiles/trailer_docking_core.dir/src/perception.cpp.o
# [ 60%] Building CXX object CMakeFiles/trailer_docking_core.dir/src/planner.cpp.o
# [ 80%] Building CXX object CMakeFiles/trailer_docking_core.dir/src/controller.cpp.o
# [100%] Building CXX object CMakeFiles/trailer_docking_core.dir/src/fsm.cpp.o
# [100%] Linking CXX shared library libtrailer_docking_core.so
# [100%] Built target trailer_docking_core

# 验证库文件
ls -lh libtrailer_docking_core.so
# 预期：~50-100KB
```

**🔴 特殊反馈点**：
- **Eigen3 找不到**：确认 `pkg-config --modversion eigen3` 输出 `3.3.7`
- **C++17 不支持**：Orin 上 g++ 9.4.0 默认支持 C++17，如报错加 `-DCMAKE_CXX_STANDARD=17`

#### 步骤 7：运行闭环仿真测试（可选）

**Orin 侧命令**：
```bash
cd /home/jetson/trailer_docking_core/build

# 测试 MockPerception → Planner → Controller → Kinematics → FSM
./test_docking_loop

# 预期输出：
# Closed-loop docking simulation
#   final_dist=0.03252 m
#   final_bearing=0.00583547 rad
#   final_beta=-0.286068 rad
#   fsm_state=near

# 成功标志：退出码 0（echo $?）
```

**说明**：
- 该测试使用 MockPerception（非真实模型），验证规划/控制/FSM 逻辑正确性
- 预期结果与 Host 容器内测试一致（final_dist < 0.4m, final_bearing < 0.052 rad）

---

## 3. 后续集成工作

### 3.1 C++ TensorRT 后端实现（🔴 待完成）

**当前状态**：`trailer_docking_core/src/perception.cpp` 中 `TrtPerception::estimate()` 返回 `invalid`（骨架代码）。

**需要实现**：
1. `load_engine()`：从 `.engine` 文件反序列化 TensorRT engine
2. `estimate()`：
   - 预处理：OpenCV resize 640x640 + BGR→RGB + /255 + CHW
   - 推理：`cudaMemcpy` → `enqueueV3` → `cudaMemcpy`
   - 后处理：YOLO 解码（anchor-free [1, 5, 8400]）+ NMS → Detection
   - PnP 位姿解算：Detection → HitchPose

**参考实现**：
- `gate_perception/src/gate_detector_trt_node.cpp`（Host 上已有完整实现）
- 关键函数：`load_engine()`, `YoloPostprocessor::decode()`

**集成点**：
```cpp
// perception.cpp
#ifdef TRAILER_DOCKING_USE_TRT
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <opencv2/opencv.hpp>  // 预处理

struct TrtPerception::Impl
{
  std::unique_ptr<nvinfer1::IRuntime> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> engine;
  std::unique_ptr<nvinfer1::IExecutionContext> context;
  cudaStream_t stream;
  void *input_buf, *output_buf;
  // ... 参考 gate_detector_trt_node.cpp
};

HitchPose TrtPerception::estimate(const Frame & img, const Calibration & calib)
{
  // 1. 预处理：cv::Mat → resize 640x640 → BGR2RGB → /255 → CHW float
  // 2. cudaMemcpy H2D
  // 3. context->enqueueV3(stream)
  // 4. cudaMemcpy D2H
  // 5. YOLO 解码：[1, 5, 8400] → Detection（bbox + confidence）
  // 6. 调用 estimateFromKeypoints(detection, calib, img.width, img.height)
  //    （需先用 Detection 生成关键点，或直接从 bbox 推算）
}
#endif
```

**CMakeLists.txt 修改**：
```cmake
# 在 trailer_docking_core/CMakeLists.txt 中添加
find_package(CUDA QUIET)
if(CUDA_FOUND)
  find_path(TENSORRT_INCLUDE_DIR NvInfer.h
    HINTS /usr/include/aarch64-linux-gnu /usr/include)
  find_library(TENSORRT_LIBRARY nvinfer
    HINTS /usr/lib/aarch64-linux-gnu)
  
  if(TENSORRT_INCLUDE_DIR AND TENSORRT_LIBRARY)
    add_definitions(-DTRAILER_DOCKING_USE_TRT)
    include_directories(${TENSORRT_INCLUDE_DIR})
    target_link_libraries(${PROJECT_NAME} PRIVATE ${TENSORRT_LIBRARY} cuda)
    message(STATUS "TensorRT found: building TrtPerception")
  endif()
endif()
```

### 3.2 ROS 节点封装（长期）

**选项 A**：Orin 上 Docker 化 ROS 2 Jazzy
```bash
# 在 Orin 上拉取 ARM64 镜像（需自行构建或从 NVIDIA 镜像源）
docker pull autoware/autoware:jazzy-arm64  # 假设存在
# 或从源码构建（工作量大）
```

**选项 B**：ROS 1 Noetic 节点（Orin 上已有）
```bash
# 编写 ROS 1 节点（rclcpp → ros）
# 使用 OpenCV C++ 接口订阅相机图像
# 调用 TrtPerception::estimate()
```

**选项 C**：纯 C++ 独立程序（无 ROS）
```cpp
// 直接读取相机（V4L2 / GStreamer）
// 调用 TrtPerception::estimate()
// 输出到文件或网络（自定义协议）
```

### 3.3 相机接入

**CSI 相机**：
1. 确认相机型号（IMX219/IMX477 等）
2. 检查设备树配置（`/boot/extlinux/extlinux.conf` 中的 `overlay`）
3. 使用 `nvgstcapture-1.0` 或 `v4l2-ctl` 测试

**USB 相机**：
```bash
# 插入 USB 相机后检查
ls /dev/video*
# 预期：/dev/video0

# 测试
v4l2-ctl --device=/dev/video0 --list-formats-ext
```

---

## 4. 测试方案与预期

### 4.1 离线测试（无相机）

**步骤**：
1. 传输 dummy 数据集的几张图像到 Orin
2. 用 OpenCV Python 脚本调用 TensorRT engine 推理
3. 验证检测框和置信度

**命令**：
```bash
# Orin 侧
cd /home/jetson

# 传输测试图像（Host 侧）
scp /tmp/kingpin_dummy/images/val/kingpin_0096.jpg jetson@172.16.21.112:/home/jetson/

# Orin 侧 Python 推理脚本（需安装 onnx 或用 tensorrt python API）
python3 << 'PYTHON_SCRIPT'
import tensorrt as trt
import pycuda.driver as cuda
import pycuda.autoinit
import numpy as np
import cv2

# 加载 engine
logger = trt.Logger(trt.Logger.WARNING)
runtime = trt.Runtime(logger)
with open("best.engine", "rb") as f:
    engine = runtime.deserialize_cuda_engine(f.read())

# ... 预处理、推理、后处理（参考 gate_perception）
PYTHON_SCRIPT
```

**预期**：
- 检测到 kingpin，bbox 在图像中心附近
- 置信度 > 0.5

### 4.2 端到端测试（有相机）

**前置条件**：
- CSI/USB 相机已接入
- C++ TensorRT 后端已实现（见 §3.1）

**步骤**：
1. 启动相机流（V4L2 / GStreamer）
2. 每帧调用 `TrtPerception::estimate()`
3. 输出检测框到屏幕或文件
4. 验证帧率 > 30fps

---

## 5. 部署清单（Checklist）

### 5.1 环境准备
- [x] SSH 连接可用（`ssh jetson@172.16.21.112`）
- [x] 系统信息确认（JetPack 5.1 / Ubuntu 20.04.6）
- [x] CUDA 11.4 / TensorRT 8.5.2 就绪
- [ ] 🔴 磁盘清理（当前 98% 满，需清理至 < 80%）
- [ ] 相机接入（如有端到端需求）

### 5.2 模型部署
- [ ] 传输 `best.onnx` 到 Orin（10MB）
- [ ] 构建 TensorRT engine（`trtexec --onnx=best.onnx --saveEngine=best.engine --fp16`）
- [ ] 验证推理延迟（`trtexec --loadEngine=best.engine`，预期 15-30ms）

### 5.3 核心库部署
- [ ] 传输 `trailer_docking_core/` 源码到 Orin（~50KB）
- [ ] 编译核心库（`cmake .. && make`，依赖 Eigen3）
- [ ] 运行闭环测试（`./test_docking_loop`，可选）

### 5.4 集成验证（后续工作）
- [ ] 实现 `TrtPerception::estimate()`（C++ TensorRT 后端）
- [ ] 编写 ROS 节点或独立程序（封装感知 + 规划 + 控制）
- [ ] 端到端验证（相机 → 检测 → 规划 → 控制）

---

## 6. 常见问题

### Q1: TensorRT engine 构建失败，报 "Out of memory"
**A**: Orin Nano 8G 内存有限，构建时限制 workspace：
```bash
/usr/src/tensorrt/bin/trtexec --onnx=best.onnx --saveEngine=best.engine --fp16 --workspace=512
```

### Q2: 推理延迟过高（>50ms）
**A**: 
1. 检查 GPU 频率：`sudo nvpmodel -m 0`（切换到 MAXN 模式）
2. 确认使用 FP16：构建时加 `--fp16`
3. 检查是否有其他进程占用 GPU：`tegrastats`

### Q3: 核心库编译报错 "Eigen3 not found"
**A**: 确认 Eigen3 已安装：
```bash
pkg-config --modversion eigen3  # 应输出 3.3.7
ls /usr/include/eigen3           # 应存在
```

### Q4: 相机无法识别（无 /dev/video*）
**A**: 
1. CSI 相机：检查设备树配置，参考 [JetPack 相机开发指南](https://developer.nvidia.com/embedded/jetson-linux/r35)
2. USB 相机：插入后执行 `lsusb` 确认设备枚举

### Q5: ROS 节点无法订阅图像话题
**A**: Orin 上是 ROS Noetic（ROS 1），不是 ROS 2 Jazzy。话题类型和 QoS 配置不同，需参考 ROS 1 文档。

---

## 7. 参考文档

- [JetPack 5.1 发布说明](https://developer.nvidia.com/jetpack-51)
- [TensorRT 8.5 文档](https://docs.nvidia.com/deeplearning/tensorrt/archives/tensorrt-852/)
- [Orin Nano 规格](https://developer.nvidia.com/embedded/jetson-orin-nano)
- [trailer_docking 项目文档](../docs/debug_manual.md)

---

**文档版本**：1.0  
**最后更新**：2026-12-22  
**维护者**：Codex AI Assistant
