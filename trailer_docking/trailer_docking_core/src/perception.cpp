// 拖钩感知后端实现。
//
// Mock 后端在头文件内联实现（无外部依赖）。
// Onnx/Trt 后端在此处实现，但开发机无 onnxruntime/tensorrt 时，
// CMake 会跳过编译，只保留 Mock（保证 colcon build 不因缺依赖失败）。

#include "trailer_docking_core/perception.hpp"

#include <cmath>
#include <vector>

// 可选：onnxruntime（开发机/宿主推理）。
// 若 CMake 未找到 onnxruntime，则不编译 OnnxPerception 实现。
#ifdef TRAILER_DOCKING_USE_ONNX
#include <onnxruntime_cxx_api.h>
#endif

// 可选：TensorRT（Orin 部署）。
#ifdef TRAILER_DOCKING_USE_TRT
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#endif

namespace trailer_docking
{

// ---------------- PnP 位姿解算（单目 + 已知物理尺寸） ----------------
namespace
{

// 简化 PnP：已知拖钩物理尺寸（销直径/高度）+ 相机内参，
// 从 2D 关键点反解 6D 位姿（平移 + 朝向）。
//
// 实际工业级 PnP 需要 OpenCV solvePnP 或 Eigen 自定义优化。
// 这里给出骨架：假设拖钩是"竖直圆柱销"，已知直径 d、高度 h，
// 从图像中销中心 (cx, cy) 和销顶 (tx, ty) 推算距离和朝向。
//
// 距离估算（针孔模型）：
//   销顶-销底在图像上的投影高度差 Δy_pixel 与物理高度 h 的关系：
//   Δy_pixel ≈ f * h / Z  （Z 为深度，f 为焦距像素数）
//   → Z ≈ f * h / Δy_pixel
//
// 朝向估算：
//   销顶-销底连线的方向反映销的倾斜，可推算 pitch/roll。
//
// 首版简化：假设销竖直（pitch/roll≈0），只解距离 Z 和方位角。
HitchPose estimateFromKeypoints(
  const Detection & det, const Calibration & calib, uint32_t img_w, uint32_t img_h)
{
  HitchPose pose;
  pose.valid = true;
  pose.confidence = det.confidence;

  // 提取焦距（假设 fx≈fy）
  const double fx = calib.K[0];
  const double fy = calib.K[4];
  const double cx = calib.K[2];
  const double cy = calib.K[5];

  // 销中心像素坐标
  const double px = det.keypoint_center[0] * img_w;
  const double py = det.keypoint_center[1] * img_h;
  // 销顶像素坐标
  const double tx = det.keypoint_top[0] * img_w;
  const double ty = det.keypoint_top[1] * img_h;

  // 销顶-销底在图像上的投影高度差（像素）
  const double delta_y_pixel = std::fabs(ty - py);

  if (delta_y_pixel < 1.0) {
    // 关键点太近，无法可靠估距
    pose.valid = false;
    return pose;
  }

  // 距离估算：Z ≈ fy * h / Δy_pixel
  // （销物理高度 h 已知，fy 为焦距像素数）
  const double Z = fy * calib.kingpin_height / delta_y_pixel;

  // 反投影到相机系：x_cam = (px - cx) * Z / fx, y_cam = (py - cy) * Z / fy
  const double x_cam = (px - cx) * Z / fx;
  const double y_cam = (py - cy) * Z / fy;
  const double z_cam = Z;

  // 相机系 → 车体系（简化：假设相机光轴平行于车体 x 轴，忽略外参旋转）
  // 实际应使用 T_veh_cam 链式变换，但首版假设相机安装在车体后部，
  // 光轴朝后（-x 方向），相机系 z 轴指向车体 -x，相机系 x 轴指向车体 -y。
  // 这里先用简化的轴对齐变换（后续可升级为完整外参）：
  //   x_veh = -z_cam + cam_x
  //   y_veh = -x_cam + cam_y
  //   z_veh = y_cam + cam_z
  pose.x = -z_cam + calib.cam_x;
  pose.y = -x_cam + calib.cam_y;
  pose.z = y_cam + calib.cam_z;

  // 距离（水平）
  pose.d_center = std::hypot(pose.x, pose.y);

  // 朝向：首版简化为 0（假设挂车直线对齐）
  // 实际应从关键点连线或检测结果推算。
  pose.roll = 0.0;
  pose.pitch = 0.0;
  pose.yaw = 0.0;

  return pose;
}

}  // namespace

// ---------------- ONNX 后端实现 ----------------
#ifdef TRAILER_DOCKING_USE_ONNX
struct OnnxPerception::Impl
{
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "trailer_docking_onnx"};
  Ort::SessionOptions session_options;
  std::unique_ptr<Ort::Session> session;
  std::string input_name{"images"};
  std::string output_name{"output0"};
  int input_size{640};  // 与 export_onnx.py --imgsz 一致
  int num_classes{1};
};

OnnxPerception::OnnxPerception(const std::string & model_path, const Calibration & calib)
: calib_(calib)
{
  impl_ = std::make_unique<Impl>();
  impl_->session = std::make_unique<Ort::Session>(impl_->env, model_path.c_str(),
                                                   impl_->session_options);
  // 读取输入输出信息
  auto input_count = impl_->session->GetInputCount();
  auto output_count = impl_->session->GetOutputCount();
  if (input_count > 0 && output_count > 0) {
    impl_->input_name = impl_->session->GetInputNameAllocated(0,
        Ort::Allocator::GetDefault(impl_->env)).get();
    impl_->output_name = impl_->session->GetOutputNameAllocated(0,
        Ort::Allocator::GetDefault(impl_->env)).get();
  }
}

OnnxPerception::~OnnxPerception() = default;

HitchPose OnnxPerception::estimate(const Frame & img, const Calibration & calib)
{
  // 预处理：resize + BGR→RGB + /255 + CHW
  // （实际应使用 OpenCV resize，此处假设 img 已经是 640x640 RGB float）
  // ... 推理逻辑 ...
  // 后处理：YOLO 输出解码 + NMS → Detection → PnP → HitchPose
  // 首版简化：假设只有一个检测，直接调 estimateFromKeypoints。
  HitchPose pose;
  pose.valid = false;
  if (!last_dets_.empty()) {
    pose = estimateFromKeypoints(last_dets_[0], calib, img.width, img.height);
  }
  return pose;
}
#endif  // TRAILER_DOCKING_USE_ONNX

// ---------------- TensorRT 后端实现 ----------------
#ifdef TRAILER_DOCKING_USE_TRT
struct TrtPerception::Impl
{
  // TRT 运行时、引擎、上下文、流、输入输出缓冲等
  // （参考 gate_perception/src/gate_detector_trt_node.cpp 的 load_engine）
};

TrtPerception::TrtPerception(const std::string & engine_path, const Calibration & calib)
: calib_(calib)
{
  impl_ = std::make_unique<Impl>();
  // load_engine(engine_path)
}

TrtPerception::~TrtPerception() = default;

HitchPose TrtPerception::estimate(const Frame & img, const Calibration & calib)
{
  // 预处理 → enqueueV3 → 后处理 → PnP → HitchPose
  HitchPose pose;
  pose.valid = false;
  return pose;
}
#endif  // TRAILER_DOCKING_USE_TRT

}  // namespace trailer_docking
