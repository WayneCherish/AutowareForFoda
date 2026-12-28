// 拖钩感知接口（纯 C++，无 ROS 依赖）。
//
// 后端可插：ONNX Runtime（开发/宿主）、TensorRT（Orin 部署）、Mock（单测/仿真）。
// ROS 节点只负责 msg ↔ Frame/HitchPose 转换，推理逻辑全在本库。
//
// 首版单类拖钩：检测 kingpin（挂车牵引销）+ 关键点，PnP 解 6D 位姿。

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "trailer_docking_core/types.hpp"

namespace trailer_docking
{

// 感知后端抽象接口。
class Perception
{
public:
  virtual ~Perception() = default;

  // 输入一帧图像 + 标定，输出拖钩位姿估计。
  // 无有效检测时返回 valid=false 的 HitchPose。
  virtual HitchPose estimate(const Frame & img, const Calibration & calib) = 0;

  // 可选：返回原始检测结果（供 ROS 节点画调试框）。
  virtual std::vector<Detection> lastDetections() const { return {}; }
};

// ---------------- Mock 后端（单测/仿真用） ----------------
// 给定一个"已知"拖钩位姿，直接返回，用于验证规划/控制/FSM 而不依赖真实模型。
class MockPerception : public Perception
{
public:
  explicit MockPerception(HitchPose pose) : pose_(pose) {}

  HitchPose estimate(const Frame & /*img*/, const Calibration & /*calib*/) override
  {
    return pose_;
  }

  void setPose(const HitchPose & p) { pose_ = p; }

private:
  HitchPose pose_;
};

// ---------------- ONNX 后端（开发/宿主推理） ----------------
// 使用 onnxruntime C++ API（或 Python 桥接，视部署而定）。
// 这里给出接口骨架，实际推理逻辑在 .cpp 中实现。
class OnnxPerception : public Perception
{
public:
  // model_path: .onnx 文件路径
  // calib: 相机标定（内参 + 外参 + 拖钩物理尺寸）
  OnnxPerception(const std::string & model_path, const Calibration & calib);
  ~OnnxPerception() override;

  HitchPose estimate(const Frame & img, const Calibration & calib) override;
  std::vector<Detection> lastDetections() const override { return last_dets_; }

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  Calibration calib_;
  std::vector<Detection> last_dets_;
};

// ---------------- TensorRT 后端（Orin 部署） ----------------
// 与 OnnxPerception 接口一致，但用 TensorRT engine。
// 开发机无 TRT 时，CMake 会自动跳过此类编译（同 gate_perception）。
class TrtPerception : public Perception
{
public:
  TrtPerception(const std::string & engine_path, const Calibration & calib);
  ~TrtPerception() override;

  HitchPose estimate(const Frame & img, const Calibration & calib) override;
  std::vector<Detection> lastDetections() const override { return last_dets_; }

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  Calibration calib_;
  std::vector<Detection> last_dets_;
};

}  // namespace trailer_docking
