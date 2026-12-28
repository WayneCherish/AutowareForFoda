// 拖钩状态机（FAR → NEAR → ALIGNED → COUPLED）。
//
// 时序确认：每级翻转需连续 N 帧一致，防单帧抖动误判。
// 纯 C++，无 ROS 依赖，可 GoogleTest 验证。

#pragma once

#include <string>

#include "trailer_docking_core/types.hpp"

namespace trailer_docking
{

class Fsm
{
public:
  explicit Fsm(const Config & cfg) : cfg_(cfg) {}

  // 喂入一帧检测结果，更新状态。
  // 返回：本帧是否确认了状态翻转（需要发布事件）。
  bool observe(const HitchPose & pose);

  // 获取当前状态。
  HitchPose::Status state() const { return state_; }

  // 状态字符串（供 ROS 节点发布 JSON）。
  std::string stateToString() const;

  // 重置状态机。
  void reset();

private:
  Config cfg_;
  HitchPose::Status state_{HitchPose::Status::UNKNOWN};
  HitchPose::Status candidate_{HitchPose::Status::UNKNOWN};
  int candidate_count_{0};
  int total_frames_{0};
  int confirmed_frames_{0};

  // 单帧原始判定：根据 HitchPose 的位姿判定 FAR/NEAR/ALIGNED/COUPLED。
  HitchPose::Status classifySingleFrame(const HitchPose & pose) const;
};

}  // namespace trailer_docking
