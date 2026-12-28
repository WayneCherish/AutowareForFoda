#include "trailer_docking_core/fsm.hpp"

#include <cmath>

namespace trailer_docking
{

HitchPose::Status Fsm::classifySingleFrame(const HitchPose & pose) const
{
  if (!pose.valid || pose.confidence < cfg_.min_confidence) {
    return HitchPose::Status::UNKNOWN;
  }

  // 根据距离和偏差判定状态
  const double dist = pose.d_center;
  // 假设 yaw 偏差已包含在 pose 的朝向中（首版简化）
  const double yaw_err = std::fabs(pose.yaw);

  if (dist < cfg_.coupled_dist && yaw_err < cfg_.align_yaw_tol) {
    return HitchPose::Status::COUPLED;
  }
  if (dist < cfg_.align_dist && yaw_err < cfg_.align_yaw_tol) {
    return HitchPose::Status::ALIGNED;
  }
  if (dist < 2.0) {
    return HitchPose::Status::NEAR;
  }
  return HitchPose::Status::FAR;
}

bool Fsm::observe(const HitchPose & pose)
{
  ++total_frames_;

  const HitchPose::Status frame_status = classifySingleFrame(pose);

  // UNKNOWN 不参与确认，但也不清空已有候选（防偶发低分打断）
  if (frame_status == HitchPose::Status::UNKNOWN) {
    return false;
  }

  // 如果和当前状态一致，清空候选
  if (frame_status == state_) {
    candidate_ = HitchPose::Status::UNKNOWN;
    candidate_count_ = 0;
    return false;
  }

  // 候选状态计数
  if (frame_status == candidate_) {
    ++candidate_count_;
  } else {
    candidate_ = frame_status;
    candidate_count_ = 1;
  }

  // 连续 N 帧一致 → 翻转
  if (candidate_count_ >= cfg_.confirm_frames) {
    state_ = candidate_;
    candidate_ = HitchPose::Status::UNKNOWN;
    candidate_count_ = 0;
    ++confirmed_frames_;
    return true;  // 状态翻转，发布事件
  }

  return false;
}

std::string Fsm::stateToString() const
{
  switch (state_) {
    case HitchPose::Status::UNKNOWN:
      return "unknown";
    case HitchPose::Status::FAR:
      return "far";
    case HitchPose::Status::NEAR:
      return "near";
    case HitchPose::Status::ALIGNED:
      return "aligned";
    case HitchPose::Status::COUPLED:
      return "coupled";
  }
  return "unknown";
}

void Fsm::reset()
{
  state_ = HitchPose::Status::UNKNOWN;
  candidate_ = HitchPose::Status::UNKNOWN;
  candidate_count_ = 0;
  total_frames_ = 0;
  confirmed_frames_ = 0;
}

}  // namespace trailer_docking
