#include "trailer_docking_core/controller.hpp"

#include <cmath>

namespace trailer_docking
{

TrajPoint Controller::track(const State & s, const std::vector<TrajPoint> & traj, size_t & traj_idx)
{
  // 首版简化：直接返回轨迹中下一个点的控制量。
  // 实际应使用纯跟踪（pure pursuit）或 MPC 做闭环。
  if (traj_idx >= traj.size()) {
    // 轨迹已走完，返回停车
    TrajPoint stop;
    stop.delta = 0.0;
    stop.v = 0.0;
    stop.gear_reverse = true;
    return stop;
  }

  const TrajPoint & target = traj[traj_idx];
  ++traj_idx;

  // 返回目标点的控制量（开环跟踪）。
  // 闭环跟踪应计算横向偏差 + 航向偏差，用 pure pursuit 或 MPC 调整 δ。
  TrajPoint cmd = target;
  return cmd;
}

}  // namespace trailer_docking
