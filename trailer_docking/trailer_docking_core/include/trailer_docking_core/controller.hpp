// 低速轨迹跟踪控制器（薄封装）。
//
// 首版：纯 C++ 比例控制，跟踪规划器输出的倒车轨迹。
// 升级路线：接 Autoware MPC / pure_pursuit（通过 ROS 节点桥接）。
//
// 输入：当前构型 + 轨迹（规划器输出）。
// 输出：控制量（δ, v, gear）。

#pragma once

#include <vector>

#include "trailer_docking_core/types.hpp"

namespace trailer_docking
{

class Controller
{
public:
  explicit Controller(const Config & cfg) : cfg_(cfg) {}

  // 跟踪轨迹：从当前构型 s，沿 traj 推进，输出控制量。
  // 首版简化：返回下一个轨迹点的 (delta, v, gear) 作为控制指令。
  // 实际应使用纯跟踪 / MPC 做闭环跟踪。
  TrajPoint track(const State & s, const std::vector<TrajPoint> & traj, size_t & traj_idx);

private:
  Config cfg_;
};

}  // namespace trailer_docking
