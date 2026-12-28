// 铰接车（tractor + trailer）运动学模型。
//
// 该模型同时被规划和控制使用（单一真源），避免"规划一套、控制一套"对不上。
// 纯 C++，无 ROS 依赖，可用 GoogleTest 脱离 ROS 验证。
//
// 模型（后轴牵引 + 铰接角 beta）：
//   x'  = v * cos(theta)
//   y'  = v * sin(theta)
//   theta' = v / L_t * tan(delta)
//   beta'  = v / L_t * tan(delta) - v / L_r * tan(beta)
// 其中 v<0 表示倒车，delta 为前轮转角，beta 为铰接角。

#pragma once

#include "trailer_docking_core/types.hpp"

namespace trailer_docking
{

// 单步积分（欧拉法）。dt 通常为规划步长（如 0.1s）。
// 输入：当前构型 + 控制量（delta, v）+ 几何配置。
// 输出：下一时刻构型。
State stepKinematics(const State & s, double delta, double v, const Config & cfg, double dt);

// 多步积分：从 s0 出发，按给定的控制序列（每个点含 delta/v/dt）推演轨迹。
// 用于规划器验证候选轨迹，以及控制层前仿真。
std::vector<TrajPoint> simulateTrajectory(
  const State & s0, const std::vector<TrajPoint> & controls, const Config & cfg);

// 判断铰接角是否安全（|beta| < beta_max）。
bool isBetaSafe(const State & s, const Config & cfg);

// 计算tractor后轴到挂接口（目标点）的相对位姿（车体系）。
// hitch 为挂接口在车体系下的位置，返回距离与方位角。
// dist: 水平距离；bearing: 从 tractor 航向到挂口方位的夹角（弧度）。
void hitchRelativePose(const State & s, const HitchPose & hitch, double & dist, double & bearing);

}  // namespace trailer_docking
