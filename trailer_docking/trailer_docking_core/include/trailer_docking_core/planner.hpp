// 几何倒车规划器（首版主线）。
//
// 给定当前构型 + 目标挂接口位姿，生成"倒车可行"的铰接轨迹。
// 核心约束：|beta| < beta_max（jackknife），反向唯一性（倒车只能后退），
// 扫掠不碰撞（首版简化：假设无障碍，只检查铰接角）。
//
// 方案：分段圆弧 + 直线，每段积分铰接运动学，检查约束。
// 升级路线：Hybrid A* 兜底（有障碍/窄位时）。

#pragma once

#include <vector>

#include "trailer_docking_core/types.hpp"

namespace trailer_docking
{

class Planner
{
public:
  explicit Planner(const Config & cfg) : cfg_(cfg) {}

  // 规划倒车轨迹：从 s0 出发，对齐到 hitch（挂接口位姿）。
  // 输出：轨迹点序列（含 delta/v/gear 标记）。
  // 返回：PlanResult（OK / INFEASIBLE / JACKKNIFE_RISK / COLLISION）。
  PlanResult plan(const State & s0, const HitchPose & hitch, std::vector<TrajPoint> & out);

private:
  Config cfg_;

  // 几何倒车：多段"圆弧（定 δ）+ 换向直线"，每段积分运动学，检查约束。
  // 首版简化：假设tractor当前在挂车后方，直接倒go对齐。
  // 实际工业级规划需考虑多种初始构型、换向次数、扫掠包络。
  PlanResult planGeometricReverse(const State & s0, const HitchPose & hitch,
                                   std::vector<TrajPoint> & out);
};

}  // namespace trailer_docking
