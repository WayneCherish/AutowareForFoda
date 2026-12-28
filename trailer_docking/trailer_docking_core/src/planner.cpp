#include "trailer_docking_core/planner.hpp"
#include "trailer_docking_core/kinematics.hpp"

#include <cmath>

namespace trailer_docking
{

namespace
{
double wrapAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle <= -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}
}  // namespace

PlanResult Planner::plan(const State & s0, const HitchPose & hitch, std::vector<TrajPoint> & out)
{
  if (!hitch.valid) {
    return PlanResult::INFEASIBLE;
  }
  return planGeometricReverse(s0, hitch, out);
}

PlanResult Planner::planGeometricReverse(
  const State & s0, const HitchPose & hitch, std::vector<TrajPoint> & out)
{
  out.clear();

  // 计算当前 tractor 后轴到挂口的相对位姿
  double dist, bearing;
  hitchRelativePose(s0, hitch, dist, bearing);

  // 如果已经对齐（距离 < coupled_dist 且航向差 < tol），直接返回空轨迹（已挂上）
  if (dist < cfg_.coupled_dist && std::fabs(bearing) < cfg_.align_yaw_tol) {
    return PlanResult::OK;
  }

  // 几何倒车策略（首版简化）：
  // 1. 如果 bearing 偏差大，先原地旋转（δ 最大，v=0 不行，只能边走边转）
  //    → 实际倒车时"边走边转"：δ 打满，v 负（倒go），同时 beta 会变化
  // 2. 如果距离远，先直线倒go（δ=0），接近后再微调
  // 3. 每步检查 |beta| < beta_max
  //
  // 更工业级的做法：Reeds-Shepp 铰接版（多段圆弧+直线，解析解）。
  // 这里先用简化的"比例控制 + 积分"：每步根据当前误差调整 δ 和 v。

  State s = s0;
  double t = 0.0;
  int step = 0;

  while (step < cfg_.max_plan_steps) {
    // 计算当前误差
    hitchRelativePose(s, hitch, dist, bearing);
    // 倒车对齐时，挂口可能位于车体后方。必须使用最短旋转误差，
    // 否则 bearing 接近 ±π 时控制方向会反向并导致 jackknife。
    bearing = wrapAngle(bearing);

    // 检查是否对齐
    const bool aligned = (dist < cfg_.align_dist && std::fabs(bearing) < cfg_.align_yaw_tol);
    if (aligned) {
      break;
    }

    // 控制律（首版简化）：
    // - 距离远（> 2m）：直线倒go，δ=0，v=-v_reverse_max
    // - 距离近（< 2m）：比例控制 δ，v=-v_creep
    // - 航向偏差大：δ 打满，优先对齐航向
    double delta = 0.0;
    double v = -cfg_.v_reverse_max;

    if (dist < 2.0) {
      v = -cfg_.v_creep;
      // 倒车时 v<0，前轮转角与航向误差的符号关系和前进时相反。
      // 使用正比例增益使 tractor 向挂口方位收敛。
      delta = bearing * 0.5;  // 比例增益 0.5（经验值）
      // 限幅
      const double max_steer = 0.6;  // 约 34°
      delta = std::max(-max_steer, std::min(max_steer, delta));
    }

    // 积分一步
    s = stepKinematics(s, delta, v, cfg_, cfg_.dt);
    t += cfg_.dt;

    // 检查 jackknife
    if (!isBetaSafe(s, cfg_)) {
      return PlanResult::JACKKNIFE_RISK;
    }

    // 记录轨迹点
    TrajPoint p;
    p.t = t;
    p.x = s.x;
    p.y = s.y;
    p.theta = s.theta;
    p.beta = s.beta;
    p.delta = delta;
    p.v = v;
    p.gear_reverse = true;
    out.push_back(p);

    ++step;
  }

  // 如果步数用尽仍未对齐，返回 INFEASIBLE
  if (step >= cfg_.max_plan_steps) {
    return PlanResult::INFEASIBLE;
  }

  return PlanResult::OK;
}

}  // namespace trailer_docking
