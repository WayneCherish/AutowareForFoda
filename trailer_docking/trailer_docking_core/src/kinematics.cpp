#include "trailer_docking_core/kinematics.hpp"

#include <cmath>

namespace trailer_docking
{

State stepKinematics(const State & s, double delta, double v, const Config & cfg, double dt)
{
  State out;
  const double tan_delta = std::tan(delta);
  const double tan_beta = std::tan(s.beta);
  // 后轴中心平移
  out.x = s.x + v * std::cos(s.theta) * dt;
  out.y = s.y + v * std::sin(s.theta) * dt;
  // tractor 航向
  out.theta = s.theta + v / cfg.L_t * tan_delta * dt;
  // 铰接角：tractor 转向带动 beta，trailer 相对滞后
  out.beta = s.beta + (v / cfg.L_t * tan_delta - v / cfg.L_r * tan_beta) * dt;
  // 角度归一化到 (-pi, pi]，避免长时间积分发散
  auto wrap = [](double a) {
    while (a > M_PI) {
      a -= 2.0 * M_PI;
    }
    while (a <= -M_PI) {
      a += 2.0 * M_PI;
    }
    return a;
  };
  out.theta = wrap(out.theta);
  out.beta = wrap(out.beta);
  return out;
}

std::vector<TrajPoint> simulateTrajectory(
  const State & s0, const std::vector<TrajPoint> & controls, const Config & cfg)
{
  std::vector<TrajPoint> traj;
  traj.reserve(controls.size());
  State s = s0;
  double t = 0.0;
  for (const auto & c : controls) {
    const double dt = c.t > 0.0 ? c.t : cfg.dt;
    s = stepKinematics(s, c.delta, c.v, cfg, dt);
    t += dt;
    TrajPoint p;
    p.t = t;
    p.x = s.x;
    p.y = s.y;
    p.theta = s.theta;
    p.beta = s.beta;
    p.delta = c.delta;
    p.v = c.v;
    p.gear_reverse = c.gear_reverse;
    traj.push_back(p);
  }
  return traj;
}

bool isBetaSafe(const State & s, const Config & cfg)
{
  return std::fabs(s.beta) < cfg.beta_max;
}

void hitchRelativePose(const State & s, const HitchPose & hitch, double & dist, double & bearing)
{
  const double dx = hitch.x - s.x;
  const double dy = hitch.y - s.y;
  dist = std::hypot(dx, dy);
  // 方位角 = 挂口方向 - tractor 航向
  bearing = std::atan2(dy, dx) - s.theta;
  // 归一化到 (-pi, pi]
  while (bearing > M_PI) {
    bearing -= 2.0 * M_PI;
  }
  while (bearing <= -M_PI) {
    bearing += 2.0 * M_PI;
  }
}

}  // namespace trailer_docking
