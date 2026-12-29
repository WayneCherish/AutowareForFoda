#include "path_planner.hpp"
#include "hil_core/vehicle_model.hpp"
#include <cmath>
#include <algorithm>

namespace orin8g {

using hil_core::steeringFromRadius;
using hil_core::radiusFromSteering;

ControlTarget PathPlanner::plan(
    double current_v,
    double projected_s,
    const std::vector<Waypoint>& route,
    size_t proj_idx,
    double lookahead_x,
    double lookahead_y,
    double lookahead_distance
) const {
    ControlTarget target;
    if (route.empty() || proj_idx >= route.size()) return target;

    std::lock_guard<std::mutex> lk(mu_);

    // 1. The caller supplies the lookahead distance. Keep it authoritative so
    // the planner and diagnostic snapshot describe the same target.
    (void)current_v;
    const double L = lookahead_distance;

    // 2. Find lookahead point curvature (from route geometry). Use the same
    // target arc length that produced the supplied lookahead point.
    double s_lookahead = projected_s + L;
    size_t la_idx = proj_idx;
    for (size_t i = proj_idx; i < route.size(); ++i) {
        if (route[i].s >= s_lookahead) {
            la_idx = i;
            break;
 }
        la_idx = i;
    }

    double kappa = 0.0;
    if (la_idx >= 1 && la_idx + 1 < route.size()) {
        const auto& p0 = route[la_idx - 1];
        const auto& p1 = route[la_idx];
        const auto& p2 = route[la_idx + 1];
        double dx1 = p1.x - p0.x, dy1 = p1.y - p0.y;
        double dx2 = p2.x - p1.x, dy2 = p2.y - p1.y;
        double ds1 = std::sqrt(dx1*dx1 + dy1*dy1);
        double ds2 = std::sqrt(dx2*dx2 + dy2*dy2);
        if (ds1 > 1e-6 && ds2 > 1e-6) {
            double dtheta = std::atan2(dy2, dx2) - std::atan2(dy1, dx1);
            while (dtheta > M_PI) dtheta -= 2.0 * M_PI;
            while (dtheta < -M_PI) dtheta += 2.0 * M_PI;
            kappa = dtheta / ((ds1 + ds2) * 0.5);
        }
    }

    target.target_curvature = kappa;
    target.target_radius = std::fabs(kappa) > 1e-6 ? 1.0 / std::fabs(kappa) : 1e9;

    // 3. Steering angle from Ackermann geometry
    double delta = steeringFromRadius(target.target_radius, config_.wheelbase);
    delta = std::clamp(delta, -config_.max_steer, config_.max_steer);
    target.steer_angle = delta;

    // 4. Target speed: curvature limit + gate limit + cruise ceiling
    double v_curve = std::fabs(kappa) > 1e-6
        ? std::sqrt(config_.a_lat_max / std::fabs(kappa)) : 1e9;
    v_curve = std::min(v_curve, config_.max_velocity);

    double v_target = v_curve;
    if (cruise_enabled_ && cruise_speed_ > 0.0) {
        v_target = std::min(v_target, cruise_speed_);
    }

    // Gate hold logic
    target.gate_hold = false;
    for (const auto& gate : gate_points_) {
        if (opened_gates_.count(gate.second)) continue;
        double remaining = gate.first - projected_s;
        if (remaining > 0.0 && remaining < 60.0) {
            double v_gate = std::sqrt(2.0 * config_.gate_decel * remaining);
            if (v_gate < v_target) v_target = v_gate;
            if (remaining <= 1.0) {
                v_target = 0.0;
                target.gate_hold = true;
            }
            break;
        }
    }

    if (v_target < 0.05) v_target = 0.0;
    target.v_target = v_target;

    // 5. Lookahead point (already in ego coords from extractor)
    target.lookahead_x = lookahead_x;
    target.lookahead_y = lookahead_y;

    return target;
}

}  // namespace orin8g
