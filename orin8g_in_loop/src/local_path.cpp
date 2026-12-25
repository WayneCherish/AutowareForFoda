#include "local_path.hpp"
#include <cmath>
#include <algorithm>

namespace orin8g {

size_t LocalPathExtractor::projectForward(
    const std::vector<Waypoint>& route,
    double x, double y, double theta,
    size_t* best_idx
) const {
    if (route.empty()) return 0;
    const size_t n = route.size();
    size_t best = 0;
    double best_d2 = 1e18;

    // Forward-biased search: prefer points ahead of current heading
    for (size_t i = 0; i < n; ++i) {
        const auto& wp = route[i];
        double dx = wp.x - x;
        double dy = wp.y - y;
        double d2 = dx * dx + dy * dy;
        double forward_dot = dx * std::cos(theta) + dy * std::sin(theta);
        double score = d2;
        if (forward_dot < 0.0) score += d2 * 0.5;  // penalty for behind
        if (score < best_d2) {
            best_d2 = score;
            best = i;
        }
    }
    *best_idx = best;
    return best;
}

double LocalPathExtractor::computeCurvature(
    const std::vector<Waypoint>& route,
    size_t idx
) const {
    if (idx < 1 || idx + 1 >= route.size()) return 0.0;
    const auto& p0 = route[idx - 1];
    const auto& p1 = route[idx];
    const auto& p2 = route[idx + 1];

    double dx1 = p1.x - p0.x;
    double dy1 = p1.y - p0.y;
    double dx2 = p2.x - p1.x;
    double dy2 = p2.y - p1.y;

    double ds1 = std::sqrt(dx1 * dx1 + dy1 * dy1);
    double ds2 = std::sqrt(dx2 * dx2 + dy2 * dy2);
    if (ds1 < 1e-6 || ds2 < 1e-6) return 0.0;

    double dtheta = std::atan2(dy2, dx2) - std::atan2(dy1, dx1);
    while (dtheta > M_PI) dtheta -= 2.0 * M_PI;
    while (dtheta < -M_PI) dtheta += 2.0 * M_PI;

    double ds_avg = (ds1 + ds2) * 0.5;
    return ds_avg > 1e-6 ? dtheta / ds_avg : 0.0;
}

LocalPath LocalPathExtractor::extract(
    const std::vector<Waypoint>& route,
    double pose_x, double pose_y, double pose_theta,
    double lookahead_distance,
    double window_back_m,
    double window_fwd_m
) const {
    LocalPath result;
    if (route.empty()) return result;

    // 1. Project pose onto route
    size_t proj_idx = 0;
    projectForward(route, pose_x, pose_y, pose_theta, &proj_idx);
    result.projected_idx = proj_idx;

    // Compute arc length at projection point
    double s_proj = route[proj_idx].s;
    result.projected_s = s_proj;

    // 2. Extract window [s_proj - back, s_proj + fwd]
    double s_min = s_proj - window_back_m;
    double s_max = s_proj + window_fwd_m;

    // Transform: world -> ego (pose as origin, theta as heading)
    double cos_t = std::cos(pose_theta);
    double sin_t = std::sin(pose_theta);

    for (size_t i = 0; i < route.size(); ++i) {
        const auto& wp = route[i];
        if (wp.s < s_min || wp.s > s_max) continue;

        // World to ego transform
        double dx = wp.x - pose_x;
        double dy = wp.y - pose_y;
        LocalPathPoint pt;
        pt.x_ego = dx * cos_t + dy * sin_t;
        pt.y_ego = -dx * sin_t + dy * cos_t;
        pt.s_rel = wp.s - s_proj;
        pt.curvature = computeCurvature(route, i);
        result.points.push_back(pt);
    }

    // 3. Find lookahead point at arc length = s_proj + lookahead_distance
    double s_lookahead = s_proj + lookahead_distance;
    size_t la_idx = proj_idx;
    for (size_t i = proj_idx; i < route.size(); ++i) {
        if (route[i].s >= s_lookahead) {
            la_idx = i;
            break;
        }
        la_idx = i;
    }

    if (la_idx < route.size()) {
        const auto& la_wp = route[la_idx];
        double dx = la_wp.x - pose_x;
        double dy = la_wp.y - pose_y;
        result.lookahead_x = dx * cos_t + dy * sin_t;
        result.lookahead_y = -dx * sin_t + dy * cos_t;
        result.lookahead_distance = lookahead_distance;
    }

    result.valid = !result.points.empty();
    return result;
}

}  // namespace orin8g
