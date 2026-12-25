#include "hil_core/trajectory_store.hpp"
#include <cmath>
#include <algorithm>
#include <limits>

namespace hil_core {

void TrajectoryStore::setTrajectory(const GlobalTrajectory& traj) {
    trajectory_ = traj;
    computeArcLengths();
}

void TrajectoryStore::reset() {
    trajectory_ = GlobalTrajectory{};
}

const Waypoint* TrajectoryStore::getWaypoint(size_t index) const {
    if (index >= trajectory_.waypoints.size()) {
        return nullptr;
    }
    return &trajectory_.waypoints[index];
}

size_t TrajectoryStore::findNearest(double x, double y) const {
    if (trajectory_.waypoints.empty()) {
        return 0;
    }
    
    size_t nearest_idx = 0;
    double min_dist = std::numeric_limits<double>::max();
    
    for (size_t i = 0; i < trajectory_.waypoints.size(); ++i) {
        const auto& wp = trajectory_.waypoints[i];
        double dx = wp.x - x;
        double dy = wp.y - y;
        double dist = dx * dx + dy * dy;  // squared distance for comparison
        if (dist < min_dist) {
            min_dist = dist;
            nearest_idx = i;
        }
    }
    
    return nearest_idx;
}

Waypoint TrajectoryStore::interpolateAtS(double s) const {
    if (trajectory_.waypoints.size() < 2) {
        return trajectory_.waypoints.empty() ? Waypoint{} : trajectory_.waypoints[0];
    }
    
    // Clamp s to [0, total_length]
    s = std::clamp(s, 0.0, trajectory_.total_length);
    
    // Find the segment containing s
    for (size_t i = 0; i + 1 < trajectory_.waypoints.size(); ++i) {
        const auto& wp0 = trajectory_.waypoints[i];
        const auto& wp1 = trajectory_.waypoints[i + 1];
        
        if (s >= wp0.s && s <= wp1.s) {
            double t = (s - wp0.s) / (wp1.s - wp0.s);
            Waypoint result;
            result.x = wp0.x + t * (wp1.x - wp0.x);
            result.y = wp0.y + t * (wp1.y - wp0.y);
            result.z = wp0.z + t * (wp1.z - wp0.z);
            result.yaw = wp0.yaw + t * (wp1.yaw - wp0.yaw);
            result.speed = wp0.speed + t * (wp1.speed - wp0.speed);
            result.s = s;
            result.reverse = wp0.reverse;
            return result;
        }
    }
    
    // Fallback: return last waypoint
    return trajectory_.waypoints.back();
}

void TrajectoryStore::interpolate(double interval_m) {
    if (trajectory_.waypoints.size() < 2) {
        return;
    }
    
    std::vector<Waypoint> interpolated;
    interpolated.push_back(trajectory_.waypoints[0]);
    
    for (size_t i = 0; i + 1 < trajectory_.waypoints.size(); ++i) {
        const auto& wp0 = trajectory_.waypoints[i];
        const auto& wp1 = trajectory_.waypoints[i + 1];
        
        double dx = wp1.x - wp0.x;
        double dy = wp1.y - wp0.y;
        double segment_length = std::sqrt(dx * dx + dy * dy);
        
        int num_points = static_cast<int>(segment_length / interval_m);
        if (num_points < 1) num_points = 1;
        
        for (int j = 1; j <= num_points; ++j) {
            double t = static_cast<double>(j) / num_points;
            Waypoint wp;
            wp.x = wp0.x + t * dx;
            wp.y = wp0.y + t * dy;
            wp.z = wp0.z + t * (wp1.z - wp0.z);
            wp.yaw = wp0.yaw + t * (wp1.yaw - wp0.yaw);
            wp.speed = wp0.speed + t * (wp1.speed - wp0.speed);
            wp.reverse = wp0.reverse;
            interpolated.push_back(wp);
        }
    }
    
    trajectory_.waypoints = interpolated;
    computeArcLengths();
}

void TrajectoryStore::computeArcLengths() {
    if (trajectory_.waypoints.empty()) {
        trajectory_.total_length = 0.0;
        return;
    }
    
    trajectory_.waypoints[0].s = 0.0;
    double total = 0.0;
    
    for (size_t i = 1; i < trajectory_.waypoints.size(); ++i) {
        const auto prev = trajectory_.waypoints[i - 1];
        auto& curr = trajectory_.waypoints[i];
        
        double dx = curr.x - prev.x;
        double dy = curr.y - prev.y;
        double segment_length = std::sqrt(dx * dx + dy * dy);
        
        total += segment_length;
        curr.s = total;
    }
    
    trajectory_.total_length = total;
}

GlobalTrajectory apply_curve_speed_limit(const GlobalTrajectory& traj,
                                         double cruise,
                                         const CurveSpeedParams& params) {
    GlobalTrajectory out = traj;
    const size_t n = out.waypoints.size();
    if (n < 3) {
        return out;
    }

    // The caller (e.g. hil_orin, which receives a raw GLOBAL_TRAJ over UDP) may
    // hand us a trajectory whose arc-length field s was never computed (all 0),
    // or leave total_length at its default. The curvature and smoothing passes
    // below divide by (s_{i+1} - s_{i-1}); with s all zero that is 0 and the
    // curvature collapses to 0, silently disabling the curve speed limit. Detect
    // the "arc length not computed" case and derive s from the waypoints'
    // Euclidean spacing so the cap works regardless of the caller.
    bool arc_lengths_missing = false;
    if (out.total_length <= 0.0) {
        arc_lengths_missing = true;
    } else {
        // Sanity: if total_length is set but the last waypoint still reports
        // s==0, the field was clearly not populated.
        if (out.waypoints.back().s <= 0.0) {
            arc_lengths_missing = true;
        }
    }
    if (arc_lengths_missing) {
        out.waypoints[0].s = 0.0;
        double total = 0.0;
        for (size_t i = 1; i < n; ++i) {
            const auto& prev = out.waypoints[i - 1];
            auto& curr = out.waypoints[i];
            const double dx = curr.x - prev.x;
            const double dy = curr.y - prev.y;
            total += std::sqrt(dx * dx + dy * dy);
            curr.s = total;
        }
        out.total_length = total;
    }

    // 1) Curvature from consecutive segment headings:
    //    kappa_i = wrap(yaw_{i+1} - yaw_{i-1}) / (s_{i+1} - s_{i-1})
    //    Waypoints carry yaw (ENU, CCW positive) and cumulative arc length s.
    std::vector<double> kappa(n, 0.0);
    auto wrap_pi = [](double a) {
        while (a > M_PI) a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
    };
    for (size_t i = 1; i + 1 < n; ++i) {
        const auto& a = out.waypoints[i - 1];
        const auto& b = out.waypoints[i + 1];
        const double ds = b.s - a.s;
        if (ds > 1e-6) {
            kappa[i] = wrap_pi(b.yaw - a.yaw) / ds;
        }
    }

    // 2) Raw curvature cap: v = sqrt(a_lat_max / |kappa|).
    std::vector<double> cap(n, 1e9);
    for (size_t i = 0; i < n; ++i) {
        const double k = std::fabs(kappa[i]);
        if (k > params.k_eps) {
            cap[i] = std::sqrt(params.a_lat_max / k);
        }
    }

    // 3) Smoothing pass:
    //    - Backward pass: a waypoint may not exceed the speed reachable from
    //      the next one by braking at a_lon_brake (pre-curve slowdown).
    //    - Forward pass: a waypoint may not exceed the speed reachable from
    //      the previous one by accelerating at a_lon_accel (post-curve speedup).
    //    This keeps the profile physically trackable by the P speed controller.
    for (size_t i = n - 2; ; --i) {
        const double ds = out.waypoints[i + 1].s - out.waypoints[i].s;
        const double vmax = std::sqrt(std::max(0.0, cap[i + 1] * cap[i + 1] +
                                                2.0 * params.a_lon_brake * ds));
        cap[i] = std::min(cap[i], vmax);
        if (i == 0) break;
    }
    for (size_t i = 1; i < n; ++i) {
        const double ds = out.waypoints[i].s - out.waypoints[i - 1].s;
        const double vmax = std::sqrt(std::max(0.0, cap[i - 1] * cap[i - 1] +
                                                2.0 * params.a_lon_accel * ds));
        cap[i] = std::min(cap[i], vmax);
    }

    // 4) Apply: never raise a waypoint's existing speed (gate/stop points and
    //    map-carried limits stay authoritative), clamp by cruise ceiling.
    for (size_t i = 0; i < n; ++i) {
        double v = cap[i];
        if (cruise > 0.0) {
            v = std::min(v, cruise);
        }
        const double existing = out.waypoints[i].speed;
        if (existing > 0.0) {
            v = std::min(v, existing);
        }
        out.waypoints[i].speed = v;
    }
    return out;
}

}  // namespace hil_core
