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
            result.segment_id = wp0.segment_id;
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
            wp.segment_id = wp0.segment_id;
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

}  // namespace hil_core
