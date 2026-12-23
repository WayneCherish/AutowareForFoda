#include "hil_core/planner.hpp"
#include "hil_core/vehicle_model.hpp"
#include <cmath>
#include <algorithm>

namespace hil_core {

void Planner::setGlobalTrajectory(const GlobalTrajectory& traj) {
    global_traj_ = traj;
    current_target_idx_ = 0;
}

void Planner::reset() {
    current_target_idx_ = 0;
}

PlanResult Planner::plan(
    const VehicleState& current_state,
    std::vector<TrajPoint>& output,
    double preview_distance,
    double dt
) {
    output.clear();
    
    if (global_traj_.waypoints.empty()) {
        return PlanResult::INFEASIBLE;
    }
    
    // Find nearest waypoint to current position
    size_t nearest_idx = 0;
    double min_dist = 1e9;
    for (size_t i = 0; i < global_traj_.waypoints.size(); ++i) {
        const auto& wp = global_traj_.waypoints[i];
        double dx = wp.x - current_state.x;
        double dy = wp.y - current_state.y;
        double dist = dx * dx + dy * dy;
        if (dist < min_dist) {
            min_dist = dist;
            nearest_idx = i;
        }
    }
    
    // Check if goal reached (within preview_distance of end)
    if (nearest_idx >= global_traj_.waypoints.size() - 1) {
        return PlanResult::GOAL_REACHED;
    }
    
    // Find lookahead point
    Waypoint lookahead = findLookaheadPoint(
        current_state.x, current_state.y, preview_distance
    );
    
    // Compute steering command using pure pursuit
    double steer_cmd = computePurePursuitSteering(current_state, lookahead);
    
    // Generate trajectory points by simulating forward
    VehicleConfig config;
    config.wheelbase = 3.0;
    config.max_steer = 0.5;
    config.max_velocity = 10.0;
    config.max_accel = 2.0;
    config.min_velocity = -2.0;
    
    VehicleState sim_state = current_state;
    double t = 0.0;
    double v_target = lookahead.speed;  // use lookahead waypoint speed
    
    // Simulate for preview_distance / v_target seconds (or max 100 steps)
    int max_steps = 100;
    for (int i = 0; i < max_steps; ++i) {
        double accel = (v_target - sim_state.v) * 0.5;  // simple P controller
        sim_state = stepKinematics(sim_state, accel, steer_cmd, config, dt);
        t += dt;
        
        TrajPoint pt;
        pt.t = t;
        pt.x = sim_state.x;
        pt.y = sim_state.y;
        pt.theta = sim_state.theta;
        pt.v = sim_state.v;
        pt.delta = sim_state.delta;
        pt.gear_reverse = (sim_state.v < 0);
        output.push_back(pt);
        
        // Stop if we've traveled enough distance
        double dx = sim_state.x - current_state.x;
        double dy = sim_state.y - current_state.y;
        if (dx * dx + dy * dy > preview_distance * preview_distance) {
            break;
        }
    }
    
    current_target_idx_ = nearest_idx;
    return PlanResult::OK;
}

Waypoint Planner::findLookaheadPoint(double x, double y, double lookahead_dist) const {
    if (global_traj_.waypoints.empty()) {
        return Waypoint{};
    }
    
    // Start from current target index
    size_t start_idx = current_target_idx_;
    if (start_idx >= global_traj_.waypoints.size()) {
        start_idx = global_traj_.waypoints.size() - 1;
    }
    
    // Accumulate distance along trajectory until we reach lookahead_dist
    double accum_dist = 0.0;
    for (size_t i = start_idx; i < global_traj_.waypoints.size(); ++i) {
        if (i > 0) {
            const auto& prev = global_traj_.waypoints[i - 1];
            const auto& curr = global_traj_.waypoints[i];
            double dx = curr.x - prev.x;
            double dy = curr.y - prev.y;
            accum_dist += std::sqrt(dx * dx + dy * dy);
        }
        
        if (accum_dist >= lookahead_dist) {
            return global_traj_.waypoints[i];
        }
    }
    
    // Fallback: return last waypoint
    return global_traj_.waypoints.back();
}

double Planner::computePurePursuitSteering(
    const VehicleState& state,
    const Waypoint& lookahead_point
) const {
    // Pure pursuit geometry
    // Transform lookahead point to vehicle frame
    double dx = lookahead_point.x - state.x;
    double dy = lookahead_point.y - state.y;
    
    // Rotate to vehicle frame
    double cos_theta = std::cos(-state.theta);
    double sin_theta = std::sin(-state.theta);
    double local_x = dx * cos_theta - dy * sin_theta;
    double local_y = dx * sin_theta + dy * cos_theta;
    
    // Compute curvature: kappa = 2 * local_y / ld^2
    double ld_sq = local_x * local_x + local_y * local_y;
    if (ld_sq < 1e-6) {
        return 0.0;  // too close, no steering
    }
    
    double kappa = 2.0 * local_y / ld_sq;
    
    // Convert curvature to steering angle: delta = atan(L * kappa)
    double wheelbase = 3.0;
    double delta = std::atan(wheelbase * kappa);
    
    // Clamp to max steering
    delta = std::clamp(delta, -0.5, 0.5);
    
    return delta;
}

}  // namespace hil_core
