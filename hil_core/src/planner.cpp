#include "hil_core/planner.hpp"
#include "hil_core/vehicle_model.hpp"
#include <cmath>
#include <algorithm>

namespace hil_core {

void Planner::setGlobalTrajectory(const GlobalTrajectory& traj) {
    // Compute arc lengths before applying the curve speed cap so diagnostics
    // and curvature calculations see a valid `s` field regardless of whether
    // the caller (e.g. hil_orin) already computed it.
    GlobalTrajectory traj_with_s = traj;
    if (traj_with_s.total_length <= 0.0 ||
        (!traj_with_s.waypoints.empty() && traj_with_s.waypoints.back().s <= 0.0)) {
        traj_with_s.waypoints[0].s = 0.0;
        double total = 0.0;
        for (size_t i = 1; i < traj_with_s.waypoints.size(); ++i) {
            const auto& prev = traj_with_s.waypoints[i - 1];
            auto& curr = traj_with_s.waypoints[i];
            const double dx = curr.x - prev.x;
            const double dy = curr.y - prev.y;
            total += std::sqrt(dx * dx + dy * dy);
            curr.s = total;
        }
        traj_with_s.total_length = total;
    }

    // Apply the curvature-derived speed cap once, when the trajectory arrives.
    // The cap uses the SPEED_CMD ceiling in effect at that moment; when no
    // cruise command has been received yet (cruise == 0) the curvature cap is
    // still applied and the ceiling is re-clamped on the next SPEED_CMD path.
    global_traj_ = apply_curve_speed_limit(traj_with_s, target_velocity_, curve_params_);
    current_target_idx_ = 0;
    has_projection_ = false;

    // Snap each gate point's requested arc length onto the nearest trajectory
    // waypoint so the hold logic keys off a real path position. Gate POIs from
    // the editor carry an approximate s (or are matched by nearest point); we
    // resolve the exact waypoint index here.
    for (auto& gate : gate_points_) {
        gate.snap_s = nearestSnapS(gate.s);
    }
}

void Planner::reset() {
    current_target_idx_ = 0;
    has_projection_ = false;
    held_at_gate_ = false;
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
    
    // Project onto a bounded forward window of the path. This prevents the
    // nearest-point search from jumping to a different branch of an
    // overlapping/self-intersecting trajectory when the vehicle is near the
    // start/end of a loop.
    ForwardProjection proj = projectForward(current_state);
    size_t nearest_idx = proj.index;
    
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
    // Target velocity: treat the externally commanded SPEED_CMD as a cruise
    // CEILING and let the map's own per-point speed limit (curvature-derived,
    // carried in each waypoint's speed field) cap it. Without this cap a fixed
    // cruise speed blasts through the map's tight ~4 m radius curves and pure
    // pursuit cuts the corners (lateral error grows unbounded). The effective
    // target is also exposed via effectiveVelocity() so the controller can match
    // it (it otherwise re-derives accel from the raw SPEED_CMD ceiling).
    double v_target;
    if (target_velocity_ > 0.0) {
        // Cruise ceiling from SPEED_CMD, capped by the lookahead point's limit.
        // A waypoint speed of <=0 means "no limit recorded"; ignore the cap then.
        if (lookahead.speed > 0.0) {
            v_target = std::min(target_velocity_, lookahead.speed);
        } else {
            v_target = target_velocity_;
        }
    } else {
        // No cruise command: follow the lookahead point's own speed limit, or
        // hold still if the map carries none.
        v_target = lookahead.speed;
    }
    if (v_target < 0.05) {
        // No meaningful speed: hold still rather than pretend to cruise.
        v_target = 0.0;
    }

    // Gate hold: if an un-opened gate lies ahead of the vehicle, cap the target
    // velocity so it decelerates to a stop before the gate and holds there.
    // Mirrors the Docker-side closed-gate logic (kGateDeceleration + hold).
    held_at_gate_ = false;
    if (!gate_points_.empty()) {
        const double cur_s = global_traj_.waypoints[nearest_idx].s;
        for (const auto& gate : gate_points_) {
            if (opened_gates_.count(gate.side) != 0) {
                continue;  // already released
            }
            const double remaining = gate.snap_s - cur_s;
            if (remaining > 0.0 && remaining < 60.0) {
                // Approach: decelerate so we reach v=0 exactly at the gate.
                const double approach_speed = std::sqrt(2.0 * gate_decel_ * remaining);
                if (approach_speed < v_target) {
                    v_target = approach_speed;
                }
                // Within a small hold window past the gate zero point, stop.
                if (remaining <= 1.0) {
                    v_target = 0.0;
                    held_at_gate_ = true;
                }
                break;  // only the nearest closed gate ahead matters
            }
        }
    }

    effective_velocity_ = v_target;
    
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
    has_projection_ = proj.has_forward_projection;
    return PlanResult::OK;
}

Planner::ForwardProjection Planner::projectForward(const VehicleState& state) const {
    const size_t n = global_traj_.waypoints.size();
    if (n == 0) {
        return {};
    }

    // First call or no previous projection: search the full trajectory but
    // prefer indices that are ahead of the current heading. This initialises
    // the projection window without letting a loop's overlapping geometry
    // pull the vehicle onto the wrong branch.
    if (!has_projection_) {
        size_t best = 0;
        double best_score = 1e18;
        for (size_t i = 0; i < n; ++i) {
            const auto& wp = global_traj_.waypoints[i];
            double dx = wp.x - state.x;
            double dy = wp.y - state.y;
            double dist_sq = dx * dx + dy * dy;
            // Prefer points that are roughly in front of the vehicle.
            double forward_dot = dx * std::cos(state.theta) + dy * std::sin(state.theta);
            // Score: distance plus a penalty for being behind.
            double score = dist_sq;
            if (forward_dot < 0.0) {
                score += 1e6;  // heavy penalty for behind
            }
            if (score < best_score) {
                best_score = score;
                best = i;
            }
        }
        return {best, std::sqrt(best_score), true};
    }

    // Search a bounded window around the current target index. The window is
    // large enough to recover from moderate drift but small enough to prevent
    // jumping to a different branch of the path.
    const size_t window_half = 200;  // ~40 m at 0.2 m spacing
    size_t start = (current_target_idx_ > window_half) ? current_target_idx_ - window_half : 0;
    size_t end = std::min(n - 1, current_target_idx_ + window_half);

    size_t best = start;
    double best_dist = 1e18;
    bool found_forward = false;
    for (size_t i = start; i <= end; ++i) {
        const auto& wp = global_traj_.waypoints[i];
        double dx = wp.x - state.x;
        double dy = wp.y - state.y;
        double dist_sq = dx * dx + dy * dy;
        if (dist_sq < best_dist) {
            best_dist = dist_sq;
            best = i;
            found_forward = (i >= current_target_idx_);
        }
    }

    // If the best point in the window is behind the current target, the
    // vehicle may have drifted significantly. Fall back to a full search but
    // only accept points that are ahead of the current position.
    if (!found_forward) {
        size_t fallback = 0;
        double fallback_dist = 1e18;
        for (size_t i = current_target_idx_; i < n; ++i) {
            const auto& wp = global_traj_.waypoints[i];
            double dx = wp.x - state.x;
            double dy = wp.y - state.y;
            double dist_sq = dx * dx + dy * dy;
            if (dist_sq < fallback_dist) {
                fallback_dist = dist_sq;
                fallback = i;
            }
        }
        if (fallback_dist < 1e17) {
            return {fallback, std::sqrt(fallback_dist), true};
        }
        // No forward point found; stay at current target.
        return {current_target_idx_, 0.0, false};
    }

    return {best, std::sqrt(best_dist), true};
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

double Planner::nearestSnapS(double s) const {
    if (global_traj_.waypoints.empty()) {
        return s;
    }
    // The trajectory is sampled at ~0.2 m; pick the waypoint whose arc length
    // is closest to the requested gate position.
    size_t best = 0;
    double best_diff = std::fabs(global_traj_.waypoints[0].s - s);
    for (size_t i = 1; i < global_traj_.waypoints.size(); ++i) {
        double diff = std::fabs(global_traj_.waypoints[i].s - s);
        if (diff < best_diff) {
            best_diff = diff;
            best = i;
        }
    }
    return global_traj_.waypoints[best].s;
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
