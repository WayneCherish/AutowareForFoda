#include "hil_core/vehicle_model.hpp"
#include <cmath>
#include <algorithm>

namespace hil_core {

VehicleState stepKinematics(
    const VehicleState& state,
    double accel,
    double steer_cmd,
    const VehicleConfig& config,
    double dt
) {
    VehicleState next = state;
    
    // Clamp acceleration
    double a = std::clamp(accel, -config.max_accel, config.max_accel);
    
    // Clamp steering command
    double delta = std::clamp(steer_cmd, -config.max_steer, config.max_steer);
    
    // Update velocity
    double v_next = state.v + a * dt;
    v_next = std::clamp(v_next, config.min_velocity, config.max_velocity);
    
    // Update position using kinematic bicycle model
    // x' = v * cos(theta)
    // y' = v * sin(theta)
    // theta' = v * tan(delta) / L
    double theta_next = state.theta + (v_next * std::tan(delta) / config.wheelbase) * dt;
    
    // Normalize theta to [-pi, pi]
    while (theta_next > M_PI) theta_next -= 2.0 * M_PI;
    while (theta_next < -M_PI) theta_next += 2.0 * M_PI;
    
    next.x = state.x + v_next * std::cos(state.theta) * dt;
    next.y = state.y + v_next * std::sin(state.theta) * dt;
    next.theta = theta_next;
    next.v = v_next;
    next.delta = delta;
    next.timestamp_us = state.timestamp_us + static_cast<int64_t>(dt * 1e6);
    
    return next;
}

double steeringFromRadius(double radius, double wheelbase) {
    if (radius <= 0.0) return 0.0;
    return std::atan(wheelbase / radius);
}

double radiusFromSteering(double delta, double wheelbase) {
    if (std::fabs(delta) < 1e-6) return INFINITY;
    return wheelbase / std::tan(delta);
}

double lookaheadDistance(double velocity, double preview_time) {
    return velocity * preview_time;
}

}  // namespace hil_core
